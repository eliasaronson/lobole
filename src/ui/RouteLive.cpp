// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/RouteLive.h"

#include "core/Parallel.h"
#include "core/RouteField.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <map>
#include <mutex>
#include <thread>
#include <utility>

namespace ui {

namespace {

// Trivially destructible, so a worker counting itself out during the app's
// teardown touches nothing that has been destroyed.
std::atomic<int> g_workersAlive{0};

// A drag over a car moves forty routes at once: a few workers share them
// and leave the frame its core.
size_t WorkerCount() {
  const unsigned cores = std::thread::hardware_concurrency();
  return std::clamp<size_t>(cores > 1 ? cores - 1 : 1, 1, 4);
}

std::vector<std::vector<glm::dvec3>> Lines(const route::Solved& s) {
  std::vector<std::vector<glm::dvec3>> out;
  for (const route::Solved::Branch& b : s.branches)
    if (b.samples.size() >= 2)
      out.push_back(b.samples);
  if (out.empty() && s.samples.size() >= 2)
    out.push_back(s.samples);
  return out;
}

struct Job {
  Route route;
  route::Section section;
  route::Resolution res;
  RouteLiveSolver::Around around;
};

// The stretches of `s`'s branches nearer a body than the route's
// clearance: runs of the probes the clearance measures, each a polyline.
std::vector<std::vector<glm::dvec3>>
TooNear(const Route& r, const route::Solved& s,
        const std::vector<route::ResolvedNode>& nodes,
        const route::Field& field) {
  std::vector<std::vector<glm::dvec3>> out;
  const std::vector<char> own = field.Own(r);
  const double clearance = *r.clearanceMm;
  for (const route::Solved::Branch& b : s.branches) {
    bool open = false;
    const std::vector<route::Probe> pts = route::BranchProbes(b, nodes);
    // where the run passes its openings, read off the whole branch
    const std::vector<std::vector<char>> passed =
        field.Passed(pts, clearance, own);
    std::vector<char> here = own;
    for (size_t i = 0; i < pts.size(); i++) {
      const route::Probe& pt = pts[i];
      if (!pt.measured)
        continue;
      for (size_t li = 0; li < passed.size(); li++)
        if (!passed[li].empty())
          here[li] = passed[li][i] ? 1 : 0;
      const route::FieldGap g =
          field.Least({pt}, clearance, here, nullptr, clearance - 1e-9);
      const bool tooNear = g.any && g.gapMm < clearance - 1e-9;
      if (tooNear && !open)
        out.emplace_back();
      if (tooNear)
        out.back().push_back(pt.p);
      open = tooNear;
    }
  }
  // a single probe is drawn as a short stretch: repeat it
  for (auto& line : out)
    if (line.size() == 1)
      line.push_back(line.front());
  return out;
}

} // namespace

struct RouteLiveSolver::State {
  mutable std::mutex mutex;
  std::condition_variable_any wake;
  std::map<uint64_t, Job> waiting; // by route: the newest asked
  std::map<uint64_t, std::pair<uint64_t, uint64_t>> running; // keys
  std::vector<Result> done;
  // Raised by Clear: a solve started under an older one is dropped.
  uint64_t epoch = 0;
  std::function<void(std::stop_token)> beforeSolve;
  // Last, so it is the first destroyed: a worker reads everything above.
  std::vector<std::jthread> workers;

  // A waiting route no worker is on, or end().
  std::map<uint64_t, Job>::iterator Runnable() {
    return std::find_if(waiting.begin(), waiting.end(), [&](const auto& w) {
      return !running.contains(w.first);
    });
  }

  void Work(std::stop_token stop) {
    g_workersAlive.fetch_add(1);
    // a loom's branches are steered on this worker alone: the workers
    // already share the cores the frame leaves
    parallel::detail::tlShare = 1;
    std::unique_lock lock(mutex);
    while (wake.wait(lock, stop, [&] { return Runnable() != waiting.end(); }) &&
           !stop.stop_requested()) {
      const auto it = Runnable();
      const uint64_t id = it->first;
      const Job job = std::move(it->second);
      waiting.erase(it);
      running[id] = {job.res.key, job.around.key};
      const uint64_t started = epoch;
      const auto hook = beforeSolve;
      lock.unlock();

      if (hook)
        hook(stop);
      Result r;
      r.route = id;
      r.key = job.res.key;
      r.fieldKey = job.around.key;
      if (!stop.stop_requested()) {
        const auto t0 = std::chrono::steady_clock::now();
        std::string why;
        const route::Field* field = job.around.field.get();
        const auto built =
            route::Build(job.route, job.section, job.res, &why, field);
        if (built) {
          r.lines = Lines(*built);
          if (field != nullptr && job.route.clearanceMm) {
            r.tooNear = TooNear(job.route, *built, job.res.nodes, *field);
            for (const route::Solved::Steered& st : built->steered)
              r.steered.push_back(st.at);
            for (const route::Check& c : built->checks)
              if (c.name == "clearance")
                r.clearance = c.status;
          }
        } else {
          r.error = why;
        }
        r.ms = std::chrono::duration<double, std::milli>(
                   std::chrono::steady_clock::now() - t0)
                   .count();
      }

      lock.lock();
      running.erase(id);
      if (started == epoch && !stop.stop_requested())
        done.push_back(std::move(r));
      // A solve of this route that waited behind this one can run now.
      wake.notify_all();
    }
    g_workersAlive.fetch_sub(1);
  }
};

RouteLiveSolver::RouteLiveSolver() : m_state(std::make_unique<State>()) {}

RouteLiveSolver::~RouteLiveSolver() {
  for (std::jthread& w : m_state->workers)
    w.request_stop();
  m_state->workers.clear(); // joins each
}

void RouteLiveSolver::Submit(uint64_t routeId, Route route,
                             route::Section section, route::Resolution res,
                             Around around) {
  State& s = *m_state;
  route.solved = nullptr; // the document's, and nothing a solve reads
  {
    const std::lock_guard lock(s.mutex);
    s.waiting[routeId] = Job{std::move(route), std::move(section),
                             std::move(res), std::move(around)};
    // Started on the first solve asked, one per solve waiting, up to the
    // few there are: a session that never drags starts none.
    if (s.workers.size() <
        std::min(WorkerCount(), s.waiting.size() + s.running.size()))
      s.workers.emplace_back([&s](std::stop_token stop) { s.Work(stop); });
  }
  s.wake.notify_one();
}

void RouteLiveSolver::Submit(uint64_t routeId, Route route,
                             route::Section section, route::Resolution res) {
  Submit(routeId, std::move(route), std::move(section), std::move(res),
         Around{});
}

uint64_t RouteLiveSolver::InFlight(uint64_t routeId) const {
  const State& s = *m_state;
  const std::lock_guard lock(s.mutex);
  if (const auto w = s.waiting.find(routeId); w != s.waiting.end())
    return w->second.res.key;
  if (const auto r = s.running.find(routeId); r != s.running.end())
    return r->second.first;
  return 0;
}

bool RouteLiveSolver::Waiting(uint64_t routeId) const {
  const State& s = *m_state;
  const std::lock_guard lock(s.mutex);
  return s.waiting.contains(routeId);
}

uint64_t RouteLiveSolver::InFlightField(uint64_t routeId) const {
  const State& s = *m_state;
  const std::lock_guard lock(s.mutex);
  if (const auto w = s.waiting.find(routeId); w != s.waiting.end())
    return w->second.around.key;
  if (const auto r = s.running.find(routeId); r != s.running.end())
    return r->second.second;
  return 0;
}

std::vector<RouteLiveSolver::Result> RouteLiveSolver::Take() {
  State& s = *m_state;
  const std::lock_guard lock(s.mutex);
  return std::exchange(s.done, {});
}

void RouteLiveSolver::Clear() {
  State& s = *m_state;
  const std::lock_guard lock(s.mutex);
  s.waiting.clear();
  s.done.clear();
  s.epoch++;
}

size_t RouteLiveSolver::Busy() const {
  const State& s = *m_state;
  const std::lock_guard lock(s.mutex);
  return s.waiting.size() + s.running.size();
}

int RouteLiveSolver::WorkersAlive() { return g_workersAlive.load(); }

void RouteLiveSolver::SetBeforeSolve(
    std::function<void(std::stop_token)> hook) {
  State& s = *m_state;
  const std::lock_guard lock(s.mutex);
  s.beforeSolve = std::move(hook);
}

} // namespace ui
