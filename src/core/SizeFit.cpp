// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/SizeFit.h"

#include "core/DirectEdit.h" // MakeDeadline, Expired
#include "core/HeavyBuild.h" // heavy::Cancelled

#include <BRepBuilderAPI_Copy.hxx>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <ctime>
#include <format>

#if defined(_WIN32)
#include <windows.h>
#endif

namespace fit {

namespace {
std::atomic<std::uint64_t> g_built{0};
thread_local SearchCost t_lastCost;
thread_local bool t_confirming = false;
} // namespace

std::string Mm(double v) {
  std::string s = std::format("{:.6g}", v);
  return s;
}

double RoundDown3(double v) {
  if (!(v > 0.0) || !std::isfinite(v))
    return 0.0;
  const int e = static_cast<int>(std::floor(std::log10(v)));
  const int k = 2 - e; // decimals kept
  // Scaled by an exact power of ten, so the division gives the double
  // nearest the decimal: 749 / 100 prints 7.49.
  if (k >= 0) {
    const double p = std::pow(10.0, k);
    return std::floor(v * p * (1.0 + 1e-12)) / p;
  }
  const double p = std::pow(10.0, -k);
  return std::floor(v / p * (1.0 + 1e-12)) * p;
}

Answer LargestThatBuilds(double asked, const std::optional<Bound>& bound,
                         const std::function<bool(double)>& builds,
                         const std::function<bool()>& stop,
                         SearchOptions options) {
  Answer a;
  a.asked = asked;
  a.fails = asked;
  double lo = 0.0;        // the largest that built; 0 = none yet
  double seedBuilt = 0.0; // the seed's candidate, when it built
  // A candidate whose build was stopped part way (`builds` threw Stopped)
  // is neither: the search ends with the bracket it had.
  const auto tryOne = [&](double c) {
    g_built.fetch_add(1, std::memory_order_relaxed);
    try {
      if (builds(c)) {
        lo = c;
        a.fits = c;
        return true;
      }
    } catch (const Stopped&) {
      a.stopped = true;
      return false;
    }
    a.fails = c;
    return false;
  };
  // Just under the bound: rounded down from a thousandth below it, so two
  // rounds that would meet exactly leave a sliver between them.
  if (bound && bound->size < asked) {
    const double c = RoundDown3(bound->size * (1.0 - 1e-3));
    if (c > 0.0 && c < options.least) {
      // Under the least blend: nothing above a bound fits, so nothing is
      // tried; under a guess the search goes on from the size asked.
      if (options.seedIsBound) {
        a.least = options.least;
        return a;
      }
    } else if (c > 0.0 && c < a.fails) {
      if (stop()) {
        a.stopped = true;
        return a;
      }
      if (tryOne(c)) {
        if (options.seedIsBound) {
          a.bound = bound; // nothing above the bound fits
          return a;
        }
        seedBuilt = c;
      }
      if (a.stopped)
        return a;
    }
  }
  for (int step = 0; step < options.steps; step++) {
    // Down by a factor while nothing has built, so eight steps reach a
    // thousandth of the size; then halving the bracket by ratio, so the
    // answer is as close to the limit in proportion whatever its size.
    const double c =
        RoundDown3(lo > 0.0 ? std::sqrt(lo * a.fails) : 0.4 * a.fails);
    if (c <= lo || c >= a.fails)
      break; // converged at three digits
    if (c < options.least) {
      a.least = options.least;
      break;
    }
    if (stop()) {
      a.stopped = true;
      return a;
    }
    tryOne(c);
    if (a.stopped)
      return a;
  }
  // A seed that built and nothing above it did: the bound is why that is
  // the limit, though it was not trusted to be.
  if (seedBuilt > 0.0 && a.fits == seedBuilt)
    a.bound = bound;
  return a;
}

void ProbeOutside(Answer& a, const std::function<bool(double)>& builds,
                  const std::function<bool()>& stop,
                  std::optional<double> cap) {
  if (a.stopped || a.bound)
    return;
  // Nearest the asked size first, so the first that builds is the answer.
  std::vector<double> sizes;
  if (!a.fits)
    sizes = {1.5 * a.asked, 2.0 * a.asked, 3.0 * a.asked};
  else
    for (const double f : {0.8, 0.6, 0.45})
      if (f * a.asked > 1.05 * *a.fits)
        sizes.push_back(f * a.asked);
  for (double c : sizes) {
    c = RoundDown3(c);
    if (cap && c > *cap)
      continue;
    if (stop())
      return;
    g_built.fetch_add(1, std::memory_order_relaxed);
    try {
      if (builds(c)) {
        a.alsoBuilds = c;
        return;
      }
    } catch (const Stopped&) {
      return;
    }
  }
}

std::uint64_t CandidatesBuilt() { return g_built.load(); }

std::optional<Answer> Memo::For(const CADShape& input,
                                const std::vector<int>& elements, int operation,
                                double asked) const {
  if (op != operation || edges != elements || answer.stopped ||
      body.GetShape().IsNull() || !body.GetShape().IsEqual(input.GetShape()) ||
      asked < answer.fails)
    return std::nullopt;
  Answer a = answer;
  a.asked = asked;
  return a;
}

std::string StoppingElements(
    const std::vector<std::string>& names, double size,
    const std::function<bool(size_t)>& buildsAlone,
    const std::function<bool()>& stop, size_t mostTried,
    const std::function<bool(const std::vector<size_t>&)>& buildsTogether,
    size_t mostTogether, ElementWords words) {
  const std::string kind = words.kind;
  if (names.size() < 2)
    return {};
  std::vector<std::string> stopping;
  size_t tried = 0;
  for (size_t k = 0; k < names.size() && tried < mostTried; ++k) {
    if (stop())
      break;
    ++tried;
    if (!buildsAlone(k))
      stopping.push_back("'" + names[k] + "'");
  }
  const std::string at = Mm(size) + words.unit;
  if (stopping.empty() && tried == names.size() && buildsTogether) {
    // Every edge builds alone: narrow the set that does not build together.
    std::vector<size_t> set(names.size());
    for (size_t k = 0; k < set.size(); ++k)
      set[k] = k;
    size_t builds = 0;
    const auto fails = [&](const std::vector<size_t>& s) {
      ++builds;
      return !buildsTogether(s);
    };
    // Leave out a chunk at a time while what is left still fails, the
    // chunks halving when none can go (delta debugging's complements).
    size_t n = 2;
    while (set.size() >= 2 && builds < mostTogether && !stop()) {
      const size_t chunk = (set.size() + n - 1) / n;
      bool reduced = false;
      for (size_t i = 0; i * chunk < set.size(); ++i) {
        if (builds >= mostTogether || stop())
          break;
        std::vector<size_t> rest;
        for (size_t k = 0; k < set.size(); ++k)
          if (k / chunk != i)
            rest.push_back(set[k]);
        if (rest.empty() || rest.size() == set.size())
          continue;
        if (fails(rest)) {
          set = std::move(rest);
          n = std::max<size_t>(n - 1, 2);
          reduced = true;
          break;
        }
      }
      if (!reduced) {
        if (n >= set.size())
          break;
        n = std::min(2 * n, set.size());
      }
    }
    if (set.size() < names.size()) {
      constexpr size_t kShown = 8;
      std::string list;
      for (size_t k = 0; k < set.size() && k < kShown; ++k)
        list += std::string(k == 0                              ? ""
                            : k + 1 == set.size() && k < kShown ? " and "
                                                                : ", ") +
                "'" + names[set[k]] + "'";
      if (set.size() > kShown)
        list += " and " + std::to_string(set.size() - kShown) + " more";
      return "; each " + kind + " builds alone at " + at + ", but " + list +
             " do not build together: " + words.apart;
    }
  }
  if (stopping.empty())
    return tried == names.size()
               ? "; each " + kind + " builds alone at " + at +
                     ", so it is the " + kind + "s together that do not"
               : std::string();
  constexpr size_t kNamed = 8;
  std::string list;
  for (size_t k = 0; k < stopping.size() && k < kNamed; ++k)
    list += (k ? ", " : "") + stopping[k];
  if (stopping.size() > kNamed)
    list += " and " + std::to_string(stopping.size() - kNamed) + " more";
  const bool one = stopping.size() == 1;
  return "; alone at " + at + ", " + kind + (one ? " " : "s ") + list +
         (one ? " does" : " do") + " not build either: leave " +
         (one ? "it" : "them") + " out" +
         (tried < names.size()
              ? " (of the first " + std::to_string(tried) + " tried)"
              : std::string());
}

double RoundUp3(double v) {
  if (!(v > 0.0) || !std::isfinite(v))
    return 0.0;
  const int e = static_cast<int>(std::floor(std::log10(v)));
  const int k = 2 - e;
  if (k >= 0) {
    const double p = std::pow(10.0, k);
    return std::ceil(v * p * (1.0 - 1e-12)) / p;
  }
  const double p = std::pow(10.0, -k);
  return std::ceil(v / p * (1.0 - 1e-12)) * p;
}

double ThreadCpuS() {
#if defined(_WIN32)
  FILETIME created, exited, kernel, user;
  if (GetThreadTimes(GetCurrentThread(), &created, &exited, &kernel, &user) ==
      0)
    return static_cast<double>(std::clock()) / CLOCKS_PER_SEC;
  const auto ticks = [](const FILETIME& f) {
    return (static_cast<unsigned long long>(f.dwHighDateTime) << 32) |
           f.dwLowDateTime;
  };
  return static_cast<double>(ticks(kernel) + ticks(user)) * 1e-7;
#else
  timespec ts{};
  if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts) != 0)
    return static_cast<double>(std::clock()) / CLOCKS_PER_SEC;
  return static_cast<double>(ts.tv_sec) +
         1e-9 * static_cast<double>(ts.tv_nsec);
#endif
}

Budget::Budget(double drawS, std::function<double()> clock)
    : m_clock(std::move(clock)), m_draw(std::max(0.0, drawS)) {
  m_none = !(m_draw <= kSearchMaxDrawS);
  m_allowance = m_none ? 0.0 : std::max(kSearchLeastS, kSearchShare * m_draw);
  m_start = m_clock();
  m_deadline = directedit::MakeDeadline(std::max(m_allowance, 1e-3));
}

double Budget::SpentS() const { return m_clock() - m_start; }

bool Budget::Spent() const {
  // Another build as costly as the failing one would pass the allowance.
  return m_none || heavy::Cancelled() ||
         SpentS() + m_draw > m_allowance * (1.0 + 1e-9) ||
         directedit::Expired(m_deadline);
}

Message_ProgressRange Budget::Range() { return m_deadline->Start(); }

bool Budget::Expired() const { return directedit::Expired(m_deadline); }

SearchCost LastSearchCost() { return t_lastCost; }
void NoteSearchCost(SearchCost c) { t_lastCost = c; }

FitHint HintOf(const Answer& a, const std::string& param, const char* unit,
               const char* side, double sign) {
  FitHint h;
  h.param = param;
  h.unit = unit;
  h.side = side;
  h.askedMm = sign * a.asked;
  // The one to use: a size that builds, nearest the one asked.
  if (const auto f = a.alsoBuilds ? a.alsoBuilds : a.fits)
    h.fitsMm = sign * *f;
  h.failsMm = sign * a.fails;
  h.basis = "built";
  if (a.bound)
    h.element = a.bound->element;
  h.stopped = a.stopped;
  return h;
}

const std::vector<std::string>& FitFeatureTypes() {
  static const std::vector<std::string> types = {
      "Fillet",  "Chamfer", "Shell",      "Draft", "OffsetFace",
      "Extrude", "Rib",     "EdgeFlange", "Jog"};
  return types;
}

bool BuildsOnACopy(Feature& probe, const RegenContext& ctx) {
  if (t_confirming)
    return false;
  std::vector<Body> bodies = ctx.bodies;
  for (Body& b : bodies)
    if (!b.shape.GetShape().IsNull())
      b.shape = CADShape(
          BRepBuilderAPI_Copy(b.shape.GetShape(), false, false).Shape());
  RegenContext c{bodies, ctx.features, ctx.currentIndex};
  c.symbols = ctx.symbols;
  c.assets = ctx.assets;
  c.sheetMetal = ctx.sheetMetal;
  c.configuration = ctx.configuration;
  c.print = ctx.print;
  c.printUp = ctx.printUp;
  c.inner = ctx.inner;
  c.innerIndex = ctx.innerIndex;
  t_confirming = true;
  probe.ClearError();
  bool built = false;
  try {
    built = probe.Execute(c) && probe.GetError().empty();
  } catch (...) {
    built = false;
  }
  t_confirming = false;
  return built;
}

std::string LargestClause(const Answer& a, const std::string& what,
                          const char* unit, double sign) {
  const auto v = [&](double x) { return Mm(sign * x) + unit; };
  if (a.stopped)
    return a.fits ? "; " + v(*a.fits) + " builds and " + v(a.fails) +
                        " does not (the search ran out of time)"
                  : "; the search for a size that builds ran out of time";
  if (a.fits && a.alsoBuilds)
    return "; a search down from it found " + v(*a.fits) + ", but " +
           v(*a.alsoBuilds) + " builds too";
  if (a.fits)
    return "; the largest " + what + " that builds is " + v(*a.fits);
  if (a.alsoBuilds)
    return "; no smaller " + what + " builds, down to " + v(a.fails) +
           ", but " + v(*a.alsoBuilds) + " does";
  return "; no " + what + " builds, down to " + v(a.fails);
}

} // namespace fit
