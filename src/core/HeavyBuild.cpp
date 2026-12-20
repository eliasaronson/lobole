// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/HeavyBuild.h"
#include "core/Document.h"

#include "cad/CADKernel.h"
#include "common/Logger.h"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <deque>
#include <mutex>
#include <string>
#include <thread>

namespace heavy {

namespace {

struct Interrupt {
  const std::atomic<bool>* cancel = nullptr;
  std::atomic<double>* fraction = nullptr;
  // The share of the job the feature executing now is: ReportFraction maps
  // its own 0..1 into it (AtFeature).
  double base = 0.0;
  double span = 1.0;
  // Where Put files while a build runs (Request::filed).
  std::vector<Built>* filed = nullptr;
  size_t from = 0; // the first feature the build executes
};
thread_local Interrupt t_interrupt;

std::mutex g_storeMutex;
std::deque<Built> g_store; // oldest first
// A finished build is a few bodies (shared shapes): a handful of the
// session's heavy features, each with a couple of alternatives to undo to.
constexpr size_t kStoreCap = 32;

std::mutex g_testMutex;
// Read from the environment on first use, not at static initialisation:
// the logger it warns through does not exist yet then.
TestOptions& TestOptionsLocked() {
  static TestOptions t = [] {
    TestOptions o;
    if (const char* e = std::getenv("LOBOLE_TEST_HEAVY_FORCE");
        e != nullptr && e[0] != '\0' && std::string(e) != "0")
      o.force = true;
    if (const char* e = std::getenv("LOBOLE_TEST_HEAVY_DELAY_MS");
        e != nullptr && e[0] != '\0')
      o.delayMs = std::atoi(e);
    if (o.force || o.delayMs > 0)
      LOG_WARN("LOBOLE_TEST_HEAVY_*: every heavy-capable feature builds off "
               "the frame, slowed by {} ms (a test knob)",
               o.delayMs);
    return o;
  }();
  return t;
}

} // namespace

bool BuildsOffFrame(const Feature& f, const std::vector<Body>& input,
                    const printfit::Process* print) {
  if (!f.MayBuildOffFrame())
    return false;
  if (GetTestOptions().force)
    return true;
  return f.BuildCostS(input, print) >= kOffFrameS;
}

bool Run(Request& request, const std::atomic<bool>* cancel,
         std::atomic<double>* fraction) {
  struct Scope {
    Interrupt saved = t_interrupt;
    ~Scope() { t_interrupt = saved; }
  } scope;
  request.filed.clear();
  t_interrupt = {cancel, fraction, 0.0, 1.0, &request.filed, request.index};
  const auto cancelled = [&] { return cancel != nullptr && cancel->load(); };
  if (const int ms = GetTestOptions().delayMs; ms > 0) {
    const auto end =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
    while (std::chrono::steady_clock::now() < end) {
      if (cancelled())
        return false;
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }
  if (cancelled() || request.rest == nullptr)
    return false;
  // The real regeneration, on the part's tail: hits up to the feature asked
  // for, then every feature from it executes, each checking the cancel
  // first (AtFeature) and the direct-edit builders at their own progress
  // points.
  (void)request.rest->Regenerate();
  // A cancel the builder saw ends in a refusal that is not the feature's:
  // nothing of it is kept.
  if (cancelled()) {
    request.filed.clear();
    return false;
  }
  return true;
}

bool Cancelled() {
  return t_interrupt.cancel != nullptr && t_interrupt.cancel->load();
}

void ReportFraction(double f) {
  if (t_interrupt.fraction != nullptr)
    t_interrupt.fraction->store(t_interrupt.base + t_interrupt.span * f);
}

bool InBuild() { return t_interrupt.filed != nullptr; }

bool AtFeature(size_t index, size_t count) {
  if (t_interrupt.cancel == nullptr && t_interrupt.fraction == nullptr)
    return true;
  const size_t from = t_interrupt.from;
  if (count > from) {
    t_interrupt.span = 1.0 / static_cast<double>(count - from);
    t_interrupt.base =
        static_cast<double>(std::min(index, count) - std::min(index, from)) *
        t_interrupt.span;
    if (t_interrupt.fraction != nullptr)
      t_interrupt.fraction->store(t_interrupt.base);
  }
  if (const int ms = GetTestOptions().tailDelayMs; ms > 0 && index > from) {
    const auto end =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
    while (!Cancelled() && std::chrono::steady_clock::now() < end)
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return !Cancelled();
}

std::optional<Built> Find(size_t hash) {
  if (hash == 0)
    return std::nullopt;
  std::lock_guard lock(g_storeMutex);
  for (const Built& r : g_store)
    if (r.hash == hash)
      return r;
  return std::nullopt;
}

void Put(Built result) {
  if (result.hash == 0 || result.executed == nullptr)
    return;
  if (t_interrupt.filed != nullptr) {
    t_interrupt.filed->push_back(std::move(result));
    return;
  }
  std::lock_guard lock(g_storeMutex);
  for (auto it = g_store.begin(); it != g_store.end(); ++it)
    if (it->hash == result.hash) {
      g_store.erase(it);
      break;
    }
  g_store.push_back(std::move(result));
  while (g_store.size() > kStoreCap)
    g_store.pop_front();
}

void ForgetAll() {
  std::lock_guard lock(g_storeMutex);
  g_store.clear();
}

size_t StoreSize() {
  std::lock_guard lock(g_storeMutex);
  return g_store.size();
}

void SetTestOptions(const TestOptions& options) {
  std::lock_guard lock(g_testMutex);
  TestOptionsLocked() = options;
}

TestOptions GetTestOptions() {
  std::lock_guard lock(g_testMutex);
  return TestOptionsLocked();
}

} // namespace heavy
