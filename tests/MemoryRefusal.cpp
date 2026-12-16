// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// The test binary's memory-refusal hook (tests/MemoryRefusal.h,
// docs/ui/testing.md#a-run-refused-on-memory).

#include "MemoryRefusal.h"

#include <catch2/reporters/catch_reporter_event_listener.hpp>
#include <catch2/reporters/catch_reporter_registrars.hpp>

#include <atomic>
#include <mutex>
#include <sstream>
#include <thread>
#include <vector>

namespace {

std::mutex g_mutex;
std::optional<MemoryCeiling> g_ceiling;
std::thread::id g_caseThread;
int g_expected = 0;
// Refusals held against the machine off the case's thread (a worker of a
// parallel solve), since the last _RUN assertion started.
std::vector<fem::MemoryRefusal> g_offThread;

} // namespace

MemoryVerdict JudgeMemoryRefusal(const fem::MemoryRefusal& r,
                                 const std::optional<MemoryCeiling>& ceiling) {
  std::ostringstream estimate;
  estimate << r.needBytes / 1e9 << " GB, " << r.dofs << " DOF, " << r.elements
           << " elements (" << r.stage << ")";
  if (!ceiling) {
    return {MemoryVerdict::Kind::NoCeiling,
            "refused on memory, " + estimate.str() +
                ", in a case that states no MEMORY_CEILING: state what its "
                "model needs (tests/MemoryRefusal.h). " +
                r.message};
  }
  if (!(ceiling->gb > 0.0) ||
      static_cast<double>(r.needBytes) > ceiling->gb * 1e9 ||
      r.dofs > ceiling->dofs || r.elements > ceiling->elements) {
    std::ostringstream why;
    why << "refused on memory, and its estimate " << estimate.str()
        << " is past the case's ceiling (" << ceiling->gb << " GB, "
        << ceiling->dofs << " DOF, " << ceiling->elements
        << " elements): the model grew. " << r.message;
    return {MemoryVerdict::Kind::Grew, why.str()};
  }
  std::ostringstream why;
  why << "refused on memory, " << r.availableBytes / 1e9 << " GB free; "
      << estimate.str() << ": " << r.message;
  return {MemoryVerdict::Kind::Skip, why.str()};
}

MemoryCeilingScope::MemoryCeilingScope(MemoryCeiling ceiling) {
  std::lock_guard<std::mutex> lock(g_mutex);
  m_was = g_ceiling;
  g_ceiling = ceiling;
}

MemoryCeilingScope::~MemoryCeilingScope() {
  std::lock_guard<std::mutex> lock(g_mutex);
  g_ceiling = m_was;
}

std::optional<MemoryCeiling> CurrentMemoryCeiling() {
  std::lock_guard<std::mutex> lock(g_mutex);
  return g_ceiling;
}

MemoryRefusalExpected::MemoryRefusalExpected() {
  std::lock_guard<std::mutex> lock(g_mutex);
  ++g_expected;
}

MemoryRefusalExpected::~MemoryRefusalExpected() {
  std::lock_guard<std::mutex> lock(g_mutex);
  --g_expected;
}

static bool RefusalExpected() {
  std::lock_guard<std::mutex> lock(g_mutex);
  return g_expected > 0;
}

void ActOnMemoryVerdict(const MemoryVerdict& v) {
  if (v.kind == MemoryVerdict::Kind::Skip)
    SKIP(v.why);
  FAIL(v.why);
}

void SkipIfRefusedOnMemory(const std::string& error) {
  const auto r = fem::MemoryRefusalIn(error);
  if (r && r->machine && !RefusalExpected())
    ActOnMemoryVerdict(JudgeMemoryRefusal(*r, CurrentMemoryCeiling()));
}

void ForgetOffThreadMemoryRefusals() {
  std::lock_guard<std::mutex> lock(g_mutex);
  g_offThread.clear();
}

void ActOnOffThreadMemoryRefusals() {
  std::vector<fem::MemoryRefusal> refusals;
  {
    std::lock_guard<std::mutex> lock(g_mutex);
    refusals.swap(g_offThread);
  }
  if (refusals.empty())
    return;
  const std::optional<MemoryCeiling> ceiling = CurrentMemoryCeiling();
  // Any one past the ceiling is a model that grew, whichever came first.
  for (const fem::MemoryRefusal& r : refusals) {
    const MemoryVerdict v = JudgeMemoryRefusal(r, ceiling);
    if (v.kind != MemoryVerdict::Kind::Skip)
      ActOnMemoryVerdict(v);
  }
  ActOnMemoryVerdict(JudgeMemoryRefusal(refusals.front(), ceiling));
}

namespace {

// Installs the hook, and knows which thread runs the case: a refusal there
// is skipped (or failed) where the guard makes it -- SKIP throws through
// the solver to the case, which is what a guard's caller allows
// (fem::SetMemoryRefusalHook). Off it, the refusal is kept for the _RUN
// assertion it happened under (ActOnOffThreadMemoryRefusals), and the case
// can judge it where it reads the error (SkipIfRefusedOnMemory).
class MemoryRefusalListener : public Catch::EventListenerBase {
public:
  using EventListenerBase::EventListenerBase;

  void testRunStarting(const Catch::TestRunInfo&) override {
    fem::SetMemoryRefusalHook([](const fem::MemoryRefusal& r) {
      if (!r.machine)
        return; // the guard under test, given its own figure
      {
        std::lock_guard<std::mutex> lock(g_mutex);
        if (g_expected > 0 || g_caseThread == std::thread::id())
          return;
        if (std::this_thread::get_id() != g_caseThread) {
          g_offThread.push_back(r);
          return;
        }
      }
      ActOnMemoryVerdict(JudgeMemoryRefusal(r, CurrentMemoryCeiling()));
    });
  }
  void testCaseStarting(const Catch::TestCaseInfo&) override {
    std::lock_guard<std::mutex> lock(g_mutex);
    g_caseThread = std::this_thread::get_id();
    g_ceiling.reset();
    g_expected = 0;
    g_offThread.clear();
  }
  void testCaseEnded(const Catch::TestCaseStats&) override {
    std::lock_guard<std::mutex> lock(g_mutex);
    g_caseThread = std::thread::id();
    g_ceiling.reset();
    g_offThread.clear();
  }
  void testRunEnded(const Catch::TestRunStats&) override {
    fem::SetMemoryRefusalHook(nullptr);
  }
};

} // namespace

CATCH_REGISTER_LISTENER(MemoryRefusalListener)
