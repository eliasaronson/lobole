// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// A run refused on memory is a skip, not a failure
// (docs/ui/testing.md#a-run-refused-on-memory). The guards refuse a mesh or
// a solve estimated past what the machine has free before it starts
// (docs/simulation/README.md#a-memory-refusal): right on a machine four
// builds have left 0.08 GB, and nothing to do with what a test checks.
//
// A case that solves states its ceiling first:
//
//     MEMORY_CEILING(0.25, 20000, 8000); // GB, free DOF, elements
//
// the most bytes, free degrees of freedom and elements any guard estimates
// for its model, with room. Then a refusal held against the machine's free
// memory skips the case where the guard refuses it (tests/MemoryRefusal.cpp
// hooks every guard, fem::SetMemoryRefusalHook) with the guard's sentence
// as its reason -- but only within the ceiling: an estimate past it is a
// model that grew (a finer mesh), and FAILS on any machine, as does a
// refusal in a case that states no ceiling. A refusal a test provoked by
// giving the guard its own `availableBytes` is the guard under test, and
// is neither.
//
// A refusal inside an assertion's expression cannot skip: Catch2 reports a
// SKIP() thrown there as a failure ("nested SKIP() called"). So a solve
// asserted on is run BEFORE the assertion, by the _RUN forms:
//
//     REQUIRE_RUN(fem::RunStudy(doc, study, rt, &err));
//
// which evaluate the expression as a statement, then assert its answer
// (the expression's text goes with it as an INFO). A run that answered
// false after a guard refused it on another thread (a parallel solve's
// worker) is judged there too, as if refused on the case's.
//
// A guard that refuses off the case's thread (a job's worker) cannot skip
// the case from there: where such a case reads the job's error, it calls
// SkipIfRefusedOnMemory(err), which judges the same way.

#include "core/fem/FemMemory.h"

#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <optional>
#include <string>

struct MemoryCeiling {
  double gb = 0.0;       // the estimate's bytes, in GB
  uint64_t dofs = 0;     // a solve's free degrees of freedom
  uint64_t elements = 0; // a mesh's (or a static assembly's) elements
};

// What a case does with a refusal: skip (`why`: the guard's refusal), or
// fail (`why`: the estimate is past the ceiling, or there is none).
struct MemoryVerdict {
  enum class Kind { Skip, Grew, NoCeiling } kind = Kind::Skip;
  std::string why;
};
MemoryVerdict JudgeMemoryRefusal(const fem::MemoryRefusal& r,
                                 const std::optional<MemoryCeiling>& ceiling);

// The running case's ceiling, for its scope.
class MemoryCeilingScope {
public:
  explicit MemoryCeilingScope(MemoryCeiling ceiling);
  ~MemoryCeilingScope();
  MemoryCeilingScope(const MemoryCeilingScope&) = delete;
  MemoryCeilingScope& operator=(const MemoryCeilingScope&) = delete;

private:
  std::optional<MemoryCeiling> m_was;
};
std::optional<MemoryCeiling> CurrentMemoryCeiling();

#define MEMORY_CEILING(gb, dofs, elements)                                     \
  const MemoryCeilingScope lobole_memory_ceiling_ {                            \
    MemoryCeiling { gb, dofs, elements }                                       \
  }

// A case whose model no machine holds, provoking the guard against the
// machine on purpose, says so for its scope: a refusal there is what it
// checks, and is left to it.
class MemoryRefusalExpected {
public:
  MemoryRefusalExpected();
  ~MemoryRefusalExpected();
  MemoryRefusalExpected(const MemoryRefusalExpected&) = delete;
  MemoryRefusalExpected& operator=(const MemoryRefusalExpected&) = delete;
};

// Skips (or fails) the case as the hook would, for a refusal held against
// the machine that `error` carries and that was made off the case's
// thread; nothing for any other error.
void SkipIfRefusedOnMemory(const std::string& error);

// Acts on a verdict: SKIP, or FAIL.
void ActOnMemoryVerdict(const MemoryVerdict& v);

// The refusals made off the case's thread since the last call: forgotten,
// or acted on (SKIP, or FAIL past the ceiling). Nothing when there are none.
void ForgetOffThreadMemoryRefusals();
void ActOnOffThreadMemoryRefusals();

#define LOBOLE_ASSERT_RUN(assertion, ...)                                      \
  do {                                                                         \
    ForgetOffThreadMemoryRefusals();                                           \
    const bool lobole_ran_ = static_cast<bool>(__VA_ARGS__);                   \
    if (!lobole_ran_)                                                          \
      ActOnOffThreadMemoryRefusals();                                          \
    INFO(#__VA_ARGS__);                                                        \
    assertion(lobole_ran_);                                                    \
  } while (false)
#define REQUIRE_RUN(...) LOBOLE_ASSERT_RUN(REQUIRE, __VA_ARGS__)
#define CHECK_RUN(...) LOBOLE_ASSERT_RUN(CHECK, __VA_ARGS__)
#define REQUIRE_FALSE_RUN(...) LOBOLE_ASSERT_RUN(REQUIRE_FALSE, __VA_ARGS__)
#define CHECK_FALSE_RUN(...) LOBOLE_ASSERT_RUN(CHECK_FALSE, __VA_ARGS__)
