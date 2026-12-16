// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// A run the memory guard refused (docs/simulation/README.md#a-memory-refusal):
// a mesh or a solve estimated past what the instance has free is refused
// before it starts, rather than left to the OOM killer. Every guard -- the
// mesh estimate, the static assembly, the direct, modal, buckling and shell
// factors, the CalculiX runs -- says so in its error as it always has, and
// records the refusal here, so a caller that holds the error can tell a
// refusal on memory from any other failure by the record, not by its words:
// run_study's diagnostic (code `insufficient_memory`), and a test that
// skips on one rather than failing
// (docs/ui/testing.md#a-run-refused-on-memory).

#include <nlohmann/json.hpp>

#include <cstdint>
#include <functional>
#include <optional>
#include <string>

namespace fem {

struct MemoryRefusal {
  // Which guard: "mesh", "static_assembly", "gpu_setup" (declined, not
  // refused), "direct_solve", "modal_solve",
  // "buckling_solve", "snap_through", "shell_factor", "shell_modal",
  // "calculix_static", "calculix_shell", "calculix_nonlinear",
  // "calculix_heat".
  std::string stage;
  // What the estimate counted: the free degrees of freedom of a solve (a
  // heat run's nodes, one each), and the elements (tets) of a mesh or of a
  // static assembly. 0 where the guard does not count it.
  uint64_t dofs = 0;
  uint64_t elements = 0;
  uint64_t needBytes = 0;      // the estimate
  uint64_t availableBytes = 0; // what it was held against
  std::string message;         // the refusal, as the run's error carries it
  // Held against what the machine has free (AvailableMemoryBytes, or
  // LOBOLE_AVAILABLE_MEMORY_MB), not a figure its caller gave: the refusal
  // a test skips on, where one that set `availableBytes` itself is testing
  // the guard.
  bool machine = false;
};

// {stage, need_bytes, available_bytes, machine, dofs?, elements?}: the
// record as the RPC's diagnostic and the log carry it.
nlohmann::json MemoryRefusalJson(const MemoryRefusal& r);

// Records `r` (and logs it: "fem memory refusal: {json}"), tells the hook,
// and returns its message, for the guard to
// fail with.
std::string RefuseForMemory(MemoryRefusal r);

// A guard that declines one way of running on memory while the run goes on
// another (the GPU's setup, the CPU then solving): not recorded, since the
// run has not failed, but told to the hook, and its message returned.
std::string DeclineForMemory(const MemoryRefusal& r);

// Told every refusal and decline, on the refusing thread, once it is recorded;
// null (the default) for none. The test binary's (tests/MemoryRefusal.cpp)
// skips the running case on a refusal held against the machine -- by throwing
// Catch2's skip, so a guard is called where an exception may pass: never
// inside a catch-all that would take it for another failure.
void SetMemoryRefusalHook(std::function<void(const MemoryRefusal&)> hook);

// The refusal an error carries: the recorded one whose message the error
// holds (a run prefixes it with the body, the case, the step), or none when
// the error is anything else. A process keeps the last 64.
std::optional<MemoryRefusal> MemoryRefusalIn(const std::string& error);

// The free memory a test makes the guards see: LOBOLE_AVAILABLE_MEMORY_MB,
// read by AvailableMemoryBytes in place of the machine's. 0 when unset.
uint64_t AvailableMemoryOverrideBytes();

// Every guard's estimate, refused or not, on stderr when
// LOBOLE_MEMORY_ESTIMATES=1: how a test's ceiling is measured
// (docs/ui/testing.md#a-run-refused-on-memory).
void TraceMemoryEstimate(const char* stage, uint64_t dofs, uint64_t elements,
                         uint64_t needBytes);
} // namespace fem
