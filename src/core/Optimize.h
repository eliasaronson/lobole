// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// Design optimization over variables on the sweep's isolated copies
// (docs/requirements/README.md#optimize): searches continuous ranges,
// discrete value lists or lookup table columns using Levenberg-Marquardt
// (with projected bounds, forward differences and multistart), exhaustive
// discrete grid search, or mixed coordinate/pattern search.

#include "core/DesignSweep.h"

#include <atomic>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace optimize {

enum class Method { LM, Grid, Pattern };

std::string MethodName(Method m);
[[nodiscard]] bool MethodFromString(const std::string& s, Method& out);

struct Variable {
  std::string name;
  uint64_t part = 0;  // 0: project variable; else part slot id
  double value = 0.0; // model's current value
  bool discrete = false;
  double min = 0.0, max = 0.0; // continuous bounds
  std::vector<double> values;  // discrete candidate values (sorted unique)
};

struct MinimiseTarget {
  bool isRequirement = false;
  uint64_t requirementId = 0;
  std::string expression;
};

struct Spec {
  std::vector<Variable> variables;
  Method method = Method::LM;
  std::vector<uint64_t> satisfy;
  std::vector<MinimiseTarget> minimise;
  int starts = 1;
  uint64_t seed = 0;
  size_t maxEvaluations = 64;
  double budgetS = 60.0;
};

struct Inputs {
  Spec spec;
  sweep::Inputs sweep; // projectParameters, tables, parts, assemblies, etc.
};

struct Progress {
  std::atomic<bool> cancel{false};
  std::atomic<size_t> evaluations{0};
  std::mutex mutex;
  std::string label;
};

struct RequirementResult {
  uint64_t id = 0;
  std::string name;
  std::string state; // "pass" | "fail" | "unresolved"
  std::optional<double> value;
  std::string unit;
  double residual = 0.0;
  std::string note;
};

struct PointResult {
  std::vector<double> values;
  std::vector<RequirementResult> requirements;
  double cost = 0.0;
  double violation = 0.0;
  double minimiseCost = 0.0;
  bool feasible = false;
};

struct StartResult {
  std::vector<double> values;
  double cost = 0.0;
  size_t evaluations = 0;
};

struct Output {
  std::optional<PointResult> best;
  bool feasible = false;
  std::vector<StartResult> starts;
  size_t evaluations = 0;
  std::string
      stoppedBy; // "converged"|"completed"|"max_evaluations"|"budget"|"cancelled"
  bool cancelled = false;
  std::string method;
};

// Runs the optimization on workers holding isolated copies of the sweep's
// inputs. Evaluations are cached by variable values; Jacobian columns, pattern
// neighbours and grid points run in parallel across workers. Nothing in the
// caller's document is mutated.
Output Run(const Inputs& in, Progress& progress);

} // namespace optimize
