// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// Sizing a frame's members from a ladder of stocked tube sizes
// (docs/simulation/README.md#sizing-the-members): solve every study, step
// what does not hold one size up, and again, until everything holds or
// nothing can step. It works on the studies' inputs alone (StudyInputs), so
// it runs off the frame and touches no document.

#include "core/Expression.h"
#include "core/fem/FemBeamStudy.h"

#include <nlohmann/json.hpp>

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace fem::beam {

struct SizeStep {
  std::string designation; // "25.4x2.4"
  double od = 0.0, wall = 0.0;
};

// Members sized together. `members` are bodies' names, the same name in two
// of the studied parts being one tube; `ladder` starts at the size they have
// and goes up.
struct SizingGroup {
  std::vector<std::string> members;
  std::vector<SizeStep> ladder;
};

// A stiffness the sizes must reach: a `study_result` measure of one of the
// studies, and the side of `bound` it has to be on.
struct SizingTarget {
  uint64_t requirement = 0;
  size_t study = 0; // index into SizingProblem::studies
  nlohmann::json measure;
  double bound = 0.0;
  bool atLeast = true;
};

struct SizingProblem {
  std::vector<StudyInputs> studies;
  std::vector<SizingGroup> groups;
  std::vector<SizingTarget> targets;
  SymbolTable symbols; // what a target's `at` may name
  int maxRounds = 0;   // 0: the steps the ladders hold, and one
};

// A member over, or nearest to, what a case allows it.
struct SizingVerdict {
  size_t study = 0;
  std::string caseName, member;
  std::string kind; // "stress" | "buckling"
  double ratio = 0.0;
};

// The studies solved at one set of sizes.
struct SizingReading {
  // Per group, its worst ratio.
  std::vector<SizingVerdict> worst;
  // Every member and case over 1, each kind.
  std::vector<SizingVerdict> over;
  // Per target: its value, the case it was read in, and whether it is met.
  struct Target {
    double value = 0.0;
    std::string caseName;
    bool met = false;
  };
  std::vector<Target> targets;
  // Per study, its frame's mass node to node, kg.
  std::vector<double> massKg;
  // Bent members a case compresses: Euler's load does not judge them.
  std::vector<std::string> notJudged;
  bool Holds() const { return over.empty(); }
  bool Met() const;
};

struct SizingMove {
  size_t group = 0;
  size_t from = 0, to = 0; // rungs of its ladder
  // Why: "stress" or "buckling" of `because.member`; "relief" of a member at
  // the top of its ladder (`because`) the group shares a joint with; or
  // "stiffness" (`target`, an index into the targets).
  std::string kind;
  SizingVerdict because;
  size_t target = 0;
};

struct SizingRound {
  double worstRatio = 0.0;
  std::vector<double> targets;
  std::vector<SizingMove> moves; // empty in the last
};

struct SizingResult {
  bool feasible = false;
  // "holds" | "ladders" (nothing left can step) | "max_rounds" | "cancelled"
  std::string stoppedBy;
  std::vector<size_t> rung; // per group
  std::vector<SizingRound> rounds;
  SizingReading first; // at the sizes they have
  SizingReading last;  // at `rung`
};

struct SizingControl {
  std::function<bool()> cancelled;
  // After each round: rounds done, and the most there can be.
  std::function<void(int, int)> progress;
};

// Solves the studies as they stand and judges them. False with the reason
// when one does not solve, or when a member has nothing to be judged by (no
// allowable stated and no yield).
bool JudgeSizes(const SizingProblem& problem, SizingReading& out,
                std::string* error);

// The search. False with the reason when a solve fails; a search that ends
// with something over is a true answer, `feasible` false.
bool SizeMembers(SizingProblem problem, const SizingControl& control,
                 SizingResult& out, std::string* error);

} // namespace fem::beam
