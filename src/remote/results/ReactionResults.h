// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"

// What mate_reactions answers (src/remote/RemoteReactions.cpp,
// docs/assemblies/README.md#mate-reactions). Result structs and their field
// lists only: tools/rpc_results_scan.py reads this file.
namespace remote {

// A mate's wrench on one of its sides, in that side's part coordinates (the
// part as modelled, for a mirrored placement): the force and the moment at
// the joint point, N and N*mm.
struct ReactionSide {
  uint64_t occurrence;
  std::array<double, 3> point_mm;
  std::array<double, 3> force_n;
  std::array<double, 3> moment_n_mm;
};
LOBOLE_RESULT(ReactionSide, occurrence, point_mm, force_n, moment_n_mm)

// Components along a mate's free DOFs, in its a side's connector axes: a
// revolute's torque is moment_n_mm[2], a slider's force force_n[2].
struct ReactionAlongDofs {
  std::array<double, 3> force_n;
  std::array<double, 3> moment_n_mm;
};
LOBOLE_RESULT(ReactionAlongDofs, force_n, moment_n_mm)

struct MateReactionRow {
  uint64_t mate;
  std::string name;
  std::string type;
  std::array<double, 3> point_mm;
  std::array<double, 3> force_n;
  std::array<double, 3> moment_n_mm;
  double force_magnitude_n;
  double moment_magnitude_n_mm;
  double axial_n;
  double shear_n;
  double torque_n_mm;
  double bending_n_mm;
  ReactionSide on_a;
  ReactionSide on_b;
  bool indeterminate;
  std::optional<ReactionAlongDofs> held;
  std::optional<ReactionAlongDofs> relation;
  // What a torsion spring on the mate passes from a to b about its axis
  // (moment_n_mm[2]), put on the parts as a load like `relation`'s.
  std::optional<ReactionAlongDofs> spring;
  std::optional<bool> unloaded;
};
LOBOLE_RESULT(MateReactionRow, mate, name, type, point_mm, force_n, moment_n_mm,
              force_magnitude_n, moment_magnitude_n_mm, axial_n, shear_n,
              torque_n_mm, bending_n_mm, on_a, on_b, indeterminate, held,
              relation, spring, unloaded)

// A force and a moment about the assembly's origin, N and N*mm.
struct ReactionTotal {
  std::array<double, 3> force_n;
  std::array<double, 3> moment_n_mm;
};
LOBOLE_RESULT(ReactionTotal, force_n, moment_n_mm)

// A spring's force at the pose, put on its two ends (positive pushing them
// apart; docs/assemblies/README.md#springs); a torsion spring's angle and
// moment about its mate's axis instead.
struct ReactionSpring {
  uint64_t spring;
  std::string name;
  std::string kind;
  std::optional<double> length_mm;
  std::optional<double> force_n;
  std::optional<uint64_t> mate;
  std::optional<double> angle_deg;
  std::optional<double> moment_n_mm;
};
LOBOLE_RESULT(ReactionSpring, spring, name, kind, length_mm, force_n, mate,
              angle_deg, moment_n_mm)

struct ReactionPose {
  std::optional<size_t> sample;
  std::optional<double> driver;
  std::vector<MateReactionRow> mates;
  ReactionTotal applied;
  ReactionTotal ground;
  double residual_n;
  double residual_n_mm;
  bool determinate;
  std::vector<uint64_t> shared_among;
  std::optional<std::vector<ReactionSpring>> springs;
};
LOBOLE_RESULT(ReactionPose, sample, driver, mates, applied, ground, residual_n,
              residual_n_mm, determinate, shared_among, springs)

// Per mate, the pose where its force is largest.
struct MateReactionWorst {
  uint64_t mate;
  std::string name;
  size_t sample;
  double force_magnitude_n;
  double moment_magnitude_n_mm;
};
LOBOLE_RESULT(MateReactionWorst, mate, name, sample, force_magnitude_n,
              moment_magnitude_n_mm)

struct MateReactionsAnswer {
  std::optional<uint64_t> study;
  std::optional<uint64_t> case_;
  std::optional<std::string> driver_unit;
  std::vector<ReactionPose> poses;
  std::optional<std::vector<MateReactionWorst>> worst;
};
LOBOLE_RESULT(MateReactionsAnswer, study, case_, driver_unit, poses, worst)

// A reaction case as add_reaction_case states it
// (docs/assemblies/README.md#reaction-cases): its loads as mate_reactions
// takes them, each at `point_mm` or at `anchor` (a mate anchor, as given).
struct ReactionCaseLoad {
  uint64_t occurrence;
  std::optional<std::array<double, 3>> point_mm;
  std::optional<FreeObject> anchor;
  std::array<double, 3> force_n;
  std::array<double, 3> moment_n_mm;
  std::string frame;
  std::optional<std::string> name;
};
LOBOLE_RESULT(ReactionCaseLoad, occurrence, point_mm, anchor, force_n,
              moment_n_mm, frame, name)

struct ReactionCaseDef {
  uint64_t id;
  std::string name;
  std::vector<ReactionCaseLoad> loads;
  bool gravity;
  std::array<double, 3> acceleration_g;
  std::vector<uint64_t> hold;
  std::optional<uint64_t> motion_study;
  std::optional<size_t> sample;
};
LOBOLE_RESULT(ReactionCaseDef, id, name, loads, gravity, acceleration_g, hold,
              motion_study, sample)

// add_reaction_case and set_reaction_case: the case, solved.
struct ReactionCaseAnswer {
  ReactionCaseDef case_;
  ReactionPose pose;
};
LOBOLE_RESULT(ReactionCaseAnswer, case_, pose)

// A case as list_reaction_cases reads it now: solved, its balance and the
// mates sharing a load by least norm; or why it is refused.
struct ReactionCaseState {
  ReactionCaseDef case_;
  std::optional<bool> determinate;
  std::optional<std::vector<uint64_t>> shared_among;
  std::optional<ReactionTotal> applied;
  std::optional<double> residual_n;
  std::optional<std::string> refused;
};
LOBOLE_RESULT(ReactionCaseState, case_, determinate, shared_among, applied,
              residual_n, refused)

struct ReactionCasesList {
  std::vector<ReactionCaseState> cases;
};
LOBOLE_RESULT(ReactionCasesList, cases)

struct ReactionCaseRemoved {
  uint64_t removed;
};
LOBOLE_RESULT(ReactionCaseRemoved, removed)

} // namespace remote
