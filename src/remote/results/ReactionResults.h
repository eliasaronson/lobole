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
  std::optional<bool> unloaded;
};
LOBOLE_RESULT(MateReactionRow, mate, name, type, point_mm, force_n, moment_n_mm,
              force_magnitude_n, moment_magnitude_n_mm, axial_n, shear_n,
              torque_n_mm, bending_n_mm, on_a, on_b, indeterminate, held,
              relation, unloaded)

// A force and a moment about the assembly's origin, N and N*mm.
struct ReactionTotal {
  std::array<double, 3> force_n;
  std::array<double, 3> moment_n_mm;
};
LOBOLE_RESULT(ReactionTotal, force_n, moment_n_mm)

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
};
LOBOLE_RESULT(ReactionPose, sample, driver, mates, applied, ground, residual_n,
              residual_n_mm, determinate, shared_among)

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
  std::optional<std::string> driver_unit;
  std::vector<ReactionPose> poses;
  std::optional<std::vector<MateReactionWorst>> worst;
};
LOBOLE_RESULT(MateReactionsAnswer, study, driver_unit, poses, worst)

} // namespace remote
