// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// Where an assembly comes to rest under its springs
// (docs/assemblies/README.md#the-rest-pose): the free degrees of freedom --
// the mate values nothing drives, holds or fixes, independent of each other
// round every loop -- settle where the springs, gravity and stated loads
// balance. A motion study is kinematic and a spring moves nothing in it;
// this is the step that lets one.
//
// The coordinates are the mate solver's own joint coordinates, each held as
// a configuration holds a mate while assembly::Solve places the rest. The
// generalised force on each is the virtual work of every load
// reactions::Prepare collects (each body's weight, the stated loads, each
// spring's force along its line), read off the poses a small step either
// side. The rest is the potential energy's minimum, found by a damped
// Newton iteration on those forces. A damper carries nothing at rest and
// takes no part.
//
// Pure: the document handed in is not changed. Errors are refusals
// (std::runtime_error), worded for the caller.

#include "core/AssemblySolve.h"
#include "core/MateReactions.h"
#include "core/Occurrence.h"

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace equilibrium {

// A mate value held while the rest is found: a motion study's driver at a
// sample, its holds. Radians or mm, the DOF's own unit.
struct Pin {
  uint64_t mate = 0;
  MateDof dof = MateDof::Rotation;
  double value = 0.0;
};

struct Coordinate {
  uint64_t mate = 0;
  std::string name; // the mate's
  MateDof dof = MateDof::Rotation;
  double start = 0.0; // where it stood (rad or mm)
  double value = 0.0; // at rest
  // What is left on it at rest: N*mm (a turn) or N (a slide), positive
  // driving the value up.
  double forceLeft = 0.0;
  // d(-force)/d(value) at rest, the diagonal of the stiffness: N*mm/rad or
  // N/mm.
  double stiffness = 0.0;
};

struct SpringAt {
  uint64_t spring = 0;
  std::string name;
  double lengthMm = 0.0;
  double forceN = 0.0; // positive pushing its ends apart
  // A torsion spring's instead: its mate's angle (radians) and its moment
  // (N*mm, positive driving the angle up).
  bool torsion = false;
  double angleRad = 0.0;
  double momentNmm = 0.0;
};

struct Result {
  std::vector<Coordinate> coordinates;
  std::vector<SpringAt> springs;
  // The worst generalised force left, as a fraction of the loads' own scale
  // (each load's size times how far its point moves per unit of the
  // coordinate, summed).
  double residual = 0.0;
  int iterations = 0;
  int solves = 0;
  int dampers = 0; // left out: they carry nothing at rest
  // Every top-level occurrence's placement at rest.
  std::vector<std::pair<uint64_t, glm::dmat4>> worlds;
  // Every mate's values at rest, the ones a loop closed with included: what
  // ApplyRest writes, so a solve after finds the loop closed there.
  struct MateAt {
    uint64_t mate = 0;
    double rotation = 0.0, offset = 0.0, dx = 0.0, dy = 0.0;
    glm::dquat ballRotation{1.0, 0.0, 0.0, 0.0};
  };
  std::vector<MateAt> mates;
};

// The rest of `asmDoc` under `request` (as mate_reactions reads it: loads,
// gravity, acceleration_g, and `hold`, mates whose free DOF are held where
// they stand) with `pins` held at their values. `mass` as reactions::Prepare
// takes it. Refuses, naming the coordinate or spring:
//   - what reactions::Prepare refuses (nothing fixed, a flexible placement,
//     a mate in error, a relation that is not linear);
//   - a ball or planar mate that moves and is not held;
//   - no free degree of freedom;
//   - nothing acting on the free ones (no spring, weight or load);
//   - a coordinate nothing stiffens at rest (neutral), or a balance that is
//     a maximum with no stable rest found from it;
//   - a slide that runs away with nothing to stop it (unbounded);
//   - a load the springs can't hold: the rest drives a coordinate onto its
//     limit, or a spring solid, past its maximum or outside its table;
//   - no rest within the iteration budget.
Result Settle(const AssemblyDocument& asmDoc,
              const assembly::PartResolver& parts,
              const assembly::AssemblyResolver& asms,
              const reactions::Request& request,
              const assembly::AssemblyMass* mass,
              const std::vector<Pin>& pins = {});

// Writes the rest into `asmDoc`'s mates (each its own value, not a hold;
// round a loop every mate's, so the loop closes where it rested): the
// caller solves after, and the assembly stands at rest.
void ApplyRest(AssemblyDocument& asmDoc, const Result& rest);

// The rest at every sample of `study`: its driver held at the sample's
// value, its holds and configuration as a run applies them, the free DOF
// settling from the last sample's rest (the first walked there from where
// the assembly stands at the study's step). A sample that does not settle
// carries the refusal, and the next starts from the last rest found.
// Refuses what Settle refuses before the first sample, and a study that
// cannot run (motion::WhyNot) or names a flexible placement.
struct SampleRest {
  size_t sample = 0;
  double driver = 0.0; // radians or mm
  std::optional<Result> rest;
  std::string refused;
};
std::vector<SampleRest> SettleOver(const AssemblyDocument& asmDoc,
                                   const assembly::PartResolver& parts,
                                   const assembly::AssemblyResolver& asms,
                                   const reactions::Request& request,
                                   const assembly::AssemblyMass* mass,
                                   const MotionStudy& study);

} // namespace equilibrium
