// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// A mate's range from where the parts first collide
// (docs/assemblies/README.md#finding-a-mates-range): one DOF of a revolute,
// slider or cylindrical mate driven each way from where it stands, the
// assembly re-solved at every step by the real solve (so what a relation or
// a loop moves, moves), until a pair the motion moved collides, the solve
// fails, or the travel runs out. Box first, then the collision meshes, the
// exact boolean only to confirm and to bisect to the first touch.
//
// Pure: the assembly and its resolvers in, an answer out; the document is
// not touched. A worker may run it on copies, as a motion run does.

#include "core/AssemblySolve.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"

#include <glm/glm.hpp>

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace motion {

struct RangeAsk {
  uint64_t mate = 0; // a mate of this document (not inside a placement)
  MateDof dof = MateDof::Rotation;
  // The step, rad or mm; 0 derives it (RangeResult::step says how).
  double step = 0.0;
};

// Two bodies' parts: a top-level occurrence and, inside a flexible
// placement, the inner occurrence (0 = the occurrence as a whole).
struct RangePair {
  uint64_t a = 0, aInner = 0, b = 0, bInner = 0;
  std::string aName, bName;
  // The exact overlap: at the first clashing value for the pair that ends
  // a direction, at the start pose for an excluded one.
  double volume = 0.0;    // mm3
  glm::dvec3 centroid{0}; // world mm
};

struct RangeEnd {
  enum class State {
    Free,     // nothing collided within the bound
    Collides, // `pair` first touches between `value` and `clashAt`
    Locked,   // the solve fails past `value` (a loop that cannot close)
    Limit,    // another mate reaches its own limit past `value`
  };
  State state = State::Free;
  // Collides: the last value found clear; Locked and Limit: the last value
  // that solves; Free: the start plus the bound. Rad or mm, the mate's own
  // value (not a travel from the start).
  double value = 0.0;
  double clashAt = 0.0; // Collides: the first value found clashing
  RangePair pair;       // Collides
  std::string why;      // Locked, Limit: what the solve said, by mate name
  size_t steps = 0;     // steps taken this way
};

struct RangeResult {
  std::string error; // a refusal; empty = searched
  bool cancelled = false;
  bool turns = true; // a rotation (rad) or an offset (mm)
  double start = 0.0;
  // The step, the bound each way and the bisection's resolution, in the
  // DOF's unit; how they were derived: the fastest point of the moving
  // parts moves `rateMm` per unit of the DOF, and the thinnest body that
  // moves or can be reached is `thinMm` across.
  double step = 0.0, bound = 0.0, resolution = 0.0;
  bool stepStated = false;
  double rateMm = 0.0, thinMm = 0.0;
  RangeEnd up, down; // toward + and toward -
  // Pairs already overlapping where the mate stands: left out of the
  // search, so a standing clash does not end it at zero.
  std::vector<RangePair> excluded;
  std::vector<std::string> moving; // the parts the DOF moves, by name
  // What it cost.
  size_t solves = 0, pairsScreened = 0, meshChecks = 0, exactChecks = 0;
  // Pairs a seat answered with no boolean (and, once known, no mesh): a
  // pose already found clear, the same up to the two bodies' own turns, or
  // a ball in its socket (docs/assemblies/README.md#a-seat-is-asked-once).
  size_t exactReused = 0;
  double seconds = 0.0;
};

// Why the range of `mate`'s `dof` cannot be searched, or empty. `dof`
// unset takes the one DOF a revolute or a slider has, and is refused for a
// cylindrical, which has two; `resolved` gets the one taken. Refused: a
// mate that is not there, a type other than revolute, slider and
// cylindrical (naming those), a DOF its type does not free, and whatever
// keeps a motion study from driving it.
std::string WhyNotRange(const AssemblyDocument& asmDoc, uint64_t mate,
                        std::optional<MateDof> dof,
                        const assembly::AssemblyResolver& assemblies,
                        MateDof* resolved = nullptr);

// The search. `meshes` as motion::Run's: pre-filled by a caller on a worker
// thread, since tessellating is the one step that mutates a shape.
RangeResult FindRange(const AssemblyDocument& asmDoc,
                      const assembly::PartResolver& parts,
                      const assembly::AssemblyResolver& assemblies,
                      const RangeAsk& ask,
                      const std::function<bool()>& cancelled = nullptr,
                      const std::function<void(double)>& progress = nullptr,
                      MeshCache* meshes = nullptr);

// One end as a line: "clear to 77.3° (Arm hits Stop)", "free", ...
std::string RangeEndText(const RangeResult& r, const RangeEnd& e);

} // namespace motion
