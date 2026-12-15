// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// A bent tube's centreline as a bender makes it: straights between corner
// points, each corner turned on a former of one radius -- line-arc-line,
// exactly (docs/tube/README.md#members-and-their-paths). The plan is pure
// arithmetic, no kernel: the Curve3D `bent_path` builds its wire from it, and
// a rigid route (core/RouteSolve.h) reads its length, bends and straights
// from the same numbers without building anything
// (docs/assemblies/routing.md#rigid-routes).

#include <glm/glm.hpp>

#include <optional>
#include <string>
#include <vector>

namespace bentpath {

// One bend: the schedule a shop bends from, and what a check reads.
struct Bend {
  glm::dvec3 corner{0.0};
  double angleDeg = 0.0;       // how far the tube turns at this corner
  double radius = 0.0;         // the former's radius (the centreline's)
  double straightBefore = 0.0; // free length before it, mm
  double rollDeg = 0.0;        // rotation about the tube from the last bend
};

// One piece of the centreline, in order: a straight from `a` to `b`, or an
// arc from `a` through `mid` to `b`.
struct Piece {
  bool arc = false;
  glm::dvec3 a{0.0}, b{0.0}, mid{0.0};
  double length = 0.0;
};

// The step a sampled arc takes (radians): a rigid route's run samples each
// arc at least this finely and each straight at its two ends
// (core/RouteSolve.cpp), so on a run of one former's radius a chord longer
// than one step is a straight.
constexpr double kArcSampleRad = 0.05;

struct Plan {
  std::vector<Piece> pieces;
  std::vector<Bend> bends;
  double length = 0.0; // the centreline's, mm
};

// The path through `points` on a former of `radius`, or nullopt with `why`
// naming what cannot be bent: fewer than two distinct points, a radius that
// is not positive, a corner that doubles back, a straight too short for the
// bends at its ends (which pair, and by how much). Points on a line between
// two corners are no corner.
std::optional<Plan> Build(const std::vector<glm::dvec3>& points, double radius,
                          std::string* why = nullptr);

} // namespace bentpath
