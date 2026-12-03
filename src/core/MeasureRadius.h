// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/ElementMap.h"

#include <glm/glm.hpp>

#include <cstddef>
#include <expected>
#include <optional>
#include <string>
#include <vector>

struct Body;

namespace Measure {

// The sharpest convex turn of a body's surface
// (docs/inspect/README.md#edge-radius): a rule such as "every forward-facing
// edge rounded to at least 3 mm" asks for it. A rounded edge is a FACE in
// the B-Rep (a fillet's cylinder, a torus, a spline), whose radius is its
// least principal radius of curvature; a sharp edge, two faces meeting at
// an angle, has radius 0. So the reading is the least convex radius over
// the faces, sampled on a grid inside each, and 0 at any convex edge that
// is not tangent (BRepOffset_Analyse, 1 degree). Concave curvature -- a
// hole, an inside fillet -- turns the surface the other way and is not an
// edge: it is not counted.
//
// With `facing`, only where the surface faces that way counts: a face's
// sample whose outward normal is within `withinDeg` of it, an edge's sample
// whose two faces' mean normal is. With `awayFrom` instead, the way differs
// from place to place: from that point to the sample, or, with `awayAxis`,
// from the line through it along that axis, square to the line -- the
// outside of a panel that wraps round a cockpit, or of a ring.
struct RadiusQuery {
  std::optional<glm::dvec3> facing; // unit
  std::optional<glm::dvec3> awayFrom;
  std::optional<glm::dvec3> awayAxis; // unit; only with awayFrom
  double withinDeg = 90.0;
};

struct RadiusReport {
  bool found = false; // something convex faced the way asked
  double radiusMm = 0.0;
  bool sharp = false; // the least is a sharp edge (radius 0)
  glm::dvec3 at{0.0}, normal{0.0};
  std::string body;            // the body's name
  int faceIndex = -1;          // the face (TopExp_Explorer order), or
  int edgeIndex = -1;          // the edge (TopExp::MapShapes order)
  ElementRef element;          // its stable name, when the body names it
  size_t faces = 0, edges = 0; // examined
};

// Over every body that is not a reference. An error when there is no
// B-Rep face to examine.
std::expected<RadiusReport, std::string>
MinConvexRadius(const std::vector<Body>& bodies, const RadiusQuery& query);

} // namespace Measure
