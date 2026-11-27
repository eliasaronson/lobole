// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// How big a thing is along its OWN axes rather than the world's
// (docs/inspect/README.md#sections, docs/inspect/README.md#mass-properties):
// the smallest rectangle round a section's outline, and a box along a
// body's principal axes. A part lying at 30 degrees, or a scan imported at
// whatever angle the scanner held it, reads its own length from either
// without being turned by hand first.

#include "core/Feature.h"
#include "core/MassProps.h"

#include <glm/glm.hpp>

#include <array>
#include <optional>
#include <string>
#include <vector>

namespace Measure {

// The smallest-area rectangle enclosing `points` (rotating calipers on their
// convex hull). `length` is its long side, `longDir` that side's unit
// direction, with angle(longDir) in [0, 180) degrees from +x; `center` its
// middle. Of rectangles whose areas agree within `tieRelative` of the
// smallest, the one whose long side makes the smallest angle with +x (a
// square: the smallest angle modulo 90) -- so a circle, whose every
// rectangle is the same, answers the same one each time. nullopt with no
// points.
struct Rect2 {
  double length = 0.0, width = 0.0;
  glm::dvec2 center{0.0};
  glm::dvec2 longDir{1.0, 0.0};
  double angleDeg = 0.0;
};
std::optional<Rect2> MinAreaRect(const std::vector<glm::dvec2>& points,
                                 double tieRelative = 1e-9);

// The extents of a plane's cut through `bodies`: the smallest rectangle
// round every loop of it, in the plane's own axes (mesh::PlaneAxes: u x v =
// the normal), and -- given `direction`, projected into the plane -- the
// extent along that direction and across it. A mesh body's slice is exact
// to its triangles, open or closed; a B-Rep's section edges are sampled to
// within 1e-6 of the bodies' size, inside the true curve
// (`chordMm`). nullopt when the plane cuts nothing.
struct SectionExtents {
  glm::dvec3 u{1, 0, 0}, v{0, 1, 0}; // the plane's axes
  double length = 0.0, width = 0.0;  // mm
  double angleDeg = 0.0;             // the long side from u toward v
  glm::dvec3 longAxis{1, 0, 0};      // the long side, world
  glm::dvec3 center{0.0};            // world, on the plane
  double chordMm = 0.0;              // 0: exact (meshes only)
  struct Along {
    glm::dvec3 direction{1, 0, 0}; // unit, in the plane
    double extent = 0.0;           // mm, along it
    double across = 0.0;           // mm, in the plane at right angles
  };
  std::optional<Along> along;
};
std::optional<SectionExtents>
SectionExtentsOf(const std::vector<Body>& bodies, const glm::dvec3& origin,
                 const glm::dvec3& normal,
                 const std::optional<glm::dvec3>& direction = std::nullopt);

// `direction` projected into the plane of `normal`, unit; "" or why it
// cannot be (zero, not finite, or along the normal).
std::string InPlaneDirection(const glm::dvec3& direction,
                             const glm::dvec3& normal, glm::dvec3& out);

// A box along a body's own axes (docs/inspect/README.md#the-oriented-box).
// The axes are the principal axes of the volume's inertia, the one
// mass_properties reports; the sizes are measured along them, exactly (a
// B-Rep's tight box in that frame, a mesh's vertices). When two principal
// moments agree within kDegenerateMoments of the largest the axes in their
// plane are not the body's (a square or round section), so they are taken
// from the smallest rectangle round the body seen along the third axis;
// when all three agree (a cube, a sphere), the first axis is the world
// axis -- Z, then Y, then X -- that gives the smallest box, and the other
// two the smallest rectangle round the body seen along it. `axesFrom` says
// which: "inertia", "inertia_and_outline" or "world_and_outline".
struct OwnAxesBox {
  glm::dvec3 size{0.0}; // mm, largest first
  std::array<glm::dvec3, 3> axes{glm::dvec3(1, 0, 0), glm::dvec3(0, 1, 0),
                                 glm::dvec3(0, 0, 1)};
  glm::dvec3 center{0.0}; // world
  std::string axesFrom;
};
inline constexpr double kDegenerateMoments = 1e-2;

// One body of a box: its geometry placed at `world`, and its unit-density
// volume, centre and inertia about that centre (Measure::BodyMass's) in the
// body's own frame.
struct BoxPiece {
  const Body* body = nullptr;
  glm::dmat4 world{1.0};
  double volume = 0.0;
  glm::dvec3 centre{0.0};
  glm::dmat3 inertia{0.0};
};
BoxPiece PieceOf(const Body& body, const BodyMass& mass,
                 const glm::dmat4& world = glm::dmat4(1.0));
// nullopt when nothing in `pieces` has a volume or a surface.
std::optional<OwnAxesBox> OwnAxesBoxOf(const std::vector<BoxPiece>& pieces);

} // namespace Measure
