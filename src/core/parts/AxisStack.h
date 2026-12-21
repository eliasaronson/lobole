// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/Feature.h" // Body

#include <glm/glm.hpp>

#include <string>
#include <vector>

// What an axis passes through
// (docs/parts/README.md#deriving-a-fastener-from-a-hole).
//
// A fastener's length is not typed, it is derived — from the stack the hole
// runs through. That means asking a question no other part of this codebase
// asks: starting at a hole's rim and travelling down its axis, what solids do
// I enter and leave, and where?
//
// The answer is deliberately a DECOMPOSITION rather than a single number,
// because the awkward cases are the point. A gap between two plates is either
// an unmodelled gasket or the floating mount plate that cost a dogfooding
// round, and nothing in the geometry distinguishes them — so the caller is
// handed both plates and the gap between them and says so in its summary,
// rather than quietly adding 3 mm to a screw. Reporting the shape of the stack
// is what makes a mistake visible; guessing at it is what hides one.
namespace parts {

// One solid the axis passes through, in ray order. `enter` and `exit` are
// distances along the ray from its origin, in millimetres.
struct StackSegment {
  std::string part; // display name, for the summary
  uint64_t partId = 0;
  // Which PLACEMENT of that part, so a caller can attach something to the one
  // it actually passed through. `partId` cannot answer that: a stack of two
  // identical plates is one part twice.
  uint64_t occurrence = 0;
  double enter = 0.0;
  double exit = 0.0;
  // ...and the occurrences below `occurrence` down to it: in a sub-assembly
  // that places one part twice, the root and the part name two leaves.
  std::vector<uint64_t> innerIds;
  [[nodiscard]] double thickness() const { return exit - enter; }
};

// One placed body to traverse: its shape and where the assembly puts it.
struct PlacedBody {
  const Body* body = nullptr;
  glm::dmat4 world{1.0};
  std::string part;
  uint64_t partId = 0;
  uint64_t occurrence = 0;
  std::vector<uint64_t> innerIds; // the leaf below `occurrence`
};

// Every solid the fastener passes through, ordered by distance from `origin`
// along `direction`, for at most `maxDist`.
//
// `holeRadius` is the crux, and the first version of this got it wrong. A ray
// straight down the hole's axis hits NOTHING — the hole is a void, and every
// plate the screw goes through has one on that line, by construction. The
// material a screw spans is beside the hole, not on it.
//
// So the probe is a small BUNDLE of rays parallel to the axis, offset just
// outside the bore wall, and each body's segment is the union of what they
// find. Four of them rather than one, because a hole near a part's edge or
// through a boss can have material on some sides and not others, and a single
// offset ray would report a plate as absent because it happened to point at
// the thin side.
//
// A plate whose hole does NOT line up still shows up, at its full thickness —
// the bundle finds material where the bore should have been. That is what lets
// the caller say "the hole in Bracket is off this axis" rather than silently
// producing a bolt through solid metal.
//
// The rays are transformed into each body's local frame rather than each body
// into world space: the placements are rigid, so the distances are the same
// either way and this copies no geometry.
//
// The work is bounded by the LINE, not the body
// (docs/parts/README.md#fitting-a-fastener-what-the-axis-crosses): each ray
// is cast at the faces its line passes (CADShape::FacesNearLine), and what is
// material between the crossings is read off those crossings when they
// alternate cleanly in and out along the whole line. A line they do not
// settle (a tangent, a crossing on an edge, an odd count) is read solid by
// solid, and a classifier is built only for a solid whose own crossings do
// not settle it (the whole body when it is one solid).
[[nodiscard]] std::vector<StackSegment>
TraverseAxis(const std::vector<PlacedBody>& placed, const glm::dvec3& origin,
             const glm::dvec3& direction, double holeRadius, double maxDist);

// What TraverseAxis and BoresOnAxis have done since the process started, on
// every thread: the faces their lines were cast at, and the faces of the
// shapes they built solid classifiers on. A test reads the difference across
// one call.
struct AxisWork {
  size_t facesCast = 0;
  size_t facesClassified = 0;
};
[[nodiscard]] AxisWork AxisWorkSoFar();

// WHERE THE JOINT ENDS — the one answer both deriving a fastener and checking
// one have to agree on.
//
// They did not. `fit_fastener` stopped at the floor of a blind hole, which is
// what a grip is; `check_fasteners` re-derived from the probed stack alone and
// counted the material BELOW the hole as more joint. An 80 mm block with a 25
// mm blind hole under a 20 mm plate came back as a 45 mm grip from one and an
// 80 mm stack from the other, with nothing happening in between, so every
// blind-hole joint in a model read as too short by exactly the material under
// its hole (docs/parts/README.md#deriving-a-fastener-from-a-hole).
//
// Both callers already hold both traversals; only one of them was using the
// second. Taking the answer from here means they agree by construction rather
// than by two pieces of code being written carefully.
//
// `stack` is the PROBED traversal (the bundle offset outside the bore: plate
// thicknesses). `onAxis` is the traversal straight down the axis, which finds
// only what actually STOPS a screw — a blind hole's floor, or a plate whose
// hole does not line up. `truncate` is a caller's own bound (a far-end pick,
// or the far face of the joint's own nut), or 0 for none.
// `threadEnd` is where the THREAD a screw of this size engages comes to an
// end, or 0 for none: a screw in a tapped hole is held by that thread, and
// what the axis meets past it belongs to somebody else. Without it a tapped
// BOSS — a bore that runs out into open air with the far wall of the part
// beyond it — re-derived as a much longer joint ending in that wall, and a
// correct screw was reported as having no thread in a part it does not touch
// (docs/parts/README.md#deriving-a-fastener-from-a-hole).
//
// `maxSpan` is the longest screw of this size that is made (0 for no bound).
// A gap along the axis longer than that is not part of any joint such a
// screw could make: the joint ends at the near side of it. Without it a
// bolt through a pan/tilt yoke's base, whose line carries on 200 mm up
// through the air into the camera, was sized to reach the camera and its
// nut refused as "a blind hole".
struct JointExtent {
  double end = 0.0;   // how far down the axis the joint reaches, in mm
  bool blind = false; // it stopped ON material, not in daylight
};
[[nodiscard]] JointExtent JointEnd(const std::vector<StackSegment>& stack,
                                   const std::vector<StackSegment>& onAxis,
                                   double truncate, double threadEnd = 0.0,
                                   double maxSpan = 0.0);

// Where the first thread of `designation` on this axis ENDS, measured from
// `origin` along `dir`, or 0 when the axis enters none. Internal threads
// only: an external one is the screw's own.
[[nodiscard]] double ThreadEndAlong(const std::vector<PlacedBody>& placed,
                                    const glm::dvec3& origin,
                                    const glm::dvec3& dir,
                                    const std::string& designation);

// The segment a distance down the axis lands in, or null when it falls in a
// gap between two of them (which is a real answer: something solid sits on
// the axis clear of every plate the hole passes through).
[[nodiscard]] const StackSegment*
SegmentAt(const std::vector<StackSegment>& stack, double distance);

// Where the material `seg` is part of begins: `seg.enter`, carried back
// through the segments of the same placement that abut it. A part of several
// bodies is one segment a body -- a hub's bolting ring and the flange under
// it -- and a screw threaded through the ring into the flange is that many
// millimetres into the HUB, not the 2 it reaches into the flange; a hole
// whose floor is the flange's face is a blind hole in the hub, not "no hole
// on this axis" (docs/parts/README.md#deriving-a-fastener-from-a-hole).
[[nodiscard]] double PartEnter(const std::vector<StackSegment>& stack,
                               const StackSegment& seg);

// A hole whose wall stands on a screw's axis, as `check_fasteners`'
// `misaligned` finding reads it
// (docs/parts/README.md#checking-placed-fasteners): a bore a Hole drilled
// (the body's HoleMark), or any cylindrical wall with the material outside
// it that goes all the way round (a slot's half-round end is not one);
// parallel to the axis within 1 degree, crossing (0, maxDist) along it, its
// own axis within its radius plus `reach` of the screw's -- close enough
// that the shank runs into the hole or into its wall.
struct BoreOnAxis {
  std::string part; // the placement's path, as a StackSegment names it
  uint64_t partId = 0;
  uint64_t occurrence = 0;
  std::string feature;            // the Hole; empty for a hole no Hole drilled
  double diameter = 0.0;          // the wall's, as modelled
  bool tapped = false;            // a Hole's tapped fit or internal ThreadMark
  std::string thread;             // thread designation when tapped ("M6")
  double offset = 0.0;            // mm between the bore's axis and the screw's
  double enter = 0.0, exit = 0.0; // the bore's span along the screw's axis
};
[[nodiscard]] std::vector<BoreOnAxis>
BoresOnAxis(const std::vector<PlacedBody>& placed, const glm::dvec3& origin,
            const glm::dvec3& direction, double maxDist, double reach);

// Which face of a part's bodies the axis enters or leaves an interval at, in
// the part's own frame. Used to anchor a drilled Hole on a planar entry face,
// check face boundary clearances, and refuse sheet-metal bends.
struct AxisFaceHit {
  int bodyIndex = -1;
  int faceIndex = -1;
  uint64_t createdBy = 0;
  std::string elementName;
  bool planar = false;
  glm::dvec3 localNormal{0.0}; // outward unit normal at the crossing
  glm::dvec3 localPoint{0.0};  // crossing point on the face
  double distance = 0.0;       // along the ray from `localOrigin`
  bool isBend = false;         // crosses a recorded BendRegion
};
void RayIntervalFaces(const std::vector<Body>& bodies,
                      const glm::dvec3& localOrigin, const glm::dvec3& localDir,
                      double enter, double exit, double probeRadius,
                      AxisFaceHit* outEntry, AxisFaceHit* outExit);

} // namespace parts
