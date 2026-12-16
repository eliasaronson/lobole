// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// The seats a range search asks once
// (docs/assemblies/README.md#a-seat-is-asked-once): what a body's geometry
// proves about a pair of bodies seated by design, so a pose the exact check
// would answer as it answered another -- or that cannot clash at all -- is
// not asked again. A pin turning in its bore, a rocker on its bearing, a
// spherical bearing's ring tilting in its race.
//
// Everything here reads the shapes and writes nothing to them; it is asked
// on one thread, before the booleans start. Internal to src/core: the range
// search (MateRange.cpp) and its tests read it.

#include <glm/glm.hpp>

struct Body;

namespace motion::seats {

// A body that turning about one axis leaves as it is: the axis, in the
// body's own coordinates (its shape's, location included). `ok` false for
// any other body.
struct Revolution {
  bool ok = false;
  glm::dvec3 o{0.0}, u{0.0, 0.0, 1.0};
};

// Whether `body` is a solid of revolution, and about what. Every face is a
// plane square to one axis or a cylinder, cone, torus, sphere or surface of
// revolution about it, and every edge a circle about it square to it, a
// seam or degenerate -- so every face is a whole turn of a band, and the
// solid is one. A face that is part of a turn ends on some other edge and
// fails it; so does a mesh body, which has no faces, and a snap nose, which
// is not coaxial. The designed overlaps a face carries (a thread region, a
// ring grip, a fit band) are coaxial spans of that face, and turn with it.
[[nodiscard]] Revolution RevolutionOf(const Body& body);

// Whether B standing at `now` in A's frame (A's inverse world times B's) is
// the question it was at `kept`: the same pose after A turned about its own
// axis and B about its own (either only when that body is a solid of
// revolution). B's axis -- or, B not one, B's frame -- must land where it
// stood at `kept`, after the one turn about A's axis that brings it there,
// to within the exact cache's tolerance on a relative pose (1e-9 mm).
[[nodiscard]] bool SameUpToTurns(const glm::dmat4& kept, const glm::dmat4& now,
                                 const Revolution& a, const Revolution& b);

// A body that lies wholly within a ball: the centre of one of its
// spherical faces, in its own coordinates, and the furthest any point of
// it is from there. Bounded face by face, never sampled: a spherical face
// about that centre reaches its radius; a plane, cylinder or cone face lies
// within the hull of its edges (every point of it is on a straight segment
// of it between two of its edges); a circle's furthest point is
// closed-form, a line's is an end. Any other face, and a mesh body, is no
// ball. The ball of the biggest spherical face is the one asked.
struct Ball {
  bool ok = false;
  glm::dvec3 c{0.0};
  double r = 0.0;
};
[[nodiscard]] Ball BallOf(const Body& body);

// Whether `body` keeps out of the open ball of `r` about `c` (its own
// coordinates): its distance from `c` is at least `r`, less the kernel's
// confusion distance, and `c` is not inside it. A ball of no more than `r`
// about `c` then turns any way inside it and never clashes with it.
[[nodiscard]] bool SocketClear(const Body& body, const glm::dvec3& c, double r);

// How near a ball's centre must land to its socket's, mm. Not the 1e-9 of
// a pose that is the same question: a ball mate's centre is solved to a
// few hundred-thousandths of a millimetre (1.3e-5 mm on the FS car's rod
// ends), and every step of it then missed. Off by this, the ball reaches
// into its socket by no more than this, a tenth of the exact contact
// check's fuzz (1e-3 mm, Measure.cpp's kContactFuzz: "far below any
// interference a designer could intend"), which that check calls seated.
inline constexpr double kCentreTolerance = 1e-4;

} // namespace motion::seats
