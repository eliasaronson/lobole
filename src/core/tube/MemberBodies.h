// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// Which bodies of a part are lengths of tube, and WHERE each one runs
// (docs/tube/README.md#where-a-copy-runs).

#include "cad/CADKernel.h"
#include "core/BentPath.h"
#include "core/Feature.h" // Body

#include <glm/glm.hpp>

#include <cstdint>
#include <string>
#include <vector>

class CurveFeature;
class Document;
class PipeFeature;

namespace tube {

// One length of tube in a body, along the path its metal is on. A Pipe's own
// body runs on that Pipe's path; a mirror's or a pattern's copy on the path
// moved as the copy was; a half tube fused in line with its reflection on
// the two halves' path as one.
struct TubeLength {
  std::vector<glm::dvec3> points; // the corners, as a bent path's
  CADShape path;                  // the centreline
  std::vector<bentpath::Bend> bends;
  double length = 0.0;
  // The features it came through: its Pipe, then each Pattern that copied
  // it or fused it to its copy, as a Cope may name any of them.
  std::vector<uint64_t> through;
};

// One body of `doc` that is tube: the body, the Pipe its provenance leads
// back to (through a Cope, which leaves the member's own Pipe in place, a
// Pattern, a Split or a Boolean), and the bent path that Pipe was swept
// along. A body that leads to no Pipe, or to one on a sketch or a spline, is
// not a member, and neither is a ghost. The one walk the cut list and a beam
// model share (fem::beam::MembersOfPart), so the two cannot disagree on what
// a member is.
struct MemberBody {
  const Body* body = nullptr;
  const PipeFeature* pipe = nullptr;
  const CurveFeature* curve = nullptr;
  // One, unless the body is copies of the Pipe fused at an angle (two braces
  // meeting on the mirror plane).
  std::vector<TubeLength> lengths;
  // Why the body is not `lengths` and nothing else, naming it and the
  // feature: a Split's piece, two Pipes in one solid, copies that cross, or
  // metal that is not on the path at all. "" when it is. A body with a
  // problem still has one length, the likeliest.
  std::string problem;
};
[[nodiscard]] std::vector<MemberBody> MemberBodies(const Document& doc);

// Why `body`, which is not a member, is a tube all the same: one a Derived
// brought in from another part, or a Template made, whose path this part
// does not have. "" for any other body.
[[nodiscard]] std::string TubeWithoutAPath(const Document& doc,
                                           const Body& body);

} // namespace tube
