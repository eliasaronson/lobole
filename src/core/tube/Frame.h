// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/tube/Check.h" // Bend, Violation, CheckResult

#include <glm/glm.hpp>

#include <array>
#include <functional>
#include <string>
#include <vector>

// Is this frame a TRUSS? (docs/tube/README.md#checks)
//
// Every other check in this build is per-PROCESS — check_sheet_metal,
// check_tube, check_fasteners, check_fits — and none of them is structural.
// So a Formula Student chassis was built with no diagonal at all across the
// 570 mm between its bulkhead support and its front hoop, and nothing said
// so; finding it took a Python script written by hand.
//
// Questions answered on the member GRAPH rather than on geometry: is every
// member welded to something at both ends, does any joint land on a
// neighbour's bend, and is any bay a quadrilateral with nothing across it. A
// four-bar loop carries its load by BENDING its welds, which is the one
// thing a space frame exists not to do. And is every NODE buildable: where
// three or more ends meet, one member must run through (or be capped across
// it) with the others coped to it — a mitre is a plane between TWO tubes,
// and a member mitred to several at one end keeps a fin no plane reaches —
// and no coped end may run on past the neighbour it is coped to.
//
// What it cannot answer is stiffness. That is a beam model's question, and
// this build has only tet10 solids — so `notChecked` says so rather than
// letting an empty `violations` read as "this frame is stiff".
namespace tube {

// One member as the frame sees it: where its metal runs, how thick it is,
// and the corners it is bent round.
struct FrameMember {
  std::string name;
  std::vector<glm::dvec3> centreline; // sampled, in order along the member
  double outerDiameter = 0.0;
  std::vector<Bend> bends;
  std::vector<glm::dvec3> corners; // one per bend, same order
  // The joints the part's Cope features cut on this member, by neighbour
  // name: `copedTo` its fishmouths, `mitredTo` its mitres. Empty when the
  // caller has no Copes to read (the frame is then judged on geometry).
  std::vector<std::string> copedTo;
  std::vector<std::string> mitredTo;
  // The member's DESIGN path, sampled, unclipped: what its joints are found
  // on (FindJoints). Empty = `centreline`, which a caller with no path of
  // its own (a test of bare geometry) gives instead.
  std::vector<glm::dvec3> path;
};

// Where two members meet, found on their PATHS, not their metal
// (docs/tube/README.md#the-joint-graph). The Copes state the topology:
// `against` lands a member's end on the neighbour's side, `mitre` meets two
// ends. A joint is the closest approach of the two paths near the joined
// end(s); an end no Cope joins joins the nearest path within one OD of it
// (end to PATH, never end to end), else it is unattached. Clipped metal is
// the wrong thing to measure: a member coped onto a neighbour at a shallow
// angle stops 43 mm short of its node at 33 degrees, and a node found from
// the metal leaves the diagonal hanging.
struct FrameJoint {
  enum class Kind { Cope, Mitre, Near };
  Kind kind = Kind::Near;
  size_t a = 0, b = 0;       // member indices: a's END meets b
  int endA = 0;              // 0 = a's start, 1 = its end
  double sa = 0.0;           // arc length along a's path where it meets b, mm
  double sb = 0.0;           // ... and along b's
  glm::dvec3 pa{0.0};        // the closest approach on a's path
  glm::dvec3 pb{0.0};        // ... and on b's
  double eccentricity = 0.0; // |pa - pb|, mm: how far the paths miss
};
const char* FrameJointKindName(FrameJoint::Kind kind);

struct FrameJoints {
  std::vector<FrameJoint> joints;
  // Ends that meet nothing: {member, 0 start / 1 end}, with how far the
  // nearest other path is (mm; infinity when there is no other member).
  struct Loose {
    size_t member = 0;
    int end = 0;
    double nearest = 0.0;
  };
  std::vector<Loose> unattached;
  // Per member: its path's length and the span of it between its end
  // joints ([0, length] at an end that meets nothing). A mitred end is
  // drawn long past its node; the part past it carries nothing.
  std::vector<double> length;
  std::vector<std::array<double, 2>> span;
};

// The joint graph of `members` (each one's `path`, or its `centreline`).
[[nodiscard]] FrameJoints FindJoints(const std::vector<FrameMember>& members);

// Which of `named` -- the copies of one neighbour a Cope names, by index --
// are at `member`'s own ends: those whose axis comes within the two radii of
// an end's, or where none does, the nearest (an eccentric joint). A lone
// neighbour is the one it names, wherever it is.
[[nodiscard]] std::vector<size_t>
AtItsEnds(const FrameMember& member, const std::vector<size_t>& named,
          const std::function<const FrameMember*(size_t)>& at);

// The point at arc length `s` along `line` (clamped to its ends).
[[nodiscard]] glm::dvec3 PointAlong(const std::vector<glm::dvec3>& line,
                                    double s);

// Checks the frame. `members` may be a single part's members or an
// assembly's — this cares only about where the metal is.
[[nodiscard]] CheckResult CheckFrame(const std::vector<FrameMember>& members);

} // namespace tube
