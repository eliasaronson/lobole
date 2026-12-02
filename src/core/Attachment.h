// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// What HOLDS each part of an assembly to its ground
// (docs/assemblies/README.md#joints-and-attachment).
//
// A mate places a part; it does not hold it. An assembly can be placed
// perfectly by fastened mates and have nothing physical holding half of it:
// a seat with no bolts, a firewall that only touches the frame. This is the
// graph that says so: one node per leaf part (assembly::Flatten's visible
// leaves), an edge for each thing that physically joins two of them -- a
// joint whose faces touch, a screw whose shank passes through them, a
// bearing seated in them, a kinematic mate through such a seat -- each
// credited only when the geometry agrees. Every leaf with no path to the
// ground is reported with what it DOES have: mates, the parts it touches,
// its nearest neighbour.

#include "core/AssemblySolve.h"
#include "core/Occurrence.h"

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace attach {

// A joint's faces may be this far apart and still hold (a weld bridges a
// fit-up gap; a face modelled a hair off its tube is not a part in the air).
inline constexpr double kJointTouchMm = 0.1;
// A seat part (a bearing, a rod end, a ball) holds what it touches within
// this: a press fit, or a ball in its ring at the drawn clearance.
inline constexpr double kSeatTouchMm = 0.05;
// A kinematic mate through a seat part holds its two sides while they lie
// within this of each other: a running clearance, not a gap in the air.
inline constexpr double kSeatMateMm = 0.5;
// What the report calls "touching" for a part that floats.
inline constexpr double kTouchMm = 0.05;
// How far the report looks for a floating part's nearest neighbour.
inline constexpr double kNearSearchMm = 100.0;

// A leaf (or a sub-assembly and everything in it) named by the caller: a
// top-level occurrence id, or a path of occurrence NAMES ("Frame (car)/
// Frame") as FlatInstance::path spells it. Exactly one of the two.
struct LeafRef {
  uint64_t occurrence = 0;
  std::string path;
};

// What a leaf is, to the graph.
enum class Role { Part, Screw, Nut, Washer, Seat };

// One credited edge.
struct Edge {
  size_t a = 0, b = 0;
  std::string kind; // a joint kind, "fastener", "seat" or "mate"
  std::string via;  // what holds them, by name
};

// Something that would hold if its geometry agreed, and does not.
struct Refusal {
  std::string kind; // a joint kind, "fastener" or "mate"
  std::string name; // the joint's, the screw's path, the mate's
  uint64_t id = 0;  // the joint's or the mate's id in its document; 0 else
  std::string why;
  std::optional<double> gapMm;
};

// What a floating leaf has instead of a hold. Its touching and nearest are
// read off the tessellations (a lower bound, within their deflections): a
// report, not a measurement, and a fraction of the cost of extrema on a car.
struct Has {
  std::map<std::string, int> mates; // by mate type
  std::vector<size_t> touching;     // leaves within kTouchMm
  std::optional<size_t> nearest;    // the nearest other leaf...
  double nearestMm = 0.0;           // ...and how far
  std::string line;                 // all of it, in one sentence
};

struct Report {
  std::vector<std::string> paths; // per leaf: FlatInstance::path
  std::vector<uint64_t> roots;    // per leaf: its top-level occurrence
  std::vector<Role> roles;        // per leaf
  std::vector<size_t> leaves;     // the visible leaves checked
  std::vector<size_t> ground;     // leaf indices
  std::vector<Edge> edges;
  std::vector<Refusal> refused;
  // The leaves that must reach ground and do not, grouped by the piece they
  // form among themselves (what holds a piece together but not to ground).
  std::vector<std::vector<size_t>> floating;
  std::map<size_t, Has> has;           // per floating leaf
  std::vector<std::string> pieceLines; // per floating piece, one sentence
  size_t checked = 0;                  // the leaves that had to reach ground
  size_t hidden = 0;                   // invisible leaves, left out
  bool Ok() const { return floating.empty(); }
};

// The graph and its verdict. `leaves` is assembly::Flatten of `top`;
// `asmById` resolves the sub-assemblies whose joints and mates are read.
// `ground` empty takes the leaves fixed at every level, and REFUSES (throws,
// naming the pieces) when those are not one held piece: `fixed` anchors the
// solve and does not say what holds what. `only` non-empty limits which
// leaves must reach ground. An unknown or ambiguous reference throws naming
// what there is.
Report Check(const AssemblyDocument& top,
             const std::vector<assembly::FlatInstance>& leaves,
             const assembly::AssemblyResolver& asmById,
             const std::vector<LeafRef>& ground,
             const std::vector<LeafRef>& only = {});

// The leaf a connector of `top` names: [occurrence] + innerPath. nullopt when
// it reaches no leaf part (a gone occurrence, a sub-assembly with no path).
std::optional<size_t> LeafOf(const std::vector<assembly::FlatInstance>& leaves,
                             const std::vector<uint64_t>& idPath);

// How far apart two named faces of two placed leaves are, mm; or why that
// cannot be said (a face that no longer resolves names itself).
struct FaceGap {
  std::optional<double> mm;
  std::string why;
};
FaceGap GapBetween(const assembly::FlatInstance& a, const ElementRef& faceA,
                   const assembly::FlatInstance& b, const ElementRef& faceB);

// A joint's sides in `top` as leaves, and their faces' gap: what add_joint
// and the joint tool check before adding one, and the check credits.
FaceGap JointGap(const Joint& joint,
                 const std::vector<assembly::FlatInstance>& leaves);

// The joints' fused pieces (weld and braze): each a set of leaves joined by
// one of those whose faces touch, two leaves or more. What the BOM calls a
// weldment.
std::vector<std::vector<size_t>>
Weldments(const AssemblyDocument& top,
          const std::vector<assembly::FlatInstance>& leaves,
          const assembly::AssemblyResolver& asmById);

} // namespace attach
