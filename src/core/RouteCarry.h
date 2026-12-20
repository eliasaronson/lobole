// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// A route's run CARRIED to a pose without solving it
// (docs/assemblies/README.md#routes-at-a-display-pose): what a display pose
// draws a hose with. Pure: no document, no renderer.
//
// A carry says, for every sample of each of a run's lines, where that point
// goes and how the run's section turns there. Two are made here: by the
// moves of the run's nodes (each point blended between the rigid moves of
// the nodes either side of it along its line), and onto another run (each
// point to the same share of the other line's length, turned by parallel
// transport). A tessellation swept along the run is moved by binding each
// vertex once to its nearest point of the run, then moving it with that
// point: the cross-section turns rigidly, so a tube stays a tube.

#include "core/Route.h"

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include <cstdint>
#include <map>
#include <vector>

namespace route {

// A run's lines as its tessellation was swept along them: each branch with
// two samples or more, else the run's own samples; with the nodes on each
// and their arc length along it.
struct RunLine {
  std::vector<glm::dvec3> points;
  std::vector<double> s; // arc length at each point, from 0
  std::vector<uint64_t> nodes;
  std::vector<double> nodeS;
};
std::vector<RunLine> RunLines(const Solved& run);

struct Carry {
  struct Line {
    std::vector<glm::dvec3> from; // the run's points (RunLine::points)
    std::vector<glm::dvec3> to;   // where each goes
    std::vector<glm::dquat> turn; // how the section turns there
  };
  std::vector<Line> lines;
};

// Each point blended between the moves of the nodes either side of it along
// its line, by a smoothstep of the arc length between them: the point at a
// node moves exactly as the node, and the run leaves it along the node's
// moved direction. A node with no move given stays (an identity), and a
// point before the first node or past the last moves as that node.
// `moves` are rigid, world to world (the node's placement at the pose times
// the inverse of its placement in the run).
Carry CarryByNodes(const std::vector<RunLine>& lines,
                   const std::map<uint64_t, glm::dmat4>& moves);

// Each point of `lines` taken onto `onto`'s line of the same index, span by
// span: a node at `nodesAt` lands on the place of the other line nearest
// it, and a point between two nodes at the same share of the span between
// their places (the line's ends are its first and last nodes; with no node
// placed, the share of the whole length). Its section is turned by parallel
// transport along both lines from `startTurn` at their starts. Empty when
// the two do not have the same number of lines, or a line has fewer than
// two points.
Carry CarryOnto(const std::vector<RunLine>& lines,
                const std::vector<std::vector<glm::dvec3>>& onto,
                const std::vector<glm::dquat>& startTurn,
                const std::map<uint64_t, glm::dvec3>& nodesAt = {});

// Where a carry takes the point of its lines at `line`, segment `seg`, `t`
// along it.
glm::dvec3 CarriedAt(const Carry& c, uint32_t line, uint32_t seg, double t);

// A point bound to its nearest place on the run: which line, which segment
// of it and how far along.
struct Bound {
  uint32_t line = 0, seg = 0;
  double t = 0.0;
};
// Every point's nearest place on `lines`. `reachMm` is how far from the run
// the points are expected (the section's radius): a point further looks
// over every segment, so it is only slower.
std::vector<Bound> Bind(const std::vector<RunLine>& lines,
                        const std::vector<glm::dvec3>& points, double reachMm);

// A bound point and a direction at it, moved by the carry: the point keeps
// its offset from its place on the run, turned as the run turns there.
glm::dvec3 MovePoint(const Carry& c, const Bound& b, const glm::dvec3& p);
glm::dvec3 TurnDirection(const Carry& c, const Bound& b, const glm::dvec3& d);
// Both at once, the carry read once: what a tessellation's every vertex
// pays.
void Move(const Carry& c, const Bound& b, const glm::dvec3& p,
          const glm::dvec3& d, glm::dvec3& movedP, glm::dvec3& turnedD);

} // namespace route
