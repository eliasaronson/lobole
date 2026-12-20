// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// A route's run carried to a pose without solving it
// (docs/assemblies/README.md#routes-at-a-display-pose): by its nodes' moves,
// or onto another run; and the points of a tessellation moved with it.

#include "core/RouteCarry.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <glm/gtc/matrix_transform.hpp>

#include <cmath>

using Catch::Matchers::WithinAbs;

namespace {

// A run of one branch: a quarter circle of radius 100 in XY, nodes 1 and
// 2 at its ends.
route::Solved Arc() {
  route::Solved s;
  route::Solved::Branch b;
  for (int i = 0; i <= 40; i++) {
    const double a = 0.5 * M_PI * i / 40.0;
    b.samples.push_back({100.0 * std::cos(a), 100.0 * std::sin(a), 0.0});
  }
  b.nodes = {1, 2};
  b.nodeS = {0.0, 0.5 * M_PI * 100.0};
  b.diameterMm = 10.0;
  s.branches.push_back(b);
  return s;
}

double Gap(const glm::dvec3& a, const glm::dvec3& b) {
  return glm::length(a - b);
}

} // namespace

TEST_CASE("A run whose nodes all move alike moves as one", "[route]") {
  const auto lines = route::RunLines(Arc());
  REQUIRE(lines.size() == 1);
  const glm::dmat4 m =
      glm::translate(glm::dmat4(1.0), glm::dvec3(10, -20, 30)) *
      glm::rotate(glm::dmat4(1.0), 0.4, glm::dvec3(0, 0, 1));
  const route::Carry c = route::CarryByNodes(lines, {{1, m}, {2, m}});
  REQUIRE(c.lines.size() == 1);
  for (size_t k = 0; k < lines[0].points.size(); k++)
    CHECK(Gap(c.lines[0].to[k],
              glm::dvec3(m * glm::dvec4(lines[0].points[k], 1.0))) < 1e-9);
  // A point off the run keeps its offset, turned with the run.
  const std::vector<glm::dvec3> pts{{105.0, 0.0, 0.0}, {0.0, 95.0, 3.0}};
  const auto bound = route::Bind(lines, pts, 6.0);
  for (size_t i = 0; i < pts.size(); i++)
    CHECK(Gap(route::MovePoint(c, bound[i], pts[i]),
              glm::dvec3(m * glm::dvec4(pts[i], 1.0))) < 1e-9);
}

TEST_CASE("A carried run's ends move with their nodes", "[route]") {
  const auto lines = route::RunLines(Arc());
  const glm::dmat4 a = glm::translate(glm::dmat4(1.0), glm::dvec3(0, 0, 5));
  const glm::dmat4 b = glm::translate(glm::dmat4(1.0), glm::dvec3(0, 100, 40)) *
                       glm::rotate(glm::dmat4(1.0), 0.6, glm::dvec3(1, 0, 0)) *
                       glm::translate(glm::dmat4(1.0), glm::dvec3(0, -100, 0));
  const route::Carry c = route::CarryByNodes(lines, {{1, a}, {2, b}});
  const auto& l = c.lines[0];
  CHECK(Gap(l.to.front(),
            glm::dvec3(a * glm::dvec4(lines[0].points.front(), 1.0))) < 1e-9);
  CHECK(Gap(l.to.back(),
            glm::dvec3(b * glm::dvec4(lines[0].points.back(), 1.0))) < 1e-9);
  // the run leaves each end along its node's moved direction
  const glm::dvec3 leaving = glm::normalize(l.to[1] - l.to[0]);
  const glm::dvec3 was =
      glm::normalize(lines[0].points[1] - lines[0].points[0]);
  CHECK(glm::dot(leaving, glm::dvec3(a * glm::dvec4(was, 0.0))) > 0.999);
  // A tube's vertex at the far end lands on the moved end's ring.
  const glm::dvec3 rim = lines[0].points.back() + glm::dvec3(0, 0, 5);
  const auto bound = route::Bind(lines, {rim}, 6.0);
  CHECK(Gap(route::MovePoint(c, bound[0], rim),
            glm::dvec3(b * glm::dvec4(rim, 1.0))) < 1e-6);
}

TEST_CASE("A run carried onto another lands on its ends", "[route]") {
  const auto lines = route::RunLines(Arc());
  std::vector<glm::dvec3> onto;
  for (int i = 0; i <= 25; i++)
    onto.push_back({0.0, 4.0 * i, 0.5 * i});
  const route::Carry c =
      route::CarryOnto(lines, {onto}, {glm::dquat(1, 0, 0, 0)});
  REQUIRE(c.lines.size() == 1);
  CHECK(Gap(c.lines[0].to.front(), onto.front()) < 1e-9);
  CHECK(Gap(c.lines[0].to.back(), onto.back()) < 1e-9);
  // The section turns as the line does: a point beside the start, off the
  // run sideways, stays its distance off the new run.
  const glm::dvec3 p = lines[0].points[20] + glm::dvec3(0, 0, 5);
  const auto bound = route::Bind(lines, {p}, 6.0);
  const glm::dvec3 q = route::MovePoint(c, bound[0], p);
  const glm::dvec3 on =
      route::CarriedAt(c, bound[0].line, bound[0].seg, bound[0].t);
  CHECK_THAT(Gap(q, on), WithinAbs(5.0, 1e-6));
  // Two runs of a different number of lines cannot be carried one onto
  // the other.
  CHECK(route::CarryOnto(lines, {onto, onto}, {glm::dquat(1, 0, 0, 0)})
            .lines.empty());
}

TEST_CASE("A point binds to its nearest place on the run", "[route]") {
  const auto lines = route::RunLines(Arc());
  const double a = 0.5 * M_PI * 10.5 / 40.0; // halfway along segment 10
  const glm::dvec3 on{100.0 * std::cos(a), 100.0 * std::sin(a), 0.0};
  const glm::dvec3 off = on + glm::dvec3(0.0, 0.0, 5.0);
  const auto near = route::Bind(lines, {off}, 6.0);
  CHECK(near[0].seg == 10);
  CHECK_THAT(near[0].t, WithinAbs(0.5, 0.02));
  // Far from the run it still binds, looking over every segment.
  const auto far = route::Bind(lines, {glm::dvec3(0, 400, 0)}, 6.0);
  CHECK(far[0].seg == 39);
}

TEST_CASE("A run carried onto another keeps its inner nodes on their places",
          "[route]") {
  route::Solved arc = Arc();
  const double half = 0.25 * M_PI * 100.0;
  arc.branches[0].nodes = {1, 3, 2};
  arc.branches[0].nodeS = {0.0, half, 2.0 * half};
  const auto lines = route::RunLines(arc);
  // A straight run whose inner node stands at a fifth of its length.
  std::vector<glm::dvec3> onto;
  for (int i = 0; i <= 50; i++)
    onto.push_back({0.0, 2.0 * i, 0.0});
  const glm::dvec3 clip{0.0, 20.0, 0.0};
  const route::Carry c =
      route::CarryOnto(lines, {onto}, {glm::dquat(1, 0, 0, 0)}, {{3, clip}});
  REQUIRE(c.lines.size() == 1);
  // The old run's middle sample (k = 20, the inner node) lands on it.
  CHECK(Gap(c.lines[0].to[20], clip) < 1e-6);
  CHECK(Gap(c.lines[0].to.back(), onto.back()) < 1e-9);
}
