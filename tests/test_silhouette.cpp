// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// The outline of a curved face in a sketch: what Project draws for the side
// of a round part, which has no edge there.

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "cad/CADKernel.h"
#include "core/sketch/SketchProfile.h"

#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>

#include <cmath>
#include <vector>

using Catch::Matchers::WithinAbs;
using sketch::ExternalKind;

namespace {

struct Drawn {
  std::vector<sketch::Entity> all;     // every face's edges and outline
  std::vector<sketch::Entity> outline; // the outlines alone
};

// Every face of `shape` projected onto `plane`.
Drawn Project(const CADShape& shape, const SketchPlane& plane) {
  Drawn d;
  for (int f = 0; f < shape.FaceCount(); f++) {
    const auto with =
        sketch::ProjectElement(shape, ExternalKind::Face, f, plane);
    const auto edges = sketch::ProjectFaceBoundary(shape, f, plane);
    REQUIRE(with.size() >= edges.size());
    d.all.insert(d.all.end(), with.begin(), with.end());
    d.outline.insert(d.outline.end(), with.begin() + edges.size(), with.end());
  }
  return d;
}

// A straight line between the two world points, either way round.
bool HasLine(const std::vector<sketch::Entity>& es, const SketchPlane& plane,
             const glm::dvec3& p, const glm::dvec3& q) {
  for (const sketch::Entity& e : es)
    if (const auto* ln = std::get_if<sketch::Line>(&e)) {
      const glm::dvec3 a = plane.PlaneToWorld(ln->a),
                       b = plane.PlaneToWorld(ln->b);
      if ((glm::length(a - p) < 1e-6 && glm::length(b - q) < 1e-6) ||
          (glm::length(a - q) < 1e-6 && glm::length(b - p) < 1e-6))
        return true;
    }
  return false;
}

// How much of a circle of that centre and radius the entities draw (radians),
// and whether `through`, a world point, is on one of them.
double Turned(const std::vector<sketch::Entity>& es, const SketchPlane& plane,
              const glm::dvec3& centre, double radius,
              const glm::dvec3* through = nullptr, bool* passes = nullptr) {
  double sum = 0.0;
  const glm::dvec2 c = plane.WorldToPlane(centre);
  for (const sketch::Entity& e : es) {
    if (const auto* ci = std::get_if<sketch::Circle>(&e)) {
      if (glm::length(ci->center - c) < 1e-6 &&
          std::abs(ci->radius - radius) < 1e-6) {
        sum += 2.0 * M_PI;
        if (passes)
          *passes = true;
      }
    } else if (const auto* arc = std::get_if<sketch::Arc>(&e)) {
      if (glm::length(arc->center - c) > 1e-6 ||
          std::abs(arc->radius - radius) > 1e-6)
        continue;
      sum += arc->endAngle - arc->startAngle;
      if (through && passes) {
        const glm::dvec2 t = plane.WorldToPlane(*through) - c;
        double at = std::atan2(t.y, t.x);
        while (at < arc->startAngle)
          at += 2.0 * M_PI;
        if (at <= arc->endAngle)
          *passes = true;
      }
    }
  }
  return sum;
}

const SketchPlane kXY(PlaneType::XY);
const SketchPlane kYZ(PlaneType::YZ);
const SketchPlane kXZ(PlaneType::XZ);

} // namespace

TEST_CASE("A cylinder's side projects as its two straight sides",
          "[external][silhouette]") {
  const CADShape cyl = CADKernel::Instance().CreateCylinder(
      glm::dvec3(0), glm::dvec3(0, 0, 1), 5.0, 20.0);
  // Seen along X: the sides are at y = +-5, and neither is an edge.
  const Drawn side = Project(cyl, kYZ);
  CHECK(side.outline.size() == 2);
  CHECK(HasLine(side.outline, kYZ, {0, 5, 0}, {0, 5, 20}));
  CHECK(HasLine(side.outline, kYZ, {0, -5, 0}, {0, -5, 20}));
  // Seen along Y the seam is one of the two sides: that edge is already
  // drawn, so the outline adds only the other, and both are there.
  const Drawn seam = Project(cyl, kXZ);
  CHECK(seam.outline.size() == 1);
  CHECK(HasLine(seam.all, kXZ, {5, 0, 0}, {5, 0, 20}));
  CHECK(HasLine(seam.all, kXZ, {-5, 0, 0}, {-5, 0, 20}));
  // Seen end on, its rim is its outline: nothing to add.
  CHECK(Project(cyl, kXY).outline.empty());
}

TEST_CASE("A cone's side projects as its two slanted sides",
          "[external][silhouette]") {
  const CADShape cone = CADKernel::Instance().CreateCone(
      glm::dvec3(0), glm::dvec3(0, 0, 1), 6.0, 2.0, 10.0);
  const Drawn d = Project(cone, kYZ);
  CHECK(d.outline.size() == 2);
  CHECK(HasLine(d.outline, kYZ, {0, 6, 0}, {0, 2, 10}));
  CHECK(HasLine(d.outline, kYZ, {0, -6, 0}, {0, -2, 10}));
}

TEST_CASE("A sphere projects as a circle from any side",
          "[external][silhouette]") {
  const glm::dvec3 c(1, 2, 3);
  const CADShape ball = CADKernel::Instance().CreateSphere(c, 7.0);
  for (const SketchPlane* plane : {&kXY, &kYZ, &kXZ}) {
    const Drawn d = Project(ball, *plane);
    INFO("outline " << Turned(d.outline, *plane, c, 7.0) << " of "
                    << d.outline.size() << ", plane normal "
                    << plane->GetNormal().x << plane->GetNormal().y
                    << plane->GetNormal().z);
    CHECK_THAT(Turned(d.all, *plane, c, 7.0), WithinAbs(2.0 * M_PI, 1e-4));
  }
  // A plane at an angle too: the outline is a circle from there as well.
  const SketchPlane tilted(glm::dvec3(0), glm::normalize(glm::dvec3(1, 2, 3)),
                           glm::normalize(glm::dvec3(2, -1, 0)));
  const Drawn d = Project(ball, tilted);
  CHECK_THAT(Turned(d.outline, tilted, c, 7.0), WithinAbs(2.0 * M_PI, 1e-4));
}

TEST_CASE("A torus projects as circles along its axis and square to it",
          "[external][silhouette]") {
  const CADShape torus(BRepPrimAPI_MakeTorus(10.0, 2.0).Shape());
  // The outer circle is the torus's own seam, an edge: drawn as that.
  const Drawn top = Project(torus, kXY);
  CHECK_THAT(Turned(top.all, kXY, glm::dvec3(0), 12.0),
             WithinAbs(2.0 * M_PI, 1e-4));
  CHECK_THAT(Turned(top.outline, kXY, glm::dvec3(0), 8.0),
             WithinAbs(2.0 * M_PI, 1e-4));
  const Drawn side = Project(torus, kYZ);
  CHECK_THAT(Turned(side.outline, kYZ, {0, 10, 0}, 2.0),
             WithinAbs(2.0 * M_PI, 1e-4));
  CHECK_THAT(Turned(side.outline, kYZ, {0, -10, 0}, 2.0),
             WithinAbs(2.0 * M_PI, 1e-4));
}

// The part this was built for: a turned body with a rounded rim, and a
// sketch on a plane through its axis that has to start from its side.
TEST_CASE("A filleted cylinder's outline is its sides and the rounds",
          "[external][silhouette]") {
  const TopoDS_Shape cyl = BRepPrimAPI_MakeCylinder(5.0, 20.0).Shape();
  BRepFilletAPI_MakeFillet fillet(cyl);
  for (TopExp_Explorer e(cyl, TopAbs_EDGE); e.More(); e.Next())
    fillet.Add(1.5, TopoDS::Edge(e.Current()));
  const CADShape body(fillet.Shape());
  REQUIRE(body.IsValid());
  const Drawn d = Project(body, kYZ);
  CHECK(HasLine(d.outline, kYZ, {0, 5, 1.5}, {0, 5, 18.5}));
  CHECK(HasLine(d.outline, kYZ, {0, -5, 1.5}, {0, -5, 18.5}));
  // Each round is a quarter turn of radius 1.5 about the corner's centre,
  // bulging OUT: through the point at 45 degrees on the outside.
  const double k = 1.5 * std::sqrt(0.5);
  for (const double y : {-1.0, 1.0})
    for (const double z : {1.5, 18.5}) {
      const glm::dvec3 centre(0, 3.5 * y, z);
      const glm::dvec3 out(0, y * (3.5 + k), z + (z > 10 ? k : -k));
      bool passes = false;
      INFO("round about y " << centre.y << ", z " << z);
      CHECK_THAT(Turned(d.outline, kYZ, centre, 1.5, &out, &passes),
                 WithinAbs(M_PI / 2.0, 1e-4));
      CHECK(passes);
    }
}
