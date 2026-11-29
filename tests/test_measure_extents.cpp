// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// How big a thing is along its own axes (docs/inspect/README.md#extents,
// docs/inspect/README.md#the-oriented-box): a section's smallest rectangle
// and a body's box along its principal axes, read off a B-Rep box and a
// mesh of the same box both lying turned in the world -- through the
// functions `section` and `mass_properties` call, with the volume inertia
// mass_properties itself computes.

#include "TestPaths.h"
#include "cad/CADKernel.h"
#include "core/Feature.h"
#include "core/MassProps.h"
#include "core/MeasureExtents.h"
#include "core/mesh/TriMesh.h"

#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <catch2/catch_test_macros.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <gp_Ax2.hxx>

#include <cmath>
#include <filesystem>
#include <memory>
#include <numbers>

namespace {

constexpr double kDeg = std::numbers::pi / 180.0;

// Turned `deg` about `axis` and moved to `at`.
glm::dmat4 Placement(double deg, const glm::dvec3& axis, const glm::dvec3& at) {
  return glm::rotate(glm::translate(glm::dmat4(1.0), at), deg * kDeg,
                     glm::normalize(axis));
}

// A B-Rep box of `size` centred on its own origin, placed by `xf`.
Body BoxBody(const glm::dvec3& size, const glm::dmat4& xf) {
  CADShape box(
      BRepPrimAPI_MakeBox(gp_Pnt(-size.x / 2, -size.y / 2, -size.z / 2), size.x,
                          size.y, size.z)
          .Shape());
  Body b;
  b.name = "box";
  b.shape = box.Transformed(xf);
  b.createdBy = 1;
  return b;
}

// The same box as a closed mesh body: each face split into a grid, so the
// mesh has interior vertices as a scan would.
Body BoxMesh(const glm::dvec3& size, const glm::dmat4& xf) {
  const glm::dvec3 lo = -size / 2.0, hi = size / 2.0;
  std::vector<glm::dvec3> soup;
  constexpr int kCells = 4;
  for (int axis = 0; axis < 3; axis++)
    for (int side : {-1, 1}) {
      const int u = (axis + 1) % 3, v = (axis + 2) % 3;
      const auto at = [&](int i, int j) {
        glm::dvec3 p(0.0);
        p[axis] = side > 0 ? hi[axis] : lo[axis];
        p[u] = lo[u] + (hi[u] - lo[u]) * double(i) / kCells;
        p[v] = lo[v] + (hi[v] - lo[v]) * double(j) / kCells;
        return glm::dvec3(xf * glm::dvec4(p, 1.0));
      };
      for (int i = 0; i < kCells; i++)
        for (int j = 0; j < kCells; j++) {
          const glm::dvec3 a = at(i, j), b = at(i + 1, j), c = at(i + 1, j + 1),
                           d = at(i, j + 1);
          if (side > 0) {
            for (const glm::dvec3& p : {a, b, c, a, c, d})
              soup.push_back(p);
          } else {
            for (const glm::dvec3& p : {a, c, b, a, d, c})
              soup.push_back(p);
          }
        }
    }
  Body b;
  b.name = "mesh";
  b.mesh = std::make_shared<const mesh::TriMesh>(mesh::FromSoup(soup, 1e-9));
  b.createdBy = 2;
  return b;
}

// The box mass_properties reports for `bodies`, through MassOfBodies.
std::optional<Measure::OwnAxesBox>
BoxOf(const std::vector<Body>& bodies,
      const glm::dmat4& world = glm::dmat4(1.0)) {
  const auto mass = Measure::MassOfBodies(bodies);
  REQUIRE(mass);
  std::vector<Measure::BoxPiece> pieces;
  for (size_t i = 0; i < bodies.size(); i++)
    pieces.push_back(Measure::PieceOf(bodies[i], mass->bodies[i], world));
  return Measure::OwnAxesBoxOf(pieces);
}

// Is `a` the line along `b` (either sign)?
bool Along(const glm::dvec3& a, const glm::dvec3& b, double tol = 1e-6) {
  return std::abs(std::abs(glm::dot(a, glm::normalize(b))) - 1.0) < tol;
}

} // namespace

TEST_CASE("section extents: a box and its mesh turned 30 degrees read their "
          "own length and width",
          "[measure][section][mesh_body]") {
  const glm::dvec3 size(80.0, 30.0, 20.0), at(40.0, -25.0, 12.0);
  const glm::dmat4 xf = Placement(30.0, {0, 0, 1}, at);
  for (const Body& body : {BoxBody(size, xf), BoxMesh(size, xf)}) {
    INFO(body.name);
    // Across the middle of its height, with a world xy plane.
    const auto e =
        Measure::SectionExtentsOf({body}, {0.0, 0.0, at.z}, {0.0, 0.0, 1.0});
    REQUIRE(e);
    CHECK(std::abs(e->length - 80.0) < 1e-6);
    CHECK(std::abs(e->width - 30.0) < 1e-6);
    CHECK(std::abs(e->angleDeg - 30.0) < 1e-6);
    CHECK(Along(e->longAxis, {std::cos(30 * kDeg), std::sin(30 * kDeg), 0}));
    CHECK(glm::length(e->center - at) < 1e-6);
    CHECK((body.IsMesh() ? e->chordMm == 0.0 : e->chordMm > 0.0));
  }
}

TEST_CASE("section extents along a direction and across it",
          "[measure][section]") {
  const glm::dvec3 size(80.0, 30.0, 20.0), at(40.0, -25.0, 12.0);
  const Body body = BoxBody(size, Placement(30.0, {0, 0, 1}, at));
  const glm::dvec3 origin(0.0, 0.0, at.z), n(0.0, 0.0, 1.0);
  const double c = std::cos(30 * kDeg), s = std::sin(30 * kDeg);
  // World x: the turned rectangle's shadow on x, and on y across it.
  auto e =
      Measure::SectionExtentsOf({body}, origin, n, glm::dvec3(1.0, 0.0, 0.0));
  REQUIRE(e);
  REQUIRE(e->along);
  CHECK(std::abs(e->along->extent - (80.0 * c + 30.0 * s)) < 1e-6);
  CHECK(std::abs(e->along->across - (80.0 * s + 30.0 * c)) < 1e-6);
  // Its own long axis, given with a component along the normal that the
  // projection drops: its length and its width.
  e = Measure::SectionExtentsOf({body}, origin, n, glm::dvec3(c, s, 5.0));
  REQUIRE(e);
  REQUIRE(e->along);
  CHECK(std::abs(e->along->extent - 80.0) < 1e-6);
  CHECK(std::abs(e->along->across - 30.0) < 1e-6);
  CHECK(Along(e->along->direction, {c, s, 0.0}));
}

TEST_CASE("a section direction that is zero or along the normal is refused",
          "[measure][section]") {
  glm::dvec3 out;
  CHECK(Measure::InPlaneDirection({0, 0, 0}, {0, 0, 1}, out).find("zero") !=
        std::string::npos);
  CHECK(Measure::InPlaneDirection({0, 0, -3}, {0, 0, 1}, out).find("normal") !=
        std::string::npos);
  CHECK(Measure::InPlaneDirection({NAN, 0, 0}, {0, 0, 1}, out).find("finite") !=
        std::string::npos);
  CHECK(Measure::InPlaneDirection({1, 1, 0}, {0, 0, 1}, out).empty());
}

TEST_CASE("section extents of a round cut are its diameter, the same each "
          "time",
          "[measure][section]") {
  CADShape cyl(BRepPrimAPI_MakeCylinder(
                   gp_Ax2(gp_Pnt(5, 6, 0), gp_Dir(0, 0, 1)), 10.0, 30.0)
                   .Shape());
  Body body;
  body.name = "pin";
  body.shape = cyl;
  const auto a =
      Measure::SectionExtentsOf({body}, {0, 0, 15}, {0, 0, 1}, std::nullopt);
  REQUIRE(a);
  // Sampled inside the circle, never outside it.
  CHECK(a->length <= 20.0 + 1e-9);
  CHECK(a->length > 20.0 - 1e-3);
  CHECK(a->width > 20.0 - 1e-3);
  const auto b =
      Measure::SectionExtentsOf({body}, {0, 0, 15}, {0, 0, 1}, std::nullopt);
  REQUIRE(b);
  CHECK(a->angleDeg == b->angleDeg);
  // A plane past the pin cuts nothing.
  CHECK_FALSE(Measure::SectionExtentsOf({body}, {0, 0, 99}, {0, 0, 1}));
}

TEST_CASE("the oriented box: a box and its mesh lying at 30 degrees read "
          "their own sizes",
          "[measure][mass][mesh_body]") {
  const glm::dvec3 size(80.0, 30.0, 20.0), at(-12.0, 33.0, 7.0);
  const glm::dmat4 xf = Placement(30.0, {0, 0, 1}, at);
  for (const Body& body : {BoxBody(size, xf), BoxMesh(size, xf)}) {
    INFO(body.name);
    const auto box = BoxOf({body});
    REQUIRE(box);
    CHECK(box->axesFrom == "inertia");
    CHECK(glm::length(box->size - size) < 1e-6);
    CHECK(Along(box->axes[0], {std::cos(30 * kDeg), std::sin(30 * kDeg), 0}));
    CHECK(Along(box->axes[2], {0, 0, 1}));
    CHECK(glm::length(box->center - at) < 1e-6);
    // The world box is larger: the reason to have this one.
    glm::dvec3 lo, hi;
    REQUIRE(BodyBounds(body, lo, hi, true));
    CHECK(hi.x - lo.x > size.x + 1.0);
  }
  // Both together, and the same body placed by an occurrence's transform.
  const Body a = BoxBody(size, glm::dmat4(1.0));
  const auto placed = BoxOf({a}, xf);
  REQUIRE(placed);
  CHECK(glm::length(placed->size - size) < 1e-6);
  CHECK(glm::length(placed->center - at) < 1e-6);
  const auto both = BoxOf({BoxBody(size, xf), BoxMesh(size, xf)});
  REQUIRE(both);
  CHECK(glm::length(both->size - size) < 1e-6);
}

TEST_CASE("the oriented box of a body whose moments are equal says where its "
          "axes came from, and answers the same each time",
          "[measure][mass]") {
  SECTION("a square bar turned off every axis: its own axis, and the "
          "outline across it") {
    const glm::dmat4 xf = glm::rotate(Placement(30.0, {0, 0, 1}, {5, 6, 7}),
                                      20.0 * kDeg, glm::dvec3(1, 0, 0));
    const auto box = BoxOf({BoxBody({100.0, 20.0, 20.0}, xf)});
    REQUIRE(box);
    CHECK(box->axesFrom == "inertia_and_outline");
    CHECK(std::abs(box->size.x - 100.0) < 1e-6);
    CHECK(std::abs(box->size.y - 20.0) < 1e-6);
    CHECK(std::abs(box->size.z - 20.0) < 1e-6);
  }
  SECTION("a cube turned about Z: the world axis, then the outline") {
    const glm::dmat4 xf = Placement(30.0, {0, 0, 1}, {1, 2, 3});
    for (const Body& body :
         {BoxBody({40, 40, 40}, xf), BoxMesh({40, 40, 40}, xf)}) {
      INFO(body.name);
      const auto box = BoxOf({body});
      REQUIRE(box);
      CHECK(box->axesFrom == "world_and_outline");
      CHECK(glm::length(box->size - glm::dvec3(40.0)) < 1e-6);
      bool turned = false;
      for (const glm::dvec3& ax : box->axes)
        turned =
            turned || Along(ax, {std::cos(30 * kDeg), std::sin(30 * kDeg), 0});
      CHECK(turned);
      const auto again = BoxOf({body});
      REQUIRE(again);
      for (int k = 0; k < 3; k++)
        CHECK(again->axes[k] == box->axes[k]);
    }
  }
  SECTION("a sphere: its diameter every way") {
    Body ball;
    ball.name = "ball";
    ball.shape =
        CADShape(BRepPrimAPI_MakeSphere(gp_Pnt(3, 4, 5), 12.0).Shape());
    const auto box = BoxOf({ball});
    REQUIRE(box);
    CHECK(box->axesFrom == "world_and_outline");
    for (int k = 0; k < 3; k++)
      CHECK(std::abs(box->size[k] - 24.0) < 1e-6);
    CHECK(glm::length(box->center - glm::dvec3(3, 4, 5)) < 1e-6);
  }
}

// Random design 0, shelled open at one face
// (tests/fixtures/fuzz0_shell_offset_wall.brep). One inner wall is an
// offset surface whose normal is undefined somewhere, and the tight box
// along the body's own axes sampled it there: "GeomEvaluator_OffsetSurface::
// CalculateD2(): Unable to calculate normal" refused mass_properties, while
// the world box was fine (fuzz/0 face.shell in the action matrix). The box
// is still given, and holds the body.
TEST_CASE("the own-axes box of a body with an offset wall that has no normal "
          "somewhere",
          "[measure][mass]") {
  TopoDS_Shape shape;
  BRep_Builder builder;
  REQUIRE(BRepTools::Read(shape,
                          (std::filesystem::path(TestSourceDir()) /
                           "tests/fixtures/fuzz0_shell_offset_wall.brep")
                              .string()
                              .c_str(),
                          builder));
  Body body;
  body.name = "shelled";
  body.createdBy = 1;
  body.shape = CADShape(shape);
  std::optional<Measure::OwnAxesBox> box;
  REQUIRE_NOTHROW(box = BoxOf({body}));
  REQUIRE(box);
  glm::dvec3 lo, hi;
  body.shape.GetBoundingBox(lo, hi, /*tight=*/true);
  // Along any axes, the box is no smaller than the body's least extent.
  const glm::dvec3 world = hi - lo;
  const double least = std::min({world.x, world.y, world.z});
  for (int k = 0; k < 3; k++)
    CHECK(box->size[k] >= least * (1.0 - 1e-6));
}
