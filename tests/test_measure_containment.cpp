// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// A part inside an allowed volume (docs/inspect/README.md#containment): one
// inside reads 0, one poking out reads how far and how much.

#include "CostCheck.h"
#include "core/Feature.h"
#include "core/MeasureContainment.h"

#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <gp_Ax2.hxx>

#include <cmath>
#include <ctime>

using Catch::Approx;

namespace {

Body Make(const TopoDS_Shape& s) {
  Body b;
  b.name = "body";
  b.shape = CADShape(s);
  return b;
}

Body Box(double x, double y, double z, double dx, double dy, double dz) {
  return Make(BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), dx, dy, dz).Shape());
}

} // namespace

TEST_CASE("a part inside the volume reads 0", "[inspect][containment]") {
  const auto r = Measure::Containment({Box(20, 20, 20, 10, 10, 10)},
                                      {Box(0, 0, 0, 100, 100, 100)});
  REQUIRE(r.has_value());
  CHECK(r->inside);
  CHECK(r->protrusionMm == 0.0);
  CHECK(r->outsideVolumeMm3 == 0.0);
  // Flush with a wall is inside too.
  const auto flush = Measure::Containment({Box(88, 20, 20, 12, 10, 10)},
                                          {Box(0, 0, 0, 100, 100, 100)});
  REQUIRE(flush.has_value());
  CHECK(flush->inside);
}

TEST_CASE("a part poking out reads how far, and how much",
          "[inspect][containment]") {
  const auto r = Measure::Containment({Box(95, 20, 20, 12, 12, 12)},
                                      {Box(0, 0, 0, 100, 100, 100)});
  REQUIRE(r.has_value());
  CHECK_FALSE(r->inside);
  CHECK(r->protrusionMm == Approx(7.0).margin(1e-6));
  CHECK(r->outsideVolumeMm3 == Approx(7.0 * 12 * 12).epsilon(1e-6));
  CHECK(r->worstAt.x == Approx(107.0).margin(1e-6));
  // Out past a corner: the reach is the corner's distance.
  const auto corner = Measure::Containment({Box(97, 96, 50, 6, 8, 5)},
                                           {Box(0, 0, 0, 100, 100, 100)});
  REQUIRE(corner.has_value());
  CHECK(corner->protrusionMm == Approx(std::hypot(3.0, 4.0)).margin(1e-6));
  // A round pin out of the top by 3.
  const auto pin = Measure::Containment(
      {Make(BRepPrimAPI_MakeCylinder(
                gp_Ax2(gp_Pnt(50, 50, 90), gp_Dir(0, 0, 1)), 4.0, 13.0)
                .Shape())},
      {Box(0, 0, 0, 100, 100, 100)});
  REQUIRE(pin.has_value());
  CHECK(pin->protrusionMm == Approx(3.0).margin(1e-6));
}

TEST_CASE("a volume with no solid is refused", "[inspect][containment]") {
  CHECK_FALSE(Measure::Containment({Box(0, 0, 0, 1, 1, 1)}, {}).has_value());
}

// A part whose bodies overlap: an eye ring with its stem passing through it
// (an M22 eye bolt's two bodies). Each inside the zone, both together read
// 73 mm outside: the cut took them as one argument of overlapping solids,
// and the reach was measured to the zone's faces, not its volume.
TEST_CASE("a part of overlapping bodies, each inside, is inside",
          "[inspect][containment]") {
  const Body ring =
      Make(BRepPrimAPI_MakeTorus(gp_Ax2(gp_Pnt(50, 50, 60), gp_Dir(0, 1, 0)),
                                 18.0, 5.0)
               .Shape());
  const Body stem =
      Make(BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(50, 50, 10), gp_Dir(0, 0, 1)),
                                    11.0, 60.0)
               .Shape());
  const Body zone = Box(0, 0, 0, 100, 100, 100);
  for (const Body& one : {ring, stem}) {
    const auto alone = Measure::Containment({one}, {zone});
    REQUIRE(alone.has_value());
    CHECK(alone->inside);
  }
  const auto both = Measure::Containment({ring, stem}, {zone});
  REQUIRE(both.has_value());
  CHECK(both->inside);
  CHECK(both->protrusionMm == 0.0);
  // The same pair with the stem 7 mm out of the top: 7 mm, and the
  // outside volume the stem's 7 mm, counted once.
  const Body longStem =
      Make(BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(50, 50, 10), gp_Dir(0, 0, 1)),
                                    11.0, 97.0)
               .Shape());
  const auto out = Measure::Containment({ring, longStem, longStem}, {zone});
  REQUIRE(out.has_value());
  CHECK_FALSE(out->inside);
  CHECK(out->protrusionMm == Approx(7.0).margin(1e-6));
  CHECK(out->outsideVolumeMm3 ==
        Approx(M_PI * 11.0 * 11.0 * 7.0).epsilon(1e-4));
}

// A zone of two solids that overlap: a part inside their union is inside.
TEST_CASE("a zone of overlapping solids holds what is in their union",
          "[inspect][containment]") {
  const auto r = Measure::Containment(
      {Box(40, 10, 10, 40, 10, 10)},
      {Box(0, 0, 0, 60, 30, 30), Box(50, 0, 0, 60, 30, 30)});
  REQUIRE(r.has_value());
  CHECK(r->inside);
  const auto out = Measure::Containment(
      {Box(40, 10, 10, 75, 10, 10)},
      {Box(0, 0, 0, 60, 30, 30), Box(50, 0, 0, 60, 30, 30)});
  REQUIRE(out.has_value());
  CHECK(out->protrusionMm == Approx(5.0).margin(1e-6));
}

namespace {

// A prism of `n` flat sides round the Z axis, radius r, z0 to z0 + h.
TopoDS_Shape Prism(int n, double r, double z0, double h) {
  BRepBuilderAPI_MakePolygon poly;
  for (int i = 0; i < n; i++) {
    const double a = 2.0 * M_PI * i / n;
    poly.Add(gp_Pnt(r * std::cos(a), r * std::sin(a), z0));
  }
  poly.Close();
  const TopoDS_Face base = BRepBuilderAPI_MakeFace(poly.Wire()).Face();
  return BRepPrimAPI_MakePrism(base, gp_Vec(0, 0, h)).Shape();
}

} // namespace

// The cost of the reach: a part of many faces poking out of a volume of
// many faces, so the outside piece has some thousands of samples. Asked of
// the volume as a SOLID, OpenCASCADE's distance built its classifier anew
// for every one -- a car's rear wing against a hull took minutes. The
// answer is the same as measured to each sample by hand.
TEST_CASE("the reach of many samples out of a many-sided volume is cheap",
          "[inspect][containment]") {
  const Body zone = Make(Prism(96, 100.0, 0.0, 100.0));
  const Body part = Make(Prism(64, 30.0, 50.0, 70.0)); // 20 mm out the top
  const std::clock_t start = std::clock();
  const auto r = Measure::Containment({part}, {zone});
  const double cpu = double(std::clock() - start) / CLOCKS_PER_SEC;
  REQUIRE(r.has_value());
  CHECK_FALSE(r->inside);
  CHECK(r->points > 1000);
  CHECK(r->protrusionMm == Approx(20.0).margin(1e-6));
  CHECK(r->outsideVolumeMm3 ==
        Approx(0.5 * 64 * 30.0 * 30.0 * std::sin(2.0 * M_PI / 64) * 20.0)
            .epsilon(1e-6));
  INFO(r->points << " points in " << cpu << " s of CPU");
  CHECK_COST(cpu < 6.0); // 12 s before, 1.4 s after
}
