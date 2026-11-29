// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// A part inside an allowed volume (docs/inspect/README.md#containment): one
// inside reads 0, one poking out reads how far and how much.

#include "core/Feature.h"
#include "core/MeasureContainment.h"

#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <gp_Ax2.hxx>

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
