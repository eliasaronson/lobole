// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// The rolling-ball check (docs/modeling/README.md#the-rolling-ball-check):
// blends whose shape is known in closed form are exact, and each planted
// error -- a radius, an axis, a kink, a missing blend -- is caught.

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/generators/catch_generators_adapters.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "core/ElementHistory.h"
#include "core/Measure.h"
#include "core/blend/BlendCheck.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <GeomConvert.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_Circle.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <gp_Circ.hxx>

#include <algorithm>
#include <cmath>
#include <functional>
#include <numbers>

using Catch::Matchers::WithinRel;

namespace {

constexpr double kPi = std::numbers::pi;

// The edges whose middle `is` true of.
std::vector<int> EdgesWhere(const TopoDS_Shape& s,
                            const std::function<bool(const gp_Pnt&)>& is) {
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(s, TopAbs_EDGE, edges);
  std::vector<int> out;
  for (int i = 1; i <= edges.Extent(); i++) {
    const BRepAdaptor_Curve c(TopoDS::Edge(edges(i)));
    if (is(c.Value(0.5 * (c.FirstParameter() + c.LastParameter()))))
      out.push_back(i - 1);
  }
  return out;
}

bool Near(double a, double b) { return std::abs(a - b) < 1e-6; }

blend::CheckResult Built(const TopoDS_Shape& s, const std::vector<int>& edges,
                         double r, double* volume = nullptr) {
  const CADShape built =
      topo::EdgeBlendUnnamed(CADShape(s), edges, EdgeBlendOp::Fillet, r);
  REQUIRE(built.IsValid());
  REQUIRE(Measure::InvalidReasons(built).empty());
  if (volume != nullptr)
    *volume = built.Volume();
  const blend::CheckResult c = blend::Check(s, edges, r, built.GetShape());
  INFO(c.why << " worst " << c.worstMm << " curvature " << c.worstCurvature
             << " contact " << c.worstContactRad);
  CHECK(c.verdict != blend::Verdict::NotChecked);
  return c;
}

// A 20 x 10 x 10 box whose edge along x at y = z = 10 is rounded by hand: a
// profile in the plane x = 0 with an arc of radius `radius` centred at
// (cy, cz), run along x. The arc ends where it comes nearest each side, on
// the box's own planes y = 10 and z = 10. As a spline when `spline`.
TopoDS_Shape HandRounded(double cy, double cz, double radius, bool spline) {
  // Where the circle meets y = 10 and z = 10, on the side of the corner, or
  // the foot of its centre where it stays short of the plane.
  const auto meet = [&](double away) {
    return std::abs(away) < radius ? std::sqrt(radius * radius - away * away)
                                   : 0.0;
  };
  const gp_Pnt onY(0, 10, cz + meet(10 - cy)), onZ(0, cy + meet(10 - cz), 10);
  const auto line = [](const gp_Pnt& a, const gp_Pnt& b) {
    return BRepBuilderAPI_MakeEdge(a, b).Edge();
  };
  const gp_Circ circle(
      gp_Ax2(gp_Pnt(0, cy, cz), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0)), radius);
  const double a = std::atan2(onY.Z() - cz, onY.Y() - cy);
  const double b = std::atan2(onZ.Z() - cz, onZ.Y() - cy);
  Handle(Geom_Curve) arc = new Geom_TrimmedCurve(new Geom_Circle(circle), a, b);
  if (spline)
    arc = GeomConvert::CurveToBSplineCurve(arc);
  BRepBuilderAPI_MakeWire wire;
  wire.Add(line(gp_Pnt(0, 0, 0), gp_Pnt(0, 10, 0)));
  wire.Add(line(gp_Pnt(0, 10, 0), onY));
  wire.Add(BRepBuilderAPI_MakeEdge(arc).Edge());
  wire.Add(line(onZ, gp_Pnt(0, 0, 10)));
  wire.Add(line(gp_Pnt(0, 0, 10), gp_Pnt(0, 0, 0)));
  REQUIRE(wire.IsDone());
  return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(wire.Wire()).Face(),
                               gp_Vec(20, 0, 0))
      .Shape();
}

TopoDS_Shape HandBox() {
  return BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 0), 20, 10, 10).Shape();
}
std::vector<int> HandEdge(const TopoDS_Shape& box) {
  auto e = EdgesWhere(
      box, [](const gp_Pnt& p) { return Near(p.Y(), 10) && Near(p.Z(), 10); });
  REQUIRE(e.size() == 1);
  return e;
}

} // namespace

TEST_CASE("Closed-form blends are exact", "[blend_check]") {
  double v = 0.0;
  SECTION("a box edge: a cylinder") {
    const TopoDS_Shape box = HandBox();
    const auto c = Built(box, HandEdge(box), 2.0, &v);
    CHECK(c.verdict == blend::Verdict::Exact);
    CHECK(c.analytic == 1);
    CHECK(c.worstMm < 1e-13);
    CHECK_THAT(v, WithinRel(2000.0 - 20.0 * 4.0 * (1.0 - kPi / 4.0), 1e-9));
  }
  SECTION("three edges at a corner: three cylinders and a sphere") {
    const TopoDS_Shape box = HandBox();
    const auto edges = EdgesWhere(box, [](const gp_Pnt& p) {
      return Near(p.X(), 20) + Near(p.Y(), 10) + Near(p.Z(), 10) == 2;
    });
    REQUIRE(edges.size() == 3);
    const auto c = Built(box, edges, 2.0);
    CHECK(c.verdict == blend::Verdict::Exact);
    CHECK(c.analytic == 4);
    CHECK(c.cornersG1Only == 0);
  }
  SECTION("all twelve: the box grown by a ball") {
    const TopoDS_Shape box = HandBox();
    const auto edges = EdgesWhere(box, [](const gp_Pnt&) { return true; });
    REQUIRE(edges.size() == 12);
    const auto c = Built(box, edges, 2.0, &v);
    CHECK(c.verdict == blend::Verdict::Exact);
    CHECK(c.analytic == 20);
    // Steiner's formula on the 16 x 6 x 6 core.
    const double core = 16 * 6 * 6, area = 2 * (16 * 6 + 16 * 6 + 6 * 6),
                 edge = 4 * (16 + 6 + 6);
    CHECK_THAT(v,
               WithinRel(core + area * 2.0 + edge * kPi + 4.0 / 3.0 * kPi * 8.0,
                         1e-9));
  }
  SECTION("a plate's hole rim: a torus") {
    const TopoDS_Shape plate =
        BRepAlgoAPI_Cut(
            BRepPrimAPI_MakeBox(gp_Pnt(-20, -20, 0), 40, 40, 10).Shape(),
            BRepPrimAPI_MakeCylinder(6.0, 10.0).Shape())
            .Shape();
    const auto edges = EdgesWhere(plate, [](const gp_Pnt& p) {
      return Near(p.Z(), 10) && std::hypot(p.X(), p.Y()) < 7;
    });
    REQUIRE(edges.size() == 1);
    const auto c = Built(plate, edges, 1.5);
    CHECK(c.verdict == blend::Verdict::Exact);
    CHECK(c.analytic == 1);
  }
  SECTION("a step's inner edge: a concave cylinder") {
    const TopoDS_Shape step =
        BRepAlgoAPI_Cut(HandBox(),
                        BRepPrimAPI_MakeBox(gp_Pnt(0, 5, 5), 20, 5, 5).Shape())
            .Shape();
    const auto edges = EdgesWhere(
        step, [](const gp_Pnt& p) { return Near(p.Y(), 5) && Near(p.Z(), 5); });
    REQUIRE(edges.size() == 1);
    const auto c = Built(step, edges, 2.0, &v);
    CHECK(c.verdict == blend::Verdict::Exact);
    CHECK_THAT(v, WithinRel(1500.0 + 20.0 * 4.0 * (1.0 - kPi / 4.0), 1e-9));
  }
}

TEST_CASE("The samples find an analytic blend at their floor",
          "[blend_check]") {
  // The same cylinder as a spline: the sampled path's own floor, measured
  // where the shape is known, under a hundredth of the tolerance.
  const TopoDS_Shape box = HandBox();
  const auto c =
      blend::Check(box, HandEdge(box), 2.0, HandRounded(8, 8, 2.0, true));
  INFO(c.why);
  CHECK(c.verdict == blend::Verdict::Exact);
  CHECK(c.sampled == 1);
  CHECK(c.worstMm < 0.01 * blend::kSampledMm);
  CHECK(c.worstCurvature < 0.01 * blend::kSampledRel);
  CHECK(c.worstContactRad < 0.01 * blend::kContactRad);
}

TEST_CASE("The patch a blend's end leaves on a wall is the wall's",
          "[blend_check]") {
  // A thin bar against a longer block, their floors one face: the bar's
  // bottom edge ends on the block's side, and rounding it uncovers a corner
  // of that side, which the builder closes with a flat spline.
  const TopoDS_Shape bar =
      BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 0), gp_Pnt(5, 10, 10)).Shape();
  const TopoDS_Shape block =
      BRepPrimAPI_MakeBox(gp_Pnt(5, 0, 0), gp_Pnt(15, 20, 10)).Shape();
  ShapeUpgrade_UnifySameDomain one(BRepAlgoAPI_Fuse(bar, block).Shape());
  one.Build();
  const TopoDS_Shape s = one.Shape();
  const auto edges = EdgesWhere(
      s, [](const gp_Pnt& p) { return p.Distance(gp_Pnt(2.5, 10, 0)) < 1e-6; });
  REQUIRE(edges.size() == 1);
  double v = 0.0;
  const auto c = Built(s, edges, 2.0, &v);
  INFO(c.why);
  CHECK(c.verdict == blend::Verdict::Exact);
  CHECK_THAT(v,
             WithinRel(500.0 + 2000.0 - 5.0 * 4.0 * (1.0 - kPi / 4.0), 1e-9));
}

// A bar of radius `r2` from the axis of an upright one of radius `r1`, tilted
// `tilt` from square to it: the joint rounded `r`. The ball's centre runs on
// both bars grown by r, where a line of the grown small one meets the grown
// large one: a quadratic, so the spine is known at any angle.
TEST_CASE("A round where two bars meet is as far off as its sections say",
          "[blend_check]") {
  const double r1 = 8, r = 1;
  const auto [r2, tilt, least, most] =
      GENERATE(table<double, double, double, double>(
          {{5.0, 0.0, 1e-4, 1e-2}, {4.0, kPi / 4, 1e-3, 1e-1}}));
  INFO("radius " << r2 << " tilted " << tilt);
  const gp_Dir along(std::cos(tilt), 0, std::sin(tilt));
  const TopoDS_Shape tee =
      BRepAlgoAPI_Fuse(
          BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -40), gp_Dir(0, 0, 1)),
                                   r1, 80.0)
              .Shape(),
          BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 0), along), r2, 30.0)
              .Shape())
          .Shape();
  TopTools_IndexedMapOfShape edges, faces;
  TopExp::MapShapes(tee, TopAbs_EDGE, edges);
  std::vector<int> joint;
  for (int i = 1; i <= edges.Extent(); i++) {
    const BRepAdaptor_Curve c(TopoDS::Edge(edges(i)));
    if (c.GetType() != GeomAbs_Line && c.GetType() != GeomAbs_Circle)
      joint.push_back(i - 1);
  }
  REQUIRE_FALSE(joint.empty());
  const CADShape built =
      topo::EdgeBlendUnnamed(CADShape(tee), joint, EdgeBlendOp::Fillet, r);
  REQUIRE(built.IsValid());
  const auto c = blend::Check(tee, joint, r, built.GetShape());
  INFO(c.why);

  std::vector<gp_Pnt> spine;
  const gp_Vec d(along), side(0, 1, 0), up = d.Crossed(side);
  constexpr int kPlaces = 20000;
  for (int i = 0; i < kPlaces; i++) {
    const double t = 2 * kPi * i / kPlaces;
    const gp_Vec o =
        side * ((r2 + r) * std::cos(t)) + up * ((r2 + r) * std::sin(t));
    // |(o + s d) in x and y| = r1 + r, on the far side.
    const double a = d.X() * d.X(), b = 2 * o.X() * d.X(),
                 e = o.X() * o.X() + o.Y() * o.Y() - (r1 + r) * (r1 + r);
    const double s = (-b + std::sqrt(b * b - 4 * a * e)) / (2 * a);
    spine.push_back(gp_Pnt((o + d * s).XYZ()));
  }
  TopExp::MapShapes(built.GetShape(), TopAbs_FACE, faces);
  double off = 0.0;
  int measured = 0;
  for (int i = 1; i <= faces.Extent(); i++) {
    const BRepAdaptor_Surface s(TopoDS::Face(faces(i)));
    if (s.GetType() == GeomAbs_Plane || s.GetType() == GeomAbs_Cylinder)
      continue;
    for (int u = 0; u <= 40; u++)
      for (int v = 0; v <= 10; v++) {
        const gp_Pnt p =
            s.Value(s.FirstUParameter() +
                        (s.LastUParameter() - s.FirstUParameter()) * u / 40,
                    s.FirstVParameter() +
                        (s.LastVParameter() - s.FirstVParameter()) * v / 10);
        double nearest = 1e9;
        for (const gp_Pnt& q : spine)
          nearest = std::min(nearest, q.Distance(p));
        off = std::max(off, std::abs(nearest - r));
        measured++;
      }
  }
  REQUIRE(measured > 0);
  INFO("by its sections " << off << " mm, by the check " << c.worstMm);
  // The check measures along the face's own normal, so it is of the same
  // size, not the same number.
  CHECK(c.verdict == blend::Verdict::Off);
  CHECK(off > least);
  CHECK(off < most);
  CHECK(c.worstMm > 0.5 * off);
  CHECK(c.worstMm < 5.0 * off);
}

TEST_CASE("The rolling-ball check catches each planted error",
          "[blend_check]") {
  const TopoDS_Shape box = HandBox();
  const std::vector<int> edge = HandEdge(box);
  const bool spline = GENERATE(false, true);
  INFO((spline ? "as a spline" : "as a cylinder"));
  const auto check = [&](double cy, double cz, double radius) {
    const auto c =
        blend::Check(box, edge, 2.0, HandRounded(cy, cz, radius, spline));
    UNSCOPED_INFO(c.why << " worst " << c.worstMm << " contact "
                        << c.worstContactRad);
    return c;
  };
  REQUIRE(check(8, 8, 2.0).verdict == blend::Verdict::Exact);
  SECTION("a radius of 1.001 r, tangent to both faces") {
    const auto c = check(10 - 2.002, 10 - 2.002, 2.002);
    CHECK(c.verdict == blend::Verdict::Off);
    CHECK(c.worstContactRad < blend::kContactRad); // not by its contact
  }
  SECTION("an axis 1e-4 mm away") {
    const auto c = check(8 + 1e-4, 8, 2.0);
    CHECK(c.verdict == blend::Verdict::Off);
    CHECK_THAT(c.worstMm, WithinRel(1e-4, 0.05));
  }
  SECTION("a contact edge kinked by 1e-3 rad") {
    // The ball sunk by r (1 - cos 1e-3) = 5e-7 r past each face crosses it
    // at 1e-3 rad: 1 um of the radius's 2 mm under the samples' tolerance.
    const double d = 2.0 * (1.0 - std::cos(1e-3));
    const auto c = check(8 + d, 8 + d, 2.0);
    CHECK(c.verdict == blend::Verdict::Off);
    if (spline) { // by its contact alone; a cylinder is by its axis
      CHECK_THAT(c.worstContactRad, WithinRel(1e-3, 0.01));
      CHECK(c.worstMm < blend::kSampledRel * 2.0);
    }
  }
  SECTION("no blend at all") {
    const auto c = blend::Check(box, edge, 2.0, box);
    CHECK(c.verdict != blend::Verdict::Exact);
  }
  SECTION("the blend of another edge") {
    const auto other = EdgesWhere(
        box, [](const gp_Pnt& p) { return Near(p.Y(), 0) && Near(p.Z(), 0); });
    CHECK(
        blend::Check(box, other, 2.0, HandRounded(8, 8, 2.0, spline)).verdict !=
        blend::Verdict::Exact);
  }
}
