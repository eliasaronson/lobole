// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// The sharpest convex turn of a surface (docs/inspect/README.md#edge-radius):
// a sharp edge reads 0, a filleted one its fillet, a hole is not an edge,
// and `facing` keeps only what faces that way.

#include "core/Feature.h"
#include "core/MeasureRadius.h"

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRep_Tool.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <gp_Ax2.hxx>

#include <cmath>

using Catch::Approx;

namespace {

Body Make(const TopoDS_Shape& s) {
  Body b;
  b.name = "body";
  b.shape = CADShape(s);
  return b;
}

TopoDS_Shape Box() {
  return BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 0), 40, 20, 10).Shape();
}

// The box with every edge rounded, or only the one along Y at x 40, z 10.
TopoDS_Shape Rounded(double r, bool onlyFrontTop) {
  const TopoDS_Shape box = Box();
  BRepFilletAPI_MakeFillet f(box);
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(box, TopAbs_EDGE, edges);
  for (int i = 1; i <= edges.Extent(); i++) {
    const TopoDS_Edge e = TopoDS::Edge(edges(i));
    if (onlyFrontTop) {
      TopTools_IndexedMapOfShape vs;
      TopExp::MapShapes(e, TopAbs_VERTEX, vs);
      bool front = true;
      for (int k = 1; k <= vs.Extent(); k++) {
        const gp_Pnt p = BRep_Tool::Pnt(TopoDS::Vertex(vs(k)));
        front =
            front && std::abs(p.X() - 40) < 1e-6 && std::abs(p.Z() - 10) < 1e-6;
      }
      if (!front)
        continue;
    }
    f.Add(r, e);
  }
  f.Build();
  REQUIRE(f.IsDone());
  return f.Shape();
}

Measure::RadiusReport Min(const TopoDS_Shape& s, Measure::RadiusQuery q = {}) {
  const auto r = Measure::MinConvexRadius({Make(s)}, q);
  REQUIRE(r.has_value());
  return *r;
}

Measure::RadiusQuery Facing(glm::dvec3 d, double within) {
  Measure::RadiusQuery q;
  q.facing = d;
  q.withinDeg = within;
  return q;
}

} // namespace

TEST_CASE("a sharp convex edge reads 0", "[inspect][radius]") {
  const auto r = Min(Box());
  CHECK(r.found);
  CHECK(r.sharp);
  CHECK(r.radiusMm == 0.0);
  CHECK(r.edgeIndex >= 0);
}

TEST_CASE("a part rounded all over reads its fillet: 2 mm fails 3, 4 passes",
          "[inspect][radius]") {
  const auto two = Min(Rounded(2.0, false));
  CHECK_FALSE(two.sharp);
  CHECK(two.radiusMm == Approx(2.0).margin(1e-3));
  CHECK(two.radiusMm < 3.0);
  const auto four = Min(Rounded(4.0, false));
  CHECK(four.radiusMm == Approx(4.0).margin(1e-3));
  CHECK(four.radiusMm >= 3.0);
}

TEST_CASE("facing keeps only the surface that faces that way",
          "[inspect][radius]") {
  const TopoDS_Shape s = Rounded(4.0, true);
  // Within 30 degrees of +X: the rounded front-top edge only.
  const auto front = Min(s, Facing({1, 0, 0}, 30));
  CHECK(front.found);
  CHECK_FALSE(front.sharp);
  CHECK(front.radiusMm == Approx(4.0).margin(1e-3));
  CHECK(front.normal.x > 0.8);
  // Wider, the front's sharp edges come in.
  const auto wide = Min(s, Facing({1, 0, 0}, 60));
  CHECK(wide.sharp);
  // Nothing convex faces -X within 30 degrees: a flat back.
  CHECK_FALSE(Min(s, Facing({-1, 0, 0}, 30)).found);
}

TEST_CASE("a hole turns the other way: it is not an edge",
          "[inspect][radius]") {
  const TopoDS_Shape cyl =
      BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 5.0,
                               10.0)
          .Shape();
  // The pin's side, facing +X, is convex at its radius...
  const auto pin = Min(cyl, Facing({1, 0, 0}, 10));
  CHECK(pin.found);
  CHECK(pin.radiusMm == Approx(5.0).margin(1e-6));
  // ...the same cylinder as a hole is concave everywhere it faces +X.
  const TopoDS_Shape plate =
      BRepPrimAPI_MakeBox(gp_Pnt(-20, -20, 0), 40, 40, 10).Shape();
  const TopoDS_Shape holed = BRepAlgoAPI_Cut(plate, cyl).Shape();
  CHECK_FALSE(Min(holed, Facing({1, 0, 0}, 10)).found);
}

TEST_CASE("away_from follows the outside of a ring round its axis",
          "[inspect][radius]") {
  // A ring (outer R 50, inner R 40, 10 tall, along Z) whose OUTER rims are
  // rounded 2 mm and whose inner rims are sharp: the outside of a panel
  // that wraps round, which faces a different way at each place.
  const TopoDS_Shape outer =
      BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 50.0,
                               10.0)
          .Shape();
  const TopoDS_Shape inner =
      BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -1), gp_Dir(0, 0, 1)), 40.0,
                               12.0)
          .Shape();
  const TopoDS_Shape ring = BRepAlgoAPI_Cut(outer, inner).Shape();
  BRepFilletAPI_MakeFillet f(ring);
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(ring, TopAbs_EDGE, edges);
  for (int i = 1; i <= edges.Extent(); i++) {
    const TopoDS_Edge e = TopoDS::Edge(edges(i));
    TopTools_IndexedMapOfShape vs;
    TopExp::MapShapes(e, TopAbs_VERTEX, vs);
    const gp_Pnt p = BRep_Tool::Pnt(TopoDS::Vertex(vs(1)));
    if (std::hypot(p.X(), p.Y()) > 45.0 && !BRep_Tool::Degenerated(e) &&
        (std::abs(p.Z()) < 1e-6 || std::abs(p.Z() - 10.0) < 1e-6))
      f.Add(2.0, e);
  }
  f.Build();
  REQUIRE(f.IsDone());
  const TopoDS_Shape s = f.Shape();

  // Unfiltered: the inner rims are sharp.
  CHECK(Min(s).sharp);
  // No one direction is the outside: within 60 degrees of +X takes the
  // inner rim on the -X side (its faces' mean leans 45 degrees from +X).
  CHECK(Min(s, Facing({1, 0, 0}, 60)).sharp);
  // Away from the axis, all the way round: the rounding, and nothing else.
  Measure::RadiusQuery q;
  q.awayFrom = glm::dvec3(0, 0, 5);
  q.awayAxis = glm::dvec3(0, 0, 1);
  q.withinDeg = 60;
  const auto out = Min(s, q);
  REQUIRE(out.found);
  CHECK_FALSE(out.sharp);
  CHECK(out.radiusMm == Approx(2.0).margin(1e-3));
  // Away from a point (the ring's centre): the same outside.
  Measure::RadiusQuery pt;
  pt.awayFrom = glm::dvec3(0, 0, 5);
  pt.withinDeg = 60;
  const auto fromPoint = Min(s, pt);
  REQUIRE(fromPoint.found);
  CHECK(fromPoint.radiusMm == Approx(2.0).margin(1e-3));
}
