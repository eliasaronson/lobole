// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// The scoreboard's decision whether a rolling-ball blend exists
// (tests/blend_exists.h), on solids whose answer is worked out by hand, both
// ways: what it calls a blend is one, and what is not one it does not.

#include <catch2/catch_test_macros.hpp>

#include "blend_exists.h"
#include "core/ElementHistory.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>

#include <cmath>
#include <functional>

using blendscore::Exists;

namespace {

TopoDS_Shape Box(double x0, double y0, double z0, double x1, double y1,
                 double z1) {
  return BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, z0), gp_Pnt(x1, y1, z1)).Shape();
}
TopoDS_Shape Bar(double x, double y, double z, double r, double h,
                 const gp_Dir& along = gp_Dir(0, 0, 1)) {
  return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y, z), along), r, h).Shape();
}
TopoDS_Shape Cut(const TopoDS_Shape& a, const TopoDS_Shape& b) {
  return BRepAlgoAPI_Cut(a, b).Shape();
}
TopoDS_Shape Fuse(const TopoDS_Shape& a, const TopoDS_Shape& b) {
  return BRepAlgoAPI_Fuse(a, b).Shape();
}
bool Near(double a, double b) { return std::abs(a - b) < 1e-6; }

blendscore::Decision AtAll(const TopoDS_Shape& s,
                           const std::vector<gp_Pnt>& middles, double r) {
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(s, TopAbs_EDGE, edges);
  std::vector<int> picked;
  for (int i = 1; i <= edges.Extent(); i++) {
    const BRepAdaptor_Curve c(TopoDS::Edge(edges(i)));
    for (const gp_Pnt& middle : middles)
      if (c.Value(0.5 * (c.FirstParameter() + c.LastParameter()))
              .Distance(middle) < 1e-6)
        picked.push_back(i - 1);
  }
  REQUIRE(picked.size() == middles.size());
  std::vector<std::vector<int>> contours;
  for (const auto& c :
       topo::EdgeBlendContours(CADShape(s), picked, EdgeBlendOp::Fillet))
    contours.push_back(c.edges);
  const auto d = blendscore::Decide(s, picked, contours, r);
  UNSCOPED_INFO("r " << r << ": " << d.cls << ", "
                     << blendscore::ExistsName(d.exists) << " (" << d.why
                     << ")");
  return d;
}
blendscore::Decision At(const TopoDS_Shape& s, const gp_Pnt& middle, double r) {
  return AtAll(s, {middle}, r);
}

} // namespace

TEST_CASE("A blend exists where a ball rolls and only there",
          "[blend_exists]") {
  SECTION("a box edge: up to the faces' width") {
    const TopoDS_Shape box = Box(0, 0, 0, 20, 10, 6);
    const gp_Pnt e(10, 10, 6);
    const auto small = At(box, e, 2.0);
    CHECK(small.exists == Exists::Yes);
    CHECK(small.v1);
    CHECK(small.cls == "plane convex edge");
    CHECK(At(box, e, 5.8).exists == Exists::Yes);
    const auto wide = At(box, e, 6.5); // the 6 mm side is all taken
    CHECK(wide.exists != Exists::Yes);
    CHECK_FALSE(wide.v1);
  }
  SECTION("a hole in the way, however small") {
    // A 0.4 mm bore whose near side is 1.8 mm from the edge.
    const TopoDS_Shape s =
        Cut(Box(0, 0, 0, 100, 10, 6), Bar(37.3, 8, 0, 0.2, 6));
    CHECK(At(s, gp_Pnt(50, 10, 6), 1.7).exists == Exists::Yes);
    CHECK(At(s, gp_Pnt(50, 10, 6), 1.9).exists != Exists::Yes);
    CHECK(At(s, gp_Pnt(50, 10, 6), 4.0).exists != Exists::Yes);
  }
  SECTION("an inner edge, and a boss standing in its corner") {
    const TopoDS_Shape step =
        Cut(Box(0, 0, 0, 40, 20, 20), Box(0, 10, 10, 40, 20, 20));
    const gp_Pnt e(20, 10, 10);
    const auto d = At(step, e, 3.0);
    CHECK(d.exists == Exists::Yes);
    CHECK(d.cls == "plane concave edge");
    CHECK(At(step, e, 10.5).exists != Exists::Yes);
    const TopoDS_Shape boss = Fuse(step, Bar(20, 14, 9, 1, 5));
    CHECK(At(boss, e, 2.5).exists == Exists::Yes);
    CHECK(At(boss, e, 3.5).exists != Exists::Yes);
  }
  SECTION("a shaft's end: to its radius") {
    const TopoDS_Shape shaft = Bar(0, 0, 0, 5, 20);
    const gp_Pnt rim(-5, 0, 20);
    const auto d = At(shaft, rim, 4.9);
    CHECK(d.exists == Exists::Yes);
    CHECK(d.cls == "cylinder+plane convex rim");
    CHECK(At(shaft, rim, 5.1).exists == Exists::No);
  }
  SECTION("round a stadium's end: past the end's radius it is not told") {
    // Unlike a shaft's: the rounds along the two sides may still meet with
    // the end's own round gone.
    const TopoDS_Shape stadium =
        Fuse(Fuse(Box(-10, -3, 0, 10, 3, 9), Bar(10, 0, 0, 3, 9)),
             Bar(-10, 0, 0, 3, 9));
    TopTools_IndexedMapOfShape edges;
    TopExp::MapShapes(stadium, TopAbs_EDGE, edges);
    std::vector<int> picked;
    for (int i = 1; i <= edges.Extent(); i++) {
      const BRepAdaptor_Curve c(TopoDS::Edge(edges(i)));
      if (c.Value(0.5 * (c.FirstParameter() + c.LastParameter()))
              .Distance(gp_Pnt(0, 3, 9)) < 1e-6)
        picked.push_back(i - 1);
    }
    REQUIRE(picked.size() == 1);
    // No contours given: the chain is walked here, all round the top.
    const auto d = blendscore::Decide(stadium, picked, {}, 1.0);
    INFO(d.cls << ", " << d.why);
    CHECK(d.cls.find("chain") != std::string::npos);
    CHECK_FALSE(d.v1);
    CHECK(blendscore::Decide(stadium, picked, {}, 3.5).exists ==
          Exists::Unknown);
  }
  SECTION("a bore's rim: to the plate's side, whatever its radius") {
    const TopoDS_Shape plate =
        Cut(Box(-10, -10, 0, 10, 10, 8), Bar(0, 0, 0, 1, 8));
    CHECK(At(plate, gp_Pnt(-1, 0, 8), 7.5).exists == Exists::Yes);
    CHECK(At(plate, gp_Pnt(-1, 0, 8), 8.5).exists != Exists::Yes);
  }
  SECTION("two bores joined across: a rim no plane is on") {
    const TopoDS_Shape tee =
        Fuse(Bar(0, 0, -30, 10, 60), Bar(0, 0, 0, 5, 30, gp_Dir(1, 0, 0)));
    TopTools_IndexedMapOfShape edges;
    TopExp::MapShapes(tee, TopAbs_EDGE, edges);
    // The kernel leaves the joint in two pieces, met at the small one's
    // seam: picked together they are the one closed contour.
    std::vector<gp_Pnt> joint;
    for (int i = 1; i <= edges.Extent(); i++) {
      const BRepAdaptor_Curve c(TopoDS::Edge(edges(i)));
      if (c.GetType() != GeomAbs_Line && c.GetType() != GeomAbs_Circle)
        joint.push_back(
            c.Value(0.5 * (c.FirstParameter() + c.LastParameter())));
    }
    REQUIRE(joint.size() == 2);
    const auto d = AtAll(tee, joint, 1.0);
    CHECK(d.exists == Exists::Yes);
    CHECK(d.cls == "cylinder concave chain");
    // On the small bar's own end, 20 mm out, and past it.
    CHECK(AtAll(tee, joint, 19.0).exists == Exists::Yes);
    CHECK(AtAll(tee, joint, 25.0).exists != Exists::Yes);
    // Picked alone, a piece runs on into the other.
    CHECK_FALSE(At(tee, joint[0], 1.0).v1);
  }
  SECTION("an edge that ends on a wall, and at a pocket's corner") {
    // The end's face loses the blend's section (a wall over an inner edge)
    // or grows by it (a pocket's rim, at the wall square to it).
    const TopoDS_Shape pocket =
        Cut(Box(0, 0, 0, 40, 30, 20), Box(10, 10, 10, 30, 20, 20));
    CHECK(At(pocket, gp_Pnt(20, 10, 20), 2.0).exists == Exists::Yes); // rim
    CHECK(At(pocket, gp_Pnt(20, 10, 10), 2.0).exists == Exists::Yes); // floor
    CHECK(At(pocket, gp_Pnt(20, 10, 20), 9.9).exists != Exists::Yes);
  }
  SECTION("an edge that ends on a cylinder") {
    // The bore through the box's edge leaves each piece ending on its wall.
    const TopoDS_Shape s = Cut(Box(0, 0, 0, 40, 20, 20), Bar(20, 20, 0, 5, 20));
    const auto d = At(s, gp_Pnt(7.5, 20, 20), 2.0);
    CHECK(d.exists == Exists::Yes);
    CHECK(d.cls == "plane convex edge");
  }
  SECTION("a slanted end: past the end's own short edge") {
    // A prism whose end slopes, its top running 3 mm further than its foot:
    // the round reaches that end's edges inside their lengths, or does not.
    BRepBuilderAPI_MakePolygon p;
    for (const gp_Pnt& q : {gp_Pnt(0, 0, 0), gp_Pnt(20, 0, 0),
                            gp_Pnt(23, 0, 10), gp_Pnt(0, 0, 10)})
      p.Add(q);
    p.Close();
    const TopoDS_Shape s =
        BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(p.Wire()).Face(),
                              gp_Vec(0, 10, 0))
            .Shape();
    CHECK(At(s, gp_Pnt(11.5, 0, 10), 3.0).exists == Exists::Yes);
    CHECK(At(s, gp_Pnt(11.5, 0, 10), 10.5).exists != Exists::Yes);
  }
  SECTION("what the solver's first version does not take is not decided") {
    // A rounded pocket corner: the rim runs on into an edge not picked.
    const TopoDS_Shape slot =
        Fuse(Box(-10, -3, 0, 10, 3, 5), Bar(10, 0, 0, 3, 5));
    const auto d = At(slot, gp_Pnt(0, 3, 5), 1.0);
    CHECK_FALSE(d.v1);
    CHECK(d.exists == Exists::Unknown);
    CHECK(d.cls.find("unpicked-tangent") != std::string::npos);
  }
  SECTION("blends that meet at a box's corner, and across its face") {
    const TopoDS_Shape box = Box(0, 0, 0, 20, 10, 6);
    const gp_Pnt x(10, 10, 6), y(20, 5, 6), z(20, 10, 3);
    const auto three = AtAll(box, {x, y, z}, 2.0);
    CHECK(three.exists == Exists::Yes);
    CHECK(three.cls == "plane convex several corner3");
    CHECK(AtAll(box, {x, y, z}, 5.0).exists == Exists::Yes);
    CHECK(AtAll(box, {x, y, z}, 6.5).exists != Exists::Yes);
    const auto two = AtAll(box, {x, y}, 2.0);
    CHECK(two.exists == Exists::Yes);
    CHECK(two.cls == "plane convex several corner2");
    // Two rounds on the 10 mm face, from its two sides: they meet at 5.
    CHECK(AtAll(box, {x, gp_Pnt(10, 0, 6)}, 4.5).exists == Exists::Yes);
    CHECK(AtAll(box, {x, gp_Pnt(10, 0, 6)}, 5.5).exists != Exists::Yes);
  }
}
