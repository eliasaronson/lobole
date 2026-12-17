// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// cad::BuildSection (cad/NonDestructiveBoolean.h): the section of a body by
// a plane, asked for with what keeps it cheap on a long B-spline face.

#include "TestPaths.h"
#include "cad/NonDestructiveBoolean.h"

#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepGProp.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <TColStd_Array1OfInteger.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TColgp_Array2OfPnt.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Pln.hxx>

#include <algorithm>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <string>

namespace {

// A thread's flank: a ruled B-spline between two helices, degree 1 x 2,
// five turns of pitch 1.5 over `spans` knot spans.
Handle(Geom_BSplineSurface) Flank(int spans) {
  const auto helix = [](double r, double t) {
    const double a = t * 5.0 * 2.0 * M_PI;
    return gp_Pnt(r * std::cos(a), r * std::sin(a), t * 7.5 + (r - 10.0) * 0.4);
  };
  const int nv = spans + 2;
  TColgp_Array2OfPnt poles(1, 2, 1, nv);
  for (int j = 1; j <= nv; j++) {
    const double t = j == 1 ? 0.0 : (j == nv ? 1.0 : (j - 1.5) / spans);
    poles(1, j) = helix(10.0, t);
    poles(2, j) = helix(12.0, t);
  }
  TColStd_Array1OfReal uKnots(1, 2), vKnots(1, spans + 1);
  TColStd_Array1OfInteger uMults(1, 2), vMults(1, spans + 1);
  uKnots(1) = 0.0;
  uKnots(2) = 1.0;
  uMults(1) = uMults(2) = 2;
  for (int i = 1; i <= spans + 1; i++) {
    vKnots(i) = double(i - 1) / spans;
    vMults(i) = (i == 1 || i == spans + 1) ? 3 : 1;
  }
  return new Geom_BSplineSurface(poles, uKnots, vKnots, uMults, vMults, 1, 2);
}

struct Counted {
  int edges = 0;
  int knots = 0;    // of the section's curves
  int searched = 0; // curve/face pairs with no p-curve to judge them by
  double length = 0.0;
  double off = 0.0; // the farthest point of a curve from the flank
};

Counted Count(BRepAlgoAPI_Section& sec, const TopoDS_Face& flank,
              const TopoDS_Face& plane) {
  Counted c;
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(sec.Shape(), TopAbs_EDGE, edges);
  c.edges = edges.Extent();
  const Handle(Geom_Surface) surface = BRep_Tool::Surface(flank);
  GeomAPI_ProjectPointOnSurf onFlank;
  onFlank.Init(surface, 0.0, 1.0, 0.0, 1.0);
  for (int i = 1; i <= edges.Extent(); i++) {
    const TopoDS_Edge& e = TopoDS::Edge(edges(i));
    double a = 0.0, b = 0.0;
    const Handle(Geom_Curve) curve = BRep_Tool::Curve(e, a, b);
    REQUIRE(!curve.IsNull());
    const Handle(Geom_BSplineCurve) spline =
        Handle(Geom_BSplineCurve)::DownCast(curve);
    if (!spline.IsNull())
      c.knots += spline->NbKnots();
    TopoDS_Shape face;
    double a2 = 0.0, b2 = 0.0;
    REQUIRE(sec.HasAncestorFaceOn1(e, face));
    c.searched +=
        BRep_Tool::CurveOnSurface(e, TopoDS::Face(face), a2, b2).IsNull();
    REQUIRE(sec.HasAncestorFaceOn2(e, face));
    Standard_Boolean stored = Standard_False;
    BRep_Tool::CurveOnSurface(e, TopoDS::Face(face), a2, b2, &stored);
    c.searched += !stored; // a plane's is made up where none is stored
    for (int k = 0; k <= 10; k++) {
      onFlank.Perform(curve->Value(a + (b - a) * (k + 0.37) / 11.0));
      REQUIRE(onFlank.NbPoints() > 0);
      c.off = std::max(c.off, double(onFlank.LowerDistance()));
    }
  }
  GProp_GProps length;
  BRepGProp::LinearProperties(sec.Shape(), length);
  c.length = length.Mass();
  return c;
}

} // namespace

// A BRepAlgoAPI_Section asked for neither p-curves nor an approximation
// finds each curve's tolerance by projecting points of it onto both faces, a
// search of the whole surface each, and hands on a curve with a knot at
// every step of the walk. The WORK is counted here, not the time: the pairs
// left to that search, and the knots every later stage goes over (1,500
// on these ten curves as OpenCASCADE builds it, 20 here). On Öhlins' damper
// they are 609 s of CPU against 39 (docs/performance/README.md#sections).
TEST_CASE("A section of a thread flank is neither searched nor stepped",
          "[section][occ]") {
  const TopoDS_Face flank =
      BRepBuilderAPI_MakeFace(Flank(100), Precision::Confusion()).Face();
  const TopoDS_Face plane =
      BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(0.3, 0, 0), gp_Dir(1, 0, 0)), -50,
                              50, -50, 50)
          .Face();

  BRepAlgoAPI_Section sec;
  REQUIRE(cad::BuildSection(sec, flank, plane));
  const Counted ours = Count(sec, flank, plane);
  CHECK(ours.edges == 10); // twice a turn
  CHECK(ours.searched == 0);
  CHECK(ours.knots < 100);

  // The same answer as the plain build's.
  BRepAlgoAPI_Section plain;
  REQUIRE(cad::BuildNonDestructive(plain, flank, plane));
  const Counted theirs = Count(plain, flank, plane);
  CHECK(theirs.edges == ours.edges);
  CHECK(theirs.searched == 2 * theirs.edges); // what the defaults leave out
  CHECK(theirs.knots > 1000);
  CHECK(ours.length == Catch::Approx(theirs.length).epsilon(1e-6));
  CHECK(ours.off < 1e-6); // mm
}

// The body of the fuzz/30 fillet has a surface with a spiked pole, where the
// walk's parameters jump and the approximation leaves the curve: 111 m of
// edge for 69 mm, at a tolerance of 68 mm. The kernel's own tolerance gives
// it away, and the section is the plain one.
TEST_CASE("A section the approximation loses is built the plain way",
          "[section][occ]") {
  TopoDS_Shape body;
  BRep_Builder builder;
  REQUIRE(BRepTools::Read(body,
                          (std::string(TestSourceDir()) +
                           "/tests/fixtures/occ/fillet-orientation-probe.brep")
                              .c_str(),
                          builder));
  Bnd_Box box;
  BRepBndLib::AddOptimal(body, box, Standard_False, Standard_False);
  const gp_Pnt lo = box.CornerMin(), hi = box.CornerMax();
  const gp_Pnt mid((lo.XYZ() + hi.XYZ()) * 0.5);
  const double half = 2.0 * lo.Distance(hi);
  const TopoDS_Face plane =
      BRepBuilderAPI_MakeFace(gp_Pln(mid, gp_Dir(0, 0, 1)), -half, half, -half,
                              half)
          .Face();
  BRepAlgoAPI_Section sec;
  REQUIRE(cad::BuildSection(sec, body, plane));
  GProp_GProps length;
  BRepGProp::LinearProperties(sec.Shape(), length);
  CHECK(length.Mass() == Catch::Approx(69.0393).margin(1e-3));
  CHECK(BRep_Tool::MaxTolerance(sec.Shape(), TopAbs_EDGE) < 1e-3);
}
