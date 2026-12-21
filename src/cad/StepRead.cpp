// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "cad/StepRead.h"

#include <BRep_Builder.hxx>
#include <BRep_GCurve.hxx>
#include <BRep_ListIteratorOfListOfCurveRepresentation.hxx>
#include <BRep_TEdge.hxx>
#include <BRep_Tool.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_Line.hxx>
#include <Geom_Line.hxx>
#include <Precision.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Iterator.hxx>

#include <gp_Lin.hxx>
#include <gp_Lin2d.hxx>

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

namespace cad {

namespace {

// How far a point at parameter t moves when the same line is evaluated
// another way, as a part of |t|: measured on nist_stc_07, 1.3e-7 mm at
// 2.5e6 mm.
constexpr double kFarLineNoise = 5e-14;

// `curve` with its parameter counted from `t0`: a line from a nearer origin,
// a spline with its knots moved. Null for any other curve.
Handle(Geom2d_Curve)
    CountedFrom(const Handle(Geom2d_Curve) & curve, double t0) {
  if (const auto line = Handle(Geom2d_Line)::DownCast(curve); !line.IsNull())
    return new Geom2d_Line(line->Value(t0), line->Lin2d().Direction());
  if (const auto spline = Handle(Geom2d_BSplineCurve)::DownCast(curve);
      !spline.IsNull() && !spline->IsPeriodic()) {
    const auto moved = Handle(Geom2d_BSplineCurve)::DownCast(spline->Copy());
    TColStd_Array1OfReal knots(1, moved->NbKnots());
    moved->Knots(knots);
    for (int k = knots.Lower(); k <= knots.Upper(); k++)
      knots(k) -= t0;
    moved->SetKnots(knots);
    return moved;
  }
  return {};
}

} // namespace

int NearLineOrigins(const TopoDS_Shape& shape) {
  int moved = 0;
  if (shape.IsNull())
    return moved;
  // Where the noise reaches a tenth of the confusion distance.
  const double far = 0.1 * Precision::Confusion() / kFarLineNoise;
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(shape, TopAbs_EDGE, edges);
  BRep_Builder builder;
  for (int i = 1; i <= edges.Extent(); i++) {
    const TopoDS_Edge edge = TopoDS::Edge(edges(i));
    if (BRep_Tool::Degenerated(edge))
      continue;
    TopLoc_Location location;
    double first = 0.0, last = 0.0;
    const auto line = Handle(Geom_Line)::DownCast(
        BRep_Tool::Curve(edge, location, first, last));
    if (line.IsNull() || std::max(std::abs(first), std::abs(last)) < far)
      continue;
    // Only its two ends: a vertex inside the edge keeps a parameter of its
    // own.
    int vertices = 0;
    for (TopoDS_Iterator it(edge); it.More(); it.Next())
      vertices++;
    bool whole = vertices == 2;
    // Every representation is worked out before the first is written: an
    // edge with one this cannot move is left as it was.
    std::vector<
        std::pair<Handle(BRep_CurveRepresentation),
                  std::pair<Handle(Geom2d_Curve), Handle(Geom2d_Curve)>>>
        pcurves;
    const auto tedge = Handle(BRep_TEdge)::DownCast(edge.TShape());
    for (BRep_ListIteratorOfListOfCurveRepresentation it(tedge->Curves());
         whole && it.More(); it.Next()) {
      const Handle(BRep_CurveRepresentation) & rep = it.Value();
      if (rep->IsCurve3D() || rep->IsRegularity())
        continue;
      const auto ranged = Handle(BRep_GCurve)::DownCast(rep);
      if (!rep->IsCurveOnSurface() || ranged.IsNull()) {
        whole = false; // a polygon: parameters of its own
        break;
      }
      double a = 0.0, b = 0.0;
      ranged->Range(a, b);
      const bool closed = rep->IsCurveOnClosedSurface();
      const Handle(Geom2d_Curve) one = CountedFrom(rep->PCurve(), first);
      const Handle(Geom2d_Curve) two =
          closed ? CountedFrom(rep->PCurve2(), first) : Handle(Geom2d_Curve)();
      whole = a == first && b == last && !one.IsNull() &&
              (!closed || !two.IsNull());
      pcurves.push_back({rep, {one, two}});
    }
    if (!whole)
      continue;
    for (BRep_ListIteratorOfListOfCurveRepresentation it(tedge->ChangeCurves());
         it.More(); it.Next())
      if (it.Value()->IsCurve3D())
        it.Value()->Curve3D(
            new Geom_Line(line->Value(first), line->Lin().Direction()));
    for (const auto& [rep, curves] : pcurves) {
      rep->PCurve(curves.first);
      if (!curves.second.IsNull())
        rep->PCurve2(curves.second);
    }
    builder.Range(edge, 0.0, last - first);
    moved++;
  }
  return moved;
}

void SetAsideLooseGeometry(CADKernel::ImportedModel& model, bool surfaces) {
  const auto has = [&](const CADKernel::ImportedInstance& inst,
                       TopAbs_ShapeEnum type) {
    const TopoDS_Shape& s = model.products[inst.product].shape.GetShape();
    return !s.IsNull() && TopExp_Explorer(s, type).More();
  };
  const bool anySolid =
      std::any_of(model.instances.begin(), model.instances.end(),
                  [&](const auto& inst) { return has(inst, TopAbs_SOLID); });
  for (CADKernel::ImportedInstance& inst : model.instances) {
    if (!has(inst, TopAbs_FACE))
      inst.setAside = "points and curves only";
    else if (surfaces && anySolid && !inst.component &&
             inst.placement == SIZE_MAX && !has(inst, TopAbs_SOLID))
      inst.setAside = "a surface, not a solid";
  }
}

} // namespace cad
