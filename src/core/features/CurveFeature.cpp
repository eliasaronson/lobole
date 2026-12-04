// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/features/CurveFeature.h"
#include "core/BentPath.h"
#include "core/HelicalSweep.h"
#include "core/ModelSpace.h"
#include "core/RouteHermite.h"

#include "common/Logger.h"
#include "core/Angles.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <GCPnts_TangentialDeflection.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <Standard_Failure.hxx>
#include <TColStd_Array1OfInteger.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <TColgp_HArray1OfPnt.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax3.hxx>
#include <gp_Dir.hxx>
#include <gp_Lin2d.hxx>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

namespace {

gp_Pnt ToPnt(const glm::dvec3& v) { return gp_Pnt(v.x, v.y, v.z); }

// Tessellates a built edge into a world-space polyline with GCPnts adaptive
// sampling (angular + curvature deflection), the same shape the viewport draws
// and a good-enough representation for measure. Returns false on an empty
// sampling.
bool TessellateEdge(const TopoDS_Edge& edge, std::vector<glm::dvec3>& out) {
  BRepAdaptor_Curve adaptor(edge);
  GCPnts_TangentialDeflection tess(adaptor, /*angularDeflection=*/0.1,
                                   /*curvatureDeflection=*/0.05,
                                   /*minPoints=*/2);
  const int n = tess.NbPoints();
  if (n < 2)
    return false;
  out.clear();
  out.reserve(n);
  for (int i = 1; i <= n; i++) {
    const gp_Pnt p = tess.Value(i);
    out.emplace_back(p.X(), p.Y(), p.Z());
  }
  return true;
}

// The same, for a wire of several edges: each edge sampled in order, without
// repeating the point where two of them meet.
bool TessellateWire(const TopoDS_Wire& wire, std::vector<glm::dvec3>& out) {
  out.clear();
  for (TopExp_Explorer ex(wire, TopAbs_EDGE); ex.More(); ex.Next()) {
    std::vector<glm::dvec3> piece;
    if (!TessellateEdge(TopoDS::Edge(ex.Current()), piece))
      return false;
    for (size_t i = 0; i < piece.size(); i++) {
      if (i == 0 && !out.empty() && glm::length(piece[i] - out.back()) < 1e-6)
        continue;
      out.push_back(piece[i]);
    }
  }
  return out.size() >= 2;
}

// Clamped-uniform B-spline through control poles in world space (the 3D twin of
// SketchProfile's MakeBSplineCurve). Degree is reduced so few poles stay valid.
Handle(Geom_BSplineCurve)
    ControlPolyCurve(const std::vector<glm::dvec3>& poles, int degree) {
  const int nPoles = static_cast<int>(poles.size());
  const int p = std::clamp(degree > 0 ? degree : 3, 1, nPoles - 1);
  TColgp_Array1OfPnt occPoles(1, nPoles);
  for (int i = 0; i < nPoles; i++)
    occPoles.SetValue(i + 1, ToPnt(poles[i]));
  const int nDistinct = nPoles - p + 1;
  TColStd_Array1OfReal knots(1, nDistinct);
  TColStd_Array1OfInteger mults(1, nDistinct);
  for (int i = 0; i < nDistinct; i++) {
    knots.SetValue(i + 1, static_cast<double>(i));
    mults.SetValue(i + 1, 1);
  }
  mults.SetValue(1, p + 1);
  mults.SetValue(nDistinct, p + 1);
  return new Geom_BSplineCurve(occPoles, knots, mults, p);
}

// A bent tube's centreline as a wire: the plan's pieces (core/BentPath.h),
// each straight an edge and each bend an arc through its own midpoint.
TopoDS_Wire BendPathWire(const std::vector<glm::dvec3>& raw, double radius,
                         std::vector<CurveFeature::Bend>& bends, double& length,
                         std::string* why) {
  const std::optional<bentpath::Plan> plan = bentpath::Build(raw, radius, why);
  if (!plan)
    return TopoDS_Wire();
  BRepBuilderAPI_MakeWire wire;
  size_t bendIndex = 0;
  for (const bentpath::Piece& piece : plan->pieces) {
    if (!piece.arc) {
      wire.Add(BRepBuilderAPI_MakeEdge(ToPnt(piece.a), ToPnt(piece.b)).Edge());
      continue;
    }
    const Handle(Geom_TrimmedCurve) arc =
        GC_MakeArcOfCircle(ToPnt(piece.a), ToPnt(piece.mid), ToPnt(piece.b))
            .Value();
    if (arc.IsNull()) {
      if (why)
        *why = "the bend at corner " + std::to_string(bendIndex + 1) +
               " could not be made into an arc";
      return TopoDS_Wire();
    }
    wire.Add(BRepBuilderAPI_MakeEdge(arc).Edge());
    bendIndex++;
  }
  if (!wire.IsDone()) {
    if (why)
      *why = "the bent path's segments do not join up";
    return TopoDS_Wire();
  }
  bends = plan->bends;
  length = plan->length;
  return wire.Wire();
}

// A flexible run's centreline as a wire: per piece a straight edge (both
// tangents zero) or the exact cubic Bezier of its Hermite span.
TopoDS_Wire HermiteWire(const std::vector<glm::dvec3>& pts,
                        const std::vector<glm::dvec3>& tan, double& length,
                        std::string* why) {
  length = 0.0;
  if (pts.size() < 2 || tan.size() != 2 * (pts.size() - 1)) {
    if (why)
      *why = "a hermite curve has at least 2 points and two tangents per "
             "piece (" +
             std::to_string(pts.size() < 2 ? 2 : 2 * (pts.size() - 1)) +
             "), got " + std::to_string(tan.size());
    return TopoDS_Wire();
  }
  BRepBuilderAPI_MakeWire wire;
  for (size_t i = 0; i + 1 < pts.size(); i++) {
    const glm::dvec3 a = pts[i], b = pts[i + 1];
    const glm::dvec3 ma = tan[2 * i], mb = tan[2 * i + 1];
    if (glm::length(b - a) < 1e-9) {
      if (why)
        *why = "hermite points " + std::to_string(i) + " and " +
               std::to_string(i + 1) + " coincide";
      return TopoDS_Wire();
    }
    if (glm::length(ma) < 1e-12 && glm::length(mb) < 1e-12) {
      wire.Add(BRepBuilderAPI_MakeEdge(ToPnt(a), ToPnt(b)).Edge());
      length += glm::length(b - a);
      continue;
    }
    TColgp_Array1OfPnt poles(1, 4);
    poles.SetValue(1, ToPnt(a));
    poles.SetValue(2, ToPnt(a + ma / 3.0));
    poles.SetValue(3, ToPnt(b - mb / 3.0));
    poles.SetValue(4, ToPnt(b));
    wire.Add(BRepBuilderAPI_MakeEdge(
                 Handle(Geom_BezierCurve)(new Geom_BezierCurve(poles)))
                 .Edge());
    length += route::hermite::Length({a, b, ma, mb});
  }
  if (!wire.IsDone()) {
    if (why)
      *why = "the hermite curve's pieces do not join up";
    return TopoDS_Wire();
  }
  return wire.Wire();
}

} // namespace

CurveFeature::CurveFeature(const std::string& name, Curve3DKind kind)
    : kind(kind) {
  m_name = name;
}

void CurveFeature::VisitExprs(const ExprVisitor& visit) {
  if (kind == Curve3DKind::Helix) {
    visit({radius, ExprQuantity::Length, "radius"});
    visit({pitch, ExprQuantity::Length, "pitch"});
    visit({turns, ExprQuantity::Count, "turns"});
    visit({startDeg, ExprQuantity::Angle, "start_deg"});
    VisitVec3Exprs(visit, axisOrigin, axisOriginExpr, ExprQuantity::Length,
                   "origin");
    return;
  }
  // FitSpline, ControlPoly, BentPath, Hermite: their points.
  pointsExpr.resize(points.size());
  for (size_t i = 0; i < points.size(); i++)
    VisitVec3Exprs(visit, points[i], pointsExpr[i], ExprQuantity::Length,
                   "points/" + std::to_string(i));
  if (kind == Curve3DKind::ControlPoly)
    visit({degree, "degree"});
  if (kind == Curve3DKind::BentPath)
    visit({radius, ExprQuantity::Length, "radius"});
}

glm::dvec3 HelixReference(const glm::dvec3& axis) {
  // OpenCASCADE's own choice for gp_Ax3(P, V), asked of it rather than
  // re-derived, so every helix that predates start_deg keeps its start.
  const glm::dvec3 d =
      glm::dot(axis, axis) > 1e-18 ? glm::normalize(axis) : glm::dvec3(0, 0, 1);
  const gp_Dir x = gp_Ax3(gp_Pnt(0, 0, 0), gp_Dir(d.x, d.y, d.z)).XDirection();
  return {x.X(), x.Y(), x.Z()};
}

std::string CurveFeature::WhyIncomplete() const {
  if (kind == Curve3DKind::Hermite) {
    double length = 0.0;
    std::string why;
    if (HermiteWire(points, tangents, length, &why).IsNull())
      return why.empty() ? "the hermite curve could not be built" : why;
    return {};
  }
  if (kind != Curve3DKind::BentPath)
    return {};
  std::vector<Bend> bends;
  double length = 0.0;
  std::string why;
  if (BendPathWire(points, radius, bends, length, &why).IsNull())
    return why.empty() ? "the bent path could not be built" : why;
  return {};
}

bool CurveFeature::Execute(RegenContext& ctx) {
  (void)ctx;
  m_polyline.clear();
  m_edgeShape = CADShape();
  m_bends.clear();
  m_length = 0.0;

  // Outside the model space (core/ModelSpace.h) a curve is refused by name,
  // as a sketch is: a point at 2^53 mm made a sweep along it take seconds.
  // A helix of more turns than that space holds coils of a micrometre is
  // refused the same way.
  const auto inSpace = [](const glm::dvec3& v) {
    return InModelSpace(v.x) && InModelSpace(v.y) && InModelSpace(v.z);
  };
  if (!std::all_of(points.begin(), points.end(), inSpace) ||
      !std::all_of(tangents.begin(), tangents.end(), inSpace) ||
      !inSpace(axisOrigin) || !inSpace(axisDir) || !InModelSpace(radius) ||
      !InModelSpace(pitch) || !InModelSpace(pitch * turns) ||
      !(std::abs(turns) <= 1e4)) {
    SetError("a point, the axis, the radius, the pitch or the turns are "
             "outside the " +
             std::to_string(static_cast<long>(kModelSpaceMm)) +
             " mm model space (core/ModelSpace.h; at most 10000 turns)");
    return false;
  }

  try {
    TopoDS_Edge edge;
    switch (kind) {
    case Curve3DKind::FitSpline: {
      if (points.size() < 2) {
        SetError("3D fit-spline needs at least 2 points");
        return false;
      }
      Handle(TColgp_HArray1OfPnt) pts =
          new TColgp_HArray1OfPnt(1, static_cast<int>(points.size()));
      for (int i = 0; i < static_cast<int>(points.size()); i++)
        pts->SetValue(i + 1, ToPnt(points[i]));
      GeomAPI_Interpolate interp(pts, /*periodic=*/closed, /*tol=*/1e-6);
      interp.Perform();
      if (!interp.IsDone()) {
        SetError("3D fit-spline interpolation failed (coincident points?)");
        return false;
      }
      edge = BRepBuilderAPI_MakeEdge(interp.Curve()).Edge();
      break;
    }
    case Curve3DKind::ControlPoly: {
      if (points.size() < 2) {
        SetError("3D control-poly spline needs at least 2 poles");
        return false;
      }
      edge = BRepBuilderAPI_MakeEdge(ControlPolyCurve(points, degree)).Edge();
      break;
    }
    case Curve3DKind::BentPath: {
      std::string why;
      const TopoDS_Wire wire =
          BendPathWire(points, radius, m_bends, m_length, &why);
      if (wire.IsNull()) {
        SetError(why);
        return false;
      }
      m_edgeShape = CADShape(wire);
      if (!TessellateWire(wire, m_polyline)) {
        SetError("the bent path could not be tessellated");
        return false;
      }
      return true;
    }
    case Curve3DKind::Hermite: {
      std::string why;
      const TopoDS_Wire wire = HermiteWire(points, tangents, m_length, &why);
      if (wire.IsNull()) {
        SetError(why);
        return false;
      }
      m_edgeShape = CADShape(wire);
      if (!TessellateWire(wire, m_polyline)) {
        SetError("the hermite curve could not be tessellated");
        return false;
      }
      return true;
    }
    case Curve3DKind::Helix: {
      if (radius <= 1e-9 || pitch <= 1e-9 || turns <= 1e-9) {
        SetError("helix needs positive radius, pitch, and turns");
        return false;
      }
      const glm::dvec3 d = glm::length(axisDir) > 1e-9 ? glm::normalize(axisDir)
                                                       : glm::dvec3(0, 0, 1);
      // The reference is named (HelixReference) and the start turned from it,
      // right-handed about the axis: the parameter-space line starts at
      // u = start_deg instead of 0.
      const glm::dvec3 ref = HelixReference(glm::dvec3(d));
      gp_Ax3 axis(ToPnt(axisOrigin), gp_Dir(d.x, d.y, d.z),
                  gp_Dir(ref.x, ref.y, ref.z));
      // The one helix builder, shared with the modelled thread
      // (core/HelicalSweep.h).
      edge = HelixEdge(axis, radius, pitch, turns, rightHanded,
                       angles::ToRadians(startDeg));
      break;
    }
    }

    if (edge.IsNull()) {
      SetError("curve produced no edge");
      return false;
    }
    if (!TessellateEdge(edge, m_polyline)) {
      SetError("curve could not be tessellated");
      return false;
    }
    m_edgeShape = CADShape(edge);
    return true;
  } catch (const Standard_Failure& e) {
    SetError(std::string("curve failed: ") + e.GetMessageString());
    LOG_ERROR("CurveFeature '{}': {}", m_name, GetError());
    return false;
  }
}
