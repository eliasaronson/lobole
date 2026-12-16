// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/FaceLine.h"

#include <BRepAdaptor_Surface.hxx>
#include <BRepTopAdaptor_TopolTool.hxx>
#include <BRep_Tool.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <Geom_Line.hxx>
#include <IntCurveSurface_HInter.hxx>
#include <IntCurveSurface_IntersectionPoint.hxx>
#include <IntCurvesFace_ShapeIntersector.hxx>
#include <Precision.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Lin.hxx>

#include <algorithm>
#include <atomic>
#include <optional>

namespace {
std::atomic<uint64_t> g_asked{0};
std::atomic<bool> g_own{true};
} // namespace

struct FaceLine::State {
  TopoDS_Shape shape;
  std::optional<IntCurvesFace_ShapeIntersector> occ; // made when asked
  // A face on a plane, cylinder, cone, sphere or torus, which the line is
  // intersected with in closed form: the two classifiers its crossings are
  // tried against, at the tightest and the loosest tolerance of its edges.
  bool elementary = false;
  Handle(BRepAdaptor_Surface) surface;
  Handle(BRepTopAdaptor_TopolTool) tight, loose;
  double tightTol = 0.0, looseTol = 0.0;
};

FaceLine::FaceLine(const TopoDS_Shape& face)
    : m_state(std::make_unique<State>()) {
  State& s = *m_state;
  s.shape = face;
  TopExp_Explorer faces(face, TopAbs_FACE);
  if (!faces.More())
    return;
  const TopoDS_Face f = TopoDS::Face(faces.Current());
  faces.Next();
  if (faces.More())
    return;
  s.surface = new BRepAdaptor_Surface(f, Standard_True);
  switch (s.surface->GetType()) {
  case GeomAbs_Plane:
  case GeomAbs_Cylinder:
  case GeomAbs_Cone:
  case GeomAbs_Sphere:
  case GeomAbs_Torus:
    break;
  default:
    return;
  }
  s.elementary = true;
  double least = BRep_Tool::Tolerance(f), most = least;
  for (TopExp_Explorer e(f, TopAbs_EDGE); e.More(); e.Next()) {
    const double t = BRep_Tool::Tolerance(TopoDS::Edge(e.Current()));
    least = std::min(least, t);
    most = std::max(most, t);
  }
  // as the intersector scales them into the surface's parameters
  const auto scaled = [&](double t) {
    return std::max(
        std::max(s.surface->UResolution(t), s.surface->VResolution(t)),
        Precision::Confusion());
  };
  s.tightTol = scaled(least);
  s.looseTol = scaled(most);
}

FaceLine::~FaceLine() = default;

uint64_t FaceLine::Asked() { return g_asked.load(std::memory_order_relaxed); }
void FaceLine::Own(bool on) { g_own.store(on, std::memory_order_relaxed); }

void FaceLine::Crossings(const gp_Lin& line, double to,
                         std::vector<double>& out) {
  out.clear();
  State& s = *m_state;
  if (s.elementary && g_own.load(std::memory_order_relaxed)) {
    IntCurveSurface_HInter hits;
    hits.Perform(new GeomAdaptor_Curve(new Geom_Line(line)), s.surface);
    if (!hits.IsDone())
      return;
    bool settled = true;
    for (int k = 1; k <= hits.NbPoints() && settled; k++) {
      const IntCurveSurface_IntersectionPoint& p = hits.Point(k);
      const gp_Pnt2d uv(p.U(), p.V());
      // The intersector classifies a crossing at the tightest tolerance and,
      // one that is out there, again at the loosest -- with a classifier it
      // builds for the line and throws away, which on a panel of a hundred
      // holes was nearly all a graze cost.
      if (s.tight.IsNull())
        s.tight = new BRepTopAdaptor_TopolTool(s.surface);
      TopAbs_State at = s.tight->Classify(uv, s.tightTol);
      if (at == TopAbs_OUT && s.looseTol > s.tightTol) {
        if (s.loose.IsNull())
          s.loose = new BRepTopAdaptor_TopolTool(s.surface);
        at = s.loose->Classify(uv, s.looseTol);
        // On the border only at the looser: whether the edge it is by is the
        // loose one is the intersector's to say.
        settled = at != TopAbs_ON;
      }
      if ((at == TopAbs_IN || at == TopAbs_ON) && p.W() >= 0.0 && p.W() <= to &&
          p.Transition() != IntCurveSurface_Tangent)
        out.push_back(p.W());
    }
    if (settled)
      return;
    out.clear();
  }
  g_asked.fetch_add(1, std::memory_order_relaxed);
  if (!s.occ) {
    s.occ.emplace();
    s.occ->Load(s.shape, Precision::Confusion());
  }
  s.occ->Perform(line, 0.0, to);
  if (!s.occ->IsDone())
    return;
  for (int k = 1; k <= s.occ->NbPnt(); k++) {
    const double w = s.occ->WParameter(k);
    if (s.occ->Transition(k) != IntCurveSurface_Tangent && w >= 0.0 && w <= to)
      out.push_back(w);
  }
}
