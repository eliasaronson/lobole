// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/MeasureContainment.h"

#include "cad/Integrate.h"
#include "cad/NonDestructiveBoolean.h"
#include "core/Feature.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <gp_Pnt2d.hxx>

#include <algorithm>
#include <stdexcept>

namespace Measure {

namespace {

constexpr int kEdgeSamples = 8;
constexpr int kFaceGrid = 5;

// The solids of a side, as one compound; how many it holds.
int SolidsOf(const std::vector<Body>& bodies, TopoDS_Compound& out) {
  BRep_Builder b;
  b.MakeCompound(out);
  int n = 0;
  for (const Body& body : bodies) {
    if (body.reference || body.shape.GetShape().IsNull())
      continue;
    for (TopExp_Explorer ex(body.shape.GetShape(), TopAbs_SOLID); ex.More();
         ex.Next(), n++)
      b.Add(out, ex.Current());
  }
  return n;
}

// Points on the outside piece where its distance from B is greatest, if
// anywhere: its vertices, along its edges and inside its faces.
std::vector<gp_Pnt> Samples(const TopoDS_Shape& piece) {
  std::vector<gp_Pnt> pts;
  TopTools_IndexedMapOfShape verts, edges;
  TopExp::MapShapes(piece, TopAbs_VERTEX, verts);
  TopExp::MapShapes(piece, TopAbs_EDGE, edges);
  for (int i = 1; i <= verts.Extent(); i++)
    pts.push_back(BRep_Tool::Pnt(TopoDS::Vertex(verts(i))));
  for (int i = 1; i <= edges.Extent(); i++) {
    const TopoDS_Edge e = TopoDS::Edge(edges(i));
    if (BRep_Tool::Degenerated(e))
      continue;
    BRepAdaptor_Curve c(e);
    for (int k = 1; k <= kEdgeSamples; k++)
      pts.push_back(c.Value(c.FirstParameter() +
                            k / (kEdgeSamples + 1.0) *
                                (c.LastParameter() - c.FirstParameter())));
  }
  for (TopExp_Explorer ex(piece, TopAbs_FACE); ex.More(); ex.Next()) {
    const TopoDS_Face f = TopoDS::Face(ex.Current());
    double u0 = 0, u1 = 0, v0 = 0, v1 = 0;
    BRepTools::UVBounds(f, u0, u1, v0, v1);
    BRepAdaptor_Surface s(f, true);
    BRepClass_FaceClassifier inside;
    const double tol = BRep_Tool::Tolerance(f);
    for (int i = 0; i < kFaceGrid; i++)
      for (int j = 0; j < kFaceGrid; j++) {
        const double u = u0 + (i + 0.5) / kFaceGrid * (u1 - u0);
        const double v = v0 + (j + 0.5) / kFaceGrid * (v1 - v0);
        inside.Perform(f, gp_Pnt2d(u, v), tol);
        if (inside.State() == TopAbs_IN)
          pts.push_back(s.Value(u, v));
      }
  }
  return pts;
}

} // namespace

std::expected<ContainmentReport, std::string>
Containment(const std::vector<Body>& bodiesA, const std::vector<Body>& bodiesB,
            const std::atomic<bool>* cancel) {
  TopoDS_Compound A, B;
  if (SolidsOf(bodiesA, A) == 0)
    return std::unexpected(std::string("the part to contain has no solid"));
  if (SolidsOf(bodiesB, B) == 0)
    return std::unexpected(
        std::string("the volume has no solid to be inside of"));
  ContainmentReport r;
  try {
    BRepAlgoAPI_Cut cut;
    if (!cad::BuildNonDestructive(cut, A, B) || cut.HasErrors())
      return std::unexpected(
          std::string("the kernel could not cut the part by the volume"));
    const TopoDS_Shape outside = cut.Shape();
    const double volA = cad::VolumeOf(A);
    r.outsideVolumeMm3 = outside.IsNull() ? 0.0 : cad::VolumeOf(outside);
    // A part flush with a wall of the volume leaves at most slivers of
    // the boolean's tolerance.
    if (r.outsideVolumeMm3 <= 1e-6 + 1e-9 * volA) {
      r.outsideVolumeMm3 = 0.0;
      return r;
    }
    r.inside = false;
    BRepExtrema_DistShapeShape dist;
    dist.LoadS1(B);
    for (const gp_Pnt& p : Samples(outside)) {
      if (cancel && cancel->load())
        return std::unexpected(std::string("cancelled"));
      dist.LoadS2(BRepBuilderAPI_MakeVertex(p).Vertex());
      if (!dist.Perform() || !dist.IsDone())
        continue;
      r.points++;
      if (dist.Value() > r.protrusionMm) {
        r.protrusionMm = dist.Value();
        r.worstAt = {p.X(), p.Y(), p.Z()};
      }
    }
    if (r.points == 0)
      return std::unexpected(
          std::string("no point of what lies outside could be measured"));
  } catch (const Standard_Failure& e) {
    return std::unexpected(
        std::string("the kernel failed: ") +
        (e.GetMessageString() ? e.GetMessageString() : "OpenCASCADE failure"));
  }
  return r;
}

} // namespace Measure
