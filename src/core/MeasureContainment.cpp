// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/MeasureContainment.h"

#include "cad/Integrate.h"
#include "cad/NonDestructiveBoolean.h"
#include "core/Feature.h"
#include "core/MeshMeasure.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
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
#include <limits>
#include <stdexcept>

namespace Measure {

namespace {

constexpr int kEdgeSamples = 8;
constexpr int kFaceGrid = 5;

// The solids of a side, one by one. A side's solids may overlap (a ring with
// a stem through it): one Boolean argument holding overlapping solids is not
// a valid one, and its cut read the overlap as outside, so each solid is cut
// on its own.
std::vector<TopoDS_Shape> SolidsOf(const std::vector<Body>& bodies) {
  std::vector<TopoDS_Shape> out;
  for (const Body& body : bodies) {
    if (body.reference || body.shape.GetShape().IsNull())
      continue;
    for (TopExp_Explorer ex(body.shape.GetShape(), TopAbs_SOLID); ex.More();
         ex.Next())
      out.push_back(ex.Current());
  }
  return out;
}

TopoDS_Compound CompoundOf(const std::vector<TopoDS_Shape>& shapes) {
  BRep_Builder b;
  TopoDS_Compound c;
  b.MakeCompound(c);
  for (const TopoDS_Shape& s : shapes)
    b.Add(c, s);
  return c;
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

// Every face a plane and every edge a line: the solid is a polyhedron.
bool AllPlanar(const TopoDS_Shape& solid) {
  for (TopExp_Explorer ex(solid, TopAbs_FACE); ex.More(); ex.Next())
    if (BRepAdaptor_Surface(TopoDS::Face(ex.Current()), false).GetType() !=
        GeomAbs_Plane)
      return false;
  for (TopExp_Explorer ex(solid, TopAbs_EDGE); ex.More(); ex.Next()) {
    const TopoDS_Edge& e = TopoDS::Edge(ex.Current());
    if (!BRep_Tool::Degenerated(e) &&
        BRepAdaptor_Curve(e).GetType() != GeomAbs_Line)
      return false;
  }
  return true;
}

bool IsUnmodifiedHull(const Body& body) {
  if (body.reference || body.hullPlanes.empty() || body.createdBy == 0 ||
      body.shape.GetShape().IsNull())
    return false;
  TopTools_IndexedMapOfShape faces;
  TopExp::MapShapes(body.shape.GetShape(), TopAbs_FACE, faces);
  if (static_cast<size_t>(faces.Extent()) != body.hullPlanes.size())
    return false;
  const std::string prefix = std::to_string(body.createdBy) + "/h";
  for (int i = 0; i < faces.Extent(); i++) {
    const std::string* name = body.elementMap.NameOf(i);
    if (!name || name->compare(0, prefix.size(), prefix) != 0)
      return false;
  }
  return true;
}

const Body* SingleHullBody(const std::vector<Body>& bodiesB) {
  const Body* found = nullptr;
  for (const Body& b : bodiesB) {
    if (b.reference || b.shape.GetShape().IsNull())
      continue;
    if (found != nullptr)
      return nullptr;
    found = &b;
  }
  return (found && IsUnmodifiedHull(*found)) ? found : nullptr;
}

} // namespace

std::expected<ContainmentReport, std::string>
Containment(const std::vector<Body>& bodiesA, const std::vector<Body>& bodiesB,
            const std::atomic<bool>* cancel) {
  // A mesh body on a side: its triangles are its geometry, and the boolean
  // below has no faces to cut it with.
  const auto anyMesh = [](const std::vector<Body>& side) {
    return std::any_of(side.begin(), side.end(),
                       [](const Body& b) { return b.IsMesh(); });
  };
  if (anyMesh(bodiesA) || anyMesh(bodiesB)) {
    std::string why;
    const auto m = meshmeasure::Containment(bodiesA, bodiesB, why, cancel);
    if (!m)
      return std::unexpected(why);
    ContainmentReport r;
    r.mesh = true;
    r.toleranceMm = m->toleranceMm;
    r.protrusionMm = m->protrusionMm;
    r.outsideVolumeMm3 = m->outsideVolumeMm3;
    r.inside = !(m->protrusionMm > 0.0);
    r.worstAt = m->worstAt;
    r.points = m->points;
    return r;
  }
  const std::vector<TopoDS_Shape> A = SolidsOf(bodiesA);
  const std::vector<TopoDS_Shape> B = SolidsOf(bodiesB);
  if (A.empty())
    return std::unexpected(std::string("the part to contain has no solid"));
  if (B.empty())
    return std::unexpected(
        std::string("the volume has no solid to be inside of"));
  ContainmentReport r;
  try {
    // Fast path against a single unmodified ConvexHull body: a solid whose
    // faces are all planes reaches furthest out of a convex volume at a
    // vertex, so every vertex under every hull plane is the part inside
    // with no boolean. Anything else -- a vertex past a plane, a curved
    // face whose extremes no sample is sure to find -- takes the exact
    // path below, which measures the volume outside and the Euclidean
    // distance (a plane's excess is the distance only off a face's middle:
    // off a corner it reads up to sqrt(3) short).
    if (B.size() == 1) {
      if (const Body* hullBody = SingleHullBody(bodiesB)) {
        bool inside = std::all_of(A.begin(), A.end(), AllPlanar);
        for (const TopoDS_Shape& a : A) {
          if (!inside)
            break;
          TopTools_IndexedMapOfShape verts;
          TopExp::MapShapes(a, TopAbs_VERTEX, verts);
          for (int i = 1; i <= verts.Extent() && inside; i++) {
            if (cancel && cancel->load())
              return std::unexpected(std::string("cancelled"));
            const gp_Pnt p = BRep_Tool::Pnt(TopoDS::Vertex(verts(i)));
            const glm::dvec3 pt(p.X(), p.Y(), p.Z());
            for (const Body::HullPlane& hp : hullBody->hullPlanes)
              if (glm::dot(hp.normal, pt) - hp.offset > 1e-6) {
                inside = false;
                break;
              }
          }
        }
        if (inside)
          return r;
      }
    }
    // What of each solid of A lies outside every solid of B: each cut by
    // each in turn, so no argument holds two solids that overlap.
    std::vector<TopoDS_Shape> pieces;
    for (const TopoDS_Shape& a : A) {
      TopoDS_Shape left = a;
      for (const TopoDS_Shape& b : B) {
        if (cancel && cancel->load())
          return std::unexpected(std::string("cancelled"));
        BRepAlgoAPI_Cut cut;
        if (!cad::BuildNonDestructive(cut, left, b) || cut.HasErrors())
          return std::unexpected(
              std::string("the kernel could not cut the part by the volume"));
        left = cut.Shape();
        if (left.IsNull() || cad::VolumeOf(left) <= 1e-6)
          break;
      }
      if (!left.IsNull() &&
          cad::VolumeOf(left) > 1e-6 + 1e-9 * cad::VolumeOf(a))
        pieces.push_back(left);
    }
    // A part flush with a wall of the volume leaves at most slivers of
    // the boolean's tolerance.
    if (pieces.empty()) {
      r.outsideVolumeMm3 = 0.0;
      return r;
    }
    // The pieces of overlapping solids overlap too: counted once.
    TopoDS_Shape outside = pieces.front();
    for (size_t i = 1; i < pieces.size(); i++) {
      BRepAlgoAPI_Fuse fuse;
      if (!cad::BuildNonDestructive(fuse, outside, pieces[i]) ||
          fuse.HasErrors()) {
        outside = CompoundOf(pieces); // measured, if over-counted
        break;
      }
      outside = fuse.Shape();
    }
    r.outsideVolumeMm3 = cad::VolumeOf(outside);
    r.inside = false;
    // How far each point is from the volume: the nearest of its solids,
    // each loaded as a SOLID (a compound is measured to its faces, so a
    // point inside one read its distance to the nearest wall).
    std::vector<BRepExtrema_DistShapeShape> dist(B.size());
    for (size_t k = 0; k < B.size(); k++)
      dist[k].LoadS1(B[k]);
    for (const gp_Pnt& p : Samples(outside)) {
      if (cancel && cancel->load())
        return std::unexpected(std::string("cancelled"));
      const TopoDS_Vertex v = BRepBuilderAPI_MakeVertex(p).Vertex();
      double nearest = -1.0;
      for (BRepExtrema_DistShapeShape& d : dist) {
        d.LoadS2(v);
        if (!d.Perform() || !d.IsDone())
          continue;
        nearest = nearest < 0.0 ? d.Value() : std::min(nearest, d.Value());
      }
      if (nearest < 0.0)
        continue;
      r.points++;
      if (nearest > r.protrusionMm) {
        r.protrusionMm = nearest;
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
