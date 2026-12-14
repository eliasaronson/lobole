// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/features/ConvexHullFeature.h"

#include "cad/Integrate.h"
#include "core/ElementHistory.h"
#include "core/features/FrameFeature.h"
#include "core/features/SketchFeature.h"
#include "core/mesh/Hull.h"
#include "core/mesh/TriMesh.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepLib.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_Tool.hxx>
#include <GeomAbs_CurveType.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <Poly_Triangulation.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Vertex.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <utility>

ConvexHullFeature::ConvexHullFeature(const std::string& name,
                                     std::vector<uint64_t> sourcesIn)
    : sources(std::move(sourcesIn)) {
  m_name = name;
}

namespace {

bool HasCurvedGeometry(const TopoDS_Shape& shape) {
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
    BRepAdaptor_Surface surf(TopoDS::Face(ex.Current()), false);
    if (surf.GetType() != GeomAbs_Plane)
      return true;
  }
  for (TopExp_Explorer ex(shape, TopAbs_EDGE); ex.More(); ex.Next()) {
    const TopoDS_Edge& e = TopoDS::Edge(ex.Current());
    if (BRep_Tool::Degenerated(e))
      continue;
    BRepAdaptor_Curve cur(e);
    if (cur.GetType() != GeomAbs_Line)
      return true;
  }
  return false;
}

void AppendBodyPoints(const Body& body, double deflectionMm,
                      std::vector<glm::dvec3>& pts, size_t& addedCount) {
  addedCount = 0;
  if (body.IsMesh()) {
    pts.reserve(pts.size() + body.mesh->positions.size());
    for (const glm::vec3& p : body.mesh->positions) {
      pts.emplace_back(p.x, p.y, p.z);
      addedCount++;
    }
    return;
  }
  const TopoDS_Shape& shape = body.shape.GetShape();
  if (shape.IsNull())
    return;

  TopTools_IndexedMapOfShape verts;
  TopExp::MapShapes(shape, TopAbs_VERTEX, verts);
  for (int i = 1; i <= verts.Extent(); i++) {
    const gp_Pnt p = BRep_Tool::Pnt(TopoDS::Vertex(verts(i)));
    pts.emplace_back(p.X(), p.Y(), p.Z());
    addedCount++;
  }

  if (!HasCurvedGeometry(shape))
    return;

  BRepBuilderAPI_Copy copier(shape);
  const TopoDS_Shape work = copier.IsDone() ? copier.Shape() : shape;
  BRepMesh_IncrementalMesh mesher(work, deflectionMm, Standard_False, 0.2,
                                  Standard_True);
  for (TopExp_Explorer ex(work, TopAbs_FACE); ex.More(); ex.Next()) {
    const TopoDS_Face& face = TopoDS::Face(ex.Current());
    TopLoc_Location loc;
    Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
    if (tri.IsNull())
      continue;
    const gp_Trsf& trsf = loc.Transformation();
    for (int i = 1; i <= tri->NbNodes(); i++) {
      gp_Pnt p = tri->Node(i);
      p.Transform(trsf);
      pts.emplace_back(p.X(), p.Y(), p.Z());
      addedCount++;
    }
  }
}

} // namespace

bool ConvexHullFeature::Execute(RegenContext& ctx) {
  report = {};
  if (sources.empty()) {
    SetError("ConvexHull: pick at least one body, sketch or frame");
    return false;
  }
  if (hasDeflection &&
      (!std::isfinite(deflectionMm.value) || deflectionMm.value <= 0.0)) {
    SetError("ConvexHull: deflection_mm must be positive");
    return false;
  }

  struct SourceRef {
    uint64_t id = 0;
    const Feature* feat = nullptr;
    const SketchFeature* sketch = nullptr;
    const FrameFeature* frame = nullptr;
    std::vector<const Body*> bodies;
  };
  std::vector<SourceRef> resolved;
  std::set<uint64_t> seen;

  glm::dvec3 boxLo(DBL_MAX), boxHi(-DBL_MAX);
  bool hasBox = false;
  const auto expandPt = [&](const glm::dvec3& p) {
    boxLo = glm::min(boxLo, p);
    boxHi = glm::max(boxHi, p);
    hasBox = true;
  };

  for (uint64_t sid : sources) {
    if (!seen.insert(sid).second)
      continue;
    const Feature* feat = nullptr;
    for (size_t i = 0; i < ctx.currentIndex; i++) {
      if (ctx.features[i] && ctx.features[i]->GetId() == sid) {
        feat = ctx.features[i].get();
        break;
      }
    }
    if (feat == nullptr) {
      SetError("ConvexHull: source feature " + std::to_string(sid) +
               " is not an earlier feature of this part");
      return false;
    }

    SourceRef sr;
    sr.id = sid;
    sr.feat = feat;
    if (const auto* sk = dynamic_cast<const SketchFeature*>(feat)) {
      sr.sketch = sk;
      for (const sketch::Entity& e : sk->entities)
        if (const auto* pt = std::get_if<sketch::Point>(&e))
          expandPt(sk->plane.PlaneToWorld(pt->p));
    } else if (const auto* fr = dynamic_cast<const FrameFeature*>(feat)) {
      sr.frame = fr;
      glm::dvec3 o{0.0};
      std::string why;
      if (!frame::PointOnFrame(ctx, sid, o, why)) {
        SetError("ConvexHull: " + why);
        return false;
      }
      expandPt(o);
    } else {
      for (const Body& b : ctx.bodies) {
        if (b.createdBy == sid) {
          sr.bodies.push_back(&b);
          glm::dvec3 lo, hi;
          if (BodyBounds(b, lo, hi, true)) {
            expandPt(lo);
            expandPt(hi);
          }
        }
      }
      if (sr.bodies.empty()) {
        SetError("ConvexHull: source '" + feat->GetName() +
                 "' has no body in the part");
        return false;
      }
    }
    resolved.push_back(std::move(sr));
  }

  double defl = 0.01;
  if (hasDeflection) {
    defl = deflectionMm.value;
  } else if (hasBox) {
    const double diag = glm::length(boxHi - boxLo);
    defl = diag > 1e-9 ? std::max(1e-4, diag * 0.002) : 0.01;
  }

  std::vector<glm::dvec3> points;
  std::string summary;
  const auto appendSummary = [&](const std::string& item) {
    if (!summary.empty())
      summary += "; ";
    summary += item;
  };

  for (const SourceRef& sr : resolved) {
    if (sr.sketch) {
      size_t count = 0;
      for (const sketch::Entity& e : sr.sketch->entities) {
        if (const auto* pt = std::get_if<sketch::Point>(&e)) {
          points.push_back(sr.sketch->plane.PlaneToWorld(pt->p));
          count++;
        }
      }
      appendSummary("sketch '" + sr.feat->GetName() +
                    "': " + std::to_string(count) +
                    (count == 1 ? " point" : " points"));
    } else if (sr.frame) {
      glm::dvec3 o{0.0};
      std::string why;
      if (!frame::PointOnFrame(ctx, sr.id, o, why)) {
        SetError("ConvexHull: " + why);
        return false;
      }
      points.push_back(o);
      appendSummary("frame '" + sr.feat->GetName() + "': 1 point");
    } else {
      size_t bodyPts = 0;
      for (const Body* b : sr.bodies) {
        size_t n = 0;
        AppendBodyPoints(*b, defl, points, n);
        bodyPts += n;
      }
      appendSummary("body '" + sr.feat->GetName() +
                    "': " + std::to_string(bodyPts) +
                    (bodyPts == 1 ? " point" : " points"));
    }
  }

  // The solid on a hull's faces, or why none was built.
  struct Built {
    TopoDS_Solid solid;
    std::vector<TopoDS_Face> rawFaces;
    std::vector<glm::dvec3> faceCentroids;
    std::unique_ptr<BRepBuilderAPI_Sewing> sew;
    std::string error;
    bool invalid = false; // built, and failed the validity check
  };
  const auto build = [](const hull::Hull& h) {
    Built out;
    const auto fail = [&](const std::string& why) {
      out.error = "ConvexHull: " + why;
      return std::move(out);
    };
    std::vector<TopoDS_Vertex> occVerts;
    occVerts.reserve(h.vertices.size());
    for (const glm::dvec3& v : h.vertices)
      occVerts.push_back(
          BRepBuilderAPI_MakeVertex(gp_Pnt(v.x, v.y, v.z)).Vertex());

    std::map<std::pair<uint32_t, uint32_t>, TopoDS_Edge> edgeCache;
    const auto edgeFor = [&](uint32_t a, uint32_t b) -> TopoDS_Edge {
      const auto key = std::make_pair(std::min(a, b), std::max(a, b));
      auto it = edgeCache.find(key);
      if (it == edgeCache.end()) {
        TopoDS_Edge e =
            BRepBuilderAPI_MakeEdge(occVerts[key.first], occVerts[key.second])
                .Edge();
        it = edgeCache.emplace(key, std::move(e)).first;
      }
      return a < b ? it->second : TopoDS::Edge(it->second.Reversed());
    };

    out.rawFaces.reserve(h.faces.size());
    out.faceCentroids.reserve(h.faces.size());
    out.sew = std::make_unique<BRepBuilderAPI_Sewing>(1e-4);
    for (const hull::Face& hf : h.faces) {
      BRepBuilderAPI_MakeWire mw;
      glm::dvec3 centroid(0.0);
      for (size_t i = 0; i < hf.loop.size(); i++) {
        const uint32_t u = hf.loop[i];
        const uint32_t v = hf.loop[(i + 1) % hf.loop.size()];
        mw.Add(edgeFor(u, v));
        centroid += h.vertices[u];
      }
      centroid /= static_cast<double>(hf.loop.size());
      out.faceCentroids.push_back(centroid);
      if (!mw.IsDone())
        return fail("failed to build face wire");
      const gp_Pln pln(gp_Pnt(centroid.x, centroid.y, centroid.z),
                       gp_Dir(hf.normal.x, hf.normal.y, hf.normal.z));
      BRepBuilderAPI_MakeFace mf(pln, mw.Wire(), Standard_True);
      if (!mf.IsDone())
        mf = BRepBuilderAPI_MakeFace(mw.Wire(), Standard_True);
      if (!mf.IsDone())
        return fail("failed to build planar face");
      out.rawFaces.push_back(mf.Face());
      out.sew->Add(mf.Face());
    }

    out.sew->Perform();
    const TopoDS_Shape sewed = out.sew->SewedShape();
    TopoDS_Shell shell;
    for (TopExp_Explorer ex(sewed, TopAbs_SHELL); ex.More(); ex.Next()) {
      shell = TopoDS::Shell(ex.Current());
      break;
    }
    if (shell.IsNull())
      return fail("sewing hull faces produced no shell");

    BRepBuilderAPI_MakeSolid makeSolid(shell);
    if (!makeSolid.IsDone())
      return fail("failed to build closed solid from hull");
    out.solid = makeSolid.Solid();
    BRepLib::OrientClosedSolid(out.solid);

    if (cad::VolumeOf(out.solid) <= 1e-12)
      return fail("resulting solid has zero volume");
    if (!BRepCheck_Analyzer(out.solid).IsValid()) {
      out.invalid = true;
      return fail("solid failed B-Rep validity check");
    }
    return out;
  };

  try {
    // A solid that fails the validity check on the faces one tolerance
    // gave is built again on the next one's (hull::Hull::tolerance): which
    // near-degenerate points make a fold OCC refuses depends on rounding
    // in the last digits of the nodes.
    auto hullRes = hull::Compute3D(points);
    if (!hullRes) {
      SetError(hullRes.error().starts_with("the points are too nearly")
                   ? "ConvexHull: " + summary + ": " + hullRes.error()
                   : "ConvexHull: needs at least 4 non-coplanar points (" +
                         summary + ": " + hullRes.error() + ")");
      return false;
    }
    Built built = build(*hullRes);
    while (built.invalid) {
      auto next = hull::Compute3D(points, hullRes->tolerance * 10.0);
      if (!next)
        break;
      hullRes = std::move(next);
      built = build(*hullRes);
    }
    if (!built.error.empty()) {
      SetError(built.error);
      return false;
    }
    TopoDS_Solid& solid = built.solid;
    const std::vector<TopoDS_Face>& rawFaces = built.rawFaces;
    const std::vector<glm::dvec3>& faceCentroids = built.faceCentroids;
    BRepBuilderAPI_Sewing& sew = *built.sew;

    Body body;
    body.name = GetName();
    body.shape = CADShape(solid);
    body.createdBy = GetId();
    body.reference = reference;
    body.material = GetMaterial();

    TopTools_IndexedMapOfShape solidFaces;
    TopExp::MapShapes(solid, TopAbs_FACE, solidFaces);
    const std::string idPrefix = std::to_string(GetId()) + "/h";
    std::vector<bool> named(static_cast<size_t>(solidFaces.Extent()), false);

    for (size_t k = 0; k < rawFaces.size(); k++) {
      int matchedIdx = -1;
      TopoDS_Shape mod = sew.ModifiedSubShape(rawFaces[k]);
      if (!mod.IsNull() && mod.ShapeType() == TopAbs_FACE) {
        const int idx = solidFaces.FindIndex(mod);
        if (idx >= 1 && !named[static_cast<size_t>(idx - 1)])
          matchedIdx = idx - 1;
      }
      if (matchedIdx < 0) {
        const int idx = solidFaces.FindIndex(rawFaces[k]);
        if (idx >= 1 && !named[static_cast<size_t>(idx - 1)])
          matchedIdx = idx - 1;
      }
      if (matchedIdx < 0) {
        // Fallback: match by closest plane normal + centroid.
        double bestScore = 1e30;
        for (int i = 0; i < solidFaces.Extent(); i++) {
          if (named[static_cast<size_t>(i)])
            continue;
          glm::dvec3 c, n, u;
          if (!body.shape.FacePlane(i, c, n, u))
            continue;
          const double nErr = 1.0 - glm::dot(n, hullRes->faces[k].normal);
          if (nErr > 1e-3)
            continue;
          const double d = glm::length(c - faceCentroids[k]) + nErr * 100.0;
          if (d < bestScore) {
            bestScore = d;
            matchedIdx = i;
          }
        }
      }
      if (matchedIdx >= 0) {
        named[static_cast<size_t>(matchedIdx)] = true;
        body.elementMap.names[matchedIdx] = idPrefix + std::to_string(k);
      }
    }
    topo::ApplyFallbackPasses(body.shape, body.elementMap);

    body.hullPlanes.reserve(hullRes->faces.size());
    for (const hull::Face& hf : hullRes->faces)
      body.hullPlanes.push_back({hf.normal, hf.offset});

    ctx.bodies.push_back(std::move(body));

    report.built = true;
    report.deflectionMm = defl;
    report.points = points.size();
    report.faces = hullRes->faces.size();
    report.summary = summary;
  } catch (const Standard_Failure& e) {
    SetError(std::string("ConvexHull: kernel failure: ") +
             (e.GetMessageString() ? e.GetMessageString() : "OpenCASCADE"));
    return false;
  }
  return true;
}

nlohmann::json ConvexHullFeature::ReportJson() const {
  if (!report.built)
    return nullptr;
  return {{"deflection_mm", report.deflectionMm},
          {"points", report.points},
          {"faces", report.faces},
          {"sources", report.summary}};
}
