// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/fem/FemShellStudy.h"

#include "cad/Integrate.h"
#include "common/Logger.h"
#include "core/Angles.h"
#include "core/Document.h"
#include "core/ElementOrigin.h"
#include "core/Feature.h"
#include "core/fem/Calculix.h"
#include "core/fem/FemMesher.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepGProp.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <IntCurvesFace_ShapeIntersector.hxx>
#include <Precision.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Vertex.hxx>
#include <gp_Lin.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt2d.hxx>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <numeric>
#include <set>

namespace fem {

namespace {

bool Refuse(std::string* error, const std::string& m) {
  if (error)
    *error = m;
  return false;
}

std::string Mm(double v) {
  char b[32];
  std::snprintf(b, sizeof b, "%.3g mm", v);
  return b;
}

std::vector<TopoDS_Face> FacesOf(const TopoDS_Shape& shape) {
  std::vector<TopoDS_Face> out;
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next())
    out.push_back(TopoDS::Face(ex.Current()));
  return out;
}

// The face-by-face integrator
// (docs/inspect/README.md#the-face-by-face-integrator): BRepGProp's fixed
// rule read a spline wing's 2.23 L as 1.6.
double AreaOf(const TopoDS_Shape& s) { return cad::Integrate(s).area; }

// The outward normal of `face` at the point of it nearest `p` (unit; zero
// where it cannot be read).
glm::dvec3 OutwardNormal(const TopoDS_Face& face, const glm::dvec3& p) {
  const Handle(Geom_Surface) surf = BRep_Tool::Surface(face);
  if (surf.IsNull())
    return glm::dvec3(0.0);
  GeomAPI_ProjectPointOnSurf proj(gp_Pnt(p.x, p.y, p.z), surf);
  if (proj.NbPoints() == 0)
    return glm::dvec3(0.0);
  double u = 0, v = 0;
  proj.LowerDistanceParameters(u, v);
  gp_Pnt q;
  gp_Vec du, dv;
  surf->D1(u, v, q, du, dv);
  gp_Vec n = du.Crossed(dv);
  if (n.Magnitude() < 1e-300)
    return glm::dvec3(0.0);
  n.Normalize();
  if (face.Orientation() == TopAbs_REVERSED)
    n.Reverse();
  return glm::dvec3(n.X(), n.Y(), n.Z());
}

// A point well inside `face`: its parameter box's middle, or the first of a
// grid over it the face holds.
std::optional<glm::dvec3> PointInside(const TopoDS_Face& face) {
  double u0, u1, v0, v1;
  BRepTools::UVBounds(face, u0, u1, v0, v1);
  const Handle(Geom_Surface) surf = BRep_Tool::Surface(face);
  if (surf.IsNull())
    return std::nullopt;
  const double tol = BRep_Tool::Tolerance(face);
  for (int k = 0; k < 49; ++k) {
    // The middle first, then a 7 x 7 grid.
    const double a = k == 0 ? 0.5 : (1 + (k - 1) % 7) / 8.0;
    const double b = k == 0 ? 0.5 : (1 + (k - 1) / 7) / 8.0;
    const gp_Pnt2d uv(u0 + a * (u1 - u0), v0 + b * (v1 - v0));
    BRepClass_FaceClassifier cls(face, uv, tol);
    if (cls.State() == TopAbs_IN) {
      const gp_Pnt p = surf->Value(uv.X(), uv.Y());
      return glm::dvec3(p.X(), p.Y(), p.Z());
    }
  }
  return std::nullopt;
}

// The wall under each of `faces`, measured across it: from points of an
// 11 x 11 grid over the face's parameters that the face holds, along the
// inward normal to where the line leaves the solid; the median of those,
// each weighed by the face's area at it (a face over a filled root or
// round a pylon reads its skin, not the root; unweighed, a wing skin whose
// parameter crowds its trailing edge read 1.27 mm for its 1.2, its filled
// trailing 15 % three of seven columns). -1 where no point measured.
// With `rays`, each face's lines too: how far each went, its share of the
// face's area, and the face it left through (an index into `all`, -1 when
// not one of them): which face is the wall's other side, and what under
// the face is thicker than its wall.
struct WallRay {
  double wall = 0.0, weight = 0.0;
  int exit = -1;
};
std::vector<double>
WallsAcross(const TopoDS_Shape& shape, const std::vector<TopoDS_Face>& all,
            const std::vector<int>& faces,
            std::vector<std::vector<WallRay>>* rays = nullptr) {
  std::vector<double> out(faces.size(), -1.0);
  if (rays)
    rays->assign(faces.size(), {});
  TopTools_IndexedMapOfShape index;
  if (rays)
    for (const TopoDS_Face& f : all)
      index.Add(f);
  IntCurvesFace_ShapeIntersector hit;
  hit.Load(shape, Precision::Confusion());
  for (size_t k = 0; k < faces.size(); ++k) {
    const TopoDS_Face& face = all[faces[k]];
    const Handle(Geom_Surface) surf = BRep_Tool::Surface(face);
    if (surf.IsNull())
      continue;
    double u0, u1, v0, v1;
    BRepTools::UVBounds(face, u0, u1, v0, v1);
    const double tol = BRep_Tool::Tolerance(face);
    std::vector<std::pair<double, double>> got; // (wall, area weight)
    constexpr int kGrid = 11;
    for (int i = 0; i < kGrid; ++i)
      for (int j = 0; j < kGrid; ++j) {
        const gp_Pnt2d uv(u0 + (i + 0.5) / kGrid * (u1 - u0),
                          v0 + (j + 0.5) / kGrid * (v1 - v0));
        BRepClass_FaceClassifier cls(face, uv, tol);
        if (cls.State() != TopAbs_IN)
          continue;
        gp_Pnt p;
        gp_Vec du, dv;
        surf->D1(uv.X(), uv.Y(), p, du, dv);
        gp_Vec n = du.Crossed(dv);
        if (n.Magnitude() < 1e-300)
          continue;
        if (face.Orientation() != TopAbs_REVERSED)
          n.Reverse(); // inward
        hit.Perform(gp_Lin(p, gp_Dir(n)), 1e-6, Precision::Infinite());
        if (!hit.IsDone())
          continue;
        double w = -1.0;
        int farHit = 0;
        for (int q = 1; q <= hit.NbPnt(); ++q)
          if (hit.WParameter(q) > 1e-5 && (w < 0 || hit.WParameter(q) < w)) {
            w = hit.WParameter(q);
            farHit = q;
          }
        if (w > 0) {
          got.push_back({w, n.Magnitude()});
          if (rays)
            (*rays)[k].push_back(
                {w, n.Magnitude(), index.FindIndex(hit.Face(farHit)) - 1});
        }
      }
    if (got.empty())
      continue;
    std::sort(got.begin(), got.end());
    double total = 0.0;
    for (const auto& [w, a] : got)
      total += a;
    double below = 0.0;
    out[k] = got.back().first;
    for (const auto& [w, a] : got) {
      below += a;
      if (below >= 0.5 * total) {
        out[k] = w;
        break;
      }
    }
  }
  return out;
}

double Distance(const glm::dvec3& p, const TopoDS_Shape& s) {
  BRepExtrema_DistShapeShape d(BRepBuilderAPI_MakeVertex(gp_Pnt(p.x, p.y, p.z)),
                               s);
  return d.IsDone() ? d.Value() : 1e300;
}

std::string FaceLabel(const ::Body& body, int face) {
  const std::string* n = body.elementMap.NameOf(face);
  return n ? "'" + *n + "'" : "face " + std::to_string(face);
}

// One side of a sheet: `seed` and every face joined to it across an edge
// where the two meet smoothly (their outward normals within 5 degrees at
// the edge's middle) over a wall within a tenth of the seed's: a round
// where a rib or a pylon meets a skin is tangent to it too, and over a
// filled root, not the skin's wall.
std::vector<int> SmoothSide(const TopoDS_Shape& shape, int seed) {
  const std::vector<TopoDS_Face> faces = FacesOf(shape);
  std::vector<int> every(faces.size());
  std::iota(every.begin(), every.end(), 0);
  const std::vector<double> walls = WallsAcross(shape, faces, every);
  const auto wallOf = [&](int f) {
    return f < static_cast<int>(walls.size()) ? walls[f] : -1.0;
  };
  const double seedWall = wallOf(seed);
  TopTools_IndexedDataMapOfShapeListOfShape edgeFaces;
  TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, edgeFaces);
  const auto indexOf = [&](const TopoDS_Shape& f) {
    for (size_t i = 0; i < faces.size(); ++i)
      if (faces[i].IsSame(f))
        return static_cast<int>(i);
    return -1;
  };
  std::set<int> in{seed};
  std::vector<int> todo{seed};
  const double cosMax = std::cos(angles::ToRadians(5.0));
  while (!todo.empty()) {
    const int f = todo.back();
    todo.pop_back();
    for (TopExp_Explorer ex(faces[f], TopAbs_EDGE); ex.More(); ex.Next()) {
      const TopoDS_Edge e = TopoDS::Edge(ex.Current());
      if (BRep_Tool::Degenerated(e) || !edgeFaces.Contains(e))
        continue;
      BRepAdaptor_Curve c(e);
      const gp_Pnt m = c.Value(0.5 * (c.FirstParameter() + c.LastParameter()));
      const glm::dvec3 mid(m.X(), m.Y(), m.Z());
      const glm::dvec3 nf = OutwardNormal(faces[f], mid);
      for (const TopoDS_Shape& other : edgeFaces.FindFromKey(e)) {
        const int g = indexOf(other);
        if (g < 0 || in.count(g))
          continue;
        const double w = wallOf(g);
        if (seedWall > 0.0 &&
            !(w > 0.0 && std::abs(w - seedWall) <= 0.1 * seedWall))
          continue;
        if (glm::dot(nf, OutwardNormal(faces[g], mid)) >= cosMax) {
          in.insert(g);
          todo.push_back(g);
        }
      }
    }
  }
  return {in.begin(), in.end()};
}

// The faces not in `picked` that join one of them smoothly across an edge
// (outward normals within 5 degrees at the edge's middle).
std::set<int> SmoothNeighbours(const TopoDS_Shape& shape,
                               const std::vector<TopoDS_Face>& faces,
                               const std::vector<int>& picked) {
  TopTools_IndexedDataMapOfShapeListOfShape edgeFaces;
  TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, edgeFaces);
  const double cosMax = std::cos(angles::ToRadians(5.0));
  std::set<int> out;
  for (const int f : picked)
    for (TopExp_Explorer ex(faces[f], TopAbs_EDGE); ex.More(); ex.Next()) {
      const TopoDS_Edge e = TopoDS::Edge(ex.Current());
      if (BRep_Tool::Degenerated(e) || !edgeFaces.Contains(e))
        continue;
      BRepAdaptor_Curve c(e);
      const gp_Pnt m = c.Value(0.5 * (c.FirstParameter() + c.LastParameter()));
      const glm::dvec3 mid(m.X(), m.Y(), m.Z());
      const glm::dvec3 nf = OutwardNormal(faces[f], mid);
      for (const TopoDS_Shape& other : edgeFaces.FindFromKey(e))
        for (size_t g = 0; g < faces.size(); ++g)
          if (faces[g].IsSame(other)) {
            if (!std::binary_search(picked.begin(), picked.end(),
                                    static_cast<int>(g)) &&
                glm::dot(nf, OutwardNormal(faces[g], mid)) >= cosMax)
              out.insert(static_cast<int>(g));
            break;
          }
    }
  return out;
}

bool LoadAccepted(LoadType t) {
  return t == LoadType::Fixed || t == LoadType::Held || t == LoadType::Roller ||
         t == LoadType::Force || t == LoadType::Pressure;
}

constexpr const char* kAccepted =
    "a shell model takes fixed supports, held ones (world x, y, z at "
    "zero), rollers on a flat face square to a world axis (a symmetry "
    "plane), forces and pressures";

// A roller on a flat face square to a world axis, as a shell takes it: a
// symmetry plane, the motion along the axis and the turns about the other
// two held. The axis; -1 when the face is not such a face.
int RollerAxis(const TopoDS_Face& face) {
  BRepAdaptor_Surface a(face);
  if (a.GetType() != GeomAbs_Plane)
    return -1;
  const gp_Dir d = a.Plane().Axis().Direction();
  const double c[3] = {d.X(), d.Y(), d.Z()};
  for (int k = 0; k < 3; ++k)
    if (std::abs(std::abs(c[k]) - 1.0) < 1e-9)
      return k;
  return -1;
}

} // namespace

std::string ShellStudyRefusal(const Study& study) {
  if (study.type != AnalysisType::Static && study.type != AnalysisType::Modal)
    return std::string("a shell model is solved static or modal, and this is "
                       "a ") +
           AnalysisTypeToString(study.type) +
           " study (buckling, thermal and topology are a solid's)";
  if (study.freeFree)
    return "a free-free study is a solid's: a shell model is solved held "
           "by its supports";
  if (study.solver == Solver::Calculix)
    return "a shell model solves in-house (solver: auto or in_house): "
           "CalculiX does not run it yet";
  if (study.nonlinear.On())
    return "a shell model is linear: large deformation, contact and "
           "plasticity are a solid's";
  if (study.thermalLoad.On())
    return "a thermal load is a solid's: a shell model takes forces, "
           "pressures and gravity";
  if (study.shapeFrom.study != 0)
    return "a study of a topology shape is a solid's";
  if (study.IsAssemblyStudy())
    return "a shell model is a part study's";
  for (const Load& l : study.loads) {
    if (!LoadAccepted(l.type))
      return std::string(kAccepted) + "; load " + std::to_string(l.id) +
             " is a " + LoadTypeToString(l.type);
    if (l.type == LoadType::Held && (l.frame != 0 || l.Prescribes()))
      return std::string(kAccepted) + "; held support " + std::to_string(l.id) +
             (l.frame != 0 ? " is in a datum's frame" : " prescribes a motion");
  }
  return {};
}

bool ResolveShells(const Document& part, const SimGeometry& geometry,
                   std::vector<ResolvedShell>& out, std::string* error) {
  out.clear();
  const std::vector<::Body>& bodies = part.GetBodies();
  for (size_t r = 0; r < geometry.shells.size(); ++r) {
    const ShellRegion& region = geometry.shells[r];
    const std::string what = "shell " + std::to_string(r + 1);
    ResolvedShell rs;
    std::vector<int> faces;
    if (region.faces.empty()) {
      for (size_t b = 0; b < bodies.size(); ++b)
        if (bodies[b].name == region.body)
          rs.bodyIndex = static_cast<int>(b);
      if (rs.bodyIndex < 0) {
        std::string known;
        for (const ::Body& b : bodies)
          known += (known.empty() ? "" : ", ") + b.name;
        return Refuse(error, what + ": the part has no body '" + region.body +
                                 "'; it has: " + known);
      }
    } else {
      for (const ElementRef& ref : region.faces) {
        ResolvedFace rf;
        if (!ResolveFace(part, ref, what + "'s face", rf, error))
          return false;
        if (rs.bodyIndex >= 0 && rf.bodyIndex != rs.bodyIndex)
          return Refuse(error, what + ": its faces lie on two bodies ('" +
                                   bodies[rs.bodyIndex].name + "' and '" +
                                   bodies[rf.bodyIndex].name +
                                   "'); a shell is one body's wall");
        rs.bodyIndex = rf.bodyIndex;
        faces.push_back(rf.faceIndex);
      }
    }
    const ::Body& body = bodies[rs.bodyIndex];
    const TopoDS_Shape shape = body.shape.GetShape();
    const std::vector<TopoDS_Face> all = FacesOf(shape);
    if (faces.empty()) {
      // One side of the sheet: from its largest face, every face joined
      // to it smoothly.
      int seed = -1;
      double best = 0.0;
      for (size_t f = 0; f < all.size(); ++f) {
        const double a = AreaOf(all[f]);
        if (a > best) {
          best = a;
          seed = static_cast<int>(f);
        }
      }
      if (seed < 0)
        return Refuse(error, what + ": body '" + body.name + "' has no faces");
      faces = SmoothSide(shape, seed);
    }
    if (region.smooth) {
      std::vector<int> grown;
      for (const int f : faces) {
        const std::vector<int> side = SmoothSide(shape, f);
        grown.insert(grown.end(), side.begin(), side.end());
      }
      faces = std::move(grown);
    }
    std::sort(faces.begin(), faces.end());
    faces.erase(std::unique(faces.begin(), faces.end()), faces.end());
    for (const ResolvedShell& o : out)
      if (o.bodyIndex == rs.bodyIndex)
        return Refuse(error, what + ": body '" + body.name +
                                 "' already has a shell; one shell a body, "
                                 "its faces all listed in it");
    // The wall: stated (or the sheet's gauge), checked against what is
    // measured across each face; else measured.
    double stated = region.thickness.value;
    if (!(stated > 0.0) && part.SheetMetal())
      stated = part.SheetMetal()->thickness;
    std::vector<std::vector<WallRay>> rays;
    const std::vector<double> walls = WallsAcross(shape, all, faces, &rays);
    // Two picked faces each the other's far side are both sides of one
    // wall: modelled twice over (two coincident sheets), refused. Where
    // most of a face's lines leave the solid.
    const auto farSide = [&](size_t i) {
      std::map<int, int> count;
      for (const WallRay& r : rays[i])
        ++count[r.exit];
      for (const auto& [e, n] : count)
        if (2 * n > static_cast<int>(rays[i].size()))
          return e;
      return -1;
    };
    for (size_t i = 0; i < faces.size(); ++i) {
      const int j = farSide(i);
      if (j < 0 || j == faces[i])
        continue;
      const auto at = std::lower_bound(faces.begin(), faces.end(), j);
      if (at == faces.end() || *at != j ||
          farSide(at - faces.begin()) != faces[i])
        continue;
      return Refuse(error, what + ": " + FaceLabel(body, faces[i]) + " and " +
                               FaceLabel(body, j) +
                               " are the two sides of one wall (" +
                               Mm(walls[i]) +
                               " across): a shell is one side of it, so it "
                               "would be modelled twice. Pick one of them");
    }
    rs.plan.faces = faces;
    for (size_t i = 0; i < faces.size(); ++i) {
      const std::optional<double> measured =
          walls[i] > 0.0 ? std::optional<double>(walls[i]) : std::nullopt;
      if (stated > 0.0) {
        if (measured && std::abs(*measured - stated) > 0.1 * stated)
          return Refuse(error, what + ": the wall under " +
                                   FaceLabel(body, faces[i]) + " measures " +
                                   Mm(*measured) + ", not the " + Mm(stated) +
                                   " stated (accepted: within a tenth); "
                                   "state its wall, or leave thickness_mm "
                                   "out to take each face's own");
        rs.plan.thickness.push_back(stated);
      } else {
        if (!measured || !(*measured > 0.0))
          return Refuse(error, what + ": the wall under " +
                                   FaceLabel(body, faces[i]) +
                                   " could not be measured; state "
                                   "thickness_mm");
        rs.plan.thickness.push_back(*measured);
      }
    }
    // What the faces model, against the body.
    rs.plan.bodyVolumeMm3 = body.shape.Volume();
    double pickedArea = 0.0;
    for (size_t i = 0; i < faces.size(); ++i) {
      const double a = AreaOf(all[faces[i]]);
      rs.plan.modelledVolumeMm3 += a * rs.plan.thickness[i];
      pickedArea += a;
    }
    // What lies under the picked faces thicker than their walls: a filled
    // trailing edge, a root. Each line across a face that went more than
    // half again its wall stands for its share of the face's area, filled
    // to the depth past the wall (and past the far wall, halved, when it
    // left through a picked face, whose own lines measure the same fill).
    for (size_t i = 0; i < faces.size(); ++i) {
      double total = 0.0, over = 0.0, depth = 0.0;
      const double t = rs.plan.thickness[i];
      for (const WallRay& r : rays[i]) {
        total += r.weight;
        if (r.wall <= 1.5 * t)
          continue;
        over += r.weight;
        const auto at = std::lower_bound(faces.begin(), faces.end(), r.exit);
        const bool picked = r.exit >= 0 && at != faces.end() && *at == r.exit;
        const double d =
            picked ? 0.5 * (r.wall - t - rs.plan.thickness[at - faces.begin()])
                   : r.wall - t;
        depth += r.weight * std::max(0.0, d);
      }
      const double a = AreaOf(all[faces[i]]);
      rs.plan.overFill.push_back(total > 0.0 ? over / total : 0.0);
      rs.plan.filledVolumeMm3 += total > 0.0 ? a * depth / total : 0.0;
    }
    // The wall a face away from the picked ones is judged by: their mean
    // by area (the largest let one filled root's 60 mm hide a web).
    const double tMean =
        pickedArea > 0.0 ? rs.plan.modelledVolumeMm3 / pickedArea : 0.0;
    rs.plan.meanWallMm = tMean;
    if (rs.plan.modelledVolumeMm3 < 0.5 * rs.plan.bodyVolumeMm3) {
      char buf[400];
      std::snprintf(buf, sizeof buf,
                    "%s: its faces model %.4g mm^3 of body '%s''s %.4g mm^3 "
                    "(%.0f %%): over half the body is not a wall of them. "
                    "Pick the rest of its walls, or solve it as a solid",
                    what.c_str(), rs.plan.modelledVolumeMm3, body.name.c_str(),
                    rs.plan.bodyVolumeMm3,
                    100.0 * rs.plan.modelledVolumeMm3 / rs.plan.bodyVolumeMm3);
      return Refuse(error, buf);
    }
    // The faces neither picked nor within the wall of the picked ones: what
    // the model leaves out (a web, a solid fill), named.
    TopoDS_Compound pickedFaces;
    BRep_Builder bb;
    bb.MakeCompound(pickedFaces);
    for (const int f : faces)
      bb.Add(pickedFaces, all[f]);
    const std::set<int> continuing = SmoothNeighbours(shape, all, faces);
    for (size_t f = 0; f < all.size(); ++f) {
      if (std::binary_search(faces.begin(), faces.end(), static_cast<int>(f)))
        continue;
      const bool continues = continuing.count(static_cast<int>(f)) > 0;
      if (!continues) {
        const std::optional<glm::dvec3> p = PointInside(all[f]);
        if (!p || Distance(*p, pickedFaces) <= 1.5 * tMean)
          continue;
      }
      StudyBodyResult::Shell::LeftOut lo;
      lo.continues = continues;
      lo.face = static_cast<int>(f);
      lo.areaMm2 = AreaOf(all[f]);
      if (const std::string* n = body.elementMap.NameOf(static_cast<int>(f))) {
        lo.element = *n;
        const topo::ElementOrigin o = topo::DecodeElementName(*n);
        if (o.ok)
          if (const Feature* feat =
                  part.FindFeatureById(o.madeBy != 0 ? o.madeBy : o.seedTag))
            lo.feature = feat->GetName();
      }
      rs.plan.leftOut.push_back(std::move(lo));
    }
    out.push_back(std::move(rs));
  }
  return true;
}

bool PlanSimShells(const Document& part, const SimGeometry& geometry,
                   const Study& study, StudyPlan& plan, std::string* error) {
  if (geometry.shells.empty())
    return true;
  std::vector<ResolvedShell> shells;
  if (!ResolveShells(part, geometry, shells, error))
    return false;
  for (const ResolvedShell& rs : shells)
    for (StudyBodyPlan& bp : plan.bodies) {
      if (bp.bodyIndex != rs.bodyIndex)
        continue;
      if (const std::string why = ShellStudyRefusal(study); !why.empty())
        return Refuse(error, "body '" + bp.bodyName + "' is a shell: " + why);
      if (geometry.symmetry.On())
        return Refuse(error, "body '" + bp.bodyName +
                                 "' is a shell, and a symmetry cut is a "
                                 "solid's: clear the symmetry plane");
      if (!bp.members.empty() || !bp.partners.empty() || !bp.contacts.empty())
        return Refuse(error, "body '" + bp.bodyName +
                                 "' is a shell, and a shell is solved alone: "
                                 "not in a bonded group or beside a contact");
      bp.shell = std::make_shared<const ShellPlan>(rs.plan);
    }
  return true;
}

bool MeshShellBody(const StudyPlan& plan, const StudyBodyPlan& bp,
                   StudyJobBody& jb, std::string* error) {
  const ShellPlan& sp = *bp.shell;
  const std::string who = "body '" + bp.bodyName + "': ";
  std::string err;
  const auto surf = MeshShellFaces(bp.shape, sp.faces, bp.settings, &err);
  if (!surf)
    return Refuse(error, who + err);
  const std::vector<TopoDS_Face> all = FacesOf(bp.shape);
  auto job = std::make_shared<ShellJob>();
  shell::Model& m = job->model;
  const size_t nn = surf->nodes.size();
  std::map<int, double> faceT;
  for (size_t i = 0; i < sp.faces.size(); ++i)
    faceT[sp.faces[i]] = sp.thickness[i];
  // Each face's triangles turned to its outward normal: Netgen keeps a
  // face's orientation over all of it, so its largest triangle says which
  // way.
  std::vector<std::array<int, 3>> tris = surf->tris;
  std::map<int, int> largest;
  std::vector<double> area(tris.size());
  for (size_t t = 0; t < tris.size(); ++t) {
    const glm::dvec3 n =
        glm::cross(surf->nodes[tris[t][1]] - surf->nodes[tris[t][0]],
                   surf->nodes[tris[t][2]] - surf->nodes[tris[t][0]]);
    area[t] = 0.5 * glm::length(n);
    const int f = surf->triFace[t];
    if (!largest.count(f) || area[t] > area[largest[f]])
      largest[f] = static_cast<int>(t);
  }
  std::set<int> flip;
  for (const auto& [f, t] : largest) {
    const glm::dvec3 c = (surf->nodes[tris[t][0]] + surf->nodes[tris[t][1]] +
                          surf->nodes[tris[t][2]]) /
                         3.0;
    const glm::dvec3 n =
        glm::cross(surf->nodes[tris[t][1]] - surf->nodes[tris[t][0]],
                   surf->nodes[tris[t][2]] - surf->nodes[tris[t][0]]);
    if (glm::dot(n, OutwardNormal(all[f], c)) < 0.0)
      flip.insert(f);
  }
  for (size_t t = 0; t < tris.size(); ++t)
    if (flip.count(surf->triFace[t]))
      std::swap(tris[t][1], tris[t][2]);
  // Node normals (outward, the picked side) and walls, from their
  // triangles; the mid-surface half a wall in.
  std::vector<glm::dvec3> normal(nn, glm::dvec3(0.0));
  std::vector<double> wall(nn, 0.0), wsum(nn, 0.0);
  for (size_t t = 0; t < tris.size(); ++t) {
    const glm::dvec3 n =
        glm::cross(surf->nodes[tris[t][1]] - surf->nodes[tris[t][0]],
                   surf->nodes[tris[t][2]] - surf->nodes[tris[t][0]]);
    for (int k = 0; k < 3; ++k) {
      normal[tris[t][k]] += n;
      wall[tris[t][k]] += area[t] * faceT[surf->triFace[t]];
      wsum[tris[t][k]] += area[t];
    }
  }
  m.nodes.resize(nn);
  m.normals.resize(nn);
  for (size_t i = 0; i < nn; ++i) {
    const double len = glm::length(normal[i]);
    m.normals[i] = len > 0.0 ? normal[i] / len : glm::dvec3(0, 0, 1);
    wall[i] = wsum[i] > 0.0 ? wall[i] / wsum[i] : 0.0;
    m.nodes[i] = surf->nodes[i] - 0.5 * wall[i] * m.normals[i];
  }
  m.tris = tris;
  m.triFace = surf->triFace;
  std::map<double, int> sectionOf;
  for (size_t t = 0; t < tris.size(); ++t) {
    const double th = faceT[surf->triFace[t]];
    auto it = sectionOf.find(th);
    if (it == sectionOf.end()) {
      it = sectionOf.emplace(th, static_cast<int>(m.sections.size())).first;
      m.sections.push_back(shell::Section::Isotropic(bp.mat, th));
    }
    m.triSection.push_back(it->second);
  }

  // Which shell nodes and elements each loaded face reaches: a picked face
  // its own triangles; another face (the wall's other side, a rim) the
  // nodes whose mid-surface point lies within its half wall, and the
  // elements and edges all of whose nodes do.
  struct Reach {
    std::vector<int> nodes, tris;
    std::vector<std::pair<int, int>> edges;
    double area = 0.0, length = 0.0;
  };
  // A load on part of a face (LoadRegion) reaches the nodes, and the
  // elements whose middles, it holds where the faces were picked.
  const auto reach = [&](int face, const LoadRegion& region) -> Reach {
    Reach r;
    std::vector<char> on(nn, 0);
    const auto inside = [&](const glm::dvec3& p) {
      return region.IsWhole() || region.Contains(p);
    };
    if (faceT.count(face)) {
      for (size_t t = 0; t < tris.size(); ++t)
        if (surf->triFace[t] == face &&
            inside((surf->nodes[tris[t][0]] + surf->nodes[tris[t][1]] +
                    surf->nodes[tris[t][2]]) /
                   3.0)) {
          r.tris.push_back(static_cast<int>(t));
          for (int k = 0; k < 3; ++k)
            on[tris[t][k]] = 1;
        }
    } else {
      Bnd_Box box;
      BRepBndLib::Add(all[face], box);
      double tMax = 0.0;
      for (const double v : sp.thickness)
        tMax = std::max(tMax, v);
      box.Enlarge(tMax);
      for (size_t i = 0; i < nn; ++i) {
        const glm::dvec3& p = m.nodes[i];
        if (box.IsOut(gp_Pnt(p.x, p.y, p.z)))
          continue;
        if (inside(surf->nodes[i]) &&
            Distance(p, all[face]) <= 0.55 * wall[i] + 1e-6 * (1.0 + wall[i]))
          on[i] = 1;
      }
      for (size_t t = 0; t < tris.size(); ++t)
        if (on[tris[t][0]] && on[tris[t][1]] && on[tris[t][2]])
          r.tris.push_back(static_cast<int>(t));
      if (r.tris.empty()) {
        std::set<std::pair<int, int>> seen;
        for (const auto& t : tris)
          for (int k = 0; k < 3; ++k) {
            const int a = t[k], b = t[(k + 1) % 3];
            if (on[a] && on[b] &&
                seen.insert({std::min(a, b), std::max(a, b)}).second)
              r.edges.push_back({a, b});
          }
      }
    }
    for (size_t i = 0; i < nn; ++i)
      if (on[i])
        r.nodes.push_back(static_cast<int>(i));
    for (const int t : r.tris)
      r.area += area[t];
    for (const auto& [a, b] : r.edges)
      r.length += glm::length(m.nodes[b] - m.nodes[a]);
    return r;
  };

  job->cases.resize(std::max<size_t>(1, plan.caseNames.size()));
  for (size_t k = 0; k < plan.caseNames.size(); ++k)
    job->cases[k].name = plan.caseNames[k];
  std::vector<std::array<bool, 6>> held(nn);
  for (auto& h : held)
    h.fill(false);
  for (const auto& [face, load] : bp.loads) {
    if (!LoadAccepted(load.type))
      return Refuse(error, who + kAccepted + "; load " +
                               std::to_string(load.id) + " is a " +
                               LoadTypeToString(load.type));
    const Reach r = reach(face, load.region);
    if (r.nodes.empty())
      return Refuse(error,
                    who + LoadTypeToString(load.type) + " " +
                        std::to_string(load.id) +
                        (load.region.IsWhole()
                             ? "'s face reaches none of the shell: it is "
                               "neither a picked face, the wall's other side "
                               "under one, nor a rim of it"
                             : "'s region holds none of the shell under its "
                               "face"));
    if (load.type == LoadType::Fixed || load.type == LoadType::Held ||
        load.type == LoadType::Roller) {
      ShellJob::Support s{load.id, load.type, r.nodes};
      int axis = -1;
      if (load.type == LoadType::Roller) {
        axis = RollerAxis(all[face]);
        if (axis < 0)
          return Refuse(error, who + "roller " + std::to_string(load.id) +
                                   ": a shell takes a roller on a flat face "
                                   "square to a world axis (a symmetry "
                                   "plane); hold the face with `held` "
                                   "instead");
      }
      for (const int n : r.nodes)
        for (int k = 0; k < 6; ++k)
          if (load.type == LoadType::Fixed || (k < 3 && load.hold[k]) ||
              (axis >= 0 && (k == axis || (k >= 3 && k - 3 != axis))))
            held[n][k] = true;
      bool merged = false;
      for (ShellJob::Support& have : job->supports)
        if (have.id == load.id && load.id != 0) {
          have.nodes.insert(have.nodes.end(), r.nodes.begin(), r.nodes.end());
          merged = true;
        }
      if (!merged)
        job->supports.push_back(std::move(s));
      continue;
    }
    size_t k = 0;
    if (!plan.caseNames.empty()) {
      while (k < plan.caseNames.size() && plan.caseNames[k] != load.loadCase)
        ++k;
      if (k == plan.caseNames.size())
        return Refuse(error, who + "load " + std::to_string(load.id) +
                                 " names load case '" + load.loadCase +
                                 "', which the study does not have");
    }
    shell::Case& c = job->cases[k];
    const double mag = load.magnitude;
    if (load.type == LoadType::Force) {
      const glm::dvec3 dir = glm::length(load.direction) > 0.0
                                 ? glm::normalize(load.direction)
                                 : glm::dvec3(0.0);
      const glm::dvec3 F = mag * dir;
      if (!r.tris.empty()) {
        for (const int t : r.tris) {
          const glm::dvec3 f = F * (area[t] / r.area / 3.0);
          for (int q = 0; q < 3; ++q)
            c.nodal.push_back({tris[t][q], {f.x, f.y, f.z, 0, 0, 0}});
        }
      } else if (!r.edges.empty()) {
        for (const auto& [a, b] : r.edges)
          c.edges.push_back({a, b, F / r.length});
      } else {
        const glm::dvec3 f = F / double(r.nodes.size());
        for (const int n : r.nodes)
          c.nodal.push_back({n, {f.x, f.y, f.z, 0, 0, 0}});
      }
    } else { // Pressure: into the face, against its outward normal
      if (!r.tris.empty()) {
        for (const int t : r.tris) {
          const glm::dvec3 cen =
              (surf->nodes[tris[t][0]] + surf->nodes[tris[t][1]] +
               surf->nodes[tris[t][2]]) /
              3.0;
          const glm::dvec3 out = faceT.count(face)
                                     ? glm::dvec3(0.0)
                                     : OutwardNormal(all[face], cen);
          // The element's normal is the top's: a picked face's pressure
          // pushes top to bottom, the other side's bottom to top.
          double sign = 1.0;
          if (!faceT.count(face)) {
            const glm::dvec3 en =
                glm::cross(m.nodes[tris[t][1]] - m.nodes[tris[t][0]],
                           m.nodes[tris[t][2]] - m.nodes[tris[t][0]]);
            sign = glm::dot(en, out) >= 0.0 ? 1.0 : -1.0;
          }
          c.pressure.push_back({t, sign * mag});
        }
      } else {
        // A rim: the pressure over the rim's area, along the edge.
        const glm::dvec3 mid = m.nodes[r.nodes[r.nodes.size() / 2]];
        const glm::dvec3 out = OutwardNormal(all[face], mid);
        const double rimArea = AreaOf(all[face]);
        const glm::dvec3 F = -mag * rimArea * out;
        if (!r.edges.empty())
          for (const auto& [a, b] : r.edges)
            c.edges.push_back({a, b, F / r.length});
        else
          for (const int n : r.nodes) {
            const glm::dvec3 f = F / double(r.nodes.size());
            c.nodal.push_back({n, {f.x, f.y, f.z, 0, 0, 0}});
          }
      }
    }
  }
  for (size_t i = 0; i < nn; ++i)
    if (std::any_of(held[i].begin(), held[i].end(), [](bool b) { return b; })) {
      shell::Hold h;
      h.node = static_cast<int>(i);
      h.dof = held[i];
      job->holds.push_back(h);
    }
  // Walls the solid joins where the model leaves them apart: the upper
  // and lower skin at a filled trailing edge, whose rounds and blunt face
  // are rims of neither, and a web or a rib whose edge ends on the other
  // side of a skin (a T, the skin's inner face not meshed). A node on the
  // mesh's free edges is joined to the nearest node within three walls
  // (their mean) and an edge when the solid holds the line between them
  // and the mesh's own way between them is more than four times as long
  // (else they are one wall's, round a corner): tied, a rigid link, the
  // solid there being many walls thick. A held node is never tied.
  {
    std::map<std::pair<int, int>, int> uses;
    std::vector<std::vector<std::pair<int, double>>> nbr(nn);
    for (const auto& t : tris)
      for (int k = 0; k < 3; ++k) {
        const int a = t[k], b = t[(k + 1) % 3];
        if (uses[{std::min(a, b), std::max(a, b)}]++ == 0) {
          const double len = glm::length(surf->nodes[a] - surf->nodes[b]);
          nbr[a].push_back({b, len});
          nbr[b].push_back({a, len});
        }
      }
    std::vector<int> freeNodes;
    double freeLength = 0.0;
    int freeCount = 0;
    {
      std::vector<char> isFree(nn, 0);
      for (const auto& [e, n] : uses)
        if (n == 1) {
          isFree[e.first] = isFree[e.second] = 1;
          freeLength +=
              glm::length(surf->nodes[e.first] - surf->nodes[e.second]);
          ++freeCount;
        }
      for (size_t i = 0; i < nn; ++i)
        if (isFree[i])
          freeNodes.push_back(static_cast<int>(i));
    }
    const double reach =
        3.0 * sp.meanWallMm + (freeCount > 0 ? freeLength / freeCount : 0.0);
    std::vector<char> isHeld(nn, 0);
    for (const shell::Hold& h : job->holds)
      isHeld[h.node] = 1;
    // Every node by cell, a cell the reach.
    std::map<std::array<long long, 3>, std::vector<int>> grid;
    const auto cell = [&](const glm::dvec3& p) {
      return std::array<long long, 3>{(long long)std::floor(p.x / reach),
                                      (long long)std::floor(p.y / reach),
                                      (long long)std::floor(p.z / reach)};
    };
    if (reach > 0.0)
      for (size_t i = 0; i < nn; ++i)
        grid[cell(surf->nodes[i])].push_back(static_cast<int>(i));
    // In the solid or on it: a line from the point crosses the solid's
    // faces an odd number of times (one oblique direction, clear of the
    // axes a part's faces lie along), or starts on one.
    IntCurvesFace_ShapeIntersector crossing;
    crossing.Load(bp.shape, Precision::Confusion());
    const gp_Dir oblique(0.5773, 0.5774, 0.5775);
    const auto inSolid = [&](const glm::dvec3& p) {
      crossing.Perform(gp_Lin(gp_Pnt(p.x, p.y, p.z), oblique), -1e-4,
                       Precision::Infinite());
      if (!crossing.IsDone())
        return false;
      int n = 0;
      for (int q = 1; q <= crossing.NbPnt(); ++q) {
        const double w = crossing.WParameter(q);
        if (std::abs(w) <= 1e-4)
          return true; // on a face
        if (w > 0.0)
          ++n;
      }
      return n % 2 == 1;
    };
    std::vector<int> role(nn, 0), masterOf(nn, -1); // 1 a master, 2 a slave
    std::vector<double> dist(nn, -1.0);             // -1 not reached
    std::vector<int> touched;
    for (const int s : freeNodes) {
      if (reach <= 0.0 || role[s] != 0 || isHeld[s])
        continue;
      const glm::dvec3& ps = surf->nodes[s];
      std::vector<std::pair<double, int>> candidates;
      const auto c = cell(ps);
      for (long long dx = -1; dx <= 1; ++dx)
        for (long long dy = -1; dy <= 1; ++dy)
          for (long long dz = -1; dz <= 1; ++dz) {
            const auto it = grid.find({c[0] + dx, c[1] + dy, c[2] + dz});
            if (it == grid.end())
              continue;
            for (const int q : it->second) {
              const double dq = glm::length(surf->nodes[q] - ps);
              if (q != s && dq <= reach)
                candidates.push_back({dq, q});
            }
          }
      if (candidates.empty())
        continue;
      std::sort(candidates.begin(), candidates.end());
      // The mesh's way from s, out to four reaches.
      for (const int t : touched)
        dist[t] = -1.0;
      touched.clear();
      {
        const double limit = 4.0 * reach;
        std::vector<std::pair<double, int>> heap{{0.0, s}};
        dist[s] = 0.0;
        touched.push_back(s);
        while (!heap.empty()) {
          std::pop_heap(heap.begin(), heap.end(), std::greater<>());
          const auto [dn, n] = heap.back();
          heap.pop_back();
          if (dn > dist[n])
            continue;
          for (const auto& [q, len] : nbr[n]) {
            const double dq = dn + len;
            if (dq > limit)
              continue;
            if (dist[q] < 0.0 || dq < dist[q]) {
              if (dist[q] < 0.0)
                touched.push_back(q);
              dist[q] = dq;
              heap.push_back({dq, q});
              std::push_heap(heap.begin(), heap.end(), std::greater<>());
            }
          }
        }
      }
      int tried = 0;
      for (const auto& [dq, q] : candidates) {
        if (dist[q] >= 0.0 && dist[q] <= 4.0 * dq)
          continue; // one wall's, the mesh's way round is short
        // The nearest three across: past them the line runs through the
        // same hollow (each test classifies a point against the solid).
        if (++tried > 3)
          break;
        const glm::dvec3 mid = 0.5 * (ps + surf->nodes[q]);
        // In the solid, or on a face of it (a blunt trailing edge's flat,
        // which the line between its two edges lies in).
        if (!inSolid(mid))
          continue;
        int to = role[q] == 2 ? masterOf[q] : q;
        if (to == s)
          break;
        role[to] = 1;
        role[s] = 2;
        masterOf[s] = to;
        m.ties.push_back({s, to});
        break;
      }
    }
    if (!m.ties.empty())
      LOG_INFO("fem shell: {} nodes of the shell's open edges tied across "
               "the solid between them",
               m.ties.size());
  }

  // Every piece of the mesh is held: a picked face that joins the others
  // only at a corner, or not at all, is its own piece, which no support
  // holds and the factor would find singular. Refused naming its faces.
  {
    std::vector<int> root(nn);
    std::iota(root.begin(), root.end(), 0);
    const std::function<int(int)> find = [&](int a) {
      while (root[a] != a)
        a = root[a] = root[root[a]];
      return a;
    };
    for (const auto& t : tris)
      for (int k = 1; k < 3; ++k)
        root[find(t[k])] = find(t[0]);
    for (const shell::Tie& t : m.ties)
      root[find(t.slave)] = find(t.master);
    std::set<int> heldPieces;
    for (const shell::Hold& h : job->holds)
      heldPieces.insert(find(h.node));
    std::map<int, std::set<int>> freeFaces; // piece -> its faces
    for (size_t t = 0; t < tris.size(); ++t) {
      const int piece = find(tris[t][0]);
      if (!heldPieces.count(piece))
        freeFaces[piece].insert(surf->triFace[t]);
    }
    if (!job->holds.empty() && !freeFaces.empty()) {
      std::string names;
      int shown = 0;
      for (const auto& [piece, fs] : freeFaces)
        for (const int f : fs)
          if (shown++ < 6) {
            const std::string* n = nullptr;
            (void)n;
            names += (names.empty() ? "" : ", ") + std::string("face ") +
                     std::to_string(f);
          }
      return Refuse(error,
                    who + std::to_string(freeFaces.size()) +
                        (freeFaces.size() == 1 ? " piece" : " pieces") +
                        " of the shell joins no support (" + names +
                        (shown > 6 ? ", ..." : "") +
                        "): its faces meet the rest at a corner or not at "
                        "all. Pick the faces between, or leave it out");
    }
  }

  // The drawn mesh: the picked faces where they were picked, tri6 with
  // straight midsides.
  FemMesh& d = jb.mesh;
  d = FemMesh{};
  d.nodes = surf->nodes;
  job->displayOf.resize(nn);
  for (size_t i = 0; i < nn; ++i)
    job->displayOf[i] = {static_cast<int>(i), static_cast<int>(i)};
  std::map<std::pair<int, int>, int> midOf;
  const auto mid = [&](int a, int b) {
    const std::pair<int, int> key{std::min(a, b), std::max(a, b)};
    auto it = midOf.find(key);
    if (it != midOf.end())
      return it->second;
    const int id = static_cast<int>(d.nodes.size());
    d.nodes.push_back(0.5 * (surf->nodes[a] + surf->nodes[b]));
    job->displayOf.push_back(key);
    midOf.emplace(key, id);
    return id;
  };
  for (size_t t = 0; t < tris.size(); ++t) {
    FemMesh::BoundaryTri bt;
    const auto& q = tris[t];
    bt.nodes = {q[0],           q[1], q[2], mid(q[0], q[1]), mid(q[1], q[2]),
                mid(q[2], q[0])};
    bt.faceIndex = surf->triFace[t];
    d.boundary.push_back(bt);
  }
  d.stats.nodeCount = d.nodes.size();
  d.stats.tetCount = 0;
  d.stats.worstQuality = 1.0;
  d.stats.shapeVolumeMm3 = sp.bodyVolumeMm3;
  d.stats.volumeMm3 = sp.modelledVolumeMm3;

  StudyBodyResult::Shell& rep = job->report;
  rep.on = true;
  rep.elements = static_cast<int>(tris.size());
  rep.nodes = static_cast<int>(nn);
  for (size_t i = 0; i < sp.faces.size(); ++i)
    rep.faceThickness.push_back({sp.faces[i], sp.thickness[i]});
  rep.modelledVolumeMm3 = sp.modelledVolumeMm3;
  rep.bodyVolumeMm3 = sp.bodyVolumeMm3;
  rep.leftOut = sp.leftOut;

  jb.bodyIndex = bp.bodyIndex;
  jb.bodyName = bp.bodyName;
  jb.mat = bp.mat;
  jb.shell = std::move(job);
  return true;
}

bool SolveShellBody(const StudyJobInput& in, StudyJobBody& jb,
                    StudyBodyResult& sbr, StudyRuntime& rt,
                    const SolveOptions& options, std::string* error) {
  const ShellJob& job = *jb.shell;
  const std::string who = "body '" + jb.bodyName + "': ";
  shell::Options so;
  const uint64_t available =
      options.availableBytes ? options.availableBytes : AvailableMemoryBytes();
  so.factorLimitBytes =
      available > 0 ? static_cast<uint64_t>(kMeshRefuseShare * available) : 0;
  so.cancelled = options.cancelled;
  if (options.solving)
    options.solving("shell: factoring");
  std::string err;
  const size_t nd = jb.mesh.nodes.size();
  const auto onDisplay = [&](const auto& field, auto zero) {
    std::vector<decltype(zero)> out(nd, zero);
    for (size_t k = 0; k < nd; ++k) {
      const auto [a, b] = job.displayOf[k];
      out[k] = a == b ? field(a) : 0.5 * (field(a) + field(b));
    }
    return out;
  };
  sbr.shell = job.report;
  shell::SolveStats stats;
  if (in.type == AnalysisType::Modal) {
    double massKg = 0.0;
    const auto modes = shell::SolveModes(job.model, job.holds, in.numModes,
                                         &err, so, &massKg, &stats);
    if (!modes)
      return Refuse(error, who + err);
    for (const shell::Mode& md : *modes) {
      FemResults::ModeShape ms;
      ms.frequencyHz = md.frequencyHz;
      ms.effectiveMassKg = md.effectiveMassKg;
      ms.displacement = onDisplay(
          [&](int n) {
            return glm::dvec3(md.shape[n][0], md.shape[n][1], md.shape[n][2]);
          },
          glm::dvec3(0.0));
      sbr.results.modes.push_back(std::move(ms));
    }
    sbr.results.modalMassKg = massKg;
  } else {
    std::vector<shell::Case> cases = job.cases;
    const glm::dvec3 g = in.gravity * 1000.0; // m/s^2 -> mm/s^2
    for (shell::Case& c : cases)
      c.gravity = g;
    const auto all =
        shell::SolveStatic(job.model, job.holds, cases, &err, so, &stats);
    if (!all)
      return Refuse(error, who + err);
    const double yield = jb.mat.yieldMPa;
    std::vector<FemResults> results;
    for (const shell::CaseResult& cr : *all) {
      FemResults r;
      r.displacement = onDisplay(
          [&](int n) { return glm::dvec3(cr.u[n][0], cr.u[n][1], cr.u[n][2]); },
          glm::dvec3(0.0));
      const auto stressOn = [&](const std::vector<Stress>& s) {
        std::vector<Stress> out(nd);
        for (size_t k = 0; k < nd; ++k) {
          const auto [a, b] = job.displayOf[k];
          for (int q = 0; q < 6; ++q)
            out[k][q] = 0.5 * (s[a][q] + s[b][q]);
        }
        return out;
      };
      r.stressTop = stressOn(cr.top);
      r.stressBottom = stressOn(cr.bottom);
      r.vonMises.resize(nd);
      r.stress.resize(nd);
      r.nodeFactorOfSafety.assign(nd, kUnboundedFactor);
      for (size_t k = 0; k < nd; ++k) {
        const double vt = shell::VonMises(r.stressTop[k]);
        const double vb = shell::VonMises(r.stressBottom[k]);
        r.vonMises[k] = std::max(vt, vb);
        r.stress[k] = vt >= vb ? r.stressTop[k] : r.stressBottom[k];
        if (yield > 0.0 && r.vonMises[k] > 0.0)
          r.nodeFactorOfSafety[k] = yield / r.vonMises[k];
        if (r.vonMises[k] > r.maxVonMises) {
          r.maxVonMises = r.vonMises[k];
          r.maxVmNode = static_cast<int>(k);
          r.maxVmAt = jb.mesh.nodes[k];
        }
        const double u = glm::length(r.displacement[k]);
        if (u > r.maxDisplacement) {
          r.maxDisplacement = u;
          r.maxDispNode = static_cast<int>(k);
          r.maxDispAt = jb.mesh.nodes[k];
        }
      }
      if (yield > 0.0 && r.maxVonMises > 0.0) {
        r.factorOfSafety = yield / r.maxVonMises;
        r.fosAt = r.maxVmAt;
      }
      for (const ShellJob::Support& s : job.supports) {
        FemResults::SupportReaction rr;
        rr.support = s.id;
        rr.type = s.type;
        rr.hasMoment = true;
        std::set<int> once(s.nodes.begin(), s.nodes.end());
        for (const int n : once) {
          const glm::dvec3 f(cr.reaction[n][0], cr.reaction[n][1],
                             cr.reaction[n][2]);
          const glm::dvec3 mo(cr.reaction[n][3], cr.reaction[n][4],
                              cr.reaction[n][5]);
          rr.forceN += f;
          rr.momentNmm += glm::cross(job.model.nodes[n], f) + mo;
        }
        r.reactions.push_back(rr);
      }
      r.appliedN = cr.appliedN;
      r.hasApplied = true;
      results.push_back(std::move(r));
    }
    for (const FemResults& c : results) {
      if (c.maxVonMises > rt.maxVonMises) {
        rt.maxVonMises = c.maxVonMises;
        rt.maxVmAt = c.maxVmAt;
        rt.maxVmBody = jb.bodyName;
      }
      if (c.maxDisplacement > rt.maxDisplacement) {
        rt.maxDisplacement = c.maxDisplacement;
        rt.maxDispAt = c.maxDispAt;
        rt.maxDispBody = jb.bodyName;
      }
    }
    sbr.results = results.front();
    if (!in.caseNames.empty())
      sbr.cases = std::move(results);
  }
  if (rt.solver.empty() || rt.solver == kDirectSolverName)
    rt.solver = shell::kShellSolverName;
  LOG_INFO("fem shell solve: {} elements, {} DOF, factor {} non-zeros "
           "({:.2f} GB), assembled in {:.2f} s, factored in {:.2f} s",
           job.model.tris.size(), stats.dofs, stats.factorNonZeros,
           stats.factorBytes / 1e9, stats.assembleSeconds, stats.factorSeconds);
  return true;
}

} // namespace fem
