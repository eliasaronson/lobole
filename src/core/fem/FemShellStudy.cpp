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
#ifdef HAVE_FEM_SOLVER
#include "core/fem/FemSolverInternal.h"
#endif

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepGProp.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <IntCurvesFace_ShapeIntersector.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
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
#include <format>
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

// The point of triangle (a, b, c) nearest `p`, as its area coordinates
// (Ericson, Real-Time Collision Detection, 5.1.5).
glm::dvec3 NearestOnTriangle(const glm::dvec3& p, const glm::dvec3& a,
                             const glm::dvec3& b, const glm::dvec3& c) {
  const glm::dvec3 ab = b - a, ac = c - a, ap = p - a;
  const double d1 = glm::dot(ab, ap), d2 = glm::dot(ac, ap);
  if (d1 <= 0.0 && d2 <= 0.0)
    return {1, 0, 0};
  const glm::dvec3 bp = p - b;
  const double d3 = glm::dot(ab, bp), d4 = glm::dot(ac, bp);
  if (d3 >= 0.0 && d4 <= d3)
    return {0, 1, 0};
  const double vc = d1 * d4 - d3 * d2;
  if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
    const double v = d1 / (d1 - d3);
    return {1 - v, v, 0};
  }
  const glm::dvec3 cp = p - c;
  const double d5 = glm::dot(ab, cp), d6 = glm::dot(ac, cp);
  if (d6 >= 0.0 && d5 <= d6)
    return {0, 0, 1};
  const double vb = d5 * d2 - d1 * d6;
  if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
    const double w = d2 / (d2 - d6);
    return {1 - w, 0, w};
  }
  const double va = d3 * d6 - d5 * d4;
  if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
    const double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
    return {0, 1 - w, w};
  }
  const double den = 1.0 / (va + vb + vc);
  const double v = vb * den, w = vc * den;
  return {1 - v - w, v, w};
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

// The body's fill (docs/simulation/README.md#a-fill-in-the-same-body): the
// body less a slab under each picked face, the face thickened inward by its
// wall and a fifth more (a wall a little off its measure would otherwise
// leave a sliver of fill over the whole face, which no mesh resolves).
// Pieces smaller than a cube of the mean wall (a nub where two slabs meet
// at a corner) are left out. Into `plan.fillShape`, `plan.slabs` and
// `plan.fillVolumeMm3`; false with `why` when the cut fails or leaves no
// fill.
bool FillOf(const TopoDS_Shape& body, const std::vector<TopoDS_Face>& all,
            const std::vector<int>& faces, ShellPlan& plan, std::string* why) {
  BRep_Builder bb;
  TopoDS_Compound slabs;
  bb.MakeCompound(slabs);
  TopTools_ListOfShape tools;
  BRepClass3d_SolidClassifier inBody(body);
  for (size_t i = 0; i < faces.size(); ++i) {
    // A copy: an offset or a boolean writes onto its argument's edges.
    const TopoDS_Shape face = BRepBuilderAPI_Copy(all[faces[i]]).Shape();
    const double depth = 1.2 * plan.thickness[i];
    TopoDS_Shape slab;
    // Thickened along the face's normal, inward: the side whose middle
    // lies in the body.
    for (const double sign : {-1.0, 1.0}) {
      try {
        BRepOffsetAPI_MakeThickSolid mk;
        mk.MakeThickSolidBySimple(face, sign * depth);
        if (!mk.IsDone())
          continue;
        const TopoDS_Shape s = mk.Shape();
        const glm::dvec3 c = cad::Integrate(s).centerOfMass;
        inBody.Perform(gp_Pnt(c.x, c.y, c.z), Precision::Confusion());
        if (inBody.State() == TopAbs_IN) {
          slab = s;
          break;
        }
      } catch (const Standard_Failure&) {
      }
    }
    if (slab.IsNull()) {
      *why = "the wall under face " + std::to_string(faces[i]) +
             " could not be thickened into the solid to cut its fill out";
      return false;
    }
    tools.Append(slab);
    bb.Add(slabs, slab);
  }
  TopoDS_Shape cutShape;
  try {
    TopTools_ListOfShape args;
    args.Append(BRepBuilderAPI_Copy(body).Shape());
    BRepAlgoAPI_Cut cut;
    cut.SetArguments(args);
    cut.SetTools(tools);
    cut.SetNonDestructive(Standard_True);
    cut.Build();
    if (cut.IsDone())
      cutShape = cut.Shape();
  } catch (const Standard_Failure&) {
  }
  if (cutShape.IsNull()) {
    *why = "the body less its walls (its fill) could not be cut";
    return false;
  }
  const double tm = plan.meanWallMm;
  TopoDS_Compound fill;
  bb.MakeCompound(fill);
  double volume = 0.0;
  int pieces = 0;
  for (TopExp_Explorer ex(cutShape, TopAbs_SOLID); ex.More(); ex.Next()) {
    const double v = cad::Integrate(ex.Current()).volume;
    if (v < tm * tm * tm)
      continue;
    bb.Add(fill, ex.Current());
    volume += v;
    ++pieces;
  }
  if (pieces == 0) {
    *why = "its walls leave no fill to mesh (each picked face's wall and a "
           "fifth more take all of the body): leave fill out";
    return false;
  }
  plan.fillShape = fill;
  plan.slabs = slabs;
  plan.fillVolumeMm3 = volume;
  LOG_INFO("fem shell: the fill is {} piece(s), {:.4g} mm^3", pieces, volume);
  return true;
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

std::string LayupRefusal(const Layup& layup) {
  if (!layup.On())
    return {};
  const double rl = std::sqrt(layup.reference[0] * layup.reference[0] +
                              layup.reference[1] * layup.reference[1] +
                              layup.reference[2] * layup.reference[2]);
  if (!(rl > 0.0) || !std::isfinite(rl))
    return "its reference_direction is not a direction (a non-zero [x, y, "
           "z])";
  std::set<std::string> names;
  for (const PlyMaterialSpec& m : layup.materials) {
    const std::string at = "ply material '" + m.name + "'";
    if (m.name.empty())
      return "a ply material has no name";
    if (!names.insert(m.name).second)
      return at + " is stated twice";
    const struct {
      const char* key;
      double v;
    } positive[] = {{"e1_gpa", m.e1Gpa},   {"e2_gpa", m.e2Gpa},
                    {"g12_gpa", m.g12Gpa}, {"g13_gpa", m.g13Gpa},
                    {"g23_gpa", m.g23Gpa}, {"density_kg_m3", m.densityKgM3}};
    for (const auto& p : positive)
      if (!(p.v > 0.0) || !std::isfinite(p.v))
        return at + ": " + p.key + " must be a positive number";
    // The ply's plane-stress stiffness positive: nu12^2 E2/E1 < 1.
    if (!(m.nu12 >= 0.0) || !(m.nu12 * m.nu12 * m.e2Gpa / m.e1Gpa < 1.0))
      return at + ": nu12 must lie in [0, sqrt(e1/e2)) for the ply to be "
                  "stable";
    if (m.strengths)
      for (const double v : {m.xtMpa, m.xcMpa, m.ytMpa, m.ycMpa, m.s12Mpa})
        if (!(v > 0.0) || !std::isfinite(v))
          return at + ": its strengths (xt_mpa, xc_mpa, yt_mpa, yc_mpa, "
                      "s12_mpa, each positive) come all five or none";
    // A core's strength (docs/simulation/README.md#a-cores-strength): its
    // shear strengths and flatwise modulus, on a material a core ply names.
    if (m.coreStrengths)
      for (const double v : {m.tauLMpa, m.tauWMpa})
        if (!(v > 0.0) || !std::isfinite(v))
          return at + ": a core's shear strength (tau_l_mpa and tau_w_mpa, "
                      "or tau_mpa) must be a positive number";
    if (m.e3Gpa != 0.0 && (!(m.e3Gpa > 0.0) || !std::isfinite(m.e3Gpa)))
      return at + ": e3_gpa (a core's flatwise modulus) must be a positive "
                  "number";
    if (m.coreStrengths || m.e3Gpa > 0.0) {
      bool cores = false;
      for (const PlySpec& p : layup.plies)
        cores = cores || (p.core && p.material == m.name);
      if (!cores)
        return at + " states a core's " +
               (m.coreStrengths ? "shear strength" : "flatwise modulus") +
               " (tau_l_mpa, tau_w_mpa, tau_mpa, e3_gpa), and no core ply "
               "names it: they are read only for the ply marked core";
    }
  }
  for (size_t k = 0; k < layup.plies.size(); ++k) {
    const PlySpec& p = layup.plies[k];
    const std::string at = "ply " + std::to_string(k + 1);
    if (!names.count(p.material)) {
      std::string known;
      for (const std::string& n : names)
        known += (known.empty() ? "" : ", ") + n;
      return at + " names material '" + p.material +
             "', which the layup does not state; it states: " +
             (known.empty() ? std::string("none") : known);
    }
    if (!(p.thicknessMm > 0.0) || !std::isfinite(p.thicknessMm))
      return at + ": thickness_mm must be a positive number";
    if (!std::isfinite(p.angleDeg))
      return at + ": angle_deg must be a number";
    // A core is a sandwich's middle: one, with a face either side of it
    // (docs/simulation/README.md#sandwich-cores).
    if (p.core) {
      for (size_t j = 0; j < k; ++j)
        if (layup.plies[j].core)
          return at + " is a core, and ply " + std::to_string(j + 1) +
                 " is one already: a sandwich has one core";
      if (k == 0 || k + 1 == layup.plies.size())
        return at + " is a core with no face on its " +
               std::string(k == 0 ? "bottom" : "top") +
               " side: a core lies between two faces";
    }
  }
  return {};
}

shell::Section SectionOfLayup(const Layup& layup) {
  std::vector<shell::PlyMaterial> mats;
  std::map<std::string, int> index;
  for (const PlyMaterialSpec& m : layup.materials) {
    shell::PlyMaterial pm;
    pm.name = m.name;
    pm.e1 = m.e1Gpa * 1000.0;
    pm.e2 = m.e2Gpa * 1000.0;
    pm.g12 = m.g12Gpa * 1000.0;
    pm.g13 = m.g13Gpa * 1000.0;
    pm.g23 = m.g23Gpa * 1000.0;
    pm.nu12 = m.nu12;
    pm.density = m.densityKgM3 * 1e-12;
    pm.strengths = m.strengths;
    pm.xt = m.xtMpa;
    pm.xc = m.xcMpa;
    pm.yt = m.ytMpa;
    pm.yc = m.ycMpa;
    pm.s12 = m.s12Mpa;
    pm.coreStrengths = m.coreStrengths;
    pm.tauL = m.tauLMpa;
    pm.tauW = m.tauWMpa;
    pm.e3 = m.e3Gpa * 1000.0;
    index[m.name] = static_cast<int>(mats.size());
    mats.push_back(std::move(pm));
  }
  std::vector<shell::Ply> plies;
  for (const PlySpec& p : layup.plies)
    plies.push_back({index.at(p.material), p.thicknessMm, p.angleDeg, p.core});
  return shell::Section::Laminate(
      std::move(mats), std::move(plies),
      glm::dvec3(layup.reference[0], layup.reference[1], layup.reference[2]));
}

bool ResolveShells(const Document& part, const SimGeometry& geometry,
                   std::vector<ResolvedShell>& out, std::string* error) {
  out.clear();
  const std::vector<::Body>& bodies = part.GetBodies();
  const auto bodyNamed = [&](const std::string& name) {
    for (size_t b = 0; b < bodies.size(); ++b)
      if (bodies[b].name == name)
        return static_cast<int>(b);
    return -1;
  };
  const auto knownBodies = [&]() {
    std::string known;
    for (const ::Body& b : bodies)
      known += (known.empty() ? "" : ", ") + b.name;
    return known;
  };
  // Each region's body and faces; several regions of one body are its
  // zones, merged below.
  struct Zone {
    size_t region = 0;
    std::vector<int> faces;
  };
  std::vector<int> order;                 // bodies, in first-named order
  std::map<int, std::vector<Zone>> zones; // body -> its regions
  for (size_t r = 0; r < geometry.shells.size(); ++r) {
    const ShellRegion& region = geometry.shells[r];
    const std::string what = "shell " + std::to_string(r + 1);
    int bodyIndex = -1;
    std::vector<int> faces;
    if (region.faces.empty()) {
      bodyIndex = bodyNamed(region.body);
      if (bodyIndex < 0)
        return Refuse(error, what + ": the part has no body '" + region.body +
                                 "'; it has: " + knownBodies());
    } else {
      for (const ElementRef& ref : region.faces) {
        ResolvedFace rf;
        if (!ResolveFace(part, ref, what + "'s face", rf, error))
          return false;
        if (bodyIndex >= 0 && rf.bodyIndex != bodyIndex)
          return Refuse(error, what + ": its faces lie on two bodies ('" +
                                   bodies[bodyIndex].name + "' and '" +
                                   bodies[rf.bodyIndex].name +
                                   "'); a shell is one body's wall");
        bodyIndex = rf.bodyIndex;
        faces.push_back(rf.faceIndex);
      }
    }
    if (const std::string why = LayupRefusal(region.layup); !why.empty())
      return Refuse(error, what + "'s layup: " + why);
    if (region.layup.On() && region.thickness.value > 0.0)
      return Refuse(error, what + ": a layup's wall is its plies'; state "
                                  "thickness_mm or a layup, not both");
    const ::Body& body = bodies[bodyIndex];
    const TopoDS_Shape shape = body.shape.GetShape();
    if (faces.empty()) {
      // One side of the sheet: from its largest face, every face joined
      // to it smoothly.
      const std::vector<TopoDS_Face> all = FacesOf(shape);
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
    if (!zones.count(bodyIndex))
      order.push_back(bodyIndex);
    for (const Zone& z : zones[bodyIndex])
      for (const int f : faces)
        if (std::binary_search(z.faces.begin(), z.faces.end(), f))
          return Refuse(error, what + ": " + FaceLabel(body, f) + " is shell " +
                                   std::to_string(z.region + 1) +
                                   "'s too; a face is one region's (its own "
                                   "wall or layup)");
    zones[bodyIndex].push_back({r, std::move(faces)});
  }
  // A tied body: a solid of the part, not a shell itself, tied to one shell.
  std::map<int, int> tiedBy; // solid body -> shell body
  for (size_t r = 0; r < geometry.shells.size(); ++r)
    for (const std::string& name : geometry.shells[r].tie) {
      const std::string what = "shell " + std::to_string(r + 1);
      const int b = bodyNamed(name);
      if (b < 0)
        return Refuse(error, what + " ties body '" + name +
                                 "', which the part does not have; it has: " +
                                 knownBodies());
      if (zones.count(b))
        return Refuse(error, what + " ties body '" + name +
                                 "', which is a shell itself: a tie joins "
                                 "a shell to a solid");
      int self = -1;
      for (const auto& [body, zs] : zones)
        for (const Zone& z : zs)
          if (z.region == r)
            self = body;
      const auto [it, fresh] = tiedBy.emplace(b, self);
      if (!fresh && it->second != self)
        return Refuse(error, what + " ties body '" + name +
                                 "', which another shell ties already: a "
                                 "solid is tied to one shell");
    }
  for (const int bodyIndex : order) {
    const ::Body& body = bodies[bodyIndex];
    const std::string what = "body '" + body.name + "''s shell";
    ResolvedShell rs;
    rs.bodyIndex = bodyIndex;
    // Every zone's faces, each with its region.
    std::vector<std::pair<int, size_t>> faceRegion;
    for (const Zone& z : zones[bodyIndex]) {
      rs.regions.push_back(z.region);
      for (const int f : z.faces)
        faceRegion.push_back({f, z.region});
    }
    std::sort(faceRegion.begin(), faceRegion.end());
    std::vector<int> faces;
    for (const auto& [f, r] : faceRegion)
      faces.push_back(f);
    const TopoDS_Shape shape = body.shape.GetShape();
    const std::vector<TopoDS_Face> all = FacesOf(shape);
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
    // Each region's section: a layup is a section of its own, one for the
    // region; a wall is the region's stated one, the sheet's gauge, or each
    // face's own.
    std::map<size_t, int> layupOf;
    for (size_t i = 0; i < faces.size(); ++i) {
      const size_t r = faceRegion[i].second;
      const ShellRegion& region = geometry.shells[r];
      const std::string zone = "shell " + std::to_string(r + 1);
      const std::optional<double> measured =
          walls[i] > 0.0 ? std::optional<double>(walls[i]) : std::nullopt;
      double stated = region.layup.On() ? region.layup.ThicknessMm()
                                        : region.thickness.value;
      if (!(stated > 0.0) && part.SheetMetal())
        stated = part.SheetMetal()->thickness;
      int layup = -1;
      if (region.layup.On()) {
        auto it = layupOf.find(r);
        if (it == layupOf.end()) {
          it =
              layupOf.emplace(r, static_cast<int>(rs.plan.layups.size())).first;
          rs.plan.layups.push_back(region.layup);
        }
        layup = it->second;
      }
      rs.plan.faceLayup.push_back(layup);
      if (stated > 0.0) {
        if (measured && std::abs(*measured - stated) > 0.1 * stated)
          return Refuse(
              error,
              zone + ": the wall under " + FaceLabel(body, faces[i]) +
                  " measures " + Mm(*measured) + ", not the " + Mm(stated) +
                  (region.layup.On() ? " its plies add up to" : " stated") +
                  " (accepted: within a tenth); " +
                  (region.layup.On()
                       ? std::string("state the plies of that wall")
                       : std::string("state its wall, or leave "
                                     "thickness_mm out to take each "
                                     "face's own")));
        rs.plan.thickness.push_back(stated);
      } else {
        if (!measured || !(*measured > 0.0))
          return Refuse(error, zone + ": the wall under " +
                                   FaceLabel(body, faces[i]) +
                                   " could not be measured; state "
                                   "thickness_mm");
        rs.plan.thickness.push_back(*measured);
      }
    }
    for (const auto& [solid, shellBody] : tiedBy)
      if (shellBody == bodyIndex)
        rs.plan.tied.push_back(solid);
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
    // The fill meshed as tet10 (#a-fill-in-the-same-body), when a region of
    // the body asks.
    for (const Zone& z : zones[bodyIndex])
      rs.plan.fill = rs.plan.fill || geometry.shells[z.region].fill;
    if (rs.plan.fill) {
      std::string why;
      if (!FillOf(shape, all, faces, rs.plan, &why))
        return Refuse(error, what + ": fill: " + why);
    }
    // A fill modelled counts with the walls.
    if (rs.plan.modelledVolumeMm3 + rs.plan.fillVolumeMm3 <
        0.5 * rs.plan.bodyVolumeMm3) {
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
      if (study.solver == Solver::Calculix) {
        for (const Layup& lay : rs.plan.layups)
          for (const PlySpec& p : lay.plies)
            if (p.core)
              return Refuse(error, "body '" + bp.bodyName +
                                       "' is a sandwich, whose core solves "
                                       "in-house (solver: auto or "
                                       "in_house): CalculiX's expanded "
                                       "shell would read the core through "
                                       "its thickness, which the section "
                                       "does not state");
        if (!rs.plan.tied.empty() || rs.plan.fill)
          return Refuse(error, "body '" + bp.bodyName + "' is a shell " +
                                   (rs.plan.fill ? "with its fill as tets"
                                                 : "tied to a solid") +
                                   ", which solves in-house (solver: auto or "
                                   "in_house)");
      }
      bp.shell = std::make_shared<const ShellPlan>(rs.plan);
      if (!rs.plan.tied.empty() && study.type != AnalysisType::Static &&
          study.type != AnalysisType::Modal)
        return Refuse(error, "body '" + bp.bodyName +
                                 "' is a shell tied to a solid, which is "
                                 "solved static or modal");
      for (const int t : rs.plan.tied) {
        const StudyBodyPlan* solid = nullptr;
        for (const StudyBodyPlan& o : plan.bodies)
          if (o.bodyIndex == t)
            solid = &o;
        if (solid == nullptr)
          return Refuse(error, "body '" + bp.bodyName + "' is tied to body " +
                                   std::to_string(t) +
                                   ", which the study does not solve");
        if (!solid->members.empty() || !solid->partners.empty() ||
            !solid->contacts.empty())
          return Refuse(error, "body '" + solid->bodyName +
                                   "' is tied to the shell '" + bp.bodyName +
                                   "', and a tied solid is not in a bonded "
                                   "group or beside a contact");
      }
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
  // The fill (#a-fill-in-the-same-body): planned and meshed as a solid of
  // its own -- tet10, the body's material, the study's supports and loads
  // on the body's faces it lies on -- and tied to the walls at the solve.
  // `fillFaceOf` each of its faces' face of the body (-1: a face the cut
  // made, against a wall's slab).
  std::vector<int> fillFaceOf;
  std::set<int> fillOwns; // the body's faces the fill lies on
  if (sp.fill) {
    const std::vector<TopoDS_Face> fillFaces = FacesOf(sp.fillShape);
    fillFaceOf.assign(fillFaces.size(), -1);
    std::set<int> picked(sp.faces.begin(), sp.faces.end());
    double scale = 1.0;
    for (const double t : sp.thickness)
      scale = std::max(scale, t);
    for (size_t j = 0; j < fillFaces.size(); ++j) {
      const std::optional<glm::dvec3> p = PointInside(fillFaces[j]);
      if (!p)
        continue;
      for (size_t f = 0; f < all.size(); ++f) {
        if (picked.count(static_cast<int>(f)))
          continue;
        Bnd_Box fb;
        BRepBndLib::Add(all[f], fb);
        fb.Enlarge(1e-4 * scale);
        if (fb.IsOut(gp_Pnt(p->x, p->y, p->z)))
          continue;
        if (Distance(*p, all[f]) <= 1e-4 * scale) {
          fillFaceOf[j] = static_cast<int>(f);
          fillOwns.insert(static_cast<int>(f));
          break;
        }
      }
    }
    StudyPlan fp;
    fp.type = plan.type;
    fp.solver = plan.solver;
    fp.caseNames = plan.caseNames;
    fp.numModes = plan.numModes;
    fp.gravity = plan.gravity;
    StudyBodyPlan fb;
    fb.bodyIndex = bp.bodyIndex;
    fb.bodyName = bp.bodyName + "'s fill";
    fb.shape = sp.fillShape;
    fb.settings = bp.settings;
    fb.settings.faceSizes.clear();
    fb.settings.walls.reset();
    fb.mat = bp.mat;
    for (const auto& [face, load] : bp.loads)
      for (size_t j = 0; j < fillFaceOf.size(); ++j)
        if (fillFaceOf[j] == face)
          fb.loads.push_back({static_cast<int>(j), load});
    fp.bodies.push_back(std::move(fb));
    StudyJobInput fin;
    std::string err;
    if (!MeshPlannedStudy(fp, fin, &err) || fin.bodies.size() != 1)
      return Refuse(error, who + "its fill: " + err);
    job->fill = std::make_shared<StudyJobBody>(std::move(fin.bodies[0]));
    job->fillTouch = sp.slabs;
    job->fillFaceOf = fillFaceOf;
  }
  std::map<int, double> faceT;
  std::map<int, int> faceLayup;
  for (size_t i = 0; i < sp.faces.size(); ++i) {
    faceT[sp.faces[i]] = sp.thickness[i];
    faceLayup[sp.faces[i]] = i < sp.faceLayup.size() ? sp.faceLayup[i] : -1;
  }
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
  // A section a wall (the body's material) or a laminate (its layup's).
  std::map<std::pair<int, double>, int> sectionOf;
  for (size_t t = 0; t < tris.size(); ++t) {
    const int lay = faceLayup[surf->triFace[t]];
    const double th = lay >= 0 ? 0.0 : faceT[surf->triFace[t]];
    auto it = sectionOf.find({lay, th});
    if (it == sectionOf.end()) {
      it = sectionOf.emplace(std::pair{lay, th}, int(m.sections.size())).first;
      m.sections.push_back(lay >= 0 ? SectionOfLayup(sp.layups[lay])
                                    : shell::Section::Isotropic(bp.mat, th));
      job->sectionLaminate.push_back(lay);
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
      // A RIM: a face that meets a picked face along an edge reaches the
      // nodes on that edge and no others. Its own row only: by distance
      // (below) a fine mesh of a thick wall had every row within half the
      // wall of the rim held, and clamped a simply supported end.
      TopoDS_Compound rim;
      BRep_Builder rb;
      rb.MakeCompound(rim);
      bool anyRim = false;
      for (TopExp_Explorer e(all[face], TopAbs_EDGE); e.More(); e.Next()) {
        bool shared = false;
        for (const auto& [f, t] : faceT) {
          for (TopExp_Explorer pe(all[f], TopAbs_EDGE); pe.More() && !shared;
               pe.Next())
            shared = pe.Current().IsSame(e.Current());
          if (shared)
            break;
        }
        if (shared) {
          rb.Add(rim, e.Current());
          anyRim = true;
        }
      }
      if (anyRim) {
        Bnd_Box box;
        BRepBndLib::Add(rim, box);
        double tMax = 0.0;
        for (const double v : sp.thickness)
          tMax = std::max(tMax, v);
        box.Enlarge(1e-3 * (1.0 + tMax));
        for (size_t i = 0; i < nn; ++i) {
          // The node where it was meshed, on the picked face: on the rim
          // edge itself to the mesher's precision.
          const glm::dvec3& q = surf->nodes[i];
          if (box.IsOut(gp_Pnt(q.x, q.y, q.z)))
            continue;
          if (inside(q) && Distance(q, rim) <= 1e-3 * (1.0 + wall[i]))
            on[i] = 1;
        }
      }
      // Any other face (the wall's other side): the nodes whose mid-surface
      // point lies within its half wall.
      Bnd_Box box;
      BRepBndLib::Add(all[face], box);
      double tMax = 0.0;
      for (const double v : sp.thickness)
        tMax = std::max(tMax, v);
      box.Enlarge(tMax);
      for (size_t i = 0; i < nn && !anyRim; ++i) {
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

  // Why a load reached nothing: the face it was tested against, how it was
  // tested, and how far the nearest shell node (in its region) lies from
  // it -- a fixed patch on a bolt boss one wall short of the skin reads
  // differently from one on the far side of the part.
  const auto reachMiss = [&](int face, const Load& load) -> std::string {
    const std::string named = load.face.name.empty()
                                  ? "face " + std::to_string(face)
                                  : "face '" + load.face.name + "'";
    const std::string how = faceT.count(face)
                                ? " (a picked face: its own elements)"
                                : " (not a picked face: the shell nodes within "
                                  "half the wall of it, or on its rim)";
    // Candidates by their distance to points spread over the face's
    // parameter range, then measured exactly.
    std::vector<glm::dvec3> samples;
    {
      const BRepAdaptor_Surface a(all[face]);
      const double u0 = a.FirstUParameter(), u1 = a.LastUParameter();
      const double v0 = a.FirstVParameter(), v1 = a.LastVParameter();
      constexpr int kN = 16;
      for (int iu = 0; iu <= kN; ++iu)
        for (int iv = 0; iv <= kN; ++iv) {
          const gp_Pnt q =
              a.Value(u0 + (u1 - u0) * iu / kN, v0 + (v1 - v0) * iv / kN);
          samples.push_back({q.X(), q.Y(), q.Z()});
        }
    }
    std::vector<std::pair<double, size_t>> nearest;
    size_t inRegion = 0;
    for (size_t i = 0; i < nn; ++i) {
      if (!load.region.IsWhole() && !load.region.Contains(surf->nodes[i]))
        continue;
      ++inRegion;
      double d2 = 1e300;
      for (const glm::dvec3& q : samples) {
        const glm::dvec3 d = m.nodes[i] - q;
        d2 = std::min(d2, glm::dot(d, d));
      }
      nearest.push_back({d2, i});
    }
    std::string s = "; tested against " + named + how;
    if (inRegion == 0)
      return s + ", and no shell node lies inside the region at all";
    std::sort(nearest.begin(), nearest.end());
    double best = 1e300, wallAt = 0.0;
    for (size_t k = 0; k < nearest.size() && k < 64; ++k) {
      const double d = Distance(m.nodes[nearest[k].second], all[face]);
      if (d < best) {
        best = d;
        wallAt = wall[nearest[k].second];
      }
    }
    if (best >= 1e299)
      return s;
    return s + ": the nearest shell node" +
           (load.region.IsWhole() ? "" : " inside the region") +
           " has its mid-surface " + std::format("{:.3g}", best) +
           " mm from it, where the wall is " + std::format("{:.3g}", wallAt) +
           " mm";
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
    // A face the fill lies on (#a-fill-in-the-same-body): the fill takes
    // its force or pressure whole; a support holds the fill there and the
    // shell nodes it reaches, if any.
    const bool toFill = fillOwns.count(face) > 0;
    const bool isSupport = load.type == LoadType::Fixed ||
                           load.type == LoadType::Held ||
                           load.type == LoadType::Roller;
    if (toFill && !isSupport)
      continue;
    const Reach r = reach(face, load.region);
    if (r.nodes.empty() && toFill)
      continue;
    if (r.nodes.empty())
      return Refuse(error,
                    who + LoadTypeToString(load.type) + " " +
                        std::to_string(load.id) +
                        (load.region.IsWhole()
                             ? "'s face reaches none of the shell: it is "
                               "neither a picked face, the wall's other side "
                               "under one, nor a rim of it"
                             : "'s region holds none of the shell under its "
                               "face") +
                        reachMiss(face, load));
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
      if (load.hasPoint) {
        // At a point (docs/simulation/README.md#a-force-at-a-point): on
        // the element of the wall the face reaches that the point lies
        // over, split onto its corners by the point's area coordinates
        // there (a node's own, at a node).
        std::vector<char> reached(nn, 0);
        for (const int n : r.nodes)
          reached[n] = 1;
        double best = 1e300;
        int bestTri = -1;
        glm::dvec3 bestL(0.0);
        for (size_t t = 0; t < tris.size(); ++t) {
          const auto& q = tris[t];
          if (!reached[q[0]] && !reached[q[1]] && !reached[q[2]])
            continue;
          const glm::dvec3 L = NearestOnTriangle(load.point, m.nodes[q[0]],
                                                 m.nodes[q[1]], m.nodes[q[2]]);
          const glm::dvec3 at =
              L.x * m.nodes[q[0]] + L.y * m.nodes[q[1]] + L.z * m.nodes[q[2]];
          const double d = glm::length(load.point - at);
          if (d < best) {
            best = d;
            bestTri = static_cast<int>(t);
            bestL = L;
          }
        }
        if (bestTri < 0)
          return Refuse(error, who + "force " + std::to_string(load.id) +
                                   ": its face reaches no element of the "
                                   "shell to put its point on");
        const auto& q = tris[bestTri];
        const double tWall =
            bestL.x * wall[q[0]] + bestL.y * wall[q[1]] + bestL.z * wall[q[2]];
        const double edge =
            std::max({glm::length(m.nodes[q[1]] - m.nodes[q[0]]),
                      glm::length(m.nodes[q[2]] - m.nodes[q[1]]),
                      glm::length(m.nodes[q[0]] - m.nodes[q[2]])});
        // Half the wall (a point on either face of it), and a twentieth of
        // an element for the facets' sag on a curved wall.
        if (best > 0.55 * tWall + 0.05 * edge)
          return Refuse(
              error,
              who + "force " + std::to_string(load.id) + "'s point (" +
                  std::format("{:.4g}, {:.4g}, {:.4g}", load.point.x,
                              load.point.y, load.point.z) +
                  ") is " + std::format("{:.3g}", best) +
                  " mm from the mid-surface of the wall its face reaches, "
                  "where the wall is " +
                  std::format("{:.3g}", tWall) +
                  " mm: a point load acts at a point of the wall, within "
                  "half of it");
        for (int k = 0; k < 3; ++k)
          if (bestL[k] > 0.0) {
            const glm::dvec3 f = bestL[k] * F;
            c.nodal.push_back({q[k], {f.x, f.y, f.z, 0, 0, 0}});
          }
        continue;
      }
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
    // A thick wall standing on a thinner one (a pylon on a skin: a T) meets
    // it over its whole foot, not along a line. Tied node to nearest node,
    // the thin wall was free to bend under the foot and took the thick
    // one's moment along one row. So each thin node under the foot --
    // within half the thick wall of its mid-surface, along the free edge
    // the thick wall ends at -- is carried by the nearest of that edge's
    // nodes, which become masters: the foot is as rigid as the solid
    // there, many thin walls thick.
    {
      // A free-edge node tied onto a wall under 1/1.2 of its own, the two
      // more than 60 degrees apart (a step's walls lie parallel and keep
      // their ties).
      std::vector<char> foot(nn, 0);
      for (const shell::Tie& t : m.ties)
        if (wall[t.slave] > 1.2 * wall[t.master] &&
            std::abs(glm::dot(m.normals[t.slave], m.normals[t.master])) < 0.5)
          foot[t.slave] = 1;
      // The foot's edge: free edges both of whose nodes are so tied, and
      // such a node alone where it has no such neighbour.
      std::vector<std::pair<int, int>> segs;
      std::vector<char> inSeg(nn, 0);
      for (const auto& [e, n] : uses)
        if (n == 1 && foot[e.first] && foot[e.second]) {
          segs.push_back(e);
          inSeg[e.first] = inSeg[e.second] = 1;
        }
      for (size_t i = 0; i < nn; ++i)
        if (foot[i] && !inSeg[i])
          segs.push_back({int(i), int(i)});
      std::vector<int> footMaster(nn, -1);
      std::vector<double> footDist(nn, 0.0);
      for (const auto& [a, b] : segs) {
        const glm::dvec3 &xa = m.nodes[a], &xb = m.nodes[b];
        const glm::dvec3 ab = xb - xa;
        const double len2 = glm::dot(ab, ab);
        // The thin wall's normal: the node the edge was tied onto's.
        const glm::dvec3 thinN = m.normals[masterOf[a]];
        const auto c0 = cell(0.5 * (surf->nodes[a] + surf->nodes[b]));
        for (long long dx = -1; dx <= 1; ++dx)
          for (long long dy = -1; dy <= 1; ++dy)
            for (long long dz = -1; dz <= 1; ++dz) {
              const auto it = grid.find({c0[0] + dx, c0[1] + dy, c0[2] + dz});
              if (it == grid.end())
                continue;
              for (const int p : it->second) {
                if (foot[p] || isHeld[p] || role[p] == 2)
                  continue;
                // A node of the thin wall (the thick wall's own lie across
                // its normal).
                if (std::abs(glm::dot(m.normals[p], thinN)) < 0.5)
                  continue;
                const glm::dvec3& x = m.nodes[p];
                // Along the edge, past its ends by half the segment: each
                // node carries the thin wall half way to its neighbours.
                const double s = len2 > 0.0 ? glm::dot(x - xa, ab) / len2 : 0.0;
                if (s < -0.5 || s > 1.5)
                  continue;
                const glm::dvec3 y = xa + std::clamp(s, 0.0, 1.0) * ab;
                const int end = s < 0.5 ? a : b;
                if (std::abs(glm::dot(x - y, m.normals[end])) >
                        0.5 * wall[end] * (1.0 + 1e-6) ||
                    glm::length(x - y) > reach)
                  continue;
                const double dn = glm::length(x - m.nodes[end]);
                if (footMaster[p] < 0 || dn < footDist[p]) {
                  footMaster[p] = end;
                  footDist[p] = dn;
                }
              }
            }
      }
      int spread = 0;
      std::vector<char> footHolds(nn, 0);
      for (size_t p = 0; p < nn; ++p)
        if (footMaster[p] >= 0) {
          ++spread;
          footHolds[footMaster[p]] = 1;
        }
      if (spread > 0) {
        // The foot's edge nodes that carry a thin node are masters now, the
        // thin nodes under the foot (and whatever was tied to them) their
        // slaves; a foot node that carries none keeps its first tie.
        std::vector<int> slaveOf(nn, -1);
        for (const shell::Tie& t : m.ties)
          if (!footHolds[t.slave])
            slaveOf[t.slave] = t.master;
        for (size_t p = 0; p < nn; ++p)
          if (footMaster[p] >= 0)
            slaveOf[p] = footMaster[p];
        // A master that is a slave: carried by the end of its chain.
        for (size_t i = 0; i < nn; ++i)
          for (int hops = 0;
               slaveOf[i] >= 0 && slaveOf[slaveOf[i]] >= 0 && hops < 8; ++hops)
            slaveOf[i] = slaveOf[slaveOf[i]];
        m.ties.clear();
        for (size_t i = 0; i < nn; ++i)
          if (slaveOf[i] >= 0 && slaveOf[i] != int(i))
            m.ties.push_back({int(i), slaveOf[i]});
        LOG_INFO("fem shell: {} nodes of a thin wall tied over the foot of a "
                 "thicker one",
                 spread);
      }
      job->report.footNodes = spread;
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
    std::map<int, std::set<int>> freeFaces;              // piece -> its faces
    std::map<int, std::pair<glm::dvec3, double>> freeAt; // area-weighted
    for (size_t t = 0; t < tris.size(); ++t) {
      const int piece = find(tris[t][0]);
      if (!heldPieces.count(piece)) {
        freeFaces[piece].insert(surf->triFace[t]);
        const glm::dvec3 &p0 = surf->nodes[tris[t][0]],
                         &p1 = surf->nodes[tris[t][1]],
                         &p2 = surf->nodes[tris[t][2]];
        const double a = 0.5 * glm::length(glm::cross(p1 - p0, p2 - p0));
        freeAt[piece].first += a * (p0 + p1 + p2) / 3.0;
        freeAt[piece].second += a;
      }
    }
    // (With a fill, a piece may be held through it: the solve names a
    // motion the supports leave free.)
    if (!job->holds.empty() && !freeFaces.empty() && !job->fill) {
      // Each free piece by where it is and how big, and its faces: an
      // index alone sent a generator to list_elements and a script.
      std::string names;
      size_t shownPieces = 0;
      for (const auto& [piece, fs] : freeFaces) {
        if (shownPieces++ >= 4)
          break;
        const auto& [sum, area] = freeAt[piece];
        const glm::dvec3 c = area > 0.0 ? sum / area : glm::dvec3(0.0);
        std::string faces;
        int shown = 0;
        for (const int f : fs)
          if (shown++ < 4)
            faces += (faces.empty() ? "" : ", ") + std::to_string(f);
        char at[160];
        std::snprintf(at, sizeof at, " about (%.1f, %.1f, %.1f) mm, %.4g mm2",
                      c.x, c.y, c.z, area);
        names += (names.empty() ? "" : "; ") +
                 std::string(fs.size() == 1 ? "face " : "faces ") + faces +
                 (shown > 4 ? ", ..." : "") + at;
      }
      if (freeFaces.size() > shownPieces)
        names += "; ...";
      return Refuse(error,
                    who + std::to_string(freeFaces.size()) +
                        (freeFaces.size() == 1 ? " piece" : " pieces") +
                        " of the shell joins no support (" + names +
                        "): its faces meet the rest at a corner or not at "
                        "all. Pick the faces between, or leave it out");
    }
  }

  // Where two zones' walls differ (#thick-to-thin-junctions), a node their
  // faces share is split: a copy on each wall's own mid-surface (half that
  // wall in from the picked side, along that wall's own normal), the
  // thickest's the node itself and every other tied to it as a rigid link,
  // the offset between the mid-surfaces carried exactly. A node held, or
  // already in a tie, keeps the walls' mean.
  {
    std::vector<char> busy(nn, 0);
    for (const shell::Hold& h : job->holds)
      busy[h.node] = 1;
    for (const shell::Tie& t : m.ties)
      busy[t.slave] = busy[t.master] = 1;
    std::vector<std::vector<int>> trisAt(nn);
    for (size_t t = 0; t < tris.size(); ++t)
      for (int k = 0; k < 3; ++k)
        trisAt[tris[t][k]].push_back(static_cast<int>(t));
    for (size_t i = 0; i < nn; ++i) {
      if (busy[i] || trisAt[i].empty())
        continue;
      // Its triangles by wall: the walls more than 1 % apart.
      std::map<double, std::vector<int>> byWall;
      for (const int t : trisAt[i]) {
        const double th = faceT[surf->triFace[t]];
        bool merged = false;
        for (auto& [w, list] : byWall)
          if (std::abs(w - th) <= 0.01 * std::max(w, th)) {
            list.push_back(t);
            merged = true;
            break;
          }
        if (!merged)
          byWall[th].push_back(t);
      }
      if (byWall.size() < 2)
        continue;
      const auto place = [&](double w, const std::vector<int>& list) {
        glm::dvec3 n(0.0);
        for (const int t : list)
          n += glm::cross(surf->nodes[tris[t][1]] - surf->nodes[tris[t][0]],
                          surf->nodes[tris[t][2]] - surf->nodes[tris[t][0]]);
        n = glm::length(n) > 0.0 ? glm::normalize(n) : m.normals[i];
        return std::pair{surf->nodes[i] - 0.5 * w * n, n};
      };
      // The thickest wall keeps the node.
      auto thick = std::prev(byWall.end());
      const auto [pm, nm] = place(thick->first, thick->second);
      m.nodes[i] = pm;
      m.normals[i] = nm;
      for (auto it = byWall.begin(); it != thick; ++it) {
        const auto [pc, nc] = place(it->first, it->second);
        const int copy = static_cast<int>(m.nodes.size());
        m.nodes.push_back(pc);
        m.normals.push_back(nc);
        for (const int t : it->second)
          for (int k = 0; k < 3; ++k)
            if (m.tris[t][k] == static_cast<int>(i))
              m.tris[t][k] = copy;
        m.ties.push_back({copy, static_cast<int>(i)});
        job->copies[static_cast<int>(i)].push_back(copy);
      }
    }
    if (!job->copies.empty())
      LOG_INFO("fem shell: {} nodes split where walls of different "
               "thickness meet, each copy tied to the thickest's",
               job->copies.size());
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
  // The fill's tets drawn beside the shell: its nodes are the model's
  // from the shell's last (SolveTiedShell numbers the fill first), and its
  // surface where it lies on the body's faces (the faces the cut made lie
  // inside the body, against the walls).
  int fillTets = 0;
  if (job->fill) {
    const FemMesh& fm = job->fill->mesh;
    const int base = static_cast<int>(d.nodes.size());
    const int model0 = static_cast<int>(m.nodes.size());
    for (size_t i = 0; i < fm.nodes.size(); ++i) {
      d.nodes.push_back(fm.nodes[i]);
      job->displayOf.push_back({model0 + int(i), model0 + int(i)});
    }
    for (std::array<int, 10> q : fm.tets) {
      for (int& v : q)
        v += base;
      d.tets.push_back(q);
    }
    for (FemMesh::BoundaryTri bt : fm.boundary) {
      if (bt.faceIndex < 0 || bt.faceIndex >= int(fillFaceOf.size()) ||
          fillFaceOf[bt.faceIndex] < 0)
        continue;
      for (int& v : bt.nodes)
        v += base;
      bt.faceIndex = fillFaceOf[bt.faceIndex];
      d.boundary.push_back(bt);
    }
    fillTets = static_cast<int>(fm.tets.size());
    // Its supports' nodes join the shell's, by load, for the reactions.
    for (const SupportFacets& sf : job->fill->supports) {
      std::set<int> once;
      for (const int t : sf.tris)
        for (const int v : fm.boundary[t].nodes)
          once.insert(model0 + v);
      bool merged = false;
      for (ShellJob::Support& have : job->supports)
        if (have.id == sf.id && sf.id != 0) {
          have.nodes.insert(have.nodes.end(), once.begin(), once.end());
          merged = true;
        }
      if (!merged)
        job->supports.push_back(
            {sf.id, sf.type, std::vector<int>(once.begin(), once.end())});
    }
  }
  d.stats.nodeCount = d.nodes.size();
  d.stats.tetCount = fillTets;
  d.stats.worstQuality = job->fill ? job->fill->mesh.stats.worstQuality : 1.0;
  d.stats.shapeVolumeMm3 = sp.bodyVolumeMm3;
  d.stats.volumeMm3 = sp.modelledVolumeMm3 + sp.fillVolumeMm3;

  StudyBodyResult::Shell& rep = job->report;
  rep.on = true;
  rep.elements = static_cast<int>(tris.size());
  rep.nodes = static_cast<int>(nn);
  for (size_t i = 0; i < sp.faces.size(); ++i)
    rep.faceThickness.push_back({sp.faces[i], sp.thickness[i]});
  rep.modelledVolumeMm3 = sp.modelledVolumeMm3;
  rep.bodyVolumeMm3 = sp.bodyVolumeMm3;
  rep.leftOut = sp.leftOut;
  rep.junctionNodes = static_cast<int>(job->copies.size());
  rep.fillVolumeMm3 = sp.fill ? sp.fillVolumeMm3 : 0.0;
  rep.fillTets = fillTets;
  for (size_t l = 0; l < sp.layups.size(); ++l) {
    const Layup& lay = sp.layups[l];
    StudyBodyResult::Shell::Laminate lam;
    for (size_t i = 0; i < sp.faces.size(); ++i)
      if (i < sp.faceLayup.size() && sp.faceLayup[i] == static_cast<int>(l))
        lam.faces.push_back(sp.faces[i]);
    lam.reference = lay.reference;
    for (const PlySpec& p : lay.plies) {
      StudyBodyResult::Shell::Laminate::Ply ply;
      ply.material = p.material;
      ply.thicknessMm = p.thicknessMm;
      ply.angleDeg = p.angleDeg;
      ply.core = p.core;
      for (const PlyMaterialSpec& pm : lay.materials)
        if (pm.name == p.material) {
          ply.strengths = pm.strengths;
          lam.massPerAreaKgM2 += pm.densityKgM3 * p.thicknessMm * 1e-3;
        }
      lam.plies.push_back(ply);
    }
    rep.laminates.push_back(std::move(lam));
  }

  job->tiedBodies = sp.tied;
  job->shape = bp.shape;
  jb.bodyIndex = bp.bodyIndex;
  jb.bodyName = bp.bodyName;
  jb.mat = bp.mat;
  jb.shell = std::move(job);
  return true;
}

namespace {

// SolveShellBody, or with a model of the shell and what is tied to it
// (`model`, `holds`, `cases` all set: SolveTiedShell's), whose every case
// answer is handed back in `allOut`.
bool SolveShellWith(const StudyJobInput& in, StudyJobBody& jb,
                    StudyBodyResult& sbr, StudyRuntime& rt,
                    const SolveOptions& options, std::string* error,
                    const shell::Model* model,
                    const std::vector<shell::Hold>* holds,
                    const std::vector<shell::Case>* givenCases,
                    std::vector<shell::CaseResult>* allOut,
                    std::vector<shell::Mode>* modesOut = nullptr) {
  const ShellJob& job = *jb.shell;
  const shell::Model& mod = model ? *model : job.model;
  const std::string who = "body '" + jb.bodyName + "': ";
  shell::Options so;
  const uint64_t available =
      options.availableBytes ? options.availableBytes : AvailableMemoryBytes();
  so.factorLimitBytes =
      available > 0 ? static_cast<uint64_t>(kMeshRefuseShare * available) : 0;
  so.factorLimitFromMachine = options.availableBytes == 0;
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
    std::optional<std::vector<shell::Mode>> modes;
    const std::vector<shell::Hold>& hs = holds ? *holds : job.holds;
    if (in.solver == Solver::Calculix) {
      // On CalculiX (docs/simulation/README.md#a-shell-study-on-calculix):
      // its frequencies, effective masses and translations, each shape's
      // rotations this element's to them.
      std::vector<ShellCalculixMode> cm;
      if (!ShellModesOnCalculix(mod, hs, in.numModes, options, cm, &err))
        return Refuse(error, who + err);
      std::vector<shell::Given> given;
      std::vector<shell::Case> none(cm.size());
      for (ShellCalculixMode& c : cm) {
        double peak = 0.0;
        for (const glm::dvec3& u : c.translation)
          peak = std::max(peak, glm::length(u));
        shell::Given g;
        for (glm::dvec3 u : c.translation)
          g.translation.push_back(peak > 0.0 ? u / peak : u);
        g.reactionN.assign(g.translation.size(), glm::dvec3(0.0));
        given.push_back(std::move(g));
      }
      shell::Options go = so;
      go.given = &given;
      const auto shapes = shell::SolveStatic(mod, hs, none, &err, go, &stats);
      if (!shapes)
        return Refuse(error, who + err);
      modes.emplace();
      for (size_t i = 0; i < cm.size(); ++i) {
        shell::Mode md;
        md.frequencyHz = cm[i].frequencyHz;
        md.effectiveMassKg = cm[i].effectiveMassKg;
        md.shape = (*shapes)[i].u;
        modes->push_back(std::move(md));
      }
      for (size_t e = 0; e < mod.tris.size(); ++e) {
        const auto& t = mod.tris[e];
        const double a =
            0.5 * glm::length(glm::cross(mod.nodes[t[1]] - mod.nodes[t[0]],
                                         mod.nodes[t[2]] - mod.nodes[t[0]]));
        massKg += 1000.0 * a *
                  mod.sections[mod.triSection.empty() ? 0 : mod.triSection[e]]
                      .massPerArea;
      }
    } else
      modes =
          shell::SolveModes(mod, hs, in.numModes, &err, so, &massKg, &stats);
    if (!modes)
      return Refuse(error, who + err);
    if (modesOut)
      *modesOut = *modes;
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
    std::vector<shell::Case> cases = givenCases ? *givenCases : job.cases;
    const glm::dvec3 g = in.gravity * 1000.0; // m/s^2 -> mm/s^2
    for (shell::Case& c : cases)
      c.gravity = g;
    // On CalculiX (docs/simulation/README.md#a-shell-study-on-calculix): its
    // translations and reactions, the rotations and everything after them
    // this element's.
    std::vector<shell::Given> given;
    if (in.solver == Solver::Calculix) {
      if (!ShellOnCalculix(model ? *model : job.model,
                           holds ? *holds : job.holds, cases, options, given,
                           &err))
        return Refuse(error, who + err);
      so.given = &given;
    }
    const auto all =
        shell::SolveStatic(model ? *model : job.model,
                           holds ? *holds : job.holds, cases, &err, so, &stats);
    if (!all)
      return Refuse(error, who + err);
    if (allOut)
      *allOut = *all;
    const double yield = jb.mat.yieldMPa;
    // A node of a laminate's element has no yield to read (its plies'
    // failure indices are its strength): no factor of safety there.
    std::vector<char> layered(mod.nodes.size(), 0);
    for (size_t e = 0; e < job.model.tris.size(); ++e)
      if (job.model.sections[job.model.triSection[e]].Layered())
        for (const int n : job.model.tris[e])
          layered[n] = 1;
    for (const auto& [n, cs] : job.copies)
      for (const int c : cs)
        layered[n] = layered[n] || layered[c];
    std::vector<FemResults> results;
    size_t caseIndex = 0;
    for (const shell::CaseResult& cr0 : *all) {
      // A node split at a junction is drawn as the copy whose surfaces are
      // the more stressed: the thin side's, as a rule.
      shell::CaseResult crw;
      const shell::CaseResult* use = &cr0;
      if (!job.copies.empty()) {
        crw = cr0;
        for (const auto& [n, cs] : job.copies)
          for (const int c : cs)
            if (std::max(cr0.vmTop[c], cr0.vmBottom[c]) >
                std::max(crw.vmTop[n], crw.vmBottom[n])) {
              crw.top[n] = cr0.top[c];
              crw.bottom[n] = cr0.bottom[c];
              crw.vmTop[n] = cr0.vmTop[c];
              crw.vmBottom[n] = cr0.vmBottom[c];
            }
        use = &crw;
      }
      const shell::CaseResult& cr = *use;
      for (size_t s = 0; s < job.sectionLaminate.size(); ++s) {
        const int l = job.sectionLaminate[s];
        if (l < 0 || s >= cr.plies.size() || cr.plies[s].empty())
          continue;
        auto& peaks = sbr.shell.laminates[l].peaks;
        if (peaks.size() <= caseIndex)
          peaks.resize(caseIndex + 1);
        // Two sections of one laminate (never: one a layup) would merge.
        peaks[caseIndex] = cr.plies[s];
        if (s < cr.sandwich.size() && cr.sandwich[s]) {
          auto& sw = sbr.shell.laminates[l].sandwich;
          if (sw.size() <= caseIndex)
            sw.resize(caseIndex + 1);
          sw[caseIndex] = *cr.sandwich[s];
        }
      }
      ++caseIndex;
      FemResults r;
      r.displacement = onDisplay(
          [&](int n) { return glm::dvec3(cr.u[n][0], cr.u[n][1], cr.u[n][2]); },
          glm::dvec3(0.0));
      // A fill's node (#a-fill-in-the-same-body) reads its solid stress
      // at both surfaces.
      const auto stressOn = [&](const std::vector<Stress>& s) {
        std::vector<Stress> out(nd);
        for (size_t k = 0; k < nd; ++k) {
          const auto [a, b] = job.displayOf[k];
          const Stress& sa = mod.IsSolidNode(a)
                                 ? cr.solidStress[a - mod.solid.firstNode]
                                 : s[a];
          const Stress& sb = mod.IsSolidNode(b)
                                 ? cr.solidStress[b - mod.solid.firstNode]
                                 : s[b];
          for (int q = 0; q < 6; ++q)
            out[k][q] = 0.5 * (sa[q] + sb[q]);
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
        if (yield > 0.0 && r.vonMises[k] > 0.0 &&
            !layered[job.displayOf[k].first])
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
      // The least of the nodes' (a laminate's have none).
      for (size_t k = 0; k < nd; ++k)
        if (r.nodeFactorOfSafety[k] < kUnboundedFactor &&
            (r.factorOfSafety <= 0.0 ||
             r.nodeFactorOfSafety[k] < r.factorOfSafety)) {
          r.factorOfSafety = r.nodeFactorOfSafety[k];
          r.fosAt = jb.mesh.nodes[k];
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
          rr.momentNmm += glm::cross(mod.nodes[n], f) + mo;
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
  if (in.solver == Solver::Calculix && options.calculix)
    rt.solver = options.calculix->ccx.Name();
  else if (rt.solver.empty() || rt.solver == kDirectSolverName)
    rt.solver = shell::kShellSolverName;
  LOG_INFO("fem shell solve: {} elements, {} DOF, factor {} non-zeros "
           "({:.2f} GB), assembled in {:.2f} s, factored in {:.2f} s",
           job.model.tris.size(), stats.dofs, stats.factorNonZeros,
           stats.factorBytes / 1e9, stats.assembleSeconds, stats.factorSeconds);
  return true;
}

} // namespace

bool SolveShellBody(const StudyJobInput& in, StudyJobBody& jb,
                    StudyBodyResult& sbr, StudyRuntime& rt,
                    const SolveOptions& options, std::string* error) {
  return SolveShellWith(in, jb, sbr, rt, options, error, nullptr, nullptr,
                        nullptr, nullptr);
}

bool SolveTiedShell(const StudyJobInput& in, StudyJobBody& jb,
                    const std::vector<StudyJobBody*>& solids,
                    StudyBodyResult& sbr,
                    std::vector<StudyBodyResult>& solidResults,
                    StudyRuntime& rt, const SolveOptions& options,
                    std::string* error) {
#ifndef HAVE_FEM_SOLVER
  (void)in, (void)jb, (void)solids, (void)sbr, (void)solidResults, (void)rt,
      (void)options;
  return Refuse(error, "built without Eigen: no solve");
#else
  const ShellJob& job = *jb.shell;
  const std::string who = "body '" + jb.bodyName + "': ";
  if (in.type != AnalysisType::Static && in.type != AnalysisType::Modal)
    return Refuse(error, who + "a shell tied to a solid is solved static or "
                               "modal");
  const bool modal = in.type == AnalysisType::Modal;
  shell::Model m = job.model;
  std::vector<shell::Hold> holds = job.holds;
  std::vector<shell::Case> cases = job.cases;
  const int shellNodes = static_cast<int>(m.nodes.size());
  m.solid.firstNode = shellNodes;
  // Each shell node's master (a node split at a junction, or tied across
  // a filled edge, carries no DOF of its own).
  std::vector<int> shellMaster(shellNodes);
  std::iota(shellMaster.begin(), shellMaster.end(), 0);
  for (const shell::Tie& t : m.ties)
    shellMaster[t.slave] = t.master;
  double meanWall = 0.0;
  for (const auto& [f, t] : job.report.faceThickness)
    meanWall = std::max(meanWall, t);
  const double tol = 0.02 * meanWall + 1e-4;
  // The shell's nodes by cell, for the nearest one to each solid node.
  double cellMm = meanWall;
  {
    double sum = 0.0;
    for (const auto& t : m.tris)
      sum += glm::length(m.nodes[t[1]] - m.nodes[t[0]]);
    if (!m.tris.empty())
      cellMm = std::max(cellMm, sum / m.tris.size());
  }
  std::map<std::array<long long, 3>, std::vector<int>> grid;
  const auto cellOf = [&](const glm::dvec3& p) {
    return std::array<long long, 3>{(long long)std::floor(p.x / cellMm),
                                    (long long)std::floor(p.y / cellMm),
                                    (long long)std::floor(p.z / cellMm)};
  };
  for (int q = 0; q < shellNodes; ++q)
    grid[cellOf(m.nodes[q])].push_back(q);
  const auto nearestShellNode = [&](const glm::dvec3& p) {
    const auto c = cellOf(p);
    int best = -1;
    double bd = 0.0;
    // Rings out until the next ring lies beyond the best found.
    for (long long ring = 0; ring < 64; ++ring) {
      if (best >= 0 && (ring - 1) * cellMm > bd)
        break;
      for (long long dx = -ring; dx <= ring; ++dx)
        for (long long dy = -ring; dy <= ring; ++dy)
          for (long long dz = -ring; dz <= ring; ++dz) {
            if (std::max({std::abs(dx), std::abs(dy), std::abs(dz)}) != ring)
              continue;
            const auto it = grid.find({c[0] + dx, c[1] + dy, c[2] + dz});
            if (it == grid.end())
              continue;
            for (const int q : it->second) {
              const double d = glm::length(m.nodes[q] - p);
              if (best < 0 || d < bd) {
                best = q;
                bd = d;
              }
            }
          }
    }
    if (best < 0)
      for (int q = 0; q < shellNodes; ++q) {
        const double d = glm::length(m.nodes[q] - p);
        if (best < 0 || d < bd) {
          best = q;
          bd = d;
        }
      }
    return best;
  };
  // The body's own fill first (#a-fill-in-the-same-body: the drawn mesh
  // numbers its nodes from the shell's last), tied where it touches the
  // walls' slabs; then each tied body, where it touches the shell body.
  struct Tied {
    StudyJobBody* body;
    const TopoDS_Shape* touch;
    bool fill;
  };
  std::vector<Tied> list;
  if (job.fill)
    list.push_back({job.fill.get(), &job.fillTouch, true});
  for (StudyJobBody* sp : solids)
    list.push_back({sp, &job.shape, false});
  std::vector<int> offsets, tiedCount;
  int fillTied = 0;
  for (const Tied& entry : list) {
    StudyJobBody& s = *entry.body;
    Bnd_Box box;
    BRepBndLib::Add(*entry.touch, box);
    box.Enlarge(tol);
    const std::string sw = entry.fill ? "body '" + jb.bodyName + "''s fill: "
                                      : "body '" + s.bodyName + "' (tied to '" +
                                            jb.bodyName + "'): ";
    if (!s.pins.empty() || !s.contacts.empty() || !s.stabilized.empty() ||
        !s.rigidPartners.empty())
      return Refuse(error, sw + "a tied solid takes fixed and held supports, "
                                "forces, pressures and gravity; a pin or a "
                                "contact on it is not built");
    const int offset = static_cast<int>(m.nodes.size());
    offsets.push_back(offset);
    const int matBase = static_cast<int>(m.solid.materials.size());
    const std::vector<Material> mats =
        s.materials.empty() ? std::vector<Material>{s.mat} : s.materials;
    m.solid.materials.insert(m.solid.materials.end(), mats.begin(), mats.end());
    for (const glm::dvec3& p : s.mesh.nodes) {
      m.nodes.push_back(p);
      m.normals.push_back(glm::dvec3(0, 0, 1));
    }
    for (size_t t = 0; t < s.mesh.tets.size(); ++t) {
      std::array<int, 10> q = s.mesh.tets[t];
      for (int& v : q)
        v += offset;
      m.solid.tets.push_back(q);
      const int dom = s.mesh.tetDomain.empty() ? 0 : s.mesh.tetDomain[t];
      m.solid.tetMaterial.push_back(matBase +
                                    std::clamp(dom, 0, int(mats.size()) - 1));
    }
    std::vector<char> held(s.mesh.nodes.size(), 0);
    for (const int n : s.fixedNodes) {
      shell::Hold h;
      h.node = n + offset;
      h.dof = {true, true, true, false, false, false};
      holds.push_back(h);
      held[n] = 1;
    }
    for (const HeldNode& hn : s.held) {
      shell::Hold h;
      h.node = hn.node + offset;
      for (int k = 0; k < 3; ++k) {
        if (!hn.held[k])
          continue;
        int axis = -1;
        for (int a = 0; a < 3; ++a)
          if (std::abs(std::abs(hn.frame[k][a]) - 1.0) < 1e-9)
            axis = a;
        if (axis < 0 || hn.value[k] != 0.0)
          return Refuse(error, sw + "a held support along a world axis is "
                                    "built on a tied solid; one in a frame "
                                    "of its own, or prescribing a motion, "
                                    "is not");
        h.dof[axis] = true;
      }
      holds.push_back(h);
      held[hn.node] = 1;
    }
    // Its face loads, each case's, as nodal forces.
    for (size_t k = 0; k < cases.size(); ++k) {
      const std::vector<FaceLoad>& loads = s.caseLoads.empty() ? s.faceLoads
                                           : k < s.caseLoads.size()
                                               ? s.caseLoads[k]
                                               : s.faceLoads;
      if (loads.empty())
        continue;
      const size_t n3 = 3 * s.mesh.nodes.size();
      std::vector<int> dofMap(n3);
      std::iota(dofMap.begin(), dofMap.end(), 0);
      Eigen::VectorXd F = Eigen::VectorXd::Zero(static_cast<int>(n3));
      std::string err;
      if (!internal::AssembleFaceLoads(s.mesh, loads, dofMap, F, &err))
        return Refuse(error, sw + err);
      for (size_t i = 0; i < s.mesh.nodes.size(); ++i) {
        const glm::dvec3 f(F(3 * i), F(3 * i + 1), F(3 * i + 2));
        if (f != glm::dvec3(0.0))
          cases[k].nodal.push_back(
              {int(i) + offset, {f.x, f.y, f.z, 0.0, 0.0, 0.0}});
      }
    }
    // The tie: every surface node touching the shell body, carried by the
    // nearest shell node (its master) as a rigid link.
    // The fill's: the nodes of the faces the cut made, against the walls'
    // slabs (a face of the body that only touches a slab, where a slab runs
    // past its wall's far side, is not tied).
    std::set<int> surface;
    for (const FemMesh::BoundaryTri& bt : s.mesh.boundary) {
      if (entry.fill &&
          (bt.faceIndex < 0 || bt.faceIndex >= int(job.fillFaceOf.size()) ||
           job.fillFaceOf[bt.faceIndex] >= 0))
        continue;
      for (const int v : bt.nodes)
        surface.insert(v);
    }
    int count = 0;
    for (const int v : surface) {
      if (held[v])
        continue;
      const glm::dvec3& p = s.mesh.nodes[v];
      if (!entry.fill &&
          (box.IsOut(gp_Pnt(p.x, p.y, p.z)) || Distance(p, *entry.touch) > tol))
        continue;
      const int best = nearestShellNode(p);
      if (best < 0)
        continue;
      m.ties.push_back({v + offset, shellMaster[best]});
      ++count;
    }
    if (count == 0)
      return Refuse(
          error,
          sw + (entry.fill ? "none of its surface touches the walls (within " +
                                 Mm(tol) + "), so nothing ties it to them"
                           : "none of its surface touches '" + jb.bodyName +
                                 "' (within " + Mm(tol) +
                                 "), so nothing ties them; a tie bonds "
                                 "bodies where they touch"));
    if (entry.fill) {
      fillTied = count;
      offsets.erase(offsets.end() - 1);
      LOG_INFO("fem shell: '{}''s fill tied to its walls at {} nodes",
               jb.bodyName, count);
      continue;
    }
    tiedCount.push_back(count);
    LOG_INFO("fem shell: '{}' tied to '{}' at {} of its surface nodes",
             s.bodyName, jb.bodyName, count);
  }
  std::vector<shell::CaseResult> all;
  std::vector<shell::Mode> modes;
  if (!SolveShellWith(in, jb, sbr, rt, options, error, &m, &holds, &cases, &all,
                      &modes))
    return false;
  sbr.shell.fillTiedNodes = fillTied;
  if (modal) {
    // Each solid's mode shapes from its nodes in the model (the shell's are
    // drawn by SolveShellWith); the frequencies are the system's.
    solidResults.clear();
    for (size_t si = 0; si < solids.size(); ++si) {
      StudyJobBody& s = *solids[si];
      const int offset = offsets[si];
      sbr.tied.push_back({s.bodyName, tiedCount[si]});
      StudyBodyResult r;
      r.bodyIndex = s.bodyIndex;
      r.bodyName = s.bodyName;
      r.tied.push_back({jb.bodyName, tiedCount[si]});
      for (const shell::Mode& md : modes) {
        FemResults::ModeShape ms;
        ms.frequencyHz = md.frequencyHz;
        ms.effectiveMassKg = md.effectiveMassKg;
        ms.displacement.resize(s.mesh.nodes.size());
        for (size_t i = 0; i < s.mesh.nodes.size(); ++i) {
          const auto& u = md.shape[offset + int(i)];
          ms.displacement[i] = glm::dvec3(u[0], u[1], u[2]);
        }
        r.results.modes.push_back(std::move(ms));
      }
      r.results.modalMassKg = sbr.results.modalMassKg;
      r.mesh = std::move(s.mesh);
      solidResults.push_back(std::move(r));
    }
    return true;
  }
  // Each solid's fields from its nodes in the model.
  solidResults.clear();
  for (size_t si = 0; si < solids.size(); ++si) {
    StudyJobBody& s = *solids[si];
    const int offset = offsets[si];
    sbr.tied.push_back({s.bodyName, tiedCount[si]});
    StudyBodyResult r;
    r.bodyIndex = s.bodyIndex;
    r.bodyName = s.bodyName;
    r.tied.push_back({jb.bodyName, tiedCount[si]});
    std::vector<FemResults> results;
    const double yield = s.mat.yieldMPa;
    for (const shell::CaseResult& cr : all) {
      FemResults f;
      const size_t n = s.mesh.nodes.size();
      f.displacement.resize(n);
      f.stress.resize(n);
      f.vonMises.resize(n);
      f.nodeFactorOfSafety.assign(n, kUnboundedFactor);
      for (size_t i = 0; i < n; ++i) {
        const int g = offset + int(i);
        f.displacement[i] = {cr.u[g][0], cr.u[g][1], cr.u[g][2]};
        f.stress[i] = cr.solidStress[g - shellNodes];
        f.vonMises[i] = shell::VonMises(f.stress[i]);
        if (yield > 0.0 && f.vonMises[i] > 0.0)
          f.nodeFactorOfSafety[i] = yield / f.vonMises[i];
        if (f.vonMises[i] > f.maxVonMises) {
          f.maxVonMises = f.vonMises[i];
          f.maxVmNode = int(i);
          f.maxVmAt = s.mesh.nodes[i];
        }
        const double u = glm::length(f.displacement[i]);
        if (u > f.maxDisplacement) {
          f.maxDisplacement = u;
          f.maxDispNode = int(i);
          f.maxDispAt = s.mesh.nodes[i];
        }
      }
      if (yield > 0.0 && f.maxVonMises > 0.0) {
        f.factorOfSafety = yield / f.maxVonMises;
        f.fosAt = f.maxVmAt;
      }
      for (const SupportFacets& sf : s.supports) {
        FemResults::SupportReaction rr;
        rr.support = sf.id;
        rr.type = sf.type;
        std::set<int> once;
        for (const int t : sf.tris)
          for (const int v : s.mesh.boundary[t].nodes)
            once.insert(v);
        for (const int v : once) {
          const glm::dvec3 fv(cr.reaction[offset + v][0],
                              cr.reaction[offset + v][1],
                              cr.reaction[offset + v][2]);
          rr.forceN += fv;
          rr.momentNmm += glm::cross(s.mesh.nodes[v], fv);
        }
        f.reactions.push_back(rr);
      }
      if (f.maxVonMises > rt.maxVonMises) {
        rt.maxVonMises = f.maxVonMises;
        rt.maxVmAt = f.maxVmAt;
        rt.maxVmBody = s.bodyName;
      }
      if (f.maxDisplacement > rt.maxDisplacement) {
        rt.maxDisplacement = f.maxDisplacement;
        rt.maxDispAt = f.maxDispAt;
        rt.maxDispBody = s.bodyName;
      }
      results.push_back(std::move(f));
    }
    r.results = results.front();
    if (!in.caseNames.empty())
      r.cases = std::move(results);
    r.mesh = std::move(s.mesh);
    solidResults.push_back(std::move(r));
  }
  return true;
#endif
}

bool LaidUpMasses(const Document& part, const SimGeometry& geometry,
                  const std::vector<double>& densityKgM3,
                  std::vector<LaidUpMass>& out, std::string* error) {
  out.clear();
  if (geometry.shells.empty())
    return true;
  std::vector<ResolvedShell> shells;
  if (!ResolveShells(part, geometry, shells, error))
    return false;
  const std::vector<::Body>& bodies = part.GetBodies();
  for (const ResolvedShell& rs : shells) {
    const ShellPlan& plan = rs.plan;
    if (plan.layups.empty())
      continue;
    const ::Body& body = bodies[rs.bodyIndex];
    if (body.massOverride.massG)
      continue; // a stated mass is the body's mass
    const double rho = rs.bodyIndex < static_cast<int>(densityKgM3.size())
                           ? densityKgM3[rs.bodyIndex]
                           : 0.0;
    const std::vector<TopoDS_Face> all = FacesOf(body.shape.GetShape());
    LaidUpMass m;
    m.bodyIndex = rs.bodyIndex;
    bool known = true;
    for (size_t i = 0; i < plan.faces.size(); ++i) {
      const double a = AreaOf(all[plan.faces[i]]); // mm^2
      const int l = i < plan.faceLayup.size() ? plan.faceLayup[i] : -1;
      if (l >= 0) {
        double kgPerM2 = 0.0;
        for (const PlySpec& p : plan.layups[l].plies)
          for (const PlyMaterialSpec& pm : plan.layups[l].materials)
            if (pm.name == p.material)
              kgPerM2 += pm.densityKgM3 * p.thicknessMm * 1e-3;
        m.massG += kgPerM2 * a * 1e-3; // kg/m^2 x mm^2 = 1e-3 g
        m.laminateAreaMm2 += a;
      } else if (rho > 0.0) {
        m.massG += rho * a * plan.thickness[i] * 1e-6; // kg/m^3 x mm^3
      } else {
        known = false;
      }
    }
    const double rest =
        std::max(0.0, plan.bodyVolumeMm3 - plan.modelledVolumeMm3);
    if (rest > 1e-6 * plan.bodyVolumeMm3) {
      if (rho > 0.0)
        m.massG += rho * rest * 1e-6;
      else
        known = false;
    }
    if (known)
      out.push_back(m);
  }
  return true;
}

} // namespace fem
