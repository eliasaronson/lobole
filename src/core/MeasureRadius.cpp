// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/MeasureRadius.h"

#include "core/Angles.h"
#include "core/Feature.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Curve2d.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepLProp_SLProps.hxx>
#include <BRepOffset_Analyse.hxx>
#include <BRepOffset_Interval.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Pnt2d.hxx>

#include <cmath>
#include <limits>

namespace Measure {

namespace {

// Samples a side of a face's UV box, and along an edge.
constexpr int kFaceGrid = 9;
constexpr int kEdgeSamples = 9;
// Two faces within this of tangent meet smoothly: no sharp edge.
constexpr double kTangentDeg = 1.0;

glm::dvec3 V(const gp_Vec& v) { return {v.X(), v.Y(), v.Z()}; }
glm::dvec3 V(const gp_Dir& v) { return {v.X(), v.Y(), v.Z()}; }
glm::dvec3 P(const gp_Pnt& p) { return {p.X(), p.Y(), p.Z()}; }

// The outward normal of `face` at (u, v), and the most convex principal
// curvature there (negative: the surface turns away from that normal, the
// way a box's rounded edge does). nullopt where the surface has no normal.
struct Bend {
  glm::dvec3 point, normal;
  double convex = 0.0; // 1/mm, > 0 convex
};

std::optional<Bend> BendAt(const BRepAdaptor_Surface& surf,
                           const TopoDS_Face& face, double u, double v) {
  BRepLProp_SLProps props(surf, u, v, 2, 1e-9);
  if (!props.IsNormalDefined())
    return std::nullopt;
  const double sign = face.Orientation() == TopAbs_REVERSED ? -1.0 : 1.0;
  Bend b;
  b.point = P(props.Value());
  b.normal = sign * V(props.Normal());
  if (props.IsCurvatureDefined()) {
    // OCC's curvatures are signed against D1U x D1V: negative where the
    // surface bends away from it. Against the OUTWARD normal, the more
    // negative of the two is the convex turn.
    const double k =
        std::min(sign * props.MinCurvature(), sign * props.MaxCurvature());
    b.convex = -k;
  }
  return b;
}

bool Filtered(const RadiusQuery& q) {
  return q.facing.has_value() || q.awayFrom.has_value();
}

// The way the surface at `at` is asked to face: `facing`, or away from the
// point or the axis. Zero where that has no direction (on the point or the
// axis), which nothing faces.
glm::dvec3 WantedAt(const glm::dvec3& at, const RadiusQuery& q) {
  if (q.facing)
    return *q.facing;
  glm::dvec3 d = at - *q.awayFrom;
  if (q.awayAxis)
    d -= glm::dot(d, *q.awayAxis) * *q.awayAxis;
  const double len = glm::length(d);
  return len > 1e-9 ? d / len : glm::dvec3(0.0);
}

bool Faces(const glm::dvec3& normal, const glm::dvec3& at,
           const RadiusQuery& q) {
  if (!Filtered(q))
    return true;
  const double len = glm::length(normal);
  const glm::dvec3 want = WantedAt(at, q);
  if (len < 1e-12 || glm::length(want) < 0.5)
    return false;
  const double c = std::clamp(glm::dot(normal / len, want), -1.0, 1.0);
  return angles::ToDegrees(std::acos(c)) <= q.withinDeg + 1e-9;
}

// Under a fastener in every placement of the part (RadiusQuery::covers).
// A tenth of a millimetre off the bearing plane and past the radius: a
// rim's samples sit on the face the head bears on, to the kernel's
// tolerance, and a head is never drawn a hair off its seat.
bool Covered(const glm::dvec3& at, const RadiusQuery& q) {
  if (q.covers.empty())
    return false;
  constexpr double kTol = 0.1;
  for (const std::vector<RadiusCover>& placement : q.covers) {
    bool under = false;
    for (const RadiusCover& c : placement) {
      const glm::dvec3 d = at - c.centre;
      const double up = glm::dot(d, c.outward);
      if (up < c.from - kTol || up > c.to + kTol)
        continue;
      if (glm::length(d - up * c.outward) <= c.radius + kTol) {
        under = true;
        break;
      }
    }
    if (!under)
      return false;
  }
  return true;
}

struct Best {
  RadiusReport r;
  void Offer(double radius, bool sharp, const glm::dvec3& at,
             const glm::dvec3& normal, const Body& body, int face, int edge) {
    if (r.found && radius >= r.radiusMm)
      return;
    r.found = true;
    r.radiusMm = radius;
    r.sharp = sharp;
    r.at = at;
    r.normal = normal;
    r.body = body.name;
    r.faceIndex = face;
    r.edgeIndex = edge;
    r.element = {};
    const std::string* name = face >= 0 ? body.elementMap.NameOf(face)
                                        : body.elementMap.EdgeNameOf(edge);
    if (name != nullptr && body.createdBy != 0)
      r.element = ElementRef{body.createdBy, *name};
  }
};

void FacesOf(const Body& body, const TopoDS_Shape& shape, const RadiusQuery& q,
             Best& best) {
  int index = 0;
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next(), index++) {
    const TopoDS_Face face = TopoDS::Face(ex.Current());
    best.r.faces++;
    BRepAdaptor_Surface surf(face, true);
    const GeomAbs_SurfaceType t = surf.GetType();
    if (t == GeomAbs_Plane)
      continue; // no curvature anywhere
    double u0 = 0, u1 = 0, v0 = 0, v1 = 0;
    BRepTools::UVBounds(face, u0, u1, v0, v1);
    BRepClass_FaceClassifier inside;
    const double tol = BRep_Tool::Tolerance(face);
    const auto in = [&](double u, double v) {
      if (u < u0 || u > u1 || v < v0 || v > v1)
        return false;
      inside.Perform(face, gp_Pnt2d(u, v), tol);
      return inside.State() == TopAbs_IN || inside.State() == TopAbs_ON;
    };
    const auto offer = [&](double u, double v) {
      const auto b = BendAt(surf, face, u, v);
      if (!b || b->convex <= 1e-9 || !Faces(b->normal, b->point, q) ||
          Covered(b->point, q))
        return;
      best.Offer(1.0 / b->convex, false, b->point, b->normal, body, index, -1);
    };
    // The grid sample whose normal leans least from `facing`, to start the
    // search below from.
    double bestDot = -2.0, bu = 0.0, bv = 0.0;
    for (int i = 0; i < kFaceGrid; i++)
      for (int j = 0; j < kFaceGrid; j++) {
        const double u = u0 + (i + 0.5) / kFaceGrid * (u1 - u0);
        const double v = v0 + (j + 0.5) / kFaceGrid * (v1 - v0);
        if (!in(u, v))
          continue;
        offer(u, v);
        if (Filtered(q))
          if (const auto b = BendAt(surf, face, u, v)) {
            const double d =
                glm::dot(glm::normalize(b->normal), WantedAt(b->point, q));
            if (d > bestDot) {
              bestDot = d;
              bu = u;
              bv = v;
            }
          }
      }
    // A grid is coarser than a narrow cone: a pin's side faces +X only
    // along one line, between two columns. So from the best sample, walk to
    // where the normal leans least (a pattern search, its steps halving),
    // and read the curvature there too.
    if (Filtered(q) && bestDot > -2.0) {
      double du = 0.5 * (u1 - u0) / kFaceGrid, dv = 0.5 * (v1 - v0) / kFaceGrid;
      for (int it = 0; it < 60 && (du > 1e-9 || dv > 1e-9); it++) {
        bool moved = false;
        for (const auto [su, sv] : {std::pair{du, 0.0}, std::pair{-du, 0.0},
                                    std::pair{0.0, dv}, std::pair{0.0, -dv}}) {
          const double u = bu + su, v = bv + sv;
          if ((su == 0.0 && sv == 0.0) || !in(u, v))
            continue;
          const auto b = BendAt(surf, face, u, v);
          if (!b)
            continue;
          const double d =
              glm::dot(glm::normalize(b->normal), WantedAt(b->point, q));
          if (d > bestDot + 1e-15) {
            bestDot = d;
            bu = u;
            bv = v;
            moved = true;
          }
        }
        if (!moved) {
          du *= 0.5;
          dv *= 0.5;
        }
      }
      offer(bu, bv);
    }
  }
}

// The outward normal of `face` at the point of `edge` at parameter t.
std::optional<glm::dvec3> NormalOnEdge(const TopoDS_Edge& edge,
                                       const TopoDS_Face& face, double t) {
  BRepAdaptor_Curve2d c2(edge, face);
  const gp_Pnt2d uv = c2.Value(t);
  BRepAdaptor_Surface surf(face, false);
  BRepLProp_SLProps props(surf, uv.X(), uv.Y(), 1, 1e-9);
  if (!props.IsNormalDefined())
    return std::nullopt;
  const double sign = face.Orientation() == TopAbs_REVERSED ? -1.0 : 1.0;
  return sign * V(props.Normal());
}

void EdgesOf(const Body& body, const TopoDS_Shape& shape, const RadiusQuery& q,
             Best& best) {
  BRepOffset_Analyse analyse(shape, angles::ToRadians(kTangentDeg));
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(shape, TopAbs_EDGE, edges);
  TopTools_IndexedDataMapOfShapeListOfShape faces;
  TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, faces);
  for (int i = 1; i <= edges.Extent(); i++) {
    const TopoDS_Edge edge = TopoDS::Edge(edges(i));
    best.r.edges++;
    if (BRep_Tool::Degenerated(edge) || !faces.Contains(edge))
      continue;
    const TopTools_ListOfShape& adj = faces.FindFromKey(edge);
    if (adj.Extent() != 2)
      continue;
    bool convex = false;
    for (const BRepOffset_Interval& it : analyse.Type(edge))
      convex = convex || it.Type() == ChFiDS_Convex;
    if (!convex)
      continue;
    const TopoDS_Face f1 = TopoDS::Face(adj.First());
    const TopoDS_Face f2 = TopoDS::Face(adj.Last());
    if (f1.IsSame(f2))
      continue; // a seam
    BRepAdaptor_Curve curve(edge);
    const double t0 = curve.FirstParameter(), t1 = curve.LastParameter();
    bool covered = false;
    for (int k = 0; k < kEdgeSamples; k++) {
      const double t = t0 + (k + 0.5) / kEdgeSamples * (t1 - t0);
      const auto n1 = NormalOnEdge(edge, f1, t), n2 = NormalOnEdge(edge, f2, t);
      if (!n1 || !n2)
        continue;
      const glm::dvec3 sum = *n1 + *n2;
      if (glm::length(sum) < 1e-9)
        continue; // a knife edge: no mean direction
      const glm::dvec3 n = glm::normalize(sum);
      if (!Faces(n, P(curve.Value(t)), q))
        continue;
      if (Covered(P(curve.Value(t)), q)) {
        covered = true;
        continue;
      }
      best.Offer(0.0, true, P(curve.Value(t)), n, body, -1, i - 1);
      break;
    }
    if (covered)
      best.r.coveredEdges++;
  }
}

} // namespace

std::expected<RadiusReport, std::string>
MinConvexRadius(const std::vector<Body>& bodies, const RadiusQuery& query) {
  Best best;
  try {
    for (const Body& body : bodies) {
      if (body.reference)
        continue;
      const TopoDS_Shape& shape = body.shape.GetShape();
      if (shape.IsNull())
        continue;
      FacesOf(body, shape, query, best);
      EdgesOf(body, shape, query, best);
    }
  } catch (const Standard_Failure& e) {
    return std::unexpected(
        std::string("the kernel failed reading the "
                    "surface: ") +
        (e.GetMessageString() ? e.GetMessageString() : "OpenCASCADE failure"));
  }
  if (best.r.faces == 0)
    return std::unexpected(
        std::string("no B-Rep face to measure (no body, only reference "
                    "bodies, or mesh bodies)"));
  return best.r;
}

} // namespace Measure
