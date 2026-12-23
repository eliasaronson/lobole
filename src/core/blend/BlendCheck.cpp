// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/blend/BlendCheck.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <GeomLProp_SLProps.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_Surface.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Vertex.hxx>
#include <gp_Circ.hxx>
#include <gp_Cone.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Lin.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Sphere.hxx>
#include <gp_Torus.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <memory>

namespace blend {

const char* VerdictName(Verdict v) {
  switch (v) {
  case Verdict::Exact:
    return "exact";
  case Verdict::Off:
    return "off";
  case Verdict::NotChecked:
    return "not_checked";
  }
  return "?";
}

namespace {

// How many samples across a face each way.
constexpr int kGrid = 9;

// A face's underlying surface, unbounded where its kind is, and how far a
// point is from it.
class Surface {
public:
  explicit Surface(const TopoDS_Face& face) : m_adaptor(face, false) {
    TopLoc_Location loc;
    Handle(Geom_Surface) s = BRep_Tool::Surface(face, loc);
    m_handle = s;
    m_loc = loc;
    while (const auto trimmed =
               Handle(Geom_RectangularTrimmedSurface)::DownCast(s))
      s = trimmed->BasisSurface();
    m_surface = loc.IsIdentity() ? s
                                 : Handle(Geom_Surface)::DownCast(
                                       s->Transformed(loc.Transformation()));
  }

  [[nodiscard]] GeomAbs_SurfaceType Type() const { return m_adaptor.GetType(); }
  [[nodiscard]] const BRepAdaptor_Surface& Adaptor() const { return m_adaptor; }
  [[nodiscard]] const Handle(Geom_Surface) & Geometry() const {
    return m_surface;
  }

  [[nodiscard]] bool Elementary() const {
    switch (Type()) {
    case GeomAbs_Plane:
    case GeomAbs_Cylinder:
    case GeomAbs_Cone:
    case GeomAbs_Sphere:
    case GeomAbs_Torus:
      return true;
    default:
      return false;
    }
  }

  // The distance of `p` from the surface, or none where no point of it is
  // nearest square on (past the end of a spline).
  [[nodiscard]] std::optional<double> Distance(const gp_Pnt& p) const {
    switch (Type()) {
    case GeomAbs_Plane:
      return m_adaptor.Plane().Distance(p);
    case GeomAbs_Cylinder: {
      const gp_Cylinder c = m_adaptor.Cylinder();
      return std::abs(gp_Lin(c.Axis()).Distance(p) - c.Radius());
    }
    case GeomAbs_Cone: {
      // In the half plane through the axis and `p`: the two rulings there,
      // each a line through the apex.
      const gp_Cone c = m_adaptor.Cone();
      const gp_Pnt apex = c.Apex();
      const double rho = gp_Lin(c.Axis()).Distance(p);
      const double z = gp_Vec(apex, p).Dot(gp_Vec(c.Axis().Direction()));
      const double a = c.SemiAngle();
      return std::min(std::abs(rho * std::cos(a) - z * std::sin(a)),
                      std::abs(rho * std::cos(a) + z * std::sin(a)));
    }
    case GeomAbs_Sphere: {
      const gp_Sphere s = m_adaptor.Sphere();
      return std::abs(s.Location().Distance(p) - s.Radius());
    }
    case GeomAbs_Torus: {
      const gp_Torus t = m_adaptor.Torus();
      const double rho = gp_Lin(t.Axis()).Distance(p);
      const double z =
          gp_Vec(t.Location(), p).Dot(gp_Vec(t.Axis().Direction()));
      return std::abs(std::hypot(rho - t.MajorRadius(), z) - t.MinorRadius());
    }
    default:
      break;
    }
    if (!m_project) {
      m_project = std::make_unique<GeomAPI_ProjectPointOnSurf>();
      double &u0 = m_u0, &u1 = m_u1, &v0 = m_v0, &v1 = m_v1;
      m_surface->Bounds(u0, u1, v0, v1);
      // An extrusion's or a revolution's bounds may be infinite: the
      // face's own, five times over, which is more than any blend reaches.
      const auto within = [](double& a, double& b, double lo, double hi) {
        const double pad = 5.0 * (hi - lo);
        a = std::max(a, lo - pad);
        b = std::min(b, hi + pad);
      };
      if (!(u1 - u0 < 1e50))
        within(u0, u1, m_adaptor.FirstUParameter(), m_adaptor.LastUParameter());
      if (!(v1 - v0 < 1e50))
        within(v0, v1, m_adaptor.FirstVParameter(), m_adaptor.LastVParameter());
      m_project->Init(m_surface, u0, u1, v0, v1);
    }
    m_project->Perform(p);
    if (!m_project->IsDone() || m_project->NbPoints() == 0)
      return std::nullopt;
    // The nearest square foot, unless a place of the surface is nearer than
    // it: then the nearest is on the surface's end, and the foot found is
    // another part of it. The places are a net, so only nearer by a
    // thousandth: at a true foot no place is nearer at all.
    double d = HUGE_VAL;
    for (int i = 1; i <= m_project->NbPoints(); i++) {
      // Only a foot `p` stands square over: on a bounded patch the search
      // also answers places on its ends.
      double u, v;
      m_project->Parameters(i, u, v);
      gp_Pnt q;
      gp_Vec du, dv;
      m_surface->D1(u, v, q, du, dv);
      const gp_Vec w(q, p);
      if (w.Magnitude() < d &&
          std::abs(w.Dot(du)) <= 1e-6 * w.Magnitude() * du.Magnitude() &&
          std::abs(w.Dot(dv)) <= 1e-6 * w.Magnitude() * dv.Magnitude())
        d = w.Magnitude();
    }
    if (d == HUGE_VAL || Net(p) < d * (1.0 - 1e-3))
      return std::nullopt;
    return d;
  }

  // The same surface as `other`: the same geometry object, or an elementary
  // one the size of the other in its place (a merge makes a new plane).
  // `samples` are points of `other`'s face.
  [[nodiscard]] bool SameAs(const Surface& other,
                            const std::vector<gp_Pnt>& samples) const {
    if (m_handle == other.m_handle && m_loc == other.m_loc)
      return true;
    if (Type() != other.Type() || !Elementary() || samples.empty())
      return false;
    for (const gp_Pnt& p : samples)
      if (const auto d = Distance(p); !d || *d > Precision::Confusion())
        return false;
    // Points on both, and of one size: a small patch of a cylinder lies
    // within the confusion of many others.
    switch (Type()) {
    case GeomAbs_Cylinder:
      return std::abs(m_adaptor.Cylinder().Radius() -
                      other.m_adaptor.Cylinder().Radius()) <
             Precision::Confusion();
    case GeomAbs_Sphere:
      return std::abs(m_adaptor.Sphere().Radius() -
                      other.m_adaptor.Sphere().Radius()) <
             Precision::Confusion();
    case GeomAbs_Torus:
      return std::abs(m_adaptor.Torus().MinorRadius() -
                      other.m_adaptor.Torus().MinorRadius()) <
             Precision::Confusion();
    default:
      return true;
    }
  }

private:
  // The least distance of `p` from a net of points over the surface, its
  // ends included.
  double Net(const gp_Pnt& p) const {
    constexpr int kN = 32;
    if (m_net.empty())
      for (int i = 0; i <= kN; i++)
        for (int j = 0; j <= kN; j++)
          m_net.push_back(m_surface->Value(m_u0 + (m_u1 - m_u0) * i / kN,
                                           m_v0 + (m_v1 - m_v0) * j / kN));
    double least = HUGE_VAL;
    for (const gp_Pnt& q : m_net)
      least = std::min(least, q.SquareDistance(p));
    return std::sqrt(least);
  }

  BRepAdaptor_Surface m_adaptor;
  Handle(Geom_Surface) m_handle, m_surface;
  TopLoc_Location m_loc;
  mutable std::unique_ptr<GeomAPI_ProjectPointOnSurf> m_project;
  mutable double m_u0 = 0, m_u1 = 0, m_v0 = 0, m_v1 = 0; // its range
  mutable std::vector<gp_Pnt> m_net;
};

// A point of a face: where, and the solid's outward normal and the
// parameters there.
struct Sample {
  gp_Pnt p;
  gp_Dir out;
  double u = 0.0, v = 0.0;
};

std::optional<Sample> SampleAt(const TopoDS_Face& face,
                               const BRepAdaptor_Surface& s, double u,
                               double v) {
  gp_Pnt p;
  gp_Vec du, dv;
  s.D1(u, v, p, du, dv);
  gp_Vec n = du.Crossed(dv);
  if (n.Magnitude() <= 1e-9 * du.Magnitude() * dv.Magnitude() ||
      n.Magnitude() < 1e-30)
    return std::nullopt; // a pole
  if (face.Orientation() == TopAbs_REVERSED)
    n.Reverse();
  return Sample{p, gp_Dir(n), u, v};
}

// kGrid x kGrid points inside the face, and kGrid along each of its edges.
std::vector<Sample> SamplesOf(const TopoDS_Face& face,
                              const BRepAdaptor_Surface& s) {
  std::vector<Sample> out;
  double u0, u1, v0, v1;
  BRepTools::UVBounds(face, u0, u1, v0, v1);
  BRepClass_FaceClassifier inside;
  for (int i = 0; i < kGrid; i++)
    for (int j = 0; j < kGrid; j++) {
      const double u = u0 + (u1 - u0) * (i + 0.5) / kGrid;
      const double v = v0 + (v1 - v0) * (j + 0.5) / kGrid;
      inside.Perform(face, gp_Pnt2d(u, v), Precision::PConfusion());
      if (inside.State() != TopAbs_IN)
        continue;
      if (const auto x = SampleAt(face, s, u, v))
        out.push_back(*x);
    }
  for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
    if (BRep_Tool::Degenerated(TopoDS::Edge(ex.Current())))
      continue; // a pole: the surface has no one normal there
    double a, b;
    const Handle(Geom2d_Curve) c =
        BRep_Tool::CurveOnSurface(TopoDS::Edge(ex.Current()), face, a, b);
    if (c.IsNull())
      continue;
    for (int i = 0; i < kGrid; i++) {
      const gp_Pnt2d uv = c->Value(a + (b - a) * (i + 0.5) / kGrid);
      if (const auto x = SampleAt(face, s, uv.X(), uv.Y()))
        out.push_back(*x);
    }
  }
  return out;
}

// One edge the blend runs along: its two faces and which side it is on.
struct Spine {
  int edge = -1;
  int a = -1, b = -1; // input face indices
  bool convex = true;
  // The ball is larger than a cylinder or sphere it would roll inside: no
  // ball touches both faces here.
  bool noBall = false;
};

// The angle between two directions as lines' normals, 0 to pi.
struct Deviation {
  double mm = 0.0;        // the most off r
  double curvature = 0.0; // the most |k r - 1|
  gp_Pnt at;
  int held = 0;    // samples measured
  int skipped = 0; // samples with no foot on a support
};

// The least-squares-free test of a face at its samples against one spine's
// two supports: the centre r along the normal is r from both.
Deviation AgainstSamples(const std::vector<Sample>& samples, const Surface& on,
                         const Surface& a, const Surface& b, bool convex,
                         double r, bool curvature) {
  Deviation d;
  for (const Sample& x : samples) {
    // Into the material at a convex edge, into the air at a concave one.
    const gp_Vec toCentre = gp_Vec(x.out) * (convex ? -r : r);
    const gp_Pnt c = x.p.Translated(toCentre);
    const auto da = a.Distance(c), db = b.Distance(c);
    if (!da || !db) {
      d.skipped++;
      continue;
    }
    d.held++;
    const double off = std::max(std::abs(*da - r), std::abs(*db - r));
    if (off > d.mm) {
      d.mm = off;
      d.at = x.p;
    }
    if (!curvature)
      continue;
    // The section circle lies in the plane of the centre and its two feet;
    // at p its tangent is square to p's normal in that plane. The two
    // supports' directions from c are their gradients there, by difference.
    const double h = 1e-4 * r;
    const auto gradient = [&](const Surface& s) -> std::optional<gp_Vec> {
      gp_Vec g;
      for (int k = 0; k < 3; k++) {
        gp_Vec e(k == 0 ? h : 0.0, k == 1 ? h : 0.0, k == 2 ? h : 0.0);
        const auto hi = s.Distance(c.Translated(e));
        const auto lo = s.Distance(c.Translated(-e));
        if (!hi || !lo)
          return std::nullopt;
        g.SetCoord(k + 1, *hi - *lo);
      }
      return g;
    };
    const auto ga = gradient(a), gb = gradient(b);
    if (!ga || !gb)
      continue;
    const gp_Vec along = ga->Crossed(*gb); // the spine's direction
    if (along.Magnitude() < 1e-6 * ga->Magnitude() * gb->Magnitude())
      continue; // the two feet opposite: the plane is not told
    const gp_Vec across = along.Crossed(gp_Vec(x.out));
    if (across.Magnitude() < 1e-12)
      continue;
    gp_Pnt p;
    gp_Vec du, dv, duu, dvv, duv;
    on.Adaptor().D2(x.u, x.v, p, du, dv, duu, dvv, duv);
    // `across` in the tangent plane's own coordinates, then II / I.
    const double E = du.Dot(du), F = du.Dot(dv), G = dv.Dot(dv);
    const double det = E * G - F * F;
    if (det <= 1e-18 * E * G)
      continue;
    const double pu = across.Dot(du), pv = across.Dot(dv);
    const double cu = (G * pu - F * pv) / det, cv = (E * pv - F * pu) / det;
    const gp_Vec n(x.out);
    const double second = cu * cu * duu.Dot(n) + 2.0 * cu * cv * duv.Dot(n) +
                          cv * cv * dvv.Dot(n);
    const double first = E * cu * cu + 2.0 * F * cu * cv + G * cv * cv;
    // Toward the centre is positive.
    const double k = (convex ? -1.0 : 1.0) * second / first;
    d.curvature = std::max(d.curvature, std::abs(k * r - 1.0));
  }
  return d;
}

// The centres of the ball an analytic face of radius `size` was rolled by:
// points of a cylinder's axis, a torus's centre circle, a sphere's centre.
struct Canal {
  double size = 0.0;
  std::vector<gp_Pnt> centres;
};
std::optional<Canal> CanalOf(const TopoDS_Face& face,
                             const BRepAdaptor_Surface& s) {
  double u0, u1, v0, v1;
  BRepTools::UVBounds(face, u0, u1, v0, v1);
  Canal c;
  constexpr int kPlaces = 9;
  switch (s.GetType()) {
  case GeomAbs_Cylinder: {
    const gp_Cylinder cy = s.Cylinder();
    c.size = cy.Radius();
    for (int i = 0; i < kPlaces; i++)
      c.centres.push_back(
          cy.Location().Translated(gp_Vec(cy.Axis().Direction()) *
                                   (v0 + (v1 - v0) * i / (kPlaces - 1))));
    return c;
  }
  case GeomAbs_Torus: {
    const gp_Torus t = s.Torus();
    c.size = t.MinorRadius();
    for (int i = 0; i < kPlaces; i++) {
      const double u = u0 + (u1 - u0) * i / (kPlaces - 1);
      c.centres.push_back(t.Location().Translated(
          gp_Vec(t.Position().XDirection()) * (t.MajorRadius() * std::cos(u)) +
          gp_Vec(t.Position().YDirection()) * (t.MajorRadius() * std::sin(u))));
    }
    return c;
  }
  case GeomAbs_Sphere:
    c.size = s.Sphere().Radius();
    c.centres = {s.Sphere().Location()};
    return c;
  default:
    return std::nullopt;
  }
}

std::string At(const gp_Pnt& p) {
  char buf[96];
  std::snprintf(buf, sizeof buf, " at (%.3f, %.3f, %.3f)", p.X(), p.Y(), p.Z());
  return buf;
}

std::string Num(double v) {
  char buf[32];
  std::snprintf(buf, sizeof buf, "%.3g", v);
  return buf;
}

// The largest angle between the two faces' outward normals along the edge
// they share, at kContactStations stations inside it.
double AngleAcross(const TopoDS_Edge& e, const TopoDS_Face& f,
                   const TopoDS_Face& g) {
  double fa, fb, ga, gb;
  const Handle(Geom2d_Curve) cf = BRep_Tool::CurveOnSurface(e, f, fa, fb);
  const Handle(Geom2d_Curve) cg = BRep_Tool::CurveOnSurface(e, g, ga, gb);
  if (cf.IsNull() || cg.IsNull())
    return 0.0;
  const BRepAdaptor_Surface sf(f, false), sg(g, false);
  double most = 0.0;
  for (int i = 0; i < kContactStations; i++) {
    const double w = (i + 0.5) / kContactStations;
    const gp_Pnt2d a = cf->Value(fa + (fb - fa) * w);
    const gp_Pnt2d b = cg->Value(ga + (gb - ga) * w);
    const auto x = SampleAt(f, sf, a.X(), a.Y());
    const auto y = SampleAt(g, sg, b.X(), b.Y());
    if (x && y)
      most = std::max(most, x->out.Angle(y->out));
  }
  return most;
}

// The spine of an input edge, or none: a face on one side only.
std::optional<Spine>
SpineOf(const TopTools_IndexedMapOfShape& edges,
        const TopTools_IndexedMapOfShape& faces,
        const TopTools_IndexedDataMapOfShapeListOfShape& edgeFaces, int index) {
  if (index < 0 || index >= edges.Extent())
    return std::nullopt;
  const TopoDS_Edge e = TopoDS::Edge(edges(index + 1));
  const int at = edgeFaces.FindIndex(e);
  if (at == 0 || BRep_Tool::Degenerated(e))
    return std::nullopt;
  std::vector<TopoDS_Face> two;
  for (const TopoDS_Shape& f : edgeFaces(at))
    if (two.empty() || !f.IsSame(two[0]))
      two.push_back(TopoDS::Face(f));
  if (two.size() != 2)
    return std::nullopt;
  // Convex where stepping into one face goes under the other: the edge in
  // that face's own orientation has the face on its left.
  BRepAdaptor_Curve c(e);
  gp_Pnt p;
  gp_Vec t;
  c.D1(0.5 * (c.FirstParameter() + c.LastParameter()), p, t);
  TopAbs_Orientation way = TopAbs_FORWARD;
  for (TopExp_Explorer ex(two[0], TopAbs_EDGE); ex.More(); ex.Next())
    if (ex.Current().IsSame(e))
      way = ex.Current().Orientation();
  if (way == TopAbs_REVERSED)
    t.Reverse();
  gp_Dir n[2];
  for (int k = 0; k < 2; k++) {
    double a, b;
    const Handle(Geom2d_Curve) uv = BRep_Tool::CurveOnSurface(e, two[k], a, b);
    if (uv.IsNull())
      return std::nullopt;
    const gp_Pnt2d q = uv->Value(0.5 * (a + b));
    const auto x =
        SampleAt(two[k], BRepAdaptor_Surface(two[k], false), q.X(), q.Y());
    if (!x)
      return std::nullopt;
    n[k] = x->out;
  }
  const gp_Vec into = gp_Vec(n[0]).Crossed(t);
  Spine s;
  s.edge = index;
  s.a = faces.FindIndex(two[0]) - 1;
  s.b = faces.FindIndex(two[1]) - 1;
  s.convex = into.Dot(gp_Vec(n[1])) < 0.0;
  return s;
}

CheckResult Judge(const TopoDS_Shape& input, const std::vector<int>& picked,
                  double r, const TopoDS_Shape& built) {
  CheckResult out;
  TopTools_IndexedMapOfShape inFaces, inEdges, faces;
  TopTools_IndexedDataMapOfShapeListOfShape inEdgeFaces, edgeFaces;
  TopExp::MapShapes(input, TopAbs_FACE, inFaces);
  TopExp::MapShapes(input, TopAbs_EDGE, inEdges);
  TopExp::MapShapesAndAncestors(input, TopAbs_EDGE, TopAbs_FACE, inEdgeFaces);
  TopExp::MapShapes(built, TopAbs_FACE, faces);
  TopExp::MapShapesAndAncestors(built, TopAbs_EDGE, TopAbs_FACE, edgeFaces);

  std::vector<Spine> spines;
  for (const int e : picked) {
    const auto s = SpineOf(inEdges, inFaces, inEdgeFaces, e);
    if (!s) {
      out.why = "edge " + std::to_string(e) + " has not two faces to roll on";
      return out;
    }
    spines.push_back(*s);
  }
  if (spines.empty()) {
    out.why = "no edges";
    return out;
  }

  // The vertices where a ball stops on more than two faces: two or more of
  // the blend's edges end there without running on into each other.
  std::vector<gp_Pnt> corners;
  double scale = r; // the coordinates' own size
  {
    TopTools_IndexedDataMapOfShapeListOfShape at;
    for (const Spine& s : spines) {
      const TopoDS_Shape& e = inEdges(s.edge + 1);
      TopoDS_Vertex v0, v1;
      TopExp::Vertices(TopoDS::Edge(e), v0, v1);
      for (const TopoDS_Vertex& v : {v0, v1}) {
        if (v.IsNull())
          continue;
        const gp_Pnt p = BRep_Tool::Pnt(v);
        for (const double x : {p.X(), p.Y(), p.Z()})
          scale = std::max(scale, std::abs(x));
        const int i = at.FindIndex(v);
        if (i == 0) {
          TopTools_ListOfShape one;
          one.Append(e);
          at.Add(v, one);
        } else if (!v0.IsSame(v1)) {
          at(i).Append(e);
        }
      }
    }
    for (int i = 1; i <= at.Extent(); i++) {
      if (at(i).Extent() < 2)
        continue;
      // Two edges in one line, their faces running on, are no corner.
      bool corner = at(i).Extent() > 2;
      if (!corner) {
        gp_Vec t[2];
        int k = 0;
        const gp_Pnt p = BRep_Tool::Pnt(TopoDS::Vertex(at.FindKey(i)));
        for (const TopoDS_Shape& e : at(i)) {
          BRepAdaptor_Curve c(TopoDS::Edge(e));
          const double a = c.FirstParameter(), b = c.LastParameter();
          gp_Pnt q;
          const bool first = c.Value(a).Distance(p) < c.Value(b).Distance(p);
          c.D1(first ? a : b, q, t[k]);
          if (!first)
            t[k].Reverse();
          k++;
        }
        // 0.1 rad: what the blend builder's own tangent walk runs on across
        // (docs/modeling/README.md#a-blend-that-runs-on-past-a-crease-says-so).
        corner = t[0].Magnitude() > 0.0 && t[1].Magnitude() > 0.0 &&
                 M_PI - t[0].Angle(t[1]) > 0.1;
      }
      if (corner)
        corners.push_back(BRep_Tool::Pnt(TopoDS::Vertex(at.FindKey(i))));
    }
  }

  const double sampledTol = std::max(kSampledMm, kSampledRel * r);
  std::vector<std::unique_ptr<Surface>> inSurface;
  for (int i = 1; i <= inFaces.Extent(); i++)
    inSurface.push_back(std::make_unique<Surface>(TopoDS::Face(inFaces(i))));

  // Which input face's surface each face of the result lies on; -1, a new
  // face: the blend's.
  struct Face {
    TopoDS_Face face;
    std::unique_ptr<Surface> surface;
    std::vector<int> on; // input faces on this surface
    bool isNew = false;
    int spine = -1; // of a new face, the spine it follows
    bool corner = false;
  };
  std::vector<Face> all(static_cast<size_t>(faces.Extent()));
  for (int i = 1; i <= faces.Extent(); i++) {
    Face& f = all[static_cast<size_t>(i - 1)];
    f.face = TopoDS::Face(faces(i));
    f.surface = std::make_unique<Surface>(f.face);
    std::vector<gp_Pnt> few;
    const auto look = [&](bool handlesOnly) {
      for (size_t k = 0; k < inSurface.size(); k++)
        if (inSurface[k]->SameAs(*f.surface,
                                 handlesOnly ? std::vector<gp_Pnt>() : few))
          f.on.push_back(static_cast<int>(k));
    };
    look(true);
    if (f.on.empty() && f.surface->Elementary()) {
      for (const Sample& x : SamplesOf(f.face, f.surface->Adaptor()))
        few.push_back(x.p);
      look(false);
    } else if (f.on.empty()) {
      // A spline written over a plane or a quadric of the input: the
      // builder's own patch where a blend's end uncovers more of the face it
      // ends on. No blend lies on such a surface, so it is that face's piece.
      const std::vector<Sample> samples =
          SamplesOf(f.face, f.surface->Adaptor());
      for (size_t k = 0; k < inSurface.size(); k++)
        if (!samples.empty() && inSurface[k]->Elementary() &&
            std::all_of(samples.begin(), samples.end(), [&](const Sample& x) {
              const auto d = inSurface[k]->Distance(x.p);
              return d && *d <= sampledTol;
            }))
          f.on.push_back(static_cast<int>(k));
    }
    f.isNew = f.on.empty();
  }
  const auto liesOn = [&](const Face& f, int inputFace) {
    return std::find(f.on.begin(), f.on.end(), inputFace) != f.on.end() ||
           (!f.on.empty() &&
            inSurface[static_cast<size_t>(inputFace)]->SameAs(*f.surface, {}));
  };

  const double analyticTol = kAnalyticRel * scale;
  const auto worst = [&](double mm, const gp_Pnt& p) {
    if (mm > out.worstMm) {
      out.worstMm = mm;
      out.atMm = glm::dvec3(p.X(), p.Y(), p.Z());
    }
  };
  std::string off, unchecked;
  const auto fail = [&](const std::string& s) {
    if (off.empty())
      off = s;
  };

  // A cylinder or a sphere the ball rolls inside: the material's own round
  // at a convex edge, a bore or a hollow at a concave one.
  bool anyNoBall = false;
  for (Spine& s : spines)
    for (const int k : {s.a, s.b}) {
      const BRepAdaptor_Surface& on =
          inSurface[static_cast<size_t>(k)]->Adaptor();
      const TopoDS_Face face = TopoDS::Face(inFaces(k + 1));
      double radius = 0.0;
      gp_Pnt centre;
      const auto x =
          SampleAt(face, on, on.FirstUParameter(),
                   0.5 * (on.FirstVParameter() + on.LastVParameter()));
      if (!x)
        continue;
      if (on.GetType() == GeomAbs_Cylinder) {
        radius = on.Cylinder().Radius();
        const gp_Ax1 axis = on.Cylinder().Axis();
        centre = axis.Location().Translated(
            gp_Vec(axis.Direction()) *
            gp_Vec(axis.Location(), x->p).Dot(gp_Vec(axis.Direction())));
      } else if (on.GetType() == GeomAbs_Sphere) {
        radius = on.Sphere().Radius();
        centre = on.Sphere().Location();
      } else {
        continue;
      }
      const bool full = gp_Vec(centre, x->p).Dot(gp_Vec(x->out)) > 0.0;
      if (full == s.convex && r > radius * (1.0 + kAnalyticRel)) {
        s.noBall = true;
        anyNoBall = true;
      }
    }

  std::vector<char> served(spines.size(), 0);
  std::vector<gp_Pnt> centres; // of the ball, along every face held
  std::vector<int> cornerFaces;
  for (size_t i = 0; i < all.size(); i++) {
    Face& f = all[i];
    if (!f.isNew)
      continue;
    const std::vector<Sample> samples = SamplesOf(f.face, f.surface->Adaptor());
    if (samples.empty()) {
      unchecked = "a blend face has no point to sample";
      continue;
    }
    const auto canal = CanalOf(f.face, f.surface->Adaptor());
    // The spine whose supports the face fits best.
    double best = HUGE_VAL;
    int bestSpine = -1;
    Deviation bestD;
    bool byParameters = false;
    const std::vector<Sample> few = [&] {
      std::vector<Sample> s;
      for (size_t k = 0; k < samples.size(); k += 1 + samples.size() / 5)
        s.push_back(samples[k]);
      return s;
    }();
    std::vector<std::pair<double, int>> order;
    for (size_t k = 0; k < spines.size(); k++) {
      const Surface& a = *inSurface[static_cast<size_t>(spines[k].a)];
      const Surface& b = *inSurface[static_cast<size_t>(spines[k].b)];
      const Deviation d =
          AgainstSamples(few, *f.surface, a, b, spines[k].convex, r, false);
      if (d.held > 0)
        order.emplace_back(d.mm, static_cast<int>(k));
    }
    std::sort(order.begin(), order.end());
    // The few samples put the right one among the first: edges between the
    // same two surfaces tie, and any of them is right.
    for (size_t q = 0; q < order.size() && q < 3; q++) {
      const Spine& s = spines[static_cast<size_t>(order[q].second)];
      const Surface& a = *inSurface[static_cast<size_t>(s.a)];
      const Surface& b = *inSurface[static_cast<size_t>(s.b)];
      Deviation d;
      const bool analytic = canal && a.Elementary() && b.Elementary();
      if (analytic) {
        d.mm = std::abs(canal->size - r);
        d.at = samples[samples.size() / 2].p;
        for (const gp_Pnt& c : canal->centres) {
          const double m = std::max(std::abs(*a.Distance(c) - r),
                                    std::abs(*b.Distance(c) - r));
          if (m > d.mm)
            d.mm = m;
        }
        d.held = 1;
      } else {
        d = AgainstSamples(samples, *f.surface, a, b, s.convex, r, true);
      }
      if (d.held > 0 && d.mm < best) {
        best = d.mm;
        bestSpine = order[q].second;
        bestD = d;
        byParameters = analytic;
      }
    }
    const double tol = byParameters ? analyticTol : sampledTol;
    const bool fits = bestSpine >= 0 && best <= tol;
    // Near a corner and following no edge, it is the corner's patch: within
    // the ball's reach of the vertex, which is the distance from a corner to
    // the farthest foot of a ball in it. The feet lie on the faces at r /
    // tan(phi/2) along each edge; 6 r is that at the sharpest corner the
    // matrix holds (phi = 30 degrees: 3.7 r each way, 5.3 r across).
    // A face a hundredth of r off a spine's ball is that spine's blend, badly
    // made; a patch between blends leaves each ball by a part of r.
    if (!fits && anyNoBall && !(best < 0.01 * r)) {
      unchecked = "the ball is larger than a face it would roll inside" +
                  At(samples[0].p);
      continue;
    }
    if (!fits && !(best < 0.01 * r)) {
      const gp_Pnt* nearest = nullptr;
      for (const gp_Pnt& c : corners)
        if (std::all_of(samples.begin(), samples.end(), [&](const Sample& x) {
              return x.p.Distance(c) < 6.0 * r;
            }))
          nearest = &c;
      if (nearest != nullptr) {
        // A sphere of the ball's own radius r from three of the faces that
        // meet there is the ball, stopped.
        if (canal && f.surface->Type() == GeomAbs_Sphere &&
            std::abs(canal->size - r) <= analyticTol) {
          std::vector<const Surface*> held;
          for (const Spine& s : spines)
            for (const int k : {s.a, s.b}) {
              const Surface* in = inSurface[static_cast<size_t>(k)].get();
              if (std::find(held.begin(), held.end(), in) != held.end())
                continue;
              const auto d = in->Distance(canal->centres[0]);
              if (d && std::abs(*d - r) <= analyticTol)
                held.push_back(in);
            }
          if (held.size() >= 3) {
            out.analytic++;
            f.corner = true;
            centres.push_back(canal->centres[0]);
            continue;
          }
        }
        f.corner = true;
        cornerFaces.push_back(static_cast<int>(i));
        continue;
      }
    }
    if (bestSpine < 0) {
      unchecked =
          "a blend face's ball has no foot on its supports" + At(samples[0].p);
      continue;
    }
    worst(best, bestD.at);
    if (!fits) {
      fail("a blend face is " + Num(best) + " mm off a ball of radius " +
           Num(r) + At(bestD.at));
      continue;
    }
    // More than half of a face whose balls find no foot is not measured.
    if (bestD.skipped > bestD.held) {
      unchecked = "most of a blend face's balls have no foot on a support" +
                  At(samples[0].p);
      continue;
    }
    if (byParameters) {
      out.analytic++;
      centres.insert(centres.end(), canal->centres.begin(),
                     canal->centres.end());
    } else {
      out.sampled++;
      out.worstCurvature = std::max(out.worstCurvature, bestD.curvature);
      if (bestD.curvature > sampledTol / r)
        fail("a blend face's curvature across its spine is " +
             Num(bestD.curvature) + " of 1/r off" + At(bestD.at));
      for (const Sample& x : samples)
        centres.push_back(x.p.Translated(
            gp_Vec(x.out) *
            (spines[static_cast<size_t>(bestSpine)].convex ? -r : r)));
    }
    f.spine = bestSpine;
    // Edges between the same two surfaces are served alike.
    for (size_t k = 0; k < spines.size(); k++)
      if (spines[k].convex == spines[static_cast<size_t>(bestSpine)].convex) {
        const Surface& a = *inSurface[static_cast<size_t>(spines[k].a)];
        const Surface& b = *inSurface[static_cast<size_t>(spines[k].b)];
        const Deviation d = AgainstSamples(samples, *f.surface, a, b,
                                           spines[k].convex, r, false);
        if (d.held > 0 && d.mm <= std::max(tol, 2.0 * best))
          served[k] = 1;
      }
  }

  // Each contact edge: a blend face meets the face it rolled on tangentially,
  // and a corner patch every face beside it.
  for (int i = 1; i <= edgeFaces.Extent(); i++) {
    const TopoDS_Edge e = TopoDS::Edge(edgeFaces.FindKey(i));
    if (edgeFaces(i).Extent() != 2 || BRep_Tool::Degenerated(e))
      continue;
    Face& f =
        all[static_cast<size_t>(faces.FindIndex(edgeFaces(i).First()) - 1)];
    Face& g =
        all[static_cast<size_t>(faces.FindIndex(edgeFaces(i).Last()) - 1)];
    if (&f == &g || (!f.isNew && !g.isNew))
      continue;
    const auto rolledOn = [&](const Face& x, const Face& y) {
      if (!x.isNew || x.spine < 0 || y.isNew)
        return false;
      const Spine& s = spines[static_cast<size_t>(x.spine)];
      return liesOn(y, s.a) || liesOn(y, s.b);
    };
    const bool corner = f.corner || g.corner;
    if (!rolledOn(f, g) && !rolledOn(g, f) && !corner)
      continue;
    const double angle = AngleAcross(e, f.face, g.face);
    // A patch that meets a face at an edge anyone would call sharp ends
    // there on a face the blend was not asked to run into (0.1 rad: what
    // the builder's own walk calls tangent): not a contact.
    if (corner && !rolledOn(f, g) && !rolledOn(g, f) && angle > 0.1) {
      if (unchecked.empty())
        unchecked = "a corner patch ends on a sharp edge";
      continue;
    }
    if (angle > out.worstContactRad)
      out.worstContactRad = angle;
    if (angle > kContactRad) {
      BRepAdaptor_Curve c(e);
      fail(std::string(corner ? "a corner patch meets its neighbour"
                              : "a blend meets its support") +
           " at " + Num(angle) + " rad" +
           At(c.Value(0.5 * (c.FirstParameter() + c.LastParameter()))));
    }
  }

  // A corner patch lies outside every ball: the material the ball stops
  // short of is the patch's to cover.
  for (const int i : cornerFaces) {
    const Face& f = all[static_cast<size_t>(i)];
    out.cornersG1Only++;
    double deepest = 0.0;
    gp_Pnt at;
    for (const Sample& x : SamplesOf(f.face, f.surface->Adaptor()))
      for (const gp_Pnt& c : centres)
        if (const double in = r - x.p.Distance(c); in > deepest) {
          deepest = in;
          at = x.p;
        }
    if (deepest > sampledTol) {
      worst(deepest, at);
      fail("a corner patch lies " + Num(deepest) + " mm inside the ball" +
           At(at));
    }
  }

  if (off.empty() && unchecked.empty())
    for (size_t k = 0; k < spines.size(); k++)
      if (!served[k] && !spines[k].noBall) {
        BRepAdaptor_Curve c(TopoDS::Edge(inEdges(spines[k].edge + 1)));
        unchecked = "no blend face follows the edge" +
                    At(c.Value(0.5 * (c.FirstParameter() + c.LastParameter())));
        break;
      }
  if (!off.empty()) {
    out.verdict = Verdict::Off;
    out.why = off;
  } else if (!unchecked.empty()) {
    out.verdict = Verdict::NotChecked;
    out.why = unchecked;
  } else {
    out.verdict = Verdict::Exact;
  }
  return out;
}

} // namespace

CheckResult Check(const TopoDS_Shape& input, const std::vector<int>& edges,
                  double r, const TopoDS_Shape& built) {
  CheckResult out;
  if (input.IsNull() || built.IsNull() || !(r > 0.0)) {
    out.why = "nothing to check";
    return out;
  }
  try {
    return Judge(input, edges, r, built);
  } catch (const Standard_Failure& e) {
    out = {};
    out.why = std::string("the check failed: ") + e.GetMessageString();
    return out;
  }
}

} // namespace blend
