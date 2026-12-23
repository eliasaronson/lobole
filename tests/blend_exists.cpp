// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "blend_exists.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <Precision.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Vertex.hxx>
#include <gp_Circ.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Elips.hxx>
#include <gp_Lin.hxx>
#include <gp_Pln.hxx>

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <map>
#include <numbers>
#include <optional>
#include <set>

namespace blendscore {

const char* ExistsName(Exists e) {
  switch (e) {
  case Exists::Yes:
    return "yes";
  case Exists::No:
    return "no";
  case Exists::Unknown:
    return "unknown";
  }
  return "?";
}

namespace {

constexpr double kPi = std::numbers::pi;
// A blend that clears what it must clear by less than this part of its
// setback is too close to call.
constexpr double kClear = 0.02;
// Two faces meeting within it are tangent (the blend builder's walk:
// docs/modeling/README.md#a-blend-that-runs-on-past-a-crease-says-so), so an
// edge that runs on into another there is one chain.
constexpr double kTangentRad = 0.1;

const char* KindName(GeomAbs_SurfaceType t) {
  switch (t) {
  case GeomAbs_Plane:
    return "plane";
  case GeomAbs_Cylinder:
    return "cylinder";
  case GeomAbs_Cone:
    return "cone";
  case GeomAbs_Sphere:
    return "sphere";
  case GeomAbs_Torus:
    return "torus";
  default:
    return "freeform";
  }
}

// A plane or a cylinder with the solid's side of it: its signed distance,
// positive outside, and that distance's gradient.
struct Support {
  bool plane = true;
  gp_Pnt at;
  gp_Dir dir; // the plane's outward normal, or the cylinder's axis
  double radius = 0.0;
  double side = 1.0; // a cylinder's: +1 the material inside, -1 a bore

  static std::optional<Support> Of(const TopoDS_Face& f) {
    const BRepAdaptor_Surface s(f, false);
    Support out;
    if (s.GetType() == GeomAbs_Plane) {
      const gp_Pln p = s.Plane();
      gp_Pnt q;
      gp_Vec du, dv;
      s.D1(0, 0, q, du, dv);
      gp_Vec n = du.Crossed(dv);
      if (f.Orientation() == TopAbs_REVERSED)
        n.Reverse();
      out.at = p.Location();
      out.dir = gp_Dir(n);
      return out;
    }
    if (s.GetType() == GeomAbs_Cylinder) {
      const gp_Cylinder c = s.Cylinder();
      gp_Pnt q;
      gp_Vec du, dv;
      s.D1(0, 0, q, du, dv);
      gp_Vec n = du.Crossed(dv);
      if (f.Orientation() == TopAbs_REVERSED)
        n.Reverse();
      out.plane = false;
      out.at = c.Location();
      out.dir = c.Axis().Direction();
      out.radius = c.Radius();
      gp_Vec radial(out.at, q);
      radial -= gp_Vec(out.dir) * radial.Dot(gp_Vec(out.dir));
      out.side = n.Dot(radial) > 0 ? 1.0 : -1.0;
      return out;
    }
    return std::nullopt;
  }

  // The signed distance and the outward unit normal at `p`; false on a
  // cylinder's axis, where there is none.
  bool Eval(const gp_Pnt& p, double& h, gp_Vec& n) const {
    if (plane) {
      n = gp_Vec(dir);
      h = gp_Vec(at, p).Dot(n);
      return true;
    }
    gp_Vec radial(at, p);
    radial -= gp_Vec(dir) * radial.Dot(gp_Vec(dir));
    const double rho = radial.Magnitude();
    if (rho < 1e-9 * radius)
      return false;
    n = radial * (side / rho);
    h = side * (rho - radius);
    return true;
  }
};

// The ball at one place along an edge: its centre and its two feet.
struct Ball {
  gp_Pnt centre, a, b;
};

// One edge of a contour with its two supports, plane or cylinder.
struct Run {
  int edge = -1;
  TopoDS_Edge shape;
  int faceA = -1, faceB = -1;
  Support a, b;
  double sigma = 1.0; // +1 convex (the ball inside the material), -1 concave
  BRepAdaptor_Curve curve;
  double t0 = 0, t1 = 0;
  bool closed = false;
  // The curve goes on past the edge's ends as itself (a line, a circle, an
  // ellipse).
  bool extends = false;
  double setback = 0; // the most a foot is from the edge, mm
  double least = 0;   // and the least
  // The surface each end stops at, where it stops at one (the side the edge
  // is on positive); none at a joint of the chain or on a closed edge.
  struct End {
    bool open = false;
    TopoDS_Vertex v;
    int face = -1;
    Support s;
    double into = 1.0;
    int edgeA = -1, edgeB = -1; // where it meets each support
    // The place three blends' balls stop in one: the end's surface is then
    // the section there, no face.
    bool ball = false;
  } ends[2];

  gp_Pnt Point(double t) const { return curve.Value(t); }
  gp_Vec Tangent(double t) const {
    gp_Pnt p;
    gp_Vec d;
    curve.D1(t, p, d);
    d.Normalize();
    return d;
  }
  // mm per unit of the parameter at `t`.
  double Speed(double t) const {
    gp_Pnt p;
    gp_Vec d;
    curve.D1(t, p, d);
    return d.Magnitude();
  }

  // The ball of radius r in the plane square to the edge at `t`: from the
  // edge itself (r = 0) out in steps, each closed by Newton, so it is the
  // ball in this corner and no other that touches both surfaces.
  std::optional<Ball> At(double t, double r) const {
    const gp_Pnt p = Point(t);
    const gp_Vec along = Tangent(t);
    double h;
    gp_Vec n;
    if (!a.Eval(p, h, n))
      return std::nullopt;
    gp_Vec e1 = n - along * n.Dot(along);
    if (e1.Magnitude() < 1e-6)
      return std::nullopt;
    e1.Normalize();
    const gp_Vec e2 = along.Crossed(e1);
    double x = 0, y = 0;
    constexpr int kSteps = 16;
    for (int k = 1; k <= kSteps; k++) {
      const double want = -sigma * r * k / kSteps;
      bool ok = false;
      for (int it = 0; it < 20; it++) {
        const gp_Pnt c = p.Translated(e1 * x + e2 * y);
        double ha, hb;
        gp_Vec na, nb;
        if (!a.Eval(c, ha, na) || !b.Eval(c, hb, nb))
          return std::nullopt;
        const double fa = ha - want, fb = hb - want;
        const double a1 = na.Dot(e1), a2 = na.Dot(e2);
        const double b1 = nb.Dot(e1), b2 = nb.Dot(e2);
        const double det = a1 * b2 - a2 * b1;
        if (std::abs(det) < 1e-9)
          return std::nullopt;
        const double dx = (-fa * b2 + fb * a2) / det;
        const double dy = (-a1 * fb + b1 * fa) / det;
        x += dx;
        y += dy;
        if (std::hypot(dx, dy) < 1e-12 * std::max(1.0, r)) {
          ok = true;
          break;
        }
      }
      if (!ok)
        return std::nullopt;
    }
    Ball out;
    out.centre = p.Translated(e1 * x + e2 * y);
    double ha, hb;
    gp_Vec na, nb;
    if (!a.Eval(out.centre, ha, na) || !b.Eval(out.centre, hb, nb))
      return std::nullopt;
    out.a = out.centre.Translated(na * (sigma * r));
    out.b = out.centre.Translated(nb * (sigma * r));
    return out;
  }

  // The parameter of the curve nearest `p`: past the edge's ends where the
  // curve goes on.
  double Nearest(const gp_Pnt& p) const {
    switch (curve.GetType()) {
    case GeomAbs_Line: {
      const gp_Lin l = curve.Line();
      return gp_Vec(l.Location(), p).Dot(gp_Vec(l.Direction()));
    }
    case GeomAbs_Circle: {
      const gp_Circ c = curve.Circle();
      const gp_Vec d(c.Location(), p);
      const double u = std::atan2(d.Dot(gp_Vec(c.YAxis().Direction())),
                                  d.Dot(gp_Vec(c.XAxis().Direction())));
      return Turned(u);
    }
    default:
      break;
    }
    // By sampling and golden section, on the edge and an eighth past it.
    const double pad = extends && !closed ? 0.125 * (t1 - t0) : 0.0;
    const double lo = t0 - pad, hi = t1 + pad;
    constexpr int kN = 128;
    int best = 0;
    double least = HUGE_VAL;
    for (int i = 0; i <= kN; i++)
      if (const double d = Point(lo + (hi - lo) * i / kN).SquareDistance(p);
          d < least) {
        least = d;
        best = i;
      }
    double u = lo + (hi - lo) * std::max(0, best - 1) / kN;
    double v = lo + (hi - lo) * std::min(kN, best + 1) / kN;
    constexpr double kGold = 0.6180339887498949;
    for (int i = 0; i < 60; i++) {
      const double m = v - kGold * (v - u), n = u + kGold * (v - u);
      if (Point(m).SquareDistance(p) < Point(n).SquareDistance(p))
        v = n;
      else
        u = m;
    }
    return 0.5 * (u + v);
  }

  // Whether `p` lies in what the blend takes away (or fills): between the
  // two faces and the ball, along the edge. `slack` widens it at the feet
  // by that part of the setback; `closedEnds` counts points on the ends'
  // own surfaces.
  bool Takes(const gp_Pnt& p, double r, double slack, bool closedEnds) const {
    const double t = Nearest(p);
    if (Point(t).Distance(p) > 1.5 * setback)
      return false;
    if (!closed) {
      for (int k = 0; k < 2; k++) {
        const double over =
            (k == 0 ? t0 - t : t - t1) * Speed(k == 0 ? t0 : t1);
        if (!ends[k].open) {
          if (over > -1e-6 * setback)
            return false;
          continue;
        }
        double h;
        gp_Vec n;
        if (!ends[k].s.Eval(p, h, n))
          continue;
        const double tol = (closedEnds ? -1e-6 : 1e-6) * setback;
        if (ends[k].into * h < tol)
          return false;
      }
    }
    const auto ball = At(t, r);
    if (!ball)
      return false;
    const gp_Vec x(ball->centre, p), u(ball->centre, ball->a),
        v(ball->centre, ball->b);
    // x = alpha u + beta v in the section's plane.
    const double uu = u.Dot(u), uv = u.Dot(v), vv = v.Dot(v);
    const double det = uu * vv - uv * uv;
    if (det < 1e-12 * uu * vv)
      return false;
    const double alpha = (x.Dot(u) * vv - x.Dot(v) * uv) / det;
    const double beta = (x.Dot(v) * uu - x.Dot(u) * uv) / det;
    // At the foot on A beta is 0 and alpha 1; the edge itself is where both
    // are the same w = 1 / (1 + cos(turn)). A point on A past the foot by
    // that part `slack` of the setback r tan(turn/2) has beta -slack w.
    const gp_Vec corner(ball->centre, Point(t));
    const double w = std::max(1e-9, corner.Dot(u + v) / (u + v).Dot(u + v));
    if (alpha < -slack * w || beta < -slack * w)
      return false;
    double ha, hb;
    gp_Vec na, nb;
    if (!a.Eval(p, ha, na) || !b.Eval(p, hb, nb))
      return false;
    if (-sigma * ha < -1e-6 * setback || -sigma * hb < -1e-6 * setback)
      return false; // past a support: another part of the solid
    return x.Magnitude() > r * (1.0 - 1e-9); // beyond the ball, or on it
  }

private:
  // The angle `u` in the turn nearest the edge's own range.
  double Turned(double u) const {
    const double mid = 0.5 * (t0 + t1);
    while (u < mid - kPi)
      u += 2.0 * kPi;
    while (u > mid + kPi)
      u -= 2.0 * kPi;
    return u;
  }
};

struct Reject {
  std::string word; // of the class: "overflow", "end", ...
  std::string why;  // for a person
};

class Solid {
public:
  explicit Solid(const TopoDS_Shape& s) : m_shape(s) {
    TopExp::MapShapes(s, TopAbs_FACE, faces);
    TopExp::MapShapes(s, TopAbs_EDGE, edges);
    TopExp::MapShapesAndAncestors(s, TopAbs_EDGE, TopAbs_FACE, edgeFaces);
    TopExp::MapShapesAndAncestors(s, TopAbs_VERTEX, TopAbs_EDGE, vertexEdges);
  }

  // The two different faces of an edge, or none (a seam, a free edge).
  std::optional<std::array<int, 2>> FacesOf(int e) const {
    const int at = edgeFaces.FindIndex(edges(e + 1));
    if (at == 0)
      return std::nullopt;
    std::vector<int> f;
    for (const TopoDS_Shape& x : edgeFaces(at)) {
      const int i = faces.FindIndex(x) - 1;
      if (std::find(f.begin(), f.end(), i) == f.end())
        f.push_back(i);
    }
    if (f.size() != 2)
      return std::nullopt;
    return std::array<int, 2>{f[0], f[1]};
  }
  const TopoDS_Edge Edge(int e) const { return TopoDS::Edge(edges(e + 1)); }
  const TopoDS_Face Face(int f) const { return TopoDS::Face(faces(f + 1)); }
  bool Physical(int e) const {
    return !BRep_Tool::Degenerated(Edge(e)) && FacesOf(e).has_value();
  }

  // The outward normal of face `f` at the middle of edge `e`, and whether
  // the edge is convex: +1, -1, or 0 where the faces run on tangentially.
  int Convexity(int e) const {
    const auto two = FacesOf(e);
    if (!two)
      return 0;
    const TopoDS_Edge edge = Edge(e);
    BRepAdaptor_Curve c(edge);
    int found = 0;
    for (const double w : {0.5, 0.1, 0.9}) {
      gp_Pnt p;
      gp_Vec t;
      c.D1(c.FirstParameter() + w * (c.LastParameter() - c.FirstParameter()), p,
           t);
      if (t.Magnitude() < 1e-12)
        return 0;
      t.Normalize();
      for (TopExp_Explorer ex(Face((*two)[0]), TopAbs_EDGE); ex.More();
           ex.Next())
        if (ex.Current().IsSame(edge)) {
          if (ex.Current().Orientation() == TopAbs_REVERSED)
            t.Reverse();
          break;
        }
      gp_Vec n[2];
      for (int k = 0; k < 2; k++) {
        double a, b;
        const TopoDS_Face f = Face((*two)[static_cast<size_t>(k)]);
        const Handle(Geom2d_Curve) uv =
            BRep_Tool::CurveOnSurface(edge, f, a, b);
        if (uv.IsNull())
          return 0;
        const gp_Pnt2d q = uv->Value(a + w * (b - a));
        gp_Pnt x;
        gp_Vec du, dv;
        BRepAdaptor_Surface(f, false).D1(q.X(), q.Y(), x, du, dv);
        n[k] = du.Crossed(dv);
        if (n[k].Magnitude() < 1e-30)
          return 0;
        n[k].Normalize();
        if (f.Orientation() == TopAbs_REVERSED)
          n[k].Reverse();
      }
      if (n[0].Angle(n[1]) < kTangentRad)
        return 0;
      const int here = n[0].Crossed(t).Dot(n[1]) < 0 ? 1 : -1;
      if (found != 0 && here != found)
        return 0; // it turns from one to the other along the way
      found = here;
    }
    return found;
  }

  std::vector<int> EdgesAt(const TopoDS_Vertex& v) const {
    std::vector<int> out;
    const int at = vertexEdges.FindIndex(v);
    if (at == 0)
      return out;
    for (const TopoDS_Shape& e : vertexEdges(at)) {
      const int i = edges.FindIndex(e) - 1;
      if (Physical(i) && std::find(out.begin(), out.end(), i) == out.end())
        out.push_back(i);
    }
    return out;
  }

  TopAbs_State Where(const gp_Pnt& p) const {
    if (!m_classifier)
      m_classifier.emplace(m_shape);
    m_classifier->Perform(p, Precision::Confusion());
    return m_classifier->State();
  }

  TopTools_IndexedMapOfShape faces, edges;
  TopTools_IndexedDataMapOfShapeListOfShape edgeFaces, vertexEdges;

private:
  TopoDS_Shape m_shape;
  mutable std::optional<BRepClass3d_SolidClassifier> m_classifier;
};

// The direction edge `e` leaves vertex `v` in.
gp_Vec Leaving(const TopoDS_Edge& e, const TopoDS_Vertex& v) {
  BRepAdaptor_Curve c(e);
  TopoDS_Vertex a, b;
  TopExp::Vertices(e, a, b);
  const bool first = a.IsSame(v);
  gp_Pnt p;
  gp_Vec d;
  c.D1(first ? c.FirstParameter() : c.LastParameter(), p, d);
  if (!first)
    d.Reverse();
  if (d.Magnitude() > 1e-12)
    d.Normalize();
  return d;
}

TopAbs_State OnFace(const TopoDS_Face& f, const gp_Pnt& p, double tol) {
  BRepClass_FaceClassifier c(f, p, tol);
  return c.State();
}

double DistanceTo(const gp_Pnt& p, const TopoDS_Edge& e) {
  BRepExtrema_DistShapeShape d(BRepBuilderAPI_MakeVertex(p).Vertex(), e);
  return d.IsDone() ? d.Value() : HUGE_VAL;
}

// Decides one contour: every run of it, its ends, and that nothing of the
// solid stands in what it takes. Returns the first fact against it.
class Contour {
public:
  Contour(const Solid& s, std::vector<Run> runs, double r)
      : m_s(s), m_r(r), runs(std::move(runs)) {}

  // Fills each run's setback; a fact when there is no ball somewhere.
  std::optional<Reject> Roll(bool& no) {
    no = false;
    for (Run& run : runs) {
      for (const Support* s : {&run.a, &run.b})
        if (!s->plane && s->side * run.sigma > 0) {
          // The ball inside the cylinder is no larger than it.
          if (m_r > s->radius * (1.0 + 1e-9)) {
            no = true;
            return Reject{"axis", "the ball is larger than the cylinder it "
                                  "rolls inside"};
          }
          if (m_r > s->radius * (1.0 - 1e-6))
            return Reject{"axis", "the ball fills the cylinder"};
        }
      run.least = HUGE_VAL;
      constexpr int kN = 32;
      for (int i = 0; i <= kN; i++) {
        const double t = run.t0 + (run.t1 - run.t0) * i / kN;
        const auto ball = run.At(t, m_r);
        if (!ball)
          return Reject{"no-ball", "no ball touches both surfaces somewhere "
                                   "along the edge"};
        const gp_Pnt p = run.Point(t);
        for (const gp_Pnt& foot : {ball->a, ball->b}) {
          run.setback = std::max(run.setback, p.Distance(foot));
          run.least = std::min(run.least, p.Distance(foot));
        }
      }
    }
    return std::nullopt;
  }

  // Where the section at angle share `w` (0 the foot on A, 1 on B) meets the
  // end's surface.
  std::optional<gp_Pnt> AtEnd(const Run& run, int k, double w) const {
    const Run::End& end = run.ends[k];
    const auto point = [&](double t) -> std::optional<gp_Pnt> {
      const auto ball = run.At(t, m_r);
      if (!ball)
        return std::nullopt;
      gp_Vec u(ball->centre, ball->a), v(ball->centre, ball->b);
      const double turn = u.Angle(v);
      const gp_Vec x = (u * std::sin((1 - w) * turn) + v * std::sin(w * turn)) *
                       (1.0 / std::sin(turn));
      return ball->centre.Translated(x);
    };
    const auto h = [&](double t) -> std::optional<double> {
      const auto p = point(t);
      double d;
      gp_Vec n;
      if (!p || !end.s.Eval(*p, d, n))
        return std::nullopt;
      return end.into * d;
    };
    // From the edge's end, out where the point is still on the edge's side
    // of the surface and back where it is past it, in steps of an eighth of
    // the setback.
    const double t = k == 0 ? run.t0 : run.t1;
    const double out = k == 0 ? -1.0 : 1.0;
    const auto first = h(t);
    if (!first)
      return std::nullopt;
    if (std::abs(*first) < 1e-9 * run.setback)
      return point(t);
    const double way = *first > 0 ? out : -out;
    if (way == out && !run.extends)
      return std::nullopt;
    const double step = run.setback / 8.0 / run.Speed(t);
    double lo = t;
    for (int i = 1; i <= 64; i++) {
      const double hi = t + way * step * i;
      if (way != out && (hi - run.t0) * (hi - run.t1) > 0)
        return std::nullopt; // back past the other end
      const auto there = h(hi);
      if (!there)
        return std::nullopt;
      if ((*there > 0) != (*first > 0)) {
        double a = lo, b = hi;
        for (int j = 0; j < 80; j++) {
          const double m = 0.5 * (a + b);
          const auto hm = h(m);
          if (!hm)
            return std::nullopt;
          ((*hm > 0) == (*first > 0) ? a : b) = m;
        }
        return point(0.5 * (a + b));
      }
      lo = hi;
    }
    return std::nullopt;
  }

  std::optional<Reject> CheckEnd(const Run& run, int k) const {
    const Run::End& end = run.ends[k];
    const Reject over{"overflow",
                      "a contact curve leaves its face at the edge's end"};
    const gp_Pnt v = BRep_Tool::Pnt(end.v);
    // Each foot's place on the end's surface: on the edge the end shares
    // with that support, or past the vertex on that edge's line, inside the
    // support (the end's face grows there).
    for (int side = 0; side < 2; side++) {
      const auto q = AtEnd(run, k, side);
      if (!q)
        return Reject{"end", "the blend does not reach the end's surface"};
      const TopoDS_Edge beside = m_s.Edge(side == 0 ? end.edgeA : end.edgeB);
      const gp_Vec out(v, *q);
      if (out.Dot(Leaving(beside, end.v)) > 0) {
        if (DistanceTo(*q, beside) > 1e-5 * run.setback + 1e-7)
          return over;
        TopoDS_Vertex a, b;
        TopExp::Vertices(beside, a, b);
        const gp_Pnt far = BRep_Tool::Pnt(a.IsSame(end.v) ? b : a);
        if (far.Distance(*q) < kClear * run.setback)
          return over;
      } else if (OnFace(m_s.Face(side == 0 ? run.faceA : run.faceB), *q,
                        1e-7) != TopAbs_IN) {
        return over;
      }
    }
    // The end's arc, all on the end's face or all off it, there cutting (or
    // filling) only what the blend may.
    int on = 0, off = 0;
    constexpr int kArc = 8;
    for (int i = 1; i < kArc; i++) {
      const auto q = AtEnd(run, k, static_cast<double>(i) / kArc);
      if (!q)
        return Reject{"end", "the blend does not reach the end's surface"};
      if (OnFace(m_s.Face(end.face), *q, 1e-7) == TopAbs_IN)
        on++;
      else if (m_s.Where(*q) == (run.sigma > 0 ? TopAbs_IN : TopAbs_OUT))
        off++;
    }
    if (on != kArc - 1 && off != kArc - 1)
      return over;
    return std::nullopt;
  }

  // Points along `e`, close enough together that none passes the blend
  // unseen: a quarter of its least setback, where the edge is near it.
  std::vector<gp_Pnt> PointsOf(const TopoDS_Edge& e, const Run& run) const {
    std::vector<gp_Pnt> out;
    BRepAdaptor_Curve c(e);
    const double a = c.FirstParameter(), b = c.LastParameter();
    double length = 0.0;
    gp_Pnt last = c.Value(a);
    for (int i = 1; i <= 16; i++) {
      const gp_Pnt p = c.Value(a + (b - a) * i / 16);
      length += last.Distance(p);
      last = p;
    }
    const int n =
        static_cast<int>(std::clamp(length / (0.25 * run.least), 32.0, 4000.0));
    for (int i = 0; i <= n; i++)
      out.push_back(c.Value(a + (b - a) * i / n));
    return out;
  }

  // Nothing of the solid stands in what the blend takes: no other edge
  // passes through it (a face that did would bring one, or cross the
  // blend's surface, which is sampled too).
  std::optional<Reject> CheckClear() const {
    std::set<int> own;
    for (const Run& run : runs)
      own.insert(run.edge);
    for (const Run& run : runs) {
      Bnd_Box reach;
      BRepBndLib::Add(run.shape, reach);
      reach.Enlarge(1.5 * run.setback);
      for (int e = 0; e < m_s.edges.Extent(); e++) {
        if (own.count(e) != 0 || !m_s.Physical(e))
          continue;
        const TopoDS_Edge edge = m_s.Edge(e);
        Bnd_Box box;
        BRepBndLib::Add(edge, box);
        if (box.IsOut(reach))
          continue;
        bool beside = false;
        for (const Run::End& end : run.ends)
          beside = beside || (end.open && (end.edgeA == e || end.edgeB == e));
        for (const gp_Pnt& p : PointsOf(edge, run)) {
          if (reach.IsOut(p))
            continue;
          // An end's own two edges lie on its surface, which bounds the
          // blend: nothing to find there.
          if (run.Takes(p, m_r, kClear, !beside))
            return Reject{"overflow",
                          "another edge crosses what the blend takes"};
        }
      }
      // The blend's own other runs: a contact curve of one inside another.
      for (const Run& other : runs) {
        if (&other == &run)
          continue;
        if (CrossedBy(run, other))
          return Reject{"meet", "the blend meets itself across a face"};
      }
      constexpr int kAlong = 9;
      for (int i = 0; i < kAlong; i++) {
        const double t = run.t0 + (run.t1 - run.t0) * (i + 0.5) / kAlong;
        const auto ball = run.At(t, m_r);
        if (!ball)
          return Reject{"no-ball", "no ball somewhere along the edge"};
        // Past an end's surface there is no blend.
        const auto inside = [&](const gp_Pnt& p) {
          return !PastEnd(run, p, 1e-3 * run.setback);
        };
        for (const auto& [foot, face] :
             {std::pair{ball->a, run.faceA}, std::pair{ball->b, run.faceB}})
          if (inside(foot) && OnFace(m_s.Face(face), foot, 1e-7) != TopAbs_IN)
            return Reject{"overflow", "a contact curve leaves its face"};
        gp_Vec u(ball->centre, ball->a), v(ball->centre, ball->b);
        const double turn = u.Angle(v);
        for (const double w : {0.25, 0.5, 0.75}) {
          const gp_Pnt p = ball->centre.Translated(
              (u * std::sin((1 - w) * turn) + v * std::sin(w * turn)) *
              (1.0 / std::sin(turn)));
          if (inside(p) &&
              m_s.Where(p) != (run.sigma > 0 ? TopAbs_IN : TopAbs_OUT))
            return Reject{"overflow",
                          "another part of the solid stands in the blend"};
        }
      }
    }
    return std::nullopt;
  }

  // Whether a contact curve of `other` runs inside what `run` takes.
  // Two blends at a corner they share cross there and stop: `corners` are
  // those places, and how far from each the corner reaches.
  bool
  CrossedBy(const Run& run, const Run& other,
            const std::vector<std::pair<gp_Pnt, double>>& corners = {}) const {
    const auto counts = [&](const gp_Pnt& p) {
      for (const auto& [at, reach] : corners)
        if (p.Distance(at) < reach)
          return false;
      return !PastEnd(other, p, 0.0);
    };
    const double length =
        GCPnts_AbscissaPoint::Length(other.curve, other.t0, other.t1);
    const int n =
        static_cast<int>(std::clamp(length / (0.25 * run.least), 32.0, 2000.0));
    for (int i = 0; i < n; i++) {
      const double t = other.t0 + (other.t1 - other.t0) * (i + 0.5) / n;
      const auto ball = other.At(t, m_r);
      if (!ball)
        return true;
      for (const gp_Pnt& foot : {ball->a, ball->b})
        if (counts(foot) && run.Takes(foot, m_r, kClear, true))
          return true;
    }
    return false;
  }

  // Whether `p`, of the run's own section, is past one of its ends, or
  // nearer it than `within` mm.
  static bool PastEnd(const Run& run, const gp_Pnt& p, double within) {
    for (const Run::End& end : run.ends) {
      double h;
      gp_Vec n;
      if (end.open && end.s.Eval(p, h, n) && end.into * h < within)
        return true;
    }
    return false;
  }

  std::optional<Reject> Check() const {
    for (const Run& run : runs)
      for (int k = 0; k < 2; k++)
        if (run.ends[k].open && !run.ends[k].ball)
          if (const auto no = CheckEnd(run, k))
            return no;
    // A chain's sections agree where two runs join.
    for (size_t i = 0; i < runs.size(); i++)
      for (size_t j = i + 1; j < runs.size(); j++)
        for (const double ti : {runs[i].t0, runs[i].t1})
          for (const double tj : {runs[j].t0, runs[j].t1}) {
            if (runs[i].Point(ti).Distance(runs[j].Point(tj)) > 1e-6)
              continue;
            const auto a = runs[i].At(ti, m_r), b = runs[j].At(tj, m_r);
            if (!a || !b ||
                a->centre.Distance(b->centre) > 1e-6 * runs[i].setback + 1e-6)
              return Reject{"joint", "the ball does not roll on across a "
                                     "joint of the chain"};
          }
    return CheckClear();
  }

  const Solid& m_s;
  double m_r;
  std::vector<Run> runs;
};

std::string Joined(const std::set<std::string>& s) {
  std::string out;
  for (const std::string& x : s)
    out += (out.empty() ? "" : "+") + x;
  return out;
}

// The picked edges with the ones that run on from them tangentially, where
// the builder has taken them into no contour.
std::vector<std::vector<int>> Chains(const Solid& s,
                                     const std::vector<int>& picked) {
  std::vector<std::vector<int>> out;
  std::set<int> placed;
  for (const int first : picked) {
    if (!placed.insert(first).second)
      continue;
    std::vector<int> chain{first};
    for (size_t k = 0; k < chain.size(); k++) {
      TopoDS_Vertex ends[2];
      TopExp::Vertices(s.Edge(chain[k]), ends[0], ends[1]);
      for (const TopoDS_Vertex& v : ends) {
        if (v.IsNull())
          continue;
        const gp_Vec away = Leaving(s.Edge(chain[k]), v);
        for (const int e : s.EdgesAt(v))
          if (e != chain[k] && s.Convexity(e) != 0 && away.Magnitude() > 0.5 &&
              Leaving(s.Edge(e), v).Magnitude() > 0.5 &&
              kPi - away.Angle(Leaving(s.Edge(e), v)) < kTangentRad &&
              placed.insert(e).second)
            chain.push_back(e);
      }
    }
    out.push_back(chain);
  }
  return out;
}

} // namespace

Decision Decide(const TopoDS_Shape& shape, const std::vector<int>& picked,
                const std::vector<std::vector<int>>& given, double r) {
  Decision out;
  const Solid s(shape);
  const std::vector<std::vector<int>> contours =
      given.empty() ? Chains(s, picked) : given;
  std::set<std::string> supports;
  bool convex = false, concave = false, neither = false;
  std::vector<Reject> against;
  // The chain as the builder takes it holds an edge nobody picked: decided
  // like any chain, and not a class stage 1 takes.
  bool unpicked = false;
  const auto no = [&](const std::string& word, const std::string& why) {
    against.push_back({word, why});
  };

  std::map<int, int> contourOf;
  for (size_t c = 0; c < contours.size(); c++)
    for (const int e : contours[c])
      contourOf[e] = static_cast<int>(c);
  const auto isPicked = [&](int e) {
    return std::find(picked.begin(), picked.end(), e) != picked.end();
  };

  bool simple = true; // planes and cylinders, one convexity a contour
  std::vector<Contour> all;
  bool closedAny = false, chainAny = false;
  // Vertices where the set's own blends meet: three on three planes, whose
  // ball stops at one place, or two whose third edge stays.
  struct Corner {
    TopoDS_Vertex v;
    std::vector<int> blended; // the set's edges there
    int third = -1;
  };
  std::vector<Corner> corners;
  const auto addCorner = [&](Corner c) {
    for (const Corner& x : corners)
      if (x.v.IsSame(c.v))
        return;
    corners.push_back(std::move(c));
  };
  for (const std::vector<int>& contour : contours) {
    std::vector<Run> runs;
    int kind = 0;
    for (const int e : contour) {
      const auto two = s.FacesOf(e);
      if (!two) {
        no("one-face", "an edge has a face on one side only");
        simple = false;
        continue;
      }
      unpicked = unpicked || !isPicked(e);
      Run run;
      run.edge = e;
      run.shape = s.Edge(e);
      run.faceA = (*two)[0];
      run.faceB = (*two)[1];
      for (const int f : *two) {
        const GeomAbs_SurfaceType t =
            BRepAdaptor_Surface(s.Face(f), false).GetType();
        supports.insert(KindName(t));
        if (t != GeomAbs_Plane && t != GeomAbs_Cylinder) {
          simple = false;
        }
      }
      const int way = s.Convexity(e);
      convex = convex || way > 0;
      concave = concave || way < 0;
      neither = neither || way == 0;
      if (way == 0 || (kind != 0 && way != kind)) {
        no("mixed-chain", "the chain is not convex or concave throughout");
        simple = false;
      }
      kind = way;
      if (simple) {
        run.a = *Support::Of(s.Face(run.faceA));
        run.b = *Support::Of(s.Face(run.faceB));
        run.sigma = way;
        run.curve.Initialize(run.shape);
        run.t0 = run.curve.FirstParameter();
        run.t1 = run.curve.LastParameter();
        run.closed = BRep_Tool::IsClosed(run.shape);
        const GeomAbs_CurveType t = run.curve.GetType();
        run.extends =
            t == GeomAbs_Line || t == GeomAbs_Circle || t == GeomAbs_Ellipse;
        closedAny = closedAny || run.closed;
      }
      runs.push_back(run);
    }
    chainAny = chainAny || contour.size() > 1;

    // The contour's vertices: a joint of two of its edges, or an end.
    TopTools_IndexedMapOfShape vertices;
    for (const Run& run : runs) {
      TopoDS_Vertex a, b;
      TopExp::Vertices(run.shape, a, b);
      if (a.IsNull() || b.IsNull() || a.IsSame(b))
        continue; // a closed edge: no end
      vertices.Add(a);
      vertices.Add(b);
    }
    for (int i = 1; i <= vertices.Extent(); i++) {
      const TopoDS_Vertex v = TopoDS::Vertex(vertices(i));
      std::vector<int> mine, blended, rest;
      for (const int e : s.EdgesAt(v)) {
        if (std::find(contour.begin(), contour.end(), e) != contour.end())
          mine.push_back(e);
        else if (contourOf.count(e) != 0)
          blended.push_back(e);
        else
          rest.push_back(e);
      }
      if (mine.size() == 2) {
        // A joint: every other edge there is one its faces run on across.
        for (const int e : rest)
          if (s.Convexity(e) != 0)
            no("joint", "a sharp edge meets the chain at a joint");
        if (!blended.empty())
          no("corner", "another blend meets the chain at a joint");
        continue;
      }
      if (mine.size() != 1) {
        no("corner", "the chain crosses itself at a vertex");
        continue;
      }
      if (!blended.empty()) {
        // A corner of the set's own blends.
        const size_t n = blended.size() + 1;
        int sum = 0;
        for (const int e : s.EdgesAt(v))
          if (contourOf.count(e) != 0)
            sum += s.Convexity(e);
        const bool alike = std::abs(sum) == static_cast<int>(n);
        if (n >= 4 || n + rest.size() > 3)
          no("corner4", "four or more edges meet at a corner");
        else if (!alike)
          no("corner-mixed", "convex and concave blends meet at a corner");
        else if (n == 3)
          addCorner({v, {mine[0], blended[0], blended[1]}, -1});
        else if (rest.size() != 1 || s.Convexity(rest[0]) != kind)
          no("corner2-other",
             "two blends meet beside an edge of the other kind");
        else
          addCorner({v, {mine[0], blended[0]}, rest[0]});
        if (n <= 3)
          for (const int e : s.EdgesAt(v)) {
            const auto two = s.FacesOf(e);
            for (const int f : *two)
              if (BRepAdaptor_Surface(s.Face(f), false).GetType() !=
                  GeomAbs_Plane)
                no("corner-curved", "blends meet off three planes");
          }
        // Two blends each end where one alone would: on the third face.
        if (n == 3 || rest.size() != 1)
          continue;
        rest.push_back(blended[0]);
      }
      // An end: two more edges, on one face both supports run into.
      Run* run = nullptr;
      for (Run& x : runs)
        if (x.edge == mine[0])
          run = &x;
      if (rest.size() != 2 || run == nullptr) {
        no("end-crowded", "an end's vertex has other than three edges");
        continue;
      }
      int face = -1, edgeA = -1, edgeB = -1;
      for (const int e : rest) {
        const auto two = s.FacesOf(e);
        for (const int f : *two) {
          if (f == run->faceA)
            edgeA = e;
          else if (f == run->faceB)
            edgeB = e;
          else
            face = f;
        }
      }
      if (face < 0 || edgeA < 0 || edgeB < 0 || edgeA == edgeB) {
        no("end-crowded", "an end's vertex has other than three faces");
        continue;
      }
      if (s.Convexity(edgeA) == 0 || s.Convexity(edgeB) == 0) {
        no("end-tangent", "a face runs on tangentially at the edge's end");
        continue;
      }
      const auto end = Support::Of(s.Face(face));
      if (!end) {
        no("end-curved", "the edge ends on neither a plane nor a cylinder");
        continue;
      }
      if (!simple)
        continue;
      TopoDS_Vertex a, b;
      TopExp::Vertices(run->shape, a, b);
      // By place: an edge's stored ends need not be its curve's in order.
      const gp_Pnt p = BRep_Tool::Pnt(v);
      const int k =
          run->Point(run->t0).Distance(p) < run->Point(run->t1).Distance(p) ? 0
                                                                            : 1;
      Run::End& at = run->ends[k];
      at = {true, v, face, *end, 1.0, edgeA, edgeB, false};
      // The side of the end's surface the edge comes from, a hundredth of
      // the edge in.
      const double t = k == 0 ? run->t0 + 0.01 * (run->t1 - run->t0)
                              : run->t1 - 0.01 * (run->t1 - run->t0);
      double h;
      gp_Vec n;
      if (!end->Eval(run->Point(t), h, n) || std::abs(h) < 1e-9) {
        no("end-tangent", "the edge ends along the end's surface");
        continue;
      }
      at.into = h > 0 ? 1.0 : -1.0;
    }
    if (simple)
      all.emplace_back(s, std::move(runs), r);
  }
  if (supports.size() > 0 &&
      (supports.count("plane") + supports.count("cylinder") != supports.size()))
    no("support", "a support that is neither a plane nor a cylinder");

  // The ball, then the ends and what stands in the way; the blends of a set
  // against one another.
  const bool closedForm = simple && against.empty();
  if (closedForm) {
    const auto runOf = [&](int e) -> Run* {
      for (Contour& c : all)
        for (Run& run : c.runs)
          if (run.edge == e)
            return &run;
      return nullptr;
    };
    for (Contour& c : all) {
      bool never = false;
      const auto fact = c.Roll(never);
      // Of an edge alone: in a chain the balls of the edges beside it may
      // meet, and the blend is there with this edge's face gone.
      if (never && c.runs.size() == 1)
        out.exists = Exists::No;
      if (fact)
        against.push_back(*fact);
    }
    // Where the balls stop, and how far from the vertex that reaches.
    std::vector<std::pair<gp_Pnt, double>> stops;
    for (const Corner& c : corners) {
      if (!against.empty())
        break;
      const gp_Pnt v = BRep_Tool::Pnt(c.v);
      if (c.third < 0) {
        // The point r from all three planes.
        std::vector<Support> planes;
        for (const int e : c.blended)
          for (const Support& p : {runOf(e)->a, runOf(e)->b})
            if (std::none_of(planes.begin(), planes.end(),
                             [&](const Support& q) {
                               return q.dir.IsEqual(p.dir, 1e-9);
                             }))
              planes.push_back(p);
        const double sigma = runOf(c.blended[0])->sigma;
        const gp_Vec n0(planes[0].dir), n1(planes[1].dir),
            n2(planes.size() > 2 ? gp_Vec(planes[2].dir) : gp_Vec());
        const double det = n0.Dot(n1.Crossed(n2));
        if (planes.size() != 3 || std::abs(det) < 1e-6) {
          no("corner-flat", "a corner's planes are too near one line");
          break;
        }
        const gp_Vec to = (n1.Crossed(n2) + n2.Crossed(n0) + n0.Crossed(n1)) *
                          (-sigma * r / det);
        const gp_Pnt centre = v.Translated(to);
        for (const int e : c.blended) {
          Run& run = *runOf(e);
          const gp_Vec along = Leaving(run.shape, c.v);
          if (to.Dot(along) < kClear * run.setback) {
            no("corner-flat", "a corner's ball stops past its vertex");
            break;
          }
          const int k =
              run.Point(run.t0).Distance(v) < run.Point(run.t1).Distance(v) ? 0
                                                                            : 1;
          Support section;
          section.at = centre;
          section.dir = gp_Dir(along);
          run.ends[k] = {true, c.v, -1, section, 1.0, -1, -1, true};
        }
        stops.emplace_back(v, to.Magnitude());
      } else {
        // Both reach the third edge at one height, so the two surfaces'
        // seam ends there; else a third face joins the corner.
        double height[2] = {0, 0}, reach = 0;
        for (int q = 0; q < 2; q++) {
          const Run& run = *runOf(c.blended[static_cast<size_t>(q)]);
          const int k = run.ends[0].open && run.ends[0].v.IsSame(c.v) ? 0 : 1;
          for (int side = 0; side < 2; side++) {
            const auto at = all[0].AtEnd(run, k, side);
            if (!at) {
              no("end", "the blend does not reach the end's surface");
              break;
            }
            reach = std::max(reach, at->Distance(v));
            if ((side == 0 ? run.ends[k].edgeA : run.ends[k].edgeB) == c.third)
              height[q] = at->Distance(v);
          }
        }
        if (std::abs(height[0] - height[1]) > 1e-6 * reach)
          no("corner2-uneven", "two blends reach the third edge apart");
        // Their contact curves cross on the face they share, no further
        // out than both setbacks together.
        stops.emplace_back(v, 2.0 * reach);
      }
    }
    // Every run is left something between its ends.
    for (const Contour& c : all)
      for (const Run& run : c.runs)
        if (against.empty() && run.ends[0].open && run.ends[1].open) {
          bool left = false;
          constexpr int kN = 64;
          for (int i = 0; i <= kN && !left; i++) {
            const auto at = run.At(run.t0 + (run.t1 - run.t0) * i / kN, r);
            left =
                at && !Contour::PastEnd(run, at->centre, kClear * run.setback);
          }
          if (!left)
            no("overflow", "an edge is shorter than its blend's two ends");
        }
    for (const Contour& c : all)
      if (against.empty())
        if (const auto fact = c.Check())
          against.push_back(*fact);
    for (const Contour& c : all)
      for (const Contour& d : all)
        if (&c != &d)
          for (const Run& x : c.runs)
            for (const Run& y : d.runs)
              if (against.empty() && c.CrossedBy(x, y, stops))
                no("meet", "two blends meet across a face");
    if (against.empty())
      out.exists = Exists::Yes;
  }

  std::string kind = contours.size() > 1 ? "several"
                     : chainAny          ? "chain"
                     : closedAny         ? "rim"
                                         : "edge";
  for (const auto& [n, word] : {std::pair{3, " corner3"}, {2, " corner2"}})
    if (std::any_of(corners.begin(), corners.end(), [&](const Corner& c) {
          return static_cast<int>(c.blended.size()) == n;
        }))
      kind += word;
  if (unpicked)
    kind += " unpicked-tangent";
  out.cls = Joined(supports) + " " +
            (convex && concave ? "mixed"
             : convex          ? "convex"
             : concave         ? "concave"
                               : "tangent") +
            " " + kind;
  std::set<std::string> said;
  for (const Reject& x : against) {
    if (said.insert(x.word).second)
      out.cls += " " + x.word;
    if (out.why.empty())
      out.why = x.why;
  }
  // Only where nothing at all is against it: a set of the right surfaces
  // whose contact curves could not be followed is not claimed for the class.
  out.v1 = out.exists == Exists::Yes && !unpicked;
  return out;
}

} // namespace blendscore
