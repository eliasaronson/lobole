// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/Opening.h"

#include "cad/Integrate.h"
#include "cad/NonDestructiveBoolean.h"

#include <clipper2/clipper.h>

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepGProp.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GCPnts_TangentialDeflection.hxx>
#include <GProp_GProps.hxx>
#include <IntCurvesFace_ShapeIntersector.hxx>
#include <Poly_Triangulation.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax2.hxx>
#include <gp_Lin.hxx>
#include <gp_Pln.hxx>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <numbers>

namespace opening {

namespace {

constexpr double kPi = std::numbers::pi;
// Clipper's decimal places: a hundredth of a micron.
constexpr int kPrecision = 5;
// Points round an ellipse: its outline and its smallest circle are taken
// from this many, which leaves the circle within R (1 - cos(pi/N)) of the
// curve -- under half a micron on a 10 mm one -- and is added back.
constexpr int kEllipsePoints = 360;
// What a circle's polygon may be off the circle it stands for, as a share of
// its radius, where a circle is merged with another outline.
constexpr double kChordShare = 2e-4;

// How near a part's overlap with the panel is to a wall's face that it
// reaches.
constexpr double kReachMm = 1e-4;

std::string Fmt(double v) {
  char buf[32];
  std::snprintf(buf, sizeof buf, "%.4g", v);
  return buf;
}

glm::dvec3 V(const gp_Pnt& p) { return {p.X(), p.Y(), p.Z()}; }
glm::dvec3 V(const gp_Dir& d) { return {d.X(), d.Y(), d.Z()}; }
gp_Pnt P(const glm::dvec3& v) { return {v.x, v.y, v.z}; }

Clipper2Lib::PathD ToClip(const Path& p) {
  Clipper2Lib::PathD out;
  out.reserve(p.size());
  for (const glm::dvec2& q : p)
    out.emplace_back(q.x, q.y);
  return out;
}
Clipper2Lib::PathsD ToClip(const Paths& ps) {
  Clipper2Lib::PathsD out;
  for (const Path& p : ps)
    out.push_back(ToClip(p));
  return out;
}
Path FromClip(const Clipper2Lib::PathD& p) {
  Path out;
  out.reserve(p.size());
  for (const auto& q : p)
    out.emplace_back(q.x, q.y);
  return out;
}

double SignedArea(const Path& p) {
  double a = 0.0;
  for (size_t i = 0, n = p.size(); i < n; i++) {
    const glm::dvec2& u = p[i];
    const glm::dvec2& w = p[(i + 1) % n];
    a += u.x * w.y - w.x * u.y;
  }
  return a / 2.0;
}

Path Ccw(Path p) {
  if (SignedArea(p) < 0.0)
    std::reverse(p.begin(), p.end());
  return p;
}

// The convex hull (Andrew's monotone chain), counter-clockwise.
Path Hull(Path pts) {
  std::sort(pts.begin(), pts.end(),
            [](const glm::dvec2& a, const glm::dvec2& b) {
              return a.x < b.x || (a.x == b.x && a.y < b.y);
            });
  if (pts.size() < 3)
    return pts;
  const auto cross = [](const glm::dvec2& o, const glm::dvec2& a,
                        const glm::dvec2& b) {
    return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
  };
  Path h(2 * pts.size());
  size_t k = 0;
  for (size_t i = 0; i < pts.size(); i++) {
    while (k >= 2 && cross(h[k - 2], h[k - 1], pts[i]) <= 0.0)
      k--;
    h[k++] = pts[i];
  }
  for (size_t i = pts.size() - 1, t = k + 1; i-- > 0;) {
    while (k >= t && cross(h[k - 2], h[k - 1], pts[i]) <= 0.0)
      k--;
    h[k++] = pts[i];
  }
  h.resize(k - 1);
  return h;
}

// The smallest circle round `pts` (Welzl, iteratively, in the points'
// order: deterministic).
struct Circle2 {
  glm::dvec2 c{0.0};
  double r = -1.0;
  bool Holds(const glm::dvec2& p) const {
    return glm::length(p - c) <= r * (1.0 + 1e-12) + 1e-12;
  }
};
Circle2 Two(const glm::dvec2& a, const glm::dvec2& b) {
  return {(a + b) / 2.0, glm::length(a - b) / 2.0};
}
Circle2 Three(const glm::dvec2& a, const glm::dvec2& b, const glm::dvec2& c) {
  const double d =
      2.0 * (a.x * (b.y - c.y) + b.x * (c.y - a.y) + c.x * (a.y - b.y));
  if (std::abs(d) < 1e-18) {
    // collinear: the widest pair
    Circle2 best = Two(a, b);
    for (const Circle2& k : {Two(a, c), Two(b, c)})
      if (k.r > best.r)
        best = k;
    return best;
  }
  const double a2 = glm::dot(a, a), b2 = glm::dot(b, b), c2 = glm::dot(c, c);
  const glm::dvec2 o{
      (a2 * (b.y - c.y) + b2 * (c.y - a.y) + c2 * (a.y - b.y)) / d,
      (a2 * (c.x - b.x) + b2 * (a.x - c.x) + c2 * (b.x - a.x)) / d};
  return {o, glm::length(a - o)};
}
Circle2 Smallest(const Path& pts) {
  Circle2 c;
  for (size_t i = 0; i < pts.size(); i++) {
    if (c.r >= 0.0 && c.Holds(pts[i]))
      continue;
    c = {pts[i], 0.0};
    for (size_t j = 0; j < i; j++) {
      if (c.Holds(pts[j]))
        continue;
      c = Two(pts[i], pts[j]);
      for (size_t k = 0; k < j; k++)
        if (!c.Holds(pts[k]))
          c = Three(pts[i], pts[j], pts[k]);
    }
  }
  return c;
}

// A planar face's plane, its normal as the surface has it.
std::optional<gp_Pln> PlaneOf(const TopoDS_Face& f) {
  BRepAdaptor_Surface s(f, Standard_False);
  if (s.GetType() != GeomAbs_Plane)
    return std::nullopt;
  return s.Plane();
}

// A face's boundary in the plane's coordinates (outer wire first, then its
// holes), each wire discretized to well under its size, and its area.
void FaceOutline(const TopoDS_Face& f, const Plane& pl, Paths& out,
                 double& area) {
  out.clear();
  GProp_GProps g;
  BRepGProp::SurfaceProperties(f, g);
  area = std::abs(g.Mass());
  const TopoDS_Wire outer = BRepTools::OuterWire(f);
  std::vector<TopoDS_Wire> wires;
  if (!outer.IsNull())
    wires.push_back(outer);
  for (TopExp_Explorer ex(f, TopAbs_WIRE); ex.More(); ex.Next())
    if (!ex.Current().IsSame(outer))
      wires.push_back(TopoDS::Wire(ex.Current()));
  for (const TopoDS_Wire& w : wires) {
    Path p;
    for (BRepTools_WireExplorer we(w, f); we.More(); we.Next()) {
      const TopoDS_Edge& e = we.Current();
      if (BRep_Tool::Degenerated(e))
        continue;
      BRepAdaptor_Curve c(e);
      GCPnts_TangentialDeflection d(c, 0.05, 1e-3, 2);
      std::vector<glm::dvec2> pts;
      for (int i = 1; i <= d.NbPoints(); i++)
        pts.push_back(pl.To(V(d.Value(i))));
      if (we.Orientation() == TopAbs_REVERSED)
        std::reverse(pts.begin(), pts.end());
      for (size_t i = 0; i + 1 < pts.size(); i++) // the last starts the next
        p.push_back(pts[i]);
    }
    if (p.size() >= 3)
      out.push_back(p);
  }
}

// The ellipse a tube of radius `r` leaves on a plane it crosses at angle
// `cosT` (to the normal), centred at `c`, its long axis along `major`: `n`
// points round it, each pushed out by `grow` of its radius.
void Ellipse(const glm::dvec2& c, const glm::dvec2& major, double r,
             double cosT, int n, double grow, Path& out) {
  const glm::dvec2 minor{-major.y, major.x};
  const double a = r / cosT * grow, b = r * grow;
  for (int k = 0; k < n; k++) {
    const double phi = 2.0 * kPi * k / n;
    out.push_back(c + major * (a * std::cos(phi)) +
                  minor * (b * std::sin(phi)));
  }
}

// Every point where the line `a`-`b` meets the panel's boundary, by its
// arc length from `a` (plus `s0`), with the face it meets.
struct Hit {
  double s = 0.0;
  glm::dvec3 at{0.0};
  TopoDS_Face face;
};

void SegmentHits(IntCurvesFace_ShapeIntersector& inter, const glm::dvec3& a,
                 const glm::dvec3& b, double s0, std::vector<Hit>& out) {
  const glm::dvec3 d = b - a;
  const double len = glm::length(d);
  if (len < 1e-12)
    return;
  const glm::dvec3 u = d / len;
  inter.Perform(gp_Lin(P(a), gp_Dir(u.x, u.y, u.z)), 0.0, len);
  if (!inter.IsDone())
    return;
  for (int i = 1; i <= inter.NbPnt(); i++)
    out.push_back({s0 + inter.WParameter(i), V(inter.Pnt(i)), inter.Face(i)});
}

bool Inside(const TopoDS_Shape& solid, const glm::dvec3& p) {
  BRepClass3d_SolidClassifier c(solid, P(p), 1e-7);
  return c.State() == TopAbs_IN;
}

double Distance(const TopoDS_Shape& a, const TopoDS_Shape& b) {
  BRepExtrema_DistShapeShape d(a, b);
  return d.IsDone() ? d.Value() : std::numeric_limits<double>::infinity();
}

// The panel's crossings of one run (its branches' centrelines), or an error
// naming it.
// The bend `at` lies on, if any: within the sheet's band round its axis.
const Bend* BendAt(const Ask& ask, const glm::dvec3& at) {
  for (const Bend& b : ask.bends) {
    const glm::dvec3 d = glm::normalize(b.axisDir);
    const glm::dvec3 off = at - b.axisOrigin;
    const double r = glm::length(off - d * glm::dot(off, d));
    const double t =
        ask.sheetThicknessMm > 0.0 ? ask.sheetThicknessMm : b.radiusMm;
    if (r > b.radiusMm - 1e-3 && r < b.radiusMm + t + 1e-3)
      return &b;
  }
  return nullptr;
}

std::string AtBend(const Ask& ask, const std::string& what, const Bend& b) {
  return what + " crosses '" + ask.panelName + "' at the bend '" + b.name +
         "' (inside radius " + Fmt(b.radiusMm) +
         " mm): an opening is cut through a flat panel of the sheet, not a "
         "bend";
}

std::string RunCrossings(const Ask& ask, const Passing& p,
                         std::vector<Crossing>& out) {
  const TopoDS_Shape& panel = ask.panel.GetShape();
  Bnd_Box box;
  BRepBndLib::Add(panel, box);
  box.Enlarge(1e-3);
  IntCurvesFace_ShapeIntersector inter;
  inter.Load(panel, 1e-7);
  bool any = false;
  double nearest = std::numeric_limits<double>::infinity();
  for (const std::vector<glm::dvec3>& line : p.lines) {
    std::vector<Hit> hits;
    double s = 0.0;
    for (size_t i = 0; i + 1 < line.size(); i++) {
      const double len = glm::length(line[i + 1] - line[i]);
      Bnd_Box seg;
      seg.Add(P(line[i]));
      seg.Add(P(line[i + 1]));
      if (!seg.IsOut(box))
        SegmentHits(inter, line[i], line[i + 1], s, hits);
      s += len;
    }
    std::sort(hits.begin(), hits.end(),
              [](const Hit& x, const Hit& y) { return x.s < y.s; });
    // A hit at a sample both segments share is one hit.
    std::vector<Hit> unique;
    for (const Hit& h : hits)
      if (unique.empty() || h.s - unique.back().s > 1e-7)
        unique.push_back(h);
    // The stretches of the run inside the body: entered at one hit, left
    // at the next.
    for (size_t k = 0; k + 1 < unique.size(); k++) {
      const Hit& in = unique[k];
      const Hit& outHit = unique[k + 1];
      if (!Inside(panel, (in.at + outHit.at) / 2.0))
        continue;
      any = true;
      const glm::dvec3 run = outHit.at - in.at;
      const double runLen = glm::length(run);
      if (runLen < 1e-9)
        continue;
      const glm::dvec3 dir = run / runLen;
      const auto inPln = PlaneOf(in.face);
      const auto outPln = PlaneOf(outHit.face);
      if (!inPln || !outPln) {
        const glm::dvec3 mid = (in.at + outHit.at) / 2.0;
        if (const Bend* b = BendAt(ask, mid))
          return AtBend(ask, p.what, *b);
      }
      if (!inPln || !outPln)
        return p.what + " crosses '" + ask.panelName +
               "' through a face that is not flat, at (" + Fmt(in.at.x) + ", " +
               Fmt(in.at.y) + ", " + Fmt(in.at.z) +
               "): an opening is cut through a flat wall";
      glm::dvec3 n = V(inPln->Axis().Direction());
      if (glm::dot(n, dir) > 0.0)
        n = -n; // out of the body, against the run
      const glm::dvec3 nOut = V(outPln->Axis().Direction());
      if (std::abs(glm::dot(n, nOut)) < std::cos(kPi / 180.0))
        return p.what + " crosses '" + ask.panelName + "' at (" + Fmt(in.at.x) +
               ", " + Fmt(in.at.y) + ", " + Fmt(in.at.z) +
               ") where its two faces are not parallel: an opening is cut "
               "through a wall of even thickness";
      const double cosT = -glm::dot(dir, n);
      if (cosT < 1e-3)
        return p.what + " runs along '" + ask.panelName +
               "' rather than through it at (" + Fmt(in.at.x) + ", " +
               Fmt(in.at.y) + ", " + Fmt(in.at.z) + ")";
      Crossing c;
      c.through = p.through;
      c.what = p.what;
      c.shape = p.shape;
      c.thicknessMm = glm::dot(in.at - outHit.at, n);
      c.at = in.at;
      c.dir = dir;
      c.angleDeg = std::acos(std::clamp(cosT, -1.0, 1.0)) * 180.0 / kPi;
      c.plane.normal = n;
      c.plane.origin = in.at;
      glm::dvec3 x = V(inPln->Position().XDirection());
      x -= n * glm::dot(x, n);
      c.plane.xDir = glm::normalize(x);
      FaceOutline(in.face, c.plane, c.face, c.faceAreaMm2);
      // The tube between the faces: the ellipse it leaves on the entry
      // face, and the one on the exit carried back along the normal -- the
      // hull of the two is every point of it in the slab.
      const double r = p.radiusMm + ask.clearanceMm;
      const glm::dvec2 c0 = c.plane.To(in.at);
      const glm::dvec2 c1 = c.plane.To(outHit.at);
      const glm::dvec3 inPlane = dir - n * glm::dot(dir, n);
      glm::dvec2 major{1.0, 0.0};
      if (glm::length(inPlane) > 1e-12) {
        const glm::dvec3 m = glm::normalize(inPlane);
        major = glm::normalize(
            glm::dvec2(glm::dot(m, c.plane.xDir), glm::dot(m, c.plane.YDir())));
      }
      // The outline circumscribes it (each point pushed out by 1/cos of
      // half the step): a polygon inside the tube would leave less gap
      // than asked.
      const double grow = 1.0 / std::cos(kPi / kEllipsePoints);
      Path ring;
      Ellipse(c0, major, r, cosT, kEllipsePoints, grow, ring);
      Ellipse(c1, major, r, cosT, kEllipsePoints, grow, ring);
      c.region = {Hull(ring)};
      switch (p.shape) {
      case OpeningShape::Round: {
        if (glm::length(c1 - c0) < 1e-12 && std::abs(cosT - 1.0) < 1e-15) {
          c.shaped.circle = true;
          c.shaped.center = c0;
          c.shaped.radius = r; // square through: the disc itself
        } else {
          Path exact;
          Ellipse(c0, major, r, cosT, kEllipsePoints, 1.0, exact);
          Ellipse(c1, major, r, cosT, kEllipsePoints, 1.0, exact);
          const Circle2 sec = Smallest(Hull(exact));
          c.shaped.circle = true;
          c.shaped.center = sec.c;
          // the curve between two points stands out of the circle by no
          // more than this
          c.shaped.radius =
              sec.r + r / cosT * (1.0 - std::cos(kPi / kEllipsePoints));
        }
        break;
      }
      case OpeningShape::Outline:
        c.shaped.points = c.region.front();
        break;
      case OpeningShape::Rect: {
        // Each ellipse's extent along the plane's axes, exactly.
        const glm::dvec2 minor{-major.y, major.x};
        const double a = r / cosT, b = r;
        const double hx = std::hypot(a * major.x, b * minor.x);
        const double hy = std::hypot(a * major.y, b * minor.y);
        const glm::dvec2 lo = glm::min(c0, c1) - glm::dvec2(hx, hy);
        const glm::dvec2 hi = glm::max(c0, c1) + glm::dvec2(hx, hy);
        c.shaped.points = {lo, {hi.x, lo.y}, hi, {lo.x, hi.y}};
        break;
      }
      }
      out.push_back(std::move(c));
    }
    // How near it came, for the error when it does not cross.
    if (!any && line.size() >= 2) {
      BRepBuilderAPI_MakePolygon poly;
      for (const glm::dvec3& q : line)
        poly.Add(P(q));
      if (poly.IsDone())
        nearest = std::min(nearest, Distance(panel, poly.Wire()));
    }
  }
  if (!any)
    return p.what + " does not cross '" + ask.panelName + "': it passes " +
           Fmt(std::max(0.0, nearest - p.radiusMm)) + " mm from it";
  return {};
}

// The panel's thickness through `c`, a point of `piece`, the part's overlap
// with it: along each normal its flat faces have, the span to its boundary on
// either side; the thinnest the piece reaches a face of is the wall's. A
// span the piece is buried in is not what the part passes through: where a
// floor steps from one thickness to another no pair of faces bounds it there
// but the panel's own two ends. The face met on the + side is the one drawn
// on.
struct Slab {
  bool found = false;
  glm::dvec3 n{0.0}; // out of the face drawn on
  double thicknessMm = 0.0;
  glm::dvec3 on{0.0}; // c carried to that face
  TopoDS_Face face;
};
Slab SlabThrough(const TopoDS_Shape& panel, const TopoDS_Shape& piece,
                 const glm::dvec3& c) {
  std::vector<glm::dvec3> normals;
  for (TopExp_Explorer ex(panel, TopAbs_FACE); ex.More(); ex.Next())
    if (const auto pl = PlaneOf(TopoDS::Face(ex.Current()))) {
      const glm::dvec3 n = V(pl->Axis().Direction());
      if (std::none_of(normals.begin(), normals.end(),
                       [&](const glm::dvec3& m) {
                         return std::abs(glm::dot(m, n)) > 1.0 - 1e-9;
                       }))
        normals.push_back(n);
    }
  IntCurvesFace_ShapeIntersector inter;
  inter.Load(panel, 1e-7);
  Slab best;
  for (const glm::dvec3& n : normals) {
    double up = std::numeric_limits<double>::infinity(), down = up;
    TopoDS_Face upFace, downFace;
    inter.Perform(gp_Lin(P(c), gp_Dir(n.x, n.y, n.z)), -1e9, 1e9);
    if (!inter.IsDone())
      continue;
    for (int i = 1; i <= inter.NbPnt(); i++) {
      const double w = inter.WParameter(i);
      if (w >= 0.0 && w < up) {
        up = w;
        upFace = inter.Face(i);
      } else if (w < 0.0 && -w < down) {
        down = -w;
        downFace = inter.Face(i);
      }
    }
    if (upFace.IsNull() || downFace.IsNull())
      continue;
    const auto a = PlaneOf(upFace), b = PlaneOf(downFace);
    if (!a || !b ||
        std::abs(glm::dot(V(a->Axis().Direction()), n)) < 1.0 - 1e-9 ||
        std::abs(glm::dot(V(b->Axis().Direction()), n)) < 1.0 - 1e-9)
      continue;
    if (best.found && up + down >= best.thicknessMm)
      continue;
    if (Distance(piece, upFace) > kReachMm &&
        Distance(piece, downFace) > kReachMm)
      continue;
    best = {true, n, up + down, c + n * up, upFace};
  }
  return best;
}

// A solid's triangles as polygons in the plane (each counter-clockwise),
// united: its shadow along the normal.
Clipper2Lib::PathsD Shadow(const TopoDS_Shape& solid, const Plane& pl,
                           double deflection) {
  BRepBuilderAPI_Copy copy(solid); // meshed apart from the document's shape
  const TopoDS_Shape s = copy.Shape();
  BRepMesh_IncrementalMesh mesh(s, deflection, Standard_False, 0.2,
                                Standard_False);
  Clipper2Lib::PathsD tris;
  for (TopExp_Explorer ex(s, TopAbs_FACE); ex.More(); ex.Next()) {
    TopLoc_Location loc;
    const Handle(Poly_Triangulation) t =
        BRep_Tool::Triangulation(TopoDS::Face(ex.Current()), loc);
    if (t.IsNull())
      continue;
    const gp_Trsf tr = loc.Transformation();
    for (int i = 1; i <= t->NbTriangles(); i++) {
      int a, b, c;
      t->Triangle(i).Get(a, b, c);
      Path q = {pl.To(V(t->Node(a).Transformed(tr))),
                pl.To(V(t->Node(b).Transformed(tr))),
                pl.To(V(t->Node(c).Transformed(tr)))};
      if (std::abs(SignedArea(q)) < 1e-10)
        continue; // a wall along the normal casts none
      tris.push_back(ToClip(Ccw(std::move(q))));
    }
  }
  return Clipper2Lib::Union(tris, Clipper2Lib::FillRule::NonZero, kPrecision);
}

// The panel's crossings by one part's bodies, or an error naming it.
std::string PartCrossings(const Ask& ask, const Passing& p,
                          std::vector<Crossing>& out) {
  const TopoDS_Shape& panel = ask.panel.GetShape();
  bool touches = false;
  double nearest = std::numeric_limits<double>::infinity();
  bool any = false;
  for (const CADShape& body : p.bodies) {
    const TopoDS_Shape& b = body.GetShape();
    if (b.IsNull())
      continue;
    BRepAlgoAPI_Common common;
    if (!cad::BuildNonDestructive(common, b, panel) || common.Shape().IsNull())
      continue;
    std::vector<TopoDS_Shape> pieces;
    for (TopExp_Explorer ex(common.Shape(), TopAbs_SOLID); ex.More();
         ex.Next()) {
      if (cad::VolumeOf(ex.Current()) > 1e-9)
        pieces.push_back(ex.Current());
    }
    if (pieces.empty()) {
      const double d = Distance(b, panel);
      nearest = std::min(nearest, d);
      touches = touches || d < 1e-6;
      continue;
    }
    for (const TopoDS_Shape& piece : pieces) {
      const glm::dvec3 centre = cad::Integrate(piece).centerOfMass;
      const Slab slab = SlabThrough(panel, piece, centre);
      if (const Bend* b = !slab.found ? BendAt(ask, centre) : nullptr)
        return AtBend(ask, p.what, *b);
      if (!slab.found)
        return p.what + " passes through '" + ask.panelName + "' at (" +
               Fmt(centre.x) + ", " + Fmt(centre.y) + ", " + Fmt(centre.z) +
               ") where it is not a flat wall: an opening is cut through a "
               "wall with two flat faces";
      Plane pl;
      pl.normal = slab.n;
      pl.origin = slab.on;
      const auto fp = PlaneOf(slab.face);
      glm::dvec3 x = V(fp->Position().XDirection());
      x -= slab.n * glm::dot(x, slab.n);
      pl.xDir = glm::normalize(x);
      // What of the part lies between the two faces: the part cut by a box
      // as thick as the wall and wider than the part.
      Bnd_Box bb;
      BRepBndLib::Add(b, bb);
      double x0, y0, z0, x1, y1, z1;
      bb.Get(x0, y0, z0, x1, y1, z1);
      glm::dvec2 lo(std::numeric_limits<double>::infinity()), hi(-lo);
      for (int k = 0; k < 8; k++) {
        const glm::dvec2 q =
            pl.To({k & 1 ? x1 : x0, k & 2 ? y1 : y0, k & 4 ? z1 : z0});
        lo = glm::min(lo, q);
        hi = glm::max(hi, q);
      }
      lo -= glm::dvec2(1.0);
      hi += glm::dvec2(1.0);
      const glm::dvec3 corner = pl.From(lo) - slab.n * slab.thicknessMm;
      const gp_Ax2 ax(P(corner), gp_Dir(slab.n.x, slab.n.y, slab.n.z),
                      gp_Dir(pl.xDir.x, pl.xDir.y, pl.xDir.z));
      BRepPrimAPI_MakeBox slabBox(ax, hi.x - lo.x, hi.y - lo.y,
                                  slab.thicknessMm);
      BRepAlgoAPI_Common inSlab;
      if (!cad::BuildNonDestructive(inSlab, b, slabBox.Shape()) ||
          inSlab.Shape().IsNull())
        continue;
      // A mesh finer than the wall and the part: its chords are inside
      // curved faces by at most this, which the region is grown by.
      bool curved = false;
      for (TopExp_Explorer ex(inSlab.Shape(), TopAbs_FACE);
           ex.More() && !curved; ex.Next())
        curved = BRepAdaptor_Surface(TopoDS::Face(ex.Current())).GetType() !=
                 GeomAbs_Plane;
      const double deflection = std::clamp(
          std::min(slab.thicknessMm, glm::length(hi - lo)) / 50.0, 1e-3, 0.05);
      // A part of flat faces meshes exactly: nothing to grow by.
      const double chordGrowth = curved ? deflection : 0.0;
      const Clipper2Lib::PathsD shadow = Shadow(inSlab.Shape(), pl, deflection);
      // Each island of it is a crossing of its own.
      Clipper2Lib::PolyTreeD tree;
      Clipper2Lib::ClipperD clip(kPrecision);
      clip.AddSubject(shadow);
      clip.Execute(Clipper2Lib::ClipType::Union, Clipper2Lib::FillRule::NonZero,
                   tree);
      for (size_t i = 0; i < tree.Count(); i++) {
        const Clipper2Lib::PolyPathD& island = *tree[i];
        Clipper2Lib::PathsD section = {island.Polygon()};
        for (size_t h = 0; h < island.Count(); h++)
          section.push_back(island[h]->Polygon());
        const Clipper2Lib::PathsD grown = Clipper2Lib::InflatePaths(
            section, ask.clearanceMm + chordGrowth,
            Clipper2Lib::JoinType::Round, Clipper2Lib::EndType::Polygon, 2.0,
            kPrecision, 1e-3);
        if (grown.empty())
          continue;
        any = true;
        Crossing c;
        c.through = p.through;
        c.what = p.what;
        c.shape = p.shape;
        c.plane = pl;
        c.thicknessMm = slab.thicknessMm;
        // Only the outer boundary: what is inside it passes too.
        Path outer;
        for (const auto& path : grown)
          if (Clipper2Lib::Area(path) > 0.0 &&
              (outer.empty() ||
               Clipper2Lib::Area(path) > std::abs(SignedArea(outer))))
            outer = FromClip(path);
        if (outer.empty())
          continue;
        // The round joins are drawn within a micron inside their arcs.
        const Clipper2Lib::PathsD safe = Clipper2Lib::InflatePaths(
            {ToClip(outer)}, 1e-3, Clipper2Lib::JoinType::Miter,
            Clipper2Lib::EndType::Polygon, 2.0, kPrecision);
        if (!safe.empty())
          outer = FromClip(safe.front());
        outer = Ccw(std::move(outer));
        c.region = {outer};
        glm::dvec2 mid(0.0);
        for (const glm::dvec2& q : outer)
          mid += q;
        mid /= static_cast<double>(outer.size());
        c.at = pl.From(mid);
        FaceOutline(slab.face, pl, c.face, c.faceAreaMm2);
        switch (p.shape) {
        case OpeningShape::Round: {
          const Circle2 sec = Smallest(Hull(outer));
          c.shaped.circle = true;
          c.shaped.center = sec.c;
          c.shaped.radius = sec.r;
          break;
        }
        case OpeningShape::Outline:
          c.shaped.points = outer;
          break;
        case OpeningShape::Rect: {
          glm::dvec2 l(std::numeric_limits<double>::infinity()), h(-l);
          for (const glm::dvec2& q : outer) {
            l = glm::min(l, q);
            h = glm::max(h, q);
          }
          c.shaped.points = {l, {h.x, l.y}, h, {l.x, h.y}};
          break;
        }
        }
        out.push_back(std::move(c));
      }
    }
  }
  if (any)
    return {};
  if (touches)
    return p.what + " touches '" + ask.panelName +
           "' but does not pass through it";
  if (std::isinf(nearest))
    for (const CADShape& body : p.bodies)
      if (!body.GetShape().IsNull())
        nearest = std::min(nearest, Distance(body.GetShape(), panel));
  return p.what + " does not cross '" + ask.panelName + "': it is " +
         Fmt(nearest) + " mm from it";
}

double SegGap(const glm::dvec2& p, const glm::dvec2& a, const glm::dvec2& b) {
  const glm::dvec2 d = b - a;
  const double l2 = glm::dot(d, d);
  const double t =
      l2 > 0.0 ? std::clamp(glm::dot(p - a, d) / l2, 0.0, 1.0) : 0.0;
  return glm::length(p - (a + d * t));
}

bool SegsCross(const glm::dvec2& a, const glm::dvec2& b, const glm::dvec2& c,
               const glm::dvec2& d) {
  const auto orient = [](const glm::dvec2& o, const glm::dvec2& p,
                         const glm::dvec2& q) {
    const double v = (p.x - o.x) * (q.y - o.y) - (p.y - o.y) * (q.x - o.x);
    return (v > 0.0) - (v < 0.0);
  };
  return orient(a, b, c) * orient(a, b, d) < 0 &&
         orient(c, d, a) * orient(c, d, b) < 0;
}

} // namespace

const char* ShapeName(OpeningShape s) {
  switch (s) {
  case OpeningShape::Round:
    return "round";
  case OpeningShape::Outline:
    return "outline";
  case OpeningShape::Rect:
    return "rect";
  }
  return "round";
}

std::optional<OpeningShape> ShapeFromName(const std::string& s) {
  if (s == "round")
    return OpeningShape::Round;
  if (s == "outline")
    return OpeningShape::Outline;
  if (s == "rect")
    return OpeningShape::Rect;
  return std::nullopt;
}

std::string ShapeNames() { return "'round', 'outline' or 'rect'"; }

const char* AllowanceName(OpeningAllowanceKind k) {
  switch (k) {
  case OpeningAllowanceKind::Grommet:
    return "grommet";
  case OpeningAllowanceKind::EdgeTrim:
    return "edge_trim";
  }
  return "grommet";
}

std::optional<OpeningAllowanceKind> AllowanceFromName(const std::string& s) {
  if (s == "grommet")
    return OpeningAllowanceKind::Grommet;
  if (s == "edge_trim")
    return OpeningAllowanceKind::EdgeTrim;
  return std::nullopt;
}

std::string AllowanceNames() { return "'grommet' or 'edge_trim'"; }

std::string AllowanceProblem(const OpeningAllowance& a) {
  if ((a.part != 0) == a.mm.has_value())
    return "an allowance names the grommet seated in the hole (`part`) or "
           "states what the trim adds to the clearance (`mm`), one of them";
  if (a.part != 0 && a.kind != OpeningAllowanceKind::Grommet)
    return std::string("a part seated in the hole is a grommet's: an ") +
           AllowanceName(a.kind) + " states `mm`";
  if (a.mm && !(std::isfinite(*a.mm) && *a.mm >= 0.0))
    return "an allowance's mm is 0 or more";
  return {};
}

Solved Build(const Ask& ask) {
  Solved out;
  if (ask.panel.GetShape().IsNull()) {
    out.error = "'" + ask.panelName + "' has no body to cut";
    return out;
  }
  try {
    for (const Passing& p : ask.passing) {
      const std::string why = p.bodies.empty()
                                  ? RunCrossings(ask, p, out.crossings)
                                  : PartCrossings(ask, p, out.crossings);
      if (!why.empty()) {
        out.error = why;
        out.crossings.clear();
        return out;
      }
    }
  } catch (const Standard_Failure& e) {
    out.error = std::string("the kernel failed finding where it crosses '") +
                ask.panelName + "': " + e.GetMessageString();
    out.crossings.clear();
  }
  return out;
}

Path LoopPath(const Loop& l) {
  if (!l.circle)
    return Ccw(l.points);
  // Circumscribed, the chords within kChordShare of the radius.
  const int n = std::max(
      16, static_cast<int>(std::ceil(kPi / std::acos(1.0 - kChordShare))));
  const double r = l.radius / std::cos(kPi / n);
  Path p;
  p.reserve(static_cast<size_t>(n));
  for (int k = 0; k < n; k++) {
    const double a = 2.0 * kPi * k / n;
    p.emplace_back(l.center.x + r * std::cos(a), l.center.y + r * std::sin(a));
  }
  return p;
}

double PathGap(const Path& a, const Path& b) {
  if (a.empty() || b.empty())
    return std::numeric_limits<double>::infinity();
  double best = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < a.size(); i++) {
    const glm::dvec2& a0 = a[i];
    const glm::dvec2& a1 = a[(i + 1) % a.size()];
    for (size_t j = 0; j < b.size(); j++) {
      const glm::dvec2& b0 = b[j];
      const glm::dvec2& b1 = b[(j + 1) % b.size()];
      if (SegsCross(a0, a1, b0, b1))
        return 0.0;
      best = std::min({best, SegGap(a0, b0, b1), SegGap(a1, b0, b1),
                       SegGap(b0, a0, a1), SegGap(b1, a0, a1)});
    }
  }
  return best;
}

namespace {

bool SamePlane(const Plane& a, const Plane& b) {
  return glm::dot(a.normal, b.normal) > 1.0 - 1e-9 &&
         std::abs(glm::dot(b.origin - a.origin, a.normal)) < 1e-6;
}

// `l`, drawn on `from`, on the coplanar `to`.
Loop Carried(const Loop& l, const Plane& from, const Plane& to) {
  Loop out = l;
  if (l.circle)
    out.center = to.To(from.From(l.center));
  for (glm::dvec2& q : out.points)
    q = to.To(from.From(q));
  return out;
}

bool PathInside(const Path& inner, const Path& outer) {
  // every point of `inner` inside `outer`, and no edges crossing
  for (const glm::dvec2& q : inner)
    if (Clipper2Lib::PointInPolygon(Clipper2Lib::PointD(q.x, q.y),
                                    ToClip(outer)) ==
        Clipper2Lib::PointInPolygonResult::IsOutside)
      return false;
  return PathGap(inner, outer) > 0.0;
}

} // namespace

Merged Merge(const std::vector<Placed>& placed) {
  Merged out;
  // Group by plane, in the order the crossings come.
  struct Group {
    Plane plane;
    std::vector<size_t> members; // into placed
  };
  std::vector<Group> groups;
  for (size_t i = 0; i < placed.size(); i++) {
    const Crossing& c = *placed[i].crossing;
    auto g = std::find_if(groups.begin(), groups.end(), [&](const Group& x) {
      return SamePlane(x.plane, c.plane);
    });
    if (g == groups.end()) {
      groups.push_back({c.plane, {}});
      g = groups.end() - 1;
    }
    g->members.push_back(i);
  }
  // One per opening and face it is cut on.
  std::map<std::pair<uint64_t, size_t>, Outline> byOpening;
  std::vector<std::pair<uint64_t, size_t>> order;
  for (const Group& g : groups) {
    Cut cut;
    cut.plane = g.plane;
    const size_t n = g.members.size();
    std::vector<Loop> loops(n);
    std::vector<Path> paths(n);
    std::vector<double> webs(n);
    for (size_t k = 0; k < n; k++) {
      const Placed& pl = placed[g.members[k]];
      loops[k] = Carried(pl.crossing->shaped, pl.crossing->plane, g.plane);
      paths[k] = LoopPath(loops[k]);
      webs[k] =
          pl.minWebMm > 0.0 ? pl.minWebMm : 2.0 * pl.crossing->thicknessMm;
      cut.depthMm = std::max(cut.depthMm, pl.crossing->thicknessMm);
    }
    // Union-find over outlines nearer than the larger of their webs.
    std::vector<size_t> parent(n);
    for (size_t k = 0; k < n; k++)
      parent[k] = k;
    const auto find = [&](size_t x) {
      while (parent[x] != x)
        x = parent[x] = parent[parent[x]];
      return x;
    };
    for (size_t a = 0; a < n; a++)
      for (size_t b = a + 1; b < n; b++)
        if (PathGap(paths[a], paths[b]) < std::max(webs[a], webs[b]) ||
            PathInside(paths[a], paths[b]) || PathInside(paths[b], paths[a]))
          parent[find(a)] = find(b);
    std::map<size_t, std::vector<size_t>> clusters;
    for (size_t k = 0; k < n; k++)
      clusters[find(k)].push_back(k);
    // In the order of their first member, so the loops come out the same
    // for the same crossings.
    std::vector<std::vector<size_t>> ordered;
    for (auto& [root, members] : clusters)
      ordered.push_back(members);
    std::sort(ordered.begin(), ordered.end(), [](const auto& x, const auto& y) {
      return x.front() < y.front();
    });
    for (const std::vector<size_t>& members : ordered) {
      std::vector<size_t> loopIdx;
      if (members.size() == 1) {
        loopIdx.push_back(cut.loops.size());
        cut.loops.push_back(loops[members.front()]);
      } else {
        // Closed over the web: each grown by half of it, united, and
        // shrunk back, so what lay between them is cut too.
        double web = 0.0;
        for (const size_t k : members)
          web = std::max(web, webs[k]);
        Clipper2Lib::PathsD grown;
        for (const size_t k : members) {
          const auto g1 = Clipper2Lib::InflatePaths(
              {ToClip(paths[k])}, web / 2.0 + 1e-3,
              Clipper2Lib::JoinType::Round, Clipper2Lib::EndType::Polygon, 2.0,
              kPrecision, 1e-4);
          grown.insert(grown.end(), g1.begin(), g1.end());
        }
        const auto united = Clipper2Lib::Union(
            grown, Clipper2Lib::FillRule::NonZero, kPrecision);
        const auto closed = Clipper2Lib::InflatePaths(
            united, -web / 2.0, Clipper2Lib::JoinType::Round,
            Clipper2Lib::EndType::Polygon, 2.0, kPrecision, 1e-4);
        for (const auto& path : closed)
          if (Clipper2Lib::Area(path) > 0.0) { // outers only
            Loop l;
            l.points = Ccw(FromClip(path));
            loopIdx.push_back(cut.loops.size());
            cut.loops.push_back(std::move(l));
          }
      }
      for (const size_t k : members) {
        const uint64_t id = placed[g.members[k]].opening;
        if (std::find(cut.openings.begin(), cut.openings.end(), id) ==
            cut.openings.end())
          cut.openings.push_back(id);
        const std::pair<uint64_t, size_t> key{id, out.cuts.size()};
        auto [it, fresh] = byOpening.try_emplace(key);
        if (fresh) {
          it->second.opening = id;
          it->second.cut = out.cuts.size();
          order.push_back(key);
        }
        for (const size_t li : loopIdx)
          if (std::find(it->second.loops.begin(), it->second.loops.end(), li) ==
              it->second.loops.end())
            it->second.loops.push_back(li);
      }
    }
    std::sort(cut.openings.begin(), cut.openings.end());
    out.cuts.push_back(std::move(cut));
  }
  for (const auto& key : order)
    out.outlines.push_back(byOpening.at(key));
  return out;
}

Measured Measure(const Merged& merged, const Outline& o, const Crossing& any) {
  Measured m;
  if (o.cut >= merged.cuts.size())
    return m;
  const Cut& cut = merged.cuts[o.cut];
  std::vector<Path> mine;
  for (const size_t li : o.loops)
    if (li < cut.loops.size())
      mine.push_back(LoopPath(cut.loops[li]));
  for (const size_t li : o.loops)
    if (li < cut.loops.size()) {
      const Loop& l = cut.loops[li];
      m.areaMm2 +=
          l.circle ? kPi * l.radius * l.radius : std::abs(SignedArea(l.points));
    }
  // The face, in the cut's plane.
  Paths face;
  for (const Path& p : any.face) {
    Path q;
    for (const glm::dvec2& x : p)
      q.push_back(cut.plane.To(any.plane.From(x)));
    face.push_back(std::move(q));
  }
  if (!face.empty()) {
    double web = std::numeric_limits<double>::infinity();
    for (const Path& p : mine) {
      if (!PathInside(p, face.front()))
        m.notch = true;
      web = std::min(web, PathGap(p, face.front()));
    }
    m.webToEdgeMm = m.notch ? 0.0 : web;
    // every outline on the face, as much of it as is on the face
    Clipper2Lib::PathsD all;
    for (const Loop& l : cut.loops)
      all.push_back(ToClip(LoopPath(l)));
    const auto united =
        Clipper2Lib::Union(all, Clipper2Lib::FillRule::NonZero, kPrecision);
    const auto onFace = Clipper2Lib::Intersect(
        united, ToClip(face), Clipper2Lib::FillRule::EvenOdd, kPrecision);
    if (any.faceAreaMm2 > 0.0)
      m.openFraction = std::abs(Clipper2Lib::Area(onFace)) / any.faceAreaMm2;
  }
  for (size_t li = 0; li < cut.loops.size(); li++) {
    if (std::find(o.loops.begin(), o.loops.end(), li) != o.loops.end())
      continue;
    const Path other = LoopPath(cut.loops[li]);
    for (const Path& p : mine) {
      const double g = PathGap(p, other);
      if (!m.webToOtherMm || g < *m.webToOtherMm)
        m.webToOtherMm = g;
    }
  }
  return m;
}

std::optional<double> GapAt(const Crossing& c, const Passing& p,
                            const CADShape& built) {
  const TopoDS_Shape& panel = built.GetShape();
  if (panel.IsNull())
    return std::nullopt;
  try {
    // The panel near the crossing: its box in the plane grown by the
    // wall, from a wall outside the face to a wall past the far one.
    glm::dvec2 lo(std::numeric_limits<double>::infinity()), hi(-lo);
    for (const Path& r : c.region)
      for (const glm::dvec2& q : r) {
        lo = glm::min(lo, q);
        hi = glm::max(hi, q);
      }
    const double margin = c.thicknessMm + 1.0;
    lo -= glm::dvec2(margin);
    hi += glm::dvec2(margin);
    const glm::dvec3 corner =
        c.plane.From(lo) - c.plane.normal * (2.0 * c.thicknessMm + 1.0);
    const glm::dvec3& n = c.plane.normal;
    const gp_Ax2 ax(P(corner), gp_Dir(n.x, n.y, n.z),
                    gp_Dir(c.plane.xDir.x, c.plane.xDir.y, c.plane.xDir.z));
    BRepPrimAPI_MakeBox box(ax, hi.x - lo.x, hi.y - lo.y,
                            3.0 * c.thicknessMm + 2.0);
    BRepAlgoAPI_Common nearPanel;
    if (!cad::BuildNonDestructive(nearPanel, panel, box.Shape()) ||
        nearPanel.Shape().IsNull())
      return std::nullopt;
    double best = std::numeric_limits<double>::infinity();
    if (p.bodies.empty()) {
      // The run's tube, straight along its direction through the wall and a
      // wall either side.
      const double len =
          c.thicknessMm / std::max(1e-3, glm::dot(c.dir, -n)) + 2.0 * margin;
      const glm::dvec3 base = c.at - c.dir * margin;
      BRepPrimAPI_MakeCylinder tube(
          gp_Ax2(P(base), gp_Dir(c.dir.x, c.dir.y, c.dir.z)), p.radiusMm, len);
      BRepAlgoAPI_Common clash;
      if (cad::BuildNonDestructive(clash, tube.Shape(), nearPanel.Shape()) &&
          !clash.Shape().IsNull()) {
        if (cad::VolumeOf(clash.Shape()) > 1e-9)
          return 0.0;
      }
      best = Distance(tube.Shape(), nearPanel.Shape());
    } else {
      for (const CADShape& b : p.bodies) {
        if (b.GetShape().IsNull())
          continue;
        BRepAlgoAPI_Common clash;
        if (cad::BuildNonDestructive(clash, b.GetShape(), nearPanel.Shape()) &&
            !clash.Shape().IsNull()) {
          if (cad::VolumeOf(clash.Shape()) > 1e-9)
            return 0.0;
        }
        best = std::min(best, Distance(b.GetShape(), nearPanel.Shape()));
      }
    }
    if (std::isinf(best))
      return std::nullopt;
    return best;
  } catch (const Standard_Failure&) {
    return std::nullopt;
  }
}

namespace {
bool Near(const glm::dvec3& a, const glm::dvec3& b, double tol) {
  return glm::length(a - b) <= tol;
}
bool Near(const glm::dvec2& a, const glm::dvec2& b, double tol) {
  return glm::length(a - b) <= tol;
}
} // namespace

bool SameCuts(const std::vector<Cut>& a, const std::vector<Cut>& b,
              double tolMm) {
  if (a.size() != b.size())
    return false;
  for (size_t i = 0; i < a.size(); i++) {
    const Cut& x = a[i];
    const Cut& y = b[i];
    if (x.openings != y.openings || x.loops.size() != y.loops.size() ||
        std::abs(x.depthMm - y.depthMm) > tolMm ||
        !Near(x.plane.origin, y.plane.origin, tolMm) ||
        glm::dot(x.plane.normal, y.plane.normal) < 1.0 - 1e-9 ||
        glm::dot(x.plane.xDir, y.plane.xDir) < 1.0 - 1e-9)
      return false;
    for (size_t k = 0; k < x.loops.size(); k++) {
      const Loop& l = x.loops[k];
      const Loop& m = y.loops[k];
      if (l.circle != m.circle || l.points.size() != m.points.size())
        return false;
      if (l.circle && (!Near(l.center, m.center, tolMm) ||
                       std::abs(l.radius - m.radius) > tolMm))
        return false;
      for (size_t j = 0; j < l.points.size(); j++)
        if (!Near(l.points[j], m.points[j], tolMm))
          return false;
    }
  }
  return true;
}

namespace {

glm::dvec2 Centroid(const Path& p) {
  glm::dvec2 c(0.0);
  for (const glm::dvec2& q : p)
    c += q;
  return p.empty() ? c : c / static_cast<double>(p.size());
}

Path CarriedPath(const Path& p, const Plane& from, const Plane& to) {
  Path out;
  out.reserve(p.size());
  for (const glm::dvec2& q : p)
    out.push_back(to.To(from.From(q)));
  return out;
}

bool SameLoop(const Loop& a, const Loop& b) {
  if (a.circle != b.circle)
    return false;
  if (a.circle)
    return glm::length(a.center - b.center) < 1e-6 &&
           std::abs(a.radius - b.radius) < 1e-6;
  if (a.points.size() != b.points.size())
    return false;
  for (size_t i = 0; i < a.points.size(); i++)
    if (glm::length(a.points[i] - b.points[i]) >= 1e-6)
      return false;
  return true;
}

} // namespace

United Unite(const std::vector<std::vector<Crossing>>& poses) {
  United out;
  // The crossings by face plane, the standing pose's first.
  struct Face {
    Plane plane;
    std::vector<std::pair<size_t, size_t>> members; // (pose, index)
  };
  std::vector<Face> faces;
  for (size_t p = 0; p < poses.size(); p++)
    for (size_t i = 0; i < poses[p].size(); i++) {
      const Crossing& c = poses[p][i];
      auto f = std::find_if(faces.begin(), faces.end(), [&](const Face& x) {
        return SamePlane(x.plane, c.plane);
      });
      if (f == faces.end()) {
        faces.push_back({c.plane, {}});
        f = faces.end() - 1;
      }
      f->members.push_back({p, i});
    }
  for (const Face& face : faces) {
    // Every region on this face, in its plane's coordinates.
    std::map<std::pair<size_t, size_t>, Path> region;
    for (const auto& m : face.members) {
      const Crossing& c = poses[m.first][m.second];
      Path outer;
      for (const Path& r : c.region)
        if (outer.empty() ||
            std::abs(SignedArea(r)) > std::abs(SignedArea(outer)))
          outer = r;
      region[m] = Ccw(CarriedPath(outer, c.plane, face.plane));
    }
    Clipper2Lib::PathsD all;
    for (const auto& [m, path] : region)
      all.push_back(ToClip(path));
    // Each sample's region swept to the next sample's: the nearest of its
    // crossings on this face, along the step between their centres.
    for (const auto& a : face.members) {
      if (a.first == 0 || a.first + 1 >= poses.size())
        continue;
      const Path& ra = region.at(a);
      const glm::dvec2 ca = Centroid(ra);
      const Path* nearest = nullptr;
      double best = std::numeric_limits<double>::infinity();
      for (const auto& b : face.members)
        if (b.first == a.first + 1) {
          const double d = glm::length(Centroid(region.at(b)) - ca);
          if (d < best) {
            best = d;
            nearest = &region.at(b);
          }
        }
      if (nearest == nullptr || best < 1e-9)
        continue;
      const glm::dvec2 step = Centroid(*nearest) - ca;
      const Clipper2Lib::PathD line = {Clipper2Lib::PointD(0.0, 0.0),
                                       Clipper2Lib::PointD(step.x, step.y)};
      const Clipper2Lib::PathsD swept =
          Clipper2Lib::MinkowskiSum(ToClip(ra), line, false, kPrecision);
      all.insert(all.end(), swept.begin(), swept.end());
    }
    const Clipper2Lib::PathsD united =
        Clipper2Lib::Union(all, Clipper2Lib::FillRule::NonZero, kPrecision);
    // One crossing per island: its outer boundary (what is inside it would
    // fall out).
    std::vector<Path> islands;
    for (const auto& path : united)
      if (Clipper2Lib::Area(path) > 0.0)
        islands.push_back(Ccw(FromClip(path)));
    std::vector<std::vector<std::pair<size_t, size_t>>> held(islands.size());
    for (const auto& m : face.members) {
      const glm::dvec2 c = Centroid(region.at(m));
      size_t at = 0;
      double best = std::numeric_limits<double>::infinity();
      for (size_t k = 0; k < islands.size(); k++) {
        const auto inside = Clipper2Lib::PointInPolygon(
            Clipper2Lib::PointD(c.x, c.y), ToClip(islands[k]));
        const double d = inside == Clipper2Lib::PointInPolygonResult::IsOutside
                             ? PathGap(region.at(m), islands[k]) + 1.0
                             : 0.0;
        if (d < best) {
          best = d;
          at = k;
        }
      }
      if (!islands.empty())
        held[at].push_back(m);
    }
    for (size_t k = 0; k < islands.size(); k++) {
      if (held[k].empty())
        continue;
      std::sort(held[k].begin(), held[k].end());
      const Crossing& rep =
          poses[held[k].front().first][held[k].front().second];
      // Drawn on the representative's own plane, where its face outline is.
      Crossing c = rep;
      const Path island = CarriedPath(islands[k], face.plane, rep.plane);
      c.region = {island};
      bool still = true;
      for (const auto& m : held[k]) {
        const Crossing& x = poses[m.first][m.second];
        c.thicknessMm = std::max(c.thicknessMm, x.thicknessMm);
        c.angleDeg = std::max(c.angleDeg, x.angleDeg);
        still = still &&
                SameLoop(Carried(x.shaped, x.plane, rep.plane), rep.shaped);
      }
      if (!still) { // something moved on this face: shaped round the union
        c.shaped = Loop{};
        switch (rep.shape) {
        case OpeningShape::Round: {
          const Circle2 sec = Smallest(Hull(island));
          c.shaped.circle = true;
          c.shaped.center = sec.c;
          c.shaped.radius = sec.r;
          break;
        }
        case OpeningShape::Outline:
          c.shaped.points = island;
          break;
        case OpeningShape::Rect: {
          glm::dvec2 l(std::numeric_limits<double>::infinity()), h(-l);
          for (const glm::dvec2& q : island) {
            l = glm::min(l, q);
            h = glm::max(h, q);
          }
          c.shaped.points = {l, {h.x, l.y}, h, {l.x, h.y}};
          break;
        }
        }
      }
      out.crossings.push_back(std::move(c));
      out.from.push_back(std::move(held[k]));
    }
  }
  return out;
}

} // namespace opening
