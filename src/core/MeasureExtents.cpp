// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/MeasureExtents.h"

#include "cad/NonDestructiveBoolean.h"
#include "common/Logger.h"
#include "core/mesh/Slice.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRep_Tool.hxx>
#include <GCPnts_TangentialDeflection.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_TShape.hxx>
#include <gp_Ax3.hxx>
#include <gp_Pln.hxx>
#include <gp_Quaternion.hxx>
#include <gp_Trsf.hxx>

#include <Eigen/Dense>
#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <numbers>

namespace Measure {

namespace {

double Cross(const glm::dvec2& o, const glm::dvec2& a, const glm::dvec2& b) {
  return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
}

// Andrew's monotone chain: the hull counter-clockwise, no collinear points.
std::vector<glm::dvec2> Hull(std::vector<glm::dvec2> p) {
  std::sort(p.begin(), p.end(), [](const glm::dvec2& a, const glm::dvec2& b) {
    return a.x < b.x || (a.x == b.x && a.y < b.y);
  });
  p.erase(std::unique(p.begin(), p.end()), p.end());
  if (p.size() < 3)
    return p;
  std::vector<glm::dvec2> h(2 * p.size());
  size_t k = 0;
  for (const glm::dvec2& q : p) {
    while (k >= 2 && Cross(h[k - 2], h[k - 1], q) <= 0.0)
      k--;
    h[k++] = q;
  }
  for (size_t i = p.size() - 1, t = k + 1; i-- > 0;) {
    while (k >= t && Cross(h[k - 2], h[k - 1], p[i]) <= 0.0)
      k--;
    h[k++] = p[i];
  }
  h.resize(k - 1);
  return h;
}

// The angle of a line (not a ray) in [0, 180) degrees from +x.
double LineAngleDeg(const glm::dvec2& d) {
  double a = std::atan2(d.y, d.x) * 180.0 / std::numbers::pi;
  while (a < 0.0)
    a += 180.0;
  while (a >= 180.0)
    a -= 180.0;
  if (a > 180.0 - 1e-9)
    a = 0.0;
  return a;
}

// The rectangle with one side along unit `e`, round `hull`.
Rect2 RectAlong(const std::vector<glm::dvec2>& hull, const glm::dvec2& e) {
  const glm::dvec2 f(-e.y, e.x);
  double a0 = std::numeric_limits<double>::max(), a1 = -a0, b0 = a0, b1 = -a0;
  for (const glm::dvec2& q : hull) {
    const double a = glm::dot(q, e), b = glm::dot(q, f);
    a0 = std::min(a0, a);
    a1 = std::max(a1, a);
    b0 = std::min(b0, b);
    b1 = std::max(b1, b);
  }
  Rect2 r;
  const double se = a1 - a0, sf = b1 - b0;
  r.center = e * (0.5 * (a0 + a1)) + f * (0.5 * (b0 + b1));
  r.longDir = se >= sf ? e : f;
  r.length = std::max(se, sf);
  r.width = std::min(se, sf);
  r.angleDeg = LineAngleDeg(r.longDir);
  return r;
}

} // namespace

std::optional<Rect2> MinAreaRect(const std::vector<glm::dvec2>& points,
                                 double tieRelative) {
  if (points.empty())
    return std::nullopt;
  const std::vector<glm::dvec2> hull = Hull(points);
  if (hull.size() == 1) {
    Rect2 r;
    r.center = hull[0];
    return r;
  }
  // Every hull edge's direction is a candidate: the smallest rectangle has a
  // side along one of them.
  std::vector<Rect2> candidates;
  const size_t n = hull.size() == 2 ? 1 : hull.size();
  for (size_t i = 0; i < n; i++) {
    const glm::dvec2 d = hull[(i + 1) % hull.size()] - hull[i];
    const double len = glm::length(d);
    if (!(len > 0.0))
      continue;
    candidates.push_back(RectAlong(hull, d / len));
  }
  if (candidates.empty())
    return std::nullopt;
  double best = std::numeric_limits<double>::max();
  double scale = 0.0;
  for (const Rect2& r : candidates) {
    best = std::min(best, r.length * r.width);
    scale = std::max(scale, r.length * r.length);
  }
  // A tie is within `tieRelative` of the smallest area, or of the squared
  // length for a flat outline (a segment, whose every area is ~0).
  const double tie = tieRelative * std::max(best, 1e-12 * scale);
  const Rect2* pick = nullptr;
  double pickKey = 0.0;
  for (const Rect2& r : candidates) {
    if (r.length * r.width > best + tie)
      continue;
    // A square's long side is either side: the smaller angle modulo 90.
    const bool square = r.length - r.width <= 1e-9 * std::max(r.length, 1e-12);
    const double key = square ? std::fmod(r.angleDeg, 90.0) : r.angleDeg;
    if (pick == nullptr || key < pickKey - 1e-9) {
      pick = &r;
      pickKey = key;
    }
  }
  Rect2 out = *pick;
  if (out.length - out.width <= 1e-9 * std::max(out.length, 1e-12) &&
      out.angleDeg >= 90.0) {
    out.longDir = glm::dvec2(out.longDir.y, -out.longDir.x);
    out.angleDeg = LineAngleDeg(out.longDir);
  }
  return out;
}

std::string InPlaneDirection(const glm::dvec3& direction,
                             const glm::dvec3& normal, glm::dvec3& out) {
  if (!std::isfinite(direction.x) || !std::isfinite(direction.y) ||
      !std::isfinite(direction.z))
    return "direction must be three finite numbers [x, y, z]";
  const double len = glm::length(direction);
  if (!(len > 0.0))
    return "direction is zero: give a vector [x, y, z] lying in (or across) "
           "the section plane";
  const glm::dvec3 n = glm::normalize(normal);
  const glm::dvec3 in = direction - n * glm::dot(direction, n);
  if (glm::length(in) <= 1e-6 * len)
    return "direction is along the plane's normal, so it has no extent in "
           "the cut: give a direction lying in the section plane";
  out = glm::normalize(in);
  return "";
}

std::optional<SectionExtents>
SectionExtentsOf(const std::vector<Body>& bodies, const glm::dvec3& origin,
                 const glm::dvec3& normal,
                 const std::optional<glm::dvec3>& direction) {
  if (!(glm::length(normal) > 0.0))
    return std::nullopt;
  const glm::dvec3 n = glm::normalize(normal);
  std::vector<glm::dvec3> pts;
  // A mesh body's slice, open or closed: its outline is its extent either
  // way, though only a closed one adds area.
  for (const Body& b : bodies) {
    if (!b.IsMesh() || b.reference)
      continue;
    for (const mesh::SlicePolyline& l :
         mesh::Slice(*b.mesh, origin, n).polylines)
      pts.insert(pts.end(), l.points.begin(), l.points.end());
  }
  // A B-Rep's section edges, sampled finely: the plane as a face larger
  // than the bodies, sectioned without writing to either.
  double chord = 0.0;
  glm::dvec3 lo(std::numeric_limits<double>::max()), hi(-lo);
  bool any = false;
  for (const Body& b : bodies) {
    if (b.IsMesh() || b.shape.GetShape().IsNull())
      continue;
    glm::dvec3 bl, bh;
    if (!BodyBounds(b, bl, bh))
      continue;
    lo = glm::min(lo, bl);
    hi = glm::max(hi, bh);
    any = true;
  }
  if (any) {
    const double diag = glm::length(hi - lo);
    chord = std::max(diag * 1e-6, 1e-7);
    const glm::dvec3 mid = 0.5 * (lo + hi);
    const glm::dvec3 c = mid - n * glm::dot(mid - origin, n);
    const double half = diag + 1.0;
    glm::dvec3 u, v;
    mesh::PlaneAxes(n, u, v);
    const gp_Pln pln(gp_Ax3(gp_Pnt(c.x, c.y, c.z), gp_Dir(n.x, n.y, n.z),
                            gp_Dir(u.x, u.y, u.z)));
    try {
      const TopoDS_Face face =
          BRepBuilderAPI_MakeFace(pln, -half, half, -half, half).Face();
      for (const Body& b : bodies) {
        if (b.IsMesh() || b.shape.GetShape().IsNull())
          continue;
        BRepAlgoAPI_Section sec;
        sec.Approximation(Standard_False);
        sec.ComputePCurveOn1(Standard_False);
        sec.ComputePCurveOn2(Standard_False);
        if (!cad::BuildNonDestructive(sec, b.shape.GetShape(), face) ||
            sec.Shape().IsNull())
          continue;
        for (TopExp_Explorer e(sec.Shape(), TopAbs_EDGE); e.More(); e.Next()) {
          const TopoDS_Edge& edge = TopoDS::Edge(e.Current());
          if (BRep_Tool::Degenerated(edge))
            continue;
          BRepAdaptor_Curve curve(edge);
          GCPnts_TangentialDeflection d(curve, 0.05, chord, 2);
          for (int i = 1; i <= d.NbPoints(); i++) {
            const gp_Pnt p = d.Value(i);
            pts.emplace_back(p.X(), p.Y(), p.Z());
          }
        }
      }
    } catch (const Standard_Failure& e) {
      LOG_ERROR("Section extents failed: {}", e.GetMessageString()
                                                  ? e.GetMessageString()
                                                  : "OpenCASCADE failure");
      return std::nullopt;
    }
  }
  if (pts.empty())
    return std::nullopt;
  SectionExtents out;
  mesh::PlaneAxes(n, out.u, out.v);
  out.chordMm = any ? chord : 0.0;
  const glm::dvec3 o = origin;
  std::vector<glm::dvec2> flat;
  flat.reserve(pts.size());
  for (const glm::dvec3& p : pts)
    flat.emplace_back(glm::dot(p - o, out.u), glm::dot(p - o, out.v));
  const std::optional<Rect2> r = MinAreaRect(flat);
  if (!r)
    return std::nullopt;
  out.length = r->length;
  out.width = r->width;
  out.angleDeg = r->angleDeg;
  out.longAxis = glm::normalize(out.u * r->longDir.x + out.v * r->longDir.y);
  out.center = o + out.u * r->center.x + out.v * r->center.y;
  if (direction) {
    glm::dvec3 d;
    if (!InPlaneDirection(*direction, n, d).empty())
      return out; // the caller checks it first
    const glm::dvec3 across = glm::cross(n, d);
    double a0 = std::numeric_limits<double>::max(), a1 = -a0, b0 = a0, b1 = -a0;
    for (const glm::dvec3& p : pts) {
      const double a = glm::dot(p, d), b = glm::dot(p, across);
      a0 = std::min(a0, a);
      a1 = std::max(a1, a);
      b0 = std::min(b0, b);
      b1 = std::max(b1, b);
    }
    out.along = SectionExtents::Along{d, a1 - a0, b1 - b0};
  }
  return out;
}

namespace {

// A B-Rep body's tessellation vertices, for the rectangle that settles a
// degenerate box's axes -- remembered by the TShape (held, so its address
// cannot be recycled under the entry) and its location, as the located-box
// memo is, because a round pin asks every time mass_properties does.
struct PointsEntry {
  opencascade::handle<TopoDS_TShape> tshape;
  gp_Trsf loc;
  std::shared_ptr<const std::vector<glm::dvec3>> points;
};
std::mutex g_pointsMutex;
std::vector<PointsEntry> g_points; // most recent last
constexpr size_t kPointsEntries = 64;

bool SameTrsf(const gp_Trsf& a, const gp_Trsf& b) {
  for (int r = 1; r <= 3; r++)
    for (int c = 1; c <= 4; c++)
      if (a.Value(r, c) != b.Value(r, c))
        return false;
  return true;
}

std::shared_ptr<const std::vector<glm::dvec3>> BrepPoints(const Body& b) {
  const TopoDS_Shape& s = b.shape.GetShape();
  const gp_Trsf loc = s.Location().Transformation();
  {
    std::lock_guard<std::mutex> lock(g_pointsMutex);
    for (size_t i = 0; i < g_points.size(); i++)
      if (g_points[i].tshape == s.TShape() && SameTrsf(g_points[i].loc, loc)) {
        PointsEntry e = g_points[i];
        g_points.erase(g_points.begin() + static_cast<long>(i));
        g_points.push_back(e);
        return e.points;
      }
  }
  auto pts = std::make_shared<std::vector<glm::dvec3>>();
  glm::dvec3 lo, hi;
  if (BodyBounds(b, lo, hi)) {
    const double defl = std::max(glm::length(hi - lo) * 2e-3, 1e-4);
    const CADShape::Mesh m = b.shape.GenerateMeshDetached(defl);
    pts->reserve(m.vertices.size());
    for (const auto& v : m.vertices)
      pts->emplace_back(v.position);
  }
  std::lock_guard<std::mutex> lock(g_pointsMutex);
  if (g_points.size() >= kPointsEntries)
    g_points.erase(g_points.begin());
  g_points.push_back({s.TShape(), loc, pts});
  return pts;
}

// Every point of the pieces, placed: what a degenerate box's rectangle is
// taken round.
std::vector<glm::dvec3> PointsOf(const std::vector<BoxPiece>& pieces) {
  std::vector<glm::dvec3> out;
  for (const BoxPiece& p : pieces) {
    if (p.body == nullptr)
      continue;
    if (p.body->IsMesh()) {
      for (const glm::dvec3& q : p.body->mesh->positions)
        out.push_back(glm::dvec3(p.world * glm::dvec4(q, 1.0)));
    } else if (!p.body->shape.GetShape().IsNull()) {
      for (const glm::dvec3& q : *BrepPoints(*p.body))
        out.push_back(glm::dvec3(p.world * glm::dvec4(q, 1.0)));
    }
  }
  return out;
}

// The two axes at right angles to `a` that the smallest rectangle round
// `points` (seen along `a`) lies along, and that rectangle's area. Angles
// are measured from the world axis nearest the plane (X, then Y, then Z
// on a tie), so equal rectangles answer the same pair.
std::pair<std::array<glm::dvec3, 2>, double>
OutlineAxes(const std::vector<glm::dvec3>& points, const glm::dvec3& a) {
  glm::dvec3 ref(0.0);
  double most = -1.0;
  for (int k = 0; k < 3; k++) {
    glm::dvec3 w(0.0);
    w[k] = 1.0;
    const glm::dvec3 in = w - a * glm::dot(w, a);
    if (glm::length(in) > most + 1e-9) {
      most = glm::length(in);
      ref = in;
    }
  }
  const glm::dvec3 u = glm::normalize(ref), v = glm::cross(a, u);
  std::vector<glm::dvec2> flat;
  flat.reserve(points.size());
  for (const glm::dvec3& p : points)
    flat.emplace_back(glm::dot(p, u), glm::dot(p, v));
  // Within 1e-3: a tessellated circle's rectangles differ by its facets.
  const std::optional<Rect2> r = MinAreaRect(flat, 1e-3);
  if (!r)
    return {{u, v}, 0.0};
  const glm::dvec3 e = glm::normalize(u * r->longDir.x + v * r->longDir.y);
  return {{e, glm::cross(a, e)}, r->length * r->width};
}

// The extents of `points` along three axes.
glm::dvec3 SpanAlong(const std::vector<glm::dvec3>& points,
                     const std::array<glm::dvec3, 3>& axes) {
  glm::dvec3 lo(std::numeric_limits<double>::max()), hi(-lo);
  for (const glm::dvec3& p : points)
    for (int k = 0; k < 3; k++) {
      const double t = glm::dot(p, axes[k]);
      lo[k] = std::min(lo[k], t);
      hi[k] = std::max(hi[k], t);
    }
  return hi - lo;
}

// The sign that makes an axis's largest component positive, so the same
// axes read the same way each time.
glm::dvec3 Canonical(glm::dvec3 a) {
  int k = 0;
  for (int i = 1; i < 3; i++)
    if (std::abs(a[i]) > std::abs(a[k]) + 1e-12)
      k = i;
  return a[k] < 0.0 ? -a : a;
}

} // namespace

BoxPiece PieceOf(const Body& body, const BodyMass& mass,
                 const glm::dmat4& world) {
  BoxPiece p;
  p.body = &body;
  p.world = world;
  p.volume = mass.volume;
  p.centre = mass.centerOfMass;
  for (int r = 0; r < 3; r++)
    for (int c = 0; c < 3; c++)
      p.inertia[c][r] = mass.inertia[r][c];
  return p;
}

std::optional<OwnAxesBox> OwnAxesBoxOf(const std::vector<BoxPiece>& pieces) {
  // The second moment of the volume, Σ ∫ r rᵀ dV about the common centre,
  // from each piece's inertia (I = tr(C) E - C, so C = tr(I)/2 E - I) moved
  // into the world and shifted by the parallel axis rule.
  double volume = 0.0;
  glm::dvec3 moment(0.0);
  for (const BoxPiece& p : pieces) {
    if (p.body == nullptr || !(p.volume > 0.0))
      continue;
    volume += p.volume;
    moment += p.volume * glm::dvec3(p.world * glm::dvec4(p.centre, 1.0));
  }
  if (!(volume > 0.0))
    return std::nullopt;
  const glm::dvec3 centre = moment / volume;
  Eigen::Matrix3d C = Eigen::Matrix3d::Zero();
  for (const BoxPiece& p : pieces) {
    if (p.body == nullptr || !(p.volume > 0.0))
      continue;
    const glm::dmat3 R(p.world);
    const double tr = p.inertia[0][0] + p.inertia[1][1] + p.inertia[2][2];
    const glm::dmat3 own = glm::dmat3(0.5 * tr) - p.inertia;
    const glm::dmat3 w = R * own * glm::transpose(R);
    const glm::dvec3 d =
        glm::dvec3(p.world * glm::dvec4(p.centre, 1.0)) - centre;
    for (int r = 0; r < 3; r++)
      for (int c = 0; c < 3; c++)
        C(r, c) += w[c][r] + p.volume * d[r] * d[c];
  }
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(C);
  if (eig.info() != Eigen::Success)
    return std::nullopt;
  // Largest moment first: the long axis.
  std::array<glm::dvec3, 3> axes;
  std::array<double, 3> lambda;
  for (int k = 0; k < 3; k++) {
    const auto col = eig.eigenvectors().col(2 - k);
    axes[k] = glm::normalize(glm::dvec3(col(0), col(1), col(2)));
    lambda[k] = eig.eigenvalues()(2 - k);
  }
  const double tol = kDegenerateMoments * std::max(lambda[0], 1e-300);
  const bool eq01 = lambda[0] - lambda[1] <= tol;
  const bool eq12 = lambda[1] - lambda[2] <= tol;
  OwnAxesBox box;
  box.axesFrom = "inertia";
  if (eq01 || eq12) {
    const std::vector<glm::dvec3> pts = PointsOf(pieces);
    if (!pts.empty()) {
      if (eq01 && eq12) {
        // No axis of its own: the world axis whose box is smallest, Z
        // first, then Y, then X on a tie.
        double best = std::numeric_limits<double>::max();
        for (int k : {2, 1, 0}) {
          glm::dvec3 a(0.0);
          a[k] = 1.0;
          const auto [uv, area] = OutlineAxes(pts, a);
          const std::array<glm::dvec3, 3> trial{a, uv[0], uv[1]};
          const glm::dvec3 s = SpanAlong(pts, trial);
          const double vol = s.x * s.y * s.z;
          if (vol < best * (1.0 - 1e-6)) {
            best = vol;
            axes = trial;
          }
        }
        box.axesFrom = "world_and_outline";
      } else {
        // One axis is the body's (the odd moment out); the two in the
        // plane of the equal pair are the outline's.
        const glm::dvec3 a = eq01 ? axes[2] : axes[0];
        const auto [uv, area] = OutlineAxes(pts, a);
        axes = {a, uv[0], uv[1]};
        box.axesFrom = "inertia_and_outline";
      }
    }
  }
  axes[2] = glm::normalize(glm::cross(axes[0], axes[1])); // right-handed
  axes[1] = glm::cross(axes[2], axes[0]);
  // Measured along them, exactly: a B-Rep's tight box in the box's frame
  // (the located-box memo keeps it for the next ask), a mesh's vertices.
  glm::dmat3 toBox(1.0); // world -> box: rows are the axes
  for (int r = 0; r < 3; r++)
    for (int c = 0; c < 3; c++)
      toBox[c][r] = axes[r][c];
  //
  // The B-Rep pieces turned into the frame first, and their boxes warmed
  // together: bounded one after another on this thread, a part of forty
  // cells or a car of three thousand bodies waited for each in turn
  // (CADShape::WarmTightBoxes bounds them on every core, the same boxes).
  const auto turned = [&](const BoxPiece& p) {
    const glm::dmat4 xf = glm::dmat4(toBox) * p.world;
    const glm::dquat qn = glm::normalize(glm::quat_cast(glm::dmat3(xf)));
    gp_Trsf t;
    t.SetRotation(gp_Quaternion(qn.x, qn.y, qn.z, qn.w));
    t.SetTranslationPart(gp_Vec(xf[3][0], xf[3][1], xf[3][2]));
    return CADShape(p.body->shape.GetShape().Moved(TopLoc_Location(t)));
  };
  std::vector<CADShape> breps;
  breps.reserve(pieces.size());
  for (const BoxPiece& p : pieces)
    if (p.body != nullptr && !p.body->IsMesh() &&
        !p.body->shape.GetShape().IsNull())
      breps.push_back(turned(p));
  {
    std::vector<const CADShape*> cold;
    cold.reserve(breps.size());
    for (const CADShape& s : breps)
      cold.push_back(&s);
    CADShape::WarmTightBoxes(cold);
  }
  size_t nextBrep = 0;
  glm::dvec3 lo(std::numeric_limits<double>::max()), hi(-lo);
  bool any = false;
  for (const BoxPiece& p : pieces) {
    if (p.body == nullptr)
      continue;
    const glm::dmat4 xf = glm::dmat4(toBox) * p.world;
    if (p.body->IsMesh()) {
      for (const glm::dvec3& q : p.body->mesh->positions) {
        const glm::dvec3 w = glm::dvec3(xf * glm::dvec4(q, 1.0));
        lo = glm::min(lo, w);
        hi = glm::max(hi, w);
        any = true;
      }
      continue;
    }
    if (p.body->shape.GetShape().IsNull())
      continue;
    glm::dvec3 bl, bh;
    breps[nextBrep++].GetBoundingBox(bl, bh, /*tight=*/true);
    lo = glm::min(lo, bl);
    hi = glm::max(hi, bh);
    any = true;
  }
  if (!any)
    return std::nullopt;
  const glm::dvec3 span = hi - lo, mid = 0.5 * (lo + hi);
  box.center = glm::transpose(toBox) * mid;
  std::array<int, 3> order{0, 1, 2};
  std::stable_sort(order.begin(), order.end(),
                   [&](int a, int b) { return span[a] > span[b]; });
  for (int k = 0; k < 3; k++) {
    box.size[k] = span[order[k]];
    box.axes[k] = Canonical(axes[order[k]]);
  }
  return box;
}

} // namespace Measure
