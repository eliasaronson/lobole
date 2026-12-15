// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/ContactFollower.h"

#include "cad/CADKernel.h"
#include "cad/CurveSample.h"
#include "cad/NonDestructiveBoolean.h"
#include "core/Angles.h"
#include "core/AssemblyLoopSolve.h"
#include "core/Conventions.h"
#include "core/Document.h"
#include "core/MassProps.h"
#include "core/io/Serialization.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepLProp_CLProps.hxx>
#include <Bnd_Box.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Pln.hxx>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <list>
#include <map>
#include <mutex>
#include <numeric>
#include <vector>

namespace contact {

namespace {

constexpr double kPi = angles::kPi;
constexpr double kTwoPi = angles::kTwoPi;

glm::dvec2 J(glm::dvec2 v) { return {-v.y, v.x}; }
glm::dvec2 Rot(double a, glm::dvec2 v) {
  const double c = std::cos(a), s = std::sin(a);
  return {c * v.x - s * v.y, s * v.x + c * v.y};
}
double Wrap2Pi(double a) {
  a = std::fmod(a, kTwoPi);
  return a < 0.0 ? a + kTwoPi : a;
}

std::string Num(double v) {
  char b[48];
  std::snprintf(b, sizeof b, "%.4g", v);
  return b;
}

// Where segment p0-p1 meets the circle |x - c| = r: up to two points.
int CircleSegment(glm::dvec2 c, double r, glm::dvec2 p0, glm::dvec2 p1,
                  glm::dvec2 out[2]) {
  const glm::dvec2 d = p1 - p0, f = p0 - c;
  const double A = glm::dot(d, d);
  if (A < 1e-30)
    return 0;
  const double B = 2.0 * glm::dot(f, d);
  const double C = glm::dot(f, f) - r * r;
  const double disc = B * B - 4.0 * A * C;
  if (disc < 0.0)
    return 0;
  const double sq = std::sqrt(disc);
  int n = 0;
  for (double l : {(-B - sq) / (2.0 * A), (-B + sq) / (2.0 * A)}) {
    if (l < 0.0 || l > 1.0)
      continue;
    if (n == 1 && sq == 0.0)
      break;
    out[n++] = p0 + l * d;
  }
  return n;
}

// The distance range from c to segment p0-p1.
std::pair<double, double> SegmentRange(glm::dvec2 c, glm::dvec2 p0,
                                       glm::dvec2 p1) {
  const glm::dvec2 d = p1 - p0;
  const double l2 = glm::dot(d, d);
  double t = l2 > 0.0 ? glm::dot(c - p0, d) / l2 : 0.0;
  t = std::clamp(t, 0.0, 1.0);
  const double lo = glm::length(p0 + t * d - c);
  const double hi = std::max(glm::length(p0 - c), glm::length(p1 - c));
  return {lo, hi};
}

struct Candidate {
  double q = 0.0;
  glm::dvec2 point{0.0};
  bool camEdge = false; // a follower vertex on a cam segment (else the reverse)
  int camA = 0, camB = 0; // the cam segment, or the cam vertex (camA)
  int folA = 0, folB = 0; // the follower vertex (folA), or its segment
  double lambda = 0.0;    // along whichever is the segment
  double lever = 1.0;     // q to distance at the point
};

// Signed radius at a contact: + convex toward the other body.
double SignedRadius(double radius, glm::dvec2 centre, glm::dvec2 p,
                    glm::dvec2 nTowardOther) {
  if (radius <= 0.0)
    return 0.0;
  // Convex when the centre lies on the body's own side, away from the other.
  return glm::dot(centre - p, nTowardOther) < 0.0 ? radius : -radius;
}

} // namespace

Outline SectionOutline(const TopoDS_Shape& shape, double z, double deflection,
                       std::string* why) {
  Outline o;
  const double half = 1e5;
  const TopoDS_Face plane =
      BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(0.0, 0.0, z), gp_Dir(0, 0, 1)),
                              -half, half, -half, half)
          .Face();
  // With the p-curves asked for, the section's tolerance is checked
  // against them; without, OCCT projects points of every curve onto the
  // body's faces, a grid search each, and a cut took ~0.2 s instead of ~10 ms
  // on a cam's swept flank (docs/performance/README.md#contact-sections).
  BRepAlgoAPI_Section sec;
  sec.Approximation(Standard_True);
  sec.ComputePCurveOn1(Standard_True);
  sec.ComputePCurveOn2(Standard_True);
  if (!cad::BuildNonDestructive(sec, shape, plane) || sec.Shape().IsNull()) {
    if (why)
      *why = "sectioning it across the cam's axis failed";
    return o;
  }
  o.lo = glm::dvec2(std::numeric_limits<double>::infinity());
  o.hi = -o.lo;
  for (TopExp_Explorer ex(sec.Shape(), TopAbs_EDGE); ex.More(); ex.Next()) {
    const TopoDS_Edge e = TopoDS::Edge(ex.Current());
    BRepAdaptor_Curve c(e);
    const std::vector<cad::CurveSample> params =
        cad::SampleCurve(c, deflection);
    if (params.size() < 2)
      continue;
    const int first = static_cast<int>(o.pts.size());
    for (size_t i = 0; i < params.size(); i++) {
      const double u = params[i].u;
      BRepLProp_CLProps props(c, u, 2, 1e-9);
      const gp_Pnt p = props.Value();
      o.pts.push_back({p.X(), p.Y()});
      double radius = 0.0;
      glm::dvec2 centre{p.X(), p.Y()};
      if (props.IsTangentDefined()) {
        const double k = props.Curvature();
        if (k > 1e-12) {
          gp_Pnt cc;
          props.CentreOfCurvature(cc);
          radius = 1.0 / k;
          centre = {cc.X(), cc.Y()};
        }
      }
      o.radius.push_back(radius);
      o.centre.push_back(centre);
      glm::dvec2 tan{0.0};
      if (props.IsTangentDefined()) {
        gp_Dir td;
        props.Tangent(td);
        tan = glm::normalize(glm::dvec2(td.X(), td.Y()));
      }
      o.tangent.push_back(tan);
      o.lo = glm::min(o.lo, o.pts.back());
      o.hi = glm::max(o.hi, o.pts.back());
      if (i > 0)
        o.segs.push_back({static_cast<int>(o.pts.size()) - 2,
                          static_cast<int>(o.pts.size()) - 1});
    }
    (void)first;
  }
  if (o.segs.empty()) {
    if (why)
      *why = "the plane across the cam's axis misses it";
    o.pts.clear();
  }
  FindLoops(o);
  return o;
}

void FindLoops(Outline& o) {
  const size_t n = o.pts.size();
  std::vector<int> parent(n);
  std::iota(parent.begin(), parent.end(), 0);
  const auto find = [&](int x) {
    while (parent[x] != x)
      x = parent[x] = parent[parent[x]];
    return x;
  };
  const auto join = [&](int a, int b) { parent[find(a)] = find(b); };
  for (const auto& [a, b] : o.segs)
    join(a, b);
  // Coincident points: a grid of cells the merge distance wide, each point
  // compared with its own cell and the neighbours.
  const double eps = std::max(1e-7 * o.Size(), 1e-12);
  std::map<std::pair<long long, long long>, std::vector<int>> grid;
  const auto cell = [&](glm::dvec2 p) {
    return std::pair{static_cast<long long>(std::floor(p.x / eps)),
                     static_cast<long long>(std::floor(p.y / eps))};
  };
  for (size_t i = 0; i < n; i++) {
    const auto [cx, cy] = cell(o.pts[i]);
    for (long long dx = -1; dx <= 1; dx++)
      for (long long dy = -1; dy <= 1; dy++) {
        const auto it = grid.find({cx + dx, cy + dy});
        if (it == grid.end())
          continue;
        for (int j : it->second)
          if (glm::length(o.pts[j] - o.pts[i]) <= eps)
            join(int(i), j);
      }
    grid[{cx, cy}].push_back(int(i));
  }
  std::map<int, int> number;
  o.loop.assign(n, 0);
  for (size_t i = 0; i < n; i++) {
    const int r = find(int(i));
    const auto it = number.try_emplace(r, int(number.size())).first;
    o.loop[i] = it->second;
  }
}

Outline OnlyLoops(const Outline& o, const std::vector<int>& keep, bool except) {
  Outline out;
  std::vector<int> index(o.pts.size(), -1);
  const auto kept = [&](int i) {
    const bool in =
        std::find(keep.begin(), keep.end(), o.loop[i]) != keep.end();
    return in != except;
  };
  out.lo = glm::dvec2(std::numeric_limits<double>::infinity());
  out.hi = -out.lo;
  for (size_t i = 0; i < o.pts.size(); i++) {
    if (!kept(int(i)))
      continue;
    index[i] = int(out.pts.size());
    out.pts.push_back(o.pts[i]);
    out.radius.push_back(o.radius[i]);
    out.centre.push_back(o.centre[i]);
    out.tangent.push_back(o.tangent[i]);
    out.loop.push_back(o.loop[i]);
    out.lo = glm::min(out.lo, o.pts[i]);
    out.hi = glm::max(out.hi, o.pts[i]);
  }
  for (const auto& [a, b] : o.segs)
    if (index[a] >= 0 && index[b] >= 0)
      out.segs.push_back({index[a], index[b]});
  if (out.pts.empty())
    out.lo = out.hi = glm::dvec2(0.0);
  return out;
}

Outline UnrolledOutline(const TopoDS_Shape& shape, double radius, double theta0,
                        double deflection, bool copies, std::string* why) {
  Outline o;
  // A cylinder just taller than the body: a vast face sections a small
  // body badly.
  Bnd_Box box;
  BRepBndLib::Add(shape, box);
  if (box.IsVoid()) {
    if (why)
      *why = "it has no extent";
    return o;
  }
  double x0, y0, z0, x1, y1, z1;
  box.Get(x0, y0, z0, x1, y1, z1);
  const double margin = 1.0 + 0.01 * (z1 - z0);
  const TopoDS_Face cyl =
      BRepBuilderAPI_MakeFace(
          gp_Cylinder(gp_Ax3(gp_Pnt(0.0, 0.0, z0 - margin), gp_Dir(0, 0, 1)),
                      radius),
          0.0, 2.0 * kPi, 0.0, z1 - z0 + 2.0 * margin)
          .Face();
  BRepAlgoAPI_Section sec; // p-curves as SectionOutline's, for its reason
  sec.Approximation(Standard_True);
  sec.ComputePCurveOn1(Standard_True);
  sec.ComputePCurveOn2(Standard_True);
  if (!cad::BuildNonDestructive(sec, shape, cyl) || sec.Shape().IsNull()) {
    if (why)
      *why = "cutting it by the cylinder about the cam's axis failed";
    return o;
  }
  const double period = 2.0 * kPi * radius;
  // One polyline per piece between seam crossings; straight between its
  // points (the curve's own curvature is the 3D curve's, not the unrolled
  // one's), within the deflection of the cut.
  std::vector<std::vector<glm::dvec2>> pieces;
  for (TopExp_Explorer ex(sec.Shape(), TopAbs_EDGE); ex.More(); ex.Next()) {
    BRepAdaptor_Curve c(TopoDS::Edge(ex.Current()));
    const std::vector<cad::CurveSample> params =
        cad::SampleCurve(c, deflection);
    if (params.size() < 2)
      continue;
    std::vector<glm::dvec2> piece;
    for (const cad::CurveSample& cs : params) {
      const gp_Pnt p = c.Value(cs.u);
      const double th =
          std::remainder(std::atan2(p.Y(), p.X()) - theta0, 2.0 * kPi);
      const glm::dvec2 uv{radius * th, p.Z()};
      if (!piece.empty() && std::abs(uv.x - piece.back().x) > 0.5 * period) {
        // Across the seam: end this piece on it, start the next there.
        const glm::dvec2 prev = piece.back();
        const double side = prev.x > 0.0 ? 1.0 : -1.0;
        const glm::dvec2 next = uv + glm::dvec2(side * period, 0.0);
        const double t = (side * 0.5 * period - prev.x) / (next.x - prev.x);
        const double z = prev.y + t * (next.y - prev.y);
        piece.push_back({side * 0.5 * period, z});
        pieces.push_back(std::move(piece));
        piece = {{-side * 0.5 * period, z}};
      }
      piece.push_back(uv);
    }
    pieces.push_back(std::move(piece));
  }
  o.lo = glm::dvec2(std::numeric_limits<double>::infinity());
  o.hi = -o.lo;
  for (int copy = copies ? -1 : 0; copy <= (copies ? 1 : 0); copy++)
    for (const auto& piece : pieces) {
      if (piece.size() < 2)
        continue;
      const int first = int(o.pts.size());
      for (size_t i = 0; i < piece.size(); i++) {
        const glm::dvec2 p = piece[i] + glm::dvec2(copy * period, 0.0);
        o.pts.push_back(p);
        o.radius.push_back(0.0);
        o.centre.push_back(p);
        const glm::dvec2 d =
            piece[std::min(i + 1, piece.size() - 1)] - piece[i > 0 ? i - 1 : 0];
        o.tangent.push_back(glm::length(d) > 0.0 ? glm::normalize(d)
                                                 : glm::dvec2(0.0));
        o.lo = glm::min(o.lo, p);
        o.hi = glm::max(o.hi, p);
        if (i > 0)
          o.segs.push_back({first + int(i) - 1, first + int(i)});
      }
    }
  if (o.segs.empty()) {
    if (why)
      *why = "the cylinder of radius " + Num(radius) +
             " mm about the cam's axis misses it";
    o.pts.clear();
    return o;
  }
  FindLoops(o);
  return o;
}

CamPose PoseOf(const CamMotion& motion, double a) {
  if (motion.period > 0.0)
    a -= motion.period * std::floor(a / motion.period);
  if (motion.slide)
    return {0.0, a * motion.dir};
  return {motion.sense * a, {0.0, 0.0}};
}

Touch FirstTouch(const Outline& cam, const CamPose& pose, const Outline& fol,
                 const Path& path, int toward, double travelRef, double tol,
                 std::optional<double> from) {
  Touch out;
  const double camAngle = pose.angle;
  const double c = std::cos(camAngle), s = std::sin(camAngle);
  std::vector<glm::dvec2> cp(cam.pts.size());
  for (size_t i = 0; i < cp.size(); i++)
    cp[i] = glm::dvec2{c * cam.pts[i].x - s * cam.pts[i].y,
                       s * cam.pts[i].x + c * cam.pts[i].y} +
            pose.shift;

  // Each candidate is a q at which a vertex of one outline lands on a
  // segment of the other as the follower is carried along its path.
  std::vector<Candidate> cands;
  // The coordinate the path preserves (the perpendicular offset for a slide,
  // the radius about the pivot for a turn), per vertex.
  const auto keep = [&](glm::dvec2 p) {
    return path.turn ? glm::length(p - path.pivot) : glm::dot(p, J(path.dir));
  };
  std::vector<std::pair<double, int>> fk(fol.pts.size());
  for (size_t i = 0; i < fol.pts.size(); i++)
    fk[i] = {keep(fol.pts[i]), static_cast<int>(i)};
  std::sort(fk.begin(), fk.end());
  if (fk.empty() || cp.empty())
    return out;
  const double fLo = fk.front().first, fHi = fk.back().first;
  std::vector<std::pair<double, int>> ck;
  for (size_t i = 0; i < cp.size(); i++) {
    const double k = keep(cp[i]);
    if (k >= fLo - tol && k <= fHi + tol)
      ck.push_back({k, static_cast<int>(i)});
  }
  std::sort(ck.begin(), ck.end());

  const auto range = [&](glm::dvec2 p0, glm::dvec2 p1) {
    if (path.turn)
      return SegmentRange(path.pivot, p0, p1);
    const double a = glm::dot(p0, J(path.dir)), b = glm::dot(p1, J(path.dir));
    return std::pair{std::min(a, b), std::max(a, b)};
  };
  const auto inRange = [](const std::vector<std::pair<double, int>>& v,
                          double lo, double hi, auto&& fn) {
    auto it = std::lower_bound(v.begin(), v.end(), std::pair{lo, -1});
    for (; it != v.end() && it->first <= hi; ++it)
      fn(it->second);
  };
  const double sense = path.sense;
  const double perpTol = 1e-12;

  // A: follower vertices onto cam segments.
  for (const auto& [ia, ib] : cam.segs) {
    const glm::dvec2 p0 = cp[ia], p1 = cp[ib];
    const auto [lo, hi] = range(p0, p1);
    if (hi < fLo || lo > fHi)
      continue;
    inRange(fk, lo, hi, [&](int k) {
      const glm::dvec2 f = fol.pts[k];
      if (!path.turn) {
        const glm::dvec2 perp = J(path.dir);
        const double w0 = glm::dot(p0, perp), w1 = glm::dot(p1, perp);
        if (std::abs(w1 - w0) < perpTol)
          return;
        const double l = (glm::dot(f, perp) - w0) / (w1 - w0);
        if (l < 0.0 || l > 1.0)
          return;
        const glm::dvec2 x = p0 + l * (p1 - p0);
        cands.push_back(
            {glm::dot(x - f, path.dir), x, true, ia, ib, k, 0, l, 1.0});
      } else {
        const double rho = glm::length(f - path.pivot);
        glm::dvec2 xs[2];
        const int n = CircleSegment(path.pivot, rho, p0, p1, xs);
        const double af = std::atan2(f.y - path.pivot.y, f.x - path.pivot.x);
        for (int m = 0; m < n; m++) {
          const glm::dvec2 x = xs[m];
          const double ax = std::atan2(x.y - path.pivot.y, x.x - path.pivot.x);
          const double l = glm::length(x - p0) / glm::length(p1 - p0);
          cands.push_back({sense * (ax - af), x, true, ia, ib, k, 0, l, rho});
        }
      }
    });
  }
  // B: cam vertices onto follower segments (at q = 0, carried back).
  for (const auto& [ua, ub] : fol.segs) {
    const glm::dvec2 u = fol.pts[ua], v = fol.pts[ub];
    const auto [lo, hi] = range(u, v);
    inRange(ck, lo, hi, [&](int k) {
      const glm::dvec2 cv = cp[k];
      if (!path.turn) {
        const glm::dvec2 perp = J(path.dir);
        const double w0 = glm::dot(u, perp), w1 = glm::dot(v, perp);
        if (std::abs(w1 - w0) < perpTol)
          return;
        const double l = (glm::dot(cv, perp) - w0) / (w1 - w0);
        if (l < 0.0 || l > 1.0)
          return;
        const glm::dvec2 y = u + l * (v - u);
        cands.push_back(
            {glm::dot(cv - y, path.dir), cv, false, k, 0, ua, ub, l, 1.0});
      } else {
        const double rho = glm::length(cv - path.pivot);
        glm::dvec2 ys[2];
        const int n = CircleSegment(path.pivot, rho, u, v, ys);
        const double ac = std::atan2(cv.y - path.pivot.y, cv.x - path.pivot.x);
        for (int m = 0; m < n; m++) {
          const glm::dvec2 y = ys[m];
          const double ay = std::atan2(y.y - path.pivot.y, y.x - path.pivot.x);
          const double l = glm::length(y - u) / glm::length(v - u);
          cands.push_back({sense * (ac - ay), cv, false, k, 0, ua, ub, l, rho});
        }
      }
    });
  }
  if (cands.empty())
    return out;

  // The first reached, moving q in the `toward` sense from clear. A turn's
  // q is periodic: each candidate is taken in the turn that starts half a
  // turn behind the reference.
  if (from) {
    // From a pose instead: what lies ahead of it (a candidate a hair
    // behind is the wall the follower stands on).
    const double back = 1e-9 * std::max(1.0, std::abs(*from));
    if (path.turn)
      for (Candidate& cd : cands)
        cd.q = *from - toward * back +
               toward * Wrap2Pi(toward * (cd.q - *from) + back);
    std::erase_if(cands, [&](const Candidate& cd) {
      return toward * (cd.q - *from) < -back;
    });
    if (cands.empty())
      return out;
  } else if (path.turn) {
    const double start = travelRef - toward * kPi;
    for (Candidate& cd : cands)
      cd.q = start + toward * Wrap2Pi(toward * (cd.q - start));
  }
  size_t best = 0;
  for (size_t i = 1; i < cands.size(); i++)
    if (toward > 0 ? cands[i].q < cands[best].q : cands[i].q > cands[best].q)
      best = i;
  const Candidate& b = cands[best];
  out.found = true;
  out.travel = b.q;
  out.point = b.point;
  out.camPoint = b.camA;

  // The follower carried to the touch, for its segment and its centres.
  const auto carry = [&](glm::dvec2 p) {
    if (!path.turn)
      return p + b.q * path.dir;
    return path.pivot + Rot(sense * b.q, p - path.pivot);
  };
  out.motion =
      path.turn ? sense * glm::normalize(J(b.point - path.pivot)) : path.dir;
  // The normal from the curves' own tangents at the segment's ends, blended
  // along it: a chord's direction is off by up to half the angle it spans.
  glm::dvec2 seg = b.camEdge ? cp[b.camB] - cp[b.camA]
                             : carry(fol.pts[b.folB]) - carry(fol.pts[b.folA]);
  {
    const auto& tv = b.camEdge ? cam.tangent : fol.tangent;
    const int i0 = b.camEdge ? b.camA : b.folA,
              i1 = b.camEdge ? b.camB : b.folB;
    glm::dvec2 t = (1.0 - b.lambda) * tv[i0] + b.lambda * tv[i1];
    if (glm::length(t) > 0.5 &&
        glm::dot(t, b.camEdge
                        ? Rot(-camAngle, seg)
                        : (path.turn ? Rot(-sense * b.q, seg) : seg)) > 0.0) {
      t = glm::normalize(t);
      seg =
          b.camEdge ? Rot(camAngle, t) : (path.turn ? Rot(sense * b.q, t) : t);
    }
  }
  glm::dvec2 n = glm::normalize(J(seg));
  if (glm::dot(n, out.motion * double(toward)) > 0.0)
    n = -n;
  out.normal = n;
  const int camV = b.camEdge ? (b.lambda < 0.5 ? b.camA : b.camB) : b.camA;
  const int folV = b.camEdge ? b.folA : (b.lambda < 0.5 ? b.folA : b.folB);
  out.camRadius =
      SignedRadius(cam.radius[camV],
                   Rot(camAngle, cam.centre[camV]) + pose.shift, b.point, n);
  out.followerRadius =
      SignedRadius(fol.radius[folV], carry(fol.centre[folV]), b.point, -n);

  // Refine: the polyline's answer is within its chords' deflection, and its
  // normal within a chord's angle. Locally each curve is its osculating
  // circle (or its line), and two of those touch where a closed form says,
  // so the answer is solved again on them, from the polyline's q. Exact for
  // circles and lines; second order on a spline.
  {
    const auto carryAt = [&](glm::dvec2 p, double q) {
      if (!path.turn)
        return p + q * path.dir;
      return path.pivot + Rot(sense * q, p - path.pivot);
    };
    const auto turnAt = [&](glm::dvec2 v, double q) {
      return path.turn ? Rot(sense * q, v) : v;
    };
    const bool camCircle = cam.radius[camV] > 0.0;
    const bool folCircle = fol.radius[folV] > 0.0;
    const double rc = std::abs(out.camRadius),
                 rf = std::abs(out.followerRadius);
    const double sc = out.camRadius >= 0.0 ? 1.0 : -1.0;
    const double sf = out.followerRadius >= 0.0 ? 1.0 : -1.0;
    const glm::dvec2 Cc = Rot(camAngle, cam.centre[camV]) + pose.shift;
    const glm::dvec2 Pc = cp[camV];
    const glm::dvec2 Cf0 = fol.centre[folV], Pf0 = fol.pts[folV];
    // The follower line's normal toward the cam, at q = 0.
    glm::dvec2 mf0{0.0};
    if (!folCircle && glm::length(fol.tangent[folV]) > 0.5) {
      mf0 = J(fol.tangent[folV]);
      if (glm::dot(turnAt(mf0, b.q), n) > 0.0)
        mf0 = -mf0;
    }
    std::function<double(double)> gap;
    if (camCircle && folCircle)
      gap = [&](double q) {
        return glm::length(carryAt(Cf0, q) - Cc) - std::abs(sc * rc + sf * rf);
      };
    else if (!camCircle && folCircle && sf > 0.0)
      gap = [&](double q) { return glm::dot(n, carryAt(Cf0, q) - Pc) - rf; };
    else if (camCircle && !folCircle && sc > 0.0 && glm::length(mf0) > 0.5)
      gap = [&](double q) {
        return glm::dot(turnAt(mf0, q), Cc - carryAt(Pf0, q)) - rc;
      };
    if (gap) {
      double q = b.q;
      bool ok = false;
      for (int it = 0; it < 12; it++) {
        const double h = 1e-7 * std::max(1.0, std::abs(q));
        const double g = gap(q);
        const double dg = (gap(q + h) - gap(q - h)) / (2.0 * h);
        if (!(std::abs(dg) > 1e-12))
          break;
        const double step = g / dg;
        q -= step;
        if (std::abs(step) < 1e-13 * std::max(1.0, std::abs(q))) {
          ok = true;
          break;
        }
      }
      if (ok && std::abs(q - b.q) * b.lever <= 2.0 * tol) {
        out.travel = q;
        glm::dvec2 nn;
        glm::dvec2 pt;
        if (camCircle && folCircle) {
          nn = glm::normalize(carryAt(Cf0, q) - Cc);
          if (glm::dot(nn, n) < 0.0)
            nn = -nn;
          pt = Cc + sc * rc * nn;
        } else if (!camCircle) {
          nn = n;
          pt = carryAt(Cf0, q) - rf * nn;
        } else {
          nn = -turnAt(mf0, q);
          pt = Cc + rc * nn;
        }
        out.normal = n = nn;
        out.point = pt;
        out.motion =
            path.turn ? sense * glm::normalize(J(pt - path.pivot)) : path.dir;
      }
    }
  }

  // A second point touching within the tolerance, well apart from the
  // first: the follower bridges a hollow.
  const double apart = 0.02 * std::min(cam.Size(), fol.Size());
  for (const Candidate& cd : cands) {
    if (std::abs(cd.q - b.q) * cd.lever > tol)
      continue;
    if (glm::length(cd.point - b.point) > apart) {
      out.bridge = true;
      out.point2 = cd.point;
      break;
    }
  }
  return out;
}

bool Crosses(const Outline& cam, const CamPose& pose, const Outline& fol,
             const Path& path, int toward, double q, double tol) {
  (void)toward;
  (void)tol;
  const double c = std::cos(pose.angle), s = std::sin(pose.angle);
  const auto camAt = [&](int i) {
    const glm::dvec2 p = cam.pts[i];
    return glm::dvec2{c * p.x - s * p.y, s * p.x + c * p.y} + pose.shift;
  };
  const auto folAt = [&](int i) {
    const glm::dvec2 p = fol.pts[i];
    if (!path.turn)
      return p + q * path.dir;
    return path.pivot + Rot(path.sense * q, p - path.pivot);
  };
  std::vector<std::array<glm::dvec2, 2>> fs;
  glm::dvec2 lo(std::numeric_limits<double>::infinity()), hi = -lo;
  for (const auto& [a, b] : fol.segs) {
    fs.push_back({folAt(a), folAt(b)});
    lo = glm::min(lo, glm::min(fs.back()[0], fs.back()[1]));
    hi = glm::max(hi, glm::max(fs.back()[0], fs.back()[1]));
  }
  const auto cross = [](glm::dvec2 a, glm::dvec2 b) {
    return a.x * b.y - a.y * b.x;
  };
  for (const auto& [ia, ib] : cam.segs) {
    const glm::dvec2 p0 = camAt(ia), p1 = camAt(ib);
    if (std::max(p0.x, p1.x) < lo.x || std::min(p0.x, p1.x) > hi.x ||
        std::max(p0.y, p1.y) < lo.y || std::min(p0.y, p1.y) > hi.y)
      continue;
    for (const auto& f : fs) {
      const glm::dvec2 r = p1 - p0, d = f[1] - f[0];
      const double den = cross(r, d);
      if (std::abs(den) < 1e-300)
        continue;
      const double t = cross(f[0] - p0, d) / den;
      const double u = cross(f[0] - p0, r) / den;
      if (t > 0.0 && t < 1.0 && u > 0.0 && u < 1.0)
        return true;
    }
  }
  return false;
}

namespace {

// Past this pressure angle a follower falling toward its cam is sliding
// down a step face, not driven: the interval is part of a drop.
constexpr double kDropPressureDeg = 75.0;

struct TNode {
  double a = 0.0, q = 0.0;
  bool bridge = false;
  // The interval to the next node:
  bool hasMid = false, ok = false, drop = false;
  double midQ = 0.0;
};

// The interval from node k to the next: a turn wraps, a bounded domain's
// last node has none (0).
template <class N>
double Width(const std::vector<N>& n, size_t k, bool periodic) {
  if (!periodic)
    return k + 1 < n.size() ? n[k + 1].a - n[k].a : 0.0;
  const double w = Wrap2Pi(n[(k + 1) % n.size()].a - n[k].a);
  return w == 0.0 ? kTwoPi : w;
}

template <class N>
double NodeTangent(const std::vector<N>& n, size_t k, bool periodic) {
  const size_t m = n.size();
  if (!periodic) {
    const double d1 =
        k + 1 < m ? (n[k + 1].q - n[k].q) / (n[k + 1].a - n[k].a) : 0.0;
    const double d0 =
        k > 0 ? (n[k].q - n[k - 1].q) / (n[k].a - n[k - 1].a) : 0.0;
    if (k == 0)
      return n[k].drop ? 0.0 : d1;
    if (k + 1 == m)
      return n[k - 1].drop ? 0.0 : d0;
    const double h0 = n[k].a - n[k - 1].a, h1 = n[k + 1].a - n[k].a;
    if (n[k - 1].drop && n[k].drop)
      return 0.0;
    if (n[k - 1].drop)
      return d1;
    if (n[k].drop)
      return d0;
    return (h1 * d0 + h0 * d1) / (h0 + h1);
  }
  const size_t kp = (k + m - 1) % m, kn = (k + 1) % m;
  const double h0 = Width(n, kp, true), h1 = Width(n, k, true);
  const double d0 = (n[k].q - n[kp].q) / h0;
  const double d1 = (n[kn].q - n[k].q) / h1;
  const bool dropBefore = n[kp].drop, dropAfter = n[k].drop;
  if (dropBefore && dropAfter)
    return 0.0;
  if (dropBefore)
    return d1;
  if (dropAfter)
    return d0;
  return (h1 * d0 + h0 * d1) / (h0 + h1);
}

template <class N>
double Interp(const std::vector<N>& n, double a, double* slope, bool periodic) {
  const size_t m = n.size();
  size_t i = 0;
  if (periodic) {
    a = Wrap2Pi(a);
    // The interval holding a: the last node at or before it, wrapping.
    auto it = std::upper_bound(n.begin(), n.end(), a,
                               [](double v, const N& t) { return v < t.a; });
    i = it == n.begin() ? m - 1 : size_t(it - n.begin()) - 1;
  } else {
    if (m == 1) {
      if (slope)
        *slope = 0.0;
      return n[0].q;
    }
    a = std::clamp(a, n.front().a, n.back().a);
    auto it = std::upper_bound(n.begin(), n.end(), a,
                               [](double v, const N& t) { return v < t.a; });
    i = it == n.begin() ? 0 : size_t(it - n.begin()) - 1;
    i = std::min(i, m - 2);
  }
  const size_t j = (i + 1) % m;
  const double h = Width(n, i, periodic);
  double u = a - n[i].a;
  if (u < 0.0)
    u += kTwoPi;
  const double t = u / h;
  if (n[i].drop) {
    if (slope)
      *slope = (n[j].q - n[i].q) / h;
    return n[i].q + t * (n[j].q - n[i].q);
  }
  const double p0 = n[i].q, p1 = n[j].q;
  const double m0 = NodeTangent(n, i, periodic) * h,
               m1 = NodeTangent(n, j, periodic) * h;
  const double t2 = t * t, t3 = t2 * t;
  if (slope)
    *slope = ((6 * t2 - 6 * t) * p0 + (3 * t2 - 4 * t + 1) * m0 +
              (-6 * t2 + 6 * t) * p1 + (3 * t2 - 2 * t) * m1) /
             h;
  return (2 * t3 - 3 * t2 + 1) * p0 + (t3 - 2 * t2 + t) * m0 +
         (-2 * t3 + 3 * t2) * p1 + (t3 - t2) * m1;
}

} // namespace

Table BuildTable(const Outline& cam, const CamMotion& motion,
                 const Outline& fol, const Path& path, int toward, double tol,
                 const Domain& domain) {
  Table out;
  out.domain = domain;
  const bool periodic = domain.periodic;
  // A turn's q is radians; its tolerance is the contact tolerance over the
  // arm's reach.
  double qTol = tol;
  if (path.turn) {
    double reach = 0.0;
    for (glm::dvec2 p : fol.pts)
      reach = std::max(reach, glm::length(p - path.pivot));
    qTol = tol / std::max(reach, 1e-9);
  }
  out.tolerance = qTol;
  double ref = 0.0;
  std::string failAt;
  const bool angular = !motion.slide || motion.period > 0.0;
  const auto where = [&](double a) {
    return angular ? Num(angles::ToDegrees(a)) + " degrees" : Num(a) + " mm";
  };
  const auto solve = [&](double a, bool* bridge) -> double {
    const Touch t =
        FirstTouch(cam, PoseOf(motion, a), fol, path, toward, ref, tol);
    if (!t.found) {
      if (failAt.empty())
        failAt = where(a);
      return 0.0;
    }
    if (bridge)
      *bridge = t.bridge;
    return t.travel;
  };
  std::vector<TNode> n;
  const int n0 = 72;
  for (int k = 0; k < (periodic ? n0 : n0 + 1); k++) {
    TNode t;
    t.a = periodic ? kTwoPi * k / n0
                   : domain.lo + (domain.hi - domain.lo) * k / n0;
    t.q = solve(t.a, &t.bridge);
    n.push_back(t);
  }
  if (!periodic)
    n.back().ok = true; // the last node starts no interval
  // A step resolved no further than this is a drop: a microradian of a
  // turn, a micrometre of a slide's travel.
  const double kStep = 1e-6;
  const size_t kMaxNodes = 40000;
  bool changed = true;
  while (changed && failAt.empty()) {
    changed = false;
    for (size_t i = 0; i < n.size() && failAt.empty(); i++) {
      TNode& cur = n[i];
      if (cur.ok || cur.drop)
        continue;
      const size_t j = (i + 1) % n.size();
      const double w = Width(n, i, periodic);
      const double mid = periodic ? Wrap2Pi(cur.a + 0.5 * w) : cur.a + 0.5 * w;
      if (!cur.hasMid) {
        cur.midQ = solve(mid, nullptr);
        cur.hasMid = true;
      }
      const double err = std::abs(Interp(n, mid, nullptr, periodic) - cur.midQ);
      if (err <= 0.25 * qTol) {
        cur.ok = true;
        continue;
      }
      if (w < kStep || n.size() >= kMaxNodes) {
        if (std::abs(n[j].q - cur.q) > 10.0 * qTol && w < kStep) {
          cur.drop = true;
        } else {
          cur.ok = true;
          out.bound = std::max(out.bound, err);
        }
        continue;
      }
      TNode ins;
      ins.a = mid;
      ins.q = cur.midQ;
      solve(mid, &ins.bridge);
      cur.hasMid = false;
      // The neighbours' tangents change with the new node: look again.
      if (periodic || i > 0)
        n[(i + n.size() - 1) % n.size()].ok = false;
      if (periodic || j + 1 < n.size())
        n[j].ok = false;
      // Insert keeping the order (mid may wrap past 2pi to the front).
      const auto at =
          std::upper_bound(n.begin(), n.end(), ins.a,
                           [](double v, const TNode& t) { return v < t.a; });
      n.insert(at, ins);
      changed = true;
      i++; // skip the node just added this pass
    }
  }
  if (!failAt.empty()) {
    out.error = "the follower never touches the cam at a driver " +
                std::string(angular ? "angle" : "travel") + " of " + failAt +
                ": carried toward it, it passes clear (it would travel "
                "without end), so there is no pose to give it";
    return out;
  }
  const size_t N = n.size();
  for (size_t i = 0; i < N; i++) {
    const TNode& t = n[i];
    if (t.ok && t.hasMid) {
      const double w = Width(n, i, periodic);
      const double mid = periodic ? Wrap2Pi(t.a + 0.5 * w) : t.a + 0.5 * w;
      out.bound = std::max(
          out.bound, std::abs(Interp(n, mid, nullptr, periodic) - t.midQ));
    }
  }
  // The next and previous node, or none past a bounded domain's ends.
  const auto next = [&](size_t i) -> long {
    if (i + 1 < N)
      return long(i + 1);
    return periodic ? 0 : -1;
  };
  const auto prev = [&](size_t i) -> long {
    if (i > 0)
      return long(i - 1);
    return periodic ? long(N - 1) : -1;
  };
  // Steps less than a degree (of a turn, or a millimetre of a slide)
  // apart are one drop: the intervals between them are the follower riding
  // down the step face, read linearly.
  const double joinGap = angular ? angles::ToRadians(1.0) : 1.0;
  for (size_t i = 0; i < N; i++) {
    if (!n[i].drop)
      continue;
    size_t j = i + 1;
    while (j < N && !n[j].drop && n[j].a - n[i + 1].a < joinGap)
      j++;
    if (j < N && n[j].drop)
      for (size_t k = i + 1; k < j; k++)
        n[k].drop = true;
  }
  out.nodes.reserve(N);
  for (size_t i = 0; i < N; i++)
    out.nodes.push_back({n[i].a, n[i].q, n[i].drop});
  // A drop, for what follows the follower, is more than a step: a rounded
  // tip slides down a snail's step face before it falls clear, the contact
  // normal nearly square to its motion. A cam cannot drive a follower there,
  // so an interval falling toward the cam with the pressure angle over
  // kDropPressureDeg at both ends belongs to the drop it leads to.
  std::vector<double> pressure(N, 0.0);
  for (size_t i = 0; i < N; i++) {
    const Touch t =
        FirstTouch(cam, PoseOf(motion, n[i].a), fol, path, toward, ref, tol);
    if (t.found)
      pressure[i] = angles::ToDegrees(std::acos(
          std::clamp(std::abs(glm::dot(t.normal, t.motion)), 0.0, 1.0)));
  }
  std::vector<bool> falling(N, false);
  for (size_t i = 0; i < N; i++) {
    const long j = next(i);
    falling[i] = n[i].drop || (j >= 0 && pressure[i] > kDropPressureDeg &&
                               pressure[j] > kDropPressureDeg &&
                               toward * (n[j].q - n[i].q) > 0.0);
  }
  for (size_t i = 0; i < N; i++) {
    if (!falling[i])
      continue;
    size_t j = i + 1;
    while (j < N && !falling[j] && n[j].a - n[i + 1].a < joinGap)
      j++;
    if (j < N && falling[j])
      for (size_t k = i + 1; k < j; k++)
        falling[k] = true;
  }
  for (size_t i = 0; i < N; i++) {
    if (!falling[i] || (i > 0 && falling[i - 1]))
      continue;
    size_t k = i;
    while (k + 1 < N && falling[k + 1])
      k++;
    // ...and the whole descent it is part of: from the top it rolls off
    // (a rounded tip leaves a snail's corner before the face is steep) to
    // where it comes to rest.
    size_t first = i, back = 0;
    for (long p = prev(first);
         p >= 0 && back++ < N && toward * (n[first].q - n[p].q) > 0.0;
         p = prev(first))
      first = size_t(p);
    const long kn = next(k);
    size_t last = kn >= 0 ? size_t(kn) : k, fwd = 0;
    for (long q = next(last);
         q >= 0 && fwd++ < N && toward * (n[q].q - n[last].q) > qTol;
         q = next(last))
      last = size_t(q);
    const TNode& top = n[first];
    const TNode& end = n[last];
    // A steep stretch that never steps is a fall only if it falls far: a
    // tolerance-sized wobble at a high pressure angle is not a drop.
    if (std::abs(end.q - top.q) > 10.0 * qTol)
      out.drops.push_back({top.a, top.q, end.q, end.a});
  }
  // Bridged ranges, from the nodes that bridge.
  for (size_t i = 0; i < N; i++) {
    if (!n[i].bridge)
      continue;
    const long p = prev(i);
    if (p >= 0 && n[p].bridge && i != 0)
      continue;
    size_t k = i;
    for (long q = next(k); q >= 0 && n[q].bridge && size_t(q) != i; q = next(k))
      k = size_t(q);
    out.bridges.push_back({n[i].a, n[k].a});
  }
  return out;
}

double TableValue(const Table& t, double a, double* slope) {
  if (t.nodes.empty()) {
    if (slope)
      *slope = 0.0;
    return 0.0;
  }
  return Interp(t.nodes, a, slope, t.domain.periodic);
}

// ---- the assembly side ------------------------------------------------------

namespace {

struct UnionFind {
  std::map<uint64_t, uint64_t> parent;
  uint64_t Find(uint64_t x) {
    auto it = parent.find(x);
    if (it == parent.end() || it->second == x)
      return x;
    const uint64_t r = Find(it->second);
    parent[x] = r;
    return r;
  }
  void Join(uint64_t a, uint64_t b) {
    a = Find(a);
    b = Find(b);
    if (a != b)
      parent[a] = b;
  }
};

UnionFind RigidGroups(const AssemblyDocument& asmDoc) {
  UnionFind uf;
  uint64_t firstFixed = 0;
  for (const Occurrence& o : asmDoc.GetOccurrences()) {
    if (o.attachedTo != 0)
      uf.Join(o.id, o.attachedTo);
    if (o.fixed) {
      if (firstFixed == 0)
        firstFixed = o.id;
      else
        uf.Join(o.id, firstFixed);
    }
  }
  for (const Mate& m : asmDoc.GetMates())
    if (m.type == MateType::Fastened && m.a.innerPath.empty() &&
        m.b.innerPath.empty())
      uf.Join(m.a.occurrenceId, m.b.occurrenceId);
  return uf;
}

std::string OccName(const AssemblyDocument& asmDoc, uint64_t id) {
  const Occurrence* o = asmDoc.FindById(id);
  return o ? "'" + o->name + "' (" + std::to_string(id) + ")"
           : std::to_string(id);
}

// One mate's pose of its moving side in its base side's connector frame.
glm::dmat4 MovingInBase(const Mate& m, MateDof dof, double value, bool baseIsA,
                        const glm::dmat4& fa, const glm::dmat4& fb) {
  Mate c = m;
  assembly::SetMateDof(c, dof, value);
  const glm::dmat4 adj = assembly::MateAdjustFor(
      c.flipped, c.rotation, c.offset, c.dx, c.dy, c.ballRotation);
  return baseIsA ? adj * glm::inverse(fb)
                 : glm::inverse(adj) * glm::inverse(fa);
}

struct Setup {
  const Mate* ma = nullptr;
  const Mate* mb = nullptr;
  bool aBaseIsA = true, bBaseIsA = true;
  glm::dmat4 faA{1.0}, fbA{1.0}, faB{1.0}, fbB{1.0};
  uint64_t baseA = 0, baseB = 0, movA = 0, movB = 0;
  uint64_t cam = 0, follower = 0;
  const Body* camBody = nullptr;
  const Body* folBody = nullptr;
  glm::dmat4 camExtra{1.0}, folExtra{1.0}; // moving occurrence -> cam/follower
  glm::dmat4 planeToB{1.0}; // b's base connector frame in the plane frame
  bool turn = false;
  // A sliding cam (mate a slides): the plane frame in mate a's base
  // connector frame is `basis` (X along the slide, Z square to the plane
  // the follower moves in), and camPre its inverse. Identity for a turn,
  // whose plane is the connector's own.
  bool slideA = false;
  glm::dmat4 basis{1.0}, camPre{1.0};
  // A roller on its own pin: the pin mate, which side is its base (rigid
  // with the follower), its connector frames, and the follower's moving
  // occurrence -> the pin's base connector frame. folExtra then places the
  // roller at the pin's zero.
  const Mate* mr = nullptr;
  bool rBaseIsA = true;
  glm::dmat4 faR{1.0}, fbR{1.0};
  glm::dmat4 toPinBase{1.0};
};

// The roller in the follower's moving occurrence's coordinates at pin `phi`.
glm::dmat4 RollerInMoving(const Setup& s, double phi) {
  return s.toPinBase *
         MovingInBase(*s.mr, MateDof::Rotation, phi, s.rBaseIsA, s.faR, s.fbR);
}

glm::dmat4 CamInPlane(const Setup& s, double a) {
  return s.camPre *
         MovingInBase(*s.ma, s.slideA ? MateDof::Offset : MateDof::Rotation, a,
                      s.aBaseIsA, s.faA, s.fbA) *
         s.camExtra;
}
glm::dmat4 FollowerInPlane(const Setup& s, double q) {
  return s.planeToB *
         MovingInBase(*s.mb, s.turn ? MateDof::Rotation : MateDof::Offset, q,
                      s.bBaseIsA, s.faB, s.fbB) *
         s.folExtra;
}

const Body* PickBody(const Document* part, uint64_t featureId,
                     const std::string& role, const std::string& key,
                     std::string* why) {
  if (part == nullptr) {
    *why = "the " + role + "'s part is not loaded";
    return nullptr;
  }
  const auto& bodies = part->GetBodies();
  std::vector<const Body*> solids;
  for (const Body& b : bodies)
    if (b.shape.IsValid())
      solids.push_back(&b);
  if (featureId != 0) {
    for (const Body* b : solids)
      if (b->createdBy == featureId)
        return b;
    *why = "the " + role + "'s part has no body made by feature " +
           std::to_string(featureId) + " (`" + key + "`)";
    return nullptr;
  }
  if (solids.size() == 1)
    return solids.front();
  if (solids.empty()) {
    *why = "the " + role + "'s part has no body";
    return nullptr;
  }
  std::string names;
  for (const Body* b : solids) {
    if (!names.empty())
      names += ", ";
    names += "'" + b->name + "' (feature " + std::to_string(b->createdBy) + ")";
  }
  *why = "the " + role + "'s part has several bodies; name the one that " +
         "touches with `" + key + "` (the feature id that made it): " + names;
  return nullptr;
}

std::optional<Setup> MakeSetup(const AssemblyDocument& asmDoc,
                               const Relation& r,
                               const assembly::PartResolver& partById,
                               std::string* why) {
  Setup s;
  const auto fail = [&](std::string w) -> std::optional<Setup> {
    *why = std::move(w);
    return std::nullopt;
  };
  if (!r.mateAPath.empty() || !r.mateBPath.empty())
    return fail("a contact relation couples two mates of this assembly, not "
                "mates inside a sub-assembly");
  s.ma = asmDoc.FindMateById(r.mateA);
  s.mb = asmDoc.FindMateById(r.mateB);
  if (s.ma == nullptr || s.mb == nullptr)
    return fail("a mate this relation couples is gone");
  if (r.mateA == r.mateB)
    return fail("a contact relation couples two different mates: the cam's "
                "turn (a) and the follower's (b)");
  if (s.ma->type == MateType::Slider) {
    if (r.dofA != MateDof::Offset)
      return fail("a slider driver's DOF is its offset");
    s.slideA = true;
  } else if (s.ma->type == MateType::Revolute ||
             s.ma->type == MateType::Cylindrical) {
    if (r.dofA != MateDof::Rotation)
      return fail("a contact relation's driver (a) is the cam's turn on a "
                  "revolute or cylindrical mate, or its slide on a slider");
  } else {
    return fail("a contact relation's driver (a) is the cam's turn (a "
                "revolute or cylindrical mate) or its slide (a slider)");
  }
  if (s.mb->type == MateType::Slider) {
    if (r.dofB != MateDof::Offset)
      return fail("a slider follower's DOF is its offset");
    s.turn = false;
  } else if (s.mb->type == MateType::Revolute ||
             s.mb->type == MateType::Cylindrical) {
    if (r.dofB != MateDof::Rotation)
      return fail("a contact relation turns a revolute or cylindrical "
                  "follower (dof_b rotation) or slides a slider");
    s.turn = true;
  } else {
    return fail("a contact relation's follower (b) slides on a slider or "
                "turns on a revolute or cylindrical mate");
  }
  std::string w;
  const auto frame = [&](const Connector& c) -> std::optional<glm::dmat4> {
    auto f = assembly::ConnectorLocalFrame(c, asmDoc, partById, &w);
    return f;
  };
  const auto fa = frame(s.ma->a), fb = frame(s.ma->b);
  const auto ga = frame(s.mb->a), gb = frame(s.mb->b);
  if (!fa || !fb || !ga || !gb)
    return fail("a mate's connector does not resolve: " + w);
  s.faA = *fa;
  s.fbA = *fb;
  s.faB = *ga;
  s.fbB = *gb;

  // The bases: the side of each mate rigid with a side of the other.
  UnionFind uf = RigidGroups(asmDoc);
  const uint64_t a1 = s.ma->a.occurrenceId, a2 = s.ma->b.occurrenceId;
  const uint64_t b1 = s.mb->a.occurrenceId, b2 = s.mb->b.occurrenceId;
  int found = 0;
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) {
      const uint64_t ab = i == 0 ? a1 : a2, bb = j == 0 ? b1 : b2;
      if (uf.Find(ab) != uf.Find(bb))
        continue;
      found++;
      s.aBaseIsA = i == 0;
      s.bBaseIsA = j == 0;
    }
  if (found == 0)
    return fail("the cam's axle and the follower's guide must not move "
                "relative to each other: no side of mate a is fixed, "
                "fastened or attached to a side of mate b");
  if (found > 1)
    return fail("the cam and the follower are rigid with each other or with "
                "both mates' bases: nothing would move");
  s.baseA = s.aBaseIsA ? a1 : a2;
  s.movA = s.aBaseIsA ? a2 : a1;
  s.baseB = s.bBaseIsA ? b1 : b2;
  s.movB = s.bBaseIsA ? b2 : b1;

  // The cam and the follower: the moving sides, or an occurrence rigid
  // with one, named.
  const auto pick = [&](uint64_t named, uint64_t mov, const char* role,
                        const char* key, uint64_t* out) -> bool {
    const std::vector<uint64_t> group = RigidGroup(asmDoc, mov);
    if (named != 0) {
      if (std::find(group.begin(), group.end(), named) == group.end()) {
        // A roller turning on a pin on the follower is named by its pin.
        for (const Mate& m : asmDoc.GetMates()) {
          if (m.type != MateType::Revolute && m.type != MateType::Cylindrical)
            continue;
          const uint64_t o1 = m.a.occurrenceId, o2 = m.b.occurrenceId;
          const auto inGroup = [&](uint64_t o) {
            return std::find(group.begin(), group.end(), o) != group.end();
          };
          if ((o1 == named && inGroup(o2)) || (o2 == named && inGroup(o1))) {
            w = std::string("`") + key + "` " + OccName(asmDoc, named) +
                " turns on its own pin (mate " + std::to_string(m.id) +
                "): name the pin with `roller: " + std::to_string(m.id) +
                "` and the roller is the " + role + " that touches";
            return false;
          }
        }
        w = std::string("`") + key + "` " + OccName(asmDoc, named) +
            " is not carried by its mate: it is not " + OccName(asmDoc, mov) +
            " or fastened to it";
        return false;
      }
      *out = named;
      return true;
    }
    if (group.size() > 1) {
      std::string names;
      for (uint64_t g : group)
        names += (names.empty() ? "" : ", ") + OccName(asmDoc, g);
      w = std::string("the mate moves several occurrences that could be the ") +
          role + "; name it with `" + key + "`: " + names;
      return false;
    }
    *out = mov;
    return true;
  };
  if (!pick(r.camOccurrence, s.movA, "cam", "cam", &s.cam))
    return fail(w);
  if (r.rollerMate != 0) {
    // A roller on its own pin
    // (docs/assemblies/relations.md#a-roller-on-its-own-pin): the pin's one
    // side rides with the follower, the other is the roller, and the roller
    // is what touches.
    s.mr = asmDoc.FindMateById(r.rollerMate);
    if (s.mr == nullptr)
      return fail("`roller`: no mate " + std::to_string(r.rollerMate) +
                  " (the revolute or cylindrical mate the roller turns on)");
    if (s.mr->type != MateType::Revolute && s.mr->type != MateType::Cylindrical)
      return fail("`roller` is the mate the roller turns on: a revolute or "
                  "cylindrical mate (mate " +
                  std::to_string(r.rollerMate) + " is neither)");
    if (s.mr->id == s.ma->id || s.mr->id == s.mb->id)
      return fail("`roller` is the roller's own pin, not mate a or b");
    const std::vector<uint64_t> group = RigidGroup(asmDoc, s.movB);
    const auto inGroup = [&](uint64_t o) {
      return std::find(group.begin(), group.end(), o) != group.end();
    };
    const bool ra = inGroup(s.mr->a.occurrenceId),
               rb = inGroup(s.mr->b.occurrenceId);
    if (ra == rb)
      return fail(
          std::string("`roller` mate ") + std::to_string(r.rollerMate) +
          (ra ? " has both its sides rigid with the follower: the roller "
                "would not turn"
              : " does not carry a roller on the follower: neither of its "
                "sides is " +
                    OccName(asmDoc, s.movB) + " or fastened to it"));
    s.rBaseIsA = ra;
    const uint64_t pinBase = ra ? s.mr->a.occurrenceId : s.mr->b.occurrenceId;
    const uint64_t roller = ra ? s.mr->b.occurrenceId : s.mr->a.occurrenceId;
    if (r.followerOccurrence != 0 && r.followerOccurrence != roller)
      return fail("`follower` names " + OccName(asmDoc, r.followerOccurrence) +
                  ", but the roller on mate " + std::to_string(r.rollerMate) +
                  " is " + OccName(asmDoc, roller) +
                  ": with a roller, the roller is the follower that touches");
    const auto fr = frame(s.mr->a), gr = frame(s.mr->b);
    if (!fr || !gr)
      return fail("the roller's pin's connector does not resolve: " + w);
    s.faR = *fr;
    s.fbR = *gr;
    s.follower = roller;
    s.toPinBase = glm::inverse(asmDoc.FindById(s.movB)->Rigid()) *
                  asmDoc.FindById(pinBase)->Rigid() *
                  (s.rBaseIsA ? s.faR : s.fbR);
  } else if (!pick(r.followerOccurrence, s.movB, "follower", "follower",
                   &s.follower)) {
    return fail(w);
  }
  const Occurrence* camOcc = asmDoc.FindById(s.cam);
  const Occurrence* folOcc = asmDoc.FindById(s.follower);
  if (!camOcc || !folOcc)
    return fail("the cam's or the follower's occurrence is gone");
  if (camOcc->refKind != OccurrenceRef::Part ||
      folOcc->refKind != OccurrenceRef::Part)
    return fail("the cam and the follower are parts, not sub-assemblies");
  s.camBody = PickBody(assembly::PlacedPartOf(partById, *camOcc), r.camBody,
                       "cam", "cam_body", &w);
  if (!s.camBody)
    return fail(w);
  s.folBody = PickBody(assembly::PlacedPartOf(partById, *folOcc),
                       r.followerBody, "follower", "follower_body", &w);
  if (!s.folBody)
    return fail(w);
  const auto extra = [&](uint64_t mov, uint64_t occ) {
    if (mov == occ)
      return glm::dmat4(1.0);
    return glm::inverse(asmDoc.FindById(mov)->Rigid()) *
           asmDoc.FindById(occ)->Rigid();
  };
  s.camExtra = extra(s.movA, s.cam);
  // A roller is taken at its pin's zero: round about the pin, it touches
  // the same at any spin.
  s.folExtra = s.mr ? RollerInMoving(s, 0.0) : extra(s.movB, s.follower);
  const glm::dmat4 planeWorld =
      asmDoc.FindById(s.baseA)->Rigid() * (s.aBaseIsA ? s.faA : s.fbA);
  const glm::dmat4 bBaseWorld =
      asmDoc.FindById(s.baseB)->Rigid() * (s.bBaseIsA ? s.faB : s.fbB);
  s.planeToB = glm::inverse(planeWorld) * bBaseWorld;
  if (s.slideA) {
    // A sliding cam: the plane is the one the follower moves in -- square
    // to its pivot, or holding both slides -- with X along the cam's slide.
    const glm::dvec3 da =
        glm::dvec3(CamInPlane(s, 1.0)[3]) - glm::dvec3(CamInPlane(s, 0.0)[3]);
    glm::dvec3 n{0.0};
    if (s.turn) {
      const glm::dmat4 rf =
          FollowerInPlane(s, 0.1) * glm::inverse(FollowerInPlane(s, 0.0));
      n = {rf[1][2] - rf[2][1], rf[2][0] - rf[0][2], rf[0][1] - rf[1][0]};
    } else {
      const glm::dvec3 db = glm::dvec3(FollowerInPlane(s, 1.0)[3]) -
                            glm::dvec3(FollowerInPlane(s, 0.0)[3]);
      n = glm::cross(da, db);
    }
    if (glm::length(n) < 1e-9 || glm::length(da) < 1e-12)
      return fail("the follower slides along the cam's own slide (mate " +
                  std::to_string(s.ma->id) +
                  "): a sliding cam pushes a follower that moves across it");
    n = glm::normalize(n);
    // X along the slide, projected into the plane; how far the slide leaves
    // the plane PathOf checks against the shared width.
    glm::dvec3 x = da - n * glm::dot(n, da);
    if (glm::length(x) < 1e-9)
      return fail("the cam slides square to the plane its follower moves in "
                  "(mate " +
                  std::to_string(s.ma->id) + "): it can never push it");
    x = glm::normalize(x);
    const glm::dvec3 y = glm::cross(n, x);
    s.basis = glm::dmat4(glm::dvec4(x, 0.0), glm::dvec4(y, 0.0),
                         glm::dvec4(n, 0.0), glm::dvec4(0.0, 0.0, 0.0, 1.0));
    s.camPre = glm::inverse(s.basis);
    s.planeToB = s.camPre * s.planeToB;
  }
  return s;
}

// The plane checks and the path, from the mates' transforms.
bool PathOf(const Setup& s, double widthTol, Path* path, CamMotion* motion,
            bool* barrel, std::string* why) {
  *barrel = false;
  if (s.slideA) {
    // A sliding cam moves along the plane's X by construction, a unit a mm.
    const glm::dvec3 d =
        glm::dvec3(CamInPlane(s, 1.0)[3]) - glm::dvec3(CamInPlane(s, 0.0)[3]);
    if (std::abs(d.z) > widthTol * glm::length(d))
      return (*why = "the cam slides " +
                     Num(angles::ToDegrees(std::asin(
                         std::clamp(d.z / glm::length(d), -1.0, 1.0)))) +
                     " degrees out of the plane its follower moves in: a "
                     "sliding cam pushes in that plane"),
             false;
    motion->slide = true;
    motion->sense = 1.0;
    motion->dir = glm::dvec2(d.x, d.y) / glm::length(d);
  } else {
    // The cam turns about the plane's Z by construction; which way, read
    // off the transform.
    const glm::dmat4 c0 = CamInPlane(s, 0.0), c1 = CamInPlane(s, 0.1);
    const glm::dmat4 rc = c1 * glm::inverse(c0);
    motion->slide = false;
    motion->sense = std::atan2(rc[0][1], rc[0][0]) > 0.0 ? 1.0 : -1.0;
  }
  const glm::dmat4 f0 = FollowerInPlane(s, 0.0);
  if (!s.turn) {
    const glm::dvec3 d =
        glm::dvec3(FollowerInPlane(s, 1.0)[3]) - glm::dvec3(f0[3]);
    if (!s.slideA && std::hypot(d.x, d.y) <= widthTol) {
      // Along the cam's axis: a barrel cam
      // (docs/assemblies/relations.md#grooves-barrel-and-face-cams), solved
      // on the unrolled cut; u along the turn, v the axis.
      *barrel = true;
      path->turn = false;
      path->dir = {0.0, d.z > 0.0 ? 1.0 : -1.0};
      return true;
    }
    if (std::abs(d.z) > widthTol)
      return (*why = "the follower slides " +
                     Num(angles::ToDegrees(
                         std::asin(std::clamp(d.z, -1.0, 1.0)))) +
                     " degrees out of the cam's plane: a follower slides "
                     "square to the cam's axis (a disc or face cam) or along "
                     "it (a barrel cam)"),
             false;
    path->turn = false;
    path->dir = glm::normalize(glm::dvec2(d.x, d.y));
    return true;
  }
  const glm::dmat4 f1 = FollowerInPlane(s, 0.1);
  const glm::dmat4 rf = f1 * glm::inverse(f0);
  const glm::dvec3 z = glm::dvec3(rf[2]);
  // The rotation's axis must be the plane's Z: an in-plane rotation keeps Z.
  // Its axis vector: from the skew part of the rotation.
  const glm::dvec3 axis{rf[1][2] - rf[2][1], rf[2][0] - rf[0][2],
                        rf[0][1] - rf[1][0]};
  const double tilt = std::atan2(std::hypot(axis.x, axis.y), std::abs(axis.z));
  (void)z;
  if (tilt > widthTol)
    return (*why = "the follower turns about an axis " +
                   Num(angles::ToDegrees(tilt)) +
                   " degrees off the cam's: a turning follower's pivot is "
                   "parallel to the cam's axis (a disc or face cam); one "
                   "swinging across a barrel, or a conical cam, is not "
                   "built"),
           false;
  const double ang = std::atan2(rf[0][1], rf[0][0]);
  path->turn = true;
  path->sense = ang > 0.0 ? 1.0 : -1.0;
  // The pivot: the fixed point of the in-plane rotation.
  const double c = rf[0][0], sn = rf[0][1];
  const glm::dvec2 t{rf[3][0], rf[3][1]};
  // (I - R) p = t
  const double a11 = 1 - c, a12 = sn, a21 = -sn, a22 = 1 - c;
  const double det = a11 * a22 - a12 * a21;
  path->pivot = {(t.x * a22 - a12 * t.y) / det, (a11 * t.y - a21 * t.x) / det};
  return true;
}

// The cache's key: the two bodies' geometry, `toward` and the kind of
// motion exactly; the frames between the mates (Frames, below) to within a
// share of the contact tolerance. A follower closed into a mate loop is
// placed by the loop's solve, which leaves it some 1e-5 mm from where the
// last solve did: an exact key missed at every sample of a study and built
// the table again, half a minute a time.
std::string Key(const Setup& s, int toward) {
  char b[128];
  std::snprintf(b, sizeof b, "%p|%p|%d|%d%d|%llu|",
                s.camBody->shape.GeometryId(), s.folBody->shape.GeometryId(),
                toward, int(s.turn), int(s.slideA),
                static_cast<unsigned long long>(s.mr ? s.mr->id : 0));
  return b;
}

// The roller in the plane frame at b = 0 and pin `phi`.
glm::dmat4 RollerInPlane(const Setup& s, double phi) {
  return s.planeToB *
         MovingInBase(*s.mb, s.turn ? MateDof::Rotation : MateDof::Offset, 0.0,
                      s.bBaseIsA, s.faB, s.fbB) *
         RollerInMoving(s, phi);
}

struct Frames {
  glm::dmat4 m[5];
};
Frames FramesOf(const Setup& s) {
  return {{CamInPlane(s, 0.0), CamInPlane(s, 0.1), FollowerInPlane(s, 0.0),
           FollowerInPlane(s, 0.1),
           s.mr ? RollerInPlane(s, 0.1) : glm::dmat4(1.0)}};
}
// Within a quarter of the tolerance at the outline's size: a translation
// by that, a rotation by that over the size (1e-5 of it, the tolerance's
// own measure).
bool SameFrames(const Frames& a, const Frames& b, double tolerance) {
  const double eps = 0.25 * tolerance;
  const double epsRot = eps / (tolerance * 1e5);
  for (int i = 0; i < 5; i++)
    for (int c = 0; c < 4; c++)
      for (int r = 0; r < 3; r++)
        if (std::abs(a.m[i][c][r] - b.m[i][c][r]) > (c == 3 ? eps : epsRot))
          return false;
  return true;
}

struct Entry {
  CADShape cam, follower; // held so the ids cannot be recycled
  std::shared_ptr<const Model> model;
  Frames frames;
};

std::mutex g_mu;
std::list<std::pair<std::string, Entry>> g_lru;
CacheStats g_stats;
constexpr size_t kCapacity = 64;

} // namespace

std::vector<uint64_t> RigidGroup(const AssemblyDocument& asmDoc, uint64_t occ) {
  UnionFind uf = RigidGroups(asmDoc);
  std::vector<uint64_t> out;
  const uint64_t root = uf.Find(occ);
  for (const Occurrence& o : asmDoc.GetOccurrences())
    if (uf.Find(o.id) == root)
      out.push_back(o.id);
  if (std::find(out.begin(), out.end(), occ) == out.end())
    out.push_back(occ);
  return out;
}

namespace {

// The setup, the path and the shared width: everything up to the 2D solve.
struct Prepared {
  Setup s;
  Path path;
  CamMotion motion;
  bool barrel = false;
  double theta0 = 0.0;
  CADShape camPlaced, folPlaced;
  double z = 0.0, tolerance = 0.0, width = 0.0;
  std::optional<Roll> roll; // the pin's sense and centre, with a roller
};

std::optional<Prepared> Prepare(const AssemblyDocument& asmDoc,
                                const Relation& r,
                                const assembly::PartResolver& partById,
                                std::string* why) {
  auto s = MakeSetup(asmDoc, r, partById, why);
  if (!s)
    return std::nullopt;
  if (std::string cycle = DriveCycle(asmDoc, r); !cycle.empty()) {
    *why = std::move(cycle);
    return std::nullopt;
  }
  Prepared p;
  p.s = *s;
  p.camPlaced = s->camBody->shape.Transformed(CamInPlane(*s, 0.0));
  p.folPlaced = s->folBody->shape.Transformed(FollowerInPlane(*s, 0.0));
  glm::dvec3 clo, chi, flo, fhi;
  p.camPlaced.GetBoundingBox(clo, chi, true);
  p.folPlaced.GetBoundingBox(flo, fhi, true);
  const double zlo = std::max(clo.z, flo.z), zhi = std::min(chi.z, fhi.z);
  if (!(zhi > zlo)) {
    *why = "the follower does not overlap the cam along its axis (the cam "
           "spans " +
           Num(clo.z) + " to " + Num(chi.z) + " mm, the follower " +
           Num(flo.z) + " to " + Num(fhi.z) + " mm): the two never meet";
    return std::nullopt;
  }
  p.z = 0.5 * (zlo + zhi);
  p.width = zhi - zlo;
  const double size = std::min(glm::length(glm::dvec2(chi - clo)),
                               glm::length(glm::dvec2(fhi - flo)));
  p.tolerance = 1e-5 * size;
  // A tilt that moves the contact by less than the tolerance across the
  // shared width is the planar case.
  const double widthTol = std::max(p.tolerance / (zhi - zlo), 1e-9);
  if (!PathOf(*s, widthTol, &p.path, &p.motion, &p.barrel, why))
    return std::nullopt;
  if (p.barrel) {
    if (s->mr) {
      *why = "a roller on its own pin rolls on a disc or face cam; on a "
             "barrel cam it is not built";
      return std::nullopt;
    }
    // Cut by the cylinder in the middle of the radial width the two share,
    // the seam opposite the follower.
    const auto radial = [](glm::dvec3 lo, glm::dvec3 hi) {
      const double dx = std::max({lo.x, -hi.x, 0.0}),
                   dy = std::max({lo.y, -hi.y, 0.0});
      return std::pair{std::hypot(dx, dy), std::hypot(std::max(-lo.x, hi.x),
                                                      std::max(-lo.y, hi.y))};
    };
    const auto [frLo, frHi] = radial(flo, fhi);
    // A round cam's extent along X or Y is its radius.
    const double crHi = std::max({-clo.x, chi.x, -clo.y, chi.y});
    const double rlo = frLo, rhi = std::min(frHi, crHi);
    if (!(rhi > rlo)) {
      *why = "the follower does not reach the barrel (the cam reaches " +
             Num(crHi) + " mm from its axis, the follower " + Num(frLo) +
             " to " + Num(frHi) + " mm): the two never meet";
      return std::nullopt;
    }
    p.z = 0.5 * (rlo + rhi);
    p.width = rhi - rlo;
    p.theta0 = std::atan2(0.5 * (flo.y + fhi.y), 0.5 * (flo.x + fhi.x));
    p.motion.slide = true;
    p.motion.dir = {p.motion.sense * p.z, 0.0};
    p.motion.period = kTwoPi;
  }
  if (s->mr) {
    // The roller's pin: parallel to the cam's axis, its sense and its
    // centre in the plane (the fixed point of the roller's turn on it).
    const glm::dmat4 r0 = RollerInPlane(*s, 0.0), r1 = RollerInPlane(*s, 0.1);
    const glm::dmat4 rr = r1 * glm::inverse(r0);
    const glm::dvec3 axis{rr[1][2] - rr[2][1], rr[2][0] - rr[0][2],
                          rr[0][1] - rr[1][0]};
    const double tilt =
        std::atan2(std::hypot(axis.x, axis.y), std::abs(axis.z));
    if (tilt > widthTol) {
      *why = "the roller's pin (mate " + std::to_string(s->mr->id) + ") is " +
             Num(angles::ToDegrees(tilt)) +
             " degrees off the cam's axis: a roller on its own pin turns "
             "about an axis parallel to the cam's";
      return std::nullopt;
    }
    Roll roll;
    roll.pin = s->mr->id;
    const double c = rr[0][0], sn = rr[0][1];
    roll.sense = std::atan2(sn, c) > 0.0 ? 1.0 : -1.0;
    const glm::dvec2 t{rr[3][0], rr[3][1]};
    const double a11 = 1 - c, a12 = sn, a21 = -sn, a22 = 1 - c;
    const double det = a11 * a22 - a12 * a21;
    roll.centre = {(t.x * a22 - a12 * t.y) / det,
                   (a11 * t.y - a21 * t.x) / det};
    p.roll = roll;
  }
  return p;
}

// Both bodies cut at `level` (a height, or a barrel's radius), whole.
bool CutRaw(const CADShape& camPlaced, const CADShape& folPlaced, bool barrel,
            double theta0, double level, double deflection, Outline* cam,
            Outline* fol, std::string* why) {
  std::string w;
  *cam = barrel ? UnrolledOutline(camPlaced.GetShape(), level, theta0,
                                  deflection, true, &w)
                : SectionOutline(camPlaced.GetShape(), level, deflection, &w);
  if (cam->pts.empty()) {
    *why = "the cam: " + w;
    return false;
  }
  *fol = barrel ? UnrolledOutline(folPlaced.GetShape(), level, theta0,
                                  deflection, false, &w)
                : SectionOutline(folPlaced.GetShape(), level, deflection, &w);
  if (fol->pts.empty()) {
    *why = "the follower: " + w;
    return false;
  }
  return true;
}

// The wall a captive follower rests on: the boundary it reaches first,
// moving `toward` from where it stood free (grooveA, grooveB). -1 with
// `*why` when it reaches none.
int WallOf(const Outline& cam, const Outline& fol, const Path& path,
           const CamMotion& motion, int toward, double tol, double a, double b,
           std::string* why) {
  const Touch t =
      FirstTouch(cam, PoseOf(motion, a), fol, path, toward, 0.0, tol, b);
  if (!t.found || t.camPoint < 0) {
    *why = "the follower's groove has no wall the way it is held (`toward`) "
           "from where it stood";
    return -1;
  }
  return cam.loop[t.camPoint];
}

// Whether cam angle `a` lies in one of the table's drops.
bool InDropAt(const Table& t, double a) {
  for (const Table::DropAt& d : t.drops)
    if (t.domain.periodic ? Wrap2Pi(a - d.a) <= Wrap2Pi(d.aEnd - d.a)
                          : a >= d.a && a <= d.aEnd)
      return true;
  return false;
}

// The driver value at grid point k of n over the table's domain.
double GridA(const Table& t, int k, int n) {
  if (t.domain.periodic)
    return kTwoPi * (k % n) / n;
  return t.domain.lo + (t.domain.hi - t.domain.lo) * k / n;
}

// The roller's round outline and its rolling law
// (docs/assemblies/relations.md#a-roller-on-its-own-pin). False with `*why`
// when the roller is not round about its pin.
bool BuildRoll(Model& m, std::string* why) {
  Roll& rl = *m.roll;
  // Round about the pin: the outline's support function about the centre
  // is constant, to the contact tolerance (a bore inside does not count).
  constexpr int kDirs = 720;
  double lo = 1e300, hi = -1e300;
  for (int k = 0; k < kDirs; k++) {
    const double th = kTwoPi * k / kDirs;
    const glm::dvec2 u{std::cos(th), std::sin(th)};
    double h = -1e300;
    for (glm::dvec2 p : m.followerOutline.pts)
      h = std::max(h, glm::dot(p - rl.centre, u));
    lo = std::min(lo, h);
    hi = std::max(hi, h);
  }
  if (hi - lo > 2.0 * m.tolerance || !(lo > 0.0)) {
    *why = "the roller on mate " + std::to_string(rl.pin) +
           " is not round about its pin: its outline is " + Num(hi - lo) +
           " mm out of round about the pin's axis (a roller is a disc on "
           "its pin)";
    return false;
  }
  // The radius the outline's own curves give where they touch (exact on a
  // circle); the polygon's support falls short by its sagitta, which over a
  // turn of rolling came to 1e-6 of the perimeter.
  rl.radius = 0.5 * (lo + hi);
  {
    const Touch t0 =
        FirstTouch(m.camOutline, PoseAt(m, GridA(m.table, 0, 1)),
                   m.followerOutline, m.path, m.toward, 0.0, m.tolerance);
    if (t0.found &&
        std::abs(std::abs(t0.followerRadius) - rl.radius) <= 2.0 * m.tolerance)
      rl.radius = std::abs(t0.followerRadius);
  }
  // In the cam's frame a disc rolling on a curve turns by ds/R + dpsi, so
  // in the plane it stands at psi_plane + s/R: integrated between exact
  // touches on a grid fine enough that the chord is the arc to far below
  // the tolerance. Over a drop the roller is off the cam: held.
  constexpr int kN = 1440;
  std::vector<glm::dvec2> camPt(kN + 1), camN(kN + 1), plN(kN + 1);
  for (int k = 0; k <= kN; k++) {
    const double a = GridA(m.table, k, kN);
    const CamPose pose = PoseAt(m, a);
    const Touch t = FirstTouch(m.camOutline, pose, m.followerOutline, m.path,
                               m.toward, 0.0, m.tolerance);
    if (!t.found) {
      *why =
          "the roller does not touch the cam at a driver " +
          std::string(m.motion.slide ? "travel of " + Num(a) + " mm"
                                     : "angle of " + Num(angles::ToDegrees(a)) +
                                           " degrees");
      return false;
    }
    camPt[k] = Rot(-pose.angle, t.point - pose.shift);
    camN[k] = Rot(-pose.angle, t.normal);
    plN[k] = t.normal;
  }
  rl.theta.assign(kN + 1, 0.0);
  for (int k = 0; k < kN; k++) {
    const double a0 = GridA(m.table, k, kN),
                 a1 = m.table.domain.periodic ? kTwoPi * (k + 1) / kN
                                              : GridA(m.table, k + 1, kN);
    double d = 0.0;
    if (!InDropAt(m.table, a0) && !InDropAt(m.table, a1) &&
        !InDropAt(m.table, 0.5 * (a0 + a1))) {
      double dpsi = std::atan2(plN[k + 1].y, plN[k + 1].x) -
                    std::atan2(plN[k].y, plN[k].x);
      dpsi = std::remainder(dpsi, kTwoPi);
      const glm::dvec2 nm = glm::normalize(camN[k] + camN[k + 1]);
      // The chord, lengthened to the arc through both points with the
      // normal's turn between them (exact on a circle, fourth order on a
      // spline): a chord alone came up 1e-6 short per step.
      const double turn =
          std::atan2(camN[k].x * camN[k + 1].y - camN[k].y * camN[k + 1].x,
                     glm::dot(camN[k], camN[k + 1]));
      const double arc =
          std::abs(turn) > 1e-12 ? (0.5 * turn) / std::sin(0.5 * turn) : 1.0;
      const double ds = arc * glm::dot(camPt[k + 1] - camPt[k], J(nm));
      d = dpsi + ds / rl.radius;
    }
    rl.theta[k + 1] = rl.theta[k] + d;
  }
  // A bounded domain does not repeat.
  rl.perTurn = m.table.domain.periodic ? rl.theta[kN] : 0.0;
  return true;
}

} // namespace

double PinValue(const Model& m, double a) {
  const Roll& rl = *m.roll;
  const int n = static_cast<int>(rl.theta.size()) - 1;
  const Domain& dm = m.table.domain;
  double turns = 0.0, x = 0.0;
  if (dm.periodic) {
    turns = std::floor(a / kTwoPi);
    x = (a - turns * kTwoPi) / kTwoPi * n;
  } else {
    x = std::clamp((a - dm.lo) / (dm.hi - dm.lo), 0.0, 1.0) * n;
  }
  const int k = std::clamp(static_cast<int>(std::floor(x)), 0, n - 1);
  const double t = x - k;
  // theta at any grid index, the turns counted (a bounded domain's ends
  // held).
  const auto at = [&](int i) {
    if (!dm.periodic)
      return rl.theta[std::clamp(i, 0, n)];
    const int w = ((i % n) + n) % n;
    return rl.theta[w] + std::floor(double(i) / n) * rl.perTurn;
  };
  const double p0 = at(k), p1 = at(k + 1);
  const double m0 = 0.5 * (at(k + 1) - at(k - 1)),
               m1 = 0.5 * (at(k + 2) - at(k));
  const double t2 = t * t, t3 = t2 * t;
  const double theta = (2 * t3 - 3 * t2 + 1) * p0 + (t3 - 2 * t2 + t) * m0 +
                       (-2 * t3 + 3 * t2) * p1 + (t3 - t2) * m1 +
                       turns * rl.perTurn;
  const double q = Value(m, a);
  const double own = m.path.turn ? m.path.sense * q : 0.0;
  return rl.sense * (theta - own);
}

Touch TouchAt(const Model& m, double a, const Outline* cam,
              const Outline* follower) {
  return FirstTouch(cam ? *cam : m.camOutline, PoseAt(m, a),
                    follower ? *follower : m.followerOutline, m.path, m.toward,
                    0.0, m.tolerance);
}

double Value(const Model& m, double a, double* slope) {
  const Domain& dm = m.table.domain;
  if (dm.periodic || (a >= dm.lo && a <= dm.hi) || m.camOutline.pts.empty())
    return TableValue(m.table, a, slope);
  // Past the travel the table was built for: solved exactly, as the table's
  // nodes were. A driver pushed there by hand still gets the true pose.
  const Touch t = TouchAt(m, a);
  if (!t.found)
    return TableValue(m.table, a, slope);
  if (slope) {
    const double h = 1e-4 * std::max(1.0, dm.hi - dm.lo);
    const Touch t2 = TouchAt(m, a + (a > dm.hi ? -h : h));
    *slope = t2.found ? (a > dm.hi ? (t.travel - t2.travel) / h
                                   : (t2.travel - t.travel) / h)
                      : 0.0;
  }
  return t.travel;
}

std::string DriveCycle(const AssemblyDocument& asmDoc, const Relation& r) {
  if (r.kind != RelationKind::Contact)
    return {};
  // Nodes are (mate, dof); every relation an edge, labelled by it.
  using Node = std::pair<uint64_t, int>;
  struct Edge {
    Node to;
    const Relation* via;
  };
  std::map<Node, std::vector<Edge>> out;
  const auto edge = [&](Node f, Node t, const Relation* via, bool both) {
    out[f].push_back({t, via});
    if (both)
      out[t].push_back({f, via});
  };
  for (const Relation& o : asmDoc.GetRelations()) {
    if (&o == &r || (r.id != 0 && o.id == r.id) ||
        asmDoc.RelationSuppressed(o.id))
      continue;
    const Node a{o.mateA, int(o.dofA)}, b{o.mateB, int(o.dofB)};
    switch (o.kind) {
    case RelationKind::Contact:
      edge(a, b, &o, false);
      if (o.rollerMate != 0)
        edge(a, {o.rollerMate, int(MateDof::Rotation)}, &o, false);
      break;
    case RelationKind::Cam:
    case RelationKind::Intermittent:
      edge(a, b, &o, false);
      break;
    case RelationKind::LinearN:
    case RelationKind::Epicyclic:
    case RelationKind::Planet:
      for (size_t i = 0; i < o.terms.size(); i++)
        for (size_t j = i + 1; j < o.terms.size(); j++)
          edge({o.terms[i].mate, int(o.terms[i].dof)},
               {o.terms[j].mate, int(o.terms[j].dof)}, &o, true);
      break;
    default:
      if (!(a == b))
        edge(a, b, &o, true);
      break;
    }
  }
  const Node goal{r.mateA, int(r.dofA)};
  std::map<Node, std::pair<Node, const Relation*>> came;
  std::vector<Node> todo;
  const auto start = [&](Node n) {
    if (!came.count(n)) {
      came[n] = {n, &r};
      todo.push_back(n);
    }
  };
  start({r.mateB, int(r.dofB)});
  if (r.rollerMate != 0)
    start({r.rollerMate, int(MateDof::Rotation)});
  bool found = came.count(goal) > 0;
  for (size_t i = 0; i < todo.size() && !found; i++)
    for (const Edge& e : out[todo[i]])
      if (!came.count(e.to)) {
        came[e.to] = {todo[i], e.via};
        todo.push_back(e.to);
        if (e.to == goal) {
          found = true;
          break;
        }
      }
  if (!found)
    return {};
  const auto mateName = [&](Node n) {
    return "mate " + std::to_string(n.first) + "'s " +
           DocumentIO::MateDofToString(MateDof(n.second));
  };
  const auto relName = [&](const Relation* v) {
    if (v == &r && r.id == 0)
      return std::string("this contact");
    std::string s = "relation " + std::to_string(v->id) + " (" +
                    DocumentIO::RelationKindToString(v->kind);
    if (!v->name.empty())
      s += " '" + v->name + "'";
    return s + ")";
  };
  std::vector<std::string> steps;
  for (Node n = goal;;) {
    const auto& [prev, via] = came.at(n);
    steps.push_back(relName(via) + " moves " + mateName(n));
    if (prev == n)
      break;
    n = prev;
  }
  std::reverse(steps.begin(), steps.end());
  std::string chain;
  for (const std::string& st : steps)
    chain += (chain.empty() ? "" : ", then ") + st;
  return "this contact's follower would drive its own cam: " + chain +
         ", the cam's driver. A loop of drives has no order to solve in: "
         "remove one of them";
}

std::string ContactProblem(const AssemblyDocument& asmDoc, const Relation& r,
                           const assembly::PartResolver& partById) {
  std::string why;
  if (!Prepare(asmDoc, r, partById, &why))
    return why;
  if (r.toward != 1 && r.toward != -1)
    return "a contact relation's `toward` is positive or negative";
  return {};
}

namespace {

std::shared_ptr<const Model> ModelAt(const AssemblyDocument& asmDoc,
                                     const Relation& r,
                                     const assembly::PartResolver& partById,
                                     std::string* why, int depth);

// The contact relation that drives `r`'s cam: its follower is r's driver.
const Relation* DrivingContact(const AssemblyDocument& asmDoc,
                               const Relation& r) {
  for (const Relation& o : asmDoc.GetRelations())
    if (&o != &r && (r.id == 0 || o.id != r.id) &&
        !asmDoc.RelationSuppressed(o.id) && o.kind == RelationKind::Contact &&
        o.mateB == r.mateA && o.dofB == r.dofA && o.mateBPath.empty() &&
        r.mateAPath.empty())
      return &o;
  return nullptr;
}

// The driver values the table covers
// (docs/assemblies/relations.md#a-follower-driving-a-follower): what the
// contact driving the cam can reach, else the driver's limits, else a
// turn. A slide with neither is refused: it has no turn to repeat.
std::optional<Domain> DomainOf(const AssemblyDocument& asmDoc,
                               const Relation& r,
                               const assembly::PartResolver& partById,
                               const Mate& ma, bool slide, std::string* why,
                               int depth) {
  if (const Relation* up = DrivingContact(asmDoc, r)) {
    std::string w;
    auto m = ModelAt(asmDoc, *up, partById, &w, depth + 1);
    if (!m) {
      *why = "the contact that drives this one's cam (relation " +
             std::to_string(up->id) + ") does not solve: " + w;
      return std::nullopt;
    }
    double lo = 1e300, hi = -1e300;
    for (const Table::Node& n : m->table.nodes) {
      lo = std::min(lo, n.q);
      hi = std::max(hi, n.q);
    }
    // A margin for a driver a loop's solve leaves a little past the table,
    // and for the phase it is read with.
    const double pad = std::max(0.05 * (hi - lo), 20.0 * m->table.tolerance);
    return Domain{false, lo + up->phase - pad, hi + up->phase + pad};
  }
  const std::optional<MateRange>& range =
      slide ? ma.offsetRange : ma.rotationRange;
  if (range && range->max.value > range->min.value &&
      (slide || range->max.value - range->min.value < kTwoPi))
    return Domain{false, range->min.value, range->max.value};
  if (slide) {
    *why = "a sliding cam (mate " + std::to_string(ma.id) +
           ") needs the travel its table covers: drive it by another "
           "contact relation, or give the slider limits";
    return std::nullopt;
  }
  return Domain{};
}

} // namespace

std::shared_ptr<const Model> ModelFor(const AssemblyDocument& asmDoc,
                                      const Relation& r,
                                      const assembly::PartResolver& partById,
                                      std::string* why) {
  return ModelAt(asmDoc, r, partById, why, 0);
}

namespace {

std::shared_ptr<const Model> ModelAt(const AssemblyDocument& asmDoc,
                                     const Relation& r,
                                     const assembly::PartResolver& partById,
                                     std::string* why, int depth) {
  // A chain longer than this is a cycle DriveCycle missed.
  if (depth > 32) {
    *why = "the contacts driving this one nest more than 32 deep";
    return nullptr;
  }
  auto p = Prepare(asmDoc, r, partById, why);
  if (!p)
    return nullptr;
  if (r.toward != 1 && r.toward != -1) {
    *why = "a contact relation's `toward` is positive or negative";
    return nullptr;
  }
  const auto domain =
      DomainOf(asmDoc, r, partById, *p->s.ma, p->s.slideA, why, depth);
  if (!domain)
    return nullptr;
  std::string key = Key(p->s, r.toward);
  if (r.grooved) {
    char b[96];
    std::snprintf(b, sizeof b, "g%.12g|%.12g|", r.grooveA, r.grooveB);
    key += b;
  }
  if (!domain->periodic) {
    char b[96];
    std::snprintf(b, sizeof b, "d%.9g|%.9g|", domain->lo, domain->hi);
    key += b;
  }
  const Frames frames = FramesOf(p->s);
  {
    std::lock_guard<std::mutex> lock(g_mu);
    for (auto it = g_lru.begin(); it != g_lru.end(); ++it)
      if (it->first == key &&
          SameFrames(it->second.frames, frames, it->second.model->tolerance) &&
          it->second.cam.SameGeometryAs(p->s.camBody->shape) &&
          it->second.follower.SameGeometryAs(p->s.folBody->shape)) {
        g_lru.splice(g_lru.begin(), g_lru, it);
        g_stats.hits++;
        auto m = std::make_shared<Model>(*g_lru.front().second.model);
        // The occurrences may differ for the same geometry; the rest is
        // the geometry's.
        m->cam = p->s.cam;
        m->follower = p->s.follower;
        m->base = p->s.baseA;
        m->planeInBase = (p->s.aBaseIsA ? p->s.faA : p->s.fbA) * p->s.basis;
        m->camInPlane0 = CamInPlane(p->s, 0.0);
        m->camPlaced = p->camPlaced;
        m->followerPlaced = p->folPlaced;
        m->camBody = p->s.camBody->createdBy;
        m->followerBody = p->s.folBody->createdBy;
        return m;
      }
  }
  auto m = std::make_shared<Model>();
  m->cam = p->s.cam;
  m->follower = p->s.follower;
  m->turn = p->s.turn;
  m->base = p->s.baseA;
  m->planeInBase = (p->s.aBaseIsA ? p->s.faA : p->s.fbA) * p->s.basis;
  m->camSense = p->motion.sense;
  m->motion = p->motion;
  m->path = p->path;
  m->z = p->z;
  m->width = p->width;
  m->camInPlane0 = CamInPlane(p->s, 0.0);
  m->camPlaced = p->camPlaced;
  m->followerPlaced = p->folPlaced;
  m->camBody = p->s.camBody->createdBy;
  m->followerBody = p->s.folBody->createdBy;
  m->tolerance = p->tolerance;
  m->toward = r.toward;
  const double deflection = 0.125 * p->tolerance;
  m->slideA = p->s.slideA;
  m->barrel = p->barrel;
  m->theta0 = p->theta0;
  if (!CutRaw(p->camPlaced, p->folPlaced, p->barrel, p->theta0, p->z,
              deflection, &m->camOutline, &m->followerOutline, why))
    return nullptr;
  if (r.grooved) {
    // Captive: the table follows the wall it rests on
    // (docs/assemblies/relations.md#grooves-barrel-and-face-cams).
    m->grooved = true;
    m->grooveA = r.grooveA;
    m->grooveB = r.grooveB;
    m->fullCam = m->camOutline;
    const int wall = WallOf(m->fullCam, m->followerOutline, m->path, m->motion,
                            m->toward, m->tolerance, r.grooveA, r.grooveB, why);
    if (wall < 0)
      return nullptr;
    m->camOutline = OnlyLoops(m->fullCam, {wall});
  }
  m->table = BuildTable(m->camOutline, m->motion, m->followerOutline, m->path,
                        m->toward, m->tolerance, *domain);
  if (!m->table.error.empty()) {
    *why = m->table.error;
    return nullptr;
  }
  if (m->grooved) {
    // The other walls: never crossed (the groove pinches), and how far off
    // they stand (the play).
    const int wall = m->camOutline.loop.empty() ? -1 : m->camOutline.loop[0];
    const Outline others = OnlyLoops(m->fullCam, {wall}, true);
    const double unit = m->turn ? angles::kDegPerRad : 1.0;
    m->playMin = std::numeric_limits<double>::infinity();
    m->playMax = 0.0;
    for (const Table::Node& n : m->table.nodes) {
      const CamPose pose = PoseOf(m->motion, n.a);
      if (Crosses(others, pose, m->followerOutline, m->path, m->toward, n.q,
                  m->tolerance)) {
        *why =
            "the groove pinches the follower at a driver " +
            std::string(m->slideA ? "travel of " + Num(n.a) + " mm"
                                  : "angle of " + Num(angles::ToDegrees(n.a)) +
                                        " degrees") +
            ": resting on one wall it crosses the other (the groove is "
            "narrower than the follower there)";
        return nullptr;
      }
      const double off = 2.0 * m->table.tolerance;
      const Touch t =
          FirstTouch(others, pose, m->followerOutline, m->path, -m->toward, 0.0,
                     m->tolerance, n.q - m->toward * off);
      if (!t.found)
        continue;
      const double play = std::abs(t.travel - n.q);
      m->playMin = std::min(m->playMin, play);
      m->playMax = std::max(m->playMax, play);
    }
    if (!(m->playMin <= m->playMax))
      m->playMin = m->playMax = 0.0;
    (void)unit;
  }
  if (p->roll) {
    m->roll = p->roll;
    if (!BuildRoll(*m, why))
      return nullptr;
  }
  {
    std::lock_guard<std::mutex> lock(g_mu);
    g_stats.builds++;
    g_lru.push_front(
        {key, Entry{p->s.camBody->shape, p->s.folBody->shape, m, frames}});
    if (g_lru.size() > kCapacity)
      g_lru.pop_back();
  }
  return m;
}

} // namespace

int TowardFromGravity(const AssemblyDocument& asmDoc, const Relation& r,
                      const assembly::PartResolver& partById,
                      std::string* why) {
  Relation probe = r;
  probe.toward = 1;
  auto p = Prepare(asmDoc, probe, partById, why);
  if (!p)
    return 0;
  const Occurrence* base = asmDoc.FindById(p->s.baseA);
  const glm::dmat4 planeWorld =
      base->Rigid() * (p->s.aBaseIsA ? p->s.faA : p->s.fbA) * p->s.basis;
  const glm::dvec3 g = conv::kGravity;
  double q = 0.0, scale = 0.0;
  std::vector<uint64_t> moving = RigidGroup(asmDoc, p->s.movB);
  if (p->s.mr) // the roller rides on its pin with the follower
    for (uint64_t id : RigidGroup(asmDoc, p->s.follower))
      if (std::find(moving.begin(), moving.end(), id) == moving.end())
        moving.push_back(id);
  for (uint64_t id : moving) {
    const Occurrence* o = asmDoc.FindById(id);
    if (!o || o->refKind != OccurrenceRef::Part || !partById)
      continue;
    const Document* part = assembly::PlacedPartOf(partById, *o);
    if (!part)
      continue;
    std::string err;
    const auto mass = Measure::MassOfPart(*part, &err);
    if (!mass)
      continue;
    // The weight: grams where a material says, else the volume (the sign
    // is all that is wanted, and one density cancels).
    const double w = mass->massKnown ? mass->massG : mass->volume;
    const glm::dvec3 com =
        glm::dvec3(o->Rigid() * glm::dvec4(mass->centerOfMass, 1.0));
    glm::dvec3 dx;
    if (p->barrel) {
      dx = glm::dvec3(planeWorld * glm::dvec4(0.0, 0.0, p->path.dir.y, 0.0));
    } else if (!p->path.turn) {
      dx = glm::dvec3(planeWorld * glm::dvec4(p->path.dir, 0.0, 0.0));
    } else {
      const glm::dvec3 axis =
          glm::dvec3(planeWorld * glm::dvec4(0.0, 0.0, p->path.sense, 0.0));
      const glm::dvec3 pivot =
          glm::dvec3(planeWorld * glm::dvec4(p->path.pivot, 0.0, 1.0));
      dx = glm::cross(axis, com - pivot);
    }
    q += w * glm::dot(g, dx);
    scale += w * glm::length(g) * glm::length(dx);
  }
  if (!(scale > 0.0) || std::abs(q) < 0.02 * scale) {
    *why = "gravity barely acts along the follower's motion (a horizontal "
           "slide, or a pivot under its own centre of mass), so it cannot "
           "say which way the follower is held: give `toward` (positive or "
           "negative, the way mate b's value moves to reach the cam)";
    return 0;
  }
  return q > 0.0 ? 1 : -1;
}

bool CutAt(const Model& m, double level, Outline* cam, Outline* follower,
           std::string* why) {
  if (!CutRaw(m.camPlaced, m.followerPlaced, m.barrel, m.theta0, level,
              0.125 * m.tolerance, cam, follower, why))
    return false;
  if (m.grooved) {
    const int wall = WallOf(*cam, *follower, m.path, m.motion, m.toward,
                            m.tolerance, m.grooveA, m.grooveB, why);
    if (wall < 0)
      return false;
    *cam = OnlyLoops(*cam, {wall});
  }
  return true;
}

std::optional<bool> Captive(const AssemblyDocument& asmDoc, const Relation& r,
                            const assembly::PartResolver& partById, double a,
                            double b, std::string* why) {
  auto p = Prepare(asmDoc, r, partById, why);
  if (!p)
    return std::nullopt;
  Outline cam, fol;
  if (!CutRaw(p->camPlaced, p->folPlaced, p->barrel, p->theta0, p->z,
              0.125 * p->tolerance, &cam, &fol, why))
    return std::nullopt;
  const CamPose pose = PoseOf(p->motion, a);
  const int toward = r.toward;
  // b's unit per mm at the follower: a turn's radians are the tolerance
  // over the reach.
  double qTol = p->tolerance;
  if (p->path.turn) {
    double reach = 0.0;
    for (glm::dvec2 v : fol.pts)
      reach = std::max(reach, glm::length(v - p->path.pivot));
    qTol = p->tolerance / std::max(reach, 1e-9);
  }
  // Clear where it stands, or a hair off the wall it rests on.
  const bool clear =
      !Crosses(cam, pose, fol, p->path, toward, b, p->tolerance) ||
      !Crosses(cam, pose, fol, p->path, toward, b - toward * 2.0 * qTol,
               p->tolerance);
  if (!clear)
    return false;
  const Touch ahead =
      FirstTouch(cam, pose, fol, p->path, toward, 0.0, p->tolerance, b);
  const Touch behind = FirstTouch(cam, pose, fol, p->path, -toward, 0.0,
                                  p->tolerance, b - toward * 2.0 * qTol);
  // Two walls, and two boundaries: a pocket of one outline (a slot) is
  // reached from clear as any cam is.
  return ahead.found && behind.found && ahead.camPoint >= 0 &&
         behind.camPoint >= 0 &&
         cam.loop[ahead.camPoint] != cam.loop[behind.camPoint];
}

CacheStats Stats() {
  std::lock_guard<std::mutex> lock(g_mu);
  return g_stats;
}

} // namespace contact
