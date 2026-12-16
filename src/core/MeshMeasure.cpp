// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/MeshMeasure.h"

#include "core/MeshCollide.h"
#include "core/mesh/MeshBoolean.h"
#include "core/mesh/MeshBvh.h"
#include "core/mesh/Slice.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>

namespace meshmeasure {

namespace {

// The bodies a target covers, placed.
std::vector<Body> Covered(const Measure::Target& t) {
  std::vector<Body> out;
  if (t.bodies == nullptr)
    return out;
  for (const Body& b : *t.bodies) {
    // A reference body (a swept volume's envelope) is measured when named.
    if (b.reference && t.ref.featureId == 0)
      continue;
    if (t.ref.featureId != 0 && b.createdBy != t.ref.featureId)
      continue;
    if (!t.Whole() && !b.elementMap.Resolve(t.ref.name))
      continue;
    out.push_back(t.xf == glm::dmat4(1.0) ? b : PlacedBody(b, t.xf));
  }
  return out;
}

std::shared_ptr<const mesh::Bvh> TreeOf(const Body& b) {
  return mesh::Bvh::For(b.mesh);
}

} // namespace

bool IsMeshElement(const std::vector<Body>& bodies, const ElementRef& ref) {
  if (ref.name.empty())
    return false;
  for (const Body& b : bodies)
    if (b.IsMesh() && (ref.featureId == 0 || b.createdBy == ref.featureId))
      if (const std::string* n = b.elementMap.NameOf(0); n && *n == ref.name)
        return true;
  return false;
}

bool HasMesh(const Measure::Target& t) {
  if (t.bodies == nullptr)
    return false;
  for (const Body& b : *t.bodies) {
    // A reference body (a swept volume's envelope) is measured when named.
    if (!b.IsMesh() || (b.reference && t.ref.featureId == 0))
      continue;
    if (t.ref.featureId != 0 && b.createdBy != t.ref.featureId)
      continue;
    if (t.Whole() || b.elementMap.Resolve(t.ref.name))
      return true;
  }
  return false;
}

Stats Describe(const mesh::TriMesh& m) {
  Stats s;
  s.triangles = m.triangles.size();
  s.vertices = m.positions.size();
  std::vector<uint32_t> componentOf;
  s.components = mesh::Components(m, componentOf);
  s.closed = m.Closed();
  s.loops = mesh::BoundaryLoops(m);
  const mesh::MassProperties mp = mesh::ComputeMassProperties(m);
  s.area = mp.area;
  if (s.closed)
    s.volume = mp.volume;
  m.Bounds(s.lo, s.hi);
  s.medianEdge = mesh::MedianEdgeLength(m);
  return s;
}

std::string OpenWhy(const Stats& s) {
  char buf[256];
  if (!s.loops.empty())
    std::snprintf(buf, sizeof buf,
                  "the mesh is open (%zu boundary loop%s, the longest "
                  "%.1f mm), so it encloses no volume: close %s in MeshLab, "
                  "Blender or the scanning app and re-import it",
                  s.loops.size(), s.loops.size() == 1 ? "" : "s",
                  s.loops.front(), s.loops.size() == 1 ? "it" : "them");
  else
    std::snprintf(buf, sizeof buf,
                  "the mesh is not a closed solid (edges shared by three or "
                  "more triangles, or triangles facing opposite ways), so "
                  "it encloses no volume: repair it in MeshLab or Blender "
                  "and re-import it");
  return buf;
}

std::optional<Snap> SnapPoint(const std::vector<Body>& bodies,
                              uint64_t featureId, const glm::dvec3& p,
                              std::string& why) {
  std::optional<Snap> best;
  for (const Body& b : bodies) {
    if ((b.reference && featureId == 0) ||
        (featureId != 0 && b.createdBy != featureId))
      continue;
    std::optional<glm::dvec3> q;
    if (b.IsMesh()) {
      const auto c = TreeOf(b)->ClosestPoint(p);
      if (c.found)
        q = c.point;
    } else if (b.shape.IsValid()) {
      const std::vector<Body> one{b};
      q = Measure::NearestPointOn(Measure::Target{&one, glm::dmat4(1.0), {}}, p,
                                  Measure::DistanceKind::Minimum);
    }
    if (q && (!best || glm::distance(*q, p) < best->moved))
      best = Snap{*q, glm::distance(*q, p)};
  }
  if (!best) {
    why = featureId == 0 ? "there is no body to put the point on"
                         : "feature " + std::to_string(featureId) +
                               " has no body to put the point on";
    return best;
  }
  // Was it inside? A point already on the surface is not; one inside any of
  // the bodies is, whichever surface it snapped to: a B-Rep solid by its
  // classifier, a mesh body by its generalised winding number (over a half
  // inside, which also reads an open scan's inside).
  constexpr double kOnSurfaceMm = 1e-6;
  best->inside = false;
  if (best->moved > kOnSurfaceMm)
    for (const Body& b : bodies) {
      if ((b.reference && featureId == 0) ||
          (featureId != 0 && b.createdBy != featureId))
        continue;
      const bool in = b.IsMesh() ? TreeOf(b)->Winding(p) > 0.5
                      : b.shape.IsValid()
                          ? b.shape.ContainsPoint(p, kOnSurfaceMm)
                          : false;
      if (in) {
        best->inside = true;
        break;
      }
    }
  return best;
}

std::optional<glm::dvec3> NearestPoint(const Measure::Target& t,
                                       const glm::dvec3& p) {
  std::optional<glm::dvec3> best;
  double bestD = std::numeric_limits<double>::max();
  bool brep = false;
  for (const Body& b : Covered(t)) {
    if (!b.IsMesh()) {
      brep = true;
      continue;
    }
    const auto c = TreeOf(b)->ClosestPoint(p);
    if (c.found && c.distance < bestD) {
      bestD = c.distance;
      best = c.point;
    }
  }
  if (brep) {
    const auto q =
        Measure::NearestPointOn(t, p, Measure::DistanceKind::Minimum);
    if (q && glm::distance(*q, p) < bestD)
      best = q;
  }
  return best;
}

Cut Section(const std::vector<Body>& bodies, const glm::dvec3& origin,
            const glm::dvec3& normal, bool withLoops) {
  Cut cut;
  const glm::dvec3 n = glm::normalize(normal);
  glm::dvec3 u, v;
  mesh::PlaneAxes(n, u, v);
  const auto to2 = [&](const glm::dvec3& p) {
    return glm::dvec2(glm::dot(p - origin, u), glm::dot(p - origin, v));
  };
  for (const Body& b : bodies) {
    if (!b.IsMesh() || b.reference)
      continue;
    const mesh::SliceResult s = mesh::Slice(*b.mesh, origin, n);
    if (s.polylines.empty())
      continue;
    if (!s.Closed()) {
      cut.openBodies.push_back(b.name);
      continue;
    }
    cut.area += s.area;
    // Outer loops and holes, each hole in the smallest outer loop holding
    // its first point.
    struct Loop2 {
      const mesh::SlicePolyline* line;
      std::vector<glm::dvec2> pts;
    };
    std::vector<Loop2> outers, holes;
    for (const mesh::SlicePolyline& l : s.polylines) {
      Loop2 lp{&l, {}};
      for (const glm::dvec3& p : l.points)
        lp.pts.push_back(to2(p));
      (l.signedArea >= 0.0 ? outers : holes).push_back(std::move(lp));
    }
    const auto inside = [](const std::vector<glm::dvec2>& poly,
                           const glm::dvec2& q) {
      bool in = false;
      for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++)
        if ((poly[i].y > q.y) != (poly[j].y > q.y) &&
            q.x < (poly[j].x - poly[i].x) * (q.y - poly[i].y) /
                          (poly[j].y - poly[i].y) +
                      poly[i].x)
          in = !in;
      return in;
    };
    std::vector<std::vector<const Loop2*>> holesOf(outers.size());
    for (const Loop2& h : holes) {
      int owner = -1;
      for (size_t o = 0; o < outers.size(); o++)
        if (!h.pts.empty() && inside(outers[o].pts, h.pts.front()) &&
            (owner < 0 ||
             outers[o].line->signedArea < outers[owner].line->signedArea))
          owner = int(o);
      if (owner >= 0)
        holesOf[owner].push_back(&h);
    }
    // Area and centroid of a loop by the shoelace sums.
    const auto moments = [&](const Loop2& l, double& a, glm::dvec3& c) {
      double area = 0.0;
      glm::dvec2 m(0.0);
      for (size_t i = 0; i < l.pts.size(); i++) {
        const glm::dvec2& p = l.pts[i];
        const glm::dvec2& q = l.pts[(i + 1) % l.pts.size()];
        const double cr = p.x * q.y - q.x * p.y;
        area += 0.5 * cr;
        m += (p + q) * cr / 6.0;
      }
      a += area;
      c += origin + u * m.x + v * m.y; // area-weighted, divided below
    };
    for (size_t o = 0; o < outers.size(); o++) {
      Measure::SectionRegion r;
      glm::dvec3 weighted(0.0);
      double area = 0.0;
      const auto add = [&](const Loop2& l) {
        double a = 0.0;
        glm::dvec3 c(0.0);
        moments(l, a, c);
        // `c` holds origin + the first moment: take the moment back out.
        weighted += (c - origin);
        area += a;
      };
      add(outers[o]);
      for (const Loop2* h : holesOf[o])
        add(*h);
      r.area = area;
      r.centroid = area != 0.0 ? origin + weighted / area : origin;
      if (withLoops) {
        const auto loopOf = [&](const Loop2& l, bool outer) {
          Measure::SectionLoop sl;
          sl.outer = outer;
          const auto& pts = l.line->points;
          for (size_t i = 0; i < pts.size(); i++) {
            const glm::dvec3& a = pts[i];
            const glm::dvec3& c = pts[(i + 1) % pts.size()];
            if (a == c)
              continue;
            sl.segments.push_back({"line", a, c, glm::dvec3(0.0), 0.0});
          }
          return sl;
        };
        r.loops.push_back(loopOf(outers[o], true));
        for (const Loop2* h : holesOf[o])
          r.loops.push_back(loopOf(*h, false));
      }
      cut.regions.push_back(std::move(r));
    }
  }
  std::sort(cut.regions.begin(), cut.regions.end(),
            [](const auto& a, const auto& b) { return a.area > b.area; });
  return cut;
}

} // namespace meshmeasure

namespace meshmeasure {

namespace {

// A micron: Measure.cpp's kContactFuzz. An overlap piece no thicker is two
// faces seated on each other, as the exact check's fuzzy boolean reads it.
constexpr double kFuzzMm = 1e-3;

// Each connected piece of `m` as a mesh of its own.
std::vector<mesh::TriMesh> Pieces(const mesh::TriMesh& m) {
  std::vector<uint32_t> of;
  const size_t n = mesh::Components(m, of);
  std::vector<mesh::TriMesh> out(n);
  std::vector<std::vector<uint32_t>> remap(n);
  for (uint32_t t = 0; t < m.triangles.size(); t++) {
    mesh::TriMesh& p = out[of[t]];
    std::vector<uint32_t>& r = remap[of[t]];
    if (r.empty())
      r.assign(m.positions.size(), mesh::kNone);
    std::array<uint32_t, 3> tri{};
    for (int c = 0; c < 3; c++) {
      const uint32_t v = m.triangles[t][c];
      if (r[v] == mesh::kNone) {
        r[v] = static_cast<uint32_t>(p.positions.size());
        p.positions.push_back(m.positions[v]);
      }
      tri[c] = r[v];
    }
    p.triangles.push_back(tri);
  }
  for (mesh::TriMesh& p : out) {
    p.quantum = m.quantum;
    mesh::BuildAdjacency(p);
  }
  return out;
}

// A collision mesh's box carried into the frame `xf` places it in.
void PlacedBox(const collide::Mesh& m, const glm::dmat4& xf, glm::dvec3& lo,
               glm::dvec3& hi) {
  lo = glm::dvec3(std::numeric_limits<double>::infinity());
  hi = -lo;
  for (int k = 0; k < 8; k++) {
    const glm::dvec3 c((k & 1) ? m.Max().x : m.Min().x,
                       (k & 2) ? m.Max().y : m.Min().y,
                       (k & 4) ? m.Max().z : m.Min().z);
    const glm::dvec3 w(xf * glm::dvec4(c, 1.0));
    lo = glm::min(lo, w);
    hi = glm::max(hi, w);
  }
}

} // namespace

std::optional<Measure::Width> ThinnestWidth(const mesh::TriMesh& piece) {
  if (piece.triangles.empty() || piece.positions.empty())
    return std::nullopt;
  // The larger triangles' normals first (a slab between two faces is
  // across one), then the world axes, each once, at most 32.
  constexpr size_t kMaxDirections = 32;
  std::vector<std::pair<double, uint32_t>> byArea;
  byArea.reserve(piece.triangles.size());
  for (uint32_t t = 0; t < piece.triangles.size(); t++)
    byArea.emplace_back(piece.Area(t), t);
  const size_t keep = std::min<size_t>(byArea.size(), 256);
  std::partial_sort(
      byArea.begin(), byArea.begin() + keep, byArea.end(),
      [](const auto& x, const auto& y) { return x.first > y.first; });
  std::vector<glm::dvec3> dirs;
  const auto add = [&dirs](glm::dvec3 d) {
    const double n = glm::length(d);
    if (!(n > 1e-12) || dirs.size() >= kMaxDirections)
      return;
    d /= n;
    for (const glm::dvec3& e : dirs)
      if (std::abs(glm::dot(e, d)) > 1.0 - 1e-9)
        return;
    dirs.push_back(d);
  };
  for (size_t k = 0; k < keep && dirs.size() + 3 < kMaxDirections; k++)
    add(piece.AreaNormal(byArea[k].second));
  add({1.0, 0.0, 0.0});
  add({0.0, 1.0, 0.0});
  add({0.0, 0.0, 1.0});
  std::optional<Measure::Width> best;
  for (const glm::dvec3& d : dirs) {
    double lo = std::numeric_limits<double>::infinity(), hi = -lo;
    for (const glm::dvec3& p : piece.positions) {
      const double x = glm::dot(p, d);
      lo = std::min(lo, x);
      hi = std::max(hi, x);
    }
    if (!best || hi - lo < best->width)
      best = Measure::Width{hi - lo, d, 0};
  }
  if (best)
    best->directions = dirs.size();
  return best;
}

PairContact ContactOf(const Body& a, const glm::dmat4& xfA, const Body& b,
                      const glm::dmat4& xfB, bool wantDistance, bool wantDepth,
                      bool wantPieces) {
  PairContact out;
  const collide::Side sa{a.IsMesh() ? nullptr : &a.shape, a.mesh};
  const collide::Side sb{b.IsMesh() ? nullptr : &b.shape, b.mesh};
  const auto ma = collide::MeshOf(sa), mb = collide::MeshOf(sb);
  if (!ma || !mb || ma->Empty() || mb->Empty())
    return out;
  out.known = true;
  out.toleranceMm = ma->Deflection() + mb->Deflection();
  const collide::Mesh::Contact c = ma->Classify(xfA, *mb, xfB);
  if (c == collide::Mesh::Contact::Clear) {
    if (wantDistance) {
      out.distance = ma->Closest(xfA, *mb, xfB).distance;
      out.distanceKnown = true;
    }
    return out;
  }
  out.distanceKnown = true; // they meet: 0

  // How far an open side reaches inside the closed one: its vertices and
  // its triangles' centroids, inside by the winding number, how deep by the
  // nearest triangle. Centroids too, because a scan's face can lie across a
  // part with every vertex on the part's surface (flush sides), which the
  // triangle test calls touching.
  struct Reach {
    bool any = false;
    glm::dvec3 lo{std::numeric_limits<double>::infinity()}, hi{-lo};
    double depth = 0.0;
    glm::dvec3 dir{0.0};
  };
  const bool oneOpen = ma->Open() != mb->Open();
  const auto reach = [&](double deeperThan) {
    Reach r;
    const bool aOpen = ma->Open();
    const collide::Mesh& closedMesh = aOpen ? *mb : *ma;
    const Body& closedBody = aOpen ? b : a;
    const glm::dmat4& xfOpen = aOpen ? xfA : xfB;
    const glm::dmat4& xfClosed = aOpen ? xfB : xfA;
    const std::shared_ptr<const mesh::Bvh> tree =
        closedBody.IsMesh() ? mesh::Bvh::For(closedBody.mesh)
                            : closedMesh.Tree();
    const mesh::TriMesh& open = *(aOpen ? a.mesh : b.mesh);
    const glm::dmat4 openToClosed = glm::inverse(xfClosed) * xfOpen;
    const glm::dmat3 closedLinear(xfClosed);
    const auto at = [&](const glm::dvec3& v) {
      const glm::dvec3 p(openToClosed * glm::dvec4(v, 1.0));
      if (glm::any(glm::lessThan(p, closedMesh.Min())) ||
          glm::any(glm::greaterThan(p, closedMesh.Max())))
        return;
      if (tree->Winding(p) <= 0.5)
        return;
      const mesh::Bvh::Closest closest = tree->ClosestPoint(p);
      if (!closest.found || closest.distance <= deeperThan)
        return;
      const glm::dvec3 w(xfOpen * glm::dvec4(v, 1.0));
      r.lo = glm::min(r.lo, w);
      r.hi = glm::max(r.hi, w);
      r.any = true;
      if (closest.distance > r.depth) {
        r.depth = closest.distance;
        const glm::dvec3 d = closedLinear * (closest.point - p);
        r.dir = glm::length(d) > 0.0 ? glm::normalize(d) : glm::dvec3(0.0);
      }
    };
    for (const glm::dvec3& v : open.positions)
      at(v);
    for (const auto& t : open.triangles)
      at((open.positions[t[0]] + open.positions[t[1]] + open.positions[t[2]]) /
         3.0);
    return r;
  };

  std::optional<Reach> reached;
  if (c == collide::Mesh::Contact::Touching) {
    // A seat, unless an open side's face runs through the closed one by
    // more than the closed side's tessellation can put it there.
    if (oneOpen) {
      const double noise =
          std::max(kFuzzMm, (ma->Open() ? mb : ma)->Deflection());
      Reach r = reach(noise);
      if (r.any)
        reached = r;
    }
    if (!reached) {
      out.state = PairContact::State::Touching;
      return out;
    }
  }
  out.state = PairContact::State::Overlapping;

  // --- an open side: where it crosses, and how deep, but no volume -------
  const auto noVolume = [&](const Body& open) {
    out.crossing = true;
    out.volumeRefused =
        "body '" + open.name +
        "' is an open mesh, which bounds no volume: where it crosses is "
        "reported, the overlap's volume is not -- close its holes in "
        "MeshLab, Blender or the scanning app";
    glm::dvec3 loA, hiA, loB, hiB;
    PlacedBox(*ma, xfA, loA, hiA);
    PlacedBox(*mb, xfB, loB, hiB);
    out.crossLo = glm::max(loA, loB);
    out.crossHi = glm::max(out.crossLo, glm::min(hiA, hiB));
  };
  if (ma->Open() || mb->Open()) {
    noVolume(ma->Open() ? a : b);
    if (!oneOpen)
      return out; // two surfaces: they cross, and nothing is inside either
    const Reach r = reached ? *reached : reach(0.0);
    if (r.any) {
      out.crossLo = r.lo;
      out.crossHi = r.hi;
      if (wantDepth) {
        out.depthKnown = true;
        out.depth = r.depth;
        out.depthDir = r.dir;
      }
    }
    return out;
  }

  // --- both closed: the overlap, by manifold -----------------------------
  const std::shared_ptr<const mesh::TriMesh> wa = ma->Welded(),
                                             wb = mb->Welded();
  for (const auto& [w, body] : {std::pair{wa, &a}, std::pair{wb, &b}})
    if (!w->Closed()) {
      noVolume(*body);
      out.volumeRefused = "the tessellation of body '" + body->name +
                          "' does not close, so it bounds no volume to "
                          "weigh the overlap by: run check_geometry on it";
      return out;
    }
  const glm::dmat4 I(1.0);
  const mesh::TriMesh placedA = xfA == I ? *wa : mesh::Transformed(*wa, xfA);
  const mesh::TriMesh placedB = xfB == I ? *wb : mesh::Transformed(*wb, xfB);
  mesh::TriMesh common;
  std::string err;
  if (!mesh::Boolean(placedA, placedB, mesh::BooleanOp::Intersect, common,
                     err)) {
    noVolume(a.IsMesh() ? a : b);
    out.volumeRefused = "the overlap could not be weighed: " + err;
    return out;
  }
  for (mesh::TriMesh& piece : Pieces(common)) {
    const double v = piece.Volume();
    if (!(v > 1e-9))
      continue;
    const auto width = ThinnestWidth(piece);
    if (!width || width->width <= kFuzzMm)
      continue; // a seat, as the exact check's fuzz reads one
    Measure::SetContact::Site site;
    site.volume = v;
    site.centroid = mesh::ComputeMassProperties(piece).centroid;
    piece.Bounds(site.lo, site.hi);
    if (wantDepth) {
      site.depth = width->width;
      site.depthDir = width->direction;
      if (!out.depthKnown || width->width > out.depth) {
        out.depthKnown = true;
        out.depth = width->width;
        out.depthDir = width->direction;
      }
    }
    out.volume += v;
    out.sites.push_back(site);
    if (wantPieces)
      out.pieces.push_back(
          std::make_shared<const mesh::TriMesh>(std::move(piece)));
  }
  if (out.sites.empty()) {
    out.state = PairContact::State::Touching;
    return out;
  }
  std::stable_sort(
      out.sites.begin(), out.sites.end(),
      [](const auto& x, const auto& y) { return x.volume > y.volume; });
  return out;
}

} // namespace meshmeasure
