// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/mesh/Hull.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <map>
#include <queue>
#include <set>
#include <unordered_map>
#include <utility>

namespace hull {

namespace {

constexpr double kEpsDedup = 1e-9;
// How far outside the hull so far (in units of the points' bounding-box
// diagonal) a point must lie to be added, tried in this order. A point
// nearer than that is taken as on the hull. Nodes along a ruled surface's
// rulings (a thread's crest) lie a hair either side of one line; with the
// first tolerance at 1e-10 each made a sliver triangle whose normal was
// noise, and the merged face's loop folded back on itself (an OCC
// "self-intersecting wire"). When the faces still come out folded the next
// tolerance is tried: the hull then lies inside the points' by at most
// that tolerance, 1e-6 of the diagonal at the last.
constexpr std::array<double, 3> kEpsPlaneTries = {1e-8, 1e-7, 1e-6};
constexpr double kEpsVis = 1e-11;

struct TriFace {
  uint32_t v[3] = {0, 0, 0};
  uint32_t adj[3] = {0, 0, 0}; // neighbor across edge (v[e], v[(e+1)%3])
  glm::dvec3 n{0.0};
  double d = 0.0;
  bool alive = true;
  std::vector<uint32_t> outside;
};

bool ComputePlane(const std::vector<glm::dvec3>& pts, uint32_t a, uint32_t b,
                  uint32_t c, const glm::dvec3& interior, glm::dvec3& nOut,
                  double& dOut) {
  const glm::dvec3 cr = glm::cross(pts[b] - pts[a], pts[c] - pts[a]);
  const double len = glm::length(cr);
  if (len <= 1e-15)
    return false;
  glm::dvec3 n = cr / len;
  double d = glm::dot(n, pts[a]);
  if (glm::dot(n, interior) - d > 0.0) {
    n = -n;
    d = -d;
  }
  nOut = n;
  dOut = d;
  return true;
}

std::vector<uint32_t>
DeduplicatePoints(const std::vector<glm::dvec3>& normPts) {
  std::vector<uint32_t> order(normPts.size());
  for (size_t i = 0; i < normPts.size(); i++)
    order[i] = static_cast<uint32_t>(i);
  std::sort(order.begin(), order.end(), [&](uint32_t a, uint32_t b) {
    if (normPts[a].x != normPts[b].x)
      return normPts[a].x < normPts[b].x;
    if (normPts[a].y != normPts[b].y)
      return normPts[a].y < normPts[b].y;
    return normPts[a].z < normPts[b].z;
  });

  std::vector<uint32_t> unique;
  unique.reserve(normPts.size());
  const double eps2 = kEpsDedup * kEpsDedup;
  for (size_t k = 0; k < order.size(); k++) {
    const uint32_t idx = order[k];
    const glm::dvec3& p = normPts[idx];
    bool dup = false;
    for (size_t back = unique.size(); back > 0; back--) {
      const glm::dvec3& q = normPts[unique[back - 1]];
      if (p.x - q.x > kEpsDedup)
        break;
      const glm::dvec3 diff = p - q;
      if (glm::dot(diff, diff) <= eps2) {
        dup = true;
        break;
      }
    }
    if (!dup)
      unique.push_back(idx);
  }
  return unique;
}

double DistPointLineSq(const glm::dvec3& p, const glm::dvec3& a,
                       const glm::dvec3& abDir) {
  const glm::dvec3 ap = p - a;
  const glm::dvec3 perp = ap - abDir * glm::dot(ap, abDir);
  return glm::dot(perp, perp);
}

int EdgeIndexOf(const TriFace& f, uint32_t u, uint32_t v) {
  for (int e = 0; e < 3; e++)
    if (f.v[e] == u && f.v[(e + 1) % 3] == v)
      return e;
  return -1;
}

} // namespace

std::expected<std::vector<glm::dvec2>, std::string>
Compute2D(const std::vector<glm::dvec2>& points) {
  for (size_t i = 0; i < points.size(); i++)
    if (!std::isfinite(points[i].x) || !std::isfinite(points[i].y))
      return std::unexpected("2D hull: point[" + std::to_string(i) +
                             "] is not finite");
  if (points.size() < 3)
    return std::unexpected(
        "2D hull needs at least 3 non-collinear points (got " +
        std::to_string(points.size()) + ")");

  glm::dvec2 lo(std::numeric_limits<double>::infinity());
  glm::dvec2 hi(-std::numeric_limits<double>::infinity());
  for (const glm::dvec2& p : points) {
    lo = glm::min(lo, p);
    hi = glm::max(hi, p);
  }
  const double diag = glm::length(hi - lo);
  if (diag <= 1e-12)
    return std::unexpected(
        "2D hull needs at least 3 non-collinear points (points coincide)");

  const double eps = 1e-9 * diag;
  std::vector<glm::dvec2> sorted = points;
  std::sort(sorted.begin(), sorted.end(),
            [](const glm::dvec2& a, const glm::dvec2& b) {
              return a.x != b.x ? a.x < b.x : a.y < b.y;
            });
  std::vector<glm::dvec2> pts;
  pts.reserve(sorted.size());
  for (const glm::dvec2& p : sorted) {
    bool dup = false;
    for (size_t back = pts.size(); back > 0; back--) {
      if (p.x - pts[back - 1].x > eps)
        break;
      if (glm::length(p - pts[back - 1]) <= eps) {
        dup = true;
        break;
      }
    }
    if (!dup)
      pts.push_back(p);
  }
  if (pts.size() < 3)
    return std::unexpected(
        "2D hull needs at least 3 non-collinear points (only " +
        std::to_string(pts.size()) + " distinct points)");

  const double areaEps = 1e-10 * diag * diag;
  const auto cross = [](const glm::dvec2& o, const glm::dvec2& a,
                        const glm::dvec2& b) {
    return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
  };

  std::vector<glm::dvec2> hull;
  hull.reserve(pts.size() + 1);
  for (const glm::dvec2& p : pts) {
    while (hull.size() >= 2 &&
           cross(hull[hull.size() - 2], hull.back(), p) <= areaEps)
      hull.pop_back();
    hull.push_back(p);
  }
  const size_t lowerSize = hull.size();
  for (size_t i = pts.size(); i-- > 0;) {
    const glm::dvec2& p = pts[i];
    while (hull.size() > lowerSize &&
           cross(hull[hull.size() - 2], hull.back(), p) <= areaEps)
      hull.pop_back();
    hull.push_back(p);
  }
  if (!hull.empty())
    hull.pop_back();

  if (hull.size() < 3)
    return std::unexpected(
        "2D hull needs at least 3 non-collinear points (points are collinear)");

  double twiceArea = 0.0;
  for (size_t i = 0; i < hull.size(); i++) {
    const glm::dvec2& a = hull[i];
    const glm::dvec2& b = hull[(i + 1) % hull.size()];
    twiceArea += a.x * b.y - b.x * a.y;
  }
  if (twiceArea <= areaEps)
    return std::unexpected(
        "2D hull needs at least 3 non-collinear points (points are collinear)");

  return hull;
}

bool FaceOrderLess(const Face& a, const Face& b) {
  const auto keyOf = [](const Face& f) {
    const auto q = [](double v) { return std::llround(v * 1e9); };
    return std::array<long long, 4>{q(f.normal.x), q(f.normal.y), q(f.normal.z),
                                    q(f.offset)};
  };
  return keyOf(a) < keyOf(b);
}

namespace {

// One quickhull at the tolerance `kEpsPlane` (see kEpsPlaneTries).
std::expected<Hull, std::string>
Compute3DAt(const std::vector<glm::dvec3>& points, const double kEpsPlane) {
  for (size_t i = 0; i < points.size(); i++)
    if (!std::isfinite(points[i].x) || !std::isfinite(points[i].y) ||
        !std::isfinite(points[i].z))
      return std::unexpected("point[" + std::to_string(i) + "] is not finite");
  if (points.size() < 4)
    return std::unexpected("fewer than 4 points (" +
                           std::to_string(points.size()) + ")");

  glm::dvec3 lo(std::numeric_limits<double>::infinity());
  glm::dvec3 hi(-std::numeric_limits<double>::infinity());
  for (const glm::dvec3& p : points) {
    lo = glm::min(lo, p);
    hi = glm::max(hi, p);
  }
  const glm::dvec3 center = 0.5 * (lo + hi);
  const double scale = glm::length(hi - lo);
  if (scale <= 1e-12)
    return std::unexpected("points coincide (zero bounding box)");

  std::vector<glm::dvec3> normPts(points.size());
  for (size_t i = 0; i < points.size(); i++)
    normPts[i] = (points[i] - center) / scale;

  const std::vector<uint32_t> uniq = DeduplicatePoints(normPts);
  if (uniq.size() < 4)
    return std::unexpected("fewer than 4 distinct points (" +
                           std::to_string(uniq.size()) + ")");

  // Compact unique points into P[0..N-1].
  std::vector<glm::dvec3> P(uniq.size());
  for (size_t i = 0; i < uniq.size(); i++)
    P[i] = normPts[uniq[i]];
  const uint32_t N = static_cast<uint32_t>(P.size());

  // 1. Initial tetrahedron: max extreme pair -> farthest from line -> farthest
  // from plane.
  uint32_t ext[6] = {0, 0, 0, 0, 0, 0};
  for (uint32_t i = 1; i < N; i++) {
    if (P[i].x < P[ext[0]].x)
      ext[0] = i;
    if (P[i].x > P[ext[1]].x)
      ext[1] = i;
    if (P[i].y < P[ext[2]].y)
      ext[2] = i;
    if (P[i].y > P[ext[3]].y)
      ext[3] = i;
    if (P[i].z < P[ext[4]].z)
      ext[4] = i;
    if (P[i].z > P[ext[5]].z)
      ext[5] = i;
  }
  uint32_t i0 = 0, i1 = 1;
  double maxDist2 = -1.0;
  for (int a = 0; a < 6; a++) {
    for (int b = a + 1; b < 6; b++) {
      const glm::dvec3 d = P[ext[b]] - P[ext[a]];
      const double d2 = glm::dot(d, d);
      if (d2 > maxDist2) {
        maxDist2 = d2;
        i0 = ext[a];
        i1 = ext[b];
      }
    }
  }
  if (maxDist2 <= kEpsDedup * kEpsDedup)
    return std::unexpected("points coincide");

  const glm::dvec3 lineDir = glm::normalize(P[i1] - P[i0]);
  uint32_t i2 = 0;
  double maxLineD2 = -1.0;
  for (uint32_t i = 0; i < N; i++) {
    if (i == i0 || i == i1)
      continue;
    const double d2 = DistPointLineSq(P[i], P[i0], lineDir);
    if (d2 > maxLineD2) {
      maxLineD2 = d2;
      i2 = i;
    }
  }
  if (maxLineD2 <= kEpsDedup * kEpsDedup)
    return std::unexpected("points are collinear");

  glm::dvec3 baseN = glm::normalize(glm::cross(P[i1] - P[i0], P[i2] - P[i0]));
  double baseD = glm::dot(baseN, P[i0]);
  uint32_t i3 = 0;
  double maxPlaneD = -1.0;
  for (uint32_t i = 0; i < N; i++) {
    if (i == i0 || i == i1 || i == i2)
      continue;
    const double dist = std::abs(glm::dot(baseN, P[i]) - baseD);
    if (dist > maxPlaneD) {
      maxPlaneD = dist;
      i3 = i;
    }
  }
  if (maxPlaneD <= 1e-8)
    return std::unexpected("all points are coplanar");

  if (glm::dot(baseN, P[i3]) - baseD > 0.0)
    std::swap(i1, i2);

  const glm::dvec3 interior = 0.25 * (P[i0] + P[i1] + P[i2] + P[i3]);

  std::vector<TriFace> faces(4);
  faces[0].v[0] = i0;
  faces[0].v[1] = i1;
  faces[0].v[2] = i2;
  faces[0].adj[0] = 1;
  faces[0].adj[1] = 2;
  faces[0].adj[2] = 3;

  faces[1].v[0] = i0;
  faces[1].v[1] = i3;
  faces[1].v[2] = i1;
  faces[1].adj[0] = 3;
  faces[1].adj[1] = 2;
  faces[1].adj[2] = 0;

  faces[2].v[0] = i1;
  faces[2].v[1] = i3;
  faces[2].v[2] = i2;
  faces[2].adj[0] = 1;
  faces[2].adj[1] = 3;
  faces[2].adj[2] = 0;

  faces[3].v[0] = i2;
  faces[3].v[1] = i3;
  faces[3].v[2] = i0;
  faces[3].adj[0] = 2;
  faces[3].adj[1] = 1;
  faces[3].adj[2] = 0;

  for (uint32_t f = 0; f < 4; f++) {
    if (!ComputePlane(P, faces[f].v[0], faces[f].v[1], faces[f].v[2], interior,
                      faces[f].n, faces[f].d))
      return std::unexpected("degenerate initial simplex");
  }

  for (uint32_t i = 0; i < N; i++) {
    if (i == i0 || i == i1 || i == i2 || i == i3)
      continue;
    double best = kEpsPlane;
    int bestF = -1;
    for (int f = 0; f < 4; f++) {
      const double dist = glm::dot(faces[f].n, P[i]) - faces[f].d;
      if (dist > best) {
        best = dist;
        bestF = f;
      }
    }
    if (bestF >= 0)
      faces[bestF].outside.push_back(i);
  }

  std::queue<uint32_t> work;
  for (uint32_t f = 0; f < 4; f++)
    if (!faces[f].outside.empty())
      work.push(f);

  std::vector<uint8_t> visMark(4, 0);
  uint8_t visTag = 0;

  struct HorizonEdge {
    uint32_t u = 0;
    uint32_t v = 0;
    uint32_t oppFace = 0;
    int oppEdge = 0;
  };

  while (!work.empty()) {
    const uint32_t seed = work.front();
    work.pop();
    if (!faces[seed].alive || faces[seed].outside.empty())
      continue;

    uint32_t apex = faces[seed].outside[0];
    double maxDist = glm::dot(faces[seed].n, P[apex]) - faces[seed].d;
    for (size_t k = 1; k < faces[seed].outside.size(); k++) {
      const uint32_t pIdx = faces[seed].outside[k];
      const double dist = glm::dot(faces[seed].n, P[pIdx]) - faces[seed].d;
      if (dist > maxDist) {
        maxDist = dist;
        apex = pIdx;
      }
    }
    if (maxDist <= kEpsPlane) {
      faces[seed].outside.clear();
      continue;
    }

    visTag++;
    if (visTag == 0) {
      std::fill(visMark.begin(), visMark.end(), 0);
      visTag = 1;
    }
    if (visMark.size() < faces.size())
      visMark.resize(faces.size(), 0);

    std::vector<uint32_t> visible;
    std::queue<uint32_t> bfs;
    visMark[seed] = visTag;
    bfs.push(seed);
    while (!bfs.empty()) {
      const uint32_t f = bfs.front();
      bfs.pop();
      visible.push_back(f);
      for (int e = 0; e < 3; e++) {
        const uint32_t nb = faces[f].adj[e];
        if (!faces[nb].alive || visMark[nb] == visTag)
          continue;
        if (glm::dot(faces[nb].n, P[apex]) - faces[nb].d > kEpsVis) {
          visMark[nb] = visTag;
          bfs.push(nb);
        }
      }
    }

    // Ensure the boundary of `visible` is a single simple cycle (every
    // boundary vertex has out-degree 1): absorb any non-visible face pinched
    // by >=2 visible neighbors if needed.
    for (int repair = 0; repair < 64; repair++) {
      std::unordered_map<uint32_t, int> outDeg;
      for (uint32_t f : visible) {
        for (int e = 0; e < 3; e++) {
          const uint32_t nb = faces[f].adj[e];
          if (visMark[nb] != visTag)
            outDeg[faces[f].v[e]]++;
        }
      }
      bool pinch = false;
      for (const auto& [vert, deg] : outDeg)
        if (deg > 1)
          pinch = true;
      if (!pinch)
        break;
      bool added = false;
      for (uint32_t f : visible) {
        for (int e = 0; e < 3; e++) {
          const uint32_t nb = faces[f].adj[e];
          if (!faces[nb].alive || visMark[nb] == visTag)
            continue;
          int visNbs = 0;
          for (int ne = 0; ne < 3; ne++)
            if (visMark[faces[nb].adj[ne]] == visTag)
              visNbs++;
          if (visNbs >= 2) {
            visMark[nb] = visTag;
            visible.push_back(nb);
            added = true;
          }
        }
      }
      if (!added)
        break;
    }

    // Collect horizon edges and sort into a closed cycle.
    std::unordered_map<uint32_t, HorizonEdge> byStart;
    for (uint32_t f : visible) {
      for (int e = 0; e < 3; e++) {
        const uint32_t nb = faces[f].adj[e];
        if (visMark[nb] == visTag)
          continue;
        const uint32_t u = faces[f].v[e];
        const uint32_t v = faces[f].v[(e + 1) % 3];
        const int oe = EdgeIndexOf(faces[nb], v, u);
        if (oe < 0)
          return std::unexpected("internal quickhull topology error");
        byStart[u] = HorizonEdge{u, v, nb, oe};
      }
    }
    if (byStart.size() < 3)
      return std::unexpected("degenerate quickhull horizon");

    std::vector<HorizonEdge> horizon;
    horizon.reserve(byStart.size());
    uint32_t curU = byStart.begin()->first;
    for (size_t k = 0; k < byStart.size(); k++) {
      const auto it = byStart.find(curU);
      if (it == byStart.end())
        return std::unexpected("broken quickhull horizon loop");
      horizon.push_back(it->second);
      curU = it->second.v;
    }
    if (curU != horizon.front().u)
      return std::unexpected("unclosed quickhull horizon loop");

    std::vector<uint32_t> orphans;
    for (uint32_t f : visible) {
      for (uint32_t pIdx : faces[f].outside)
        if (pIdx != apex)
          orphans.push_back(pIdx);
      faces[f].outside.clear();
      faces[f].alive = false;
    }

    const uint32_t M = static_cast<uint32_t>(horizon.size());
    const uint32_t baseIdx = static_cast<uint32_t>(faces.size());
    faces.resize(baseIdx + M);
    visMark.resize(faces.size(), 0);

    for (uint32_t k = 0; k < M; k++) {
      const uint32_t nfIdx = baseIdx + k;
      TriFace& nf = faces[nfIdx];
      const HorizonEdge& he = horizon[k];
      nf.v[0] = he.u;
      nf.v[1] = he.v;
      nf.v[2] = apex;
      nf.adj[0] = he.oppFace;
      nf.adj[1] = baseIdx + ((k + 1) % M);
      nf.adj[2] = baseIdx + ((k + M - 1) % M);
      faces[he.oppFace].adj[he.oppEdge] = nfIdx;
      if (!ComputePlane(P, nf.v[0], nf.v[1], nf.v[2], interior, nf.n, nf.d)) {
        // Inherit neighbor plane fallback if tiny sliver cone triangle.
        nf.n = faces[he.oppFace].n;
        nf.d = glm::dot(nf.n, P[nf.v[0]]);
      }
    }

    for (uint32_t pIdx : orphans) {
      double best = kEpsPlane;
      int bestF = -1;
      for (uint32_t k = 0; k < M; k++) {
        const uint32_t nfIdx = baseIdx + k;
        const double dist = glm::dot(faces[nfIdx].n, P[pIdx]) - faces[nfIdx].d;
        if (dist > best) {
          best = dist;
          bestF = static_cast<int>(nfIdx);
        }
      }
      if (bestF >= 0)
        faces[bestF].outside.push_back(pIdx);
    }

    for (uint32_t k = 0; k < M; k++)
      if (!faces[baseIdx + k].outside.empty())
        work.push(baseIdx + k);
  }

  // 2. Merge coplanar adjacent triangles into single planar polygon faces.
  // Keep vertex deviation in world space <= 1e-7 mm (Precision::Confusion) so
  // OpenCASCADE sews every merged polygon onto an exact plane. A vertex is
  // held to 3e-8 mm of the first triangle's plane: the face's own plane is
  // fitted to its loop afterwards, and a twisted quad whose corners sat 1e-7
  // either side of the first plane lay 1.65e-7 off the fitted one.
  const double coplanarPlaneTol = std::min(1e-8, 3e-8 / std::max(scale, 1.0));
  const double coplanarNormalDot = 1.0 - 1e-9;

  std::vector<uint8_t> merged(faces.size(), 0);
  std::vector<glm::dvec3> worldPts(N);
  for (uint32_t i = 0; i < N; i++)
    worldPts[i] = center + scale * P[i];

  struct RawFace {
    std::vector<uint32_t> loop;
    glm::dvec3 refN{0.0};
  };
  std::vector<RawFace> raw;

  // A triangle with no area to speak of -- its apex on the line of its
  // longest edge, as a point a hair off a column of others makes -- has a
  // normal that is noise, so no plane test merges it, and as a face of its
  // own it folds the boundary back. Where its apex is on the plane of the
  // face across its longest edge (as near as a merge holds a vertex) it
  // goes to that face: its loop gains the apex as a straight corner, which
  // the faces across the sliver's other two edges end their edges at. One
  // whose apex is off that plane stays a thin triangle of its own.
  std::vector<uint32_t> host(faces.size(), UINT32_MAX);
  for (uint32_t t = 0; t < faces.size(); t++) {
    if (!faces[t].alive)
      continue;
    int longest = 0;
    double l2max = -1.0;
    for (int e = 0; e < 3; e++) {
      const glm::dvec3 d = P[faces[t].v[(e + 1) % 3]] - P[faces[t].v[e]];
      if (glm::dot(d, d) > l2max) {
        l2max = glm::dot(d, d);
        longest = e;
      }
    }
    const glm::dvec3 cr = glm::cross(P[faces[t].v[1]] - P[faces[t].v[0]],
                                     P[faces[t].v[2]] - P[faces[t].v[0]]);
    const uint32_t h = faces[t].adj[longest];
    const glm::dvec3& apex = P[faces[t].v[(longest + 2) % 3]];
    if (l2max > 0.0 && glm::length(cr) / std::sqrt(l2max) < kEpsPlane &&
        std::abs(glm::dot(faces[h].n, apex) - faces[h].d) <= coplanarPlaneTol)
      host[t] = h;
  }

  // Seeds with an area first: a sliver is taken in by its host's region.
  for (uint32_t k = 0; k < 2 * faces.size(); k++) {
    const uint32_t seed = k % static_cast<uint32_t>(faces.size());
    if (!faces[seed].alive || merged[seed] ||
        (k < faces.size() && host[seed] != UINT32_MAX))
      continue;
    merged[seed] = 1;
    std::vector<uint32_t> region{seed};
    std::queue<uint32_t> q;
    q.push(seed);
    const glm::dvec3 refN = faces[seed].n;
    const double refD = faces[seed].d;

    while (!q.empty()) {
      const uint32_t f = q.front();
      q.pop();
      for (int e = 0; e < 3; e++) {
        const uint32_t nb = faces[f].adj[e];
        if (!faces[nb].alive || merged[nb])
          continue;
        if (host[nb] == f) {
          merged[nb] = 1;
          region.push_back(nb);
          q.push(nb);
          continue;
        }
        if (glm::dot(refN, faces[nb].n) < coplanarNormalDot)
          continue;
        bool onPlane = true;
        for (int j = 0; j < 3; j++) {
          if (std::abs(glm::dot(refN, P[faces[nb].v[j]]) - refD) >
              coplanarPlaneTol) {
            onPlane = false;
            break;
          }
        }
        if (!onPlane)
          continue;
        merged[nb] = 1;
        region.push_back(nb);
        q.push(nb);
      }
    }

    std::set<uint32_t> regionSet(region.begin(), region.end());
    std::unordered_map<uint32_t, uint32_t> nextVert;
    for (uint32_t f : region) {
      for (int e = 0; e < 3; e++) {
        if (!regionSet.count(faces[f].adj[e])) {
          const uint32_t u = faces[f].v[e];
          const uint32_t v = faces[f].v[(e + 1) % 3];
          nextVert[u] = v;
        }
      }
    }
    if (nextVert.size() < 3)
      continue;

    std::vector<uint32_t> loop;
    loop.reserve(nextVert.size());
    const uint32_t startV = nextVert.begin()->first;
    uint32_t cur = startV;
    for (size_t step = 0; step < nextVert.size(); step++) {
      loop.push_back(cur);
      const auto it = nextVert.find(cur);
      if (it == nextVert.end())
        break;
      cur = it->second;
      if (cur == startV)
        break;
    }
    if (loop.size() < 3 || cur != startV)
      return std::unexpected("coplanar merge produced unclosed polygon");
    raw.push_back({std::move(loop), refN});
  }

  // A vertex that lies on a straight run of a face's boundary is dropped
  // from the loops only where EVERY face holding it drops it: when exactly
  // two faces meet at it (the two sides of one hull edge), and it is
  // collinear with its neighbours there, which the two loops share. Where a
  // third face has it as a corner -- a hull vertex 1e-7 mm off the line of
  // a long edge, as the columns of nodes along a thread's crest make --
  // dropping it from the face it is straight in left that face's edge
  // passing a vertex its neighbours' edges end at: a T-junction, edges
  // used once, and a solid that failed its validity check.
  std::vector<uint32_t> valence(N, 0);
  for (const RawFace& rf : raw)
    for (uint32_t vi : rf.loop)
      valence[vi]++;
  std::vector<uint8_t> drop(N, 0);
  for (const RawFace& rf : raw) {
    const std::vector<uint32_t>& loop = rf.loop;
    for (size_t i = 0; i < loop.size(); i++) {
      if (valence[loop[i]] != 2)
        continue;
      const glm::dvec3& a = worldPts[loop[(i + loop.size() - 1) % loop.size()]];
      const glm::dvec3& b = worldPts[loop[i]];
      const glm::dvec3& c = worldPts[loop[(i + 1) % loop.size()]];
      const glm::dvec3 ab = b - a;
      const glm::dvec3 bc = c - b;
      const double lab = glm::length(ab);
      const double lbc = glm::length(bc);
      if (lab <= 1e-12 || lbc <= 1e-12) {
        drop[loop[i]] = 1;
        continue;
      }
      const glm::dvec3 u = ab / lab;
      const glm::dvec3 v = bc / lbc;
      if (glm::length(glm::cross(u, v)) < 1e-7 && glm::dot(u, v) > 0.0)
        drop[loop[i]] = 1;
    }
  }
  // Keep every loop a polygon: a face that would lose all but two corners
  // keeps its vertices, and so does its neighbour, which holds them too.
  for (bool again = true; again;) {
    again = false;
    for (const RawFace& rf : raw) {
      size_t kept = 0;
      for (uint32_t vi : rf.loop)
        kept += drop[vi] ? 0 : 1;
      if (kept >= 3)
        continue;
      for (uint32_t vi : rf.loop)
        if (drop[vi]) {
          drop[vi] = 0;
          again = true;
        }
    }
  }

  Hull out;
  std::vector<uint32_t> vertRemap(N, UINT32_MAX);
  for (RawFace& rf : raw) {
    std::vector<uint32_t> loop;
    loop.reserve(rf.loop.size());
    for (uint32_t vi : rf.loop)
      if (!drop[vi])
        loop.push_back(vi);
    const glm::dvec3 refN = rf.refN;

    // Newell normal in world space, oriented outward matching refN.
    glm::dvec3 newell(0.0);
    for (size_t i = 0; i < loop.size(); i++) {
      const glm::dvec3& a = worldPts[loop[i]];
      const glm::dvec3& b = worldPts[loop[(i + 1) % loop.size()]];
      newell.x += (a.y - b.y) * (a.z + b.z);
      newell.y += (a.z - b.z) * (a.x + b.x);
      newell.z += (a.x - b.x) * (a.y + b.y);
    }
    const double nLen = glm::length(newell);
    glm::dvec3 faceN = nLen > 1e-15 ? (newell / nLen) : refN;
    if (glm::dot(faceN, refN) < 0.0) {
      faceN = -faceN;
      std::reverse(loop.begin(), loop.end());
    }
    double faceD = 0.0;
    for (uint32_t vi : loop)
      faceD += glm::dot(faceN, worldPts[vi]);
    faceD /= static_cast<double>(loop.size());

    Face hf;
    hf.normal = faceN;
    hf.offset = faceD;
    hf.loop.reserve(loop.size());
    for (uint32_t vi : loop) {
      if (vertRemap[vi] == UINT32_MAX) {
        vertRemap[vi] = static_cast<uint32_t>(out.vertices.size());
        out.vertices.push_back(worldPts[vi]);
      }
      hf.loop.push_back(vertRemap[vi]);
    }
    out.faces.push_back(std::move(hf));
  }

  std::stable_sort(out.faces.begin(), out.faces.end(), FaceOrderLess);

  // Rotate each face loop to start at its smallest vertex index for
  // deterministic vertex order too.
  for (Face& f : out.faces) {
    auto it = std::min_element(f.loop.begin(), f.loop.end());
    std::rotate(f.loop.begin(), it, f.loop.end());
  }

  return out;
}

// '' when no face's boundary turns back along itself (to within 1e-7 mm,
// the tolerance the solid is built to) and every edge pairs
// with one neighbour's edge the other way, else what is wrong. A corner
// may be reflex by what a tolerance let in (a sliver taken into its host
// face, a point within the tolerance of the hull); turning back is a
// boundary that crosses itself, which no solid is built on.
std::string FoldIn(const Hull& h) {
  const double tol = 1e-7; // mm: Precision::Confusion, what OCC holds
  std::map<std::pair<uint32_t, uint32_t>, int> uses;
  for (size_t fi = 0; fi < h.faces.size(); fi++) {
    const Face& f = h.faces[fi];
    const size_t n = f.loop.size();
    for (size_t i = 0; i < n; i++) {
      const glm::dvec3& a = h.vertices[f.loop[i]];
      const glm::dvec3& b = h.vertices[f.loop[(i + 1) % n]];
      const glm::dvec3& c = h.vertices[f.loop[(i + 2) % n]];
      const glm::dvec3 u = b - a;
      const glm::dvec3 v = c - b;
      // The boundary turns back at b: on, or a hair off, the line through
      // a and c, and heading back the way it came.
      const double ac = glm::length(c - a);
      const double out =
          ac > 0.0 ? glm::dot(glm::cross(u, v), f.normal) / ac : 0.0;
      if (glm::dot(u, v) < 0.0 && std::abs(out) < tol)
        return "face " + std::to_string(fi) + " folds back on itself";
      uses[{f.loop[i], f.loop[(i + 1) % n]}]++;
    }
  }
  for (const auto& [e, count] : uses)
    if (count != 1 || !uses.contains({e.second, e.first}))
      return "an edge is not two faces' edge";
  return "";
}

} // namespace

std::expected<Hull, std::string>
Compute3D(const std::vector<glm::dvec3>& points, const double fromTolerance) {
  std::string why =
      "no tolerance from " + std::to_string(fromTolerance) + " is left to try";
  for (const double eps : kEpsPlaneTries) {
    if (eps < fromTolerance * (1.0 - 1e-9))
      continue;
    auto h = Compute3DAt(points, eps);
    if (!h)
      return h; // a refusal of the points, not of the tolerance
    why = FoldIn(*h);
    if (why.empty()) {
      h->tolerance = eps;
      return h;
    }
  }
  return std::unexpected("the points are too nearly degenerate to hull: " +
                         why);
}

} // namespace hull
