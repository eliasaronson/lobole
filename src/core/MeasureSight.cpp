// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/MeasureSight.h"

#include "core/Document.h"
#include "core/ElementHistory.h"
#include "core/Occurrence.h"
#include "core/Parallel.h"

#include <BRepBuilderAPI_Copy.hxx>
#include <IntCurvesFace_ShapeIntersector.hxx>
#include <Precision.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Datum3D.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Dir.hxx>
#include <gp_Lin.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <limits>
#include <map>
#include <mutex>
#include <numbers>
#include <optional>
#include <set>
#include <unordered_map>
#include <unordered_set>

namespace sight {
namespace {

constexpr size_t kRefineWorkers = 8;
constexpr size_t kMaxWorstLines = 64;

void TransformBox(const glm::dmat4& m, const glm::dvec3& lo,
                  const glm::dvec3& hi, glm::dvec3& outLo, glm::dvec3& outHi) {
  outLo = glm::dvec3(1e300);
  outHi = glm::dvec3(-1e300);
  for (int i = 0; i < 8; i++) {
    const glm::dvec3 c((i & 1) ? hi.x : lo.x, (i & 2) ? hi.y : lo.y,
                       (i & 4) ? hi.z : lo.z);
    const glm::dvec3 p = glm::dvec3(m * glm::dvec4(c, 1.0));
    outLo = glm::min(outLo, p);
    outHi = glm::max(outHi, p);
  }
}

double RayBoxSeg(const glm::dvec3& p, const glm::dvec3& inv,
                 const glm::dvec3& lo, const glm::dvec3& hi, double tMax,
                 double pad) {
  double t0 = 0.0, t1 = tMax;
  for (int i = 0; i < 3; i++) {
    double a = ((lo[i] - pad) - p[i]) * inv[i];
    double b = ((hi[i] + pad) - p[i]) * inv[i];
    if (a > b)
      std::swap(a, b);
    if (a > t0)
      t0 = a;
    if (b < t1)
      t1 = b;
    if (t0 > t1)
      return std::numeric_limits<double>::infinity();
  }
  return t0;
}

std::string IdPathOf(const std::vector<uint64_t>& chain) {
  std::string out;
  for (size_t i = 0; i < chain.size(); i++) {
    if (i > 0)
      out += '/';
    out += std::to_string(chain[i]);
  }
  return out;
}

std::vector<uint64_t> ParseIdPath(const std::string& path) {
  std::vector<uint64_t> chain;
  size_t at = 0;
  while (at <= path.size()) {
    const size_t slash = path.find('/', at);
    const std::string seg = path.substr(
        at, slash == std::string::npos ? std::string::npos : slash - at);
    if (!seg.empty())
      chain.push_back(std::stoull(seg));
    if (slash == std::string::npos)
      break;
    at = slash + 1;
  }
  return chain;
}

bool ChainStartsWith(const std::vector<uint64_t>& full,
                     const std::vector<uint64_t>& prefix) {
  return full.size() >= prefix.size() &&
         std::equal(prefix.begin(), prefix.end(), full.begin());
}

std::string ElementNameFor(const Scene::Item& item, uint32_t faceIndex) {
  if (item.body.IsMesh()) {
    if (const std::string* n = item.body.elementMap.NameOf(0))
      return *n;
    if (!item.body.elementMap.names.empty())
      return item.body.elementMap.names.begin()->second;
    return "mesh";
  }
  if (const std::string* n =
          item.body.elementMap.NameOf(static_cast<int>(faceIndex)))
    return *n;
  return "face" + std::to_string(faceIndex);
}

// A copy of `face` that a worker owns outright (its own TShapes, geometry,
// and location datum) so concurrent B-Rep ray casts never contend on shared
// TopLoc_Location reference counts.
TopoDS_Shape PrivateFace(const TopoDS_Shape& face) {
  TopoDS_Shape placed = face;
  if (!face.Location().IsIdentity()) {
    const gp_Trsf trsf = face.Location().Transformation();
    placed.Location(trsf.Form() == gp_Identity
                        ? TopLoc_Location()
                        : TopLoc_Location(new TopLoc_Datum3D(trsf)));
  }
  return BRepBuilderAPI_Copy(placed, Standard_True, Standard_True).Shape();
}

struct IntersectorCache {
  std::unordered_map<uint64_t, std::unique_ptr<IntCurvesFace_ShapeIntersector>>
      byKey;

  IntCurvesFace_ShapeIntersector* Get(const Scene::Item& item,
                                      uint32_t faceIndex) {
    if (faceIndex >= item.bRepFaces.size())
      return nullptr;
    const uint64_t key = (static_cast<uint64_t>(item.index) << 32) | faceIndex;
    const auto it = byKey.find(key);
    if (it != byKey.end())
      return it->second.get();
    auto inter = std::make_unique<IntCurvesFace_ShapeIntersector>();
    const TopoDS_Shape copy = PrivateFace(item.bRepFaces[faceIndex]);
    inter->Load(copy, Precision::Confusion());
    IntCurvesFace_ShapeIntersector* raw = inter.get();
    byKey.emplace(key, std::move(inter));
    return raw;
  }
};

// The intersector caches of ONE evaluation. A cache is keyed on (item, face
// index), which names a face only within the scene it was built for: kept
// past the call (it was a thread_local once) it answered the next scene's
// grazes against the faces of the last one, so a cylinder grown since was
// still checked at its old radius. A task borrows a cache, uses it alone,
// and gives it back; every cache dies with the pool.
class IntersectorPool {
public:
  class Lease {
  public:
    Lease(IntersectorPool& pool, std::unique_ptr<IntersectorCache> cache)
        : m_pool(pool), m_cache(std::move(cache)) {}
    Lease(const Lease&) = delete;
    Lease& operator=(const Lease&) = delete;
    ~Lease() { m_pool.Give(std::move(m_cache)); }
    IntersectorCache& operator*() { return *m_cache; }
    IntersectorCache* operator->() { return m_cache.get(); }

  private:
    IntersectorPool& m_pool;
    std::unique_ptr<IntersectorCache> m_cache;
  };

  Lease Take() {
    std::lock_guard lock(m_mutex);
    if (m_free.empty())
      return Lease(*this, std::make_unique<IntersectorCache>());
    std::unique_ptr<IntersectorCache> c = std::move(m_free.back());
    m_free.pop_back();
    return Lease(*this, std::move(c));
  }

private:
  void Give(std::unique_ptr<IntersectorCache> c) {
    std::lock_guard lock(m_mutex);
    m_free.push_back(std::move(c));
  }

  std::mutex m_mutex;
  std::vector<std::unique_ptr<IntersectorCache>> m_free;
};

struct GrazeCandidate {
  size_t itemIndex = 0;
  double boxEntryT = 0.0;
  std::vector<uint32_t> faces;
};

struct RawHit {
  bool hit = false;
  double t = 1.0;
  size_t itemIndex = 0;
  uint32_t face = 0;
  glm::dvec3 point{0.0};
};

// A graze found while walking the items, its faces not yet looked for: the
// walk keeps only the grazes whose item it entered before the solid hit it
// ends with (`boxEntryT <= solidBest.t`), and on a car most of the items a
// line's box enters lie beyond that hit, so the face search -- the most
// costly part of a line -- is made only for the grazes that are kept, after
// the walk. Each is searched on the segment it was found on, clipped at the
// solid hit known then, so the faces are the ones the walk would have found.
struct PendingGraze {
  size_t itemIndex = 0;
  double boxEntryT = 0.0;
  glm::dvec3 p{0.0}, q{0.0}; // the item's frame
  // the mesh hit that was a graze (kept among the faces whatever the
  // search finds), or none: kept only when the search finds a face
  std::optional<uint32_t> hitFace;
};

std::atomic<uint64_t> g_grazeSearches{0};

// The grazes of `pending` whose item the walk entered no later than the
// solid hit `tBest`, each with the faces near its segment, in the order
// they were found.
void SettleGrazes(const std::vector<Scene::Item>& items,
                  const std::vector<PendingGraze>& pending, double tBest,
                  std::vector<GrazeCandidate>& grazes,
                  std::vector<uint32_t>& faceScratch) {
  for (const PendingGraze& g : pending) {
    if (g.boxEntryT > tBest)
      continue;
    const Scene::Item& item = items[g.itemIndex];
    g_grazeSearches.fetch_add(1, std::memory_order_relaxed);
    faceScratch.clear();
    const bool grazed = item.collideMesh->SegmentNearFaces(
        g.p, g.q, item.deflection, faceScratch);
    if (g.hitFace) {
      if (std::find(faceScratch.begin(), faceScratch.end(), *g.hitFace) ==
          faceScratch.end())
        faceScratch.push_back(*g.hitFace);
    } else if (!grazed) {
      continue;
    }
    grazes.push_back({g.itemIndex, g.boxEntryT, faceScratch});
  }
}

// Keeps `SegmentNearFaces` from flagging a sample's own body at the backed-off
// endpoint `a` or `b` where oblique incidence leaves `|b - Q| = deflection`.
struct EndpointGrazeGuard {
  bool hasStart = false;
  size_t startItem = 0;
  glm::dvec3 startNormal{0.0};
  bool hasEnd = false;
  size_t endItem = 0;
  glm::dvec3 endNormal{0.0};
  glm::dvec3 dir{0.0};
  double segLen = 0.0;
};

inline bool GrazeSegmentForItem(const EndpointGrazeGuard* guard, size_t idx,
                                double itemDefl, double tMax,
                                const glm::dvec3& pLoc,
                                const glm::dvec3& qLocEnd, glm::dvec3& outP,
                                glm::dvec3& outQ) {
  double t0 = 0.0;
  double t1 = tMax;
  if (guard != nullptr && guard->segLen > 0.0) {
    if (guard->hasStart && idx == guard->startItem) {
      const double c =
          std::max(0.2, std::abs(glm::dot(guard->startNormal, guard->dir)));
      t0 = std::min(0.5, 1.05 * itemDefl / (c * guard->segLen));
    }
    if (guard->hasEnd && idx == guard->endItem) {
      const double c =
          std::max(0.2, std::abs(glm::dot(guard->endNormal, -guard->dir)));
      t1 = std::min(t1,
                    1.0 - std::min(0.5, 1.05 * itemDefl / (c * guard->segLen)));
    }
  }
  if (t0 >= t1)
    return false;
  const glm::dvec3 dLoc = qLocEnd - pLoc;
  outP = pLoc + dLoc * t0;
  outQ = pLoc + dLoc * t1;
  return true;
}

// The first crossing of `mesh` past a graze hit `first` that is not itself a
// graze: a wall of the same body crossed in its interior further along. The
// refinement settles only the faces near the graze, so without it a body
// whose first crossing was a graze that the B-Rep cleared (a line through
// the sliver between a hole's rim and its chords) lost every later
// crossing, and a wall behind the hole read clear.
std::optional<collide::Mesh::RayHit>
SolidCrossingAfter(const collide::Mesh& mesh,
                   const collide::Mesh::RayHit& first, const glm::dvec3& p,
                   const glm::dvec3& q, double deflection) {
  for (const collide::Mesh::RayHit& h : mesh.SegmentAll(p, q)) {
    if (h.t <= first.t)
      continue;
    if (!mesh.IsGrazeHit(h, p, q, deflection))
      return h;
  }
  return std::nullopt;
}

// Evaluates [A, B] against a BVH of items, skipping `isIgnored(itemIndex)`.
// Populates `solidBest` (earliest non-graze mesh hit) and any `grazes` whose
// expanded item box entered at or before `solidBest.t`.
template <typename IgnorePred>
void MeshEvalSegment(const std::vector<Scene::Item>& items,
                     const std::vector<size_t>& itemOrder, const auto& nodes,
                     const glm::dvec3& a, const glm::dvec3& b,
                     IgnorePred&& isIgnored, RawHit& solidBest,
                     std::vector<GrazeCandidate>& grazes,
                     std::vector<uint32_t>& faceScratch,
                     const EndpointGrazeGuard* guard = nullptr) {
  solidBest = RawHit{};
  grazes.clear();
  if (nodes.empty())
    return;
  thread_local std::vector<PendingGraze> pending;
  pending.clear();
  const glm::dvec3 dir = b - a;
  const double segLen = glm::length(dir);
  if (segLen <= 0.0)
    return;
  const glm::dvec3 inv(1.0 / dir.x, 1.0 / dir.y, 1.0 / dir.z);
  const double epsPad = 1e-9;

  std::array<std::pair<uint32_t, double>, 64> stack;
  size_t top = 0;
  const double rootT = RayBoxSeg(a, inv, nodes[0].lo, nodes[0].hi, 1.0,
                                 nodes[0].maxDeflection + epsPad);
  if (rootT > 1.0)
    return;
  stack[top++] = {0, rootT};

  while (top > 0) {
    const auto [ni, entryT] = stack[--top];
    if (entryT > solidBest.t)
      continue;
    const auto& n = nodes[ni];
    if (n.count > 0) {
      for (uint32_t i = 0; i < n.count; i++) {
        const size_t idx = itemOrder[n.start + i];
        if (isIgnored(idx))
          continue;
        const Scene::Item& item = items[idx];
        const double itemPad = item.deflection + epsPad;
        const double boxT =
            RayBoxSeg(a, inv, item.lo, item.hi, solidBest.t, itemPad);
        if (boxT > solidBest.t)
          continue;

        const glm::dvec3 pLoc = glm::dvec3(item.invWorld * glm::dvec4(a, 1.0));
        const glm::dvec3 qLocEnd =
            glm::dvec3(item.invWorld * glm::dvec4(b, 1.0));
        if (item.meshBvh) {
          const glm::dvec3 dirLoc = qLocEnd - pLoc;
          const mesh::Bvh::Hit h = item.meshBvh->Ray(pLoc, dirLoc, solidBest.t);
          if (h.hit && h.t <= solidBest.t) {
            solidBest.hit = true;
            solidBest.t = h.t;
            solidBest.itemIndex = idx;
            solidBest.face = 0;
            solidBest.point = a + dir * h.t;
          }
          continue;
        }
        if (!item.collideMesh)
          continue;

        const double tScale = solidBest.t;
        const glm::dvec3 qLocPruned = pLoc + (qLocEnd - pLoc) * tScale;
        const collide::Mesh::RayHit h =
            item.collideMesh->Segment(pLoc, qLocPruned);
        if (h.hit) {
          const double tWorld = h.t * tScale;
          if (!item.collideMesh->IsGrazeHit(h, pLoc, qLocPruned,
                                            item.deflection)) {
            if (tWorld <= solidBest.t) {
              solidBest.hit = true;
              solidBest.t = tWorld;
              solidBest.itemIndex = idx;
              solidBest.face = h.face;
              solidBest.point = a + dir * tWorld;
            }
          } else {
            pending.push_back({idx, boxT, pLoc, qLocPruned, h.face});
            if (const auto later = SolidCrossingAfter(
                    *item.collideMesh, h, pLoc, qLocPruned, item.deflection)) {
              const double tLater = later->t * tScale;
              if (tLater <= solidBest.t) {
                solidBest.hit = true;
                solidBest.t = tLater;
                solidBest.itemIndex = idx;
                solidBest.face = later->face;
                solidBest.point = a + dir * tLater;
              }
            }
          }
        } else {
          glm::dvec3 pGraze, qGraze;
          if (GrazeSegmentForItem(guard, idx, item.deflection, solidBest.t,
                                  pLoc, qLocEnd, pGraze, qGraze))
            pending.push_back({idx, boxT, pGraze, qGraze, std::nullopt});
        }
      }
      continue;
    }
    const auto& l = nodes[n.left];
    const auto& r = nodes[n.right];
    const double tl =
        RayBoxSeg(a, inv, l.lo, l.hi, solidBest.t, l.maxDeflection + epsPad);
    const double tr =
        RayBoxSeg(a, inv, r.lo, r.hi, solidBest.t, r.maxDeflection + epsPad);
    if (tl < tr) {
      if (tr <= solidBest.t)
        stack[top++] = {n.right, tr};
      if (tl <= solidBest.t)
        stack[top++] = {n.left, tl};
    } else {
      if (tl <= solidBest.t)
        stack[top++] = {n.left, tl};
      if (tr <= solidBest.t)
        stack[top++] = {n.right, tr};
    }
  }

  // Only the grazes whose expanded box started no later than solidBest.t.
  SettleGrazes(items, pending, solidBest.t, grazes, faceScratch);
}

// Where segment [a, a + dir] first runs inside `item`'s matter on the kept
// side of every plane (`t` in [0, 1]), or nothing. The stretches inside the
// matter are read off the mesh's crossings in order, the segment's start
// taken as outside (a line leaves a sample on another part); a crossing
// count left odd runs inside to the segment's end. Each plane keeps a
// t-interval of the line, and the first stretch that overlaps all of them
// by more than a micrometre blocks.
std::optional<double> ClippedMatterEntry(const Scene::Item& item,
                                         const glm::dvec3& pLoc,
                                         const glm::dvec3& qLoc,
                                         const glm::dvec3& a,
                                         const glm::dvec3& dir,
                                         const std::vector<ClipPlane>& planes) {
  double lo = 0.0, hi = 1.0;
  for (const ClipPlane& pl : planes) {
    const double s0 = glm::dot(a - pl.origin, pl.normal);
    const double ds = glm::dot(dir, pl.normal);
    if (std::abs(ds) < 1e-15) {
      if (s0 < 0.0)
        return std::nullopt;
      continue;
    }
    const double tz = -s0 / ds;
    if (ds > 0.0)
      lo = std::max(lo, tz);
    else
      hi = std::min(hi, tz);
  }
  const double len = glm::length(dir);
  const double eps = len > 0.0 ? 1e-3 / len : 0.0;
  if (hi - lo <= eps)
    return std::nullopt;
  std::vector<double> ts;
  if (item.meshBvh) {
    // a mesh body: its crossings one at a time along the segment
    double from = 0.0;
    for (int guard = 0; guard < 256 && from < 1.0; guard++) {
      const glm::dvec3 p0 = pLoc + (qLoc - pLoc) * from;
      const mesh::Bvh::Hit h = item.meshBvh->Ray(p0, qLoc - p0, 1.0);
      if (!h.hit)
        break;
      const double t = from + (1.0 - from) * h.t;
      ts.push_back(t);
      from = t + eps;
    }
  } else if (item.collideMesh) {
    for (const collide::Mesh::RayHit& h :
         item.collideMesh->SegmentAll(pLoc, qLoc))
      ts.push_back(h.t);
  } else {
    return std::nullopt;
  }
  std::sort(ts.begin(), ts.end());
  // two triangles meeting on the crossed edge report one crossing twice
  ts.erase(std::unique(ts.begin(), ts.end(),
                       [&](double x, double y) { return y - x <= eps * 1e-3; }),
           ts.end());
  for (size_t i = 0; i < ts.size(); i += 2) {
    const double in = ts[i];
    const double out = i + 1 < ts.size() ? ts[i + 1] : 1.0;
    const double s = std::max(in, lo), e = std::min(out, hi);
    if (e - s > eps)
      return s;
  }
  return std::nullopt;
}

// Evaluates [a, b] against a flat list of items (for `by` shields when small
// or when `by` explicitly includes reference items).
template <typename IgnorePred>
void MeshEvalList(
    const std::vector<Scene::Item>& items,
    const std::vector<size_t>& targetItems, const glm::dvec3& a,
    const glm::dvec3& b, IgnorePred&& isIgnored, RawHit& solidBest,
    std::vector<GrazeCandidate>& grazes, std::vector<uint32_t>& faceScratch,
    const EndpointGrazeGuard* guard = nullptr,
    const std::map<size_t, std::vector<ClipPlane>>* clips = nullptr) {
  solidBest = RawHit{};
  grazes.clear();
  const glm::dvec3 dir = b - a;
  if (glm::length(dir) <= 0.0)
    return;
  thread_local std::vector<PendingGraze> pending;
  pending.clear();
  const glm::dvec3 inv(1.0 / dir.x, 1.0 / dir.y, 1.0 / dir.z);
  const double epsPad = 1e-9;

  for (const size_t idx : targetItems) {
    if (isIgnored(idx))
      continue;
    const Scene::Item& item = items[idx];
    const double itemPad = item.deflection + epsPad;
    const double boxT =
        RayBoxSeg(a, inv, item.lo, item.hi, solidBest.t, itemPad);
    if (boxT > solidBest.t)
      continue;
    const glm::dvec3 pLoc = glm::dvec3(item.invWorld * glm::dvec4(a, 1.0));
    const glm::dvec3 qLocEnd = glm::dvec3(item.invWorld * glm::dvec4(b, 1.0));
    if (clips != nullptr) {
      if (const auto ci = clips->find(idx); ci != clips->end()) {
        if (const auto t =
                ClippedMatterEntry(item, pLoc, qLocEnd, a, dir, ci->second);
            t && *t <= solidBest.t) {
          solidBest.hit = true;
          solidBest.t = *t;
          solidBest.itemIndex = idx;
          solidBest.face = 0;
          solidBest.point = a + dir * *t;
        }
        continue;
      }
    }
    if (item.meshBvh) {
      const glm::dvec3 dirLoc = qLocEnd - pLoc;
      const mesh::Bvh::Hit h = item.meshBvh->Ray(pLoc, dirLoc, solidBest.t);
      if (h.hit && h.t <= solidBest.t) {
        solidBest.hit = true;
        solidBest.t = h.t;
        solidBest.itemIndex = idx;
        solidBest.face = 0;
        solidBest.point = a + dir * h.t;
      }
      continue;
    }
    if (!item.collideMesh)
      continue;
    const double tScale = solidBest.t;
    const glm::dvec3 qLocPruned = pLoc + (qLocEnd - pLoc) * tScale;
    const collide::Mesh::RayHit h = item.collideMesh->Segment(pLoc, qLocPruned);
    if (h.hit) {
      const double tWorld = h.t * tScale;
      if (!item.collideMesh->IsGrazeHit(h, pLoc, qLocPruned, item.deflection)) {
        if (tWorld <= solidBest.t) {
          solidBest.hit = true;
          solidBest.t = tWorld;
          solidBest.itemIndex = idx;
          solidBest.face = h.face;
          solidBest.point = a + dir * tWorld;
        }
      } else {
        pending.push_back({idx, boxT, pLoc, qLocPruned, h.face});
        if (const auto later = SolidCrossingAfter(
                *item.collideMesh, h, pLoc, qLocPruned, item.deflection)) {
          const double tLater = later->t * tScale;
          if (tLater <= solidBest.t) {
            solidBest.hit = true;
            solidBest.t = tLater;
            solidBest.itemIndex = idx;
            solidBest.face = later->face;
            solidBest.point = a + dir * tLater;
          }
        }
      }
    } else {
      glm::dvec3 pGraze, qGraze;
      if (GrazeSegmentForItem(guard, idx, item.deflection, solidBest.t, pLoc,
                              qLocEnd, pGraze, qGraze))
        pending.push_back({idx, boxT, pGraze, qGraze, std::nullopt});
    }
  }
  SettleGrazes(items, pending, solidBest.t, grazes, faceScratch);
}

// Refines a list of grazed (itemIndex, faces) for segment [a, b] against
// B-Rep faces using `cache`, returning the earliest B-Rep hit with t <= tMax.
RawHit RefineGrazesFirst(const std::vector<Scene::Item>& items,
                         const glm::dvec3& a, const glm::dvec3& b,
                         const std::vector<GrazeCandidate>& grazes, double tMax,
                         IntersectorCache& cache) {
  RawHit best;
  best.t = tMax;
  const glm::dvec3 dir = b - a;
  const double segLen = glm::length(dir);
  if (segLen <= 0.0)
    return best;

  for (const GrazeCandidate& g : grazes) {
    if (g.boxEntryT > best.t)
      continue;
    const Scene::Item& item = items[g.itemIndex];
    const glm::dvec3 pLoc = glm::dvec3(item.invWorld * glm::dvec4(a, 1.0));
    const glm::dvec3 qLoc = glm::dvec3(item.invWorld * glm::dvec4(b, 1.0));
    const glm::dvec3 dirLoc = qLoc - pLoc;
    const double lenLoc = glm::length(dirLoc);
    if (lenLoc <= 1e-12)
      continue;
    const glm::dvec3 unitLoc = dirLoc / lenLoc;
    const gp_Lin line(gp_Pnt(pLoc.x, pLoc.y, pLoc.z),
                      gp_Dir(unitLoc.x, unitLoc.y, unitLoc.z));
    const double wLimit = best.t * lenLoc;

    for (const uint32_t fi : g.faces) {
      IntCurvesFace_ShapeIntersector* inter = cache.Get(item, fi);
      if (inter == nullptr)
        continue;
      inter->Perform(line, 0.0, wLimit);
      if (!inter->IsDone())
        continue;
      for (int k = 1; k <= inter->NbPnt(); k++) {
        if (inter->Transition(k) == IntCurveSurface_Tangent)
          continue;
        const double w = inter->WParameter(k);
        if (w < 0.0 || w > wLimit)
          continue;
        const double tWorld = w / lenLoc;
        if (!best.hit || tWorld < best.t) {
          best.hit = true;
          best.t = tWorld;
          best.itemIndex = g.itemIndex;
          best.face = fi;
          best.point = a + dir * tWorld;
        }
      }
    }
  }
  return best;
}

// Clips triangle (v0, v1, v2) with vertex normals (n0, n1, n2) against
// plane dot(p - origin, normal) >= -1e-9. Appends 0, 1, or 2 output triangles.
struct ClipVertex {
  glm::dvec3 pos;
  glm::dvec3 normal;
};

void ClipTriangleToPlane(const ClipVertex& a, const ClipVertex& b,
                         const ClipVertex& c, const ClipPlane& plane,
                         std::vector<std::array<ClipVertex, 3>>& out) {
  const std::array<ClipVertex, 3> poly = {a, b, c};
  std::array<double, 3> dist{};
  for (int i = 0; i < 3; i++)
    dist[i] = glm::dot(poly[i].pos - plane.origin, plane.normal);

  constexpr double kEps = -1e-9;
  std::array<ClipVertex, 4> kept{};
  int count = 0;
  for (int i = 0; i < 3; i++) {
    const int j = (i + 1) % 3;
    const bool inI = dist[i] >= kEps;
    const bool inJ = dist[j] >= kEps;
    if (inI)
      kept[count++] = poly[i];
    if (inI != inJ) {
      const double denom = dist[i] - dist[j];
      const double alpha =
          std::abs(denom) > 1e-18 ? std::clamp(dist[i] / denom, 0.0, 1.0) : 0.0;
      ClipVertex mid;
      mid.pos = poly[i].pos + (poly[j].pos - poly[i].pos) * alpha;
      const glm::dvec3 n =
          poly[i].normal + (poly[j].normal - poly[i].normal) * alpha;
      const double nl = glm::length(n);
      mid.normal = nl > 1e-12 ? n / nl : poly[i].normal;
      kept[count++] = mid;
    }
  }
  if (count >= 3)
    out.push_back({kept[0], kept[1], kept[2]});
  if (count == 4)
    out.push_back({kept[0], kept[2], kept[3]});
}

struct SampleQuantKey {
  int64_t x, y, z, nx, ny, nz;
  bool operator==(const SampleQuantKey&) const = default;
};

struct SampleQuantHash {
  size_t operator()(const SampleQuantKey& k) const noexcept {
    uint64_t h = 14695981039346656037ULL;
    for (int64_t v : {k.x, k.y, k.z, k.nx, k.ny, k.nz}) {
      h ^= static_cast<uint64_t>(v);
      h *= 1099511628211ULL;
    }
    return static_cast<size_t>(h);
  }
};

SampleQuantKey QuantizeSample(const glm::dvec3& p, const glm::dvec3& n) {
  const auto q = [](double v, double step) {
    return static_cast<int64_t>(std::llround(v / step));
  };
  return {q(p.x, 1e-4), q(p.y, 1e-4), q(p.z, 1e-4),
          q(n.x, 1e-2), q(n.y, 1e-2), q(n.z, 1e-2)};
}

std::vector<SightBlocker>
SortedBlockers(const std::map<std::pair<std::string, std::string>, size_t>& m) {
  std::vector<SightBlocker> out;
  out.reserve(m.size());
  for (const auto& [kb, cnt] : m)
    out.push_back({kb.first, kb.second, cnt});
  std::sort(out.begin(), out.end(),
            [](const SightBlocker& a, const SightBlocker& b) {
              if (a.lines != b.lines)
                return a.lines > b.lines;
              if (a.occurrence != b.occurrence)
                return a.occurrence < b.occurrence;
              return a.body < b.body;
            });
  return out;
}

} // namespace

std::expected<Scene, std::string>
Scene::Build(const AssemblyDocument& top, const assembly::PartResolver& parts,
             const assembly::AssemblyResolver& assemblies) {
  auto flat = assembly::Flatten(top, parts, assemblies);
  if (!flat)
    return std::unexpected(flat.error());
  return Build(*flat);
}

Scene Scene::Build(const std::vector<assembly::FlatInstance>& flat) {
  Scene scene;
  std::vector<const CADShape*> shapesToWarm;
  std::vector<std::shared_ptr<const mesh::TriMesh>> meshesToWarm;

  for (const assembly::FlatInstance& inst : flat) {
    if (!inst.visible || inst.part == nullptr)
      continue;
    std::vector<uint64_t> chain;
    chain.reserve(1 + inst.innerIds.size());
    chain.push_back(inst.rootOccurrenceId);
    chain.insert(chain.end(), inst.innerIds.begin(), inst.innerIds.end());
    const std::string idPath = IdPathOf(chain);
    const bool partIsRef = inst.part->IsReference();
    const auto& bodies = inst.part->GetBodies();
    for (size_t bi = 0; bi < bodies.size(); bi++) {
      const Body& b = bodies[bi];
      Item item;
      item.index = scene.m_items.size();
      item.idChain = chain;
      item.occurrencePath = inst.path;
      item.idPath = idPath;
      item.bodyName = b.name;
      item.bodyIndex = bi;
      item.createdBy = b.createdBy;
      item.isReference = partIsRef || b.reference;
      item.partIsReference = partIsRef;
      item.body = b;
      item.world = inst.world;
      item.invWorld = glm::inverse(inst.world);
      item.normalMatrix = glm::dmat3(inst.world);
      if (b.IsMesh()) {
        if (b.mesh && !b.mesh->triangles.empty())
          meshesToWarm.push_back(b.mesh);
      } else if (b.shape.IsValid()) {
        shapesToWarm.push_back(&b.shape);
      }
      scene.m_items.push_back(std::move(item));
    }
  }

  // Warm all collide::Meshes and mesh::Bvhs single-threaded / TShape-grouped
  // before any parallel ray cast touches them.
  if (!shapesToWarm.empty())
    collide::WarmAll(shapesToWarm);
  for (const auto& m : meshesToWarm)
    (void)mesh::Bvh::For(m);

  glm::dvec3 sceneLo(1e300), sceneHi(-1e300);
  for (Item& item : scene.m_items) {
    if (item.body.IsMesh()) {
      if (item.body.mesh && !item.body.mesh->triangles.empty()) {
        item.meshBvh = mesh::Bvh::For(item.body.mesh);
        glm::dvec3 lo(0.0), hi(0.0);
        item.body.mesh->Bounds(lo, hi);
        TransformBox(item.world, lo, hi, item.lo, item.hi);
        item.deflection = 0.0;
        if (!item.isReference) {
          scene.m_bvhItems.push_back(item.index);
          sceneLo = glm::min(sceneLo, item.lo);
          sceneHi = glm::max(sceneHi, item.hi);
        }
      }
    } else if (item.body.shape.IsValid()) {
      const auto cm = collide::Cached(item.body.shape);
      if (cm && !cm->Empty()) {
        item.collideMesh = cm;
        item.deflection = cm->Deflection();
        TransformBox(item.world, cm->Min(), cm->Max(), item.lo, item.hi);
        if (!item.isReference) {
          scene.m_bvhItems.push_back(item.index);
          sceneLo = glm::min(sceneLo, item.lo);
          sceneHi = glm::max(sceneHi, item.hi);
          scene.m_maxDeflection =
              std::max(scene.m_maxDeflection, item.deflection);
        }
      }
    }
  }
  if (!scene.m_bvhItems.empty()) {
    scene.m_sceneLo = sceneLo;
    scene.m_sceneHi = sceneHi;
    scene.BuildBvh();
  }
  return scene;
}

void Scene::BuildBvh() {
  if (m_bvhItems.empty())
    return;
  m_nodes.reserve(2 * m_bvhItems.size() / 4 + 8);
  m_nodes.push_back(Node{});
  BuildNode(0, static_cast<uint32_t>(m_bvhItems.size()), 0);
}

uint32_t Scene::BuildNode(uint32_t start, uint32_t count, int depth) {
  const uint32_t self = static_cast<uint32_t>(m_nodes.size()) - 1;
  Node node;
  node.start = start;
  node.count = count;
  node.lo = glm::dvec3(1e300);
  node.hi = glm::dvec3(-1e300);
  node.maxDeflection = 0.0;
  for (uint32_t i = 0; i < count; i++) {
    const Item& it = m_items[m_bvhItems[start + i]];
    node.lo = glm::min(node.lo, it.lo);
    node.hi = glm::max(node.hi, it.hi);
    node.maxDeflection = std::max(node.maxDeflection, it.deflection);
  }
  if (count > 4 && depth < 24) {
    const glm::dvec3 span = node.hi - node.lo;
    const int axis =
        span.x > span.y ? (span.x > span.z ? 0 : 2) : (span.y > span.z ? 1 : 2);
    const auto begin = m_bvhItems.begin() + start;
    std::sort(begin, begin + count, [&](size_t l, size_t r) {
      return m_items[l].lo[axis] + m_items[l].hi[axis] <
             m_items[r].lo[axis] + m_items[r].hi[axis];
    });
    const uint32_t half = count / 2;
    m_nodes.push_back(Node{});
    node.left = BuildNode(start, half, depth + 1);
    m_nodes.push_back(Node{});
    node.right = BuildNode(start + half, count - half, depth + 1);
    node.count = 0;
  }
  m_nodes[self] = node;
  return self;
}

void Scene::DetachShapes(std::unordered_map<const void*, CADShape>& memo) {
  for (Item& item : m_items) {
    if (item.body.IsMesh() || !item.body.shape.IsValid())
      continue;
    const void* key = item.body.shape.GeometryId();
    auto it = memo.find(key);
    if (it == memo.end())
      it = memo.emplace(key, item.body.shape.DetachedUnlocated()).first;
    item.body.shape = it->second.LocatedLike(item.body.shape);
    item.bRepFaces.clear();
    item.bRepFacesExtracted = false;
  }
}

void Scene::EnsureFaces(size_t itemIndex) const {
  const Item& item = m_items[itemIndex];
  if (item.bRepFacesExtracted || item.body.IsMesh() ||
      !item.body.shape.IsValid())
    return;
  for (TopExp_Explorer ex(item.body.shape.GetShape(), TopAbs_FACE); ex.More();
       ex.Next())
    item.bRepFaces.push_back(TopoDS::Face(ex.Current()));
  item.bRepFacesExtracted = true;
}

std::expected<std::vector<uint64_t>, std::string>
Scene::ResolveOccurrenceId(const AssemblyDocument& top, uint64_t id) {
  if (top.FindById(id) == nullptr)
    return std::unexpected("occurrence id " + std::to_string(id) +
                           " not found (see list_occurrences)");
  return std::vector<uint64_t>{id};
}

std::expected<std::vector<uint64_t>, std::string> Scene::ResolveOccurrence(
    const AssemblyDocument& top, const assembly::PartResolver& parts,
    const assembly::AssemblyResolver& assemblies, const std::string& ref) {
  if (ref.empty())
    return std::unexpected("empty occurrence reference");
  std::vector<uint64_t> nameMatches;
  for (const Occurrence& o : top.GetOccurrences())
    if (o.name == ref)
      nameMatches.push_back(o.id);
  if (nameMatches.size() == 1)
    return std::vector<uint64_t>{nameMatches.front()};
  if (nameMatches.size() > 1) {
    std::string ids;
    for (size_t i = 0; i < nameMatches.size(); i++)
      ids += (i ? ", " : "") + std::to_string(nameMatches[i]);
    return std::unexpected("occurrence name '" + ref + "' matches " +
                           std::to_string(nameMatches.size()) +
                           " occurrences (ids: " + ids + "); name one by id");
  }
  if (ref.find('/') != std::string::npos) {
    auto hit = assembly::ResolvePath(top, ref, parts, assemblies);
    if (!hit)
      return std::unexpected(hit.error());
    return ParseIdPath(hit->path);
  }
  // Also accept stringified integer id at top level if numeric.
  bool allDigits = true;
  for (unsigned char c : ref)
    allDigits = allDigits && std::isdigit(c) != 0;
  if (allDigits) {
    const uint64_t id = std::stoull(ref);
    if (top.FindById(id) != nullptr)
      return std::vector<uint64_t>{id};
  }
  return std::unexpected(
      "occurrence '" + ref +
      "' not found (see list_occurrences; a part inside a "
      "sub-assembly is addressed by path, e.g. \"Unit/Part\")");
}

std::expected<std::vector<size_t>, std::string>
Scene::ResolveItems(const std::vector<uint64_t>& chain,
                    const std::vector<std::string>& bodyNames,
                    const std::vector<size_t>& bodyIndices, bool hasBodyFilter,
                    bool allowReference, const std::string& label) const {
  std::vector<const Item*> matching;
  for (const Item& it : m_items)
    if (ChainStartsWith(it.idChain, chain))
      matching.push_back(&it);

  if (matching.empty())
    return std::unexpected(
        "'" + label +
        "' resolves to no visible geometry (missing, hidden, "
        "or empty)");

  // Check if all matching items belong to a single leaf part that is a
  // reference part (explicitly named directly).
  const bool singleRefLeaf =
      matching.front()->partIsReference &&
      std::all_of(matching.begin(), matching.end(), [&](const Item* it) {
        return it->idChain == matching.front()->idChain && it->partIsReference;
      });

  std::vector<size_t> out;
  if (!hasBodyFilter) {
    for (const Item* it : matching) {
      if (it->body.reference)
        continue;
      if (it->partIsReference && !(allowReference && singleRefLeaf))
        continue;
      if (!it->collideMesh && !it->meshBvh)
        continue;
      out.push_back(it->index);
    }
    if (out.empty())
      return std::unexpected("'" + label +
                             "' resolves to no surface (missing, hidden, or "
                             "reference-only)");
    return out;
  }

  // Filter by body names and/or indices, explicitly allowing reference bodies.
  for (const std::string& bname : bodyNames) {
    bool found = false;
    for (const Item* it : matching) {
      if (it->bodyName == bname) {
        found = true;
        if (!it->collideMesh && !it->meshBvh)
          continue;
        if (std::find(out.begin(), out.end(), it->index) == out.end())
          out.push_back(it->index);
      }
    }
    if (!found) {
      std::string available;
      for (const Item* it : matching)
        if (!it->bodyName.empty())
          available += (available.empty() ? "" : ", ") + it->bodyName;
      return std::unexpected(
          "body '" + bname + "' not found on '" + label + "'" +
          (available.empty() ? std::string{}
                             : " (available: " + available + ")"));
    }
  }
  for (const size_t bi : bodyIndices) {
    bool found = false;
    for (const Item* it : matching) {
      if (it->bodyIndex == bi) {
        found = true;
        if (!it->collideMesh && !it->meshBvh)
          continue;
        if (std::find(out.begin(), out.end(), it->index) == out.end())
          out.push_back(it->index);
      }
    }
    if (!found)
      return std::unexpected("body index " + std::to_string(bi) +
                             " out of range on '" + label + "'");
  }
  if (out.empty())
    return std::unexpected("'" + label + "' resolves to no surface");
  return out;
}

std::expected<std::vector<ResolvedRegion::LeafFilter>, std::string>
Scene::ResolveFaces(const std::vector<uint64_t>& chain,
                    const std::vector<ElementRef>& faces,
                    const std::string& label) const {
  // Group matching items by leaf idChain.
  std::map<std::vector<uint64_t>, std::vector<const Item*>> byLeaf;
  for (const Item& it : m_items)
    if (ChainStartsWith(it.idChain, chain))
      byLeaf[it.idChain].push_back(&it);
  if (byLeaf.empty())
    return std::unexpected(
        "'" + label +
        "' resolves to no visible geometry (missing, hidden, "
        "or empty)");

  std::map<size_t, std::vector<uint32_t>> selected;
  for (const ElementRef& ref : faces) {
    std::vector<std::pair<size_t, uint32_t>> hits;
    std::string lastWhy;
    for (const auto& [leafChain, leafItems] : byLeaf) {
      std::vector<Body> bodies;
      bodies.reserve(leafItems.size());
      for (const Item* it : leafItems)
        bodies.push_back(it->body);
      std::string why;
      const Body* owner = topo::FindOwningBody(
          bodies, ref, topo::ElementKind::Face, "face", &why);
      if (owner == nullptr) {
        if (!why.empty())
          lastWhy = why;
        continue;
      }
      const std::optional<int> fIdx = owner->elementMap.Resolve(ref.name);
      if (!fIdx || *fIdx < 0)
        continue;
      const size_t pos = static_cast<size_t>(owner - bodies.data());
      const Item* item = leafItems[pos];
      if (!item->collideMesh)
        continue;
      hits.emplace_back(item->index, static_cast<uint32_t>(*fIdx));
    }
    if (hits.empty()) {
      return std::unexpected(
          "face {" + std::to_string(ref.featureId) + ", '" + ref.name +
          "'} on '" + label + "' did not resolve" +
          (lastWhy.empty() ? std::string{} : ": " + lastWhy));
    }
    for (const auto& [itemIdx, fIdx] : hits) {
      auto& vec = selected[itemIdx];
      if (std::find(vec.begin(), vec.end(), fIdx) == vec.end())
        vec.push_back(fIdx);
    }
  }

  std::vector<ResolvedRegion::LeafFilter> out;
  for (auto& [itemIdx, fList] : selected) {
    ResolvedRegion::LeafFilter lf;
    lf.itemIndex = itemIdx;
    lf.faceIndices = std::move(fList);
    lf.filterFaces = true;
    out.push_back(std::move(lf));
  }
  if (out.empty())
    return std::unexpected("'" + label + "' resolves to no surface");
  return out;
}

std::expected<double, std::string>
Scene::SampleRegions(const std::vector<ResolvedRegion>& regions,
                     double spacingMm,
                     std::vector<SurfaceSample>& outSamples) const {
  outSamples.clear();
  if (regions.empty())
    return std::unexpected("region list is empty");

  struct TriEntry {
    size_t itemIndex;
    double deflection;
    std::array<ClipVertex, 3> v;
  };
  std::vector<TriEntry> tris;
  std::vector<glm::dvec3> pts;
  glm::dvec3 boxLo(1e300), boxHi(-1e300);
  bool hasGeom = false;

  std::vector<std::array<ClipVertex, 3>> clippedScratch;

  for (const ResolvedRegion& reg : regions) {
    if (reg.isPoints) {
      size_t kept = 0;
      for (const glm::dvec3& p : reg.points) {
        if (reg.clip &&
            glm::dot(p - reg.clip->origin, reg.clip->normal) < -1e-9)
          continue;
        pts.push_back(p);
        kept++;
      }
      if (kept == 0)
        return std::unexpected("region '" + reg.label +
                               "' resolves to no points after clipping");
      continue;
    }

    size_t regTris = 0;
    for (const ResolvedRegion::LeafFilter& lf : reg.leaves) {
      const Item& item = m_items[lf.itemIndex];
      auto addClippedTri = [&](const ClipVertex& a, const ClipVertex& b,
                               const ClipVertex& c) {
        if (reg.clip) {
          clippedScratch.clear();
          ClipTriangleToPlane(a, b, c, *reg.clip, clippedScratch);
          for (const auto& ct : clippedScratch) {
            for (const ClipVertex& cv : ct) {
              boxLo = glm::min(boxLo, cv.pos);
              boxHi = glm::max(boxHi, cv.pos);
            }
            tris.push_back({item.index, item.deflection, ct});
            regTris++;
          }
        } else {
          for (const ClipVertex& cv : {a, b, c}) {
            boxLo = glm::min(boxLo, cv.pos);
            boxHi = glm::max(boxHi, cv.pos);
          }
          tris.push_back({item.index, item.deflection, {a, b, c}});
          regTris++;
        }
      };

      if (item.body.IsMesh()) {
        if (!item.body.mesh)
          continue;
        const mesh::TriMesh& tm = *item.body.mesh;
        for (uint32_t ti = 0; ti < tm.triangles.size(); ti++) {
          const auto& idx = tm.triangles[ti];
          const glm::dvec3 p0 =
              glm::dvec3(item.world * glm::dvec4(tm.positions[idx[0]], 1.0));
          const glm::dvec3 p1 =
              glm::dvec3(item.world * glm::dvec4(tm.positions[idx[1]], 1.0));
          const glm::dvec3 p2 =
              glm::dvec3(item.world * glm::dvec4(tm.positions[idx[2]], 1.0));
          const glm::dvec3 cr = glm::cross(p1 - p0, p2 - p0);
          const double cl = glm::length(cr);
          if (cl <= 1e-12)
            continue;
          const glm::dvec3 n = cr / cl;
          addClippedTri({p0, n}, {p1, n}, {p2, n});
        }
        continue;
      }

      const CADShape::Mesh tess = item.body.shape.GenerateMesh();
      if (tess.indices.size() < 3)
        continue;
      const size_t nTris = tess.indices.size() / 3;
      for (size_t ti = 0; ti < nTris; ti++) {
        const uint32_t fId =
            ti < tess.triangleFaces.size() ? tess.triangleFaces[ti] : 0;
        if (lf.filterFaces &&
            std::find(lf.faceIndices.begin(), lf.faceIndices.end(), fId) ==
                lf.faceIndices.end())
          continue;
        const uint32_t i0 = tess.indices[3 * ti];
        const uint32_t i1 = tess.indices[3 * ti + 1];
        const uint32_t i2 = tess.indices[3 * ti + 2];
        const auto makeV = [&](uint32_t vi) -> ClipVertex {
          const glm::dvec3 pos = glm::dvec3(
              item.world *
              glm::dvec4(glm::dvec3(tess.vertices[vi].position), 1.0));
          glm::dvec3 n =
              item.normalMatrix * glm::dvec3(tess.vertices[vi].normal);
          const double nl = glm::length(n);
          n = nl > 1e-12 ? n / nl : glm::dvec3(0.0, 0.0, 1.0);
          return {pos, n};
        };
        addClippedTri(makeV(i0), makeV(i1), makeV(i2));
      }
    }
    if (regTris == 0)
      return std::unexpected("region '" + reg.label +
                             "' resolves to no surface" +
                             (reg.clip ? " after clipping" : ""));
    hasGeom = true;
  }

  for (const glm::dvec3& p : pts) {
    SurfaceSample s;
    s.pos = p;
    s.hasNormal = false;
    outSamples.push_back(s);
  }

  if (!hasGeom)
    return 0.0;

  const double diag = glm::length(boxHi - boxLo);
  const double usedSpacing =
      spacingMm > 0.0 ? spacingMm : std::max(1e-3, diag / 10.0);

  std::unordered_set<SampleQuantKey, SampleQuantHash> seen;
  seen.reserve(tris.size() * 3);
  // A spacing the caller states is the samples' spacing: one sample per
  // cell of that size and per facing (the normal to half a unit, so the two
  // faces of a sheet and the sides of a cable stay apart). Without it every
  // tessellation vertex was a sample too, and a finely tessellated part --
  // a driver's limbs, a box's glands -- gave tens of thousands whatever the
  // spacing (docs/inspect/README.md#line-of-sight). A defaulted spacing
  // keeps them all: it is a region's box over ten, coarser than its
  // features.
  const bool thin = spacingMm > 0.0;
  const auto keyOf = [&](const glm::dvec3& pos, const glm::dvec3& un) {
    if (!thin)
      return QuantizeSample(pos, un);
    const auto cell = [&](double v) {
      return static_cast<int64_t>(std::floor(v / usedSpacing));
    };
    const auto face = [](double v) {
      return static_cast<int64_t>(std::llround(v * 2.0));
    };
    return SampleQuantKey{cell(pos.x), cell(pos.y), cell(pos.z),
                          face(un.x),  face(un.y),  face(un.z)};
  };
  const auto emit = [&](const glm::dvec3& pos, const glm::dvec3& norm,
                        double defl, size_t itemIndex) {
    const double nl = glm::length(norm);
    if (nl <= 1e-12)
      return;
    const glm::dvec3 un = norm / nl;
    if (!seen.emplace(keyOf(pos, un)).second)
      return;
    SurfaceSample s;
    s.pos = pos;
    s.normal = un;
    s.hasNormal = true;
    s.deflection = defl;
    s.itemIndex = itemIndex;
    outSamples.push_back(s);
  };

  for (const TriEntry& te : tris) {
    for (int k = 0; k < 3; k++)
      emit(te.v[k].pos, te.v[k].normal, te.deflection, te.itemIndex);

    // Rotate vertices so (0, 1) is the longest edge.
    const double l01 = glm::length(te.v[1].pos - te.v[0].pos);
    const double l12 = glm::length(te.v[2].pos - te.v[1].pos);
    const double l20 = glm::length(te.v[0].pos - te.v[2].pos);
    int rot = 0;
    double longest = l01;
    if (l12 > longest) {
      longest = l12;
      rot = 1;
    }
    if (l20 > longest) {
      longest = l20;
      rot = 2;
    }
    if (longest <= usedSpacing)
      continue;
    const ClipVertex& a = te.v[rot];
    const ClipVertex& b = te.v[(rot + 1) % 3];
    const ClipVertex& c = te.v[(rot + 2) % 3];
    const glm::dvec3 ab = b.pos - a.pos;
    const glm::dvec3 ac = c.pos - a.pos;
    const double height = glm::length(glm::cross(ab, ac)) / longest;
    const int n0 =
        std::max(1, static_cast<int>(std::ceil(longest / usedSpacing)));
    const int n1 =
        std::max(1, static_cast<int>(std::ceil(height / usedSpacing)));

    for (int j = 0; j < n1; j++) {
      const double v = static_cast<double>(j) / static_cast<double>(n1);
      const int rowSteps =
          j == 0 ? n0
                 : std::max(1, static_cast<int>(std::ceil((1.0 - v) * longest /
                                                          usedSpacing)));
      const int iStart = j == 0 ? 1 : 0;
      const int iEnd = j == 0 ? rowSteps - 1 : rowSteps;
      for (int i = iStart; i <= iEnd; i++) {
        const double u = static_cast<double>(i) / static_cast<double>(rowSteps);
        const glm::dvec3 edgeP = a.pos + ab * u;
        const glm::dvec3 edgeN = a.normal + (b.normal - a.normal) * u;
        const glm::dvec3 p = edgeP * (1.0 - v) + c.pos * v;
        const glm::dvec3 n = edgeN * (1.0 - v) + c.normal * v;
        emit(p, n, te.deflection, te.itemIndex);
      }
    }
  }

  return usedSpacing;
}

std::vector<glm::dvec3> Scene::SphereDirections(size_t count) {
  std::vector<glm::dvec3> dirs;
  dirs.reserve(count);
  if (count == 0)
    return dirs;
  if (count == 1) {
    dirs.emplace_back(0.0, 0.0, 1.0);
    return dirs;
  }
  const double goldenAngle = std::numbers::pi * (3.0 - std::sqrt(5.0));
  for (size_t i = 0; i < count; i++) {
    const double y =
        1.0 - (2.0 * static_cast<double>(i) + 1.0) / static_cast<double>(count);
    const double r = std::sqrt(std::max(0.0, 1.0 - y * y));
    const double theta = goldenAngle * static_cast<double>(i);
    dirs.emplace_back(std::cos(theta) * r, std::sin(theta) * r, y);
  }
  return dirs;
}

RayResult Scene::CastRay(const RayQuery& query) const {
  return CastRays({query}).front();
}

std::vector<RayResult>
Scene::CastRays(const std::vector<RayQuery>& queries) const {
  std::vector<RayResult> out(queries.size());
  if (queries.empty())
    return out;

  const auto maxDistFor = [&](const RayQuery& q) -> double {
    if (q.maxDistanceMm > 0.0)
      return q.maxDistanceMm;
    if (m_bvhItems.empty())
      return 1.0;
    double farDist = 0.0;
    for (int c = 0; c < 8; c++) {
      const glm::dvec3 corner((c & 1) ? m_sceneHi.x : m_sceneLo.x,
                              (c & 2) ? m_sceneHi.y : m_sceneLo.y,
                              (c & 4) ? m_sceneHi.z : m_sceneLo.z);
      farDist = std::max(farDist, glm::length(corner - q.origin));
    }
    return std::max(1.0, farDist + m_maxDeflection + 1.0);
  };

  struct RayWork {
    glm::dvec3 a{0.0}, b{0.0};
    double segLen = 0.0;
    RawHit solidBest;
    std::vector<GrazeCandidate> grazes;
    // For `all` mode:
    struct RawCrossing {
      double t = 0.0;
      size_t itemIndex = 0;
      uint32_t face = 0;
      glm::dvec3 point{0.0};
      bool fromGrazeFace = false;
    };
    std::vector<RawCrossing> allHits;
  };

  std::vector<RayWork> works(queries.size());
  std::vector<size_t> grazedIndices;
  std::mutex grazeMutex;

  parallel::For(queries.size(), [&](size_t qi) {
    const RayQuery& q = queries[qi];
    RayResult& res = out[qi];
    res.origin = q.origin;
    res.direction = q.direction;
    if (m_nodes.empty())
      return;

    const double dist = maxDistFor(q);
    RayWork& w = works[qi];
    w.a = q.origin;
    w.b = q.origin + q.direction * dist;
    w.segLen = dist;
    const auto isIgnored = [&](size_t idx) {
      return !q.ignoreItems.empty() &&
             std::find(q.ignoreItems.begin(), q.ignoreItems.end(), idx) !=
                 q.ignoreItems.end();
    };

    if (!q.all) {
      std::vector<uint32_t> faceScratch;
      MeshEvalSegment(m_items, m_bvhItems, m_nodes, w.a, w.b, isIgnored,
                      w.solidBest, w.grazes, faceScratch);
      if (w.grazes.empty()) {
        if (w.solidBest.hit) {
          res.hit = true;
          const Item& it = m_items[w.solidBest.itemIndex];
          res.hits.push_back({it.occurrencePath, it.bodyName,
                              ElementNameFor(it, w.solidBest.face),
                              w.solidBest.point, w.solidBest.t * dist});
        }
      } else {
        std::lock_guard lock(grazeMutex);
        grazedIndices.push_back(qi);
      }
      return;
    }

    // `all: true`: visit every item whose expanded box crosses [a, b].
    const glm::dvec3 dir = w.b - w.a;
    const glm::dvec3 inv(1.0 / dir.x, 1.0 / dir.y, 1.0 / dir.z);
    const double epsPad = 1e-9;
    std::array<uint32_t, 64> stack;
    size_t top = 0;
    if (RayBoxSeg(w.a, inv, m_nodes[0].lo, m_nodes[0].hi, 1.0,
                  m_nodes[0].maxDeflection + epsPad) <= 1.0)
      stack[top++] = 0;

    std::vector<uint32_t> faceScratch;
    while (top > 0) {
      const Node& n = m_nodes[stack[--top]];
      if (n.count > 0) {
        for (uint32_t i = 0; i < n.count; i++) {
          const size_t idx = m_bvhItems[n.start + i];
          if (isIgnored(idx))
            continue;
          const Item& item = m_items[idx];
          const double boxT = RayBoxSeg(w.a, inv, item.lo, item.hi, 1.0,
                                        item.deflection + epsPad);
          if (boxT > 1.0)
            continue;
          const glm::dvec3 pLoc =
              glm::dvec3(item.invWorld * glm::dvec4(w.a, 1.0));
          const glm::dvec3 qLoc =
              glm::dvec3(item.invWorld * glm::dvec4(w.b, 1.0));
          if (item.meshBvh) {
            const glm::dvec3 dirLoc = qLoc - pLoc;
            double tCur = 0.0;
            const double stepEps = std::max(1e-9, 1e-6 / dist);
            for (int iter = 0; iter < 4096 && tCur <= 1.0; iter++) {
              const mesh::Bvh::Hit h =
                  item.meshBvh->Ray(pLoc + dirLoc * tCur, dirLoc, 1.0 - tCur);
              if (!h.hit)
                break;
              const double tTot = tCur + h.t;
              w.allHits.push_back({tTot, idx, 0, w.a + dir * tTot, false});
              tCur = tTot + stepEps;
            }
            continue;
          }
          if (!item.collideMesh)
            continue;
          const auto segHits = item.collideMesh->SegmentAll(pLoc, qLoc);
          faceScratch.clear();
          (void)item.collideMesh->SegmentNearFaces(pLoc, qLoc, item.deflection,
                                                   faceScratch);
          for (const auto& h : segHits) {
            if (item.collideMesh->IsGrazeHit(h, pLoc, qLoc, item.deflection) &&
                std::find(faceScratch.begin(), faceScratch.end(), h.face) ==
                    faceScratch.end()) {
              faceScratch.push_back(h.face);
            }
          }
          for (const auto& h : segHits) {
            const bool grazed =
                std::find(faceScratch.begin(), faceScratch.end(), h.face) !=
                faceScratch.end();
            if (!grazed)
              w.allHits.push_back({h.t, idx, h.face, w.a + dir * h.t, false});
          }
          if (!faceScratch.empty())
            w.grazes.push_back({idx, boxT, faceScratch});
        }
        continue;
      }
      const Node& l = m_nodes[n.left];
      const Node& r = m_nodes[n.right];
      if (RayBoxSeg(w.a, inv, r.lo, r.hi, 1.0, r.maxDeflection + epsPad) <= 1.0)
        stack[top++] = n.right;
      if (RayBoxSeg(w.a, inv, l.lo, l.hi, 1.0, l.maxDeflection + epsPad) <= 1.0)
        stack[top++] = n.left;
    }
    if (!w.grazes.empty()) {
      std::lock_guard lock(grazeMutex);
      grazedIndices.push_back(qi);
    }
  });

  // Phase 2: extract B-Rep faces single-threaded for grazed items, then refine
  // on private copies across up to kRefineWorkers threads.
  if (!grazedIndices.empty()) {
    std::sort(grazedIndices.begin(), grazedIndices.end());
    for (const size_t qi : grazedIndices)
      for (const GrazeCandidate& g : works[qi].grazes)
        EnsureFaces(g.itemIndex);

    IntersectorPool pool;
    parallel::For(
        grazedIndices.size(),
        [&](size_t gi) {
          IntersectorPool::Lease cache = pool.Take();
          const size_t qi = grazedIndices[gi];
          const RayQuery& q = queries[qi];
          RayWork& w = works[qi];
          if (!q.all) {
            const RawHit ref = RefineGrazesFirst(m_items, w.a, w.b, w.grazes,
                                                 w.solidBest.t, *cache);
            const RawHit winner =
                (ref.hit && (!w.solidBest.hit || ref.t < w.solidBest.t))
                    ? ref
                    : w.solidBest;
            if (winner.hit) {
              out[qi].hit = true;
              const Item& it = m_items[winner.itemIndex];
              out[qi].hits.push_back({it.occurrencePath, it.bodyName,
                                      ElementNameFor(it, winner.face),
                                      winner.point, winner.t * w.segLen});
            }
            return;
          }
          // `all: true`: evaluate all grazed faces on B-Rep.
          const glm::dvec3 dir = w.b - w.a;
          for (const GrazeCandidate& g : w.grazes) {
            const Item& item = m_items[g.itemIndex];
            const glm::dvec3 pLoc =
                glm::dvec3(item.invWorld * glm::dvec4(w.a, 1.0));
            const glm::dvec3 qLoc =
                glm::dvec3(item.invWorld * glm::dvec4(w.b, 1.0));
            const glm::dvec3 dirLoc = qLoc - pLoc;
            const double lenLoc = glm::length(dirLoc);
            if (lenLoc <= 1e-12)
              continue;
            const glm::dvec3 unitLoc = dirLoc / lenLoc;
            const gp_Lin line(gp_Pnt(pLoc.x, pLoc.y, pLoc.z),
                              gp_Dir(unitLoc.x, unitLoc.y, unitLoc.z));
            for (const uint32_t fi : g.faces) {
              IntCurvesFace_ShapeIntersector* inter = cache->Get(item, fi);
              if (inter == nullptr)
                continue;
              inter->Perform(line, 0.0, lenLoc);
              if (!inter->IsDone())
                continue;
              for (int k = 1; k <= inter->NbPnt(); k++) {
                if (inter->Transition(k) == IntCurveSurface_Tangent)
                  continue;
                const double pW = inter->WParameter(k);
                if (pW < 0.0 || pW > lenLoc)
                  continue;
                const double tWorld = pW / lenLoc;
                w.allHits.push_back(
                    {tWorld, g.itemIndex, fi, w.a + dir * tWorld, true});
              }
            }
          }
        },
        kRefineWorkers);
  }

  // Finalize `all: true` crossings (sort and deduplicate co-incident edge hits
  // on the same face).
  for (size_t qi = 0; qi < queries.size(); qi++) {
    if (!queries[qi].all)
      continue;
    auto& raw = works[qi].allHits;
    const double dist = works[qi].segLen;
    std::sort(raw.begin(), raw.end(), [](const auto& a, const auto& b) {
      if (a.t != b.t)
        return a.t < b.t;
      if (a.itemIndex != b.itemIndex)
        return a.itemIndex < b.itemIndex;
      return a.face < b.face;
    });
    RayResult& res = out[qi];
    for (const auto& h : raw) {
      const double d = h.t * dist;
      const Item& it = m_items[h.itemIndex];
      const std::string elem = ElementNameFor(it, h.face);
      if (!res.hits.empty()) {
        const RayCrossing& prev = res.hits.back();
        if (prev.occurrence == it.occurrencePath && prev.body == it.bodyName &&
            prev.element == elem && std::abs(prev.distanceMm - d) < 1e-6)
          continue;
      }
      res.hits.push_back({it.occurrencePath, it.bodyName, elem, h.point, d});
    }
    res.hit = !res.hits.empty();
  }

  return out;
}

std::expected<SightResult, std::string>
Scene::EvaluateLineOfSight(const SightQuery& query) const {
  if (query.toSamples.empty())
    return std::unexpected("'to' resolves to no samples");
  if (!query.hasGroups && query.fromSamples.empty())
    return std::unexpected("'from' resolves to no samples");
  if (query.hasGroups && query.fromGroups.empty())
    return std::unexpected("'from.groups' is empty");
  if (query.expect == SightExpect::Blocked && query.byItems.empty())
    return std::unexpected("expect 'blocked' requires non-empty 'by'");

  // Build active `by` list for Expect::Blocked (excluding anything in top-level
  // ignore).
  std::vector<size_t> activeBy;
  if (query.expect == SightExpect::Blocked) {
    for (const size_t idx : query.byItems)
      if (std::find(query.ignoreItems.begin(), query.ignoreItems.end(), idx) ==
          query.ignoreItems.end())
        activeBy.push_back(idx);
    if (activeBy.empty())
      return std::unexpected("every 'by' target is in 'ignore'");
  }

  // Flatten all `from` points into a uniform work array so both grouped and
  // ungrouped modes parallelize evenly across cores.
  struct FromWorkPoint {
    size_t groupIdx = 0; // 0 if !hasGroups
    SurfaceSample sample;
    const std::vector<size_t>* extraIgnore = nullptr;
  };
  std::vector<FromWorkPoint> workPoints;
  if (query.hasGroups) {
    size_t total = 0;
    for (const auto& g : query.fromGroups)
      total += g.points.size();
    workPoints.reserve(total);
    for (size_t gi = 0; gi < query.fromGroups.size(); gi++) {
      for (const glm::dvec3& pt : query.fromGroups[gi].points) {
        SurfaceSample s;
        s.pos = pt;
        s.hasNormal = false;
        workPoints.push_back({gi, s, &query.fromGroups[gi].ignoreItems});
      }
    }
  } else {
    workPoints.reserve(query.fromSamples.size());
    for (size_t i = 0; i < query.fromSamples.size(); i++)
      workPoints.push_back({0, query.fromSamples[i], nullptr});
  }

  const size_t numTo = query.toSamples.size();
  const size_t numFromPts = workPoints.size();

  struct GrazeTask {
    size_t ptIdx = 0;
    size_t toIdx = 0;
    glm::dvec3 a{0.0}, b{0.0};
    RawHit solidBest;
    std::vector<GrazeCandidate> grazes;
  };

  struct PointOutcome {
    size_t activeLines = 0;
    size_t passedLines = 0;
    size_t failedLines = 0;
    bool noFacingForPoint = false;
    std::map<std::pair<std::string, std::string>, size_t> blockers;
    std::vector<SightLineRecord> failingLines;
    std::vector<GrazeTask> grazeTasks;
  };

  std::vector<PointOutcome> outcomes(numFromPts);

  const auto evalPoint = [&](size_t pi) {
    const FromWorkPoint& wp = workPoints[pi];
    PointOutcome& out = outcomes[pi];
    const SurfaceSample& P = wp.sample;
    const auto isIgnored = [&](size_t idx) {
      if (!query.ignoreItems.empty() &&
          std::find(query.ignoreItems.begin(), query.ignoreItems.end(), idx) !=
              query.ignoreItems.end())
        return true;
      if (wp.extraIgnore != nullptr && !wp.extraIgnore->empty() &&
          std::find(wp.extraIgnore->begin(), wp.extraIgnore->end(), idx) !=
              wp.extraIgnore->end())
        return true;
      return false;
    };

    RawHit solidBest;
    std::vector<GrazeCandidate> grazes;
    std::vector<uint32_t> faceScratch;

    for (size_t ti = 0; ti < numTo; ti++) {
      const SurfaceSample& Q = query.toSamples[ti];
      const glm::dvec3 delta = Q.pos - P.pos;
      const double dist = glm::length(delta);
      if (dist <= 1e-12)
        continue;
      if (Q.hasNormal && glm::dot(Q.normal, -delta) <= 1e-9 * dist)
        continue;
      if (P.hasNormal && glm::dot(P.normal, delta) <= 1e-9 * dist)
        continue;

      const double startOff = P.hasNormal ? std::max(P.deflection, 1e-4) : 0.0;
      const double endOff = Q.hasNormal ? std::max(Q.deflection, 1e-4) : 0.0;
      // A sample lies on its tessellation, inside a curved face by up to the
      // body's deflection, so each end leaves from a deflection out along its
      // normal -- on or outside the true face, where a line that faces away
      // from it never crosses it again -- and a deflection along the line,
      // off a neighbouring face that meets it in an inside corner (a cap over
      // a lens). Backed off along the line alone, a line leaving a chord near
      // the silhouette crossed its own face on the B-Rep (a lamp's lens hid
      // its own edge from every eye). A line that faces its sample only
      // within that offset grazes it: not facing.
      const glm::dvec3 dir = delta / dist;
      const glm::dvec3 a =
          P.hasNormal ? P.pos + (P.normal + dir) * startOff : P.pos;
      const glm::dvec3 b =
          Q.hasNormal ? Q.pos + (Q.normal - dir) * endOff : Q.pos;
      const glm::dvec3 ab = b - a;
      const double abLen = glm::length(ab);
      if (abLen > 1e-12 &&
          ((Q.hasNormal && glm::dot(Q.normal, -ab) <= 1e-9 * abLen) ||
           (P.hasNormal && glm::dot(P.normal, ab) <= 1e-9 * abLen)))
        continue;

      out.activeLines++;
      if (startOff + endOff >= dist || abLen <= 1e-12) {
        if (query.expect == SightExpect::Clear) {
          out.passedLines++;
        } else {
          out.failedLines++;
          if (out.failingLines.size() < kMaxWorstLines)
            out.failingLines.push_back({P.pos, Q.pos, false, std::nullopt,
                                        std::nullopt, std::nullopt});
        }
        continue;
      }

      const EndpointGrazeGuard guard{P.hasNormal, P.itemIndex, P.normal,
                                     Q.hasNormal, Q.itemIndex, Q.normal,
                                     ab / abLen,  abLen};

      if (query.expect == SightExpect::Clear) {
        MeshEvalSegment(m_items, m_bvhItems, m_nodes, a, b, isIgnored,
                        solidBest, grazes, faceScratch, &guard);
        if (!grazes.empty()) {
          out.grazeTasks.push_back(
              {pi, ti, a, b, solidBest, std::move(grazes)});
          grazes.clear();
        } else if (solidBest.hit) {
          out.failedLines++;
          const Item& it = m_items[solidBest.itemIndex];
          out.blockers[{it.occurrencePath, it.bodyName}]++;
          if (out.failingLines.size() < kMaxWorstLines)
            out.failingLines.push_back({P.pos, Q.pos, true, it.occurrencePath,
                                        it.bodyName, solidBest.point});
        } else {
          out.passedLines++;
        }
      } else {
        MeshEvalList(m_items, activeBy, a, b, isIgnored, solidBest, grazes,
                     faceScratch, &guard,
                     query.byClips.empty() ? nullptr : &query.byClips);
        if (!grazes.empty()) {
          out.grazeTasks.push_back(
              {pi, ti, a, b, solidBest, std::move(grazes)});
          grazes.clear();
        } else if (solidBest.hit) {
          out.passedLines++;
          const Item& it = m_items[solidBest.itemIndex];
          out.blockers[{it.occurrencePath, it.bodyName}]++;
        } else {
          out.failedLines++;
          if (out.failingLines.size() < kMaxWorstLines)
            out.failingLines.push_back({P.pos, Q.pos, false, std::nullopt,
                                        std::nullopt, std::nullopt});
        }
      }
    }

    // If a bare point (`!P.hasNormal`) faces zero samples on a geometry `to`
    // region (for instance, an eye behind a one-sided lens face), it sees 0%
    // of `to` under `expect: clear`.
    if (out.activeLines == 0 && !P.hasNormal && query.toIsGeometry &&
        query.expect == SightExpect::Clear) {
      out.noFacingForPoint = true;
      out.activeLines = numTo;
      out.failedLines = numTo;
      out.failingLines.push_back({P.pos, query.toSamples[0].pos, false,
                                  std::nullopt, std::nullopt, std::nullopt});
    }
  };

  // A group holds at its first eye (in point order) that holds on the meshes
  // alone, and the eyes after it are not asked. With many groups (TSAL's
  // 360 slices) each group runs in order on one worker and stops there;
  // otherwise every point runs in parallel and the eyes past that one are
  // dropped afterwards -- so `lines` and `refined` are the same whichever
  // way the work was split, on any number of cores.
  const auto holdsOnMeshes = [](const PointOutcome& po) {
    return po.grazeTasks.empty() && po.activeLines > 0 && po.failedLines == 0;
  };
  std::vector<size_t> groupOffsets;
  if (query.hasGroups) {
    groupOffsets.assign(query.fromGroups.size() + 1, 0);
    for (size_t gi = 0; gi < query.fromGroups.size(); gi++)
      groupOffsets[gi + 1] =
          groupOffsets[gi] + query.fromGroups[gi].points.size();
  }
  const bool groupLevelParallel =
      query.hasGroups && query.fromGroups.size() >= 2 * parallel::Workers();
  if (groupLevelParallel) {
    parallel::For(query.fromGroups.size(), [&](size_t gi) {
      for (size_t pi = groupOffsets[gi]; pi < groupOffsets[gi + 1]; pi++) {
        evalPoint(pi);
        if (holdsOnMeshes(outcomes[pi]))
          break; // this group already holds
      }
    });
  } else {
    parallel::For(numFromPts, evalPoint);
    for (size_t gi = 0; gi + 1 < groupOffsets.size(); gi++)
      for (size_t pi = groupOffsets[gi]; pi < groupOffsets[gi + 1]; pi++)
        if (holdsOnMeshes(outcomes[pi])) {
          for (size_t later = pi + 1; later < groupOffsets[gi + 1]; later++)
            outcomes[later] = PointOutcome{};
          break;
        }
  }

  // Phase 2: settle every grazed ray on the B-Rep.
  std::vector<GrazeTask*> allGrazes;
  for (PointOutcome& po : outcomes)
    for (GrazeTask& gt : po.grazeTasks)
      allGrazes.push_back(&gt);

  if (!allGrazes.empty()) {
    for (const GrazeTask* gt : allGrazes)
      for (const GrazeCandidate& gc : gt->grazes)
        EnsureFaces(gc.itemIndex);

    struct GrazeVerdict {
      RawHit hit;
    };
    std::vector<GrazeVerdict> verdicts(allGrazes.size());
    IntersectorPool pool;
    parallel::For(
        allGrazes.size(),
        [&](size_t k) {
          IntersectorPool::Lease cache = pool.Take();
          const GrazeTask& gt = *allGrazes[k];
          const RawHit ref = RefineGrazesFirst(m_items, gt.a, gt.b, gt.grazes,
                                               gt.solidBest.t, *cache);
          verdicts[k].hit =
              (ref.hit && (!gt.solidBest.hit || ref.t < gt.solidBest.t))
                  ? ref
                  : gt.solidBest;
        },
        kRefineWorkers);

    for (size_t k = 0; k < allGrazes.size(); k++) {
      const GrazeTask& gt = *allGrazes[k];
      PointOutcome& out = outcomes[gt.ptIdx];
      const RawHit& winner = verdicts[k].hit;
      const glm::dvec3& P = workPoints[gt.ptIdx].sample.pos;
      const glm::dvec3& Q = query.toSamples[gt.toIdx].pos;
      if (query.expect == SightExpect::Clear) {
        if (winner.hit) {
          out.failedLines++;
          const Item& it = m_items[winner.itemIndex];
          out.blockers[{it.occurrencePath, it.bodyName}]++;
          if (out.failingLines.size() < kMaxWorstLines)
            out.failingLines.push_back(
                {P, Q, true, it.occurrencePath, it.bodyName, winner.point});
        } else {
          out.passedLines++;
        }
      } else {
        if (winner.hit) {
          out.passedLines++;
          const Item& it = m_items[winner.itemIndex];
          out.blockers[{it.occurrencePath, it.bodyName}]++;
        } else {
          out.failedLines++;
          if (out.failingLines.size() < kMaxWorstLines)
            out.failingLines.push_back(
                {P, Q, false, std::nullopt, std::nullopt, std::nullopt});
        }
      }
    }
  }

  // Assemble the SightResult deterministically.
  SightResult res;
  res.refined = allGrazes.size();
  res.spacingMm = query.spacingMm;
  res.fromSamples = numFromPts;
  res.toSamples = numTo;
  res.deflectionMm =
      query.deflectionMm > 0.0 ? query.deflectionMm : m_maxDeflection;
  res.sampled = true;

  std::map<std::pair<std::string, std::string>, size_t> totalBlockers;

  if (query.hasGroups) {
    const size_t nGroups = query.fromGroups.size();
    res.groups.resize(nGroups);

    std::vector<size_t> failingGroups;
    for (size_t gi = 0; gi < nGroups; gi++) {
      SightGroupSummary gs;
      gs.index = gi;
      gs.name = query.fromGroups[gi].name;
      double bestFrac = 0.0;
      bool holds = false;
      std::map<std::pair<std::string, std::string>, size_t> groupBlockers;

      for (size_t pi = groupOffsets[gi]; pi < groupOffsets[gi + 1]; pi++) {
        const PointOutcome& po = outcomes[pi];
        res.lines += po.activeLines;
        if (po.activeLines > 0) {
          const double frac = static_cast<double>(po.passedLines) /
                              static_cast<double>(po.activeLines);
          bestFrac = std::max(bestFrac, frac);
          if (po.failedLines == 0)
            holds = true;
        }
        for (const auto& [kb, cnt] : po.blockers)
          groupBlockers[kb] += cnt;
      }

      gs.holds = holds;
      gs.fraction = holds ? 1.0 : bestFrac;
      if (!holds) {
        gs.blockedBy = SortedBlockers(groupBlockers);
        for (const auto& [kb, cnt] : groupBlockers)
          totalBlockers[kb] += cnt;
        res.failing++;
        failingGroups.push_back(gi);
      }
      res.groups[gi] = std::move(gs);
    }

    // Collect worst failing lines spread across the lowest-fraction failing
    // groups.
    std::sort(failingGroups.begin(), failingGroups.end(),
              [&](size_t a, size_t b) {
                if (res.groups[a].fraction != res.groups[b].fraction)
                  return res.groups[a].fraction < res.groups[b].fraction;
                return a < b;
              });
    std::vector<size_t> cursor(failingGroups.size(), 0);
    std::vector<std::vector<const SightLineRecord*>> perGroupLines(
        failingGroups.size());
    for (size_t k = 0; k < failingGroups.size(); k++) {
      const size_t gi = failingGroups[k];
      for (size_t pi = groupOffsets[gi]; pi < groupOffsets[gi + 1]; pi++)
        for (const SightLineRecord& lr : outcomes[pi].failingLines)
          perGroupLines[k].push_back(&lr);
    }
    while (res.worst.size() < kMaxWorstLines) {
      bool added = false;
      for (size_t k = 0;
           k < failingGroups.size() && res.worst.size() < kMaxWorstLines; k++) {
        if (cursor[k] < perGroupLines[k].size()) {
          res.worst.push_back(*perGroupLines[k][cursor[k]++]);
          added = true;
        }
      }
      if (!added)
        break;
    }
  } else {
    res.points.reserve(numFromPts);
    std::vector<size_t> failingPts;
    for (size_t pi = 0; pi < numFromPts; pi++) {
      const PointOutcome& po = outcomes[pi];
      res.lines += po.activeLines;
      res.failing += po.failedLines;
      for (const auto& [kb, cnt] : po.blockers)
        totalBlockers[kb] += cnt;

      SightPointSummary ps;
      ps.point = workPoints[pi].sample.pos;
      if (po.activeLines == 0) {
        ps.holds = true;
        ps.fraction = 1.0;
      } else {
        ps.fraction = static_cast<double>(po.passedLines) /
                      static_cast<double>(po.activeLines);
        ps.holds = (po.failedLines == 0);
      }
      ps.blockedBy = SortedBlockers(po.blockers);
      if (!ps.holds)
        failingPts.push_back(pi);
      res.points.push_back(std::move(ps));
    }

    // If a geometry `from` region had zero facing pairs against `to` under
    // `expect: clear`, the target cannot be seen from it.
    if (res.lines == 0 && query.expect == SightExpect::Clear &&
        !workPoints.empty()) {
      res.failing = 1;
      res.worst.push_back({workPoints[0].sample.pos, query.toSamples[0].pos,
                           false, std::nullopt, std::nullopt, std::nullopt});
    }

    std::sort(failingPts.begin(), failingPts.end(), [&](size_t a, size_t b) {
      if (res.points[a].fraction != res.points[b].fraction)
        return res.points[a].fraction < res.points[b].fraction;
      return a < b;
    });
    std::vector<size_t> cursor(failingPts.size(), 0);
    while (res.worst.size() < kMaxWorstLines) {
      bool added = false;
      for (size_t k = 0;
           k < failingPts.size() && res.worst.size() < kMaxWorstLines; k++) {
        const size_t pi = failingPts[k];
        if (cursor[k] < outcomes[pi].failingLines.size()) {
          res.worst.push_back(outcomes[pi].failingLines[cursor[k]++]);
          added = true;
        }
      }
      if (!added)
        break;
    }
  }

  res.blockedBy = SortedBlockers(totalBlockers);
  return res;
}

uint64_t GrazeSearches() { return g_grazeSearches.load(); }

} // namespace sight
