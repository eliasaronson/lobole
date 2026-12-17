// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/MeshCollide.h"

#include "core/Angles.h"
#include "core/Parallel.h"
#include "core/mesh/MeshBvh.h"
#include "core/mesh/TriMesh.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <limits>
#include <map>
#include <mutex>
#include <unordered_map>

#include <BRepAdaptor_Surface.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_TShape.hxx>

namespace collide {
namespace {

// --- triangle/triangle intersection ----------------------------------------
// The separating-axis test for two triangles, over SEVENTEEN axes: the 2 face
// normals, the 9 edge-edge cross products, and — the six that matter — each
// triangle's three in-plane edge normals (edge x its own face normal).
//
// The usual statement of this test gives only the first eleven, and those are
// enough ONLY when the triangles are not coplanar. When they are, every one of
// the eleven is parallel to the shared plane normal, every projection is a
// point, nothing separates, and the test declares any two coplanar triangles
// intersecting however far apart they lie. That is not a corner case in CAD:
// a pin whose end cap is flush with the face it passes through is the normal
// way parts are drawn, and the slider-crank rig found it as a 0.5 mm
// clearance hole reported as a clash at a 0.17 mm deflection
// (docs/inspect/README.md#mesh-mode). The in-plane edge normals are the 2D
// separating axes within that plane, and they decide it.

bool Separated(const glm::dvec3& axis, const glm::dvec3* A,
               const glm::dvec3* B) {
  const double len2 = glm::dot(axis, axis);
  if (len2 < 1e-18)
    return false; // degenerate axis proves nothing
  double aMin = 1e300, aMax = -1e300, bMin = 1e300, bMax = -1e300;
  for (int i = 0; i < 3; i++) {
    const double pa = glm::dot(axis, A[i]);
    aMin = std::min(aMin, pa);
    aMax = std::max(aMax, pa);
    const double pb = glm::dot(axis, B[i]);
    bMin = std::min(bMin, pb);
    bMax = std::max(bMax, pb);
  }
  return aMin > bMax || bMin > aMax;
}

bool TrianglesIntersect(const glm::dvec3* A, const glm::dvec3* B) {
  const glm::dvec3 ea[3] = {A[1] - A[0], A[2] - A[1], A[0] - A[2]};
  const glm::dvec3 eb[3] = {B[1] - B[0], B[2] - B[1], B[0] - B[2]};
  const glm::dvec3 na = glm::cross(ea[0], ea[1]);
  const glm::dvec3 nb = glm::cross(eb[0], eb[1]);
  if (Separated(na, A, B) || Separated(nb, A, B))
    return false;
  for (const glm::dvec3& u : ea)
    for (const glm::dvec3& v : eb)
      if (Separated(glm::cross(u, v), A, B))
        return false;
  // The in-plane edge normals of each triangle: the axes that decide a
  // coplanar pair, where all of the above degenerate.
  for (const glm::dvec3& u : ea)
    if (Separated(glm::cross(u, na), A, B))
      return false;
  for (const glm::dvec3& v : eb)
    if (Separated(glm::cross(v, nb), A, B))
      return false;
  return true;
}

// Whether two triangles that meet do so only ON A SURFACE: one of them
// lies wholly on one side of the other's plane, to within `eps` (the
// tessellation's own float noise). Two coplanar triangles, and a triangle
// whose edge lies on the other's face, meet so; a triangle that pierces
// another, by however little, does not. Within the DEFLECTION would not
// do: a nut's flank sunk 0.1 mm into its pillar's, meshed at 0.26 mm, read
// as touching, and the clock's thread search took a pose that overlaps for
// a clean one.
bool OnSurface(const glm::dvec3* A, const glm::dvec3* B, double eps) {
  const auto oneSide = [eps](const glm::dvec3* P, const glm::dvec3* Q) {
    glm::dvec3 n = glm::cross(P[1] - P[0], P[2] - P[0]);
    const double len = glm::length(n);
    if (len < 1e-18)
      return false;
    n /= len;
    double lo = 1e300, hi = -1e300;
    for (int i = 0; i < 3; i++) {
      const double d = glm::dot(n, Q[i] - P[0]);
      lo = std::min(lo, d);
      hi = std::max(hi, d);
    }
    return lo >= -eps || hi <= eps;
  };
  return oneSide(A, B) || oneSide(B, A);
}

bool BoxesOverlap(const glm::dvec3& aLo, const glm::dvec3& aHi,
                  const glm::dvec3& bLo, const glm::dvec3& bHi) {
  return aLo.x <= bHi.x && bLo.x <= aHi.x && aLo.y <= bHi.y && bLo.y <= aHi.y &&
         aLo.z <= bHi.z && bLo.z <= aHi.z;
}

// A box transformed into another frame, kept axis-aligned there (the usual
// conservative 8-corner hull — cheap, and only ever too big, which costs a
// descent and never a wrong answer).
// --- triangle/triangle DISTANCE ---------------------------------------------
// For two triangles that do not intersect the minimum is attained either
// between two edges or between a vertex and the opposite face, so nine
// segment pairs and six point-face tests decide it. Squared throughout; one
// square root at the end of the whole query, not per triangle.

double SegmentDistance2(const glm::dvec3& p1, const glm::dvec3& q1,
                        const glm::dvec3& p2, const glm::dvec3& q2) {
  const glm::dvec3 d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2;
  const double a = glm::dot(d1, d1), e = glm::dot(d2, d2), f = glm::dot(d2, r);
  constexpr double eps = 1e-18;
  double s = 0.0, t = 0.0;
  if (a <= eps && e <= eps)
    return glm::dot(r, r);
  if (a <= eps) {
    t = std::clamp(f / e, 0.0, 1.0);
  } else {
    const double c = glm::dot(d1, r);
    if (e <= eps) {
      s = std::clamp(-c / a, 0.0, 1.0);
    } else {
      const double b = glm::dot(d1, d2), denom = a * e - b * b;
      s = denom > eps ? std::clamp((b * f - c * e) / denom, 0.0, 1.0) : 0.0;
      t = (b * s + f) / e;
      if (t < 0.0) {
        t = 0.0;
        s = std::clamp(-c / a, 0.0, 1.0);
      } else if (t > 1.0) {
        t = 1.0;
        s = std::clamp((b - c) / a, 0.0, 1.0);
      }
    }
  }
  const glm::dvec3 gap = (p1 + d1 * s) - (p2 + d2 * t);
  return glm::dot(gap, gap);
}

glm::dvec3 ClosestOnTriangle(const glm::dvec3& p, const glm::dvec3& a,
                             const glm::dvec3& b, const glm::dvec3& c) {
  const glm::dvec3 ab = b - a, ac = c - a, ap = p - a;
  const double d1 = glm::dot(ab, ap), d2 = glm::dot(ac, ap);
  if (d1 <= 0.0 && d2 <= 0.0)
    return a;
  const glm::dvec3 bp = p - b;
  const double d3 = glm::dot(ab, bp), d4 = glm::dot(ac, bp);
  if (d3 >= 0.0 && d4 <= d3)
    return b;
  const double vc = d1 * d4 - d3 * d2;
  if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0)
    return a + ab * (d1 / (d1 - d3));
  const glm::dvec3 cp = p - c;
  const double d5 = glm::dot(ab, cp), d6 = glm::dot(ac, cp);
  if (d6 >= 0.0 && d5 <= d6)
    return c;
  const double vb = d5 * d2 - d1 * d6;
  if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0)
    return a + ac * (d2 / (d2 - d6));
  const double va = d3 * d6 - d5 * d4;
  if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0)
    return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
  const double denom = 1.0 / (va + vb + vc);
  return a + ab * (vb * denom) + ac * (vc * denom);
}

double TriangleDistance2(const glm::dvec3* A, const glm::dvec3* B) {
  if (TrianglesIntersect(A, B))
    return 0.0;
  double best = 1e300;
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++)
      best = std::min(
          best, SegmentDistance2(A[i], A[(i + 1) % 3], B[j], B[(j + 1) % 3]));
  for (int i = 0; i < 3; i++) {
    const glm::dvec3 q = ClosestOnTriangle(A[i], B[0], B[1], B[2]);
    best = std::min(best, glm::dot(A[i] - q, A[i] - q));
    const glm::dvec3 r = ClosestOnTriangle(B[i], A[0], A[1], A[2]);
    best = std::min(best, glm::dot(B[i] - r, B[i] - r));
  }
  return best;
}

// Squared distance between two axis-aligned boxes; 0 when they overlap. A
// lower bound on every triangle pair inside them, which is what prunes.
double BoxDistance2(const glm::dvec3& aLo, const glm::dvec3& aHi,
                    const glm::dvec3& bLo, const glm::dvec3& bHi) {
  double total = 0.0;
  for (int i = 0; i < 3; i++) {
    const double gap =
        std::max(0.0, std::max(aLo[i] - bHi[i], bLo[i] - aHi[i]));
    total += gap * gap;
  }
  return total;
}

// The box of the eight corners, from the centre and the half extents
// (Arvo): one transform instead of eight. The tree walks call it at every
// node pair, where the eight corner transforms were the largest single cost
// of a motion study's mesh checks
// (docs/performance/README.md#contact-sections).
void TransformBox(const glm::dmat4& m, const glm::dvec3& lo,
                  const glm::dvec3& hi, glm::dvec3& outLo, glm::dvec3& outHi) {
  const glm::dvec3 c = 0.5 * (lo + hi), e = 0.5 * (hi - lo);
  const glm::dvec3 mc = glm::dvec3(m * glm::dvec4(c, 1.0));
  glm::dvec3 me;
  for (int r = 0; r < 3; r++)
    me[r] = std::abs(m[0][r]) * e.x + std::abs(m[1][r]) * e.y +
            std::abs(m[2][r]) * e.z;
  outLo = mc - me;
  outHi = mc + me;
}

// --- the shared cache -------------------------------------------------------
// The mutex and the map are never destroyed: what holds a measure's copied
// bodies (a Nearest approach's outcome on the app's static AppState) can
// outlive this file's statics at exit, and its destructor still calls
// Forget. A destroyed map there was a double free on quitting after a
// nearest approach.
std::mutex& g_mutex = *new std::mutex;
// Keyed on PLACEMENT, not on geometry alone: a rigid Transformed() shares
// the TShape, so two occurrences of one part have the same GeometryId and
// meshes in different places. Keying on GeometryId would hand the second
// occurrence the first one's mesh — every pair would then be tested against
// a body sitting somewhere else.
//
// An entry HOLDS its shape as well as the mesh. PlacementId mixes the
// TShape's address, and a freed TShape's address is handed to the next one
// allocated: an entry that kept only the mesh served it for whatever shape
// came next (the print check's overlapping pair read the meshes of a pair
// 0.1 mm apart, called the surfaces apart and skipped its boolean). Holding
// the shape reserves the address for as long as its key exists
// (Measure.h's SectionCapCache, the same trap).
struct Entry {
  TopoDS_Shape source;
  std::shared_ptr<const Mesh> mesh;
};
std::map<uint64_t, Entry>& g_cache = *new std::map<uint64_t, Entry>;
// Held shapes would otherwise stay alive for the session, so the cache drops
// the entries it alone keeps alive -- a shape nobody else holds can never be
// asked about again -- whenever it doubles. Never an entry still in use: one
// rebuilt would mesh on a sweep's worker, the race CachedMesh exists to stop.
constexpr size_t kPruneFloor = 256;
size_t g_pruneAt = kPruneFloor;

void PruneUnheld() {
  for (auto it = g_cache.begin(); it != g_cache.end();) {
    const Handle(TopoDS_TShape) & t = it->second.source.TShape();
    if (t.IsNull() || t->GetRefCount() == 1)
      it = g_cache.erase(it);
    else
      ++it;
  }
  g_pruneAt = std::max(kPruneFloor, 2 * g_cache.size());
}

std::shared_ptr<const Mesh> CachedMesh(const CADShape& s) {
  const uint64_t key = s.PlacementId();
  // The BUILD happens under the lock, not just the map access.
  //
  // It used to be check, unlock, build, relock, store — so two workers
  // that both missed on the same body both called Mesh::Build, and that
  // ends in CADShape::GenerateMesh, which WRITES the triangulation into
  // the shared TShape. Two OpenCASCADE meshers on one shape at once
  // segfaults inside BRepMesh_EdgeDiscret. `interference mode=mesh` runs
  // its pairs on every core and one body appears in many pairs, so it hit
  // this whenever two of them raced — intermittently, which is how it read
  // as a flaky test rather than as the crash it is.
  //
  // Serialising the builds is the point rather than a cost: the documented
  // rule for this codebase is that shapes are warmed single-threaded
  // before workers touch them (RemoteContact's WorldBounds pass,
  // MotionStudy's MeshFor pass), and those warm passes are serial anyway.
  // This makes the cache hold that rule itself instead of trusting every
  // future caller to remember it. A hit — which is every call after the
  // first per body — takes the lock and returns.
  if (key == 0)
    return std::shared_ptr<const Mesh>(Mesh::Build(s));
  std::lock_guard<std::mutex> lock(g_mutex);
  const auto it = g_cache.find(key);
  if (it != g_cache.end())
    return it->second.mesh;
  if (g_cache.size() >= g_pruneAt)
    PruneUnheld();
  auto built = Mesh::Build(s);
  g_cache[key] = Entry{s.GetShape(), built};
  return std::shared_ptr<const Mesh>(built);
}

} // namespace

std::shared_ptr<const Mesh> Cached(const CADShape& shape) {
  return CachedMesh(shape);
}

std::shared_ptr<const Mesh> Find(const CADShape& shape) {
  const uint64_t key = shape.PlacementId();
  if (key == 0)
    return nullptr;
  std::lock_guard<std::mutex> lock(g_mutex);
  const auto it = g_cache.find(key);
  return it == g_cache.end() ? nullptr : it->second.mesh;
}

void Adopt(const CADShape& shape, std::shared_ptr<const Mesh> mesh) {
  const uint64_t key = shape.PlacementId();
  if (key == 0 || mesh == nullptr)
    return;
  std::lock_guard<std::mutex> lock(g_mutex);
  if (g_cache.contains(key))
    return;
  if (g_cache.size() + 1 >= g_pruneAt)
    PruneUnheld();
  g_cache[key] = Entry{shape.GetShape(), std::move(mesh)};
}

std::shared_ptr<const Mesh> Mesh::Build(const CADShape& shape,
                                        double deflectionMm) {
  auto mesh = std::shared_ptr<Mesh>(new Mesh());
  if (!shape.IsValid())
    return mesh;
  // Unstated, the deflection is the shape's OWN size times 0.2%, so a screw
  // and a dock are meshed to the same relative fidelity. GenerateMesh
  // already derives its linear deflection this way; asking for the default
  // keeps the two in step rather than introducing a second rule.
  //
  // Stated, it is what the triangles are cut to. This used to take a
  // fraction that changed only the number reported, not the tessellation,
  // so a caller asking for a finer check got the same triangles labelled
  // finer. A stated one meshes a COPY: BRepMesh writes its triangulation
  // into the shape, and a finer one left there is what the renderer would
  // draw from then on.
  const bool stated = deflectionMm > 0.0;
  const CADShape::Mesh tess =
      stated ? shape.GenerateMeshDetached(deflectionMm) : shape.GenerateMesh();
  if (tess.indices.size() < 3)
    return mesh;

  glm::dvec3 lo(1e300), hi(-1e300);
  mesh->m_tris.reserve(tess.indices.size() / 3);
  for (size_t i = 0; i + 2 < tess.indices.size(); i += 3) {
    Tri t;
    t.face = i / 3 < tess.triangleFaces.size() ? tess.triangleFaces[i / 3] : 0;
    t.a = glm::dvec3(tess.vertices[tess.indices[i]].position);
    t.b = glm::dvec3(tess.vertices[tess.indices[i + 1]].position);
    t.c = glm::dvec3(tess.vertices[tess.indices[i + 2]].position);
    t.lo = glm::min(t.a, glm::min(t.b, t.c));
    t.hi = glm::max(t.a, glm::max(t.b, t.c));
    {
      // Only where the cross product fixes the direction to well under the
      // float the normal is kept in (1e-4 of a right angle: an error of
      // 1e-12 rad); a sliver keeps zero and is never skipped by its plane.
      const glm::dvec3 ab = t.b - t.a, ac = t.c - t.a;
      const glm::dvec3 nn = glm::cross(ab, ac);
      const double ln = glm::length(nn);
      if (ln > 1e-4 * glm::length(ab) * glm::length(ac) && ln > 0.0)
        t.n = glm::vec3(nn / ln);
    }
    lo = glm::min(lo, t.lo);
    hi = glm::max(hi, t.hi);
    mesh->m_tris.push_back(t);
  }
  mesh->m_min = lo;
  mesh->m_max = hi;
  mesh->m_centre = 0.5 * (lo + hi);
  mesh->m_halfDiagonal = 0.5 * glm::length(hi - lo);
  mesh->m_deflection = stated ? deflectionMm : glm::length(hi - lo) * 0.002;
  {
    // Which faces are planes, by the explorer's order the triangles' face
    // ids follow (CADShape::GenerateMesh).
    std::vector<uint8_t> plane;
    bool any = false;
    for (TopExp_Explorer fx(shape.GetShape(), TopAbs_FACE); fx.More();
         fx.Next()) {
      const bool isPlane =
          BRepAdaptor_Surface(TopoDS::Face(fx.Current())).GetType() ==
          GeomAbs_Plane;
      plane.push_back(isPlane ? 1 : 0);
      any = any || isPlane;
    }
    if (any)
      mesh->m_planeFace = std::move(plane);
    // Each triangle's edges shared with another triangle of its own face
    // (boundary chords leave the bit 0): used by DistanceLessDeflection on
    // planes and by graze detection on every face.
    if (!mesh->m_tris.empty()) {
      const auto edgeKey = [](uint32_t a, uint32_t b) -> uint64_t {
        const uint32_t loIdx = std::min(a, b), hiIdx = std::max(a, b);
        return (static_cast<uint64_t>(loIdx) << 32) | hiIdx;
      };
      std::vector<uint64_t> edges;
      edges.reserve(mesh->m_tris.size() * 3);
      for (size_t t = 0; t < mesh->m_tris.size(); t++)
        for (int k = 0; k < 3; k++)
          edges.push_back(edgeKey(tess.indices[3 * t + k],
                                  tess.indices[3 * t + (k + 1) % 3]));
      std::sort(edges.begin(), edges.end());
      const auto isShared = [&](uint64_t key) {
        auto it = std::lower_bound(edges.begin(), edges.end(), key);
        return it != edges.end() && *it == key && (it + 1) != edges.end() &&
               *(it + 1) == key;
      };
      for (size_t t = 0; t < mesh->m_tris.size(); t++)
        for (int k = 0; k < 3; k++)
          if (isShared(edgeKey(tess.indices[3 * t + k],
                               tess.indices[3 * t + (k + 1) % 3])))
            mesh->m_tris[t].inner |= static_cast<uint8_t>(1u << k);
    }
    // a float's half ulp at the farthest vertex, three of them
    const double farthest = glm::length(glm::max(glm::abs(lo), glm::abs(hi)));
    mesh->m_planeEps = 3.0 * 6e-8 * farthest + 1e-9;
  }

  mesh->m_order.resize(mesh->m_tris.size());
  for (uint32_t i = 0; i < mesh->m_order.size(); i++)
    mesh->m_order[i] = i;
  mesh->m_nodes.reserve(2 * mesh->m_tris.size() / 4 + 8);
  mesh->m_nodes.push_back(Node{}); // index 0 is the root
  mesh->BuildNode(0, static_cast<uint32_t>(mesh->m_order.size()), 0);
  return mesh;
}

std::shared_ptr<const Mesh> Mesh::FromTriangles(const mesh::TriMesh& m) {
  auto out = std::shared_ptr<Mesh>(new Mesh());
  out->m_open = !m.Closed();
  if (m.triangles.empty())
    return out;
  glm::dvec3 lo(1e300), hi(-1e300);
  out->m_tris.reserve(m.triangles.size());
  for (uint32_t t = 0; t < m.triangles.size(); t++) {
    Tri tri;
    tri.a = m.Corner(t, 0);
    tri.b = m.Corner(t, 1);
    tri.c = m.Corner(t, 2);
    tri.lo = glm::min(tri.a, glm::min(tri.b, tri.c));
    tri.hi = glm::max(tri.a, glm::max(tri.b, tri.c));
    const glm::dvec3 ab = tri.b - tri.a, ac = tri.c - tri.a;
    const glm::dvec3 nn = glm::cross(ab, ac);
    const double ln = glm::length(nn);
    if (ln > 1e-4 * glm::length(ab) * glm::length(ac) && ln > 0.0)
      tri.n = glm::vec3(nn / ln);
    // One face: every edge another triangle shares is no boundary chord.
    if (m.neighbour.size() == m.triangles.size())
      for (int k = 0; k < 3; k++)
        if (m.neighbour[t][k] != mesh::kNone)
          tri.inner |= static_cast<uint8_t>(1u << k);
    lo = glm::min(lo, tri.lo);
    hi = glm::max(hi, tri.hi);
    out->m_tris.push_back(tri);
  }
  out->m_min = lo;
  out->m_max = hi;
  out->m_centre = 0.5 * (lo + hi);
  out->m_halfDiagonal = 0.5 * glm::length(hi - lo);
  out->m_deflection = 0.0;
  const double farthest = glm::length(glm::max(glm::abs(lo), glm::abs(hi)));
  out->m_planeEps = 3.0 * 6e-8 * farthest + 1e-9;
  // Its own, already welded: the boolean takes it as it is.
  out->m_welded = std::make_shared<const mesh::TriMesh>(m);
  std::call_once(out->m_weldOnce, [] {});
  out->m_order.resize(out->m_tris.size());
  for (uint32_t i = 0; i < out->m_order.size(); i++)
    out->m_order[i] = i;
  out->m_nodes.reserve(2 * out->m_tris.size() / 4 + 8);
  out->m_nodes.push_back(Node{});
  out->BuildNode(0, static_cast<uint32_t>(out->m_order.size()), 0);
  return out;
}

std::shared_ptr<const mesh::TriMesh> Mesh::Welded() const {
  std::call_once(m_weldOnce, [this] {
    std::vector<glm::dvec3> soup;
    soup.reserve(m_tris.size() * 3);
    for (const Tri& t : m_tris) {
      soup.push_back(t.a);
      soup.push_back(t.b);
      soup.push_back(t.c);
    }
    m_welded = std::make_shared<const mesh::TriMesh>(
        mesh::FromSoup(soup, mesh::Float32Quantum(soup)));
  });
  return m_welded;
}

uint32_t Mesh::BuildNode(uint32_t start, uint32_t count, int depth) {
  const uint32_t self = static_cast<uint32_t>(m_nodes.size()) - 1;
  Node node;
  node.start = start;
  node.count = count;
  node.lo = glm::dvec3(1e300);
  node.hi = glm::dvec3(-1e300);
  for (uint32_t i = 0; i < count; i++) {
    const Tri& t = m_tris[m_order[start + i]];
    node.lo = glm::min(node.lo, t.lo);
    node.hi = glm::max(node.hi, t.hi);
  }
  // A leaf below 8 triangles or 24 levels: the tree is for skipping whole
  // limbs, and past that the box tests cost more than the triangle tests.
  if (count > 8 && depth < 24) {
    const glm::dvec3 span = node.hi - node.lo;
    const int axis =
        span.x > span.y ? (span.x > span.z ? 0 : 2) : (span.y > span.z ? 1 : 2);
    const auto begin = m_order.begin() + start;
    std::sort(begin, begin + count, [&](uint32_t l, uint32_t r) {
      return m_tris[l].lo[axis] + m_tris[l].hi[axis] <
             m_tris[r].lo[axis] + m_tris[r].hi[axis];
    });
    const uint32_t half = count / 2;
    m_nodes.push_back(Node{});
    node.left = BuildNode(start, half, depth + 1);
    m_nodes.push_back(Node{});
    node.right = BuildNode(start + half, count - half, depth + 1);
    node.count = 0; // interior
  }
  m_nodes[self] = node;
  return self;
}

void Mesh::Descend(uint32_t nodeA, const Mesh& other, uint32_t nodeB,
                   const glm::dmat4& bToA, Meeting& meet) const {
  // Enough meeting pairs to probe (Classify): past this they are counted,
  // not kept.
  constexpr size_t kKeep = 4096;
  if (meet.deep)
    return;
  const Node& a = m_nodes[nodeA];
  const Node& b = other.m_nodes[nodeB];
  glm::dvec3 bLo, bHi;
  TransformBox(bToA, b.lo, b.hi, bLo, bHi);
  if (!BoxesOverlap(a.lo, a.hi, bLo, bHi))
    return;
  const bool aLeaf = a.count > 0;
  const bool bLeaf = b.count > 0;
  if (aLeaf && bLeaf) {
    // b's triangles in a's frame once per leaf pair, not once per pair of
    // triangles. A leaf is 8 at most below the depth limit; past it the
    // scratch grows (this branch does not recurse, so one per thread).
    thread_local std::vector<std::array<glm::dvec3, 3>> placedB;
    placedB.resize(b.count);
    for (uint32_t j = 0; j < b.count; j++) {
      const Tri& tb = other.m_tris[other.m_order[b.start + j]];
      placedB[j] = {glm::dvec3(bToA * glm::dvec4(tb.a, 1.0)),
                    glm::dvec3(bToA * glm::dvec4(tb.b, 1.0)),
                    glm::dvec3(bToA * glm::dvec4(tb.c, 1.0))};
    }
    for (uint32_t i = 0; i < a.count; i++) {
      const uint32_t ia = m_order[a.start + i];
      const Tri& ta = m_tris[ia];
      const glm::dvec3 A[3] = {ta.a, ta.b, ta.c};
      for (uint32_t j = 0; j < b.count; j++) {
        const uint32_t ib = other.m_order[b.start + j];
        const glm::dvec3* B = placedB[j].data();
        if (!TrianglesIntersect(A, B))
          continue;
        if (!OnSurface(A, B, meet.tolerance)) {
          meet.deep = true;
          return;
        }
        if (meet.shallow.size() < kKeep)
          meet.shallow.emplace_back(ia, ib);
        meet.shallowSeen++;
      }
    }
    return;
  }
  // Descend the one that is not a leaf; when neither is, split the bigger
  // box so the recursion cannot stall.
  const double aSize = glm::length(a.hi - a.lo);
  const double bSize = glm::length(bHi - bLo);
  if (bLeaf || (!aLeaf && aSize >= bSize)) {
    Descend(a.left, other, nodeB, bToA, meet);
    Descend(a.right, other, nodeB, bToA, meet);
  } else {
    Descend(nodeA, other, b.left, bToA, meet);
    Descend(nodeA, other, b.right, bToA, meet);
  }
}

namespace {

std::atomic<uint64_t> g_triangleTests{0};
std::atomic<bool> g_planeBound{true};

// A triangle's plane, for PastPlane: its normal (not unit), the normal's
// length, and whether the triangle is fat enough for the normal to be
// trusted (the sine of its corner at least 1e-3; a sliver's cross product
// loses its direction to cancellation, and a sliver is measured in full).
struct TriPlane {
  glm::dvec3 n{0.0};
  double len = 0.0;
  bool ok = false;
};
TriPlane PlaneOf(const glm::dvec3* T) {
  const glm::dvec3 e0 = T[1] - T[0], e1 = T[2] - T[0];
  TriPlane p;
  p.n = glm::cross(e0, e1);
  const double len2 = glm::dot(p.n, p.n);
  p.ok = len2 > 0.0 && len2 >= 1e-6 * glm::dot(e0, e0) * glm::dot(e1, e1);
  if (p.ok)
    p.len = std::sqrt(len2);
  return p;
}

// Whether triangle Q lies wholly beyond the plane of the triangle at P0, by
// more than sqrt(cut2): then no point of Q is within sqrt(cut2) of that
// triangle, and their distance need not be measured to know it cannot be.
//
// The distance to a triangle is at least the distance to its plane. `slack`
// (a length) covers the rounding of the three dot products and of the
// distance the full test would have computed, both a few 1e-13 of the
// coordinates' size, so a pair passed over is one the full test could not
// have put within the cut-off either: the answers are the same to the bit.
bool PastPlane(const TriPlane& plane, const glm::dvec3& P0, const glm::dvec3* Q,
               double cut2, double slack) {
  if (!plane.ok)
    return false;
  const double s0 = glm::dot(plane.n, Q[0] - P0);
  const double s1 = glm::dot(plane.n, Q[1] - P0);
  const double s2 = glm::dot(plane.n, Q[2] - P0);
  double nearest;
  if (s0 > 0.0 && s1 > 0.0 && s2 > 0.0)
    nearest = std::min(s0, std::min(s1, s2));
  else if (s0 < 0.0 && s1 < 0.0 && s2 < 0.0)
    nearest = -std::max(s0, std::max(s1, s2));
  else
    return false;
  const double clear = nearest - slack * plane.len;
  return clear > 0.0 &&
         clear * clear > cut2 * (plane.len * plane.len) * (1.0 + 1e-9);
}

} // namespace

namespace testing {
uint64_t TriangleTests() {
  return g_triangleTests.load(std::memory_order_relaxed);
}
void PlaneBound(bool on) { g_planeBound.store(on, std::memory_order_relaxed); }
} // namespace testing

void Mesh::Walk(uint32_t nodeA, const Mesh& other, uint32_t nodeB,
                const glm::dmat4& bToA, double limit2, double& best2,
                std::map<std::pair<uint32_t, uint32_t>, double>* pairs,
                std::pair<uint32_t, uint32_t>* at,
                std::pair<uint32_t, uint32_t>* tris) const {
  // Minimising, a touch is the answer: nothing beats 0, and a box pair at 0
  // is not "further than the best", so without this every overlapping box
  // of two seated parts was walked to its triangles.
  if (pairs == nullptr && best2 <= 0.0)
    return;
  const Node& a = m_nodes[nodeA];
  const Node& b = other.m_nodes[nodeB];
  glm::dvec3 bLo, bHi;
  TransformBox(bToA, b.lo, b.hi, bLo, bHi);
  // A box pair's distance is a LOWER bound on every triangle pair below it,
  // so one no closer than the cut-off cannot improve on it. Minimising, the
  // cut-off is the best found so far and shrinks; collecting, it is fixed.
  const double cut = pairs ? limit2 : best2;
  if (BoxDistance2(a.lo, a.hi, bLo, bHi) > cut)
    return;
  const bool aLeaf = a.count > 0, bLeaf = b.count > 0;
  if (aLeaf && bLeaf) {
    // B's triangles placed in A's frame once per leaf pair, each with its
    // box: a box pair no nearer than the cut-off skips the triangle test,
    // which was most of a clearance check over a motion study's samples.
    struct Placed {
      glm::dvec3 v[3];
      glm::dvec3 lo, hi;
      uint32_t face, index;
      TriPlane plane;
    };
    thread_local std::vector<Placed> placed;
    placed.resize(b.count);
    // A TRIANGLE BEYOND THE OTHER'S PLANE. The boxes say little where the
    // triangles are long and lie askew: a tube's side is strips its whole
    // length, each strip's box is the tube's, and a tab 160 mm from a
    // diagonal tube had every one of its triangles measured against every
    // strip, 100 ms a measure. A triangle wholly beyond the other's plane
    // by more than the cut-off cannot be within it (PastPlane), which a
    // few dot products tell
    // (docs/inspect/README.md#a-triangle-beyond-the-others-plane).
    const bool planes = g_planeBound.load(std::memory_order_relaxed);
    double slack = 0.0;
    if (planes) {
      double size = 0.0; // the coordinates' size, for the rounding's slack
      for (int k = 0; k < 3; k++)
        size = std::max({size, std::abs(a.lo[k]), std::abs(a.hi[k]),
                         std::abs(bLo[k]), std::abs(bHi[k])});
      slack = 4e-12 * (size + 1.0);
    }
    uint64_t tested = 0;
    for (uint32_t j = 0; j < b.count; j++) {
      const Tri& tb = other.m_tris[other.m_order[b.start + j]];
      Placed& q = placed[j];
      q.v[0] = glm::dvec3(bToA * glm::dvec4(tb.a, 1.0));
      q.v[1] = glm::dvec3(bToA * glm::dvec4(tb.b, 1.0));
      q.v[2] = glm::dvec3(bToA * glm::dvec4(tb.c, 1.0));
      q.lo = glm::min(q.v[0], glm::min(q.v[1], q.v[2]));
      q.hi = glm::max(q.v[0], glm::max(q.v[1], q.v[2]));
      q.face = tb.face;
      q.index = other.m_order[b.start + j];
      if (planes)
        q.plane = PlaneOf(q.v);
    }
    for (uint32_t i = 0; i < a.count; i++) {
      const Tri& ta = m_tris[m_order[a.start + i]];
      const glm::dvec3 A[3] = {ta.a, ta.b, ta.c};
      if (BoxDistance2(ta.lo, ta.hi, bLo, bHi) > (pairs ? limit2 : best2))
        continue;
      const TriPlane planeA = planes ? PlaneOf(A) : TriPlane{};
      for (uint32_t j = 0; j < b.count; j++) {
        const Placed& q = placed[j];
        const double cut2 = pairs ? limit2 : best2;
        if (BoxDistance2(ta.lo, ta.hi, q.lo, q.hi) > cut2)
          continue;
        if (planes && (PastPlane(planeA, A[0], q.v, cut2, slack) ||
                       PastPlane(q.plane, q.v[0], A, cut2, slack)))
          continue;
        tested++;
        const double d2 = TriangleDistance2(A, q.v);
        if (pairs != nullptr) {
          if (d2 <= limit2) {
            // The NEAREST triangle pair per face pair: that is the bound the
            // caller prunes with.
            const std::pair<uint32_t, uint32_t> key{ta.face, q.face};
            const auto it = pairs->find(key);
            if (it == pairs->end() || d2 < it->second)
              (*pairs)[key] = d2;
          }
        } else if (d2 < best2) {
          best2 = d2;
          if (at != nullptr)
            *at = {ta.face, q.face};
          if (tris != nullptr)
            *tris = {m_order[a.start + i], q.index};
          if (best2 <= 0.0) {
            g_triangleTests.fetch_add(tested, std::memory_order_relaxed);
            return; // touching or crossing; nothing can beat it
          }
        }
      }
    }
    g_triangleTests.fetch_add(tested, std::memory_order_relaxed);
    return;
  }
  // Descend the one that is not a leaf, NEARER CHILD FIRST: a tight bound
  // found early is what lets the far side prune at all.
  const double aSize = glm::length(a.hi - a.lo);
  const double bSize = glm::length(bHi - bLo);
  if (bLeaf || (!aLeaf && aSize >= bSize)) {
    const Node& l = m_nodes[a.left];
    const Node& r = m_nodes[a.right];
    const bool leftFirst = BoxDistance2(l.lo, l.hi, bLo, bHi) <=
                           BoxDistance2(r.lo, r.hi, bLo, bHi);
    Walk(leftFirst ? a.left : a.right, other, nodeB, bToA, limit2, best2, pairs,
         at, tris);
    Walk(leftFirst ? a.right : a.left, other, nodeB, bToA, limit2, best2, pairs,
         at, tris);
  } else {
    const Node& l = other.m_nodes[b.left];
    const Node& r = other.m_nodes[b.right];
    glm::dvec3 lLo, lHi, rLo, rHi;
    TransformBox(bToA, l.lo, l.hi, lLo, lHi);
    TransformBox(bToA, r.lo, r.hi, rLo, rHi);
    const bool leftFirst = BoxDistance2(a.lo, a.hi, lLo, lHi) <=
                           BoxDistance2(a.lo, a.hi, rLo, rHi);
    Walk(nodeA, other, leftFirst ? b.left : b.right, bToA, limit2, best2, pairs,
         at, tris);
    Walk(nodeA, other, leftFirst ? b.right : b.left, bToA, limit2, best2, pairs,
         at, tris);
  }
}

Mesh::FacePair Mesh::Closest(const glm::dmat4& xfA, const Mesh& other,
                             const glm::dmat4& xfB, double below,
                             TriSeed* seed) const {
  FacePair out;
  out.distance = std::numeric_limits<double>::infinity();
  if (m_tris.empty() || other.m_tris.empty())
    return out;
  const glm::dmat4 bToA = glm::inverse(xfA) * xfB;
  const double start2 = std::isfinite(below) ? below * below : 1e300;
  double best2 = start2;
  std::pair<uint32_t, uint32_t> at{0, 0}, tris{0, 0};
  // A seed -- the triangle pair that was nearest at a pose close to this
  // one -- is a distance this pose attains: the walk then only has to look
  // for something nearer, and prunes nearly everything at once.
  bool seeded = false;
  if (seed != nullptr && seed->valid && seed->a < m_tris.size() &&
      seed->b < other.m_tris.size()) {
    const Tri& ta = m_tris[seed->a];
    const Tri& tb = other.m_tris[seed->b];
    const glm::dvec3 A[3] = {ta.a, ta.b, ta.c};
    const glm::dvec3 B[3] = {glm::dvec3(bToA * glm::dvec4(tb.a, 1.0)),
                             glm::dvec3(bToA * glm::dvec4(tb.b, 1.0)),
                             glm::dvec3(bToA * glm::dvec4(tb.c, 1.0))};
    const double d2 = TriangleDistance2(A, B);
    if (d2 < best2) {
      best2 = d2;
      at = {ta.face, tb.face};
      tris = {seed->a, seed->b};
      seeded = true;
    }
  }
  Walk(0, other, 0, bToA, 0.0, best2, nullptr, &at, &tris);
  if (!seeded && best2 >= start2 && std::isfinite(below))
    return out; // nothing nearer than `below`
  if (seed != nullptr) {
    seed->valid = true;
    seed->a = tris.first;
    seed->b = tris.second;
  }
  out.a = at.first;
  out.b = at.second;
  out.distance = std::sqrt(std::max(0.0, best2));
  return out;
}

bool Mesh::Any(uint32_t nodeA, const Mesh& other, uint32_t nodeB,
               const glm::dmat4& bToA, double limit2, FacePair& out) const {
  const Node& a = m_nodes[nodeA];
  const Node& b = other.m_nodes[nodeB];
  glm::dvec3 bLo, bHi;
  TransformBox(bToA, b.lo, b.hi, bLo, bHi);
  if (BoxDistance2(a.lo, a.hi, bLo, bHi) > limit2)
    return false;
  const bool aLeaf = a.count > 0, bLeaf = b.count > 0;
  if (aLeaf && bLeaf) {
    // As Walk's leaves: B's triangles placed once per leaf pair, each with
    // its box and plane, so a triangle pair whose boxes are further apart
    // than the cut-off, or one wholly beyond the other's plane by more,
    // skips the triangle test. Both are lower bounds on the pair's
    // distance, so the first pair within is the one the plain loop found:
    // a "may these touch?" asked of two far walls measured every strip
    // against every strip (docs/inspect/README.md#within-a-distance).
    struct Placed {
      glm::dvec3 v[3];
      glm::dvec3 lo, hi;
      uint32_t face;
      TriPlane plane;
    };
    thread_local std::vector<Placed> placed;
    placed.resize(b.count);
    const bool planes = g_planeBound.load(std::memory_order_relaxed);
    double slack = 0.0;
    if (planes) {
      double size = 0.0; // the coordinates' size, for the rounding's slack
      for (int k = 0; k < 3; k++)
        size = std::max({size, std::abs(a.lo[k]), std::abs(a.hi[k]),
                         std::abs(bLo[k]), std::abs(bHi[k])});
      slack = 4e-12 * (size + 1.0);
    }
    for (uint32_t j = 0; j < b.count; j++) {
      const Tri& tb = other.m_tris[other.m_order[b.start + j]];
      Placed& q = placed[j];
      q.v[0] = glm::dvec3(bToA * glm::dvec4(tb.a, 1.0));
      q.v[1] = glm::dvec3(bToA * glm::dvec4(tb.b, 1.0));
      q.v[2] = glm::dvec3(bToA * glm::dvec4(tb.c, 1.0));
      q.lo = glm::min(q.v[0], glm::min(q.v[1], q.v[2]));
      q.hi = glm::max(q.v[0], glm::max(q.v[1], q.v[2]));
      q.face = tb.face;
      if (planes)
        q.plane = PlaneOf(q.v);
    }
    uint64_t tested = 0;
    for (uint32_t i = 0; i < a.count; i++) {
      const Tri& ta = m_tris[m_order[a.start + i]];
      if (BoxDistance2(ta.lo, ta.hi, bLo, bHi) > limit2)
        continue;
      const glm::dvec3 A[3] = {ta.a, ta.b, ta.c};
      const TriPlane planeA = planes ? PlaneOf(A) : TriPlane{};
      for (uint32_t j = 0; j < b.count; j++) {
        const Placed& q = placed[j];
        if (BoxDistance2(ta.lo, ta.hi, q.lo, q.hi) > limit2)
          continue;
        if (planes && (PastPlane(planeA, A[0], q.v, limit2, slack) ||
                       PastPlane(q.plane, q.v[0], A, limit2, slack)))
          continue;
        tested++;
        const double d2 = TriangleDistance2(A, q.v);
        if (d2 <= limit2) {
          g_triangleTests.fetch_add(tested, std::memory_order_relaxed);
          out = {ta.face, q.face, std::sqrt(std::max(0.0, d2))};
          return true;
        }
      }
    }
    g_triangleTests.fetch_add(tested, std::memory_order_relaxed);
    return false;
  }
  const double aSize = glm::length(a.hi - a.lo);
  const double bSize = glm::length(bHi - bLo);
  if (bLeaf || (!aLeaf && aSize >= bSize)) {
    const Node& l = m_nodes[a.left];
    const Node& r = m_nodes[a.right];
    const bool leftFirst = BoxDistance2(l.lo, l.hi, bLo, bHi) <=
                           BoxDistance2(r.lo, r.hi, bLo, bHi);
    return Any(leftFirst ? a.left : a.right, other, nodeB, bToA, limit2, out) ||
           Any(leftFirst ? a.right : a.left, other, nodeB, bToA, limit2, out);
  }
  return Any(nodeA, other, b.left, bToA, limit2, out) ||
         Any(nodeA, other, b.right, bToA, limit2, out);
}

std::optional<Mesh::FacePair> Mesh::AnyWithin(const glm::dmat4& xfA,
                                              const Mesh& other,
                                              const glm::dmat4& xfB,
                                              double cutoff) const {
  if (m_tris.empty() || other.m_tris.empty() || cutoff < 0.0)
    return std::nullopt;
  const glm::dmat4 bToA = glm::inverse(xfA) * xfB;
  FacePair out;
  if (!Any(0, other, 0, bToA, cutoff * cutoff, out))
    return std::nullopt;
  return out;
}

std::vector<Mesh::FacePair> Mesh::PairsWithin(const glm::dmat4& xfA,
                                              const Mesh& other,
                                              const glm::dmat4& xfB,
                                              double cutoff) const {
  std::vector<FacePair> out;
  if (m_tris.empty() || other.m_tris.empty() || cutoff < 0.0)
    return out;
  const glm::dmat4 bToA = glm::inverse(xfA) * xfB;
  double ignored = 1e300;
  std::map<std::pair<uint32_t, uint32_t>, double> pairs;
  Walk(0, other, 0, bToA, cutoff * cutoff, ignored, &pairs);
  out.reserve(pairs.size());
  for (const auto& [key, d2] : pairs)
    out.push_back({key.first, key.second, std::sqrt(d2)});
  std::sort(out.begin(), out.end(), [](const FacePair& l, const FacePair& r) {
    return l.distance < r.distance;
  });
  return out;
}

Mesh::Near Mesh::Nearest(const glm::dmat4& xfA, const Mesh& other,
                         const glm::dmat4& xfB, double slack) const {
  Near out;
  if (m_tris.empty() || other.m_tris.empty())
    return out;
  const glm::dmat4 bToA = glm::inverse(xfA) * xfB;
  double best2 = 1e300;
  Walk(0, other, 0, bToA, 0.0, best2, nullptr);
  out.distance = std::sqrt(std::max(0.0, best2));
  // Second pass at a FIXED cut-off, for the face pairs. Cheap next to the
  // first: the bound is tight now, so nearly everything prunes at the top.
  const double limit = out.distance + std::max(slack, 0.0);
  double ignored = 1e300;
  std::map<std::pair<uint32_t, uint32_t>, double> pairs;
  Walk(0, other, 0, bToA, limit * limit, ignored, &pairs);
  out.pairs.reserve(pairs.size());
  for (const auto& [key, d2] : pairs)
    out.pairs.push_back({key.first, key.second, std::sqrt(d2)});
  std::sort(out.pairs.begin(), out.pairs.end(),
            [](const FacePair& l, const FacePair& r) {
              return l.distance < r.distance;
            });
  return out;
}

namespace {

// Whether triangle a-b-c meets the box of half-size `h` round `centre` (the
// separating axes of Akenine-Moller: the box's three, the triangle's normal
// and the nine edge-by-axis crosses). The caller grows `h` by a margin, so
// a triangle that only grazes a cell is counted in it.
bool TriangleMeetsBox(const glm::dvec3& centre, const glm::dvec3& h,
                      const glm::dvec3& a, const glm::dvec3& b,
                      const glm::dvec3& c) {
  const glm::dvec3 v0 = a - centre, v1 = b - centre, v2 = c - centre;
  for (int k = 0; k < 3; k++) {
    const double lo = std::min({v0[k], v1[k], v2[k]});
    const double hi = std::max({v0[k], v1[k], v2[k]});
    if (lo > h[k] || hi < -h[k])
      return false;
  }
  const glm::dvec3 e[3] = {v1 - v0, v2 - v1, v0 - v2};
  for (int i = 0; i < 3; i++)
    for (int k = 0; k < 3; k++) {
      glm::dvec3 unit(0.0);
      unit[k] = 1.0;
      const glm::dvec3 ax = glm::cross(unit, e[i]);
      const double p0 = glm::dot(ax, v0), p1 = glm::dot(ax, v1),
                   p2 = glm::dot(ax, v2);
      const double r =
          h.x * std::abs(ax.x) + h.y * std::abs(ax.y) + h.z * std::abs(ax.z);
      if (std::min({p0, p1, p2}) > r || std::max({p0, p1, p2}) < -r)
        return false;
    }
  const glm::dvec3 n = glm::cross(e[0], e[1]);
  const double d = glm::dot(n, v0);
  const double r =
      h.x * std::abs(n.x) + h.y * std::abs(n.y) + h.z * std::abs(n.z);
  return std::abs(d) <= r;
}

// Each triangle once a query, though it crosses several cells: a stamp per
// triangle, the query's number in it once seen. Per thread, as the queries
// are.
thread_local std::vector<uint32_t> tlStamp;
thread_local uint32_t tlEpoch = 0;
uint32_t NextEpoch(size_t triangles) {
  if (tlStamp.size() < triangles)
    tlStamp.resize(triangles, 0);
  if (++tlEpoch == 0) {
    std::fill(tlStamp.begin(), tlStamp.end(), 0);
    tlEpoch = 1;
  }
  return tlEpoch;
}

// Below this many triangles the tree is fast enough. (A thin tube of a few
// hundred slivers is not: the clearance's queries on the car's cables
// walked hundreds of its boxes a point.)
constexpr size_t kGridMinTriangles = 64;

} // namespace

const Mesh::PointGrid* Mesh::Grid() const {
  if (m_tris.size() < kGridMinTriangles)
    return nullptr;
  std::call_once(m_gridOnce, [&] {
    auto g = std::make_unique<PointGrid>();
    const glm::dvec3 ext = glm::max(m_max - m_min, glm::dvec3(1e-6));
    const double big = std::max({ext.x, ext.y, ext.z});
    // The finest cell whose grid has no more cells than a few a triangle.
    const double target = std::clamp<double>(
        4.0 * static_cast<double>(m_tris.size()), 4096.0, 2097152.0);
    const auto cells = [&](double h) {
      return std::max(1.0, std::ceil(ext.x / h)) *
             std::max(1.0, std::ceil(ext.y / h)) *
             std::max(1.0, std::ceil(ext.z / h));
    };
    double lo = big * 1e-6, hi = big;
    for (int i = 0; i < 60; i++) {
      const double mid = std::sqrt(lo * hi);
      (cells(mid) > target ? lo : hi) = mid;
    }
    for (int attempt = 0; attempt < 8; attempt++) {
      const double h = hi;
      g->cell = h;
      g->nx = static_cast<int>(std::max(1.0, std::ceil(ext.x / h)));
      g->ny = static_cast<int>(std::max(1.0, std::ceil(ext.y / h)));
      g->nz = static_cast<int>(std::max(1.0, std::ceil(ext.z / h)));
      // centred on the box, so the box is inside it with room each side
      const glm::dvec3 span(g->nx * h, g->ny * h, g->nz * h);
      g->origin = 0.5 * (m_min + m_max) - 0.5 * span;
      const double grow = 1e-6 * h + 1e-9;
      const glm::dvec3 half(0.5 * h + grow);
      const auto clampCell = [](double v, int n) {
        return std::clamp(static_cast<int>(std::floor(v)), 0, n - 1);
      };
      std::vector<std::vector<uint32_t>> per(static_cast<size_t>(g->nx) *
                                             g->ny * g->nz);
      size_t refs = 0;
      const size_t cap = 24 * m_tris.size() + 4096;
      bool over = false;
      for (uint32_t t = 0; t < m_tris.size() && !over; t++) {
        const Tri& tr = m_tris[t];
        const int i0 = clampCell((tr.lo.x - grow - g->origin.x) / h, g->nx),
                  i1 = clampCell((tr.hi.x + grow - g->origin.x) / h, g->nx),
                  j0 = clampCell((tr.lo.y - grow - g->origin.y) / h, g->ny),
                  j1 = clampCell((tr.hi.y + grow - g->origin.y) / h, g->ny),
                  k0 = clampCell((tr.lo.z - grow - g->origin.z) / h, g->nz),
                  k1 = clampCell((tr.hi.z + grow - g->origin.z) / h, g->nz);
        for (int k = k0; k <= k1; k++)
          for (int j = j0; j <= j1; j++)
            for (int i = i0; i <= i1; i++) {
              const glm::dvec3 centre =
                  g->origin +
                  glm::dvec3((i + 0.5) * h, (j + 0.5) * h, (k + 0.5) * h);
              if (!TriangleMeetsBox(centre, half, tr.a, tr.b, tr.c))
                continue;
              per[(static_cast<size_t>(k) * g->ny + j) * g->nx + i].push_back(
                  t);
              if (++refs > cap)
                over = true;
            }
      }
      if (over) {
        // slivers crossing too many cells: coarser
        hi *= 1.5;
        continue;
      }
      g->start.assign(per.size() + 1, 0);
      g->tris.reserve(refs);
      for (size_t c = 0; c < per.size(); c++) {
        g->start[c] = static_cast<uint32_t>(g->tris.size());
        g->tris.insert(g->tris.end(), per[c].begin(), per[c].end());
      }
      const auto down = [](double v) {
        float f = static_cast<float>(v);
        return static_cast<double>(f) > v
                   ? std::nextafter(f, -std::numeric_limits<float>::infinity())
                   : f;
      };
      const auto up = [](double v) {
        float f = static_cast<float>(v);
        return static_cast<double>(f) < v
                   ? std::nextafter(f, std::numeric_limits<float>::infinity())
                   : f;
      };
      g->boxes.reserve(g->tris.size());
      for (const uint32_t t : g->tris) {
        const Tri& tr = m_tris[t];
        g->boxes.push_back({down(tr.lo.x), down(tr.lo.y), down(tr.lo.z),
                            up(tr.hi.x), up(tr.hi.y), up(tr.hi.z)});
      }
      g->start[per.size()] = static_cast<uint32_t>(g->tris.size());
      m_grid = std::move(g);
      m_gridMade.store(m_grid.get(), std::memory_order_release);
      return;
    }
  });
  return m_grid.get();
}

bool Mesh::GridDistance(const glm::dvec3& point, double margin,
                        double& best2) const {
  const PointGrid* g = Grid();
  if (g == nullptr)
    return false;
  // Every triangle with a point nearer than the bound has that point in a
  // cell of this range (grown a micrometre: no rounding of the bound or of
  // the cells' edges loses one).
  const double r = std::sqrt(best2) * (1.0 + 1e-12) + 1e-6;
  const double h = g->cell;
  const glm::dvec3 lo = (point - r - g->origin) / h;
  const glm::dvec3 hi = (point + r - g->origin) / h;
  if (hi.x < 0.0 || hi.y < 0.0 || hi.z < 0.0 || lo.x >= g->nx ||
      lo.y >= g->ny || lo.z >= g->nz)
    return true; // nothing of the mesh within the bound
  const auto at = [](double v, int n) {
    return std::clamp(static_cast<int>(std::floor(v)), 0, n - 1);
  };
  const int i0 = at(lo.x, g->nx), i1 = at(hi.x, g->nx);
  const int j0 = at(lo.y, g->ny), j1 = at(hi.y, g->ny);
  const int k0 = at(lo.z, g->nz), k1 = at(hi.z, g->nz);
  if (static_cast<double>(i1 - i0 + 1) * (j1 - j0 + 1) * (k1 - k0 + 1) > 512.0)
    return false;
  const uint32_t epoch = NextEpoch(m_tris.size());
  std::vector<uint32_t>& stamp = tlStamp;
  const auto boxD2 = [&](const glm::dvec3& blo, const glm::dvec3& bhi) {
    const glm::dvec3 d = glm::max(glm::max(blo - point, point - bhi), 0.0);
    return glm::dot(d, d);
  };
  // A cell no nearer than the best so far holds no nearer point of a
  // triangle: the triangle's nearest point is in a cell of its own, asked
  // there. (Its box grown as the triangles' cells were, so no rounding
  // skips one.)
  const double grow = 1e-6 * h + 1e-9;
  for (int k = k0; k <= k1; k++)
    for (int j = j0; j <= j1; j++)
      for (int i = i0; i <= i1; i++) {
        const glm::dvec3 clo =
            g->origin + glm::dvec3(i * h, j * h, k * h) - grow;
        if (boxD2(clo, clo + (h + 2.0 * grow)) >= best2)
          continue;
        const size_t c = (static_cast<size_t>(k) * g->ny + j) * g->nx + i;
        for (uint32_t q = g->start[c]; q < g->start[c + 1]; q++) {
          // the float box holds the triangle's: no nearer than the triangle
          const std::array<float, 6>& bx = g->boxes[q];
          if (boxD2(glm::dvec3(bx[0], bx[1], bx[2]),
                    glm::dvec3(bx[3], bx[4], bx[5])) >= best2)
            continue;
          const uint32_t ti = g->tris[q];
          if (stamp[ti] == epoch)
            continue;
          stamp[ti] = epoch;
          const Tri& t = m_tris[ti];
          const double plane =
              std::abs(glm::dot(glm::dvec3(t.n), point - t.a)) - margin;
          if (plane > 0.0 && plane * plane >= best2)
            continue;
          const glm::dvec3 cq = ClosestOnTriangle(point, t.a, t.b, t.c);
          best2 = std::min(best2, glm::dot(cq - point, cq - point));
        }
      }
  return true;
}

double Mesh::DistanceTo(const glm::dvec3& point, double below) const {
  if (m_tris.empty() || m_nodes.empty() || !(below > 0.0))
    return std::numeric_limits<double>::infinity();
  double best2 = std::isfinite(below) ? below * below : 1e300;
  const double start2 = best2;
  // The plane bound's margin: a float normal is off the true one by under
  // 1.2e-7, which moves a dot product with p - a (no longer than the
  // distance to the box's middle and half its diagonal) by under that times
  // the length; and a micrometre, so that a triangle the bound skips is one
  // whose own distance, as ClosestOnTriangle computes it, is further than
  // the best so far -- the answer is the one the walk without the bound
  // gives, bit for bit.
  const double margin =
      2.5e-7 * (glm::length(point - m_centre) + m_halfDiagonal) + 1e-6;
  // Bounded, a large mesh answers from its grid; the same triangles within
  // the bound are measured, so the same least.
  if (std::isfinite(below) && GridDistance(point, margin, best2)) {
    if (best2 >= start2)
      return std::numeric_limits<double>::infinity();
    return std::sqrt(best2);
  }
  // Nearer child first, pruned at the best so far, as Walk does. Each node
  // goes on the stack with its box's distance, worked out once: the best
  // only falls, so a child already no nearer than it when pushed never
  // would be, and is not pushed. The tree is at most 24 deep, so the stack
  // holds at most 26.
  const auto boxD2 = [&](const glm::dvec3& lo, const glm::dvec3& hi) {
    const glm::dvec3 d = glm::max(glm::max(lo - point, point - hi), 0.0);
    return glm::dot(d, d);
  };
  std::array<std::pair<uint32_t, double>, 64> stack;
  size_t top = 0;
  stack[top++] = {0, boxD2(m_nodes[0].lo, m_nodes[0].hi)};
  while (top > 0) {
    const auto [ni, nd2] = stack[--top];
    const Node& n = m_nodes[ni];
    if (nd2 >= best2)
      continue;
    if (n.count > 0) {
      for (uint32_t i = 0; i < n.count; i++) {
        const Tri& t = m_tris[m_order[n.start + i]];
        if (boxD2(t.lo, t.hi) >= best2)
          continue;
        const double plane =
            std::abs(glm::dot(glm::dvec3(t.n), point - t.a)) - margin;
        if (plane > 0.0 && plane * plane >= best2)
          continue;
        const glm::dvec3 q = ClosestOnTriangle(point, t.a, t.b, t.c);
        best2 = std::min(best2, glm::dot(q - point, q - point));
      }
      continue;
    }
    const Node& l = m_nodes[n.left];
    const Node& r = m_nodes[n.right];
    const double ld2 = boxD2(l.lo, l.hi), rd2 = boxD2(r.lo, r.hi);
    const bool leftFirst = ld2 <= rd2;
    const std::pair<uint32_t, double> closer{leftFirst ? n.left : n.right,
                                             leftFirst ? ld2 : rd2};
    const std::pair<uint32_t, double> further{leftFirst ? n.right : n.left,
                                              leftFirst ? rd2 : ld2};
    if (further.second < best2)
      stack[top++] = further;
    if (closer.second < best2)
      stack[top++] = closer;
  }
  if (best2 >= start2)
    return std::numeric_limits<double>::infinity();
  return std::sqrt(best2);
}

double Mesh::DistanceLessDeflection(const glm::dvec3& point,
                                    double upper) const {
  if (m_planeFace.empty())
    return DistanceTo(point) - m_deflection;
  if (m_tris.empty() || m_nodes.empty())
    return std::numeric_limits<double>::infinity();
  double best = upper;
  const auto boxD = [&](const glm::dvec3& lo, const glm::dvec3& hi) {
    const glm::dvec3 d = glm::max(glm::max(lo - point, point - hi), 0.0);
    return std::sqrt(glm::dot(d, d));
  };
  std::vector<uint32_t> stack{0};
  while (!stack.empty()) {
    const Node& n = m_nodes[stack.back()];
    stack.pop_back();
    // no triangle in it is nearer, less the most any is off
    if (boxD(n.lo, n.hi) - m_deflection >= best)
      continue;
    if (n.count > 0) {
      for (uint32_t i = 0; i < n.count; i++) {
        const Tri& t = m_tris[m_order[n.start + i]];
        if (boxD(t.lo, t.hi) - m_deflection >= best)
          continue;
        const glm::dvec3 q = ClosestOnTriangle(point, t.a, t.b, t.c);
        const double d = glm::length(q - point);
        double off = m_deflection;
        if (t.face < m_planeFace.size() && m_planeFace[t.face]) {
          // The point's foot on the plane inside the triangle (or on its
          // edge): the true face holds it too -- a chord of a convex
          // boundary cuts inside the face, and a hole's chord over it only
          // makes the mesh nearer than the face. A foot outside the
          // triangle, past a chord, may be nearer the true face's edge.
          const glm::dvec3 e0 = t.b - t.a, e1 = t.c - t.a, w = point - t.a;
          const double d00 = glm::dot(e0, e0), d01 = glm::dot(e0, e1),
                       d11 = glm::dot(e1, e1), d20 = glm::dot(w, e0),
                       d21 = glm::dot(w, e1);
          const double den = d00 * d11 - d01 * d01;
          if (den > 0.0) {
            const double v = (d11 * d20 - d01 * d21) / den;
            const double u = (d00 * d21 - d01 * d20) / den;
            // (the dot products with e0, e1 are those of the foot: the
            // normal component drops out)
            if (v >= -1e-9 && u >= -1e-9 && 1.0 - u - v >= -1e-9) {
              off = m_planeEps;
            } else {
              // Outside: its nearest point is on an edge. One shared with
              // another triangle of the plane is no chord, and the plane
              // there is as exact (a vertex is left at the deflection).
              const glm::dvec3 vs[3] = {t.a, t.b, t.c};
              for (int k = 0; k < 3; k++) {
                if (!(t.inner & (1u << k)))
                  continue;
                const glm::dvec3 p0 = vs[k], p1 = vs[(k + 1) % 3];
                const glm::dvec3 e = p1 - p0;
                const double f = glm::dot(q - p0, e) / glm::dot(e, e);
                if (f > 1e-9 && f < 1.0 - 1e-9 &&
                    glm::length(q - (p0 + f * e)) <= 1e-9 * (1.0 + d))
                  off = m_planeEps;
              }
            }
          }
        }
        best = std::min(best, d - off);
      }
      continue;
    }
    const Node& l = m_nodes[n.left];
    const Node& r = m_nodes[n.right];
    const bool leftFirst = boxD(l.lo, l.hi) <= boxD(r.lo, r.hi);
    stack.push_back(leftFirst ? n.right : n.left);
    stack.push_back(leftFirst ? n.left : n.right);
  }
  return best;
}

Mesh::PointHit Mesh::ClosestTo(const glm::dvec3& point, double below) const {
  PointHit out;
  if (m_tris.empty() || m_nodes.empty() || !(below > 0.0))
    return out;
  double best2 = std::isfinite(below) ? below * below : 1e300;
  const double start2 = best2;
  glm::dvec3 at{0.0};
  uint32_t bestTri = 0;
  std::vector<uint32_t> stack{0};
  const auto boxD2 = [&](const glm::dvec3& lo, const glm::dvec3& hi) {
    const glm::dvec3 d = glm::max(glm::max(lo - point, point - hi), 0.0);
    return glm::dot(d, d);
  };
  while (!stack.empty()) {
    const Node& n = m_nodes[stack.back()];
    stack.pop_back();
    if (boxD2(n.lo, n.hi) >= best2)
      continue;
    if (n.count > 0) {
      for (uint32_t i = 0; i < n.count; i++) {
        const Tri& t = m_tris[m_order[n.start + i]];
        if (boxD2(t.lo, t.hi) >= best2)
          continue;
        const glm::dvec3 q = ClosestOnTriangle(point, t.a, t.b, t.c);
        const double d2 = glm::dot(q - point, q - point);
        if (d2 < best2) {
          best2 = d2;
          at = q;
          bestTri = m_order[n.start + i];
        }
      }
      continue;
    }
    const Node& l = m_nodes[n.left];
    const Node& r = m_nodes[n.right];
    const bool leftFirst = boxD2(l.lo, l.hi) <= boxD2(r.lo, r.hi);
    stack.push_back(leftFirst ? n.right : n.left);
    stack.push_back(leftFirst ? n.left : n.right);
  }
  if (best2 >= start2)
    return out;
  out.found = true;
  out.point = at;
  out.distance = std::sqrt(best2);
  const auto unitNormal = [&](const Tri& t) {
    const glm::dvec3 c = glm::cross(t.b - t.a, t.c - t.a);
    const double len = glm::length(c);
    glm::dvec3 nrm = len > 0.0 ? c / len : glm::dvec3(0.0);
    if (glm::dot(nrm, point - at) < 0.0)
      nrm = -nrm;
    return nrm;
  };
  const Tri& bt = m_tris[bestTri];
  out.face = bt.face;
  out.normal = unitNormal(bt);
  // Every triangle the point touches: a crease where two of them turn more
  // than kCreaseDeg from each other (facets of one curved face do not).
  const double eps = 1e-7 * std::max(1.0, m_halfDiagonal);
  const double cosCrease = std::cos(angles::ToRadians(kCreaseDeg));
  stack.assign(1, 0);
  while (!stack.empty() && !out.crease) {
    const Node& n = m_nodes[stack.back()];
    stack.pop_back();
    const glm::dvec3 d = glm::max(glm::max(n.lo - at, at - n.hi), 0.0);
    if (glm::dot(d, d) > eps * eps)
      continue;
    if (n.count > 0) {
      for (uint32_t i = 0; i < n.count && !out.crease; i++) {
        const Tri& t = m_tris[m_order[n.start + i]];
        const glm::dvec3 q = ClosestOnTriangle(at, t.a, t.b, t.c);
        if (glm::dot(q - at, q - at) > eps * eps)
          continue;
        const glm::dvec3 c = glm::cross(t.b - t.a, t.c - t.a);
        const double len = glm::length(c);
        if (len > 0.0 && std::abs(glm::dot(c / len, out.normal)) < cosCrease)
          out.crease = true;
      }
      continue;
    }
    stack.push_back(n.left);
    stack.push_back(n.right);
  }
  return out;
}

namespace {

// Slab test for segment p + t * (q - p) against [lo, hi] for t in [0, tMax].
// Returns entry t (<= tMax), or +inf on miss.
double RayBoxSegment(const glm::dvec3& p, const glm::dvec3& inv,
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

bool RayTriSegment(const glm::dvec3& p, const glm::dvec3& dir,
                   const glm::dvec3& a, const glm::dvec3& b,
                   const glm::dvec3& c, double tMax, double eps, double& outT) {
  const glm::dvec3 e1 = b - a, e2 = c - a;
  const glm::dvec3 h = glm::cross(dir, e2);
  const double det = glm::dot(e1, h);
  if (std::abs(det) < 1e-300)
    return false;
  const double f = 1.0 / det;
  const glm::dvec3 s = p - a;
  const double u = f * glm::dot(s, h);
  if (u < -eps || u > 1.0 + eps)
    return false;
  const glm::dvec3 q = glm::cross(s, e1);
  const double v = f * glm::dot(dir, q);
  if (v < -eps || u + v > 1.0 + eps)
    return false;
  const double tt = f * glm::dot(e2, q);
  if (tt >= 0.0 && tt <= tMax) {
    outT = tt;
    return true;
  }
  return false;
}

double PointSegmentDist2(const glm::dvec3& p, const glm::dvec3& a,
                         const glm::dvec3& b) {
  const glm::dvec3 ab = b - a;
  const double len2 = glm::dot(ab, ab);
  if (len2 <= 1e-300)
    return glm::dot(p - a, p - a);
  const double t = std::clamp(glm::dot(p - a, ab) / len2, 0.0, 1.0);
  const glm::dvec3 d = p - (a + ab * t);
  return glm::dot(d, d);
}

double SegmentTriangleDist2(const glm::dvec3& p, const glm::dvec3& q,
                            const glm::dvec3& a, const glm::dvec3& b,
                            const glm::dvec3& c) {
  double tHit = 0.0;
  if (RayTriSegment(p, q - p, a, b, c, 1.0, 1e-12, tHit))
    return 0.0;
  double best =
      std::min({SegmentDistance2(p, q, a, b), SegmentDistance2(p, q, b, c),
                SegmentDistance2(p, q, c, a)});
  const glm::dvec3 cp = ClosestOnTriangle(p, a, b, c);
  best = std::min(best, glm::dot(p - cp, p - cp));
  const glm::dvec3 cq = ClosestOnTriangle(q, a, b, c);
  best = std::min(best, glm::dot(q - cq, q - cq));
  return best;
}

} // namespace

Mesh::RayHit Mesh::Segment(const glm::dvec3& p, const glm::dvec3& q) const {
  RayHit best;
  if (m_tris.empty() || m_nodes.empty())
    return best;
  const glm::dvec3 dir = q - p;
  if (glm::dot(dir, dir) == 0.0)
    return best;
  const glm::dvec3 inv(1.0 / dir.x, 1.0 / dir.y, 1.0 / dir.z);
  const double pad =
      1e-12 * (1.0 + std::max({std::abs(m_min.x), std::abs(m_min.y),
                               std::abs(m_min.z), std::abs(m_max.x),
                               std::abs(m_max.y), std::abs(m_max.z)}));
  double bestT = 1.0;
  std::array<std::pair<uint32_t, double>, 64> stack;
  size_t top = 0;
  const double rootT =
      RayBoxSegment(p, inv, m_nodes[0].lo, m_nodes[0].hi, bestT, pad);
  if (rootT > bestT)
    return best;
  stack[top++] = {0, rootT};
  while (top > 0) {
    const auto [ni, entryT] = stack[--top];
    if (entryT > bestT)
      continue;
    const Node& n = m_nodes[ni];
    if (n.count > 0) {
      for (uint32_t i = 0; i < n.count; i++) {
        const uint32_t ti = m_order[n.start + i];
        const Tri& tri = m_tris[ti];
        if (RayBoxSegment(p, inv, tri.lo, tri.hi, bestT, pad) > bestT)
          continue;
        double tt = 0.0;
        if (RayTriSegment(p, dir, tri.a, tri.b, tri.c, bestT, 1e-12, tt)) {
          bestT = tt;
          best.hit = true;
          best.t = tt;
          best.face = tri.face;
          best.triangle = ti;
        }
      }
      continue;
    }
    const Node& l = m_nodes[n.left];
    const Node& r = m_nodes[n.right];
    const double tl = RayBoxSegment(p, inv, l.lo, l.hi, bestT, pad);
    const double tr = RayBoxSegment(p, inv, r.lo, r.hi, bestT, pad);
    if (tl < tr) {
      if (tr <= bestT)
        stack[top++] = {n.right, tr};
      if (tl <= bestT)
        stack[top++] = {n.left, tl};
    } else {
      if (tl <= bestT)
        stack[top++] = {n.left, tl};
      if (tr <= bestT)
        stack[top++] = {n.right, tr};
    }
  }
  if (best.hit)
    best.point = p + dir * best.t;
  return best;
}

bool Mesh::AnyHit(const glm::dvec3& p, const glm::dvec3& q) const {
  if (m_tris.empty() || m_nodes.empty())
    return false;
  const glm::dvec3 dir = q - p;
  if (glm::dot(dir, dir) == 0.0)
    return false;
  const glm::dvec3 inv(1.0 / dir.x, 1.0 / dir.y, 1.0 / dir.z);
  const double pad =
      1e-12 * (1.0 + std::max({std::abs(m_min.x), std::abs(m_min.y),
                               std::abs(m_min.z), std::abs(m_max.x),
                               std::abs(m_max.y), std::abs(m_max.z)}));
  std::array<uint32_t, 64> stack;
  size_t top = 0;
  if (RayBoxSegment(p, inv, m_nodes[0].lo, m_nodes[0].hi, 1.0, pad) > 1.0)
    return false;
  stack[top++] = 0;
  while (top > 0) {
    const Node& n = m_nodes[stack[--top]];
    if (n.count > 0) {
      for (uint32_t i = 0; i < n.count; i++) {
        const Tri& tri = m_tris[m_order[n.start + i]];
        if (RayBoxSegment(p, inv, tri.lo, tri.hi, 1.0, pad) > 1.0)
          continue;
        double tt = 0.0;
        if (RayTriSegment(p, dir, tri.a, tri.b, tri.c, 1.0, 1e-12, tt))
          return true;
      }
      continue;
    }
    const Node& l = m_nodes[n.left];
    const Node& r = m_nodes[n.right];
    const double tl = RayBoxSegment(p, inv, l.lo, l.hi, 1.0, pad);
    const double tr = RayBoxSegment(p, inv, r.lo, r.hi, 1.0, pad);
    if (tl < tr) {
      if (tr <= 1.0)
        stack[top++] = n.right;
      if (tl <= 1.0)
        stack[top++] = n.left;
    } else {
      if (tl <= 1.0)
        stack[top++] = n.left;
      if (tr <= 1.0)
        stack[top++] = n.right;
    }
  }
  return false;
}

std::vector<Mesh::RayHit> Mesh::SegmentAll(const glm::dvec3& p,
                                           const glm::dvec3& q) const {
  std::vector<RayHit> hits;
  if (m_tris.empty() || m_nodes.empty())
    return hits;
  const glm::dvec3 dir = q - p;
  if (glm::dot(dir, dir) == 0.0)
    return hits;
  const glm::dvec3 inv(1.0 / dir.x, 1.0 / dir.y, 1.0 / dir.z);
  const double pad =
      1e-12 * (1.0 + std::max({std::abs(m_min.x), std::abs(m_min.y),
                               std::abs(m_min.z), std::abs(m_max.x),
                               std::abs(m_max.y), std::abs(m_max.z)}));
  std::array<uint32_t, 64> stack;
  size_t top = 0;
  if (RayBoxSegment(p, inv, m_nodes[0].lo, m_nodes[0].hi, 1.0, pad) > 1.0)
    return hits;
  stack[top++] = 0;
  while (top > 0) {
    const Node& n = m_nodes[stack[--top]];
    if (n.count > 0) {
      for (uint32_t i = 0; i < n.count; i++) {
        const uint32_t ti = m_order[n.start + i];
        const Tri& tri = m_tris[ti];
        if (RayBoxSegment(p, inv, tri.lo, tri.hi, 1.0, pad) > 1.0)
          continue;
        double tt = 0.0;
        if (RayTriSegment(p, dir, tri.a, tri.b, tri.c, 1.0, 1e-12, tt)) {
          RayHit h;
          h.hit = true;
          h.t = tt;
          h.face = tri.face;
          h.triangle = ti;
          h.point = p + dir * tt;
          hits.push_back(h);
        }
      }
      continue;
    }
    const Node& l = m_nodes[n.left];
    const Node& r = m_nodes[n.right];
    if (RayBoxSegment(p, inv, r.lo, r.hi, 1.0, pad) <= 1.0)
      stack[top++] = n.right;
    if (RayBoxSegment(p, inv, l.lo, l.hi, 1.0, pad) <= 1.0)
      stack[top++] = n.left;
  }
  std::sort(hits.begin(), hits.end(),
            [](const RayHit& a, const RayHit& b) { return a.t < b.t; });
  return hits;
}

bool Mesh::IsGrazeHit(const RayHit& hit, const glm::dvec3& p,
                      const glm::dvec3& q, double radius) const {
  if (!hit.hit || hit.triangle >= m_tris.size())
    return false;
  const Tri& t = m_tris[hit.triangle];
  const double r2 = radius * radius;
  const glm::dvec3 vs[3] = {t.a, t.b, t.c};
  for (int k = 0; k < 3; k++) {
    if (t.inner & (1u << k))
      continue;
    if (PointSegmentDist2(hit.point, vs[k], vs[(k + 1) % 3]) <= r2)
      return true;
  }
  const bool isPlane = t.face < m_planeFace.size() && m_planeFace[t.face];
  if (!isPlane) {
    const glm::dvec3 dir = q - p;
    const double len = glm::length(dir);
    if (len <= 0.0)
      return false;
    const glm::dvec3 n = glm::dvec3(t.n);
    if (glm::dot(n, n) < 0.25 || std::abs(glm::dot(n, dir / len)) < 0.35)
      return true;
  }
  return false;
}

namespace {

// Counted only once something has asked for the count: a sight query asks
// millions of lines on every core, and one shared counter would be what
// they wait for.
std::atomic<uint64_t> g_nearTests{0};
std::atomic<bool> g_nearCounted{false};
std::atomic<bool> g_nearBound{true};

// A line seen end on: across its direction, a triangle is three points of a
// plane and the line the plane's origin. An axis of that plane that has all
// three further than `reach` to one side holds the whole triangle further
// than `reach` from the line, and so from any segment of it
// (docs/inspect/README.md#the-faces-near-a-line).
struct EndOnLine {
  glm::dvec3 o{0.0}, u{0.0}, v{0.0};
  double reach2 = 0.0;

  // `size`: the coordinates' largest, for the slack the rounding of the
  // projection and of the exact test asks.
  EndOnLine(const glm::dvec3& p, const glm::dvec3& dir, double radius,
            double size)
      : o(p) {
    const glm::dvec3 w = glm::normalize(dir);
    const glm::dvec3 aw = glm::abs(w);
    const glm::dvec3 ref = aw.x <= aw.y && aw.x <= aw.z ? glm::dvec3(1, 0, 0)
                           : aw.y <= aw.z               ? glm::dvec3(0, 1, 0)
                                                        : glm::dvec3(0, 0, 1);
    u = glm::normalize(glm::cross(w, ref));
    v = glm::cross(w, u);
    const double reach = radius + 1e-8 * (1.0 + size);
    reach2 = reach * reach;
  }
  glm::dvec2 At(const glm::dvec3& x) const {
    const glm::dvec3 d = x - o;
    return {glm::dot(d, u), glm::dot(d, v)};
  }
  // Whether edge a-b is beyond the reach.
  bool PastEdge(const glm::dvec2& a, const glm::dvec2& b) const {
    const glm::dvec2 e = b - a;
    const double s = e.x * a.y - e.y * a.x;
    return s * s > reach2 * glm::dot(e, e);
  }
  // Whether triangle a, b, c is, by one of its edges' normals. Not asked of
  // one seen nearly edge on: where the line runs almost in its plane the
  // exact test's own crossing is rounding, and its answer is kept.
  bool PastTriangle(const glm::dvec3& A, const glm::dvec3& B,
                    const glm::dvec3& C) const {
    const glm::dvec2 a = At(A), b = At(B), c = At(C);
    const glm::dvec2 ab = b - a, ac = c - a;
    const double area = ab.x * ac.y - ab.y * ac.x;
    const glm::dvec3 e1 = B - A, e2 = C - A;
    if (!(area * area > 1e-12 * glm::dot(e1, e1) * glm::dot(e2, e2)))
      return false;
    const auto past = [&](const glm::dvec2& p, const glm::dvec2& q,
                          const glm::dvec2& r) {
      const glm::dvec2 e = q - p;
      const double s = e.x * p.y - e.y * p.x; // p's (and q's) side
      const double f = e.x * r.y - e.y * r.x; // r's
      if (!((s > 0.0 && f > 0.0) || (s < 0.0 && f < 0.0)))
        return false;
      const double m = std::min(std::abs(s), std::abs(f));
      return m * m > reach2 * glm::dot(e, e);
    };
    return past(a, b, c) || past(b, c, a) || past(c, a, b);
  }
};

} // namespace

namespace testing {
uint64_t NearTests() {
  g_nearCounted.store(true, std::memory_order_relaxed);
  return g_nearTests.load(std::memory_order_relaxed);
}
void NearBound(bool on) { g_nearBound.store(on, std::memory_order_relaxed); }
} // namespace testing

bool Mesh::SegmentNearFaces(const glm::dvec3& p, const glm::dvec3& q,
                            double radius, std::vector<uint32_t>& faces) const {
  if (m_tris.empty() || m_nodes.empty() || radius < 0.0)
    return false;
  const glm::dvec3 dir = q - p;
  if (glm::dot(dir, dir) == 0.0)
    return false;
  const glm::dvec3 inv(1.0 / dir.x, 1.0 / dir.y, 1.0 / dir.z);
  const double size =
      std::max({std::abs(m_min.x), std::abs(m_min.y), std::abs(m_min.z),
                std::abs(m_max.x), std::abs(m_max.y), std::abs(m_max.z)});
  const double pad = radius + 1e-12 * (1.0 + size);
  const double r2 = radius * radius;
  const size_t before = faces.size();
  std::array<uint32_t, 64> stack;
  size_t top = 0;
  if (RayBoxSegment(p, inv, m_nodes[0].lo, m_nodes[0].hi, 1.0, pad) > 1.0)
    return false;
  const bool bound = g_nearBound.load(std::memory_order_relaxed);
  const EndOnLine line(
      p, dir, radius,
      std::max({size, std::abs(p.x), std::abs(p.y), std::abs(p.z),
                std::abs(q.x), std::abs(q.y), std::abs(q.z)}));
  uint64_t tested = 0;
  stack[top++] = 0;
  while (top > 0) {
    const Node& n = m_nodes[stack[--top]];
    if (n.count > 0) {
      for (uint32_t i = 0; i < n.count; i++) {
        const Tri& tri = m_tris[m_order[n.start + i]];
        const bool isPlane =
            tri.face < m_planeFace.size() && m_planeFace[tri.face];
        // A planar face matches the exact B-Rep plane across every interior
        // triangle; only curved or straight boundary edges can differ.
        if (isPlane && (tri.inner & 7u) == 7u)
          continue;
        if (RayBoxSegment(p, inv, tri.lo, tri.hi, 1.0, pad) > 1.0)
          continue;
        // a face listed already: this triangle has nothing to add
        if (std::find(faces.begin() + before, faces.end(), tri.face) !=
            faces.end())
          continue;
        if (isPlane) {
          const glm::dvec3 vs[3] = {tri.a, tri.b, tri.c};
          for (int k = 0; k < 3; k++) {
            if (tri.inner & (1u << k))
              continue;
            const glm::dvec3 &a = vs[k], &b = vs[(k + 1) % 3];
            if (bound && line.PastEdge(line.At(a), line.At(b)))
              continue;
            tested++;
            if (SegmentDistance2(p, q, a, b) <= r2) {
              faces.push_back(tri.face);
              break;
            }
          }
        } else if (!bound || !line.PastTriangle(tri.a, tri.b, tri.c)) {
          tested++;
          if (SegmentTriangleDist2(p, q, tri.a, tri.b, tri.c) <= r2)
            faces.push_back(tri.face);
        }
      }
      continue;
    }
    const Node& l = m_nodes[n.left];
    const Node& r = m_nodes[n.right];
    if (RayBoxSegment(p, inv, r.lo, r.hi, 1.0, pad) <= 1.0)
      stack[top++] = n.right;
    if (RayBoxSegment(p, inv, l.lo, l.hi, 1.0, pad) <= 1.0)
      stack[top++] = n.left;
  }
  if (g_nearCounted.load(std::memory_order_relaxed))
    g_nearTests.fetch_add(tested, std::memory_order_relaxed);
  return faces.size() > before;
}

std::shared_ptr<const mesh::Bvh> Mesh::Tree() const {
  std::call_once(m_treeOnce, [this] {
    auto soup = std::make_shared<mesh::TriMesh>();
    soup->positions.reserve(m_tris.size() * 3);
    soup->triangles.reserve(m_tris.size());
    for (const Tri& t : m_tris) {
      const auto k = static_cast<uint32_t>(soup->positions.size());
      soup->positions.push_back(t.a);
      soup->positions.push_back(t.b);
      soup->positions.push_back(t.c);
      soup->triangles.push_back({k, k + 1, k + 2});
    }
    m_tree = std::make_shared<const mesh::Bvh>(std::move(soup));
  });
  return m_tree;
}

bool Mesh::Contains(const glm::dvec3& point) const {
  if (m_tris.empty() || m_open)
    return false;
  if (point.x < m_min.x || point.x > m_max.x || point.y < m_min.y ||
      point.y > m_max.y || point.z < m_min.z || point.z > m_max.z)
    return false;
  // Parity along +X. A ray that grazes a shared edge can be counted twice,
  // so three rays vote — the cheap standard defence, and enough for a test
  // whose whole point is "one body is buried in another".
  static const glm::dvec3 dirs[3] = {
      glm::normalize(glm::dvec3(1.0, 0.013, 0.007)),
      glm::normalize(glm::dvec3(0.011, 1.0, 0.017)),
      glm::normalize(glm::dvec3(0.019, 0.009, 1.0))};
  // The grid, where a distance query has made it: the cells the ray passes
  // hold every triangle it can cross, each tested as the tree's walk tests
  // it, so the count is the same.
  const PointGrid* grid = m_gridMade.load(std::memory_order_acquire);
  int inside = 0;
  for (int di = 0; di < 3; di++) {
    const glm::dvec3& dir = dirs[di];
    int crossings = 0;
    // Möller–Trumbore, front and back faces alike.
    const auto crosses = [&](const Tri& t) {
      const glm::dvec3 e1 = t.b - t.a, e2 = t.c - t.a;
      const glm::dvec3 p = glm::cross(dir, e2);
      const double det = glm::dot(e1, p);
      if (std::abs(det) < 1e-12)
        return false;
      const double invDet = 1.0 / det;
      const glm::dvec3 tv = point - t.a;
      const double u = glm::dot(tv, p) * invDet;
      if (u < 0.0 || u > 1.0)
        return false;
      const glm::dvec3 q = glm::cross(tv, e1);
      const double v = glm::dot(dir, q) * invDet;
      if (v < 0.0 || u + v > 1.0)
        return false;
      return glm::dot(e2, q) * invDet > 1e-9;
    };
    if (grid != nullptr) {
      // Slab by slab along the ray's main axis (each ray's every component
      // is positive), the cells across each slab that the ray's stretch in
      // it can touch, grown as the triangles' cells were.
      const int k = di, a = (di + 1) % 3, b = (di + 2) % 3;
      const int n[3] = {grid->nx, grid->ny, grid->nz};
      const double h = grid->cell;
      const glm::dvec3& o = grid->origin;
      const double grow = 1e-6 * h + 1e-9;
      const uint32_t epoch = NextEpoch(m_tris.size());
      const auto cellOf = [&](double v, int axis) {
        return std::clamp(static_cast<int>(std::floor((v - o[axis]) / h)), 0,
                          n[axis] - 1);
      };
      for (int ik = cellOf(point[k], k); ik < n[k]; ik++) {
        const double s0 = std::max(point[k], o[k] + ik * h);
        const double s1 = o[k] + (ik + 1) * h;
        const double t0 = (s0 - point[k]) / dir[k];
        const double t1 = (s1 - point[k]) / dir[k] + grow;
        const double a0 = point[a] + dir[a] * t0 - grow;
        const double a1 = point[a] + dir[a] * t1 + grow;
        const double b0 = point[b] + dir[b] * t0 - grow;
        const double b1 = point[b] + dir[b] * t1 + grow;
        if (a0 > o[a] + n[a] * h || b0 > o[b] + n[b] * h)
          break; // off the grid, and only further off from here
        int idx[3];
        idx[k] = ik;
        for (int ia = cellOf(a0, a); ia <= cellOf(a1, a); ia++)
          for (int ib = cellOf(b0, b); ib <= cellOf(b1, b); ib++) {
            idx[a] = ia;
            idx[b] = ib;
            const size_t c =
                (static_cast<size_t>(idx[2]) * n[1] + idx[1]) * n[0] + idx[0];
            for (uint32_t q = grid->start[c]; q < grid->start[c + 1]; q++) {
              const uint32_t ti = grid->tris[q];
              if (tlStamp[ti] == epoch)
                continue;
              tlStamp[ti] = epoch;
              if (crosses(m_tris[ti]))
                crossings++;
            }
          }
      }
    } else {
      // Down the tree: only the boxes the ray passes through (a slab test),
      // so a point costs the triangles along its ray, not every triangle.
      const glm::dvec3 inv(1.0 / dir.x, 1.0 / dir.y, 1.0 / dir.z);
      const auto hits = [&](const glm::dvec3& lo, const glm::dvec3& hi) {
        double t0 = 0.0, t1 = 1e300;
        for (int k = 0; k < 3; ++k) {
          double a = (lo[k] - point[k]) * inv[k];
          double b = (hi[k] - point[k]) * inv[k];
          if (a > b)
            std::swap(a, b);
          t0 = std::max(t0, a);
          t1 = std::min(t1, b);
          if (t0 > t1)
            return false;
        }
        return true;
      };
      std::vector<uint32_t> stack{0};
      while (!stack.empty()) {
        const Node& nd = m_nodes[stack.back()];
        stack.pop_back();
        if (!hits(nd.lo, nd.hi))
          continue;
        if (nd.count == 0) {
          stack.push_back(nd.left);
          stack.push_back(nd.right);
          continue;
        }
        for (uint32_t i = 0; i < nd.count; i++)
          if (crosses(m_tris[m_order[nd.start + i]]))
            crossings++;
      }
    }
    if (crossings % 2 == 1)
      inside++;
  }
  return inside >= 2;
}

bool Mesh::Overlaps(const glm::dmat4& xfA, const Mesh& other,
                    const glm::dmat4& xfB) const {
  return Classify(xfA, other, xfB) == Contact::Overlapping;
}

Mesh::Contact Mesh::Classify(const glm::dmat4& xfA, const Mesh& other,
                             const glm::dmat4& xfB) const {
  if (m_tris.empty() || other.m_tris.empty())
    return Contact::Clear;
  const glm::dmat4 bToA = glm::inverse(xfA) * xfB;
  Meeting meet;
  // The float noise of a tessellation at this size: its vertices are
  // single precision.
  const double scale =
      std::max({glm::length(m_min), glm::length(m_max),
                glm::length(other.m_min), glm::length(other.m_max), 1.0});
  meet.tolerance = 1e-6 * scale;
  Descend(0, other, 0, bToA, meet);
  if (meet.deep)
    return Contact::Overlapping;
  if (meet.shallowSeen > 0) {
    // Every pair that meets does so on a surface. That is what two faces
    // seated on each other look like -- and also what two solids sunk into
    // each other look like when their sides are FLUSH (equal blocks
    // overlapping end to end: each meeting pair is coplanar or meets on an
    // edge), since no triangle then pierces another. The difference is the
    // volume, so ask it: a little inside each triangle's own solid, at its
    // centroid, is that point inside the other solid? On a seat it lies
    // clear of the other; on an overlap it lies inside. A micron, the
    // exact contact's fuzz, or the noise's hundredfold on a big part.
    const glm::dmat4 aToB = glm::inverse(bToA);
    const double depth = std::max(1e-3, 100.0 * meet.tolerance);
    // Inward: the side of the triangle its own solid is on, asked of the
    // solid rather than of the winding, which a tessellation does not
    // promise.
    const auto probe = [depth](const Mesh& own, const Tri& t,
                               const Mesh& against,
                               const glm::dmat4& ownToAgainst) {
      const glm::dvec3 c = (t.a + t.b + t.c) / 3.0;
      glm::dvec3 n = glm::cross(t.b - t.a, t.c - t.a);
      const double len = glm::length(n);
      if (len < 1e-18)
        return false;
      n /= len;
      for (const double sgn : {1.0, -1.0}) {
        const glm::dvec3 p = c + n * (sgn * depth);
        if (!own.Contains(p))
          continue;
        return against.Contains(glm::dvec3(ownToAgainst * glm::dvec4(p, 1.0)));
      }
      return false;
    };
    // Spread over the pairs found: a seat's contact can be thousands of
    // coplanar pairs, and a few dozen spread across it decide it.
    constexpr size_t kProbes = 24;
    const size_t n = meet.shallow.size();
    const size_t step = std::max<size_t>(1, n / kProbes);
    for (size_t k = 0; k < n; k += step) {
      const auto [ia, ib] = meet.shallow[k];
      if (probe(*this, m_tris[ia], other, aToB) ||
          probe(other, other.m_tris[ib], *this, bToA))
        return Contact::Overlapping;
    }
    return Contact::Touching;
  }
  return InsideAt(bToA, other) ? Contact::Overlapping : Contact::Clear;
}

bool Mesh::OneInsideOther(const glm::dmat4& xfA, const Mesh& other,
                          const glm::dmat4& xfB) const {
  if (m_tris.empty() || other.m_tris.empty())
    return false;
  return InsideAt(glm::inverse(xfA) * xfB, other);
}

bool Mesh::InsideAt(const glm::dmat4& bToA, const Mesh& other) const {
  // No triangle crosses. One may still be wholly INSIDE the other — a bolt
  // buried in a block — which a surface test alone calls clear.
  //
  // Gated on the boxes nesting, and that gate is what keeps this module
  // fast: a containment test is a ray parity count over every triangle, and
  // running one on each side of every CLEAR pair (the common case in any
  // sweep) would cost more than the tree just saved. Containment implies box
  // containment, so the gate can only skip pairs that are genuinely clear.
  glm::dvec3 bLo, bHi;
  TransformBox(bToA, other.m_min, other.m_max, bLo, bHi);
  const auto boxInside =
      [](const glm::dvec3& innerLo, const glm::dvec3& innerHi,
         const glm::dvec3& outerLo, const glm::dvec3& outerHi) {
        return innerLo.x >= outerLo.x && innerHi.x <= outerHi.x &&
               innerLo.y >= outerLo.y && innerHi.y <= outerHi.y &&
               innerLo.z >= outerLo.z && innerHi.z <= outerHi.z;
      };
  // A POINT OF THE MESH, not the centre of its box.
  //
  // No triangle crosses, so the other shape is wholly inside this one or
  // wholly outside it, and ONE point of it decides which. That point has to
  // belong to the shape: a bounding box's centre does not, and for anything
  // that WRAPS something else it lands in the void the wrap makes. A cam
  // bearing cap straddling its shaft is the case that found this — its box
  // nests inside the camshaft's, its box centre sits 7 mm off the shaft axis
  // and therefore inside a 13 mm shaft, and the cap was reported as buried in
  // a camshaft it merely sits over. Exact booleans called the same pose
  // clear (docs/inspect/README.md#mesh-mode).
  const auto pointOf = [](const Mesh& m, const glm::dmat4& into) {
    const Tri& t = m.m_tris.front();
    const glm::dvec3 c = (t.a + t.b + t.c) / 3.0;
    return glm::dvec3(into * glm::dvec4(c, 1.0));
  };
  if (boxInside(bLo, bHi, m_min, m_max))
    return Contains(pointOf(other, bToA));
  const glm::dmat4 aToB = glm::inverse(bToA);
  glm::dvec3 aLo, aHi;
  TransformBox(aToB, m_min, m_max, aLo, aHi);
  if (boxInside(aLo, aHi, other.m_min, other.m_max))
    return other.Contains(pointOf(*this, aToB));
  return false;
}

Result Overlap(const CADShape& a, const glm::dmat4& xfA, const CADShape& b,
               const glm::dmat4& xfB) {
  const auto ma = CachedMesh(a);
  const auto mb = CachedMesh(b);
  Result out;
  out.deflection = std::max(ma->Deflection(), mb->Deflection());
  const Mesh::Contact c = ma->Classify(xfA, *mb, xfB);
  out.intersects = c == Mesh::Contact::Overlapping;
  out.touching = c == Mesh::Contact::Touching;
  return out;
}

namespace {

// A mesh body's collision mesh, by the triangles it was built from: kept
// while they live (the weak handle says so; the address alone could be a
// later mesh's), dropped once they are gone.
struct TriEntry {
  std::weak_ptr<const mesh::TriMesh> source;
  std::shared_ptr<const Mesh> mesh;
};
std::mutex& g_triMutex = *new std::mutex;
std::map<const mesh::TriMesh*, TriEntry>& g_triCache =
    *new std::map<const mesh::TriMesh*, TriEntry>;
size_t g_triPruneAt = 64;

} // namespace

std::shared_ptr<const Mesh> MeshOf(const Side& side) {
  if (side.mesh) {
    const mesh::TriMesh* key = side.mesh.get();
    {
      std::lock_guard<std::mutex> lock(g_triMutex);
      const auto it = g_triCache.find(key);
      if (it != g_triCache.end() && it->second.source.lock() == side.mesh)
        return it->second.mesh;
    }
    // Pure data: built outside the lock, so two workers may both build one
    // the first time, and the second keeps the first's.
    auto built = Mesh::FromTriangles(*side.mesh);
    std::lock_guard<std::mutex> lock(g_triMutex);
    if (g_triCache.size() >= g_triPruneAt) {
      for (auto it = g_triCache.begin(); it != g_triCache.end();)
        it = it->second.source.expired() ? g_triCache.erase(it) : std::next(it);
      g_triPruneAt = std::max<size_t>(64, 2 * g_triCache.size());
    }
    TriEntry& e = g_triCache[key];
    if (e.source.lock() != side.mesh)
      e = TriEntry{side.mesh, std::move(built)};
    return e.mesh;
  }
  if (side.shape == nullptr || !side.shape->IsValid())
    return nullptr;
  if (auto found = Find(*side.shape))
    return found;
  // Meshed on a copy (a stated deflection), as the cache's own would be at
  // 0.2% of the diagonal, and filed under the shape.
  glm::dvec3 lo, hi;
  side.shape->GetBoundingBox(lo, hi);
  const double deflection = std::max(glm::length(hi - lo) * 0.002, 1e-6);
  auto built = Mesh::Build(*side.shape, deflection);
  Adopt(*side.shape, built);
  if (auto found = Find(*side.shape))
    return found;
  return built;
}

Result Overlap(const Side& a, const glm::dmat4& xfA, const Side& b,
               const glm::dmat4& xfB) {
  Result out;
  const auto ma = MeshOf(a);
  const auto mb = MeshOf(b);
  if (!ma || !mb)
    return out;
  out.deflection = std::max(ma->Deflection(), mb->Deflection());
  const Mesh::Contact c = ma->Classify(xfA, *mb, xfB);
  out.intersects = c == Mesh::Contact::Overlapping;
  out.touching = c == Mesh::Contact::Touching;
  return out;
}

Gap Nearest(const CADShape& a, const glm::dmat4& xfA, const CADShape& b,
            const glm::dmat4& xfB, double slackDeflections) {
  Gap out;
  const auto ma = CachedMesh(a);
  const auto mb = CachedMesh(b);
  if (!ma || !mb || ma->Empty() || mb->Empty())
    return out;
  out.deflection = std::max(ma->Deflection(), mb->Deflection());
  out.tolerance = ma->Deflection() + mb->Deflection();
  const Mesh::Near nearest =
      ma->Nearest(xfA, *mb, xfB, slackDeflections * out.deflection);
  out.known = true;
  out.distance = nearest.distance;
  out.pairs = nearest.pairs;
  return out;
}

Gap Distance(const CADShape& a, const glm::dmat4& xfA, const CADShape& b,
             const glm::dmat4& xfB, double below, Mesh::TriSeed* seed) {
  Gap out;
  const auto ma = CachedMesh(a);
  const auto mb = CachedMesh(b);
  if (!ma || !mb || ma->Empty() || mb->Empty())
    return out;
  out.deflection = std::max(ma->Deflection(), mb->Deflection());
  out.tolerance = ma->Deflection() + mb->Deflection();
  out.known = true;
  out.distance = ma->Closest(xfA, *mb, xfB, below, seed).distance;
  return out;
}

Gap MeshBodyDistance(const Side& a, const glm::dmat4& xfA, const Side& b,
                     const glm::dmat4& xfB) {
  struct Tree {
    std::shared_ptr<const mesh::Bvh> bvh;
    std::shared_ptr<const Mesh> brep; // the B-Rep's, for its parity
    double deflection = 0.0;
  };
  const auto treeOf = [](const Side& s) {
    Tree t;
    if (s.mesh) {
      if (!s.mesh->triangles.empty())
        t.bvh = mesh::Bvh::For(s.mesh);
    } else if (s.shape != nullptr && s.shape->IsValid()) {
      t.brep = CachedMesh(*s.shape);
      if (t.brep && !t.brep->Empty()) {
        t.bvh = t.brep->Tree();
        t.deflection = t.brep->Deflection();
      }
    }
    return t;
  };
  Gap out;
  const Tree ta = treeOf(a), tb = treeOf(b);
  if (!ta.bvh || !tb.bvh || ta.bvh->Empty() || tb.bvh->Empty())
    return out;
  out.known = true;
  out.deflection = std::max(ta.deflection, tb.deflection);
  out.tolerance = ta.deflection + tb.deflection;
  const glm::dmat4 bToA = glm::inverse(xfA) * xfB;
  out.distance = ta.bvh->Distance(*tb.bvh, bToA).distance;
  if (out.distance <= 0.0)
    return out;
  // Apart: one may still hold the other whole, with no triangles meeting.
  const auto inside = [](const Tree& t, const glm::dvec3& p) {
    return t.brep ? t.brep->Contains(p) : t.bvh->Winding(p) > 0.5;
  };
  const glm::dvec3 pb(bToA * glm::dvec4(tb.bvh->Mesh().positions.front(), 1.0));
  const glm::dvec3 pa(glm::inverse(bToA) *
                      glm::dvec4(ta.bvh->Mesh().positions.front(), 1.0));
  if (inside(ta, pb) || inside(tb, pa))
    out.distance = 0.0;
  return out;
}

Reach Within(const CADShape& a, const glm::dmat4& xfA, const CADShape& b,
             const glm::dmat4& xfB, double margin) {
  Reach out;
  const auto ma = CachedMesh(a);
  const auto mb = CachedMesh(b);
  if (!ma || !mb || ma->Empty() || mb->Empty())
    return out;
  out.known = true;
  out.deflection = std::max(ma->Deflection(), mb->Deflection());
  out.tolerance = ma->Deflection() + mb->Deflection();
  out.within = ma->AnyWithin(xfA, *mb, xfB, out.tolerance + margin).has_value();
  return out;
}

bool WithinTolerance(const CADShape& a, const glm::dmat4& xfA,
                     const CADShape& b, const glm::dmat4& xfB, double margin) {
  const auto ma = CachedMesh(a);
  const auto mb = CachedMesh(b);
  if (!ma || !mb || ma->Empty() || mb->Empty())
    return true;
  const double cutoff = ma->Deflection() + mb->Deflection() + margin;
  return ma->AnyWithin(xfA, *mb, xfB, cutoff).has_value();
}

void Warm(const CADShape& shape) { (void)CachedMesh(shape); }

void WarmAll(const std::vector<const CADShape*>& shapes,
             const std::function<bool()>& stop) {
  // Locked from the first lookup to the last store: a CachedMesh on another
  // thread waits, as it waits for one build, and cannot start a mesher on a
  // shape a worker here is meshing.
  std::lock_guard<std::mutex> lock(g_mutex);
  struct Item {
    const CADShape* shape = nullptr;
    uint64_t key = 0;
    std::shared_ptr<const Mesh> built;
    bool failed = false;
    bool skipped = false; // `stop` answered first
  };
  std::vector<Item> items;
  {
    std::unordered_map<uint64_t, bool> seen;
    for (const CADShape* s : shapes) {
      if (s == nullptr || !s->IsValid())
        continue;
      const uint64_t key = s->PlacementId();
      if (key == 0 || g_cache.contains(key) || !seen.emplace(key, true).second)
        continue;
      items.push_back({s, key, nullptr, false, false});
    }
  }
  if (items.empty())
    return;
  if (g_cache.size() + items.size() >= g_pruneAt)
    PruneUnheld();
  if (items.size() == 1) {
    if (!stop || !stop())
      g_cache[items[0].key] =
          Entry{items[0].shape->GetShape(), Mesh::Build(*items[0].shape)};
    return;
  }

  // Which shapes share topology: a mesher writes a triangulation onto each
  // face's TShape and a polygon onto each edge's, so two shapes holding one
  // of either belong to one worker. Union-find over the shapes, joined
  // through every face and edge TShape they hold (and the root's, which is
  // all two placements of one part need).
  std::vector<size_t> parent(items.size());
  for (size_t i = 0; i < parent.size(); i++)
    parent[i] = i;
  const auto find = [&](size_t i) {
    while (parent[i] != i)
      i = parent[i] = parent[parent[i]];
    return i;
  };
  {
    std::unordered_map<const void*, size_t> holder;
    const auto join = [&](const TopoDS_Shape& sub, size_t i) {
      const auto [it, fresh] = holder.emplace(sub.TShape().get(), i);
      if (fresh)
        return false;
      const size_t a = find(it->second), b = find(i);
      if (a != b)
        parent[std::max(a, b)] = std::min(a, b);
      return true;
    };
    for (size_t i = 0; i < items.size(); i++) {
      const TopoDS_Shape& s = items[i].shape->GetShape();
      if (join(s, i))
        continue; // the same TShape as an earlier one: everything shared
      for (const TopAbs_ShapeEnum kind : {TopAbs_FACE, TopAbs_EDGE})
        for (TopExp_Explorer ex(s, kind); ex.More(); ex.Next())
          join(ex.Current(), i);
    }
  }
  // The groups, each in the order its shapes were given.
  std::vector<std::vector<size_t>> groups;
  {
    std::unordered_map<size_t, size_t> groupOf;
    for (size_t i = 0; i < items.size(); i++) {
      const auto [it, fresh] = groupOf.emplace(find(i), groups.size());
      if (fresh)
        groups.emplace_back();
      groups[it->second].push_back(i);
    }
  }
  parallel::For(groups.size(), [&](size_t g) {
    for (const size_t i : groups[g]) {
      if (stop && stop()) {
        items[i].skipped = true;
        continue;
      }
      try {
        items[i].built = Mesh::Build(*items[i].shape);
      } catch (...) {
        items[i].failed = true; // built below, where it may throw
      }
    }
  });
  for (Item& it : items) {
    if (it.skipped)
      continue;
    if (it.failed)
      it.built = Mesh::Build(*it.shape);
    g_cache[it.key] = Entry{it.shape->GetShape(), it.built};
  }
}

void CopyUnmeshed(const std::vector<const CADShape*>& shapes,
                  ShapeCopies& out) {
  std::vector<std::pair<const CADShape*, CADShape*>> todo;
  for (const CADShape* s : shapes)
    if (s != nullptr && s->IsValid() && s->PlacementId() != 0 &&
        Find(*s) == nullptr)
      if (const auto [it, added] = out.of.try_emplace(s->PlacementId()); added)
        todo.push_back({s, &it->second}); // a map's nodes stay where they are
  parallel::For(todo.size(), [&](size_t i) {
    *todo[i].second = todo[i]
                          .first->DetachedUnlocated(/*withMesh=*/true)
                          .LocatedLike(*todo[i].first);
  });
}

void WarmOnCopies(const std::vector<const CADShape*>& shapes,
                  const ShapeCopies& copies) {
  static std::mutex& one = *new std::mutex;
  std::lock_guard<std::mutex> lock(one);
  std::vector<const CADShape*> cold;
  std::unordered_map<uint64_t, bool> seen;
  for (const CADShape* s : shapes)
    if (s != nullptr && s->IsValid() && s->PlacementId() != 0 &&
        seen.emplace(s->PlacementId(), true).second && Find(*s) == nullptr)
      cold.push_back(s);
  parallel::For(cold.size(), [&](size_t i) {
    const CADShape& s = *cold[i];
    const auto it = copies.of.find(s.PlacementId());
    Adopt(s, Mesh::Build(it != copies.of.end() && it->second.IsValid()
                             ? it->second
                             : s.DetachedUnlocated(true).LocatedLike(s)));
  });
}

void Forget(const CADShape& shape) {
  const uint64_t key = shape.PlacementId();
  if (key == 0)
    return;
  std::lock_guard<std::mutex> lock(g_mutex);
  g_cache.erase(key);
}

size_t CacheSize() {
  std::lock_guard<std::mutex> lock(g_mutex);
  return g_cache.size();
}

size_t ForgetUnheld(const CADShape::HeldCounts& alsoHeld) {
  std::lock_guard<std::mutex> lock(g_mutex);
  std::unordered_map<const void*, size_t> ours;
  for (const auto& [key, e] : g_cache)
    if (!e.source.TShape().IsNull())
      ours[e.source.TShape().get()]++;
  const size_t before = g_cache.size();
  for (auto it = g_cache.begin(); it != g_cache.end();) {
    const Handle(TopoDS_TShape) & t = it->second.source.TShape();
    const auto other = t.IsNull() ? alsoHeld.end() : alsoHeld.find(t.get());
    const size_t theirs = other == alsoHeld.end() ? 0 : other->second;
    if (t.IsNull() ||
        t->GetRefCount() <= static_cast<int>(ours[t.get()] + theirs))
      it = g_cache.erase(it);
    else
      ++it;
  }
  return before - g_cache.size();
}

CADShape::HeldCounts HeldShapes() {
  std::lock_guard<std::mutex> lock(g_mutex);
  CADShape::HeldCounts n;
  for (const auto& [key, e] : g_cache)
    if (!e.source.TShape().IsNull())
      n[e.source.TShape().get()]++;
  return n;
}

void ClearCache() {
  {
    std::lock_guard<std::mutex> lock(g_triMutex);
    g_triCache.clear();
  }
  std::lock_guard<std::mutex> lock(g_mutex);
  g_cache.clear();
  g_pruneAt = kPruneFloor;
}

} // namespace collide
