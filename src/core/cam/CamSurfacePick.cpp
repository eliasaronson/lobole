// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/cam/CamToolpath.h"

#include "core/cam/CamToolpathInternal.h"
#include "core/mesh/TriMesh.h"

#include <clipper2/clipper.h>

#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

// The surfacing PICK: a face of any orientation, as the XY region under it
// (docs/cam/operations.md#3-axis-surfacing).
//
// Its two siblings live in CamPicks.cpp, and this one cannot: that file is
// built whether or not CAM is enabled, because a job document has to load and
// a pick has to resolve in either build, and a silhouette is a polygon UNION
// -- which needs Clipper2, which is exactly what the CAM-less build does not
// have. So the split is a build-configuration fact rather than a taste, and
// the file says so out loud instead of the function hiding in the geometry
// helpers where nobody looking for a pick would find it.

namespace cam {

using namespace detail;

// --- the surfacing pick ---------------------------------------------------

namespace {

// Tessellate `shape` and union its triangles' XY shadows into one region.
//
// A projection, not a wire walk. A curved face's outer wire runs over the
// surface in 3D, and flattening it gives the boundary of a curved patch --
// which is not the area under it. FreeCAD reaches the same place by
// extruding the face and slicing the solid; projecting the triangles is the
// same answer with the mesh we already need for the drop cutter.
Clipper2Lib::Paths64 SilhouetteOf(const CADShape& shape, double deflection,
                                  double& minZ, double& maxZ, bool& any) {
  // Detached, like everywhere else that wants its own tolerance: the
  // triangulation rides on the shared TShape.
  const CADShape::Mesh mesh = shape.GenerateMeshDetached(deflection);
  Clipper2Lib::Paths64 tris;
  tris.reserve(mesh.indices.size() / 3);
  for (size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
    const glm::vec3& a = mesh.vertices[mesh.indices[t]].position;
    const glm::vec3& b = mesh.vertices[mesh.indices[t + 1]].position;
    const glm::vec3& c = mesh.vertices[mesh.indices[t + 2]].position;
    for (const glm::vec3& p : {a, b, c}) {
      minZ = any ? std::min(minZ, static_cast<double>(p.z)) : p.z;
      maxZ = any ? std::max(maxZ, static_cast<double>(p.z)) : p.z;
      any = true;
    }
    Clipper2Lib::Path64 tri{{static_cast<int64_t>(a.x * kScale),
                             static_cast<int64_t>(a.y * kScale)},
                            {static_cast<int64_t>(b.x * kScale),
                             static_cast<int64_t>(b.y * kScale)},
                            {static_cast<int64_t>(c.x * kScale),
                             static_cast<int64_t>(c.y * kScale)}};
    // A triangle seen edge-on projects to a sliver of no area. Dropping it
    // costs nothing -- its neighbours cover the same ground -- and keeping it
    // feeds Clipper a degenerate polygon.
    if (std::abs(Clipper2Lib::Area(tri)) < 1.0)
      continue;
    if (Clipper2Lib::Area(tri) < 0)
      std::reverse(tri.begin(), tri.end());
    tris.push_back(std::move(tri));
  }
  if (tris.empty())
    return {};
  return Clipper2Lib::Union(tris, Clipper2Lib::FillRule::NonZero);
}

// A mesh body's silhouette, from a coverage mask instead of a union.
//
// The union of every projected triangle is exact, and at a mesh body's size
// it is the whole cost of a surfacing op: 9.4 s for a 220k-triangle relief,
// run once to derive and once to generate. A mesh body's triangles are
// already facets, so exactness to the facet is nothing to keep: each cell a
// triangle covers is marked, the mask is widened by one cell so the region
// never falls short of the part, and each row's runs are one rectangle --
// a union of a few thousand rectangles. The region is then at most one cell
// (the box's diagonal / kMaskCellsAcross) larger than the part; it bounds
// where passes run, and their Z comes from the cutter-location surface, so a
// region a cell larger costs a pass a cell longer over the floor.
//
// Memoised by the mesh's hash: the same mesh is asked at derive and at
// generate, and a placed mesh is a new hash.
constexpr double kMaskCellsAcross = 2000.0;

struct MeshSilhouette {
  Clipper2Lib::Paths64 paths;
  double minZ = 0.0, maxZ = 0.0;
};

MeshSilhouette ComputeMeshSilhouette(const mesh::TriMesh& m) {
  MeshSilhouette out;
  glm::dvec3 lo, hi;
  m.Bounds(lo, hi);
  out.minZ = lo.z;
  out.maxZ = hi.z;
  const double diag = glm::length(glm::dvec2(hi - lo));
  if (m.triangles.empty() || diag <= 0.0)
    return out;
  const double res = diag / kMaskCellsAcross;
  // Two cells of border all round: one for the widening to grow into, and
  // one it never writes, so it needs no bounds check.
  const int nx = static_cast<int>(std::ceil((hi.x - lo.x) / res)) + 5;
  const int ny = static_cast<int>(std::ceil((hi.y - lo.y) / res)) + 5;
  const double x0 = lo.x - 2.0 * res, y0 = lo.y - 2.0 * res;
  std::vector<uint8_t> mask(static_cast<size_t>(nx) * static_cast<size_t>(ny),
                            0);
  const auto at = [&](int i, int j) -> uint8_t& {
    return mask[static_cast<size_t>(j) * static_cast<size_t>(nx) +
                static_cast<size_t>(i)];
  };
  for (const auto& t : m.triangles) {
    const glm::dvec2 a(m.positions[t[0]]), b(m.positions[t[1]]),
        c(m.positions[t[2]]);
    const double d = (b.y - c.y) * (a.x - c.x) + (c.x - b.x) * (a.y - c.y);
    if (std::abs(d) < 1e-12)
      continue; // edge-on: its neighbours cover the same ground
    const int i0 = static_cast<int>((std::min({a.x, b.x, c.x}) - x0) / res);
    const int i1 = static_cast<int>((std::max({a.x, b.x, c.x}) - x0) / res);
    const int j0 = static_cast<int>((std::min({a.y, b.y, c.y}) - y0) / res);
    const int j1 = static_cast<int>((std::max({a.y, b.y, c.y}) - y0) / res);
    // A triangle narrower than a cell marks the cell it is in: the centre
    // test below would find no centre inside it.
    at((i0 + i1) / 2, (j0 + j1) / 2) = 1;
    for (int j = j0; j <= j1; j++)
      for (int i = i0; i <= i1; i++) {
        const double x = x0 + (i + 0.5) * res, y = y0 + (j + 0.5) * res;
        const double l0 =
            ((b.y - c.y) * (x - c.x) + (c.x - b.x) * (y - c.y)) / d;
        const double l1 =
            ((c.y - a.y) * (x - c.x) + (a.x - c.x) * (y - c.y)) / d;
        if (l0 >= 0.0 && l1 >= 0.0 && l0 + l1 <= 1.0)
          at(i, j) = 1;
      }
  }
  // Widen by one cell (8-connected): a cell partly under the part whose
  // centre was outside every triangle is covered now.
  std::vector<uint8_t> wide(mask.size(), 0);
  for (int j = 1; j + 1 < ny; j++)
    for (int i = 1; i + 1 < nx; i++) {
      uint8_t v = 0;
      for (int dj = -1; dj <= 1 && v == 0; dj++)
        for (int di = -1; di <= 1 && v == 0; di++)
          v = at(i + di, j + dj);
      wide[static_cast<size_t>(j) * static_cast<size_t>(nx) +
           static_cast<size_t>(i)] = v;
    }
  Clipper2Lib::Paths64 rects;
  const auto X = [&](int i) {
    return static_cast<int64_t>((x0 + i * res) * kScale);
  };
  const auto Y = [&](int j) {
    return static_cast<int64_t>((y0 + j * res) * kScale);
  };
  for (int j = 0; j < ny; j++) {
    const uint8_t* row =
        &wide[static_cast<size_t>(j) * static_cast<size_t>(nx)];
    for (int i = 0; i < nx;) {
      if (row[i] == 0) {
        i++;
        continue;
      }
      int e = i;
      while (e < nx && row[e] != 0)
        e++;
      rects.push_back(
          {{X(i), Y(j)}, {X(e), Y(j)}, {X(e), Y(j + 1)}, {X(i), Y(j + 1)}});
      i = e;
    }
  }
  if (rects.empty())
    return out;
  out.paths = Clipper2Lib::Union(rects, Clipper2Lib::FillRule::NonZero);
  return out;
}

Clipper2Lib::Paths64 SilhouetteOf(const mesh::TriMesh& m, double& minZ,
                                  double& maxZ, bool& any) {
  static std::mutex memoMutex;
  static std::vector<std::pair<uint64_t, std::shared_ptr<const MeshSilhouette>>>
      memo; // the few most recent meshes, newest last
  const uint64_t key = m.Hash();
  std::shared_ptr<const MeshSilhouette> got;
  {
    std::lock_guard<std::mutex> lock(memoMutex);
    for (const auto& [k, v] : memo)
      if (k == key)
        got = v;
  }
  if (!got) {
    got = std::make_shared<const MeshSilhouette>(ComputeMeshSilhouette(m));
    std::lock_guard<std::mutex> lock(memoMutex);
    memo.emplace_back(key, got);
    if (memo.size() > 4)
      memo.erase(memo.begin());
  }
  if (got->paths.empty())
    return {};
  minZ = any ? std::min(minZ, got->minZ) : got->minZ;
  maxZ = any ? std::max(maxZ, got->maxZ) : got->maxZ;
  any = true;
  return got->paths;
}

SurfaceRegion RegionFromPaths(const Clipper2Lib::Paths64& paths, double minZ,
                              double maxZ) {
  SurfaceRegion out;
  for (const Clipper2Lib::Path64& p : paths) {
    if (p.size() < 3)
      continue;
    Loop l;
    l.pts = FromClipper(p);
    // Clipper winds an outer boundary positive and a hole negative, which is
    // the same convention `Loop::hole` carries.
    l.hole = Clipper2Lib::Area(p) < 0;
    out.loops.push_back(std::move(l));
  }
  if (out.loops.empty()) {
    out.why = "that face has no area seen from above — it is edge-on to the "
              "spindle, so there is nothing under it to finish";
    return out;
  }
  std::stable_partition(out.loops.begin(), out.loops.end(),
                        [](const Loop& l) { return !l.hole; });
  out.minZ = minZ;
  out.maxZ = maxZ;
  out.ok = true;
  return out;
}

} // namespace

SurfaceRegion PickedSurfaceRegion(const std::vector<Body>& bodies,
                                  const ElementRef& ref, double deflection,
                                  uint64_t jobPartId) {
  SurfaceRegion out;
  if (!ref.IsSet()) {
    out.why = "nothing picked";
    return out;
  }
  for (const Body& body : bodies) {
    if (body.createdBy != ref.featureId || !body.shape.IsValid())
      continue;
    if (jobPartId != 0 && body.jobPartId != 0 && body.jobPartId != jobPartId)
      continue;
    const std::optional<int> idx = body.elementMap.Resolve(ref.name);
    if (!idx) {
      out.why = "that face is gone from the model";
      return out;
    }
    int i = 0;
    for (TopExp_Explorer ex(body.shape.GetShape(), TopAbs_FACE); ex.More();
         ex.Next(), i++) {
      if (i != *idx)
        continue;
      double minZ = 0.0, maxZ = 0.0;
      bool any = false;
      // NO planarity test, and that is the point: this is the one pick that
      // takes a curved or tilted face, which the other two refuse by design.
      const Clipper2Lib::Paths64 paths =
          SilhouetteOf(CADShape(ex.Current()), deflection, minZ, maxZ, any);
      if (!any) {
        out.why = "that face could not be tessellated";
        return out;
      }
      return RegionFromPaths(paths, minZ, maxZ);
    }
    out.why = "that face is gone from the model";
    return out;
  }
  out.why = "nothing in this job has that feature";
  return out;
}

SurfaceRegion WholePartSilhouette(const std::vector<Body>& bodies,
                                  double deflection) {
  SurfaceRegion out;
  Clipper2Lib::Paths64 all;
  double minZ = 0.0, maxZ = 0.0;
  bool any = false;
  for (const Body& body : bodies) {
    if (!body.IsMesh() && !body.shape.IsValid())
      continue;
    const Clipper2Lib::Paths64 one =
        body.IsMesh() ? SilhouetteOf(*body.mesh, minZ, maxZ, any)
                      : SilhouetteOf(body.shape, deflection, minZ, maxZ, any);
    all.insert(all.end(), one.begin(), one.end());
  }
  if (!any) {
    out.why = "there is nothing in this job to finish";
    return out;
  }
  return RegionFromPaths(
      Clipper2Lib::Union(all, Clipper2Lib::FillRule::NonZero), minZ, maxZ);
}

} // namespace cam
