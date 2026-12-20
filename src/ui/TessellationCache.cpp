// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/AssemblyActions.h"

#include "core/cam/CamToolpath.h" // StockBounds (the placement snap)
#include "imgui.h" // KeyCtrl: the placement drag snaps unless Ctrl says free
#include "ui/CamPanel.h" // ActiveCamSetup, RefreshCamToolpaths (the placement gizmo)
#include "ui/CamTool.h" // RunCamVerification
#include "ui/DocumentSlots.h"
#include "ui/JobActions.h" // JobPlacedBodies
#include "ui/ProjectActions.h"
#include "ui/SelectionPipeline.h"
#include "ui/ViewActions.h"

#include "ui/FeatureEditor.h" // PickSlot, kMateSessionSlot (U7c mate slots)

#include "cad/CADKernel.h" // CADKernel::ImportedModel (import)
#include "cad/CADMaterials.h"
#include "cad/CADMeshConverter.h"
#include "cad/FaceSelector.h"
#include "common/Logger.h"
#include "core/AssemblySolve.h"
#include "core/Command.h"
#include "core/Feature.h"
#include "core/MassProps.h"
#include "core/Measure.h"
#include "core/drawing/DrawingCallout.h"
#include "core/drawing/DrawingDimension.h"
#include "core/drawing/DrawingExport.h"
#include "core/drawing/DrawingProjection.h"
#include "core/drawing/DrawingRender.h"
#include "core/features/BooleanFeature.h"
#include "core/features/DatumAxisFeature.h"
#include "core/features/DatumPlaneFeature.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/FastenerFeature.h"
#include "core/features/FilletFeature.h"
#include "core/features/HoleFeature.h"
#include "core/io/Autosaver.h"
#include "core/io/GitVault.h"
#include "core/io/ImportAssembly.h"
#include "core/io/Serialization.h"
#include "core/parts/AxisStack.h"
#include "core/parts/FastenerProfile.h"
#include "core/parts/FastenerTable.h"
#include "render/Camera.h"
#include "render/FieldRenderer.h"
#include "render/IBLTextures.h"
#include "render/MeshRenderer.h"
#include "render/OutlineRenderer.h"
#include "render/RayTracingRenderer.h"
#include "render/SketchRenderer.h"
#include "render/VulkanCommon.h"
#include "ui/DragMath.h"

#include "core/features/PatternFeature.h"
#include "core/features/RevolveFeature.h"
#include "core/features/SketchFeature.h"
#include "core/sketch/SketchProfile.h"
#include "ui/PreviewFeature.h"
#include "ui/SketchInteraction.h" // SketchUVToScreen
#include <nlohmann/json.hpp>

#include <glm/gtc/matrix_transform.hpp> // glm::translate
#include <glm/gtc/quaternion.hpp>       // glm::mat4_cast

#include "core/io/MeshImportCost.h" // kMeshBodyBudgetBytes
#include "core/mesh/MeshBvh.h"
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/DisplayPose.h"
#include <algorithm>
#include <cfloat>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <set>
#include <unordered_map>
#include <unordered_set>

#include <Standard_Failure.hxx> // ...and what it converts faults into

#include "core/Parallel.h"
#include <BRepBuilderAPI_Copy.hxx> // the job meshes a copy of its shape
// What a shape's triangulation weighs (ShapeTriangulationBytes)
#include <BRep_Tool.hxx>
#include <Poly_PolygonOnTriangulation.hxx>
#include <Poly_Triangulation.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>

#include <atomic>
#include <condition_variable>
#include <mutex>
#include <thread>

// One tessellation per SHAPE, and the threads that build them ahead of the
// sync that consumes them.
//
// A part drawn on its own tab and again in an assembly used to be meshed and
// uploaded twice, and a Derived copy of it a third time; keying on the
// shared TShape made switching to a 197-body part cost 2.2 s once instead of
// every time. The prewarm groups work BY TSHAPE so two threads can never
// mesh shapes that share one.
// Split out of AssemblyActions.cpp (docs/architecture.md#the-ui-actions-layer).
// AssemblyActions.h still declares everything it declared.

namespace ui {

// `SharedBody` — one part body tessellated once and shared by every
// occurrence of the part — now lives in AppActionsInternal.h, because it
// outlives this function: AppState::partRenderCache keeps it across resyncs.

namespace {

// One body's tessellation, computed on a worker thread. Pure CPU: no OCC
// document mutation beyond the shape's own triangulation, no AppState, no
// Vulkan.
// Dropping a part's cache entry drops this layer's references to the
// tessellations it drew with. The SHAPE cache owns those (and the renderer
// assets with them), so nothing is released here: another tab, or another
// part deriving the same geometry, may still be drawing them.
} // namespace

void EvictPartRenderCache(AppState& state, uint64_t partSlotId) {
  if (!state.partRenderCache)
    return;
  // every configuration of it
  std::erase_if(state.partRenderCache->parts,
                [&](const auto& kv) { return kv.first.part == partSlotId; });
}

void ReleasePartRenderCache(AppState& state) {
  // A job in flight names parts by slot id, and the ids are about to be
  // reused.
  CancelTessellationJobs(state);
  if (state.partRenderCache) {
    state.partRenderCache->parts.clear();
  }
  ReleaseTessellationCache(state);
}

// --- the per-BODY tessellation cache (AppActionsInternal.h) ---------------

namespace {

void ReleaseTessellation(AppState& state, const BodyTessellation& entry) {
  if (state.meshRenderer && entry.meshAsset != 0)
    state.meshRenderer->ReleaseAsset(entry.meshAsset);
  if (state.outlineRenderer && entry.outlineAsset != 0)
    state.outlineRenderer->ReleaseAsset(entry.outlineAsset);
}

// The hover pick's tree over a B-Rep tessellation
// (docs/rendering/README.md#picking). A pick tests every mesh whose box the
// ray crosses, and on an assembly a frame's or a panel's box covers most of
// the view: brute force over each was the car's 20 ms a frame with the
// cursor moving. Past this many triangles (a brute-force pick of 16 us,
// FaceSelector::kBruteForcePickNsPerTriangle) the pick walks a tree,
// shared by every placement of the body; below it the loop is as cheap.
constexpr size_t kBrepPickTreeTriangles = 1024;
std::shared_ptr<const mesh::Bvh>
BrepPickTree(const std::vector<Vertex3D>& vertices,
             const std::vector<uint32_t>& indices) {
  if (indices.size() / 3 < kBrepPickTreeTriangles)
    return nullptr;
  auto tri = std::make_shared<mesh::TriMesh>();
  tri->positions.reserve(vertices.size());
  for (const Vertex3D& v : vertices)
    tri->positions.push_back(glm::dvec3(v.position));
  tri->triangles.resize(indices.size() / 3);
  for (size_t t = 0; t < tri->triangles.size(); t++)
    tri->triangles[t] = {indices[3 * t], indices[3 * t + 1],
                         indices[3 * t + 2]};
  return std::make_shared<const mesh::Bvh>(std::move(tri));
}
} // namespace

std::shared_ptr<BodyTessellation> TessellationFor(AppState& state,
                                                  const CADShape& shape) {
  return LookupOrBuildTessellation(state, shape, nullptr);
}

static_assert(interchange::kMeshBodyBudgetBytes ==
                  kTessellationCacheBudgetBytes,
              "the mesh body limit is solved from this budget");

namespace {

// A mesh body's own triangles, in its own order, with smooth normals split
// where neighbouring triangles turn by more than the outline's crease angle
// (60°, render/OutlineEdges.h's featureCos): the facets of a scan shade
// smooth, and a fold stays a fold.
//
// The corners round a vertex are grouped across the edges that do NOT turn
// that far (a union of the corners either side of each smooth edge), and
// each group is one vertex with one normal. So two triangles meeting on a
// smooth edge share both its vertices: the outline, which finds edges by
// vertex index, sees no seam there. Grouping by a normal computed per
// corner instead left every edge whose two sides averaged slightly
// different neighbourhoods looking like a boundary, and a scan drew as
// though covered in hairs.
void MeshBodyVertices(const mesh::TriMesh& m, std::vector<Vertex3D>& vertices,
                      std::vector<uint32_t>& indices) {
  constexpr double kCreaseCos = 0.5;
  const size_t nt = m.triangles.size();
  std::vector<glm::dvec3> areaN(nt), unitN(nt);
  for (uint32_t t = 0; t < nt; t++) {
    areaN[t] = m.AreaNormal(t);
    const double l = glm::length(areaN[t]);
    unitN[t] = l > 0.0 ? areaN[t] / l : glm::dvec3(0.0);
  }
  // Union-find over corners (3 t + c).
  std::vector<uint32_t> parent(nt * 3);
  for (uint32_t i = 0; i < parent.size(); i++)
    parent[i] = i;
  const auto find = [&](uint32_t x) {
    while (parent[x] != x)
      x = parent[x] = parent[parent[x]];
    return x;
  };
  const auto unite = [&](uint32_t a, uint32_t b) {
    a = find(a);
    b = find(b);
    if (a != b)
      parent[std::max(a, b)] = std::min(a, b);
  };
  const auto cornerOf = [&](uint32_t t, uint32_t v) -> int {
    for (int c = 0; c < 3; c++)
      if (m.triangles[t][c] == v)
        return c;
    return -1;
  };
  const bool adjacency = m.neighbour.size() == nt;
  for (uint32_t t = 0; adjacency && t < nt; t++)
    for (int e = 0; e < 3; e++) {
      const uint32_t u = m.neighbour[t][e];
      if (u == mesh::kNone || u < t)
        continue;
      if (glm::dot(unitN[t], unitN[u]) < kCreaseCos)
        continue; // a crease: the corners either side stay apart
      for (int k = 0; k < 2; k++) {
        const uint32_t v = m.triangles[t][(e + k) % 3];
        const int cu = cornerOf(u, v);
        if (cu >= 0)
          unite(t * 3 + uint32_t((e + k) % 3), u * 3 + uint32_t(cu));
      }
    }
  // Each group's normal, and one vertex for it.
  std::vector<glm::dvec3> groupN(nt * 3, glm::dvec3(0.0));
  for (uint32_t i = 0; i < nt * 3; i++)
    groupN[find(i)] += areaN[i / 3];
  std::vector<uint32_t> vertexOf(nt * 3, mesh::kNone);
  vertices.clear();
  indices.clear();
  vertices.reserve(m.positions.size() + m.positions.size() / 8);
  indices.reserve(nt * 3);
  for (uint32_t i = 0; i < nt * 3; i++) {
    const uint32_t g = find(i);
    if (vertexOf[g] == mesh::kNone) {
      const double l = glm::length(groupN[g]);
      const glm::dvec3 n = l > 0.0 ? groupN[g] / l : unitN[i / 3];
      vertexOf[g] = uint32_t(vertices.size());
      vertices.push_back(
          {glm::vec3(m.positions[m.triangles[i / 3][i % 3]]), glm::vec3(n)});
    }
    indices.push_back(vertexOf[g]);
  }
}

} // namespace

namespace {
template <class T> size_t VecBytes(const std::vector<T>& v) {
  return v.capacity() * sizeof(T);
}
template <class T>
size_t PolylineBytes(const std::vector<std::vector<T>>& lines) {
  size_t n = VecBytes(lines);
  for (const auto& l : lines)
    n += VecBytes(l);
  return n;
}

} // namespace

size_t ShapeTriangulationBytes(const CADShape& shape) {
  if (!shape.IsValid())
    return 0;
  size_t n = 0;
  TopTools_IndexedMapOfShape faces;
  TopExp::MapShapes(shape.GetShape(), TopAbs_FACE, faces);
  for (int i = 1; i <= faces.Extent(); ++i) {
    TopLoc_Location loc;
    const Handle(Poly_Triangulation) & t =
        BRep_Tool::Triangulation(TopoDS::Face(faces(i)), loc);
    if (t.IsNull())
      continue;
    const size_t point = t->IsDoublePrecision() ? sizeof(gp_Pnt) : 12;
    const size_t uv = t->IsDoublePrecision() ? sizeof(gp_Pnt2d) : 8;
    n += sizeof(Poly_Triangulation) + size_t(t->NbNodes()) * point +
         size_t(t->NbTriangles()) * sizeof(Poly_Triangle);
    if (t->HasUVNodes())
      n += size_t(t->NbNodes()) * uv;
    if (t->HasNormals())
      n += size_t(t->NbNodes()) * 12; // gp_Vec3f
  }
  // The edges' polygons on those triangulations: a node index and a
  // parameter per point.
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(shape.GetShape(), TopAbs_EDGE, edges);
  for (int i = 1; i <= edges.Extent(); ++i) {
    Handle(Poly_PolygonOnTriangulation) poly;
    Handle(Poly_Triangulation) tri;
    TopLoc_Location loc;
    for (int k = 1;; ++k) {
      BRep_Tool::PolygonOnTriangulation(TopoDS::Edge(edges(i)), poly, tri, loc,
                                        k);
      if (poly.IsNull())
        break;
      n += sizeof(Poly_PolygonOnTriangulation) +
           size_t(poly->NbNodes()) * (sizeof(int) + sizeof(double));
    }
  }
  return n;
}

// What the entry keeps on the host by itself. Its renderer assets are the
// renderers' to size (TessellationBytes).
size_t TessellationHostBytes(const BodyTessellation& entry) {
  size_t host = sizeof(BodyTessellation) + VecBytes(entry.vertices) +
                VecBytes(entry.indices) + VecBytes(entry.triangleFaces) +
                PolylineBytes(entry.edges) + entry.shapeBytes;
  if (entry.bvh)
    host += entry.bvh->HeapBytes(); // with the mesh it walks
  else if (entry.mesh)              // a mesh body's own triangles
    host += VecBytes(entry.mesh->positions) + VecBytes(entry.mesh->triangles) +
            VecBytes(entry.mesh->neighbour) +
            VecBytes(entry.mesh->neighbourEdge);
  if (const PickGeometry* p = entry.pick.get()) {
    host += sizeof(PickGeometry) + VecBytes(p->positions) +
            VecBytes(p->indices) + VecBytes(p->triangleFaces) +
            PolylineBytes(p->edgePolylines) + VecBytes(p->faces);
    if (p->bvh && p->bvh != entry.bvh)
      host += p->bvh->HeapBytes();
  }
  if (const auto& a = entry.outlineAdjacency)
    host += outline::AdjacencyBytes(*a);
  return host;
}

// What keeping the entry keeps, for the budget: everything above, and its
// two renderer assets as the renderers hold them -- the device buffers as
// the pool sized them, and the outline asset's edge adjacency, which leaves
// the entry for the asset on first use. It once counted the device copy
// alone, then that and the host's: the outline's adjacency, the mesh
// renderer's own copy of every mesh (since dropped) and the shapes'
// triangulations were left out, a third of what the FS car's cache held
// (docs/rendering/README.md#the-tessellation-cache).
size_t TessellationBytes(const AppState& state, const BodyTessellation& entry) {
  size_t n = TessellationHostBytes(entry);
  if (state.meshRenderer && entry.meshAsset != 0)
    n += state.meshRenderer->AssetBytes(entry.meshAsset);
  if (state.outlineRenderer && entry.outlineAsset != 0)
    n += state.outlineRenderer->AssetBytes(entry.outlineAsset);
  return n;
}

namespace {
// Counts `entry` again into the cache's total, after anything it holds
// changed: an asset made, the adjacency spent.
void Recount(AppState& state, BodyTessellation& entry) {
  BodyTessellationCache& cache = *state.tessellationCache;
  const size_t now = TessellationBytes(state, entry);
  cache.bytes = cache.bytes - entry.bytes + now;
  entry.bytes = now;
}
} // namespace

std::shared_ptr<BodyTessellation> TessellationFor(AppState& state,
                                                  const Body& body) {
  if (!body.IsMesh())
    return TessellationFor(state, body.shape);
  if (!state.meshRenderer || body.mesh->triangles.empty())
    return nullptr;
  if (!state.tessellationCache)
    state.tessellationCache = std::make_shared<BodyTessellationCache>();
  BodyTessellationCache& cache = *state.tessellationCache;
  auto& bucket = cache.byShape[body.mesh.get()];
  for (const std::shared_ptr<BodyTessellation>& entry : bucket) {
    if (entry->mesh != body.mesh)
      continue;
    entry->lastSerial = cache.serial;
    if (entry->meshAsset == 0) {
      entry->meshAsset =
          state.meshRenderer->CreateAsset(entry->vertices, entry->indices);
      state.meshRenderer->RetainAsset(entry->meshAsset);
      Recount(state, *entry);
    }
    return entry;
  }
  auto entry = std::make_shared<BodyTessellation>();
  entry->mesh = body.mesh;
  entry->solid = body.mesh->Closed();
  MeshBodyVertices(*body.mesh, entry->vertices, entry->indices);
  // One face: the whole body picks and highlights as its one element.
  entry->triangleFaces.assign(body.mesh->triangles.size(), 0u);
  if (body.mesh->triangles.size() >= FaceSelector::kPickBvhTriangles)
    entry->bvh = mesh::Bvh::For(body.mesh);
  entry->pick = FaceSelector::BuildPickGeometry(entry->vertices, entry->indices,
                                                entry->triangleFaces, {},
                                                entry->solid, entry->bvh);
  entry->meshAsset =
      state.meshRenderer->CreateAsset(entry->vertices, entry->indices);
  state.meshRenderer->RetainAsset(entry->meshAsset);
  Recount(state, *entry);
  entry->lastSerial = cache.serial;
  bucket.push_back(entry);
  return entry;
}

uint32_t OutlineAssetFor(AppState& state, BodyTessellation& entry) {
  if (!state.outlineRenderer)
    return 0;
  if (entry.outlineAsset != 0)
    return entry.outlineAsset;
  if (entry.outlineAdjacency) {
    entry.outlineAsset = state.outlineRenderer->CreateAsset(
        entry.vertices, entry.indices, std::move(*entry.outlineAdjacency));
    entry.outlineAdjacency.reset();
  } else {
    entry.outlineAsset =
        state.outlineRenderer->CreateAsset(entry.vertices, entry.indices);
  }
  state.outlineRenderer->RetainAsset(entry.outlineAsset);
  if (state.tessellationCache) // the outline's buffers and adjacency
    Recount(state, entry);
  return entry.outlineAsset;
}

// kTessellationCacheBudgetBytes, or LOBOLE_TEST_TESSELLATION_CACHE_BYTES
// for a test that needs the trim to act on a few small bodies.
static size_t TessellationCacheBudget() {
  static const size_t budget = [] {
    if (const char* v = std::getenv("LOBOLE_TEST_TESSELLATION_CACHE_BYTES"))
      return static_cast<size_t>(std::strtoull(v, nullptr, 10));
    return kTessellationCacheBudgetBytes;
  }();
  return budget;
}

void TrimTessellationCache(AppState& state) {
  if (!state.tessellationCache)
    return;
  BodyTessellationCache& cache = *state.tessellationCache;
  cache.serial++;
  const size_t budget = TessellationCacheBudget();
  if (cache.bytes <= budget)
    return;
  // Oldest first, and never what this sync drew (serial - 1 after the ++),
  // nor an entry anything else still holds: a part render cache entry draws
  // its bodies on a hit without looking them up here, so their lastSerial
  // says nothing about whether they are on screen. Dropping the cache's
  // hold on those freed buffers still drawn -- the instance teardown at the
  // head of the next sync took the last reference, and an unchanged
  // assembly's parts vanished. Held entries stay, counted: the bytes are
  // what is resident, and they age out here once their holder lets go.
  struct Aged {
    const void* key;
    size_t index;
    uint64_t serial;
    size_t bytes;
  };
  std::vector<Aged> aged;
  for (const auto& [key, bucket] : cache.byShape)
    for (size_t i = 0; i < bucket.size(); i++)
      if (bucket[i]->lastSerial + 1 < cache.serial &&
          bucket[i].use_count() == 1)
        aged.push_back({key, i, bucket[i]->lastSerial, bucket[i]->bytes});
  std::sort(aged.begin(), aged.end(),
            [](const Aged& a, const Aged& b) { return a.serial < b.serial; });
  std::map<const void*, std::vector<size_t>> drop;
  size_t dropped = 0, droppedBytes = 0;
  for (const Aged& a : aged) {
    if (cache.bytes <= budget)
      break;
    cache.bytes -= a.bytes;
    droppedBytes += a.bytes;
    dropped++;
    drop[a.key].push_back(a.index);
  }
  for (auto& [key, indices] : drop) {
    auto& bucket = cache.byShape[key];
    std::sort(indices.rbegin(), indices.rend());
    for (size_t i : indices) {
      // Nothing else holds the entry (above), so this frees its buffers
      // once no instance draws them -- the next sync's teardown.
      ReleaseTessellation(state, *bucket[i]);
      bucket.erase(bucket.begin() + static_cast<long>(i));
    }
    if (bucket.empty())
      cache.byShape.erase(key);
  }
  if (dropped > 0) {
    size_t left = 0;
    for (const auto& [key, bucket] : cache.byShape)
      left += bucket.size();
    LOG_INFO("Tessellation cache over budget: dropped {} bodies ({} KB), {} "
             "left ({} KB)",
             dropped, droppedBytes / 1024, left, cache.bytes / 1024);
  }
}

void ReleaseTessellationCache(AppState& state) {
  if (!state.tessellationCache)
    return;
  for (const auto& [key, bucket] : state.tessellationCache->byShape)
    for (const std::shared_ptr<BodyTessellation>& entry : bucket)
      ReleaseTessellation(state, *entry);
  state.tessellationCache->byShape.clear();
  state.tessellationCache->bytes = 0;
}

void ForgetTessellationAssets(AppState& state, bool release) {
  // A display pose's moved route tessellations hold assets of their own.
  ForgetDisplayPoseRouteAssets(state, release);
  if (!state.tessellationCache)
    return;
  for (const auto& [key, bucket] : state.tessellationCache->byShape)
    for (const std::shared_ptr<BodyTessellation>& entry : bucket) {
      if (release)
        ReleaseTessellation(state, *entry);
      entry->meshAsset = 0;
      entry->outlineAsset = 0;
      entry->bytes = 0;
    }
  state.tessellationCache->bytes = 0;
}

// The cache's own interface, at `ui` scope rather than file-static because
// RendererSync.cpp is what consumes it: the sync asks for a prewarm, then
// looks each body up as it walks the assembly. Declared in
// AppActionsInternal.h (stage 6).

// Tessellates the given parts across threads, ahead of the sync loop that
// consumes them.
//
// This is the single biggest cost of first seeing a large assembly: OCC meshes
// 299 parts one after another for ~3.7 s. `BRepMesh_IncrementalMesh` already
// parallelises WITHIN one shape; nothing parallelised across shapes, and the
// parts are independent.
//
// Safety, established by measurement rather than by reading OCC's docs
// (harness in the session notes):
//   - Meshing 299 distinct products serially and across 8 threads produced
//     IDENTICAL output, vertex counts and summed positions alike.
//   - The only shared mutable state a mesher can touch is the triangulation it
//     writes into each TFace, so the hazard is two threads meshing shapes that
//     SHARE a TShape. Part documents load their geometry independently (an
//     .brep sidecar each, or features that build fresh shapes), and a scan of
//     the real 299-part import found zero TFaces shared between parts.
//   - That last point is a property of today's features, not an invariant
//     anything enforces — a future "duplicate part" would copy a CADShape,
//     which SHARES its TShape. So rather than trust it, work is GROUPED BY
//     TSHAPE below: shapes that share one are always meshed by the same
//     thread, which makes the race impossible instead of merely absent.
namespace {

// One body's CPU mesh, everything the sync would otherwise compute on the
// main thread: the triangles, the edge polylines, the pick's tree and, with
// `withOutline`, the outline's edge adjacency. Pure CPU, no AppState and no
// Vulkan; the only shape it writes is `shape`'s own triangulation.
void MeshBodyInto(const CADShape& shape, bool withOutline, CpuBody& dst) {
  CADShape::Mesh m = shape.GenerateMesh();
  if (m.vertices.empty())
    return;
  dst.vertices = CADMeshConverter::ConvertCADMeshToVertices(m);
  dst.indices = std::move(m.indices);
  dst.triangleFaces = std::move(m.triangleFaces);
  dst.edges = shape.GenerateEdgePolylines(0.1);
  dst.bvh = BrepPickTree(dst.vertices, dst.indices);
  dst.pick = FaceSelector::BuildPickGeometry(dst.vertices, dst.indices,
                                             dst.triangleFaces, dst.edges,
                                             shape.SolidCount() > 0, dst.bvh);
  if (withOutline)
    dst.adjacency = outline::BuildEdgeAdjacency(
        &dst.vertices[0].position, dst.vertices.size(), sizeof(Vertex3D),
        dst.indices.data(), dst.indices.size(), 0.5f, &dst.vertices[0].normal);
}

} // namespace

uint64_t PartStamp(const Document& part) {
  return part.Version() ^
         (part.ConfigurationsRevision() * 0x9E3779B97F4A7C15ull);
}

void PrewarmTessellations(
    AppState& state,
    const std::vector<std::pair<PartRenderKey, const Document*>>& parts,
    PrewarmedParts& out) {
  // One work item per body, keyed by the TShape whose triangulation it writes.
  struct Item {
    PartRenderKey partId;
    size_t bodyIndex;
    const CADShape* shape;
  };
  std::unordered_map<const void*, std::vector<Item>> byTShape;
  size_t bodies = 0;
  (void)state;
  for (const auto& [partId, part] : parts) {
    if (part == nullptr)
      continue;
    const auto& partBodies = part->GetBodies();
    out[partId].resize(partBodies.size());
    for (size_t bi = 0; bi < partBodies.size(); bi++) {
      // A derived ghost is drawn in its own part's tab only; a reference part's
      // bodies also draw in assembly viewports when Reference geometry is on.
      if (!partBodies[bi].shape.IsValid() ||
          (partBodies[bi].reference && !part->IsReference()))
        continue;
      byTShape[partBodies[bi].shape.GetShape().TShape().get()].push_back(
          {partId, bi, &partBodies[bi].shape});
      bodies++;
    }
  }
  if (bodies == 0)
    return;

  std::vector<std::vector<Item>*> groups;
  groups.reserve(byTShape.size());
  for (auto& [tshape, items] : byTShape)
    groups.push_back(&items);

  const bool withOutline = state.outlineRenderer != nullptr;
  const auto meshOne = [&out, withOutline](const Item& item) {
    MeshBodyInto(*item.shape, withOutline, out[item.partId][item.bodyIndex]);
  };

  // `out` is pre-sized above and every item writes its own slot, so the map
  // is never rehashed and no two threads touch the same element.
  //
  // Half the cores, capped: the mesher is internally parallel, so
  // oversubscribing loses — measured 3.2x at 8 threads and only 2.3x at 16 on
  // a 22-thread machine.
  const unsigned hw = std::max(1u, std::thread::hardware_concurrency());
  const size_t workers =
      std::min<size_t>({groups.size(), std::max(1u, hw / 2), 8});
  if (workers <= 1) {
    for (const std::vector<Item>* g : groups)
      for (const Item& item : *g)
        meshOne(item);
    return;
  }

  std::atomic<size_t> next{0};
  std::vector<std::thread> pool;
  pool.reserve(workers);
  for (size_t t = 0; t < workers; t++) {
    pool.emplace_back([&] {
      // OCC turns hardware signals into Standard_Failure through a handler
      // installed PER THREAD (OCC_CONVERT_SIGNALS). Without this a fault in
      // the mesher here is a raw SIGSEGV rather than a catchable failure.
      ArmOccSignalHandlers();
      for (;;) {
        const size_t i = next.fetch_add(1, std::memory_order_relaxed);
        if (i >= groups.size())
          break;
        // Every item in a group shares a TShape, so they run in sequence on
        // this one thread.
        for (const Item& item : *groups[i]) {
          try {
            meshOne(item);
          } catch (const Standard_Failure& e) {
            LOG_WARN("Tessellation failed for part {}: {}", item.partId.part,
                     e.GetMessageString());
          }
        }
      }
    });
  }
  for (std::thread& th : pool)
    th.join();
}

// Looks `shape` up; on a miss adopts `prebuilt` when the caller already
// meshed it (PrewarmTessellations, on worker threads) and meshes here
// otherwise. The GPU upload always happens here, on the main thread.
std::shared_ptr<BodyTessellation>
LookupOrBuildTessellation(AppState& state, const CADShape& shape,
                          CpuBody* prebuilt) {
  if (!state.meshRenderer || !shape.IsValid())
    return nullptr;
  if (!state.tessellationCache)
    state.tessellationCache = std::make_shared<BodyTessellationCache>();
  BodyTessellationCache& cache = *state.tessellationCache;
  auto& bucket = cache.byShape[shape.GeometryId()];
  for (const std::shared_ptr<BodyTessellation>& entry : bucket) {
    if (!entry->shape.SameGeometryAs(shape))
      continue;
    entry->lastSerial = cache.serial;
    // Kept across a device rebuild without its asset
    // (ForgetTessellationAssets): the mesh is here, only the upload is not.
    if (entry->meshAsset == 0) {
      entry->meshAsset =
          state.meshRenderer->CreateAsset(entry->vertices, entry->indices);
      state.meshRenderer->RetainAsset(entry->meshAsset);
      Recount(state, *entry);
    }
    return entry;
  }
  auto entry = std::make_shared<BodyTessellation>();
  entry->shape = shape;
  entry->solid = shape.SolidCount() > 0;
  if (prebuilt != nullptr && !prebuilt->vertices.empty()) {
    entry->vertices = std::move(prebuilt->vertices);
    entry->indices = std::move(prebuilt->indices);
    entry->triangleFaces = std::move(prebuilt->triangleFaces);
    entry->edges = std::move(prebuilt->edges);
    entry->bvh = std::move(prebuilt->bvh);
    entry->pick = std::move(prebuilt->pick);
    entry->outlineAdjacency = std::move(prebuilt->adjacency);
  } else {
    CADShape::Mesh mesh = shape.GenerateMesh();
    if (mesh.vertices.empty())
      return nullptr;
    entry->vertices = CADMeshConverter::ConvertCADMeshToVertices(mesh);
    entry->indices = std::move(mesh.indices);
    entry->triangleFaces = std::move(mesh.triangleFaces);
    entry->edges = shape.GenerateEdgePolylines(0.1);
    entry->bvh = BrepPickTree(entry->vertices, entry->indices);
  }
  // A worker's is built against the same mesh; anything else is built here,
  // once for every placement of the body.
  if (!entry->pick)
    entry->pick = FaceSelector::BuildPickGeometry(
        entry->vertices, entry->indices, entry->triangleFaces, entry->edges,
        entry->solid, entry->bvh);
  entry->meshAsset =
      state.meshRenderer->CreateAsset(entry->vertices, entry->indices);
  state.meshRenderer->RetainAsset(entry->meshAsset);
  entry->shapeBytes = ShapeTriangulationBytes(shape);
  Recount(state, *entry);
  entry->lastSerial = cache.serial;
  bucket.push_back(entry);
  return entry;
}

// --- the tessellation job (AppActionsInternal.h) ---------------------------
//
// PrewarmTessellations, without the wait: the same work, grouped by TShape
// the same way, on threads that outlive the sync that started them. A frame
// takes what has finished (TakeFinishedParts) and places it; the rest lands
// on later frames (LandFinishedTessellations).
//
// The difference that matters is that the main thread now RUNS while the
// workers mesh, and the shapes are the document's. A mesher writes the
// triangulation onto every face it meshes, and the main thread may mesh the
// same TShape meanwhile (a Derived copy on another tab, an in-context ghost)
// or run a boolean on it, which writes p-curves onto its edges
// (docs/inspect/README.md#query-booleans-are-non-destructive). So a worker
// meshes a deep COPY of its shape (BRepBuilderAPI_Copy, geometry and
// topology in the same order, no triangulation), and the copy is taken HERE,
// on the frame, when the job starts: a copy reads every face and edge of
// the shape it copies, and taken on the worker it read them while the frame
// went on writing onto them. The worker never sees the document's shape.
struct TessellationJob {
  struct Part {
    PartRenderKey key;
    uint64_t stamp = 0;
    std::vector<CpuBody> bodies;
    std::atomic<size_t> remaining{0};
  };
  struct Item {
    size_t part = 0;
    size_t body = 0;
    CADShape shape; // the job's own deep copy of the document's shape
  };
  // Fixed once the workers start; only the slots of `parts` change.
  std::vector<std::unique_ptr<Part>> parts;
  std::unordered_map<PartRenderKey, size_t, PartRenderKeyHash> index;
  std::vector<std::vector<Item>> groups;
  size_t bodies = 0;
  size_t threads = 0;
  bool withOutline = false;
  std::chrono::steady_clock::time_point started;
  double copyMs = 0.0; // the copies, taken on the frame at the start
  // The TShape of every copy handed to the workers (TessellationJobReads).
  std::vector<const void*> reads;

  std::atomic<size_t> next{0};
  std::atomic<bool> cancel{false};
  std::atomic<size_t> running{0};
  std::mutex mu;
  std::condition_variable cv;
  std::vector<size_t> finished; // under mu: parts done and not yet taken
  size_t taken = 0;             // main thread only
  std::vector<std::thread> workers;

  TessellationJob() = default;
  TessellationJob(const TessellationJob&) = delete;
  TessellationJob& operator=(const TessellationJob&) = delete;
  ~TessellationJob() {
    // A worker checks between bodies, so this waits for at most the body
    // each one is meshing.
    cancel.store(true);
    for (std::thread& t : workers)
      if (t.joinable())
        t.join();
  }

  void PartDone(size_t part) {
    {
      std::lock_guard<std::mutex> lock(mu);
      finished.push_back(part);
    }
    cv.notify_all();
  }

  void Work() {
    ArmOccSignalHandlers(); // per thread, as in PrewarmTessellations
    for (;;) {
      const size_t g = next.fetch_add(1, std::memory_order_relaxed);
      if (g >= groups.size() || cancel.load(std::memory_order_relaxed))
        break;
      for (Item& item : groups[g]) {
        if (cancel.load(std::memory_order_relaxed))
          break;
        Part& part = *parts[item.part];
        try {
          MeshBodyInto(item.shape, withOutline, part.bodies[item.body]);
        } catch (const Standard_Failure& e) {
          LOG_WARN("Tessellation failed for part {}: {}", part.key.part,
                   e.GetMessageString());
        } catch (const std::exception& e) {
          LOG_WARN("Tessellation failed for part {}: {}", part.key.part,
                   e.what());
        }
        item.shape = CADShape(); // the copy, let go early
        if (part.remaining.fetch_sub(1) == 1)
          PartDone(item.part);
      }
    }
    if (running.fetch_sub(1) == 1) {
      if (!cancel.load())
        LOG_INFO("Tessellation job: {} bodies of {} parts meshed in {:.0f} ms "
                 "on {} threads (copied on the frame in {:.0f} ms)",
                 bodies, parts.size(),
                 std::chrono::duration<double, std::milli>(
                     std::chrono::steady_clock::now() - started)
                     .count(),
                 threads, copyMs);
      std::lock_guard<std::mutex> lock(mu);
      cv.notify_all();
    }
  }
};

std::shared_ptr<TessellationJob> StartTessellationJob(
    AppState& state,
    const std::vector<std::pair<PartRenderKey, const Document*>>& keys) {
  auto job = std::make_shared<TessellationJob>();
  job->started = std::chrono::steady_clock::now();
  job->withOutline = state.outlineRenderer != nullptr;
  std::unordered_map<const void*, size_t> groupOf;
  std::vector<CADShape> sources; // by group: the document's shape
  for (const auto& [key, doc] : keys) {
    if (job->index.count(key) != 0)
      continue;
    const size_t pi = job->parts.size();
    job->index.emplace(key, pi);
    auto part = std::make_unique<TessellationJob::Part>();
    part->key = key;
    if (doc != nullptr) {
      part->stamp = PartStamp(*doc);
      const auto& bodies = doc->GetBodies();
      part->bodies.resize(bodies.size());
      for (size_t bi = 0; bi < bodies.size(); bi++) {
        // As PrewarmTessellations: a derived ghost on a normal part is not
        // drawn here, and a mesh body has its own triangles.
        if (!bodies[bi].shape.IsValid() ||
            (bodies[bi].reference && !doc->IsReference()) ||
            bodies[bi].IsMesh())
          continue;
        // One copy per TShape, shared by the items that place it: they run
        // in sequence on one worker, as before.
        const void* tshape = bodies[bi].shape.GetShape().TShape().get();
        auto [it, fresh] = groupOf.emplace(tshape, job->groups.size());
        if (fresh) {
          job->groups.emplace_back();
          sources.push_back(bodies[bi].shape);
        }
        job->groups[it->second].push_back({pi, bi, CADShape()});
      }
    }
    job->parts.push_back(std::move(part));
  }
  // The copies, on every core while the frame waits: a copy only reads the
  // document's shape, and nothing writes to it meanwhile, the frame being
  // here. On the FS car (2472 bodies) one thread took 1.1 s of the frame,
  // every core 0.2 s.
  std::vector<CADShape> copies(sources.size());
  parallel::For(sources.size(), [&](size_t g) {
    thread_local bool armed = false; // per thread, as in PrewarmTessellations
    if (!armed) {
      ArmOccSignalHandlers();
      armed = true;
    }
    try {
      BRepBuilderAPI_Copy copier(sources[g].GetShape(),
                                 /*copyGeom=*/Standard_True,
                                 /*copyMesh=*/Standard_False);
      if (copier.IsDone())
        copies[g] = CADShape(copier.Shape());
    } catch (const Standard_Failure& e) {
      LOG_WARN("Tessellation copy failed: {}", e.GetMessageString());
    } catch (...) {
      // A worker must not throw; the shape is left to the frame below.
    }
  });
  std::vector<size_t> count(job->parts.size(), 0);
  for (size_t g = 0; g < job->groups.size(); g++) {
    // A shape that will not copy is not meshed by the job; the frame's own
    // fallback (LookupOrBuildTessellation) meshes it.
    if (!copies[g].IsValid()) {
      job->groups[g].clear();
      continue;
    }
    job->reads.push_back(copies[g].GeometryId());
    for (TessellationJob::Item& item : job->groups[g]) {
      item.shape = copies[g];
      count[item.part]++;
    }
  }
  std::vector<size_t> empty;
  for (size_t pi = 0; pi < job->parts.size(); pi++) {
    job->parts[pi]->remaining.store(count[pi]);
    job->bodies += count[pi];
    if (count[pi] == 0)
      empty.push_back(pi);
  }
  job->finished = std::move(empty);
  job->copyMs = std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - job->started)
                    .count();
  // Half the cores, capped, as the prewarm measured.
  const unsigned hw = std::max(1u, std::thread::hardware_concurrency());
  const size_t workers =
      std::min<size_t>({job->groups.size(), std::max(1u, hw / 2), 8});
  job->running.store(workers);
  job->threads = workers;
  TessellationJob* raw = job.get();
  for (size_t t = 0; t < workers; t++)
    job->workers.emplace_back([raw] { raw->Work(); });
  return job;
}

bool TessellationJobCovers(const TessellationJob& job,
                           const PartRenderKey& key) {
  return job.index.count(key) != 0;
}

std::vector<FinishedPart> TakeFinishedParts(TessellationJob& job,
                                            size_t maxParts) {
  std::vector<size_t> ready;
  {
    std::lock_guard<std::mutex> lock(job.mu);
    const size_t n = std::min(maxParts, job.finished.size());
    ready.assign(job.finished.begin(), job.finished.begin() + n);
    job.finished.erase(job.finished.begin(), job.finished.begin() + n);
  }
  std::vector<FinishedPart> out;
  out.reserve(ready.size());
  for (const size_t pi : ready) {
    TessellationJob::Part& part = *job.parts[pi];
    out.push_back({part.key, part.stamp, std::move(part.bodies)});
  }
  job.taken += ready.size();
  return out;
}

bool WaitTessellationJob(TessellationJob& job, double timeoutMs) {
  std::unique_lock<std::mutex> lock(job.mu);
  const auto done = [&job] { return job.running.load() == 0; };
  if (timeoutMs < 0.0) {
    job.cv.wait(lock, done);
    return true;
  }
  return job.cv.wait_for(
      lock, std::chrono::duration<double, std::milli>(timeoutMs), done);
}

bool TessellationJobSpent(const TessellationJob& job) {
  return job.running.load() == 0 && job.taken == job.parts.size();
}

size_t TessellationJobBodies(const TessellationJob& job) { return job.bodies; }

const std::vector<const void*>&
TessellationJobReads(const TessellationJob& job) {
  return job.reads;
}

double TessellationJobAgeMs(const TessellationJob& job) {
  return std::chrono::duration<double, std::milli>(
             std::chrono::steady_clock::now() - job.started)
      .count();
}

void CancelTessellationJobs(AppState& state) {
  for (const std::shared_ptr<TessellationJob>& job : state.tessellationJobs)
    job->cancel.store(true);
  state.tessellationJobs.clear(); // each destructor joins its workers
}

} // namespace ui
