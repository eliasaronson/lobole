// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// Internal (non-public) shared helpers for the AppActions* domain translation
// units carved out of AppActions.cpp. Only those TUs include this. The tiny
// LineVertex constructor is used by every overlay/marker builder across the
// split, so it lives here (inline); the heavier tab-slot accessors
// (SlotDoc/SlotAssembly) are declared here and defined in AppActions.cpp.

#include "cad/CADKernel.h"       // CADShape (the tessellation cache key)
#include "render/MeshRenderer.h" // LineVertex3D, Vertex3D
#include "render/OutlineEdges.h" // outline::EdgeAdjacency (built with a mesh)

#include <glm/glm.hpp>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

struct Body;
namespace mesh {
class Bvh;
}

struct PickGeometry; // cad/FaceSelector.h
class Document;
class SketchFeature;
class AssemblyDocument;
class DrawingDocument;
struct Occurrence;
struct Body;
namespace cam {
struct JobDocument;
} // namespace cam
namespace fem {
class SimDocument;
} // namespace fem

namespace ui {

struct AppState;

inline LineVertex3D LineVertex(const glm::vec3& pos, const glm::vec3& color) {
  LineVertex3D v;
  v.position = pos;
  v.color = color;
  return v;
}

// Whether the datum planes/axes are drawn at all. Shared because the overlay
// GEOMETRY (AppendDatumPlaneQuads / AppendDatumAxisLines, in AppActions.cpp)
// and the overlay LABELS (DrawDatumLabels, in Overlays.cpp) must agree — a
// label floating beside a hidden plane is the bug this prevents.
bool DatumPlanesVisible(const AppState& state);

// Assembly-domain helpers defined in AppActions.cpp (they stay because the
// core lifecycle/renderer/drawing code also uses them) but called by the
// extracted AssemblyActions.cpp TU. OccurrenceMatrix and PartDocById moved to
// AppActions.h — the RPC layer resolves cross-part queries through them.
glm::dvec3 ExplodeOffset(const AppState& state, uint64_t occId);
// ...and a moving part INSIDE a flexible placement (v130): the step naming
// {path: [occId], occurrence: innerPath[0]}, on top of the unit's own. Zero
// for an empty path or no such step.
glm::dvec3 ExplodeInnerOffset(const AppState& state, uint64_t occId,
                              const std::vector<uint64_t>& innerPath);
glm::dmat4 DisplayMatrix(const AppState& state, const Occurrence& o);
extern const glm::vec3 kBodyPalette[5];

// ---------------------------------------------------------------------------
// One BODY's tessellation and its GPU assets, keyed by the SHAPE rather than
// by the document it belongs to.
//
// The part tab rebuilt every mesh on every sync, so switching to a part
// holding a derived 197-body camera cost 2.2 s (1.6 s tessellation, 0.5 s
// upload) EVERY time, and the in-context ghost sync re-tessellated every
// neighbour body on every regeneration of the part being edited. Both draw
// shapes that did not change — often the very same shapes, since a Derived
// copy shares its source's TShape.
//
// Keyed on CADShape::GeometryId (the shared TShape) and verified with
// SameGeometryAs, so a placement or an orientation flip is a different
// entry. The entry holds its CADShape: that keeps the TShape alive, so the
// id cannot be recycled under the cache.
struct BodyTessellation {
  CADShape shape; // the exact key, and what keeps GeometryId() valid
  // A mesh body's triangles instead (the key, by address), and the tree a
  // pick walks: a mesh body's past FaceSelector::kPickBvhTriangles, a
  // B-Rep's past kBrepPickTreeTriangles (TessellationCache.cpp).
  std::shared_ptr<const mesh::TriMesh> mesh;
  std::shared_ptr<const mesh::Bvh> bvh;
  std::vector<Vertex3D> vertices;
  std::vector<uint32_t> indices;
  std::vector<uint32_t> triangleFaces;
  std::vector<std::vector<glm::vec3>> edges;
  // What the pick reads, in the body's own space, built with the mesh and
  // registered by every placement of the body (docs/rendering/README.md
  // #picking): one walk of its triangles, not one per placement.
  std::shared_ptr<const PickGeometry> pick;
  // Does the shape bound a closed volume? Stamped once, with the entry: the
  // pick asks it of every mesh it registers (a section cap is inferred only
  // inside a solid), and asking OCC per sync would put a shape walk per body
  // in the frame loop.
  bool solid = false;
  uint32_t meshAsset = 0;
  // Created on FIRST use, not with the entry: a reference ghost draws no
  // outline, and the camera's 197 ghost bodies would otherwise pay for 197
  // outline uploads nobody looks at.
  uint32_t outlineAsset = 0;
  // The outline's edge adjacency when a worker built it with the mesh
  // (CpuBody::adjacency), waiting for that first use; spent by it.
  std::optional<outline::EdgeAdjacency> outlineAdjacency;
  // The triangulation OpenCASCADE keeps on `shape` (BRepMesh writes it onto
  // the faces), measured once with the entry: holding the shape holds it.
  size_t shapeBytes = 0;
  size_t bytes = 0;        // device and host bytes it holds, for the budget
  uint64_t lastSerial = 0; // sync it was last used in (LRU)
  // What a still keeps its traced copy of this mesh under
  // (RayTracingRenderer::FindMesh): a token of its own, so the kept mesh
  // holds a few bytes alive rather than this entry's vertices and pick tree,
  // outside the budget, until the next still drops it.
  std::shared_ptr<const char> rtKey = std::make_shared<const char>('\0');
};

struct BodyTessellationCache {
  // Bucketed by TShape address; a bucket holds the placements seen of it.
  std::unordered_map<const void*,
                     std::vector<std::shared_ptr<BodyTessellation>>>
      byShape;
  uint64_t serial = 0;
  size_t bytes = 0;
};

// Same budget rule as the part render cache, and for the same reasons (see
// kPartRenderCacheBudgetBytes): what is on screen is always resident, and
// what is not ages out.
inline constexpr size_t kTessellationCacheBudgetBytes = 256u * 1024 * 1024;

// The bytes an entry holds on the host by itself: its mesh, edges, pick
// geometry and tree, an outline adjacency not yet spent, its shape's
// triangulation, and the entry itself.
size_t TessellationHostBytes(const BodyTessellation& entry);
// All it holds, as the budget counts it: the host's, and its renderer
// assets as the renderers size them -- the device buffers as the pool
// allocated them and the outline asset's adjacency
// (docs/rendering/README.md#the-tessellation-cache).
size_t TessellationBytes(const AppState& state, const BodyTessellation& entry);
// The triangulation OpenCASCADE keeps on `shape`'s faces and edges.
size_t ShapeTriangulationBytes(const CADShape& shape);

// The tessellation for `shape`, computed once and reused. nullptr when the
// shape meshes to nothing. The pointer is valid until the next
// TrimTessellationCache; callers use it within one sync.
std::shared_ptr<BodyTessellation> TessellationFor(AppState& state,
                                                  const CADShape& shape);
// A body's: its shape's, or a mesh body's own triangles with smooth normals
// split at the outline's crease angle, and no BRepMesh
// (docs/rendering/README.md#mesh-bodies).
std::shared_ptr<BodyTessellation> TessellationFor(AppState& state,
                                                  const Body& body);
// The outline asset for an entry, created on first use. 0 without an
// outline renderer.
uint32_t OutlineAssetFor(AppState& state, BodyTessellation& entry);
// Ages the cache against the budget. Called at the end of a sync, after
// every entry that sync uses has been touched.
void TrimTessellationCache(AppState& state);
// Drops every entry and its assets (shutdown; ReleasePartRenderCache calls it).
void ReleaseTessellationCache(AppState& state);
// Forgets every entry's asset ids and keeps its CPU mesh: the renderers that
// issued them are being, or have been, replaced
// (docs/rendering/README.md#rebuilding-the-device). `release` first gives the
// ids back to those renderers, while they still exist. The next lookup of an
// entry uploads it again.
void ForgetTessellationAssets(AppState& state, bool release);

// One part body's tessellation, its two GPU assets, and the resolved look the
// instances of it draw with. Shared by every occurrence of the part in one
// configuration and material (a PartRenderKey).
struct SharedBody {
  // The geometry: tessellation + both renderers' assets, owned by the
  // app-wide shape cache below (BodyTessellation). It used to be owned
  // here, per part — so a part drawn on its own tab AND in an assembly was
  // tessellated and uploaded twice, and a Derived copy of it a third time.
  // Null for a body that meshes to nothing (the index still lines up with
  // the part's GetBodies()).
  std::shared_ptr<BodyTessellation> tess;
  glm::vec3 palette{0.7f};
  bool hasMaterial = false;
  glm::vec3 albedo{0.7f};
  glm::vec4 pbr{0.0f};
  // Procedural surface pattern: which figure, and its two scale params.
  CADMaterials::SurfacePattern pattern = CADMaterials::SurfacePattern::Flat;
  float patternScale = 0.0f;
  float patternContrast = 0.0f;
  CADMaterials::Finish finish; // brushing and clear coat
  // CADMaterials::ViewportAlpha: under 1 draws it see-through, in the ghost
  // pass (glass).
  float alpha = 1.0f;
  // Whole-part reference body: translucent, no outline, pickable in assemblies.
  bool reference = false;
  // Faces with looks of their own (v164; MeshLookRun). Empty for most.
  std::vector<MeshLookRun> runs;
};

// Whether reference parts and their Frames draw in assembly viewports (on
// when the toggle is on, off while capturing a still).
bool EffectiveShowReferenceGeometry(const AppState& state);

// Where a leaf of `occ` is drawn in world space (explode offset + playback).
glm::dmat4 DrawnLeafWorld(AppState& state, const Occurrence& occ,
                          const glm::dmat4& docWorld,
                          const std::vector<uint64_t>& innerIds);

// A part as drawn: its slot id and the configuration a placement asked for
// (0 = the part's active one). Two configurations of one part are two
// different geometries, and keyed by the part alone the second drew as the
// first -- a configured copy carries the live part's Version.
// The placement's material override is part of it too: materials are baked
// into the entry.
struct PartRenderKey {
  uint64_t part = 0;
  uint64_t configuration = 0;
  std::string material;
  bool mirrored = false; // the opposite hand is another shape (v246)
  // Cut by the assembly (FlatInstance::cutKey; 0 = as designed): another
  // shape too.
  uint64_t cut = 0;
  bool operator==(const PartRenderKey&) const = default;
};
struct PartRenderKeyHash {
  size_t operator()(const PartRenderKey& k) const {
    return std::hash<uint64_t>()(k.part) ^
           (std::hash<uint64_t>()(k.configuration) * 0x9E3779B97F4A7C15ull) ^
           (std::hash<std::string>()(k.material) * 0xC2B2AE3D27D4EB4Full) ^
           (k.mirrored ? 0x165667B19E3779F9ull : 0ull) ^
           (std::hash<uint64_t>()(k.cut) * 0x27D4EB2F165667C5ull);
  }
};

// What anything cached from a part was built from -- a tessellation, a
// solve, a study's results: its Version, and its configurations' revision.
// Editing a configuration regenerates the copies placed in it without moving
// the part's Version.
uint64_t PartStamp(const Document& part);

// What is cached for one part as drawn (a PartRenderKey), the PartStamp it
// was built from, and what it costs to keep.
struct PartRenderCacheEntry {
  uint64_t docVersion = 0; // PartStamp, not the bare Version()
  std::vector<SharedBody> bodies;
  // Device-local bytes the two renderer assets hold (vertices + indices,
  // twice). Budgeted against, because this is the scarce resource.
  size_t gpuBytes = 0;
  // The sync serial that last drew this part; the LRU key.
  uint64_t lastUsed = 0;
};

// AppState::partRenderCache's payload: PartRenderKey (part, configuration,
// material) -> its entry. The assets inside are retained in both renderers
// by the tessellation cache (BodyTessellation), so they survive the instance
// teardown at the head of every resync. An entry holds its bodies'
// BodyTessellations, and TrimTessellationCache never drops one that anything
// else holds -- so what an entry draws stays resident while the entry
// exists, and ages out of the tessellation cache once it is gone.
struct PartRenderCacheStore {
  std::unordered_map<PartRenderKey, PartRenderCacheEntry, PartRenderKeyHash>
      parts;
  uint64_t syncSerial = 0; // ++ per sync; stamps entries for the LRU
};

// How much device memory the cache may hold for parts that are NOT currently
// being drawn. Retained geometry beyond this is dropped, least-recently-drawn
// first.
//
// Both simpler rules are wrong, and each was measured on the 299-part speaker
// import (51 MB of assets):
//   - "drop everything not drawn this sync" made two assembly tabs THRASH —
//     alternating between them re-tessellated all 299 parts every switch,
//     4.2 s each, i.e. the cache bought nothing in a multi-assembly project.
//   - "keep everything" grows without bound: every import adds another
//     assembly's worth for the life of the session.
// A budget keeps a handful of large assemblies hot and still has a ceiling.
//
// NOT a cap on total VRAM: what is on screen is always resident, so a single
// assembly larger than this still loads in full (it just keeps nothing else).
inline constexpr size_t kPartRenderCacheBudgetBytes = 256u * 1024 * 1024;

// Drops one part's cached tessellation + assets (a part deleted, or a tab
// closed). Safe when nothing is cached for it.
// (ReleasePartRenderCache — drop everything — is public, in AppActions.h:
// main.cpp calls it during shutdown.)
void EvictPartRenderCache(AppState& state, uint64_t partSlotId);

// Defined in AssemblyActions.cpp; called by SyncDocumentRenderers (AppActions).
void SyncAssemblyRenderers(AppState& state, bool complete);
// Places what the tessellation jobs have finished since the last sync, into
// the projection as it stands (no resync), for up to `budgetMs` of the frame
// -- all of it when negative. RendererSync.cpp.
void LandFinishedTessellations(AppState& state, double budgetMs);
void SyncInContextGhosts(AppState& state);

// ---------------------------------------------------------------------------
// The tab slots. AppActions.cpp owns the active-tab machinery -- which slot is
// live, what gets stashed when you leave it -- and ProjectActions.cpp opens and
// saves the slots that machinery manages. These are the seam between the two;
// they were file-static while both lived in one 6,400-line file.
Document* SlotDoc(AppState& state, size_t i);
AssemblyDocument* SlotAssembly(AppState& state, size_t i);
// AssemblyPartsStale for any assembly tab: true when slot `i` holds an
// assembly this session has not solved, or one something below has changed
// under since. What a solve leaves (a mate's error, a pose) is then old, or
// missing, which reads the same as fine. False for any other tab.
bool SlotAssemblyStale(AppState& state, size_t i);
DrawingDocument* SlotDrawing(AppState& state, size_t i);
cam::JobDocument* SlotJob(AppState& state, size_t i);
fem::SimDocument* SlotSim(AppState& state, size_t i);
void StashActive(AppState& state);
void ActivateSlot(AppState& state, size_t index);
void ResetActiveTabUiState(AppState& state);

// The section cut's cap meshes, built in AppActions.cpp next to the rest of
// the section machinery and drawn by SyncDocumentRenderers in RendererSync.cpp.
void AppendSectionCaps(AppState& state, const std::vector<Body>& bodies,
                       const std::vector<glm::vec3>& bodyColors);

// The colour a sketch's lines are drawn in, beside the walk that draws them:
// SceneOverlays.cpp uses it for every sketch that is not being edited, and
// SketchOverlay.cpp for the one that is, and two copies would drift.
inline constexpr glm::vec3 kSketchColor{0.40f, 0.72f, 1.00f};

// One sketch's entities as 3D line vertices. Defined in SceneOverlays.cpp,
// which draws the sketches that are NOT being edited; SketchOverlay.cpp wants
// the same walk for the one that is.
void AppendSketchLines(const SketchFeature& sk, const glm::vec3& color,
                       std::vector<LineVertex3D>& out);

// One body's CPU-side mesh, and a batch of them keyed by PartRenderKey: what
// the prewarm produces and the sync consumes. Defined in
// TessellationCache.cpp.
struct CpuBody {
  std::vector<Vertex3D> vertices;
  std::vector<uint32_t> indices;
  std::vector<uint32_t> triangleFaces;
  std::vector<std::vector<glm::vec3>> edges;
  // The pick's tree over its triangles, built on the worker with the mesh
  // (BrepPickTree, docs/rendering/README.md#picking); null when small.
  std::shared_ptr<const mesh::Bvh> bvh;
  // The pick's geometry (BodyTessellation::pick), on the worker too.
  std::shared_ptr<const PickGeometry> pick;
  // The outline's edge adjacency, built on the worker too when the sync has
  // an outline renderer: it was a sixth of the first frame's main-thread
  // time on a 355-part assembly
  // (docs/rendering/README.md#outline-adjacency-is-built-with-the-mesh).
  std::optional<outline::EdgeAdjacency> adjacency;
};
using PrewarmedParts =
    std::unordered_map<PartRenderKey, std::vector<CpuBody>, PartRenderKeyHash>;

// Tessellates the given parts across threads, ahead of the sync loop that
// consumes them. Work is GROUPED BY TSHAPE, so two threads can never mesh
// shapes that share one -- see the comment on the definition. Each key
// comes with the document it is drawn from (a placement's cut copy has no
// slot to resolve it by).
void PrewarmTessellations(
    AppState& state,
    const std::vector<std::pair<PartRenderKey, const Document*>>& parts,
    PrewarmedParts& out);

// The cached tessellation for a shape, built now if it is not there. Pass the
// prewarmed CPU mesh when the prewarm already produced one; the GPU upload
// always happens on the main thread.
std::shared_ptr<BodyTessellation>
LookupOrBuildTessellation(AppState& state, const CADShape& shape,
                          CpuBody* prebuilt);

// The assembly sync's tessellation as a JOB: the parts a frame found
// missing, meshed on worker threads while the frames go on drawing what is
// ready (docs/assemblies/README.md#opening-a-big-assembly). Each worker
// meshes a deep copy of its shape, taken on the frame when the job starts,
// so a worker neither writes to nor reads a shape the document holds while
// the frame may be meshing or cutting it. Defined in TessellationCache.cpp;
// AppState keeps the jobs in flight (tessellationJobs).
struct TessellationJob;
// One part a job finished: its meshes, and the PartStamp it was meshed at --
// an edit since makes them another version's, and the sync drops them.
struct FinishedPart {
  PartRenderKey key;
  uint64_t stamp = 0;
  std::vector<CpuBody> bodies;
};
// Starts meshing `parts` -- each key with the document the sync resolved it
// to (FlatInstance::part) -- and returns at once. A part with nothing to mesh
// finishes immediately, with no bodies.
std::shared_ptr<TessellationJob> StartTessellationJob(
    AppState& state,
    const std::vector<std::pair<PartRenderKey, const Document*>>& parts);
// Does the job mesh this part (finished or not)?
[[nodiscard]] bool TessellationJobCovers(const TessellationJob& job,
                                         const PartRenderKey& key);
// Up to `maxParts` of the parts finished since the last take.
std::vector<FinishedPart> TakeFinishedParts(TessellationJob& job,
                                            size_t maxParts = SIZE_MAX);
// Waits until every worker is done, or until `timeoutMs` passes when it is
// not negative. True when the job has nothing left to mesh.
bool WaitTessellationJob(TessellationJob& job, double timeoutMs = -1.0);
// Every part meshed AND taken: the job can be let go.
[[nodiscard]] bool TessellationJobSpent(const TessellationJob& job);
// How many bodies the job meshes, and how long it has run: for the log.
[[nodiscard]] size_t TessellationJobBodies(const TessellationJob& job);
[[nodiscard]] double TessellationJobAgeMs(const TessellationJob& job);
// The TShape of every shape the job's workers read: the job's own copies,
// none of them a document's.
[[nodiscard]] const std::vector<const void*>&
TessellationJobReads(const TessellationJob& job);
// Stops every job in flight and lets them go: a project replaced (slot ids
// are reused, and a job's keys would name the new project's parts).
void CancelTessellationJobs(AppState& state);

// A millimetre figure for a message, trimmed and without a signed zero --
// "the axis meets its face -0 mm away" is not a sentence anyone should read.
// Defined in Bom.cpp; FastenerActions.cpp writes the same kind of refusal.
std::string Mm(double v);

} // namespace ui
