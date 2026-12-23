// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <compare>
#include <functional>
#include <glm/glm.hpp>
#include <memory>
#include <optional>
#include <span>
#include <vector>

struct Vertex3D;
class Camera;
namespace mesh {
class Bvh;
}

// A B-Rep face: the selectable unit. Tessellation emits each face as a
// contiguous vertex range, which highlighting relies on.
struct Face {
  uint32_t meshId;
  uint32_t faceIndex; // B-Rep face id within the mesh
  uint32_t firstVertex = 0;
  uint32_t vertexCount = 0;
  glm::vec3 normal; // area-weighted average over the triangulation
  glm::vec3 center;
};

struct Ray {
  glm::vec3 origin;
  glm::vec3 direction;
  // Camera::LensScale of the camera it was cast from: an edge is picked
  // within some pixels of the cursor, and a pixel's angle is the lens's.
  float lens = 1.0f;
};

struct RayHit {
  bool hit = false;
  float distance = 0.0f;
  glm::vec3 point;
  glm::vec3 normal;
  uint32_t meshId = 0;
  uint32_t faceIndex = 0;
  // The hit is on a SECTION CAP: the ray met a clip plane inside this mesh's
  // solid, so what is visible there is the cut face, not a B-Rep face. The
  // mesh (and so the body, and the occurrence) is the real answer;
  // `faceIndex` is only the face the ray entered through, kept so highlight
  // and cycling have something to hold. A cap has no element map entry and
  // therefore no stable name -- every caller that needs one refuses it
  // rather than substituting that entered face
  // (docs/ui/selection.md#picking-through-a-section).
  bool cap = false;
};

// A picked B-Rep edge (toponaming T5 / fillet M7). `edgeIndex` follows the
// same deduplicated order as CADShape::GenerateEdgePolylines and
// ElementMap::edgeNames.
struct EdgeHit {
  bool hit = false;
  float distance = 0.0f; // along the ray to the closest point on the edge
  glm::vec3 point;       // that closest point (on the edge polyline)
  uint32_t meshId = 0;
  uint32_t edgeIndex = 0;
};

// What a pick reads of one mesh, in the mesh's OWN space. Built once per
// geometry (FaceSelector::BuildPickGeometry, on any thread) and shared by
// every placement of it: an assembly places one part many times, and the FS
// car's 3570 placements of 492 parts each copied and walked its body's
// triangles on the frame they landed (docs/rendering/README.md#picking).
struct PickGeometry {
  std::vector<glm::vec3> positions;
  std::vector<uint32_t> indices;
  std::vector<uint32_t> triangleFaces; // B-Rep face id per triangle
  // B-Rep edge polylines in edgeIndex order; empty when the mesh has none.
  std::vector<std::vector<glm::vec3>> edgePolylines;
  bool solid = false; // bounds a closed volume; see FaceSelector::AddMesh
  std::shared_ptr<const mesh::Bvh> bvh; // see FaceSelector::AddMesh
  struct LocalFace {
    uint32_t firstVertex = 0;
    uint32_t vertexCount = 0;
    // Sum of the triangles' half cross products: a placement M carries it
    // to the world's sum exactly, times det(M) M^-T, whatever M is.
    glm::vec3 areaNormal{0.0f};
    glm::vec3 centre{0.0f}; // area-weighted, local
    float area = 0.0f;      // local
  };
  std::vector<LocalFace> faces;
  // The box over everything PICKABLE, triangles AND edge polylines. A mesh
  // can carry edges and no triangles -- the sketch and datum meshes do --
  // and bounding only the triangles gave those an empty box, which a prune
  // reads as "nothing here": every edge of such a mesh became unpickable.
  glm::vec3 boundsMin{0.0f}, boundsMax{0.0f};
  bool hasBounds = false;
};

// Which of two placements a pick takes when the ray meets both at the same
// depth -- two parts touching on a face both show, a flush panel on a
// bracket. Lower wins, compared member by member. Without it the tie went
// to whichever placement registered first, which on an assembly is the
// order its parts finished meshing: the same click picked a different part
// from one open to the next (docs/rendering/README.md#picking). An
// assembly sets the top-level occurrence, the leaf under it and the body;
// a part tab the body.
struct PickOrder {
  uint64_t occurrence = 0;
  uint64_t leaf = 0; // a stable key of the path below `occurrence`
  uint64_t body = 0;
  auto operator<=>(const PickOrder&) const = default;
};

class FaceSelector {
public:
  FaceSelector();
  ~FaceSelector();

  // Mesh management. triangleFaces maps each triangle to its B-Rep face id
  // (from CADShape::Mesh); if empty, every triangle is its own face.
  // edgePolylines (from CADShape::GenerateEdgePolylines) enables PickEdge;
  // its indices are the mesh's edgeIndex space.
  // `solid` says the mesh bounds a closed volume, which is what lets a pick
  // tell "the ray is inside this body where the section cuts" from "the ray
  // is in open air" -- an imported shell gets no inferred cap rather than a
  // phantom one in front of the part.
  //
  // `bvh`, a tree over the same triangles in the same order (a mesh body's,
  // mesh::Bvh), makes the pick walk it instead of every triangle. A body
  // hands one over past kPickBvhTriangles.
  //
  // This form builds a PickGeometry for the one mesh; a geometry placed more
  // than once is built once and handed to the other form.
  void AddMesh(uint32_t meshId, const std::vector<Vertex3D>& vertices,
               const std::vector<uint32_t>& indices,
               const std::vector<uint32_t>& triangleFaces = {},
               const glm::mat4& transform = glm::mat4(1.0f),
               const std::vector<std::vector<glm::vec3>>& edgePolylines = {},
               bool solid = false,
               std::shared_ptr<const mesh::Bvh> bvh = nullptr);
  // One placement of a shared geometry: the transform and what derives from
  // it, a few matrix operations. Null registers nothing.
  // `order` settles a tie in depth with another placement (PickOrder);
  // unset, it is the mesh id.
  void AddMesh(uint32_t meshId, std::shared_ptr<const PickGeometry> geometry,
               const glm::mat4& transform = glm::mat4(1.0f),
               std::optional<PickOrder> order = std::nullopt);
  // Two depths along one ray closer than this fraction of the larger are
  // one depth: two touching faces placed by different transforms land a
  // few float roundings apart, and which is nearer is then rounding, not
  // geometry.
  static constexpr float kPickTieRelative = 1e-5f;
  // The arguments of the first AddMesh, as the geometry it builds. Reads
  // nothing of a selector, so it runs on a worker with the mesh.
  static std::shared_ptr<const PickGeometry> BuildPickGeometry(
      const std::vector<Vertex3D>& vertices,
      const std::vector<uint32_t>& indices,
      const std::vector<uint32_t>& triangleFaces = {},
      const std::vector<std::vector<glm::vec3>>& edgePolylines = {},
      bool solid = false, std::shared_ptr<const mesh::Bvh> bvh = nullptr);
  // The geometry a mesh was registered with; null when there is no such
  // mesh. What lets a test see that placements share one.
  const PickGeometry* GeometryOf(uint32_t meshId) const;

  // Where a brute-force pick stops fitting the frame: it costs 15.7 ns a
  // triangle (measured, docs/rendering/README.md#picking) and
  // the hover pick runs every frame, so a quarter of a 60 Hz frame is
  // reached at this many triangles. Derived, not chosen.
  static constexpr double kBruteForcePickNsPerTriangle = 15.7;
  static constexpr size_t kPickBvhTriangles =
      size_t(0.25 * (1e9 / 60.0) / kBruteForcePickNsPerTriangle);
  void UpdateMeshTransform(uint32_t meshId, const glm::mat4& transform);
  void RemoveMesh(uint32_t meshId);
  void Clear();

  // The active section cuts, in world space ({xyz = normal, w = distance};
  // material is REMOVED where dot(n, p) > w, the same convention the shaders
  // use). Disabled (all-zero) slots are dropped. A pick then answers about
  // what is visible: nothing on the removed side is pickable, and where the
  // ray meets a plane inside a solid the answer is that body's section cap
  // (RayHit::cap). Pushed every frame by SyncDocumentRenderers, which is also
  // what registers the meshes -- so the picker cannot disagree with the
  // picture. Takes a span rather than render/ClipPlanes.h's array so cad/
  // keeps no dependency on render/, as Measure::SectionCaps does.
  void SetClipPlanes(std::span<const glm::vec4> planes);

  // Selection
  RayHit PickFace(const Ray& ray) const;
  // The edge nearest the ray within a small angular tolerance (~a few
  // pixels at any zoom), rejecting edges hidden behind a surface the same
  // ray hits first. Misses when no mesh carries edge polylines.
  //
  // That rejection needs the face hit, which the hover path has usually just
  // computed: pass it as `occluder` rather than paying for a second sweep.
  // The no-argument form picks one itself.
  EdgeHit PickEdge(const Ray& ray) const;
  EdgeHit PickEdge(const Ray& ray, const RayHit& occluder) const;
  Ray ScreenToWorldRay(float screenX, float screenY, int screenWidth,
                       int screenHeight, const Camera& camera) const;

  // Face access. The Face is in world space and is made when asked, so the
  // pointer is valid until the next call of the same function.
  const Face* GetSelectedFace() const;
  const Face* GetHoveredFace() const;
  void SetSelectedFace(uint32_t meshId, uint32_t faceIndex);
  void SetHoveredFace(uint32_t meshId, uint32_t faceIndex);
  void ClearSelection();
  void ClearHover();

  // Utility
  glm::vec3 GetFaceNormal(uint32_t meshId, uint32_t faceIndex) const;
  glm::vec3 GetFaceCenter(uint32_t meshId, uint32_t faceIndex) const;
  // Vertex range of a face within its mesh's vertex buffer (for highlight
  // rendering). Returns false if the face doesn't exist.
  bool GetFaceVertexRange(uint32_t meshId, uint32_t faceIndex,
                          uint32_t& firstVertex, uint32_t& vertexCount) const;
  // Every triangle of a face, in WORLD space, in the mesh's index order.
  // Returns false (visiting nothing) when the face does not exist. This is
  // what lets a caller draw something OVER a face -- a pressure field, a
  // support hatch -- rather than one glyph at its centre: the centre of a
  // curved or L-shaped face can lie off the face entirely.
  bool ForEachFaceTriangle(
      uint32_t meshId, uint32_t faceIndex,
      const std::function<void(const glm::vec3&, const glm::vec3&,
                               const glm::vec3&)>& fn) const;
  // World-space area of a face (mm^2); 0 when it does not exist.
  float GetFaceArea(uint32_t meshId, uint32_t faceIndex) const;

private:
  // One placement: the shared geometry, and what its transform derives.
  struct MeshData {
    uint32_t meshId;
    PickOrder order;
    std::shared_ptr<const PickGeometry> geo; // never null
    glm::mat4 transform = glm::mat4(1.0f);

    // Everything below is DERIVED from the transform and the geometry's box
    // by Place, which is the one place that runs when either changes.
    // Nothing else may set them.

    // World-space AABB: the local box's eight corners, placed. A pick tests
    // this first: a ray crosses one or two parts of an assembly and misses
    // the rest, and without it every mesh paid for every triangle whether
    // the ray came near it or not.
    glm::vec3 boundsMin{0.0f}, boundsMax{0.0f};
    bool hasBounds = false;

    // The ray goes into MESH space rather than the vertices into world
    // space: three mat4 x vec4 per triangle was about as expensive as the
    // intersection test it fed. `invTransform` carries the ray in;
    // `normalToWorld` carries the hit normal back out.
    glm::mat4 invTransform = glm::mat4(1.0f);
    // inverse-transpose, times sign(det). cross(Ma, Mb) = det(M) M^-T
    // cross(a, b), so a MIRRORED placement needs that sign or its faces
    // report inward-facing normals — and a normal is what orients a sketch
    // on a face.
    glm::mat3 normalToWorld{1.0f};
    // The placement keeps ratios of areas (rotation, mirror, uniform
    // scale), so an area-weighted centre places as a point.
    bool similarity = true;
  };

  // The placement-derived fields of `meshData` from its transform.
  static void Place(MeshData& meshData);
  // A face of a placement, in world space.
  static Face WorldFace(const MeshData& mesh, uint32_t faceIndex);
  const MeshData* Find(uint32_t meshId) const;

  // The kept interval [tEnter, tExit] along a ray: the clip planes are
  // half-spaces, and their intersection with a line is one interval. `enterN`
  // is the normal of the plane that set tEnter (the cap's own normal). False
  // when the ray is cut away along its whole length.
  bool KeptInterval(const Ray& ray, float& tEnter, float& tExit,
                    glm::vec3& enterN) const;
  // Is this world point on the removed side of any enabled plane?
  bool ClippedOut(const glm::vec3& p) const;

  // Does the ray meet this world-space AABB at all (slab test)?
  static bool RayHitsBounds(const Ray& ray, const glm::vec3& boundsMin,
                            const glm::vec3& boundsMax);

  // PickFace's sweep, without the memo.
  RayHit PickFaceUncached(const Ray& ray) const;

  // Ray-triangle intersection
  bool RayTriangleIntersect(const Ray& ray, const glm::vec3& v0,
                            const glm::vec3& v1, const glm::vec3& v2,
                            float& distance, glm::vec3& hitPoint) const;

  std::vector<std::unique_ptr<MeshData>> m_meshes;

  // The last PickFace and the ray it answered. The hover pick runs every
  // frame the cursor is over the viewport, and with the cursor and the
  // camera still it is the same ray against the same scene: on a 2009-
  // placement car that was 20 ms a frame for an answer already known
  // (docs/rendering/README.md#picking). Every change to what a pick reads
  // -- a mesh added, moved or removed, the clip planes -- forgets it.
  struct PickMemo {
    bool valid = false;
    Ray ray;
    RayHit hit;
  };
  mutable PickMemo m_pickMemo;

  // Enabled section planes only, world space. Empty is the ordinary case and
  // costs nothing: no interval, no test.
  std::vector<glm::vec4> m_clipPlanes;

  // Current selection state
  uint32_t m_selectedMeshId = 0;
  uint32_t m_selectedFaceIndex = 0;
  bool m_hasSelection = false;

  uint32_t m_hoveredMeshId = 0;
  uint32_t m_hoveredFaceIndex = 0;
  bool m_hasHover = false;
  // What GetSelectedFace / GetHoveredFace point at.
  mutable Face m_selectedFace{};
  mutable Face m_hoveredFace{};
};