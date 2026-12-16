// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/AssemblySolve.h"
#include "core/Feature.h"
#include "core/MeshCollide.h"
#include "core/mesh/MeshBvh.h"

#include <TopoDS_Face.hxx>
#include <glm/glm.hpp>

#include <cstddef>
#include <cstdint>
#include <expected>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

class AssemblyDocument;

// Straight-line visibility and ray casting through a flattened assembly
// (docs/inspect/README.md#line-of-sight).
//
// Every placed body is tested against its cached triangle tree (collide::Mesh
// for B-Rep bodies, mesh::Bvh for mesh bodies), warmed single-threaded on
// Scene::Build so any number of threads may cast in parallel. A segment that
// passes within a body's tessellation deflection without crossing it, or
// crosses within it of a face boundary or curved silhouette, is a GRAZE and
// is settled against the B-Rep faces on private copies
// (core/FaceLine.h).
class FaceLine;

namespace sight {

// A reference to a placed body in the scene.
struct BodyTarget {
  std::vector<uint64_t> idChain;
  std::optional<size_t> bodyIndex;
};

// A sample point on a surface (hasNormal=true) or a bare space point
// (hasNormal=false).
struct SurfaceSample {
  glm::dvec3 pos{0.0};
  glm::dvec3 normal{0.0};
  bool hasNormal = false;
  double deflection = 0.0;
  size_t itemIndex = 0;
};

struct ClipPlane {
  glm::dvec3 origin{0.0};
  glm::dvec3 normal{0.0, 0.0, 1.0};
};

// One resolved geometry or point region (a union of regions is a list of
// these).
struct ResolvedRegion {
  bool isPoints = false;
  std::vector<glm::dvec3> points;
  struct LeafFilter {
    size_t itemIndex = 0;
    std::vector<uint32_t> faceIndices; // empty = whole body
    bool filterFaces = false;
  };
  std::vector<LeafFilter> leaves;
  std::optional<ClipPlane> clip;
  std::string label;
};

struct RayQuery {
  glm::dvec3 origin{0.0};
  glm::dvec3 direction{0.0, 0.0, 1.0}; // unit vector
  double maxDistanceMm = 0.0;          // <= 0: across the scene
  bool all = false;
  std::vector<size_t> ignoreItems;
};

struct RayCrossing {
  std::string occurrence; // occurrence path ("Gangway/Board 03" or "Post")
  std::string body;
  std::string element; // face element name (or mesh element name)
  glm::dvec3 point{0.0};
  double distanceMm = 0.0;
};

struct RayResult {
  glm::dvec3 origin{0.0};
  glm::dvec3 direction{0.0};
  bool hit = false;
  std::vector<RayCrossing> hits;
};

enum class SightExpect { Clear, Blocked };

struct SightGroupInput {
  std::optional<std::string> name;
  std::vector<glm::dvec3> points;
  std::vector<size_t> ignoreItems;
};

struct SightQuery {
  bool hasGroups = false;
  std::vector<SurfaceSample> fromSamples;
  std::vector<SightGroupInput> fromGroups;
  std::vector<SurfaceSample> toSamples;
  bool toIsGeometry = false;
  SightExpect expect = SightExpect::Clear;
  std::vector<size_t> byItems;
  // A `by` item listed here blocks only with its matter on the kept side
  // (dot(p - origin, normal) >= 0) of every plane: a line blocks when the
  // stretch of it inside the item's mesh overlaps that region. A cable's
  // piece inside a grommet's bore, the rest of its run not counted.
  // Answered on the mesh alone (no B-Rep graze refinement): a convex
  // face's chords lie inside it, so the mesh never blocks a line the true
  // surface lets through.
  std::map<size_t, std::vector<ClipPlane>> byClips;
  std::vector<size_t> ignoreItems;
  double spacingMm = 0.0;
  double deflectionMm = 0.0;
};

struct SightBlocker {
  std::string occurrence;
  std::string body;
  size_t lines = 0;
};

struct SightPointSummary {
  glm::dvec3 point{0.0};
  bool holds = false;
  double fraction = 0.0;
  std::vector<SightBlocker> blockedBy;
};

struct SightGroupSummary {
  size_t index = 0;
  std::optional<std::string> name;
  bool holds = false;
  double fraction = 0.0;
  std::vector<SightBlocker> blockedBy;
};

struct SightLineRecord {
  glm::dvec3 from{0.0};
  glm::dvec3 to{0.0};
  bool blocked = false;
  std::optional<std::string> occurrence;
  std::optional<std::string> body;
  std::optional<glm::dvec3> hit;
};

struct SightResult {
  size_t lines = 0;
  size_t failing = 0;
  size_t refined = 0;
  double spacingMm = 0.0;
  size_t fromSamples = 0;
  size_t toSamples = 0;
  double deflectionMm = 0.0;
  bool sampled = true;
  std::vector<SightPointSummary> points; // populated when !hasGroups
  std::vector<SightGroupSummary> groups; // populated when hasGroups
  std::vector<SightBlocker> blockedBy;
  std::vector<SightLineRecord> worst;
};

// The exact ray intersectors a graze is settled with, one face each, lent to
// one worker at a time and kept for the next graze on that face: building one
// classifies the face's outline, which costs far more than a ray. Keyed by the
// face itself, never by its place in a scene (an index named another scene's
// face once, and a cylinder grown since was checked at its old radius); each
// works on its own copy of the face.
class FaceIntersectors {
public:
  // The store alive now, or a new one: an evaluation holds it while it
  // settles its grazes, and a requirement check holds it over all of its
  // rows, so they share it (docs/inspect/README.md#line-of-sight).
  static std::shared_ptr<FaceIntersectors> Hold();
  ~FaceIntersectors();
  FaceIntersectors(const FaceIntersectors&) = delete;
  FaceIntersectors& operator=(const FaceIntersectors&) = delete;

  class Loan {
  public:
    Loan(FaceIntersectors& store, const TopoDS_Face& face,
         std::unique_ptr<FaceLine> inter);
    ~Loan();
    Loan(const Loan&) = delete;
    Loan& operator=(const Loan&) = delete;
    FaceLine* operator->() const { return m_inter.get(); }

  private:
    FaceIntersectors& m_store;
    const TopoDS_Face& m_face;
    std::unique_ptr<FaceLine> m_inter;
  };
  // `face` outlives the loan. Any thread.
  [[nodiscard]] Loan Borrow(const TopoDS_Face& face);

  // How many have been built in this process: what a test counts.
  [[nodiscard]] static uint64_t Built();

private:
  FaceIntersectors();
  static constexpr size_t kKept = 30000;
  struct State;
  std::unique_ptr<State> m_state;
};

class Scene {
public:
  struct Item {
    size_t index = 0;
    std::vector<uint64_t> idChain;
    std::string occurrencePath;
    std::string idPath;
    std::string bodyName;
    size_t bodyIndex = 0;
    uint64_t createdBy = 0;
    bool isReference = false;
    bool partIsReference = false;
    Body body;
    glm::dmat4 world{1.0};
    glm::dmat4 invWorld{1.0};
    glm::dmat3 normalMatrix{1.0};
    glm::dvec3 lo{0.0}, hi{0.0};
    std::shared_ptr<const collide::Mesh> collideMesh;
    std::shared_ptr<const mesh::Bvh> meshBvh;
    double deflection = 0.0;
    // Lazily extracted (single-threaded before Phase 2 workers start) only for
    // items whose B-Rep faces are actually grazed.
    mutable std::vector<TopoDS_Face> bRepFaces;
    mutable bool bRepFacesExtracted = false;
  };

  static std::expected<Scene, std::string>
  Build(const AssemblyDocument& top, const assembly::PartResolver& parts,
        const assembly::AssemblyResolver& assemblies);
  static Scene Build(const std::vector<assembly::FlatInstance>& flat);

  [[nodiscard]] const std::vector<Item>& Items() const { return m_items; }
  [[nodiscard]] double MaxDeflection() const { return m_maxDeflection; }
  [[nodiscard]] bool Empty() const { return m_bvhItems.empty(); }

  // Resolves an occurrence id, name, or path ("Gangway/Board 03" or "2/17")
  // against `top`.
  static std::expected<std::vector<uint64_t>, std::string> ResolveOccurrence(
      const AssemblyDocument& top, const assembly::PartResolver& parts,
      const assembly::AssemblyResolver& assemblies, const std::string& ref);
  static std::expected<std::vector<uint64_t>, std::string>
  ResolveOccurrenceId(const AssemblyDocument& top, uint64_t id);

  // Item indices matching an occurrence chain, optionally filtered by body
  // names or 0-based body indices. `allowReference`: true when bodies are
  // named explicitly (or when a single reference-part leaf is named).
  [[nodiscard]] std::expected<std::vector<size_t>, std::string>
  ResolveItems(const std::vector<uint64_t>& chain,
               const std::vector<std::string>& bodyNames,
               const std::vector<size_t>& bodyIndices, bool hasBodyFilter,
               bool allowReference, const std::string& label) const;

  // Resolves a face list [{featureId, element}] under `chain`.
  [[nodiscard]] std::expected<std::vector<ResolvedRegion::LeafFilter>,
                              std::string>
  ResolveFaces(const std::vector<uint64_t>& chain,
               const std::vector<ElementRef>& faces,
               const std::string& label) const;

  // Samples a union of resolved regions into `SurfaceSample`s. If
  // `spacingMm <= 0`, derives spacing from the union's clipped geometry box.
  // Returns the spacing actually used (0 if only points).
  [[nodiscard]] std::expected<double, std::string>
  SampleRegions(const std::vector<ResolvedRegion>& regions, double spacingMm,
                std::vector<SurfaceSample>& outSamples) const;

  // Casts one ray or many rays in parallel.
  [[nodiscard]] RayResult CastRay(const RayQuery& query) const;
  [[nodiscard]] std::vector<RayResult>
  CastRays(const std::vector<RayQuery>& queries) const;

  // Evenly distributed unit directions over the sphere (Fibonacci lattice).
  [[nodiscard]] static std::vector<glm::dvec3> SphereDirections(size_t count);

  // Evaluates line_of_sight over `query`.
  [[nodiscard]] std::expected<SightResult, std::string>
  EvaluateLineOfSight(const SightQuery& query) const;

  // Gives every B-Rep item a deep copy of its shape -- one copy per shape
  // across every scene sharing `memo` -- so a worker evaluating the scene
  // reads no topology the document's thread may write (a boolean writes
  // its arguments' p-curves). The warmed meshes stay as they are. Call
  // before the first evaluation.
  void DetachShapes(std::unordered_map<const void*, CADShape>& memo);

private:
  struct Node {
    glm::dvec3 lo{0.0}, hi{0.0};
    double maxDeflection = 0.0;
    uint32_t start = 0, count = 0;
    uint32_t left = 0, right = 0;
  };

  void BuildBvh();
  uint32_t BuildNode(uint32_t start, uint32_t count, int depth);
  void EnsureFaces(size_t itemIndex) const;

  std::vector<Item> m_items;
  std::vector<size_t> m_bvhItems; // indices of active non-reference items
  std::vector<Node> m_nodes;
  glm::dvec3 m_sceneLo{0.0}, m_sceneHi{0.0};
  double m_maxDeflection = 0.0;
};

// How many graze face searches (a segment's faces near an item it passed
// within its deflection) EvaluateLineOfSight has made in this process: what
// a test counts to show the walk searches only the grazes it keeps.
[[nodiscard]] uint64_t GrazeSearches();

} // namespace sight
