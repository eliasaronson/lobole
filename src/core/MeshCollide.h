// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "cad/CADKernel.h"

#include <glm/glm.hpp>

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <utility>
#include <vector>

namespace mesh {
struct TriMesh;
class Bvh;
} // namespace mesh

// Do two placed solids overlap? Asked of TRIANGLES, not of the B-Rep
// (docs/inspect/README.md#mesh-mode).
//
// The exact answer is a boolean, and a boolean is what `interference` and
// `contact_report` do: correct, and the reason a 253-occurrence arm takes
// 23 s to sweep and a single pair of imported servos measured 100 s. That is
// the right price for a final verdict and the wrong one for a question asked
// over and over — a motion study sweeps every pair at every one of 48 crank
// angles, which at exact prices is twenty minutes for a slider and a piston.
//
// So this answers the same question approximately and fast — measured 10x on
// a bored plate swept past a pin, 689 ms to 68 ms over 64 poses, with every
// pose agreeing — and says which method answered. It NEVER reports a distance:
// a distance from triangles is a distance to the tessellation, not to the part,
// and reporting one would invite exactly the false precision this is not for.
// The contract is:
//
//   * overlapping — a triangle of A pierces one of B, or one is inside the
//               other. At this deflection that means the solids do too, to
//               within the deflection.
//   * touching — they meet only on a surface: a face seated on a face, which
//               exact mode calls touching too (Mesh::Classify below).
//   * clear — they do not meet. A pair separated by less than the deflection
//               may read either way; anything that must be certain re-runs
//               the exact test, which is what the motion study does on its
//               worst sample.
//
// Deflection is DERIVED from each body's own size (its bounding diagonal),
// so a 2 mm screw and a 2 m dock are meshed to the same relative fidelity
// and neither carries a millimetre constant that is wrong for the other. A
// caller that knows the gap it is deciding (a motion study's
// clash_deflection_mm) can ask for a finer one with Mesh::Build.
namespace collide {

// A triangle soup with an AABB tree over it, built once per shape and reused
// for every pair: the tree is in the coordinates the shape was meshed in,
// and a query transforms boxes and triangles rather than the geometry.
class Mesh {
public:
  // Builds from `shape`, tessellated at `deflectionMm`. 0 derives it from
  // the shape's own size -- 0.2% of its bounding diagonal, the triangulation
  // the renderer already holds, so it costs nothing new. A stated deflection
  // is meshed on a COPY of the shape: a finer triangulation written into the
  // document's shape would become the one every renderer and export reads
  // (CADShape::GenerateMeshDetached). Empty when the shape has no triangles.
  static std::shared_ptr<const Mesh> Build(const CADShape& shape,
                                           double deflectionMm = 0.0);
  // A MESH BODY's own triangles (docs/inspect/README.md#mesh-bodies), at
  // deflection 0: they are its geometry. One not Closed() is OPEN (a scan
  // with holes): it bounds no volume, so it Contains nothing, and a pair
  // with it is touching where it seats on the other and overlapping where
  // its triangles pierce the other's.
  static std::shared_ptr<const Mesh> FromTriangles(const mesh::TriMesh& m);
  // What a mesh is made of, and a mesh of it again: every query answers as
  // the one it was read off does, to the bit. How a routing problem is kept
  // in a file (core/RouteProblem.h).
  struct Raw {
    std::vector<glm::dvec3> corners; // three a triangle
    std::vector<uint32_t> faces;     // one a triangle
    std::vector<uint8_t> inner;      // one a triangle (Tri::inner)
    std::vector<uint8_t> planeFaces; // one a B-Rep face; empty: no plane
    double deflection = 0.0;
    bool open = false;
  };
  [[nodiscard]] Raw ToRaw() const;
  static std::shared_ptr<const Mesh> FromRaw(const Raw& raw);
  [[nodiscard]] bool Open() const { return m_open; }
  // These triangles welded into one indexed mesh, adjacency built (a
  // B-Rep's tessellation is a block of vertices a face), on first use:
  // what a mesh boolean takes. Closed() when the tessellation closes.
  [[nodiscard]] std::shared_ptr<const mesh::TriMesh> Welded() const;

  [[nodiscard]] bool Empty() const { return m_tris.empty(); }
  [[nodiscard]] size_t TriangleCount() const { return m_tris.size(); }
  // The deflection this was actually meshed at, in millimetres — reported so
  // a caller can say how close "clear" was decided.
  [[nodiscard]] double Deflection() const { return m_deflection; }
  [[nodiscard]] const glm::dvec3& Min() const { return m_min; }
  [[nodiscard]] const glm::dvec3& Max() const { return m_max; }

  // How this mesh, placed by `xfA`, meets `other` placed by `xfB`
  // (docs/inspect/README.md#touching-is-not-a-clash):
  //   * Clear       -- no triangle of one meets one of the other, and
  //                    neither is inside the other;
  //   * Touching    -- triangles meet, but only on a surface: in every
  //                    pair that meets, one triangle lies on one side of
  //                    the other's plane (to the mesh's float noise), and
  //                    a point a micron inside either surface at a spread
  //                    of those meetings is outside the other solid. Two
  //                    blocks face to face, a part seated on a shoulder:
  //                    what exact mode calls touching (volume 0);
  //   * Overlapping -- a triangle pierces another, by however little, or
  //                    one solid is in the other.
  // Coplanar triangles always meet under the separating-axis test, so
  // without the middle answer every face-to-face contact was a clash.
  enum class Contact { Clear, Touching, Overlapping };
  [[nodiscard]] Contact Classify(const glm::dmat4& xfA, const Mesh& other,
                                 const glm::dmat4& xfB) const;
  // Classify(...) == Overlapping: touching is not overlapping.
  [[nodiscard]] bool Overlaps(const glm::dmat4& xfA, const Mesh& other,
                              const glm::dmat4& xfB) const;

  // How far apart they are, and WHICH B-Rep faces are within `slack` of that.
  //
  // The distance is to the tessellations, so it is the part's distance to
  // within the deflection and this module still refuses to hand it out as a
  // measurement (see the header note). The faces are what it is for: they
  // narrow an exact B-Rep query from every face against every other one to
  // the two or three that can hold the answer, which is the difference
  // between 55 s and a few milliseconds on two lofted propellers.
  struct FacePair {
    uint32_t a = 0, b = 0;
    double distance = 0.0; // between their TRIANGLES
  };
  struct Near {
    double distance = 0.0; // 0 when they intersect
    // The face pairs within `slack` of it, NEAREST FIRST. Pairs, not two
    // sets of faces: fifteen faces a side is 225 combinations to ask an
    // exact query about, and only about twenty of them were ever close.
    std::vector<FacePair> pairs;
  };
  [[nodiscard]] Near Nearest(const glm::dmat4& xfA, const Mesh& other,
                             const glm::dmat4& xfB, double slack) const;
  // Nearest's two passes apart, for a caller that decides how far to look
  // after the distance is known (the attachment check,
  // docs/assemblies/README.md#joints-and-attachment): the distance alone and
  // the one face pair it was found on; and every face pair whose triangles
  // come within a fixed `cutoff`, nearest first. Collecting at a slack of
  // two deflections of a metre-long tube was most of a car's check.
  // `below`: only a distance under it is looked for -- the walk prunes at
  // it from the start, and answers infinity when nothing is nearer.
  // `seed`: the triangle pair found nearest last time (a nearby pose of the
  // same two meshes), tried first as a distance this pose attains, and
  // updated to this pose's nearest -- a motion study's samples each start
  // from the last one's answer.
  struct TriSeed {
    bool valid = false;
    uint32_t a = 0, b = 0; // triangle indices, this mesh's and other's
  };
  [[nodiscard]] FacePair
  Closest(const glm::dmat4& xfA, const Mesh& other, const glm::dmat4& xfB,
          double below = std::numeric_limits<double>::infinity(),
          TriSeed* seed = nullptr) const;
  // Of two meshes no triangles of which cross (Closest found more than 0),
  // whether one lies inside the other: all of Overlaps there is left to ask.
  [[nodiscard]] bool OneInsideOther(const glm::dmat4& xfA, const Mesh& other,
                                    const glm::dmat4& xfB) const;
  [[nodiscard]] std::vector<FacePair> PairsWithin(const glm::dmat4& xfA,
                                                  const Mesh& other,
                                                  const glm::dmat4& xfB,
                                                  double cutoff) const;
  // Whether any triangle pair comes within `cutoff`, and the first found
  // (nearer boxes first): what "within this much?" asks, stopping at the
  // first yes and pruning at the cut-off from the start -- where Closest,
  // minimising from infinity, walked a bearing against a tube box by box.
  [[nodiscard]] std::optional<FacePair> AnyWithin(const glm::dmat4& xfA,
                                                  const Mesh& other,
                                                  const glm::dmat4& xfB,
                                                  double cutoff) const;

  // How far `point` (in this mesh's local frame) is from the nearest
  // triangle; only a distance under `below` is looked for (infinity when
  // none is).
  [[nodiscard]] double
  DistanceTo(const glm::dvec3& point,
             double below = std::numeric_limits<double>::infinity()) const;

  // The least over the triangles of their distance to `point` less what
  // each may be off its surface: a triangle of a PLANE whose nearest point
  // is inside it lies on its face (to the floats the vertices are kept in),
  // every other the mesh's deflection. What a clearance to a body can
  // claim: a flat panel meshes exactly, and the whole body's deflection
  // taken off a gap to it read a hose 0.7 mm over a 2 m undertray as 3 mm
  // into it. `upper` bounds the answer from above (DistanceTo's, which it
  // never exceeds); a body with no plane answers DistanceTo less the
  // deflection.
  [[nodiscard]] double DistanceLessDeflection(const glm::dvec3& point,
                                              double upper) const;
  [[nodiscard]] bool HasPlanes() const { return !m_planeFace.empty(); }

  // The nearest point of the triangles to `point` (in this mesh's local
  // frame) and how far it is: DistanceTo's walk, keeping where. Only a point
  // nearer than `below` is looked for; `found` false when none is. What a
  // route's clearance steers by (core/RouteField.h): the direction from that
  // point to `point` is out of the body, or into it from inside.
  //
  // `face` is the B-Rep face (0-based) of the triangle the point is on and
  // `normal` that triangle's unit normal, turned toward `point`. `crease`:
  // the point is where triangles meet whose normals differ by more than
  // kCreaseDeg -- an edge or corner of the body rather than a face, which a
  // flat seat cannot stand on (core/RouteSites.h).
  static constexpr double kCreaseDeg = 30.0;
  struct PointHit {
    bool found = false;
    glm::dvec3 point{0.0};
    double distance = std::numeric_limits<double>::infinity();
    uint32_t face = 0;
    glm::dvec3 normal{0.0};
    bool crease = false;
  };
  [[nodiscard]] PointHit
  ClosestTo(const glm::dvec3& point,
            double below = std::numeric_limits<double>::infinity()) const;

  // Is `point` (in this mesh's local frame) inside the closed surface? A ray
  // parity count, so a body wholly inside another still counts as a clash
  // even though no triangle of theirs crosses.
  [[nodiscard]] bool Contains(const glm::dvec3& point) const;

  // These triangles as a mesh::Bvh, in the same frame, built on first use:
  // what a gap to a MESH BODY is measured with (MeshBodyDistance, below).
  [[nodiscard]] std::shared_ptr<const mesh::Bvh> Tree() const;

  // Segment-mesh intersection in this mesh's local frame (`t` in [0, 1] from
  // `p` to `q`), read-only and thread-safe once built.
  struct RayHit {
    bool hit = false;
    double t = 0.0;        // along p -> q, in [0, 1]
    uint32_t face = 0;     // B-Rep face index (0-based)
    uint32_t triangle = 0; // triangle index in m_tris
    glm::dvec3 point{0.0}; // in this mesh's local frame
  };
  [[nodiscard]] RayHit Segment(const glm::dvec3& p, const glm::dvec3& q) const;
  [[nodiscard]] bool AnyHit(const glm::dvec3& p, const glm::dvec3& q) const;
  [[nodiscard]] std::vector<RayHit> SegmentAll(const glm::dvec3& p,
                                               const glm::dvec3& q) const;
  // Whether a hit lies within `radius` of a face's boundary or grazes a
  // curved face's silhouette (so the B-Rep surface may differ from the chord).
  [[nodiscard]] bool IsGrazeHit(const RayHit& hit, const glm::dvec3& p,
                                const glm::dvec3& q, double radius) const;
  // Appends every B-Rep face index whose triangles come within `radius` of
  // segment [p, q] (deduplicated). Returns true if any do.
  [[nodiscard]] bool SegmentNearFaces(const glm::dvec3& p, const glm::dvec3& q,
                                      double radius,
                                      std::vector<uint32_t>& faces) const;

private:
  struct Tri {
    glm::dvec3 a, b, c;
    glm::dvec3 lo, hi;
    uint32_t face = 0; // the B-Rep face it was tessellated from
    // Bit k: edge k (ab, bc, ca) is shared with another triangle of its own
    // face, so not a chord of the face's boundary.
    uint8_t inner = 0;
    // Its unit normal, rounded to float (zero for a sliver whose normal the
    // doubles do not fix): DistanceTo's plane bound, which skips a triangle
    // whose plane alone is further than the nearest so far.
    glm::vec3 n{0.0f};
  };
  struct Node {
    glm::dvec3 lo{0.0}, hi{0.0};
    uint32_t start = 0, count = 0; // leaf range into m_order
    uint32_t left = 0, right = 0;  // 0 = none (the root is never a child)
  };

  // A triangle's box and plane normal from its corners.
  static void Finish(Tri& t);
  // The box, the float noise and the tree over m_tris.
  void FinishAll();
  uint32_t BuildNode(uint32_t start, uint32_t count, int depth);
  // The triangle pairs that meet: `deep` set (and the walk stopped) by the
  // first that meets other than on a surface (to `tolerance`, the float
  // noise), the rest collected in `shallow` (indices into m_tris /
  // other.m_tris), up to a cap.
  struct Meeting {
    double tolerance = 0.0;
    bool deep = false;
    std::vector<std::pair<uint32_t, uint32_t>> shallow;
    size_t shallowSeen = 0;
  };
  bool InsideAt(const glm::dmat4& bToA, const Mesh& other) const;
  void Descend(uint32_t nodeA, const Mesh& other, uint32_t nodeB,
               const glm::dmat4& bToA, Meeting& meet) const;
  // One recursion, two jobs: with `faces` null it MINIMISES (pruning against
  // the best found so far, which shrinks); with `faces` it COLLECTS every
  // face pair within the fixed `limit`.
  bool Any(uint32_t nodeA, const Mesh& other, uint32_t nodeB,
           const glm::dmat4& bToA, double limit2, FacePair& out) const;
  // `at`, minimising, receives the face pair the best was found on.
  void Walk(uint32_t nodeA, const Mesh& other, uint32_t nodeB,
            const glm::dmat4& bToA, double limit2, double& best2,
            std::map<std::pair<uint32_t, uint32_t>, double>* pairs,
            std::pair<uint32_t, uint32_t>* at = nullptr,
            std::pair<uint32_t, uint32_t>* tris = nullptr) const;

  // A grid of the triangles by the cells they pass through, for DistanceTo
  // within a bound (docs/assemblies/routing.md#clearance). A tree of
  // boxes serves a point badly where the triangles are long slivers -- the
  // sides of a frame's tubes, each triangle's box the whole tube's when the
  // tube runs diagonally -- and the clearance asks millions of such points:
  // the grid holds a sliver only in the cells it crosses. Made on first
  // use, for a mesh large enough to need it.
  struct PointGrid {
    glm::dvec3 origin{0.0};
    double cell = 0.0;
    int nx = 0, ny = 0, nz = 0;
    std::vector<uint32_t> start; // per cell, into `tris` (one more at end)
    std::vector<uint32_t> tris;
    // Beside each entry its triangle's box in floats, rounded outward (so
    // never nearer the point than the triangle): read in the cell's order,
    // it settles most entries without the triangle being fetched.
    std::vector<std::array<float, 6>> boxes;
  };
  const PointGrid* Grid() const;
  // Whether the bounded walk over the grid answered (false: too many cells
  // for the bound; the tree answers).
  bool GridDistance(const glm::dvec3& point, double margin,
                    double& best2) const;
  mutable std::once_flag m_gridOnce;
  mutable std::unique_ptr<PointGrid> m_grid;
  // The grid once made, for Contains, which uses it where a distance query
  // has made it and never makes one itself: a clash check asks a body once.
  mutable std::atomic<const PointGrid*> m_gridMade{nullptr};
  mutable std::once_flag m_treeOnce;
  mutable std::shared_ptr<const mesh::Bvh> m_tree;

  std::vector<Tri> m_tris;
  std::vector<uint32_t> m_order;
  std::vector<Node> m_nodes;
  glm::dvec3 m_min{0.0}, m_max{0.0};
  // The middle of the box and half its diagonal: what bounds how far a
  // point is from any vertex (DistanceTo's margin on the plane bound).
  glm::dvec3 m_centre{0.0};
  double m_halfDiagonal = 0.0;
  double m_deflection = 0.0;
  bool m_open = false; // FromTriangles of a mesh that does not close
  mutable std::once_flag m_weldOnce;
  mutable std::shared_ptr<const mesh::TriMesh> m_welded;
  // Per B-Rep face (Tri::face), whether it is a plane; empty when none is.
  std::vector<uint8_t> m_planeFace;
  // How far a plane's triangle may sit off it: its vertices are floats.
  double m_planeEps = 0.0;
};

// The result of one pair test.
struct Result {
  bool intersects = false; // Overlapping (Mesh::Classify)
  bool touching = false;   // Touching: meets on the surface only
  double deflection = 0.0; // the coarser of the two meshes', mm
};

// What a pair's mesh distance says, and how coarsely.
struct Gap {
  bool known = false;      // false when either shape has no triangles
  double distance = 0.0;   // to the TESSELLATIONS, +/- `tolerance`
  double deflection = 0.0; // the coarser of the two meshes', mm
  // What |mesh - exact| is actually bounded by: the SUM, not the coarser.
  // Each tessellation lies within its own deflection of its surface and the
  // two errors can point opposite ways, so a caller deciding "is there
  // 2 mm of clearance" has to subtract both.
  double tolerance = 0.0;
  std::vector<Mesh::FacePair> pairs;
};

// The same, from shapes, through the same cache. `slackDeflections` widens
// the face-pair net in multiples of the deflection: a caller refining the
// answer exactly needs at least TWO, since the tessellation can be that
// much nearer or further than the surface it stands for.
Gap Nearest(const CADShape& a, const glm::dmat4& xfA, const CADShape& b,
            const glm::dmat4& xfB, double slackDeflections);

// The distance alone, through the same cache: no face pairs collected, and
// only a distance under `below` looked for (infinity when none is) -- what
// a clearance over a motion study's samples asks, each sample pruned at
// the smallest gap found so far.
Gap Distance(const CADShape& a, const glm::dmat4& xfA, const CADShape& b,
             const glm::dmat4& xfB,
             double below = std::numeric_limits<double>::infinity(),
             Mesh::TriSeed* seed = nullptr);

// One side of a gap that may be a MESH BODY
// (docs/inspect/README.md#mesh-bodies): a B-Rep `shape`, or a mesh body's
// own triangles.
struct Side {
  const CADShape* shape = nullptr;
  std::shared_ptr<const mesh::TriMesh> mesh;
};

// The collision mesh of a side: a mesh body's own (Mesh::FromTriangles,
// kept while its triangles live, so every pair and sample asks one tree),
// or a B-Rep's -- the shared cache's when it holds one, else meshed on a
// COPY at the derived deflection and filed there (Adopt), so a worker
// never writes a triangulation onto a shape another worker reads. Null
// when the side has neither.
std::shared_ptr<const Mesh> MeshOf(const Side& side);

// Overlap(), for sides that may be mesh bodies (MeshOf).
Result Overlap(const Side& a, const glm::dmat4& xfA, const Side& b,
               const glm::dmat4& xfB);

// The gap between two placed sides, at least one a mesh body: MeshBvh's
// distance between the triangles (what `measure` reads between a mesh body
// and anything else), a B-Rep side being the shared cache's tessellation of
// it. A side wholly inside the other reads 0, as triangles that meet do: the
// winding number says so of a mesh body, the ray parity of a B-Rep's
// tessellation. `tolerance` is the B-Rep side's deflection: a mesh body's
// triangles are its geometry, so two mesh bodies measure exactly. `known`
// is false when a side has no triangles. Builds a missing B-Rep mesh, as the
// cache's other callers do.
Gap MeshBodyDistance(const Side& a, const glm::dmat4& xfA, const Side& b,
                     const glm::dmat4& xfB);

// Whether two shapes may come within `margin`, off their cached meshes: some
// triangle pair within `margin` plus both deflections (`within`), found by a
// walk that stops at the first such pair and prunes every box further than
// that, so it answers sooner than the distance it does not ask for. Not
// within PROVES the surfaces further apart than `margin`. `known` is false
// when either shape has no triangles.
struct Reach {
  bool known = false;
  bool within = false;
  double deflection = 0.0; // the coarser of the two meshes', mm
  double tolerance = 0.0;  // the two deflections summed, as Gap's
};
Reach Within(const CADShape& a, const glm::dmat4& xfA, const CADShape& b,
             const glm::dmat4& xfB, double margin);

// Whether any triangle pair of the two cached meshes comes within both
// deflections plus `margin`: false PROVES the surfaces further apart than
// `margin`. Stops at the first pair it finds, so a close pair answers at
// once (MeshesProveApart's question, asked of every named interference).
// True when either shape has no triangles: nothing is proven.
bool WithinTolerance(const CADShape& a, const glm::dmat4& xfA,
                     const CADShape& b, const glm::dmat4& xfB, double margin);

// Convenience: build (or reuse) meshes for two shapes and test them.
// Cached by CADShape::PlacementId — geometry AND placement, because a rigid
// Transformed() shares the underlying shape — so a sweep over N occurrences
// meshes each placed body once rather than once per pair.
Result Overlap(const CADShape& a, const glm::dmat4& xfA, const CADShape& b,
               const glm::dmat4& xfB);

// Builds (or finds) `shape`'s cached mesh now. A sweep calls it for every
// body, single-threaded, before its workers start: building a mesh writes a
// triangulation onto the shape's TShape, and a worker running extrema or a
// boolean on that shape must not meet a mesher (core/Parallel.h).
void Warm(const CADShape& shape);
// Warm for many shapes at once, on every core: the meshes Warm would build
// one after another, in the cache when it returns. Shapes that share
// topology (two placements of one part, bodies holding a common face or
// edge) are meshed by ONE worker, in the order given, so no two meshers
// ever write to one TShape and each shape meets the triangulation its
// predecessors left exactly as a one-thread pass leaves it. The cache is
// locked throughout, as it is across one build. Call it where Warm is
// called: before the workers that read the shapes start
// (docs/inspect/README.md#a-sweep-meshes-its-bodies-side-by-side).
// `stop`, when given, is asked before each shape, on the workers: once it
// answers true no further mesh is started, and the shapes left are meshed by
// whoever asks for them, as before (a sweep past its deadline asks no more).
void WarmAll(const std::vector<const CADShape*>& shapes,
             const std::function<bool()>& stop = {});
// WarmAll for a worker, while the frame may draw, mesh or edit the parts.
// ShapeCopies: a deep copy, its triangulation with it, of each shape the
// cache has no mesh of, by PlacementId. MAIN THREAD: the copy reads what a
// frame's mesher writes. WarmOnCopies meshes the copy of each shape still
// without a mesh and files it under the shape, the cache locked only to look
// and to file; a shape the cache let go since is copied there. Two workers
// asking at once mesh a shape once.
struct ShapeCopies {
  std::unordered_map<uint64_t, CADShape> of;
};
void CopyUnmeshed(const std::vector<const CADShape*>& shapes, ShapeCopies& out);
void WarmOnCopies(const std::vector<const CADShape*>& shapes,
                  const ShapeCopies& copies);
// The shared cache's mesh of `shape` (built now when it has none), for a
// caller that asks it about points (DistanceTo, Contains): a route's
// clearance (core/RouteMotion.h). Single-threaded, as Warm.
std::shared_ptr<const Mesh> Cached(const CADShape& shape);

// The shared cache's mesh of `shape`, or nullptr: never builds one.
std::shared_ptr<const Mesh> Find(const CADShape& shape);
// Files `mesh`, built elsewhere (on a worker, from a deep copy of `shape`
// at its location: CADShape::DetachedUnlocated + LocatedLike), as
// `shape`'s, unless it has one already: what a job that meshed copies off
// the frame hands back, so the next solve on the frame finds it.
void Adopt(const CADShape& shape, std::shared_ptr<const Mesh> mesh);

// Drops `shape`'s cached mesh. For a caller that meshed its own short-lived
// copies (an async contact_report's): the cache keys on the TShape's
// address, and a copy freed with its entry still cached would hand that
// mesh to whatever shape is allocated there next.
void Forget(const CADShape& shape);

// The walk's own work, for its tests
// (docs/inspect/README.md#a-triangle-beyond-the-others-plane).
namespace testing {
// How many triangle pairs the distance walks have measured in this process.
uint64_t TriangleTests();
// false: every triangle pair whose boxes are within the cut-off is
// measured, as before a plane passed over the ones beyond it. No answer may
// depend on it.
void PlaneBound(bool on);
// How many triangles (a planar face's boundary edges) Mesh::SegmentNearFaces
// has measured in this process, and the same switch for the ones it passes
// over seen along the line (docs/inspect/README.md#the-faces-near-a-line).
uint64_t NearTests();
void NearBound(bool on);
} // namespace testing

// The shared cache's current size, and a way to drop it (a document closing,
// or a test that wants a cold measurement).
size_t CacheSize();
void ClearCache();
// Drops every entry the cache alone keeps alive: a shape nobody else holds
// can never be asked about again. Each entry holds its shape, so after a
// project closes they held every body of it, B-rep and triangulation, until
// the cache next doubled (docs/architecture.md#a-closed-project-is-let-go).
// `alsoHeld` says how many handles other memos hold on each TShape (the
// volume and box memos', CADShape::MemoHeldShapes), so two memos holding one
// shape do not keep it for each other. Returns how many went.
size_t ForgetUnheld(const CADShape::HeldCounts& alsoHeld);
// How many of its entries hold each TShape, for the other memos' prune.
CADShape::HeldCounts HeldShapes();

} // namespace collide
