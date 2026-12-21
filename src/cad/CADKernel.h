// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#ifdef HAVE_OPENCASCADE

#include <OSD.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Solid.hxx>
#include <glm/glm.hpp>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace cad {
struct Integral;
}

namespace mesh {
struct Recognition; // core/mesh/Segment.h
struct TriMesh;     // core/mesh/TriMesh.h
} // namespace mesh

// Turn OCC's SIGSEGV and friends into catchable Standard_Failure exceptions.
// Floating-point traps stay unarmed. Call it on every thread that runs such an
// algorithm (the mesher's pool arms every worker, ui/TessellationCache.cpp):
// on Windows the arming is per thread (OSD::SetSignal sets the SE translator
// and the FPE mask there), so a `call_once` would leave the guard off on
// every thread but the first. On POSIX the handlers are the process's, and
// each call checks they are still ours and arms again if not: Catch2 puts its
// own in front of every test case and puts back what it found afterwards.
//
// Call it before any OCC algorithm known to fall over rather than fail.
// Exact HLR has needed it for a long time; so does the fillet builder, which
// takes the whole process down on a blend set it cannot build -- nine edges of
// a brace blend and the tenth segfaults inside BRepBlend_SurfRstLineBuilder,
// which for a generator means losing the session rather than one feature.
//
// The only caller of OSD::SetSignal (cad/OccSignals.cpp; test_conventions.cpp
// holds it). A signal's disposition is per PROCESS, and OCC's handler, outside
// an OCC_CATCH_SIGNALS scope, prints "*** Abort *** an exception was raised,
// but no catch was found" and calls exit(1): once anything had armed it, a
// crash anywhere left no crash report and no stack, and Ctrl+C on headless
// was the same exit(1). So the handler that was there before (the crash
// handler, app/CrashHandler.h) is put back, and OCC's is called only for a
// fault inside an OCC catch scope (Standard_ErrorHandler::IsInTryBlock), which
// is the one place it can turn a fault into an exception. Stop requests
// (SIGINT, SIGHUP, SIGQUIT, SIGTERM) are never OCC's.
void ArmOccSignalHandlers();

class CADShape {
public:
  CADShape();
  CADShape(const TopoDS_Shape& shape);
  ~CADShape();

  // Shape operations
  bool IsValid() const;
  double Volume() const;
  // Geometry identity, for caching what is expensive to compute from a
  // shape (tessellation, volume). `GeometryId` is the address of the shared
  // underlying TShape — every copy and every rigid placement of a shape has
  // the same one, so it buckets; `SameGeometryAs` then compares exactly
  // (TShape, placement AND orientation, which flips normals). A cache entry
  // must hold its CADShape so the TShape stays alive and the id cannot be
  // recycled for a different shape.
  const void* GeometryId() const;
  bool SameGeometryAs(const CADShape& other) const;
  // The axis-aligned box, in the shape's own space.
  //
  // TWO ANSWERS, and the difference is not precision but PURPOSE.
  //
  // The default is fast and CONSERVATIVE: never too small, sometimes too big.
  // OCC bounds a B-spline by its control points, which for a swept surface
  // lie outside it — a four-turn helical spring of radius 11 with 3.2 mm wire
  // (true extent +-12.6) comes back as -24.76..15.34. That is exactly what a
  // broad phase, a scene-reach or a "does this pair need checking" wants: a
  // bound that cannot miss, cheaply.
  //
  // `tight` evaluates the surfaces instead and returns the real extent. That
  // is what a PERSON or a script wants, because a part whose reported size is
  // sixty per cent over its real one reads as a modelling error — it cost an
  // afternoon on a spring that turned out to be correct. It is not the
  // default because it took one engine's build from 1.6 s to 4.2 s.
  //
  // BOTH answers are MEMOIZED on the shape, a slot each. Neither reads
  // anything but `m_shape`, and a shape is immutable except through the five
  // in-place transforms below — which drop both slots, because they go
  // through SetShape — so a remembered box cannot go stale. A regeneration
  // builds NEW shapes, which start cold. That is what makes a memo HERE work
  // where keying an outside cache on PlacementId did not: the repeat asks are
  // about the same shape OBJECT, not about a rebuilt one.
  //
  // It earns its place because callers re-ask constantly for a number that
  // only a regen can change. The section tool asked four times a frame
  // through every visible body of an assembly: 54% of the app's entire CPU
  // and 5.6 -> 30 ms of frame time on a 33-occurrence engine, for the same
  // box every time
  // (docs/modeling/README.md#bounding-boxes-are-memoized-on-the-shape).
  //
  // THREADING: filling a slot writes to the shape, so it lives by the rule
  // the parallel clash sweep already set — OpenCASCADE fills its own caches
  // lazily on the shape too, so shapes are warmed SINGLE-THREADED before any
  // worker touches them (`Measure::WorldBounds` over every entity in
  // RemoteContact.cpp, `MeshFor` over every candidate in MotionStudy.cpp).
  // A worker asking about a shape only it holds — the per-thread copies both
  // sweeps make — is safe either way.
  //
  // Neither depends on whether the shape has been meshed, which is the
  // property the .cpp's older comment protects (CAM derives stock and depths
  // from this box, and a 4 um difference between a meshed and unmeshed part
  // once reported twelve legitimate rapids as cutting through material).
  // The memo makes that invariant load-bearing rather than merely tidy:
  // GenerateMesh writes a triangulation INTO the shape, so a box that read
  // one would be remembered from before the mesh existed and quietly disagree
  // with the same call made after.
  void GetBoundingBox(glm::dvec3& min, glm::dvec3& max,
                      bool tight = false) const;
  // The tight box is ALSO remembered by shape identity and location, for
  // LOCATED shapes: every CADShape holding the same TShape at the same
  // placement is the same point set, so a copy framed again -- a job tab
  // revisited, a stock box derived from a fresh framing -- reads the box
  // another copy paid for (docs/cam/gui.md#job-tab-frame-cost). Bounded, and
  // the entries hold their TShapes, as the volume cache's do.
  //
  // `RememberTightBox` puts a box computed ELSEWHERE -- on a detached copy,
  // by a worker -- on `shape` and under its identity. The caller vouches that
  // it is `shape`'s box.
  static void RememberTightBox(const CADShape& shape, const glm::dvec3& min,
                               const glm::dvec3& max);
  [[nodiscard]] bool HasTightBox() const;
  // The tight box, computed, reading and writing no memo -- for a worker
  // bounding a detached copy whose answer belongs to another shape.
  void ExactBoxUnmemoized(glm::dvec3& min, glm::dvec3& max) const;
  [[nodiscard]] static size_t SharedTightBoxCount();
  // The volume memo (Volume, MassProperties) the same way, for a worker
  // that integrates a DETACHED copy: `HasVolume` says whether this shape's
  // volume would be a memo read (a shape whose placement scales is never
  // memoized, so it says true: there is nothing to warm);
  // `OwnIntegralUnmemoized` integrates the shape unlocated and FORWARD --
  // what the memo keeps -- reading and writing no memo; and
  // `RememberOwnIntegral` files such an integral under `shape`'s identity.
  // The caller vouches that it is `shape`'s geometry: a deep copy's
  // integral is the same bits
  // (docs/modeling/README.md#body-measures-off-the-frame).
  [[nodiscard]] bool HasVolume() const;
  void OwnIntegralUnmemoized(cad::Integral& out) const;
  static void RememberOwnIntegral(const CADShape& shape,
                                  const cad::Integral& own);
  // A curved face's own tight box is remembered too, by its TShape and
  // location: a boolean's result keeps the faces it did not cut, so a hole
  // in a part of a few hundred curved faces bounds only the faces the hole
  // made (docs/modeling/README.md#bounding-boxes-are-memoized-on-the-shape).
  // ForgetSharedTightBoxes drops both memos.
  [[nodiscard]] static size_t SharedFaceBoxCount();
  static void ForgetSharedTightBoxes();
  // How many entries the shared tight-box memo keeps (0: its own 1024). A
  // test makes it small to stand for an assembly of more bodies than it
  // holds, as the FS car's 2137 are.
  static void SetSharedTightBoxCapacityForTest(size_t capacity);
  // How many tight boxes have been COMPUTED on the calling thread (by
  // GetBoundingBox or WarmTightBoxes; a memo read is not one): what a test
  // counts to show that a finish on the frame bounds nothing.
  [[nodiscard]] static size_t TightBoxesComputedOnThisThread();
  // Fills the tight-box memo of every shape here that has none yet, the
  // surfaces bounded on parallel::For workers: a caller about to read
  // hundreds of them (the camera fit over an assembly) waits for the
  // slowest group rather than for the sum. Shapes sharing a TShape are
  // bounded by one worker, the workers only READ the geometry, and every
  // memo is written on the calling thread, which keeps the rule above
  // (docs/modeling/README.md#bounding-boxes-are-memoized-on-the-shape).
  static void WarmTightBoxes(const std::vector<const CADShape*>& shapes);
  // Drops every entry of the shared memos (the volume cache, the tight
  // boxes) whose shape nothing else holds: it can never be asked about
  // again, and its handle kept the whole solid -- B-rep, p-curves,
  // triangulation -- alive. The rings are thousands deep, so a closed
  // project stayed in memory until a later one pushed it out
  // (docs/architecture.md#a-closed-project-is-let-go).
  // `alsoHeld` says how many handles another memo holds on each TShape
  // (the collision cache's), so two memos holding one shape do not keep it
  // for each other. Returns how many TShapes went.
  using HeldCounts = std::unordered_map<const void*, size_t>;
  static size_t ForgetUnheldShapes(const HeldCounts& alsoHeld);
  // How many handles these memos hold on each TShape, for the other memo's
  // prune.
  [[nodiscard]] static HeldCounts MemoHeldShapes();
  // FacePlane and FaceAxis are remembered by the body's identity -- its
  // TShape and location -- and the face's index. The frame is the face's
  // centroid, an area integral, and a mate connector on a face asks for it
  // on every solve: with the FS car's joints as mates, 99% of a Car solve. A
  // regen that changes the body makes a new TShape, so a changed body is a
  // new key and a moved occurrence (the shape's location is the part's, not
  // the placement's) is the same one. Entries hold their TShape, like the
  // tight boxes, and ForgetUnheldShapes lets them go.
  // Face frames COMPUTED on the calling thread (a memo read is not one).
  [[nodiscard]] static size_t FaceFramesComputedOnThisThread();
  [[nodiscard]] static size_t SharedFaceFrameCount();
  // FacePlane / FaceAxis without the memo: what it remembers.
  bool FacePlaneComputed(int faceIndex, glm::dvec3& center, glm::dvec3& normal,
                         glm::dvec3& uAxis) const;
  bool FaceAxisComputed(int faceIndex, glm::dvec3& origin, glm::dvec3& axis,
                        glm::dvec3& xAxis) const;
  // A deep copy (BRepBuilderAPI_Copy) at NO location: it shares no TShape
  // with this one, so a worker may evaluate it while the frame meshes the
  // original. `LocatedLike` puts a shape at another's location without
  // copying geometry -- together they give a worker its own copy of a framed
  // shape (docs/ui/long-operations.md).
  // `withMesh` copies the triangulation it carries too, which a mesher asked
  // for the same deflection keeps: the copy's mesh is the original's.
  [[nodiscard]] CADShape DetachedUnlocated(bool withMesh = false) const;
  [[nodiscard]] CADShape LocatedLike(const CADShape& like) const;
  // Disjoint-lump count (V2 digest): a body that silently split into two
  // solids is invisible in a volume total but not in this.
  int SolidCount() const;
  // Shells outside every solid, plus faces outside every shell: what of the
  // shape encloses no volume. A body with any is open, and its volume and
  // centre of mass mean nothing (docs/inspect/README.md#mass-properties).
  int OpenPieces() const;
  // Each open piece (OpenPieces) as a shape of its own, then every solid:
  // what an Import's `split_shells` makes a body each.
  [[nodiscard]] std::vector<CADShape> SplitOpenPieces() const;

  // How many faces the B-Rep has — the honest measure of what an exact
  // boolean against this shape will cost. A modelled part is tens; an
  // imported STL is one planar face per TRIANGLE, so tens of thousands, and
  // the contact sweep needs to know the difference before it starts one.
  int FaceCount() const;

  // Mass properties at unit density: volume, surface area, center of mass,
  // and the inertia matrix about the center of mass (multiply by density
  // for physical values). Inspection I2.
  struct MassProps {
    double volume = 0.0;
    double surfaceArea = 0.0;
    glm::dvec3 centerOfMass{0.0};
    double inertia[3][3] = {}; // about centerOfMass, world-axis aligned
    // How far each figure can be off, in its own unit (mm^3, mm^2, mm along
    // any axis, mm^5 of any component): zero on a body with no face the
    // fixed Gauss rule can get wrong
    // (docs/inspect/README.md#the-face-by-face-integrator).
    double volumeUncertainty = 0.0;
    double areaUncertainty = 0.0;
    double centerUncertainty = 0.0;
    double inertiaUncertainty = 0.0;
    // Faces (TopExp_Explorer order) whose second estimate did not settle.
    std::vector<int> unconvergedFaces;
  };
  bool ComputeMassProps(MassProps& out) const;

  // Boolean operations
  CADShape Union(const CADShape& other) const;
  CADShape Intersection(const CADShape& other) const;
  CADShape Difference(const CADShape& other) const;

  // Transformation
  // A copy placed by a rigid transform (rotation + translation; uniform
  // scale tolerated). A sheared matrix returns the shape unmoved — OCC
  // locations are similarity-only. A copy moved by quarter turns and a
  // translation carries the tight box, permuted; any other starts cold
  // (docs/modeling/README.md#bounding-boxes-are-memoized-on-the-shape).
  CADShape Transformed(const glm::dmat4& m) const;
  void Translate(const glm::dvec3& offset);
  void Rotate(const glm::dvec3& axis, double angle);
  // Rotates `angle` radians about the axis through `point` along `dir`
  // (unlike Rotate, whose axis passes through the origin).
  void RotateAbout(const glm::dvec3& point, const glm::dvec3& dir,
                   double angle);
  // Reflects across the plane through `point` with the given `normal`.
  void Mirror(const glm::dvec3& point, const glm::dvec3& normal);
  void Scale(double factor);

  // Gathers disjoint solids into one shape WITHOUT fusing them (a compound).
  //
  // Fusing is what a caller reaches for when it wants "all of these as one
  // tool", and for disjoint solids it is pure waste: BRepAlgoAPI_Fuse
  // re-processes the whole accumulated shape on every call, so building a
  // 480-cylinder cutter one Union at a time cost 245 s where the compound
  // costs milliseconds (the U11 scale round measured it). Booleans accept a
  // compound as an operand, so this is a drop-in replacement wherever the
  // pieces are known not to touch.
  static CADShape CompoundOf(const std::vector<CADShape>& parts);

  // All of `parts` as one shape, fused where they may touch: the union a
  // single-shape export (STL) wants of a part's bodies. Parts whose
  // boxes are apart cannot share a point, so they are gathered as a
  // compound, as a fuse would leave them; each group whose boxes meet is
  // fused in ONE boolean, never a chain. A print plate of 123 pieces fused
  // one Union at a time re-processed the growing whole 122 times: 42 s, for
  // a result that was the compound. Groups keep the order of their first
  // part, so the same bodies give the same shape. Invalid when a group's
  // fuse fails, as the chain was. Writes nothing onto `parts`.
  //
  // Unchecked, as any kernel boolean: `fused` receives the groups that went
  // through one (indices into `parts`), for the caller to check.
  static CADShape UnionOf(const std::vector<CADShape>& parts,
                          std::vector<std::vector<size_t>>* fused = nullptr);

  // Splits into its connected solids (one entry when the shape is a single
  // solid, several when it is a compound of disjoint solids). Empty if
  // invalid. Used to turn a fused pattern back into per-instance bodies.
  std::vector<CADShape> SplitSolids() const;

  // For the planar face at `faceIndex` (TopExp_Explorer(TopAbs_FACE) order,
  // the same order GenerateMesh / picking use), outputs a work-plane frame:
  // `center` = the face centroid, `normal` = the outward face normal, `uAxis`
  // = a deterministic in-plane axis. Returns false if the index is out of
  // range or the face is not planar (topological naming, sketch-on-face).
  bool FacePlane(int faceIndex, glm::dvec3& center, glm::dvec3& normal,
                 glm::dvec3& uAxis) const;

  // The extent of the face at `faceIndex` in a plane frame: every boundary
  // edge sampled and projected onto (u, v) about `origin`, giving the UV box
  // it spans. False when the index is out of range. What a primitive placed
  // on the face sizes its defaults from and snaps its edges to
  // (docs/modeling/README.md#primitives).
  bool FaceExtent(int faceIndex, const glm::dvec3& origin, const glm::dvec3& u,
                  const glm::dvec3& v, glm::dvec2& lo, glm::dvec2& hi) const;

  // For the cylindrical face at `faceIndex` (same explorer order as
  // FacePlane), outputs an axis frame: cylinder -> origin = face centroid
  // projected onto the axis; cone -> origin = the APEX (where a mating
  // ball's contact converges); sphere -> origin = the CENTER with a
  // deterministic vertical axis (spheres have no natural one — enough for a
  // ball-mate connector, which consumes only the origin). `axis` = the
  // (unit) axis direction, `xAxis` = a deterministic perpendicular. Returns
  // false if the index is out of range or the face is none of those. Used by
  // A3 mate connectors (assemblies A3).
  bool FaceAxis(int faceIndex, glm::dvec3& origin, glm::dvec3& axis,
                glm::dvec3& xAxis) const;
  // Whether the face at `faceIndex` is a cylinder: the one FaceAxis frame
  // whose origin is the face's (centroid), not its surface's.
  bool FaceIsCylinder(int faceIndex) const;

  // Is this point inside the solid (on the boundary counts)? A direct
  // classification, not a ray cast: nothing about it depends on where the
  // query starts or which way it points, which is what makes it the right
  // test for "does this hole meet any material" — a ray bundle offset
  // around the bore can begin INSIDE a boss and report the boss absent.
  [[nodiscard]] bool ContainsPoint(const glm::dvec3& p,
                                   double tol = 1.0e-6) const;
  // The same question for many points, with ONE classifier: building it walks
  // every face of the solid, and a caller asking point by point paid that per
  // point -- the chess board's engraving probed 7,700 points through
  // `ContainsPoint` and spent two minutes building classifiers. Points outside
  // the shape's box are answered without asking.
  [[nodiscard]] std::vector<bool>
  ContainsPoints(const std::vector<glm::dvec3>& points,
                 double tol = 1.0e-6) const;

  // Identity INCLUDING placement: the underlying geometry plus where this
  // copy of it sits. `GeometryId` alone is the TShape, which a rigid
  // Transformed() deliberately shares — so two occurrences of one part have
  // the same GeometryId and different placements, and anything caching
  // world-space results (a tessellation, a collision mesh) must key on this
  // instead or hand the second occurrence the first one's geometry.
  [[nodiscard]] uint64_t PlacementId() const;

  // The input digest this shape had when its feature BUILT it
  // (inputhash::Hasher::Shape), carried by a shape read back from baked
  // geometry, which saves it beside the bytes. Reading a B-Rep is not
  // idempotent -- every read rebuilds an ellipse's or a plane's frame from
  // its normal and X direction, which can walk a last place per read without
  // ever repeating -- so the digest of a shape read back cannot be derived
  // from the shape: it is remembered from when it was built
  // (docs/simulation/README.md#studies-as-jobs). 0 when none is carried.
  // `ReadBack` marks a shape read from baked geometry that carried no
  // digest (an older save): its own digest is not the one it was built
  // with, so a save must not write it down as that. Copies keep both;
  // replacing the shape (SetShape, every in-place transform) forgets both.
  [[nodiscard]] uint64_t BuiltDigest() const { return m_builtDigest; }
  void SetBuiltDigest(uint64_t digest) { m_builtDigest = digest; }
  [[nodiscard]] bool ReadBack() const { return m_readBack; }
  void MarkReadBack() { m_readBack = true; }

  // Connector inference (A2.5): every snap candidate a face offers, in ONE
  // pass — each non-degenerate bounding edge's index in the deduplicated
  // TopExp::MapShapes(EDGE) order (the ElementMap::edgeNames convention), its
  // characteristic point (a circular edge's CENTRE, else the edge's
  // midpoint), and which of those two it is.
  //
  // One call, because the three it replaced each walked the whole shape —
  // and EdgeSnapPoint did so once PER EDGE, from inside the caller's loop
  // over a face's edges. Resolving the mate-tool hover therefore mapped every
  // edge of the body N+2 times and cost O(face edges x body edges) EVERY
  // FRAME: 10 ms on a 144-hole plate, 88 ms on a 400-hole one. See
  // docs/assemblies/README.md#snap-points-while-hovering. A box hid it
  // completely — the cost is in the product, so it needs a part that is both
  // drilled and hovered.
  struct FaceSnap {
    int edgeIndex = -1;
    glm::dvec3 point{0.0};
    bool circleCenter = false; // false => an edge midpoint
  };
  void FaceSnapPoints(int faceIndex, std::vector<FaceSnap>& out) const;

  // The indices of the faces whose bounding boxes the infinite line through
  // `point` along `direction` passes within `tolerance` of, ascending: what
  // a search for something ON a line (a hole's seat and bore on a screw's
  // axis) looks at, instead of every face. The boxes are a filter, never
  // tight, so a caller still checks each face it is handed. Built once per
  // shape with its face table, so asking again is a pass over boxes, not
  // over the B-rep (docs/modeling/README.md#face-lookups-are-indexed).
  [[nodiscard]] std::vector<int> FacesNearLine(const glm::dvec3& point,
                                               const glm::dvec3& direction,
                                               double tolerance) const;

  // The corners of a face (A2.5 phase 4c): every vertex where exactly two of
  // its bounding edges meet, named by BOTH of those edges.
  //
  // Why a pair and not the vertex itself: the ElementMap names faces and
  // edges, not vertices, so a raw vertex has no stable name and a
  // measurement or a mate anchored on one would not survive a regen. Two
  // named edges DO, and their shared vertex therefore does too — the same
  // trick the snap origin already plays with one edge.
  //
  // An edge pair that meets at TWO vertices names neither, so both are
  // dropped rather than guessed at. That is not hypothetical: a cylinder's
  // wall has one such pair, so it appears on the first curved face anyone
  // hovers.
  struct FaceCorner {
    int edgeA = -1, edgeB = -1; // ElementMap::edgeNames order, edgeA < edgeB
    glm::dvec3 point{0.0};
  };
  void FaceCorners(int faceIndex, std::vector<FaceCorner>& out) const;

  // Where two edges meet, for resolving a stored corner anchor. False when
  // they share no vertex or — the ambiguous case above — more than one.
  bool CornerPoint(int edgeA, int edgeB, glm::dvec3& point) const;

  // The characteristic point of the edge at `edgeIndex` (same order): a
  // circular edge's center, else the edge's midpoint. Returns false if out of
  // range. Used to derive a snapped connector frame origin — ONE edge, once
  // per mate per solve, so its whole-shape map is not in a hot path. Anything
  // resolving a whole face's worth of these wants FaceSnapPoints.
  bool EdgeSnapPoint(int edgeIndex, glm::dvec3& point) const;

  // Access to underlying shape
  const TopoDS_Shape& GetShape() const { return m_shape; }

  // Mesh generation for rendering
  struct Vertex {
    glm::vec3 position;
    glm::vec3 normal;
  };

  struct Mesh {
    std::vector<Vertex> vertices;
    std::vector<uint32_t> indices;
    // B-Rep face id per triangle (indices.size()/3 entries). Faces are
    // emitted contiguously, so each face also owns a contiguous vertex
    // range - which picking and highlighting rely on.
    std::vector<uint32_t> triangleFaces;
  };

  // `deflection` is the chord tolerance in mm. ZERO -- the default -- means
  // "you choose", and the choice is 0.2% of the model's bounding diagonal, so
  // a large model does not tessellate into millions of triangles. A POSITIVE
  // value is honoured as asked: a caller that has a reason (a check whose grid
  // is finer than that rule would give) states it and gets it. It used to be
  // the other way round -- the argument was overwritten whenever the shape had
  // a bounding box, so every value ever passed here was decoration, and the
  // CAM verifier compared machined stock against a 0.4 mm-faceted "designed"
  // surface on a 0.25 mm grid (docs/cam/simulation.md#one-engine).
  Mesh GenerateMesh(double deflection = 0.0) const;

  // The same mesh, WITHOUT touching this shape's own triangulation.
  //
  // `GenerateMesh` writes its result into the shape, and the triangulation
  // lives on the shared underlying TShape -- so it is visible through every
  // copy of the shape, and through every other copy the document is holding.
  // Asking one Body for a fine mesh therefore makes the RENDERER's mesh of
  // the same body fine too, whenever it next asks. (A cylinder meshed at the
  // derived tolerance gives 248 triangles; mesh any copy of it at 0.01 mm and
  // every copy answers 888 from then on.) This is the same hazard as the
  // bounding box that disagreed with itself once a shape had been meshed.
  //
  // So: a caller wanting a tolerance of its OWN -- finer than the shape would
  // otherwise carry, for a check rather than for the screen -- asks here, and
  // pays a deep copy to keep the side effect to itself.
  Mesh GenerateMeshDetached(double deflection) const;

  // Tessellates each B-Rep edge into a world-space polyline, indexed by
  // edgeIndex in the deduplicated TopExp::MapShapes(TopAbs_EDGE)
  // first-appearance order — the convention ElementMap::edgeNames and edge
  // picking share. Degenerate edges (a revolve pole) yield an empty
  // polyline so indices stay aligned. Curve-based tessellation, so the
  // result is independent of the face triangulation.
  std::vector<std::vector<glm::vec3>>
  GenerateEdgePolylines(double deflection = 0.1) const;

private:
  // The ONE way the shape is replaced, because it is also what forgets the
  // memoized boxes. A bare `m_shape = ` anywhere in this class would keep a
  // box that describes the shape it USED to be — a silent wrong answer, of
  // the kind that reaches CAM as a stock size. `tests/test_conventions.cpp`
  // fails on one.
  void SetShape(const TopoDS_Shape& shape);
  // Transformed's: the tight box onto a copy moved by quarter turns.
  void CarryBoxes(const glm::dmat3& basis, const glm::dvec3& shift,
                  CADShape& to) const;

  TopoDS_Shape m_shape;

  // GetBoundingBox's memo: slot 0 conservative, slot 1 tight. Mutable
  // because asking a shape how big it is does not change it — see the long
  // note on GetBoundingBox for why it cannot go stale, and for the
  // single-threaded-warm rule it shares with OCC's own lazy caches.
  mutable bool m_boxValid[2] = {false, false};
  mutable glm::dvec3 m_boxMin[2] = {glm::dvec3(0.0), glm::dvec3(0.0)};
  mutable glm::dvec3 m_boxMax[2] = {glm::dvec3(0.0), glm::dvec3(0.0)};

  // See BuiltDigest.
  uint64_t m_builtDigest = 0;
  bool m_readBack = false;
};

class CADKernel {
public:
  static CADKernel& Instance();

  // Primitive creation
  CADShape CreateBox(const glm::dvec3& corner1, const glm::dvec3& corner2);
  CADShape CreateBox(double width, double height, double depth);

  CADShape CreateSphere(const glm::dvec3& center, double radius);

  CADShape CreateCylinder(const glm::dvec3& center, const glm::dvec3& direction,
                          double radius, double height);

  CADShape CreateCone(const glm::dvec3& center, const glm::dvec3& direction,
                      double radius1, double radius2, double height);

  // File I/O
  // One shape per placed leaf product, at its placement — the bodies of a
  // structured file as well as the roots of a flat one.
  bool LoadSTEP(const std::string& filename, std::vector<CADShape>& shapes);

  // Structured STEP import (XCAF): what the file actually carries beyond
  // bare geometry — product names, colors, and the assembly's instance
  // tree, flattened to leaf products with composed rigid transforms.
  // A flat part file yields one product + one identity instance per free
  // shape, so callers can always iterate `instances`.
  struct ImportedShape {
    CADShape shape;   // the product's geometry, at identity
    std::string name; // XCAF label name ("" when unnamed)
    bool hasColor = false;
    glm::vec3 color{0.0f}; // XCAF surface/generic color when hasColor
    // Its volume (mm³), when the reader's caller measured it already: the
    // import job's worker does, so the feature does not measure a
    // 100k-face mesh again on the main thread. A rigid placement keeps it.
    std::optional<double> volume;
    // What the import's check found wrong with its solid ("" for nothing;
    // interchange::CheckImportedSolid), when the reader's caller checked it
    // already: the import job's worker does, off the frame.
    std::optional<std::string> problem;
    // What a recognised mesh was found to be, in the file's coordinates
    // (docs/interchange/README.md#recognising-a-faceted-mesh); null for
    // anything else. Shared like `mesh`, so this header needs only the name
    // (core/mesh/Segment.h).
    std::shared_ptr<const mesh::Recognition> recognition;
    // A mesh body's triangles (representation mesh or auto), in the file's
    // coordinates; `shape` is then empty
    // (docs/interchange/README.md#mesh-bodies).
    std::shared_ptr<const mesh::TriMesh> mesh;
    // A body of a several-body part. A STEP product whose shape holds
    // several named solids is ONE part
    // (docs/interchange/README.md#importing-an-assembly) and reads as one
    // entry here per body -- the solids that carry one name -- so a part
    // import makes a body of each: `part` is the index of the part's first
    // body in `products` (equal = one part) and `partName` the product's
    // name, while `name` is the body's own. SIZE_MAX: a part of its own.
    size_t part = SIZE_MAX;
    std::string partName;
  };
  struct ImportedInstance {
    size_t product = 0;        // index into ImportedModel::products
    glm::dmat4 transform{1.0}; // composed placement (world of the file)
    std::string name;          // instance label name ("" when unnamed)
    // The instances that place the bodies of one several-body part once
    // share this: the index of the first of them. SIZE_MAX: a placement of
    // its own.
    size_t placement = SIZE_MAX;
    // Placed by an assembly as a product the file names: a part in its own
    // right, whatever its shape is.
    bool component = false;
    // Why no body is made of it, for the warning that names it: "a surface,
    // not a solid", "points and curves only"; empty when one is
    // (cad::SetAsideLooseGeometry).
    std::string setAside;
  };
  // What a file says about who wrote it, for deciding which axis is up
  // (interchange::DecideUpAxis, docs/interchange/README.md#up-axis). Each
  // field is labelled as a person would find it in the file: {"FILE_NAME
  // originating_system", "SolidWorks 2024"}, a glTF's {"asset generator",
  // ...}. A format without a header naming its writer (STL, BREP, OBJ, PLY)
  // leaves `fields` empty.
  struct FileHeader {
    std::string format; // "STEP", "IGES", "STL", "BREP", "OBJ", "PLY", "glTF"
    std::vector<std::pair<std::string, std::string>> fields;
  };
  struct ImportedModel {
    std::vector<ImportedShape> products; // deduped unique geometry
    std::vector<ImportedInstance> instances;
    FileHeader origin;
    // What the reader did that the caller should say: faces sewn into a
    // solid, a shell left open. One sentence each.
    std::vector<std::string> notes;
    // What a mesh became and why ("mesh", "past the recognition limit of
    // 46,900 triangles"), for the import's reply; empty for anything else.
    std::string representation;
    std::string representationWhy;
    // How many placements of parts `instances` holds: a several-body part
    // placed once is one, however many bodies it has, and geometry set aside
    // is none.
    size_t Placements() const {
      size_t n = 0;
      for (size_t i = 0; i < instances.size(); i++)
        if (instances[i].setAside.empty() &&
            (instances[i].placement == SIZE_MAX || instances[i].placement == i))
          n++;
      return n;
    }
  };
  // How a long STEP read reports itself and how it is stopped. Both hooks are
  // called ON THE READING THREAD, so an implementation that a UI thread also
  // reads must be atomic (see ui::ImportJob).
  //
  // A 48 MB file spends ~2-4 s in ReadFile (no progress available: OCC offers
  // no hook there) and ~8 s in Transfer, which is reported here. `fraction` is
  // 0..1 within the transfer phase.
  struct ImportProgress {
    enum class Phase {
      ReadingFile,  // OCC offers no hook here; fraction is always < 0
      Transferring, // XCAF transfer, with a real fraction
      Building,     // a mesh's triangles made faces, with a real fraction
      Sewing,       // the faces sewn into a shell, with a real fraction
    };
    virtual ~ImportProgress() = default;
    // Which phase, and how far into it (fraction < 0 = indeterminate).
    virtual void OnPhase(Phase phase, double fraction) = 0;
    // True aborts the read. Polled often — keep it trivial.
    virtual bool Cancelled() = 0;
  };

  // `progress` may be null (the synchronous callers pass nothing). A cancelled
  // read returns false with `out` empty, exactly like a failed one.
  bool LoadSTEPStructured(const std::string& filename, ImportedModel& out,
                          ImportProgress* progress = nullptr);
  // IGES through XCAF (IGESCAFControl_Reader): names, colours and layers come
  // through as for STEP, and the header's native system ID and preprocessor
  // version land on `origin`. IGES is often trimmed surfaces rather than
  // solids (entity 144): each product's faces are sewn at the resolution the
  // file's global section declares, a closed shell becomes a solid and an
  // open one stays a shell, and `notes` says which.
  bool LoadIGESStructured(const std::string& filename, ImportedModel& out,
                          ImportProgress* progress = nullptr);
  // Wavefront OBJ through XCAF (RWObj_CafReader): each object is a product
  // named as the file names it, coloured by its `usemtl` material, and its
  // triangles become planar faces sewn and promoted to a solid as in LoadSTL.
  // Read as millimetres; the caller scales by the unit it was drawn in.
  // `progress` reports Building and Sewing and stops either, as for STEP.
  bool LoadOBJStructured(const std::string& filename, ImportedModel& out,
                         ImportProgress* progress = nullptr);
  // A mesh already read (a PLY or glTF,
  // docs/interchange/README.md#ply-and-gltf) as facets: one planar face per
  // triangle, sewn as an OBJ's are and promoted to a solid when they close.
  // An open one stays a shell and `note` says so. False on a cancel or when
  // no triangle spans a plane.
  bool FacetsFromMesh(const mesh::TriMesh& m, CADShape& shape,
                      std::string& note, ImportProgress* progress = nullptr);
  // STEP export as another CAD system wants it
  // (docs/interchange/README.md#exporting-step): named, coloured products,
  // placed by reference, nested the way the assembly is. A part occurring
  // twelve times is one product and twelve instances, not twelve anonymous
  // copies.
  struct StepBody {
    CADShape shape;
    std::string name;
    std::optional<glm::vec3> color; // linear RGB, what the viewport lights
    // Faces painted apart from the body (a face appearance override, v164):
    // face index in TopExp_Explorer order -> linear RGB. Written as an XCAF
    // colour on the face's sub-shape label, which a reader applies over the
    // body's own colour.
    std::vector<std::pair<int, glm::vec3>> faceColors;
    // The material's name ("" = none). STEP leaves it out; 3MF names its
    // base material after it.
    std::string material;
  };
  // A leaf product. One body is written as the product itself; several make
  // ONE product whose shape is a compound of their solids, each solid named
  // and coloured as its body on its own sub-shape: a body is not a part,
  // and a receiving system that read body products counted every body as a
  // part.
  // Semantic PMI on a part's product (docs/interchange/README.md#pmi).
  // Plain structs: each names its faces as (body, face), the body's index
  // in StepPart::bodies and the face's in TopExp_Explorer order -- the
  // convention faceColors relies on. `id` is the caller's, handed back with
  // the reason when an item cannot be written.
  struct StepFace {
    size_t body = 0;
    int face = 0;
  };
  struct StepDatum {
    uint64_t id = 0;
    std::string letter;
    StepFace face;
  };
  struct StepDimension {
    uint64_t id = 0;
    bool distance = false;        // a linear distance between faces; else a Ø
    std::vector<StepFace> faces;  // the round face, or a distance's first
    std::vector<StepFace> faces2; // a distance's second
    double nominal = 0.0;         // mm, as measured
    // An ISO 286 class ("H", 7, hole = uppercase), else the explicit
    // signed deviations, mm.
    std::string classLetters;
    int grade = -1; // IT2 .. IT18; -1 = no class (the deviations below)
    bool hole = false;
    double lower = 0.0, upper = 0.0;
  };
  struct StepGeomTolerance {
    uint64_t id = 0;
    std::string symbol; // ISO 1101, as core's GeoSymbolToString names it
    double zone = 0.0;  // mm
    bool diameter = false;
    char modifier = 0;               // 'M', 'L' or 0
    std::vector<std::string> datums; // letters, primary first
    std::vector<StepFace> faces;
  };
  struct StepPart {
    std::string name;
    std::vector<StepBody> bodies;
    std::vector<StepDatum> datums;
    std::vector<StepDimension> dimensions;
    std::vector<StepGeomTolerance> tolerances;
    bool HasPmi() const {
      return !datums.empty() || !dimensions.empty() || !tolerances.empty();
    }
  };
  // A PMI item the writer could not place, by the caller's id.
  struct StepPmiSkipped {
    uint64_t id = 0;
    std::string why;
  };
  struct StepComponent {
    bool isAssembly = false; // `index` into assemblies, else into parts
    size_t index = 0;
    glm::dmat4 local{1.0}; // rigid placement in the parent
    std::string name;      // the instance's name ("" = unnamed)
  };
  struct StepAssembly {
    std::string name;
    std::vector<StepComponent> components;
  };
  struct StepExportModel {
    std::vector<StepPart> parts;
    std::vector<StepAssembly> assemblies;
    // What the file IS: one part (a part-tab export) or one assembly.
    bool rootIsAssembly = false;
    size_t root = 0;
  };
  // Millimetres, always written as such. False on a non-rigid transform, an
  // invalid shape or a reference past the end; `error` says which.
  // `facesSplit` counts the faces written as two halves, each one more face
  // in the file than in the part (docs/interchange/README.md#step-round-trip).
  // PMI is written with the write.step.schema the caller set: AP242 (5)
  // writes it semantically; the caller sets it (ui::ExportStep).
  // `pmiSkipped` lists the items it could not place.
  bool SaveSTEPModel(const std::string& filename, const StepExportModel& model,
                     std::string* error = nullptr, size_t* facesSplit = nullptr,
                     std::vector<StepPmiSkipped>* pmiSkipped = nullptr);
  // The flat form: products + one assembly of placed instances. Kept for the
  // import tests that author their fixtures with it; it writes through
  // SaveSTEPModel.
  bool SaveSTEPStructured(const std::string& filename,
                          const ImportedModel& model,
                          const std::string& assemblyName = "Assembly");
  // Native OCC BREP text — the exact-geometry sidecar format assembly
  // import extracts per-part geometry into.
  bool LoadBREP(const std::string& filename, CADShape& shape);
  bool SaveSTEP(const std::string& filename,
                const std::vector<CADShape>& shapes);

  // `progress` reports ReadingFile, Building and Sewing, and a cancel stops
  // each as it runs. Before OCC 7.7, whose reader takes a range, the read
  // and the faces are one ReadingFile phase that a cancel stops only at its
  // end. A cancelled read returns false.
  bool LoadSTL(const std::string& filename, CADShape& shape,
               ImportProgress* progress = nullptr);
  // Binary STL, re-meshed at `deflection` (smaller = finer, mm) and
  // `angularDeflectionRad`. Export quality is the caller's choice, not
  // whatever the viewport tessellated, and both bounds are passed: OCC's
  // angular default (0.5 rad) also refines a small radius, which is why the
  // linear one is only an upper bound on what a chord takes.
  bool SaveSTL(const std::string& filename, const CADShape& shape,
               double deflection, double angularDeflectionRad);
  // Native OCC BREP text (BRepTools::Write) — exact, no tessellation.
  bool SaveBREP(const std::string& filename, const CADShape& shape);

private:
  CADKernel() = default;

  // Helper functions
  gp_Pnt ToOCCPoint(const glm::dvec3& point) const;
  gp_Vec ToOCCVector(const glm::dvec3& vector) const;
  gp_Dir ToOCCDirection(const glm::dvec3& direction) const;
  glm::dvec3 FromOCCPoint(const gp_Pnt& point) const;
  glm::dvec3 FromOCCVector(const gp_Vec& vector) const;
};

// Analytic circle or BSpline/Bezier curve lying on a circle within tolerance.
[[nodiscard]] bool TryCircleEdge(const TopoDS_Edge& edge, gp_Circ& out,
                                 double* spanRad = nullptr);

#else

// Dummy implementations when OpenCASCADE is not available
// Nothing to arm without OpenCASCADE, and nothing to include either: this
// branch has no <OSD.hxx>. It was a verbatim copy of the real body, which
// compiled only because it is inline and no no-OCC build odr-used it.
inline void ArmOccSignalHandlers() {}

class CADShape {
public:
  CADShape() = default;
  bool IsValid() const { return false; }
  const void* GeometryId() const { return nullptr; }
  bool SameGeometryAs(const CADShape&) const { return false; }
  static void RememberTightBox(const CADShape&, const glm::dvec3&,
                               const glm::dvec3&) {}
  bool HasTightBox() const { return false; }
  bool HasVolume() const { return true; }
  void OwnIntegralUnmemoized(cad::Integral&) const {}
  static void RememberOwnIntegral(const CADShape&, const cad::Integral&) {}
  void ExactBoxUnmemoized(glm::dvec3& min, glm::dvec3& max) const {
    min = max = glm::dvec3(0);
  }
  static size_t SharedTightBoxCount() { return 0; }
  static size_t SharedFaceBoxCount() { return 0; }
  static void ForgetSharedTightBoxes() {}
  static void WarmTightBoxes(const std::vector<const CADShape*>&) {}
  using HeldCounts = std::unordered_map<const void*, size_t>;
  static size_t ForgetUnheldShapes(const HeldCounts&) { return 0; }
  static HeldCounts MemoHeldShapes() { return {}; }
  static size_t FaceFramesComputedOnThisThread() { return 0; }
  static size_t SharedFaceFrameCount() { return 0; }
  CADShape DetachedUnlocated(bool = false) const { return CADShape(); }
  CADShape LocatedLike(const CADShape&) const { return CADShape(); }
  double Volume() const { return 0.0; }
  int SolidCount() const { return 0; }
  int OpenPieces() const { return 0; }
  std::vector<CADShape> SplitOpenPieces() const { return {}; }
  int FaceCount() const { return 0; }
  void GetBoundingBox(glm::dvec3& min, glm::dvec3& max) const {
    min = max = glm::dvec3(0);
  }

  struct Vertex {
    glm::vec3 position;
    glm::vec3 normal;
  };

  struct Mesh {
    std::vector<Vertex> vertices;
    std::vector<uint32_t> indices;
    std::vector<uint32_t> triangleFaces;
  };

  Mesh GenerateMesh(double deflection = 0.0) const { return Mesh(); }
  Mesh GenerateMeshDetached(double) const { return Mesh(); }
  std::vector<std::vector<glm::vec3>>
  GenerateEdgePolylines(double deflection = 0.1) const {
    return {};
  }
  std::vector<CADShape> SplitSolids() const { return {}; }
  bool FacePlane(int, glm::dvec3&, glm::dvec3&, glm::dvec3&) const {
    return false;
  }
  bool FaceExtent(int, const glm::dvec3&, const glm::dvec3&, const glm::dvec3&,
                  glm::dvec2&, glm::dvec2&) const {
    return false;
  }
  bool FaceAxis(int, glm::dvec3&, glm::dvec3&, glm::dvec3&) const {
    return false;
  }
  bool FaceIsCylinder(int) const { return false; }
  struct FaceSnap {
    int edgeIndex = -1;
    glm::dvec3 point{0.0};
    bool circleCenter = false;
  };
  void FaceSnapPoints(int, std::vector<FaceSnap>&) const {}
  std::vector<int> FacesNearLine(const glm::dvec3&, const glm::dvec3&,
                                 double) const {
    return {};
  }
  struct FaceCorner {
    int edgeA = -1, edgeB = -1;
    glm::dvec3 point{0.0};
  };
  void FaceCorners(int, std::vector<FaceCorner>&) const {}
  bool CornerPoint(int, int, glm::dvec3&) const { return false; }
  bool EdgeSnapPoint(int, glm::dvec3&) const { return false; }
  bool ContainsPoint(const glm::dvec3&, double = 1.0e-6) const { return false; }
  std::vector<bool> ContainsPoints(const std::vector<glm::dvec3>& p,
                                   double = 1.0e-6) const {
    return std::vector<bool>(p.size(), false);
  }
  uint64_t PlacementId() const { return 0; }
  uint64_t BuiltDigest() const { return 0; }
  void SetBuiltDigest(uint64_t) {}
  bool ReadBack() const { return false; }
  void MarkReadBack() {}
};

class CADKernel {
public:
  static CADKernel& Instance() {
    static CADKernel instance;
    return instance;
  }

  CADShape CreateBox(const glm::dvec3& corner1, const glm::dvec3& corner2) {
    return CADShape();
  }
  CADShape CreateBox(double width, double height, double depth) {
    return CADShape();
  }
  CADShape CreateSphere(const glm::dvec3& center, double radius) {
    return CADShape();
  }
  CADShape CreateCylinder(const glm::dvec3& center, const glm::dvec3& direction,
                          double radius, double height) {
    return CADShape();
  }
  CADShape CreateCone(const glm::dvec3& center, const glm::dvec3& direction,
                      double radius1, double radius2, double height) {
    return CADShape();
  }
};

#endif