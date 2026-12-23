// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/ElementMap.h"
#include "core/Feature.h"
#include "core/MeshCollide.h"
#include "core/ThreadStandards.h"
#include "core/Units.h"

#include <array>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

class Bnd_OBB;
class TopoDS_Edge;
class TopoDS_Face;

// Measurement over stable element names (inspection I1, faces/edges v1):
// resolve ElementRefs against the bodies' element maps, then ask OCC.
namespace Measure {

// One threaded span of a body, placed: what the clearance check relieves an
// engagement against, and what tells a fastener's joint where it ENDS when
// no nut does (a screw in a tapped boss is held by the thread, and the axis
// beyond the thread is somebody else's material).
struct ThreadSpan {
  threads::Standard spec;
  glm::dvec3 start, axis;
  double length = 0.0, minimum = 0.0;
  bool external = false;
  bool rightHand = true;
};

// Every thread `body` carries, in world coordinates.
[[nodiscard]] std::vector<ThreadSpan> ThreadSpansOf(const Body& body,
                                                    const glm::dmat4& world);

struct Element {
  std::string kind;    // "face" | "edge"
  double area = 0.0;   // faces
  double length = 0.0; // edges
  // What the element IS, in the vocabulary DescribeFaceAt/DescribeEdgeAt and
  // query_geometry already use: "plane"|"cylinder"|"cone"|"sphere"|"torus"|
  // "other" for a face, "line"|"circle"|"arc"|"other" for an edge.
  std::string shape;
  // A radius wherever one is defined — a circular/arc EDGE, and a cylinder,
  // sphere or torus FACE. The face half was computed and dropped for a year:
  // clicking a bore in the Measure tool reported its surface area, where
  // every CAD system reports a diameter.
  double radius = 0.0;
  bool hasRadius = false;
  // The axis direction of a cylinder/cone/torus face or a circular edge. Its
  // SIGN is arbitrary (an axis has no outward), so compare with |dot|.
  glm::dvec3 axis{0.0};
  bool hasAxis = false;
};

// Resolve + describe one element (face area / edge length). nullopt when the
// ref no longer resolves.
std::optional<Element> Describe(const std::vector<Body>& bodies,
                                const ElementRef& ref);

// Per-element classification (list_elements enrichment): resolve a face /
// edge by its ElementMap index — the same index conventions ResolveShape and
// the element maps key on (faces = TopExp_Explorer order, edges = MapShapes
// order, both 0-based) — and classify the underlying surface / curve.
// POSITIONS HERE ARE DOUBLE, deliberately: the kernel computes them in
// double and these are answers to "where is this face", not render data, so
// the way out should not add loss the caller cannot see. A box at 164.8 now
// reports 164.8 and not 164.800003.
//
// The model is double end to end as well -- a sketch plane, a primitive's
// position, an occurrence's placement -- so a panel drawn on a plane at
// -172.8 sits at -172.8 (docs/conventions.md#the-model-is-double). A CALLER
// filtering on a COMPUTED position still wants a tolerance suited to the
// magnitude, since arithmetic rounds and an empty pick list looks exactly
// like nothing to do (docs/inspect/README.md#positions-are-double).
struct FaceInfo {
  std::string kind; // "plane"|"cylinder"|"cone"|"sphere"|"torus"|"other"
  double area = 0.0;
  glm::dvec3 centroid{0.0}; // face center of mass, world space
  glm::dvec3 normal{0.0};   // outward unit surface normal at the centroid UV
  // Analytic extras for query_geometry: cylinders/spheres carry a radius,
  // cylinders/cones an axis DIRECTION (sign is arbitrary — compare |dot|).
  double radius = 0.0;
  bool hasRadius = false;
  glm::dvec3 axis{0.0};
  bool hasAxis = false;
};
struct EdgeInfo {
  std::string kind; // "line" | "circle" | "arc" | "other"
  double length = 0.0;
  double radius = 0.0; // circular edges ("circle" / "arc") only
  bool hasRadius = false;
  glm::dvec3 midpoint{0.0}; // curve midpoint (parametric mid), world space
  glm::dvec3 axis{0.0};     // circular edges: the circle's axis direction
  bool hasAxis = false;
};
std::optional<FaceInfo> DescribeFaceAt(const Body& body, int faceIndex);
std::optional<EdgeInfo> DescribeEdgeAt(const Body& body, int edgeIndex);
// The distance (mm) from `point` to the face / edge at that index ITSELF —
// the nearest point of its geometry, not its centroid or midpoint — or
// nullopt when the index does not resolve or the distance is more than
// `cutoff` (a box test skips the extrema then). query_geometry's on_point:
// a full circle is found by any point on it, wherever its seam fell.
std::optional<double> DistanceToElementAt(const Body& body, bool face,
                                          int index, const glm::dvec3& point,
                                          double cutoff);

// The point of the face / edge at that index nearest `point`, and for a face
// its outward unit normal there. What a pick on the MESH means on the
// geometry: a facet of a cylinder lies inside it and faces another way.
// nullopt when the index does not resolve; no normal where the surface has
// none (a cone's tip).
struct Spot {
  glm::dvec3 point{0.0};
  std::optional<glm::dvec3> normal;
};
std::optional<Spot> SpotOn(const Body& body, bool face, int index,
                           const glm::dvec3& point);

// A point ON a face, as far inside it as a sampling finds, and its distance
// to the face's boundary (list_elements' `inside_point` and `inset_mm`). The
// centroid is not that point: an annulus's lies in its hole and an L's off
// its corner. Samples the face's UV box, keeps the samples the face's own
// classifier puts IN, takes the one furthest from the boundary and refines
// around it; `inset` is then the exact distance from that point to the
// nearest boundary edge. Seams and degenerated edges are not boundary (a
// cylinder's surface goes on across its seam). nullopt when no sample lands
// inside; `hasInset` is false for a face with no boundary at all (a whole
// sphere).
struct FaceInset {
  glm::dvec3 point{0.0};
  double inset = 0.0; // mm
  bool hasInset = false;
};
std::optional<FaceInset> FaceInsetOf(const TopoDS_Face& face);
std::optional<FaceInset> FaceInsetAt(const Body& body, int faceIndex);

// Nothing to blend: the two faces either side of `edge` meet tangentially
// (G1, their outward normals agree along it), or it is a seam (the same face
// both sides) or a degenerated edge. list_elements' `smooth`: a fillet on a
// tangent edge has nothing to round, and OpenCASCADE says "no suitable
// edges". Judged geometrically, to 1e-4 rad, at five points along the edge
// (at one where both faces are planes).
[[nodiscard]] bool EdgeIsSmooth(const TopoDS_Edge& edge, const TopoDS_Face& a,
                                const TopoDS_Face& b);
// EdgeIsSmooth for every edge of the body, in element-map edge order
// (TopExp::MapShapes). An edge with more than two faces is not smooth.
std::vector<bool> SmoothEdges(const Body& body);

// Total pairwise intersection volume between two rigidly placed body sets
// (I4 clash, assembly form): every body of A (placed by xfA) is intersected
// with every body of B (placed by xfB) and the volumes summed. The part-tab
// check is the identity-transform special case. nullopt on an OCC failure.
std::optional<double> InterferenceVolume(const std::vector<Body>& bodiesA,
                                         const glm::dmat4& xfA,
                                         const std::vector<Body>& bodiesB,
                                         const glm::dmat4& xfB);

// Contact probe between two rigidly placed body sets (V1): total pairwise
// intersection volume plus the exact minimum separation. distance is 0
// whenever the sets overlap; a touching pair reports volume 0 and distance
// ~0. Boxes prune both the booleans and the extrema work. nullopt on an OCC
// failure or when either set has no valid shapes.
struct SetContact {
  size_t engagedThreadPairs = 0;
  double threadEngagementVolume = 0.0; // deliberately relieved from volume
  // A retaining ring in its groove (RingGrip): the free ring's overlap with
  // the floor is its grip, relieved the same way.
  size_t ringGripPairs = 0;
  double ringGripVolume = 0.0;
  // A PRESS FIT (FitBand, docs/tolerances/README.md#press-fits): two coaxial
  // banded round faces, one inside the other, whose fit allows interference.
  // Their overlap is relieved up to the fit's maximum interference, over the
  // length the two faces engage, and listed here rather than as a clash.
  struct PressFit {
    std::string fit;              // "Ø47 K7 / 6005 outside (ISO 492 normal)"
    double diameter = 0.0;        // the basic size the two bands share, mm
    double interference = 0.0;    // as made, on the diameter, mm
    double maxInterference = 0.0; // the most the two bands allow, mm
    double length = 0.0;          // engaged, mm
    double volume = 0.0;          // relieved, mm3
  };
  std::vector<PressFit> pressFits;
  double pressFitVolume = 0.0;
  // An overlap between two coaxial round faces, at least one of them banded,
  // that is NOT relieved — and why: past the band (`excess` the interference
  // beyond what the fit allows, mm on the diameter), a fit that allows no
  // interference, a side with no band, a band on the wrong side, or two
  // faces not coaxial. Its overlap stays in `volume`, a clash.
  struct FitRefused {
    std::string fit; // as PressFit's, or the one face that has a band
    std::string reason;
    double interference = 0.0, maxInterference = 0.0, excess = 0.0;
  };
  std::vector<FitRefused> fitsRefused;
  // A SNAP HOOK's nose passing through the other part (SnapNose): an
  // overlap inside the nose is what the hook bends out of the way of, and is
  // relieved and listed here: how deep the other part reaches into the nose
  // (at most its undercut), how much was relieved, and where.
  struct SnapEngagement {
    uint64_t hookId = 0;
    std::string hook;      // the SnapHook's name
    double depth = 0.0;    // mm, from the nose's top toward the beam
    double undercut = 0.0; // the nose's own depth, mm
    double volume = 0.0;   // relieved, mm3
    glm::dvec3 at{0.0};    // the relieved overlap's centre
  };
  std::vector<SnapEngagement> snapEngagements;
  double snapVolume = 0.0;
  // A hook's nose was relieved and an overlap is still left on the pair:
  // the other part reaches past the nose, deeper than the hook was made to
  // bend, or meets the hook somewhere that is not its nose. It stays in
  // `volume`, a clash.
  struct SnapRefused {
    uint64_t hookId = 0;
    std::string hook;
    std::string reason;
    double volume = 0.0; // what is left, mm3
  };
  std::vector<SnapRefused> snapsRefused;

  double volume = 0.0;   // total pairwise intersection volume
  double distance = 0.0; // min body-to-body separation, 0 when overlapping
  // WHERE the overlap is, when there is one: the volume-weighted centre of
  // the intersection solid and its bounds, in the same world the bodies were
  // placed in. Only the volume used to come back, and "throttle lever x
  // bellcrank, 66.26 mm3" between two plates carrying three bosses and a pin
  // each is a guessing game — it cost four build-and-look cycles on the
  // carburettor round alone. The intersection is already built to weigh it.
  bool overlaps = false;
  // ...and whether `distance` was MEASURED. A caller that only asks "do
  // these overlap" does not pay for the separation, and 0.0 is what an
  // OVERLAP reports, so an unmeasured distance must not be readable as one.
  bool distanceKnown = true;
  glm::dvec3 centroid{0.0};
  glm::dvec3 overlapMin{0.0}, overlapMax{0.0};
  // The overlap's separate pieces (each solid of each pair's intersection),
  // largest first, at most kMaxSites: one centroid over pieces far apart
  // falls between them -- a loom against a frame read 60 mm from any of
  // its overlap.
  struct Site {
    double volume = 0.0;
    glm::dvec3 centroid{0.0}, lo{0.0}, hi{0.0};
    // How deep: the piece's thinnest width and the direction it is taken
    // along (ThinnestWidth). 0 when it was not asked for.
    double depth = 0.0;
    glm::dvec3 depthDir{0.0};
  };
  static constexpr size_t kMaxSites = 16;
  std::vector<Site> sites;
  size_t siteCount = 0; // before the cap
  // The deepest piece's depth and direction, over every piece (not only
  // the kept sites): what ranks one clash against another
  // (docs/inspect/README.md#how-deep-a-clash-goes). `depthKnown` false when
  // the caller did not ask (wantDepth) or nothing overlaps.
  bool depthKnown = false;
  double depth = 0.0;
  glm::dvec3 depthDir{0.0};
  // How far, and which way, side A has to move to come free of B
  // (SeparatingTranslation), when the caller asked (wantSeparation) and
  // something overlaps.
  struct Separation {
    enum class State {
      Free,    // `distance` along `direction` leaves the pair apart
      Captive, // no direction tried frees it without the overlap growing
      Unknown, // a check failed, or the budget ran out before any freed it
    };
    State state = State::Unknown;
    double distance = 0.0;     // mm, when Free
    glm::dvec3 direction{0.0}; // unit, A's move (B's is the opposite)
    // Every separating move is at least `lower` (twice the largest ball
    // found inside an overlap piece); `exact` when `distance` is within
    // `tolerance` of it, so no shorter move exists in any direction.
    double lower = 0.0;
    double tolerance = 0.0; // the bisection's last bracket, mm
    bool exact = false;
    size_t directions = 0; // tried
    size_t checks = 0;     // volume checks run (a boolean each)
  };
  std::optional<Separation> separation;
  // A MESH BODY took part
  // (docs/inspect/README.md#mesh-bodies-in-the-contact-checks): its pairs were
  // read off triangles, so their numbers hold to `meshToleranceMm` -- the B-Rep
  // sides' tessellation deflections summed, 0 between two meshes -- not
  // exactly.
  bool mesh = false;
  double meshToleranceMm = 0.0;
  // An OPEN mesh (a scan with holes) crosses the other side: a clash, but
  // one that bounds no volume, so `volume` leaves it out and
  // `volumeRefused` says why.
  bool openCrossing = false;
  std::string volumeRefused;
  // Overlapping: past 1e-9 mm3 of overlap, or an open mesh crossing.
  [[nodiscard]] bool Clashes() const { return volume > 1e-9 || openCrossing; }
};

// The thinnest width of a solid over a set of directions: the normals of
// its planar faces, its principal axes of inertia and the world axes, each
// the solid's exact extent along it (BRepBndLib::AddOptimal on the solid
// turned so the direction is Z, no triangulation read or written, so a
// piece of a non-destructive boolean that shares faces with its arguments
// is safe to ask on a worker). For the overlap of two parts it is how deep
// they go into each other. Any shift along a direction that separates
// them is at least the overlap's longest chord along it, so for two convex
// parts the overlap's least width is a LOWER bound of the separating
// translation, and equal to it for a slab between a face of each. It reads
// LESS than that where one part is inside the other or the two interlock.
// Only the directions listed are tried: a convex overlap whose least width
// lies across two edges (a wedge on a wedge) reads wider here
// (docs/inspect/README.md#how-deep-a-clash-goes). nullopt on an empty or
// void solid.
struct Width {
  double width = 0.0;
  glm::dvec3 direction{0.0}; // unit; its sign means nothing
  size_t directions = 0;     // how many were tried
};
[[nodiscard]] std::optional<Width> ThinnestWidth(const TopoDS_Shape& solid);

// `wantDistance` false answers only "do these overlap, by how much, and
// where" and skips the separation pass entirely. That pass is not the cheap
// half: measured on a 241-occurrence engine it is 299 ms a pair against the
// boolean's 165 ms — 64% of a whole sweep — because
// `BRepExtrema_DistShapeShape` on two complex solids is dearer than
// intersecting them. A motion study reads only the volume, so for 20,403 checks
// it was paying about two thirds of its time for a number it threw away.
// `wantDepth` weighs each overlap piece's depth too (ThinnestWidth): asked
// by the clash reports, which rank by it, and by nothing that only wants
// the volume.
// `wantSeparation` adds the separating translation of an overlapping pair
// (SeparatingTranslation): tens of volume checks, so asked only on request.
std::optional<SetContact>
ContactBetween(const std::vector<Body>& bodiesA, const glm::dmat4& xfA,
               const std::vector<Body>& bodiesB, const glm::dmat4& xfB,
               bool wantDistance = true, bool wantDepth = false,
               bool wantSeparation = false);

// Whether two placed bodies are PROVEN apart, so that ContactBetween's
// boolean would find no overlap and nothing to report: their meshes further
// apart than both deflections and the contact fuzz, and no solid of one
// inside the other (docs/inspect/README.md#threads, the rule ContactBetween
// skips a boolean by when it has to mesh the pair anyway). False proves
// nothing. The meshes are the caller's, in the bodies' own coordinates; the
// bodies are read and nothing is written to them, so workers may ask it side
// by side.
[[nodiscard]] bool ProvenApart(const Body& a, const glm::dmat4& xfA,
                               const collide::Mesh& meshA, const Body& b,
                               const glm::dmat4& xfB,
                               const collide::Mesh& meshB);

// The least straight move of A (at xfA) that leaves it apart from B, along
// which the overlap never grows: a pull that frees the part without driving
// it deeper into the other. `pieces` are the overlap's solids as
// ContactBetween built them; `volume` their total. Directions tried: each
// piece's thinnest width, principal axes and round faces' axes, the
// principal axes of the overlapping bodies, the world axes, both ways. Along
// each, shifts from the overlap's extent doubling up to the shift that
// carries A past B, the first one apart bisected; a direction that cannot
// beat the best found costs one check. A ContactBetween volume check each
// (non-destructive booleans, safe on a worker), at most `maxChecks`
// (docs/inspect/README.md#how-far-it-has-to-move).
[[nodiscard]] SetContact::Separation SeparatingTranslation(
    const std::vector<Body>& bodiesA, const glm::dmat4& xfA,
    const std::vector<Body>& bodiesB, const glm::dmat4& xfB,
    const std::vector<TopoDS_Shape>& pieces, double volume,
    size_t maxChecks = 200,
    const std::vector<std::shared_ptr<const mesh::TriMesh>>& meshPieces = {});

// The distance pass alone, without the boolean: for two sets a mesh screen
// (contact_report {mode: "mesh"}) found not crossing. It answers only when
// the answer PROVES there is no overlap — the exact distance is positive
// and no solid of either set lies wholly inside the other (one vertex of
// each solid, classified exactly) — and is nullopt otherwise, for the
// caller to ask ContactBetween. When it answers, `volume` is 0 and
// `distance` the separation, by the same extrema ContactBetween's second
// pass takes, so the two agree to the bit.
std::optional<SetContact> ClearanceBetween(const std::vector<Body>& bodiesA,
                                           const glm::dmat4& xfA,
                                           const std::vector<Body>& bodiesB,
                                           const glm::dmat4& xfB);

// Axis-aligned world bounds of a placed body set — the cheap prefilter the
// assembly contact_report sweep runs before paying for ContactBetween.
// False when the set has no valid shapes.
bool WorldBounds(const std::vector<Body>& bodies, const glm::dmat4& xf,
                 glm::dvec3& min, glm::dvec3& max);

// True when the two placed body sets are further apart than `gap`, judged by
// their ORIENTED boxes — the second prefilter, for the case an axis-aligned
// one cannot help with.
//
// A long slanted member's axis-aligned box is mostly air: a space frame's
// diagonals each box half the car, so almost every pair survives the cheap
// test and pays for an exact boolean. A 32-member chassis took 84 s that way,
// over the default RPC timeout, and the answer was 63 touching pairs out of
// 496. An oriented box follows the member.
//
// Conservative in the only direction that matters: it returns true only when
// the boxes are provably apart, so a pair it rejects cannot be touching.
[[nodiscard]] bool SeparatedByOBB(const std::vector<Body>& a,
                                  const glm::dmat4& xfA,
                                  const std::vector<Body>& b,
                                  const glm::dmat4& xfB, double gap);

// The same test with each side's box computed once: a set query over n
// pieces asks n^2 / 2 pairs, and a box is a pass over the B-Rep's faces
// (check_print's clearance on a 123-piece plate spent 28 s building the same
// boxes again for every pair). `OrientedBoxOf` holds no box when the set has
// no shape or the box could not be built, and that separates nothing.
struct OrientedBox {
  std::shared_ptr<const Bnd_OBB> box; // null: nothing to judge by
};
[[nodiscard]] OrientedBox OrientedBoxOf(const std::vector<Body>& bodies,
                                        const glm::dmat4& xf);
[[nodiscard]] bool SeparatedByOBB(const OrientedBox& a, const OrientedBox& b,
                                  double gap);

// V4 compare_geometry: boolean diff between two placed body sets. missing =
// vol(A − B) (reference not covered), extra = vol(B − A) (beyond the
// reference); the derived similarity metrics (IoU, precision/recall, ...) are
// arithmetic over these and live at the RPC layer. missingOut/extraOut, when
// non-null, receive the diff SOLIDS so callers can export/render the delta.
struct SetCompare {
  // False when the caller asked for no overlap: `common`, `missing` and
  // `extra` were never computed and are not zero-because-they-are-zero.
  // Three OCC booleans is what they cost, and on a part carrying toroidal
  // fillets that is seconds — 13.2 s for one brace of the smart speaker,
  // against 30 ms for a tube with no fillets
  // (docs/inspect/README.md#comparing-against-a-reference).
  bool hasOverlap = true;
  double volumeA = 0.0, volumeB = 0.0;
  double common = 0.0, missing = 0.0, extra = 0.0;
  double surfaceA = 0.0, surfaceB = 0.0;
  // How far each side's volume (mm^3) and area (mm^2) can be off, and the
  // faces whose second estimate did not settle
  // (docs/inspect/README.md#the-face-by-face-integrator).
  double volumeUncertaintyA = 0.0, volumeUncertaintyB = 0.0;
  double surfaceUncertaintyA = 0.0, surfaceUncertaintyB = 0.0;
  std::vector<int> unconvergedA, unconvergedB;
  glm::dvec3 comA{0.0}, comB{0.0};
  glm::dvec3 minA{0.0}, maxA{0.0}, minB{0.0}, maxB{0.0};
  int facesA = 0, facesB = 0, edgesA = 0, edgesB = 0;
};
// `overlap` false skips the three booleans — everything else (volumes,
// surfaces, centres, bounds, the face/edge census) is measured from the two
// shapes directly and costs milliseconds.
std::optional<SetCompare>
CompareBodySets(const std::vector<Body>& bodiesA, const glm::dmat4& xfA,
                const std::vector<Body>& bodiesB, const glm::dmat4& xfB,
                CADShape* missingOut = nullptr, CADShape* extraOut = nullptr,
                bool overlap = true);

// Watertightness report for mesh export: shell count and free (naked) edge
// count of a shape about to be tessellated. A shape is watertight when it has
// at least one shell and no non-degenerate edge is used by fewer than two
// faces. Purely diagnostic — export proceeds either way.
struct ShellReport {
  bool watertight = false;
  int shells = 0;
  int freeEdges = 0;
};
ShellReport AnalyzeWatertight(const CADShape& shape);

// What a vertex or edge tolerance past kLooseWatchFloorMm reaches without
// bounding it: recorded by CheckGeometry with GeometryChecks::tolerances,
// and failing validity there (docs/inspect/README.md#geometry-checks).
struct LooseTolerance {
  std::string kind; // "vertex" | "edge"
  int index = -1;   // edge index (MapShapes 0-based), -1 for vertex
  double toleranceMm = 0.0;
  std::optional<glm::dvec3> vertexMm; // vertex position (vertex only)
  glm::dvec3 atMm{0.0};               // position reported in reason
  // How far the sub-shape is from the element it reaches (never more than
  // toleranceMm: a sub-shape farther than its tolerance reaches nothing).
  double reachMm = 0.0;
  std::string targetKind; // "face" | "edge"
  int targetIndex = -1;   // FaceAt / EdgeAt 0-based index
  std::string reason;
};

// Result of BOPAlgo_ArgumentAnalyzer self-interference check on a non-
// destructive copy (`check_geometry {deep: true}`).
struct DeepGeometryReport {
  bool checked = false;
  std::vector<std::string> reasons;
};

// B-Rep validity (OCC BRepCheck_Analyzer): whether the shape is a well-formed
// solid and, if not, how many faces/edges fail and the distinct failure
// reasons (e.g. "self-intersecting wire", "invalid curve on surface"). Useful
// on imported STEP and after booleans. Purely diagnostic. `valid` is the
// whole-shape verdict; the counts/reasons enumerate the offending sub-shapes.
struct GeometryReport {
  bool valid = false;
  int badFaces = 0;
  int badEdges = 0;
  int badWires = 0;
  int freeEdges = 0; // a solid's or a free shell's edges used by one face
                     // only: it is open
  std::vector<std::string> reasons; // distinct human-readable failure statuses
  double maxToleranceMm = 0.0;
  std::vector<LooseTolerance> loose;
  std::optional<DeepGeometryReport> deep;
};
// What CheckGeometry asks beyond BRepCheck, each opt-in: a regeneration
// asks for neither (it runs on every boolean, sweep and import), the
// check_geometry RPC for the tolerance watch always and `deep` when told.
struct GeometryChecks {
  // maxToleranceMm and `loose`: O(k (F + E)) distance queries over the k
  // vertices and edges past kLooseWatchFloorMm.
  bool tolerances = false;
  // BOPAlgo_ArgumentAnalyzer's self-interference test, under a budget.
  bool deep = false;
  double deepBudgetS = 10.0;
};
GeometryReport CheckGeometry(const CADShape& shape,
                             const GeometryChecks& checks = {});
// Empty when `shape` is a valid B-Rep; else CheckGeometry's reasons, joined
// ("self-intersecting wire, unorientable shape"). What a feature that
// reshapes a body (a blend, a shell, a draft) checks before it keeps the
// result: their builders report success on solids that cross themselves.
std::string InvalidReasons(const CADShape& shape);
// The watch's floor: a vertex or edge tolerance at or under it is not
// looked at. Just over 100 * Precision::Confusion() (1e-5 mm), the
// tolerance a STEP writer stamps on every vertex, which a reader stores a
// hair over it.
inline constexpr double kLooseWatchFloorMm = 1.5e-5;
// The `loose` watch as a builder's check, at check_geometry's own floor:
// the first vertex or edge whose tolerance passes `floorMm` and reaches a
// face or edge it does not bound, as "a tolerance of 1.77 mm at (2.700,
// 1.583, 6.000) reaches a face it does not bound"; empty if none. Every
// blend, shell, draft and direct edit that left one, measured on the action
// matrix, had built a solid that crosses or touches itself there (a vertex
// on a face it does not bound, or an edge a micrometre long), whatever the
// width; none was the builder's approximation
// (docs/modeling/README.md#a-reshaping-feature-keeps-only-a-valid-solid).
std::string LooseGap(const CADShape& shape,
                     double floorMm = kLooseWatchFloorMm);
// LooseGap(after) when `before` has none: what a feature that reshaped
// `before` into `after` left. One the input already carried is not the
// feature's to refuse (check_geometry names it on the input).
std::string LooseGapLeft(const CADShape& before, const CADShape& after);
// The same watch's first find in full: where it is, how far it reaches and
// which face or edge of `shape` (targetIndex) it reaches, for a refusal to
// name; nullopt if none.
std::optional<LooseTolerance> LooseGapAt(const CADShape& shape,
                                         double floorMm = kLooseWatchFloorMm);

// The largest vertex, edge or face tolerance of `shape` (mm); 0 for a null
// shape.
double MaxToleranceMm(const CADShape& shape);
// The widest gap a body's tolerances actually cover (mm): the largest
// distance from an edge's 3D curve to its curves on its faces, or from a
// vertex to the ends of those curves (ShapeAnalysis_Edge). A builder may
// stamp a tolerance wider than any gap; this is what it had to close.
double RealGapMm(const CADShape& shape);
// A regeneration warns when a feature that replaced or consumed bodies
// leaves one whose tolerance is at least kGrowthWarnMm, closing a real gap
// (RealGapMm) that wide, AND kGrowthWarnFactor times its inputs' largest
// tolerance (docs/inspect/README.md#geometry-checks). A feature that
// consumed nothing (an import, a new body) has no inputs to grow from.
// A Fillet, Chamfer or Shell does not warn: it refuses the result and
// searches for the size that does not leave one. On the action matrix
// every such blend or shell was wrong downstream (a STEP round trip, a
// boolean through the gap or the mesh lost volume), the least of them
// 0.143 mm. Below 0.1 mm no width separates sound results from broken
// ones (docs/modeling/README.md#where-the-line-is-drawn).
inline constexpr double kGrowthWarnMm = 0.1;
inline constexpr double kGrowthWarnFactor = 100.0;
// The warning, or empty: `before` are the bodies' shapes before a feature
// ran, `after` after it.
std::string ToleranceGrowth(const std::vector<CADShape>& before,
                            const std::vector<CADShape>& after);
// The B-Rep bodies' shapes (mesh bodies left out): ToleranceGrowth's
// `before` and `after`.
std::vector<CADShape> BrepShapes(const std::vector<Body>& bodies);
// Appends ToleranceGrowth's warning, if any, to `feature`'s.
void NoteToleranceGrowth(Feature& feature, const std::vector<CADShape>& before,
                         const std::vector<CADShape>& after);

// Tolerance (mm) stored on the edge at `edgeIndex` (MapShapes 0-based).
std::optional<double> EdgeToleranceAt(const Body& body, int edgeIndex);
// Minimum radius of curvature (mm) across a curved face at `faceIndex`
// (TopExp_Explorer 0-based); nullopt for a flat face or invalid index.
std::optional<double> MinCurvatureRadiusAt(const Body& body, int faceIndex);
// The same radius, signed by which way the face turns there against its
// outward normal: positive where it bulges out of the solid (a shaft, a
// ball), negative where it is hollowed into it (a bore, a fillet's concave
// round). What a blend's radius meets: a round larger than a concave face's
// radius cannot fit inside it.
std::optional<double> SignedMinCurvatureRadiusAt(const Body& body,
                                                 int faceIndex);

// What a blend at an edge is sized against (src/core/MeasureBlend.cpp; the
// bounds are core/BlendFit.h's). Indices are element-map indices (edges in
// MapShapes order, faces in explorer order); nullopt where the edge is not
// one between two faces or the measure does not apply.
//
// The two faces either side of the edge.
std::optional<std::array<int, 2>> FacesOfEdgeAt(const Body& body,
                                                int edgeIndex);
// The solid's interior angle between those faces at the edge's middle,
// radians: under pi on a convex edge, over it on a concave one.
std::optional<double> DihedralAngleAt(const Body& body, int edgeIndex);
// How far `faceIndex` runs from the edge, in the face and square to it,
// before its boundary: the least over the edge's length, and the edge it
// ends at there (the edge itself across a disc). Only where that line is
// straight in 3-D: a plane, or the ruling of a cylinder or cone.
struct WidthAcross {
  double width = 0.0; // mm
  int endsAt = -1;    // edge index
};
std::optional<WidthAcross> WidthAcrossEdgeAt(const Body& body, int edgeIndex,
                                             int faceIndex);
// The least radius of curvature of `faceIndex` at the edge's middle, where
// it curves toward a blend of the edge (into the material at a convex edge,
// into the air at a concave one: the inside of a bore, a concave round).
std::optional<double> ConcaveRadiusAt(const Body& body, int edgeIndex,
                                      int faceIndex);

// The direction an element defines — the only thing an angle can be taken
// between. A planar face's outward normal, a line edge's tangent, a
// cylinder/cone/torus axis, a circular edge's axis. nullopt for a sphere, a
// spline, a general surface: those define no direction, and inventing a
// plausible one is how a measurement comes back confidently wrong.
struct Direction {
  glm::dvec3 dir{0.0};
  // False when the SIGN is arbitrary. A line edge has no "way" — OCC's
  // parameterisation decides which end is first — so an angle taken against
  // it is only meaningful up to 180°. A face normal points out of the solid
  // and is oriented; so is nothing else here.
  bool oriented = false;
  // How the direction was taken, for a readout that states its basis rather
  // than leaving the reader to assume one. Both forms, because the sentence
  // needs one or the other: "between the edges" when the pair matches,
  // "between the edge and the cylinder axis" when it does not.
  std::string from;   // singular: "the face normal", "the cylinder axis"
  std::string plural; // "face normals", "edges", "cylinder axes"
};
std::optional<Direction> DirectionOf(const std::vector<Body>& bodies,
                                     const ElementRef& ref);

// The angle between two elements' directions.
//
// CONVENTION, stated because both choices are defensible and a silent one is
// a trap: two ORIENTED directions (two planar faces) are measured between
// the outward normals, so two adjacent faces of a box read 90° and two
// opposite faces read 180° — what a draftsman means by "the angle between
// these faces". When either direction's sign is arbitrary (any line edge),
// the result is folded into [0, 90] and `basis` says so.
struct AngleResult {
  double degrees = 0.0;       // the angle between the directions, [0, 180]
  double acute = 0.0;         // min(degrees, 180 - degrees), always [0, 90]
  bool parallel = false;      // within tolerance — the ANGLE is degenerate
  bool perpendicular = false; // within tolerance
  std::string basis; // "between the face normals", "between the edges", ...
};
std::optional<AngleResult> Angle(const std::vector<Body>& bodies,
                                 const ElementRef& a, const ElementRef& b);
// Assembly variant: each element's direction is rotated by its occurrence's
// world transform before the angle. Translation cannot change an angle, so
// only the rotation part is used.
std::optional<AngleResult> Angle(const std::vector<Body>& bodiesA,
                                 const ElementRef& a, const glm::dmat4& xfA,
                                 const std::vector<Body>& bodiesB,
                                 const ElementRef& b, const glm::dmat4& xfB);

// WHICH distance between two elements. Minimum is the one every CAD system
// defaults to and the only one this used to offer; the other two answer
// questions minimum cannot.
//
//   Minimum  — the closest approach. "Do these clash / what is the gap."
//   Maximum  — the furthest approach. "Will this still fit at the worst
//              point", which is the clearance question, and the one a
//              minimum-only tool silently answers wrong.
//   Centres  — anchor to anchor (face centroid, edge midpoint). Hole
//              spacing, and the only one of the three that is stable as the
//              features around it change shape.
enum class DistanceKind { Minimum, Maximum, Centres };

// Serialization / RPC strings, and the refusal vocabulary. Unknown strings
// are REFUSED naming what is accepted, never defaulted to Minimum: a
// substituted minimum is plausible and wrong exactly where it matters.
const char* ToString(DistanceKind k);
[[nodiscard]] bool DistanceKindFromString(const std::string& s,
                                          DistanceKind& out);
std::vector<const char*> DistanceKindNames();

// Minimum distance between two elements (either kind). nullopt when a ref
// doesn't resolve or the extrema computation fails.
std::optional<double> Distance(const std::vector<Body>& bodies,
                               const ElementRef& a, const ElementRef& b);

// Distance with the closest point pair and axis deltas — feeds the measure
// visualization (the nearest-distance line drawn between the elements) and
// the dx/dy/dz readout.
struct DistanceResult {
  double distance = 0.0;
  glm::dvec3 pointA{0.0}; // closest point on element a
  glm::dvec3 pointB{0.0}; // closest point on element b
};
std::optional<DistanceResult> DistanceDetailed(const std::vector<Body>& bodies,
                                               const ElementRef& a,
                                               const ElementRef& b);

// Assembly variant: each element resolves against its own part's bodies and
// is placed by that occurrence's rigid world transform before the extrema —
// distance and closest points come back in world space. The part-tab path is
// the identity-transform special case of this.
std::optional<DistanceResult>
DistanceDetailed(const std::vector<Body>& bodiesA, const ElementRef& a,
                 const glm::dmat4& xfA, const std::vector<Body>& bodiesB,
                 const ElementRef& b, const glm::dmat4& xfB);

// The same, for a chosen DistanceKind. Minimum is DistanceDetailed. Maximum
// walks the tessellated boundary of each element for the furthest pair —
// OCC's extrema solver only minimises, and the furthest points of two curved
// faces are not in general vertices, so this is sampled and honest about it
// rather than exact and wrong. Centres is the two anchors.
std::optional<DistanceResult>
DistanceOfKind(const std::vector<Body>& bodiesA, const ElementRef& a,
               const glm::dmat4& xfA, const std::vector<Body>& bodiesB,
               const ElementRef& b, const glm::dmat4& xfB, DistanceKind kind);

// MEASURABLES: a named element, or a whole placed shape.
//
// Everything above measures a face or an edge. But "how far apart are these
// two parts" is the most natural question in an assembly, ContactBetween has
// answered it since I4 for the interference report, and the measure tool
// could not accept the pick — the armed kinds were Face|Edge and nothing
// else.
//
// A Target names either. An EMPTY `ref.name` means the whole placed set
// rather than one element of it; `ref.featureId` then filters to a single
// body by its createdBy (0 = every body in the set, which is what an
// occurrence means). Elements and wholes measure through one function, so a
// mixed pair — this face to that part — is not a case anyone has to
// remember to write.
struct Target {
  const std::vector<Body>* bodies = nullptr;
  glm::dmat4 xf{1.0};
  ElementRef ref; // name empty => the whole set
  bool Whole() const { return ref.name.empty(); }
};

// What a whole placed shape measures as, for a one-element readout: the
// volume and surface area a part actually has, and the box it needs.
struct SetMeasure {
  double volume = 0.0;
  double surfaceArea = 0.0;
  glm::dvec3 size{0.0}; // world-axis-aligned bounding box extents
  int solids = 0;
};
std::optional<SetMeasure> DescribeTarget(const Target& t);

// The exact distance's own work, for its tests
// (docs/inspect/README.md#an-exact-zero-ends-the-refinement).
namespace testing {
// How many face pairs the exact refinement has asked BRepExtrema about, and
// how many body pairs were asked for their exact distance at all, in this
// process: the work itself, so a test holds it on any machine.
uint64_t RefinedFacePairs();
uint64_t ExactBodyPairs();
// false: no shortcut is taken. Every pair of a list is refined, as before
// an exact zero ended the search, and every body pair the boxes allow is
// asked exactly, as before the meshes' floor passed over the ones that
// cannot hold the minimum
// (docs/inspect/README.md#the-meshes-floor-passes-over-a-body-pair). The
// answers must not depend on it.
void Shortcuts(bool on);
} // namespace testing

// Distance between any two measurables, elements or wholes.
std::optional<DistanceResult> DistanceBetween(const Target& a, const Target& b,
                                              DistanceKind kind);

// The point on a target closest to (or, for Maximum, furthest from) `p` —
// what a POINT measurable measures against. A corner is a point, so its side
// of a measurement is exact and only the other side needs solving.
std::optional<glm::dvec3> NearestPointOn(const Target& t, const glm::dvec3& p,
                                         DistanceKind kind);

// Whether two WHOLE measurables overlap, and by how much — so a pair of
// parts that interpenetrate reports as a clash rather than as distance 0,
// which is what the extrema solver says about any two overlapping solids and
// is the least useful true thing available. nullopt when either side is an
// element (a face has no volume to overlap with).
//
// `apart`, when the caller already measured the exact minimum distance
// between the two (as `measure` does first), spares the boolean: surfaces
// that are apart meet nowhere, so the solids overlap only if one is wholly
// inside the other, and one point of each solid classified against the
// other settles that exactly. Between two meshing gears the boolean was
// most of a `measure`.
std::optional<SetContact> OverlapBetween(const Target& a, const Target& b,
                                         double apart = -1.0);

// The minimum distance between two whole targets, off their TRIANGLES: the
// same answer `interference mode=mesh` decides a clash with, and the same
// caveat — it is the distance to the tessellation, +/- the deflection it
// reports. For when the exact one is pathological.
collide::Gap MeshGap(const Target& a, const Target& b);

// Whether two whole targets may come within `withinMm`, off their triangles
// (collide::Within, body pair by body pair): the question MeshGap's caller
// asks when all it wants is "may these touch?", answered without the
// minimum. Stops at the first body pair within. When none is, `tolerance`
// and `deflection` are the largest of the pairs', the bound the "no" holds
// to.
collide::Reach MeshWithin(const Target& a, const Target& b, double withinMm);

// Total length of a set of edges, or total area of a set of faces — what a
// third and fourth pick should add up to instead of being refused. Mixing
// kinds is REFUSED (nullopt): the sum of an area and a length is not a
// quantity, and returning one of them would be picking a winner in silence.
struct SetTotal {
  std::string kind; // "face" | "edge"
  double total = 0.0;
  int count = 0;
};
std::optional<SetTotal> TotalOf(const std::vector<Body>& bodies,
                                const std::vector<ElementRef>& refs);

// How a PERSON names this element: "top face", "600 mm edge", "Ø25 bore".
// The measure tool's rows read `Edge 1/face3;U0` — the internal stable name,
// which is the thing that makes a measurement survive a regen and exactly
// the thing nobody should have to read.
//
// Derived from the classification and the geometry, never stored: a name
// that went stale would be worse than the toponame it replaced. The stable
// name stays the identity and the tooltip; this is only for display.
// Empty when the ref does not resolve.
std::string HumanName(const std::vector<Body>& bodies, const ElementRef& ref,
                      const units::System& sys);

// "top" / "bottom" / "side" for an axis-aligned unit direction (a planar
// face's outward normal), in the words a person uses about a part on a
// bench; nullptr when the direction is not near an axis. Split out of
// HumanName so the world-up gate (tests/test_world_up.cpp) can check the
// words against conv::kWorldUp directly.
const char* FacingWord(const glm::dvec3& unitDir);

// The corner where two named edges meet, as a measurable point (phase 4c).
// nullopt when they share no vertex, or — the case a cylinder's wall hits on
// the first try — more than one, since two edges that meet twice name two
// points and therefore neither.
//
// A corner has no stable name of its own: the ElementMap names faces and
// edges, not vertices. Two named edges do, so their shared vertex does too.
std::optional<glm::dvec3> CornerOf(const std::vector<Body>& bodies,
                                   const ElementRef& edgeA,
                                   const ElementRef& edgeB);

// A representative point ON an element: a face's centre of mass, an edge's
// parametric midpoint. Where a dimension should attach when it has a choice.
std::optional<glm::dvec3> AnchorOf(const std::vector<Body>& bodies,
                                   const ElementRef& ref);

// The element's CENTRE, which for anything round is not a point on it.
//
// This is the hole-spacing measurement, and getting it from AnchorOf gives a
// point on the RIM: two holes of the same radius then cancel their offsets
// and answer correctly by luck, while two holes of DIFFERENT radii report
// 102.6 mm where the spacing is 104.4 — wrong, and plausible. A circle's
// centre is its centre; a cylinder's, cone's or torus's is the point on its
// axis nearest the face; a sphere's is the sphere's. Everything else has no
// centre distinct from its anchor and falls back to it.
std::optional<glm::dvec3> CentreOf(const std::vector<Body>& bodies,
                                   const ElementRef& ref);

// The whole circle a circular EDGE lies on, read off every edge of the same
// body that lies on it (same centre, axis and radius, to a tolerance relative
// to the radius). A rim is often not one edge: the faces around a hole split
// it into arcs — a seat face that was two faces before the hole was cut, a
// slot crossing it — and each arc is still the rim. `arcs` is how many edges
// were found and `coveredDeg` how much of the circle they cover together, so
// a caller that needs a closed rim can refuse one that is not, in those
// numbers. nullopt when `ref` does not resolve to a circular edge.
struct RimCircle {
  glm::dvec3 centre{0.0};
  glm::dvec3 axis{0.0, 0.0, 1.0}; // the picked edge's circle axis
  double radius = 0.0;
  int arcs = 0;
  double coveredDeg = 0.0;
  [[nodiscard]] bool Closed() const { return coveredDeg >= 360.0 - 1e-3; }
};
std::optional<RimCircle> RimCircleOf(const std::vector<Body>& bodies,
                                     const ElementRef& ref);

// Where to attach a DIMENSION between two elements, as opposed to where the
// minimum distance happens to be measured.
//
// For a general pair those are the same: the extrema pair is the honest
// answer and the only one. For a PARALLEL pair they are not — every point
// pair is the same distance apart, so the extrema solver returns whichever
// it found first, which is typically a far corner. Dimensioning that draws a
// 45 mm stub at one end of a 600 mm board and reads as a rendering artifact.
// Here the dimension is anchored on A's own centre and taken to the nearest
// point to it on B, which is what a draftsman would have drawn.
//
// `parallel` comes from Angle(); pass false when there is no angle to take.
std::optional<DistanceResult>
DimensionAnchors(const std::vector<Body>& bodiesA, const ElementRef& a,
                 const glm::dmat4& xfA, const std::vector<Body>& bodiesB,
                 const ElementRef& b, const glm::dmat4& xfB, bool parallel);

// Axis-aligned bounding box of one resolved element (face or edge), in the
// bodies' own (part-local) space — feeds zoom-to-selection. nullopt when the
// ref no longer resolves.
struct Bounds {
  glm::dvec3 min{0.0};
  glm::dvec3 max{0.0};
};
std::optional<Bounds> ElementBounds(const std::vector<Body>& bodies,
                                    const ElementRef& ref);

// The B-Rep bodies a plane cuts whose surfaces do not close: a surfaces-only
// STEP, a shell outside any solid. A plane through one gives curves and
// bounds no material, so it has no area, and none of the areas below count
// it (docs/inspect/README.md#a-section-of-open-surfaces). A watertight shell
// that no solid was made of closes, and is counted. The mesh bodies' own are
// meshmeasure::Section's `openBodies`.
std::vector<std::string> OpenAtSection(const std::vector<Body>& bodies,
                                       const glm::dvec3& origin,
                                       const glm::dvec3& normal);

// Total cross-section area where the plane (through `origin`, unit `normal`)
// cuts through all bodies (inspection I3): the sum over bodies of the area of
// their intersection with the plane. 0 when the plane misses everything;
// nullopt on an OCC failure.
std::optional<double> CrossSectionArea(const std::vector<Body>& bodies,
                                       const glm::dvec3& origin,
                                       const glm::dvec3& normal);

// The same cut, decomposed into its CONNECTED REGIONS — one entry per island
// of material the plane crosses, with that island's area and centroid.
//
// The total alone cannot answer the question that matters about a section,
// which is whether the material is where you think it is. An air-cooled
// barrel with four bolt bosses hanging off its deck flange sections at
// 3293.76 mm^2 where the sound one sections at 2586.90 — the difference is
// 706.9, exactly pi*15^2, the boss standing as its OWN island in a number
// that cannot say so
// (generators/README.md#single-cylinder-and-air-cooled-engines).
//
// It is not a verdict: real parts have islands in section, and a fork has two
// tines. It makes "is this feature actually joined to the rest here?" a
// question somebody can ask for the price of a section they were computing
// anyway — the regions come out of the same boolean, and were being thrown
// away.
//
// PER BODY, and two overlapping bodies are two regions. The document holds
// them as two solids and joining solids is what a Boolean (an extrude's
// `add`) is for; a caller asking whether a feature is joined is asking about
// a part that has been through that already.
// One boundary curve of a cut region. `kind` is "line", "arc" (a circle or a
// piece of one, which then carries centre and radius) or "other" for anything
// else, whose ends still bound it.
struct SectionSegment {
  std::string kind;
  glm::dvec3 from{0.0};
  glm::dvec3 to{0.0};
  glm::dvec3 center{0.0}; // arc only
  double radius = 0.0;    // arc only
};
struct SectionLoop {
  bool outer = false;
  std::vector<SectionSegment> segments;
};
struct SectionRegion {
  double area = 0.0;
  glm::dvec3 centroid{0.0};
  // The region's OUTLINE, only when asked for: an area and a centroid say a
  // brace is 34,466 mm2 somewhere near the middle, and recovering a part you
  // did not draw needs the shape. Off by default because it walks every edge
  // of the cut.
  std::vector<SectionLoop> loops;
};
std::optional<std::vector<SectionRegion>>
CrossSectionRegions(const std::vector<Body>& bodies, const glm::dvec3& origin,
                    const glm::dvec3& normal, bool withLoops = false);

// The area the cut ENCLOSES rather than the area it crosses: the plane's
// regions that are not material but are ringed by it, after the bodies' cut
// faces are joined (docs/inspect/README.md#enclosed-area). Four separate wall
// bodies that meet at the corners enclose the floor between them; a plate
// with a bore encloses the bore. A ring with a gap in it encloses nothing,
// and so answers 0 -- the honest answer when the walls do not close.
//
// Material of `bodies` standing inside the ring is not enclosed area (a
// column in a room takes its own footprint off the floor); leave a body out
// of `bodies` to count the area under it. 0 when the plane misses
// everything; nullopt on an OCC failure.
std::optional<double> SectionEnclosedArea(const std::vector<Body>& bodies,
                                          const glm::dvec3& origin,
                                          const glm::dvec3& normal);

// The section-cut cap faces (I3 v2, C4): one CADShape per body — the body's
// intersection with the section plane, lying on the plane — for rendering a
// filled cut face so a sectioned part reads solid. Same plane as
// CrossSectionArea. The returned vector aligns with `bodies` (a body that
// doesn't meet the plane yields an empty/invalid CADShape); empty on failure.
// The filled cut faces where `normal`/`origin`'s plane crosses each body,
// one entry per body (invalid where that body is not cut).
//
// `trimPlanes` are the OTHER active sections, in the same space as `bodies`,
// each {xyz = normal, w = distance} keeping dot(n,p) <= w. A cap must be cut
// back to their kept side or it juts out past the neighbouring cut — the
// "floating lid" you get when two sections meet.
// Caps are recomputed for every body on every frame the scene rebuilds,
// which makes SCRUBBING a mechanism with a section on cost an OCC half-space
// boolean per body per step: measured at 9.5 ms/step without a section and
// 913.6 with one on the air-cooled engine, 96x. Most of an assembly does not
// move between two poses of a mechanism, and a body that has not moved has
// the same cap.
//
// The key is `CADShape::PlacementId()` — geometry AND placement — plus the
// planes. Note what an entry HOLDS: the source shape as well as the cap.
// PlacementId mixes the TShape's address, and a freed TShape's address can
// be recycled by the next one allocated; a cache that kept only the answer
// would then serve it for a different shape. That is exactly how an earlier
// bbox cache came to fail a determinism test in parallel and pass alone.
// Holding the source keeps the address reserved for as long as the key
// naming it exists, and the cache is CLEARED WHOLESALE when it grows rather
// than evicting entries one at a time, so no key ever outlives its shape.
struct SectionCapCache {
  struct Entry {
    CADShape source;
    CADShape cap;
  };
  std::unordered_map<std::string, Entry> entries;
  uint64_t hits = 0, misses = 0;
  void Clear() {
    entries.clear();
    hits = 0;
    misses = 0;
  }
};

std::vector<CADShape>
SectionCaps(const std::vector<Body>& bodies, const glm::dvec3& origin,
            const glm::dvec3& normal,
            const std::vector<glm::dvec4>& trimPlanes = {},
            SectionCapCache* cache = nullptr);

// Distance from a point on (or near) a face of `body` to the face's nearest
// boundary edge (outer outline or inner opening). `inside` is true when the
// point projects inside the face; when false (outside or inside an opening)
// `clearanceMm` is negative (-distance to boundary).
struct FaceClearance {
  bool inside = false;
  double clearanceMm = 0.0;
};
std::optional<FaceClearance> FacePointClearance(const Body& body, int faceIndex,
                                                const glm::dvec3& localPoint);

// Longer-direction frame of a planar face in body-local space, from its
// minimum-width oriented bounding rectangle.
struct PlanarFaceSpan {
  glm::dvec3 origin{0.0};
  glm::dvec3 longDir{1.0, 0.0, 0.0};
  glm::dvec3 perpDir{0.0, 1.0, 0.0};
  glm::dvec3 normal{0.0, 0.0, 1.0};
  double minS = 0.0, maxS = 0.0;
  double minW = 0.0, maxW = 0.0;
};
std::optional<PlanarFaceSpan> PlanarFaceAxis(const Body& body, int faceIndex);

// Face indices (0-based TopExp_Explorer order) sharing `edgeIndex` (0-based
// TopExp::MapShapes order).
std::vector<int> AdjacentFaceIndices(const Body& body, int edgeIndex);

// Sample `edgeIndex` at arc length `sMm` (in [0, totalLengthMm]) and compute
// the unit tangent and the in-plane direction pointing INTO `faceIndex`.
struct EdgeSample {
  double totalLengthMm = 0.0;
  glm::dvec3 point{0.0};
  glm::dvec3 tangent{0.0};
  glm::dvec3 inward{0.0};
};
std::optional<EdgeSample> SampleEdgeOnFace(const Body& body, int edgeIndex,
                                           int faceIndex, double sMm);

} // namespace Measure
