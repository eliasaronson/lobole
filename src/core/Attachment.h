// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// What HOLDS each part of an assembly to its ground
// (docs/assemblies/README.md#joints-and-attachment).
//
// A mate places a part; it does not hold it. An assembly can be placed
// perfectly by fastened mates and have nothing physical holding half of it:
// a seat with no bolts, a firewall that only touches the frame. This is the
// graph that says so: one node per leaf part (assembly::Flatten's visible
// leaves), an edge for each thing that physically joins two of them -- a
// joint whose faces touch, a screw whose shank passes through them, a
// bearing seated in them, a kinematic mate through such a seat -- each
// credited only when the geometry agrees. Every leaf with no path to the
// ground is reported with what it DOES have: mates, the parts it touches,
// its nearest neighbour.

#include "core/AssemblySolve.h"
#include "core/Occurrence.h"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace attach {

// A joint's faces may be this far apart and still hold (a weld bridges a
// fit-up gap; a face modelled a hair off its tube is not a part in the air).
inline constexpr double kJointTouchMm = 0.1;
// A seat part (a bearing, a rod end, a ball) holds what it touches within
// this: a press fit, or a ball in its ring at the drawn clearance.
inline constexpr double kSeatTouchMm = 0.05;
// A kinematic mate through a seat part holds its two sides while they lie
// within this of each other: a running clearance, not a gap in the air.
inline constexpr double kSeatMateMm = 0.5;
// What the report calls "touching" for a part that floats.
inline constexpr double kTouchMm = 0.05;
// How far the report looks for a floating part's nearest neighbour.
inline constexpr double kNearSearchMm = 100.0;

// A leaf (or a sub-assembly and everything in it) named by the caller: a
// top-level occurrence id (with optional `innerPath` down into a
// sub-assembly), or a path of occurrence NAMES ("Frame (car)/Frame") as
// FlatInstance::path spells it. Exactly one of occurrence or path.
struct LeafRef {
  uint64_t occurrence = 0;
  std::string path;
  std::vector<uint64_t> innerPath;
};

// What a leaf is, to the graph.
enum class Role { Part, Screw, Nut, Washer, Seat };

// The holds an edge credits besides a joint (whose kinds are
// DocumentIO::JointKindNames()): check_attachment counts each by name, one
// member per kind (remote::AttachmentCredited), so the list is here once.
inline constexpr const char* kHoldFastener = "fastener";
inline constexpr const char* kHoldSeat = "seat";
inline constexpr const char* kHoldMate = "mate";
inline constexpr const char* kHoldRoute = "route";
inline constexpr const char* kHoldSpring = "spring";
inline constexpr std::array<const char*, 5> kOtherHolds{
    kHoldFastener, kHoldSeat, kHoldMate, kHoldRoute, kHoldSpring};

// One credited edge.
struct Edge {
  size_t a = 0, b = 0;
  std::string kind; // a joint kind, or one of kOtherHolds
  std::string via;  // what holds them, by name
};

// Something that would hold if its geometry agreed, and does not.
struct Refusal {
  std::string kind; // a joint kind, "fastener" or "mate"
  std::string name; // the joint's, the screw's path, the mate's
  uint64_t id = 0;  // the joint's or the mate's id in its document; 0 else
  std::string why;
  std::optional<double> gapMm;
};

// What a floating leaf has instead of a hold. Its touching and nearest are
// read off the tessellations (a lower bound, within their deflections): a
// report, not a measurement, and a fraction of the cost of extrema on a car.
struct Has {
  std::map<std::string, int> mates; // by mate type
  std::vector<size_t> touching;     // leaves within kTouchMm
  std::optional<size_t> nearest;    // the nearest other leaf...
  double nearestMm = 0.0;           // ...and how far
  std::string line;                 // all of it, in one sentence
};

// The work a check did, by kind: what `occurrences` limits and a second
// check after a small edit reuses. Counted, never timed, so a test can say
// "less work" without a clock.
struct Work {
  size_t explored = 0; // leaves whose holds were looked for
  // Measured now rather than reused, each:
  size_t joints = 0;     // a joint's face gap
  size_t screws = 0;     // a screw's shank traversed
  size_t seatPairs = 0;  // a seat against a leaf it may touch
  size_t mates = 0;      // a mate through a seat
  size_t exactPairs = 0; // exact face-to-face distances among them
  size_t reused = 0;     // answers taken from the cache instead
};

struct Report {
  std::vector<std::string> paths; // per leaf: FlatInstance::path
  std::vector<uint64_t> roots;    // per leaf: its top-level occurrence
  std::vector<Role> roles;        // per leaf
  std::vector<size_t> leaves;     // the visible leaves checked
  std::vector<size_t> ground;     // leaf indices
  std::vector<Edge> edges;
  std::vector<Refusal> refused;
  // The leaves that must reach ground and do not, grouped by the piece they
  // form among themselves (what holds a piece together but not to ground).
  std::vector<std::vector<size_t>> floating;
  std::map<size_t, Has> has;           // per floating leaf
  std::vector<std::string> pieceLines; // per floating piece, one sentence
  size_t checked = 0;                  // the leaves that had to reach ground
  size_t hidden = 0;                   // invisible leaves, left out
  // With `only`, the graph is built out from those leaves until each reaches
  // the ground (or its piece is whole), so edges and refusals are the ones
  // met on the way, not the assembly's.
  bool limited = false;
  Work work;
  bool Ok() const { return floating.empty(); }
};

// What a check keeps between runs
// (docs/assemblies/README.md#joints-and-attachment): each body's deep copy
// and collision mesh, by the shape it was
// taken of, and every answer the graph is built from, by exactly what it
// read -- the bodies and where they are placed. A second check after an
// edit measures only what the edit moved. Thread-safe; bounded.
class Cache;
std::shared_ptr<Cache> NewCache();
// Empties it: every copy, mesh and answer. Each record holds its SOURCE
// shape too, so a cache kept past its project kept every body of it.
void Clear(Cache& cache);

// Everything a check reads, taken on the main thread: the leaves, their
// bodies (deep copies when `copies`, so a worker may read them while the
// frame meshes the documents), the screws' sizes, the joints' faces
// resolved, the mates, the ground and what must reach it. `cache` null
// takes a fresh one for this check alone. Throws what Check throws for an
// unknown or ambiguous reference, and nothing else.
struct Input;
std::shared_ptr<const Input>
Prepare(const AssemblyDocument& top,
        const std::vector<assembly::FlatInstance>& leaves,
        const assembly::AssemblyResolver& asmById,
        const std::vector<LeafRef>& ground, const std::vector<LeafRef>& only,
        std::shared_ptr<Cache> cache, bool copies);

// The graph over a prepared input, on any thread: no Document is read.
// `cancel` is read between pieces (a cancelled check throws Cancelled);
// `fraction` is written 0..1. `threads` 0 takes parallel::Workers().
struct Cancelled : std::runtime_error {
  Cancelled() : std::runtime_error("the attachment check was cancelled") {}
};
Report Run(const Input& input, const std::atomic<bool>* cancel = nullptr,
           std::atomic<double>* fraction = nullptr, size_t threads = 0);

// The graph and its verdict. `leaves` is assembly::Flatten of `top`;
// `asmById` resolves the sub-assemblies whose joints and mates are read.
// `ground` empty takes the leaves fixed at every level, and REFUSES (throws,
// naming the pieces) when those are not one held piece: `fixed` anchors the
// solve and does not say what holds what. `only` non-empty limits which
// leaves must reach ground. An unknown or ambiguous reference throws naming
// what there is.
// Prepare (no copies) and Run, here and now.
Report Check(const AssemblyDocument& top,
             const std::vector<assembly::FlatInstance>& leaves,
             const assembly::AssemblyResolver& asmById,
             const std::vector<LeafRef>& ground,
             const std::vector<LeafRef>& only = {},
             std::shared_ptr<Cache> cache = nullptr, size_t threads = 0);

// The leaf a connector of `top` names: [occurrence] + innerPath. nullopt when
// it reaches no leaf part (a gone occurrence, a sub-assembly with no path).
std::optional<size_t> LeafOf(const std::vector<assembly::FlatInstance>& leaves,
                             const std::vector<uint64_t>& idPath);

// How far apart two named faces of two placed leaves are, mm; or why that
// cannot be said (a face that no longer resolves names itself). A face a
// later feature modified -- a hole drilled through it -- is followed to the
// one face it became (assembly::FollowedFace), as a seat's is.
struct FaceGap {
  std::optional<double> mm;
  std::string why;
};
FaceGap GapBetween(const assembly::FlatInstance& a, const ElementRef& faceA,
                   const assembly::FlatInstance& b, const ElementRef& faceB);

// A named edge of a placed leaf as `samples` + 1 points along it, world mm
// (empty when the name does not resolve).
std::vector<glm::dvec3> EdgePoints(const assembly::FlatInstance& leaf,
                                   const ElementRef& edge, int samples);

// A joint's toe lines: each boundary edge of one side's face that lies on
// the other side's face all along it (within `tolMm`), as a polyline in
// world mm -- where a fillet weld's toe runs, and what a drawing's weld
// note points at (docs/drawings/README.md#weld-notes). Empty when a face
// does not resolve or nothing lies on the other.
std::vector<std::vector<glm::dvec3>> WeldToes(const assembly::FlatInstance& a,
                                              const ElementRef& faceA,
                                              const assembly::FlatInstance& b,
                                              const ElementRef& faceB,
                                              double tolMm);

// A joint mate's sides in `top` as leaves, and their faces' gap: what
// add_mate {joint} and the joint tool check before adding one, and the
// check credits.
FaceGap JointGap(const Mate& joint,
                 const std::vector<assembly::FlatInstance>& leaves);

// Every joint mate of the tree
// (docs/assemblies/README.md#joints-and-attachment): each document's, read
// through every placement of it. `prefix` is the placement ids from `top` down
// to the document that holds it, so a side's leaf is prefix + [occurrence] +
// innerPath and the joint's own path is prefix + [mate id] (what a weld note
// names). Mates the active configuration suppresses there are left out.
struct JointMateAt {
  const AssemblyDocument* doc = nullptr;
  const Mate* mate = nullptr;
  std::vector<uint64_t> prefix;
  std::vector<uint64_t> Path() const; // prefix + [mate->id]
  std::vector<uint64_t> SidePath(bool b) const;
};
std::vector<JointMateAt> JointMates(const AssemblyDocument& top,
                                    const assembly::AssemblyResolver& asmById);
// The joint mate at `path` (prefix + mate id), or nullopt.
std::optional<JointMateAt>
FindJointMate(const AssemblyDocument& top,
              const assembly::AssemblyResolver& asmById,
              const std::vector<uint64_t>& path);
// "12" for a top-level joint, "3/7/12" for one inside placements: how an
// answer or a refusal writes a joint's path.
std::string JointPathText(const std::vector<uint64_t>& path);

// The touching face pairs of two placed leaves: what add_mate {joint} without
// faces joins (docs/assemblies/README.md#joints-and-attachment). Each pair
// is two NAMED faces within kJointTouchMm whose normals face each other
// there (a box's side meeting a plate along its bottom edge is not a pair),
// the most contact first: `contactMm2` estimates the area they share (0 for
// a line contact, a tab's end on a tube). `gapMm` is the leaves' nearest
// distance when nothing touches. `cache` (optional): the bodies' meshes and
// boxes are kept there (a check's cache), so asking again after an edit
// derives only the bodies it made new; without it every body is derived
// for this call alone.
struct Touching {
  struct Pair {
    ElementRef a, b;
    double gapMm = 0.0;
    double contactMm2 = 0.0;
  };
  // Two named faces that meet without facing each other there: one part's
  // face runs through the other's (a foot that leans into the surface it
  // stands on), with each one's outward normal where they meet.
  struct Crossing {
    Pair pair;
    glm::dvec3 normalA{0.0}, normalB{0.0};
  };
  std::vector<Pair> pairs;
  std::optional<double> gapMm; // set when `pairs` is empty
  // told when `pairs` is empty, for what a joint refused on `gapMm` 0 says
  std::vector<Crossing> crossings;
  bool unnamed = false; // they meet on a face nothing can name
};
class Cache;
// The bodies TouchingFaces and the checks have derived (meshed, boxed) on
// this thread: for tests, which count it.
[[nodiscard]] size_t BodiesDerivedOnThisThread();
Touching TouchingFaces(const assembly::FlatInstance& a,
                       const assembly::FlatInstance& b, Cache* cache = nullptr);

// Named faces of `leaf` within `kJointTouchMm` of `atMm` (assembly
// coordinates), closest first, with outward normals in assembly coordinates.
// When none is within reach, `nearestFace` and `nearestMm` name the closest
// named face on `leaf`.
struct PointFaceCandidate {
  ElementRef face;
  glm::dvec3 normal{0.0};
  double distanceMm = 0.0;
  int bodyIndex = -1;
  int faceIndex = -1;
};
struct PointFaceResult {
  std::vector<PointFaceCandidate> candidates;
  std::optional<ElementRef> nearestFace;
  std::optional<double> nearestMm;
  std::string why;
};
PointFaceResult NamedFacesAtPoint(const assembly::FlatInstance& leaf,
                                  const glm::dvec3& atMm);

// Outward normal of a named face on `leaf` at the point on it nearest
// `atMm` (both in assembly coordinates). Follows later modifications as
// Check follows them.
std::optional<glm::dvec3> FaceNormalNear(const assembly::FlatInstance& leaf,
                                         const ElementRef& face,
                                         const glm::dvec3& atMm);

// Joining sets of leaves where they touch: every leaf under `a` paired with
// every leaf under `b` (or leaves of `a` with each other when `b` is empty).
// Shares leaf-box, body-box and collision-mesh pruning with Check.
struct JoinWork {
  size_t pairs = 0;
  size_t afterBoxes = 0;
  size_t afterWithin = 0;
  size_t touchingPairs = 0;
  size_t exactPairs = 0;
  size_t reused = 0;
};
struct JoinPlanMate {
  size_t leafA = 0;
  size_t leafB = 0;
  std::string pathA;
  std::string pathB;
  std::vector<uint64_t> idPathA;
  std::vector<uint64_t> idPathB;
  Touching::Pair pair;
};
struct JoinPlanApart {
  size_t leafA = 0;
  std::string path;
  std::optional<std::string> body;
  std::optional<uint64_t> bodyFeatureId;
  std::optional<size_t> nearestLeaf;
  std::optional<std::string> nearestPath;
  std::optional<double> gapMm;
};
struct JoinPlanAlike {
  size_t leafA = 0;
  size_t leafB = 0;
  std::string pathA;
  std::string pathB;
  std::vector<Touching::Pair> pairs;
};
struct JoinPlanSamePlacement {
  size_t leafA = 0;
  size_t leafB = 0;
  std::string pathA;
  std::string pathB;
  uint64_t documentId = 0;
  std::string placementName;
};
struct JoinPlan {
  std::vector<JoinPlanMate> mates;
  std::vector<JoinPlanApart> apart;
  std::vector<JoinPlanAlike> alike;
  std::vector<JoinPlanSamePlacement> samePlacement;
  JoinWork work;
};
struct JoinInput;
std::shared_ptr<const JoinInput>
PrepareJoin(const AssemblyDocument& top,
            const std::vector<assembly::FlatInstance>& leaves,
            const std::vector<LeafRef>& a, const std::vector<LeafRef>& b,
            bool all, bool perBody, std::shared_ptr<Cache> cache, bool copies);
JoinPlan RunJoin(const JoinInput& input,
                 const std::atomic<bool>* cancel = nullptr,
                 std::atomic<double>* fraction = nullptr, size_t threads = 0);
JoinPlan PlanJoinSets(const AssemblyDocument& top,
                      const std::vector<assembly::FlatInstance>& leaves,
                      const std::vector<LeafRef>& a,
                      const std::vector<LeafRef>& b, bool all, bool perBody,
                      std::shared_ptr<Cache> cache = nullptr,
                      size_t threads = 0);

// The joints' fused pieces (weld and braze): each a set of leaves joined by
// one of those whose faces touch, two leaves or more. What the BOM calls a
// weldment.
std::vector<std::vector<size_t>>
Weldments(const AssemblyDocument& top,
          const std::vector<assembly::FlatInstance>& leaves,
          const assembly::AssemblyResolver& asmById);

} // namespace attach
