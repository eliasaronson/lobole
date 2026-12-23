// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// What a route is measured and steered against
// (docs/assemblies/routing.md#clearance): the bodies near it, each placed
// with its mesh. ONE measure, for the clearance row every solve answers, for
// the solve that keeps a run clear and for route_report, so the run the
// solve calls clear is clear by exactly what the report measures.
//
// Two halves. `Leaves` is the flattened assembly (every visible,
// non-reference body but the route parts'), made on the main thread: it
// holds the bodies' shapes, and fetching a mesh writes a triangulation onto
// a shape. `Field` is what a solve is handed: the leaves inside one box with
// their meshes, no shape in it, immutable -- asked from any thread.

#include "core/AssemblySolve.h"
#include "core/Route.h"

#include <glm/glm.hpp>

#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

class CADShape;
struct Route;

namespace collide {
class Mesh;
struct ShapeCopies;
} // namespace collide

namespace route {

struct ResolvedNode;
struct Resolution;

// Another route's run as an obstacle
// (docs/assemblies/routing.md#routes-keep-clear-of-each-other): one
// branch's sampled centreline and its radius, its distance the polyline's
// -- no mesh, no kernel. `padMm` is what the pair asks beyond the clearance
// of the route measuring it (the larger of the two routes' clearances
// less its own); `deflectionMm` how far the run may be off the polyline
// between two samples (the sagitta c^2 / 8R of its longest curved chord on
// its tightest radius; a rigid run's straights are on their line).
struct TubeLine {
  std::vector<glm::dvec3> points;
  double radiusMm = 0.0, padMm = 0.0, deflectionMm = 0.0;
  // Per segment (points[i] to points[i + 1]), 1 where it is in the stretch
  // the route measuring it shares with this run (SharedStretches): a point
  // of that route nearest such a segment is not measured against it. Empty:
  // nothing shared.
  std::vector<char> shared;
  // the points in runs of kChunk segments, each run's box: what a distance
  // skips a run by
  static constexpr size_t kChunk = 16;
  std::vector<Box> chunks;
  TubeLine(std::vector<glm::dvec3> pts, double radius, double pad,
           double deflection, std::vector<char> sharedSegments = {});
  // The distance from `p` to the centreline, looked for under `below`
  // (infinity when nothing is nearer); `at`, when given, the nearest point;
  // `segment`, the segment it is on.
  double Distance(const glm::dvec3& p, double below, glm::dvec3* at = nullptr,
                  glm::dvec3* along = nullptr, size_t* segment = nullptr) const;
};

// One body near a route.
struct FieldLeaf {
  std::string path; // "Systems (car)/Cooling/Radiator", what a row names
  uint64_t root = 0;
  std::vector<uint64_t> inner;
  size_t body = 0;      // its index among the part's bodies
  std::string bodyName; // that body's name, for a refusal to say
  glm::dmat4 world{1.0}, inverse{1.0};
  Box box; // the body's box, placed
  std::shared_ptr<const collide::Mesh> mesh;
  // The routes an opening of the assembly lets through this body
  // (docs/assemblies/routing.md#a-route-through-its-opening): Own marks it
  // 2 for them, and the clearance leaves it out where the run crosses it.
  std::vector<uint64_t> passedBy;
  // The routes this body is a grommet of, seated in an opening they pass
  // (docs/assemblies/routing.md#allowance-and-the-grommet): Own marks it 1
  // for them, as the fitting a stop is in.
  std::vector<uint64_t> fitFor;
  // Another route's branch (`route`, its id; `path` "route 'Name'",
  // `body` the branch) rather than a body: no mesh.
  std::shared_ptr<const TubeLine> tube;
  uint64_t route = 0;
  // The pair is bundled (docs/assemblies/routing.md
  // #routes-keep-clear-of-each-other): Shares, a stretch of `tube` is
  // shared; NamedOnly, one names the other in `bundled_with` but no stop of
  // the two stands together, so nothing is.
  enum class Bundle : char { None, Shares, NamedOnly };
  Bundle bundle = Bundle::None;
  // A body's, from Leaves: a hash of what and where it is, to the bit
  // (Leaves::Key's is to the nanometre), and a bound of its mesh's
  // deflection that needs no mesh. What Asked::KeyOver reads.
  uint64_t identity = 0;
  double deflectionMm = 0.0;
};
// The order a field keeps its leaves in.
bool LeafBefore(const FieldLeaf& a, const FieldLeaf& b);

// What a measure of a route's run reads (Field::Own): every leaf, the
// bodies only (the `clearance` row), or the other routes only (the
// `route_clearance` row).
enum class Measure { All, Bodies, Routes };

// A run's gap to the bodies: its tube's surface to theirs, less the mesh's
// deflection (negative: in it).
struct FieldGap {
  bool any = false;   // a body within the horizon
  double gapMm = 0.0; // the tube's surface to the body's
  std::string body;   // the leaf's path
  size_t leaf = SIZE_MAX;
  glm::dvec3 at{0.0};  // the centreline point it is nearest
  bool inside = false; // the centreline is inside the body
  double deflectionMm = 0.0;
};

// A point of a run measured, with its tube's radius.
struct Probe {
  glm::dvec3 p{0.0};
  double radius = 0.0;
  bool first = false; // of its branch: the run does not come from the one
                      // before it in the list
  // False within a stop's stub and a diameter: no gap is taken there. It is
  // still where the run goes, which says where it passes an opening.
  bool measured = true;
};

class Field {
public:
  Field() = default;
  // Ordered by path (then root, inner path and body): a field given its
  // leaves in any order answers alike.
  explicit Field(std::vector<FieldLeaf> leaves);
  const std::vector<FieldLeaf>& Leaves() const { return m_leaves; }

  // Which leaves a route does not measure: those a stop of it is a frame
  // of (the fitting that holds the run there) or a grommet it passes, by
  // index, marked 1; and,
  // marked 2, the panels an opening lets it through, which it does not
  // measure where it crosses them (docs/assemblies/routing.md
  // #a-route-through-its-opening).
  // With `m`, the leaves it does not read are marked 1 too.
  std::vector<char> Own(const Route& r, Measure m = Measure::All) const;
  // Whether a leaf of another route is in it and not bundled with `r`.
  bool HasRoutes(const Route& r) const;

  // The least gap of `pts` to the bodies, looked for within `horizonMm` of
  // the tube's surface (none nearer: `any` false); leaves marked in `own`
  // skipped. `perLeaf`, when given, gets each leaf's least (any false where
  // none was within). `stopBelowMm`: the first gap found under it is
  // answered at once -- a gap the least is no greater than, all a caller
  // that only asks "nearer than this?" needs.
  FieldGap
  Least(const std::vector<Probe>& pts, double horizonMm,
        const std::vector<char>& own, std::vector<FieldGap>* perLeaf = nullptr,
        double stopBelowMm = -std::numeric_limits<double>::infinity()) const;

  // The gap at one point, to every body but the `own`: Least of one probe.
  FieldGap Gap(const glm::dvec3& point, double radius, double horizonMm,
               const std::vector<char>& own) const;

  // Per leaf marked 2 in `own` (the rest empty), which of `pts` -- a run's
  // probes in order -- Least leaves out against it: where the run passes
  // through its opening there. For a caller that asks the probes one by
  // one, which alone cannot tell.
  std::vector<std::vector<char>> Passed(const std::vector<Probe>& pts,
                                        double horizonMm,
                                        const std::vector<char>& own) const;

  // The unit direction out of leaf `leaf` at `point` (assembly frame): from
  // its nearest surface point to `point`, or -- inside it -- toward that
  // surface. Zero when the mesh has nothing to say.
  glm::dvec3 Away(size_t leaf, const glm::dvec3& point) const;

  // A route's clearance as route_report and the solve's row measure it: its
  // branches' centrelines at 2 mm at most, each with its tube's radius,
  // outside every stop's stub (and a diameter) of it along the run, against
  // every body but a stop's own part. `nearest`, when given, gets the
  // nearest few bodies, one row each.
  FieldGap Worst(const Route& r, const Solved& s,
                 const std::vector<ResolvedNode>& nodes, double horizonMm,
                 std::vector<FieldGap>* nearest = nullptr,
                 Measure m = Measure::All) const;

private:
  std::vector<FieldLeaf> m_leaves;
};

// One branch's centreline at 2 mm at most, as Worst reads it; not `measured`
// within each stop's stub and a diameter along it.
// `arc`, when given, gets each probe's arc length along the branch.
std::vector<Probe> BranchProbes(const Solved::Branch& b,
                                const std::vector<ResolvedNode>& nodes,
                                std::vector<double>* arc = nullptr);

// Leaves::Key and the selection Take makes, over leaves copied out of a
// Leaves (LeafAt, IdentityAt) in its order: the same answers, on any
// thread.
uint64_t KeyOver(const std::vector<FieldLeaf>& leaves,
                 const std::vector<uint64_t>& identity, const Reach& reads);
std::vector<size_t> Meeting(const std::vector<FieldLeaf>& leaves,
                            const Reach& reads);

// The flattened assembly a route's field is taken from (main thread).
class Leaves {
public:
  // `to`, when not empty, narrows them to the leaves under those
  // occurrences (paths of ids from the top: a root, or a root and the ids
  // inside it).
  Leaves(const AssemblyDocument& asmDoc, const assembly::PartResolver& parts,
         const assembly::AssemblyResolver& assemblies,
         const std::vector<std::vector<uint64_t>>& to = {});
  const std::string& Error() const { return m_error; }
  size_t Size() const { return m_leaves.size(); }
  // How many have been made in this process: what a test counts to show
  // that a route without a clearance never flattens the assembly.
  static uint64_t MadeCount();

  // What a solve that reads `reads` read: a hash over the leaves whose box
  // meets it, in path order, of each one's part content (its chain hash),
  // its hand, its body and its placement. No mesh is touched. The same in
  // another process for the same bodies, so a saved solution keeps it
  // (docs/assemblies/routing.md#a-saved-solution); a part with no chain
  // hash keys on its instance, salted per process, and never matches one.
  uint64_t Key(const Reach& reads) const;
  // The leaves whose box meets `reads`, their meshes fetched now (meshing
  // writes the shape: the main thread's job).
  std::shared_ptr<const Field> Take(const Reach& reads) const;
  // The same leaves where they lie, without their meshes.
  std::vector<const FieldLeaf*> Near(const Reach& reads) const;

  // Leaf `i` (path order) without its mesh, its body's shape and the
  // identity Key hashes: what a caller copies to answer Key and Take on
  // another thread (KeyOver, Meeting), meshing the shapes itself.
  const FieldLeaf& LeafAt(size_t i) const { return m_leaves[i].leaf; }
  const CADShape* ShapeAt(size_t i) const { return m_leaves[i].shape.get(); }
  uint64_t IdentityAt(size_t i) const { return m_leaves[i].identity; }

  // The leaves placed again from `asmDoc`'s top-level placements, as a
  // drag moves them: no flatten, no shape read. True when one moved. Each
  // leaf keeps its place inside its top-level occurrence (a flexible
  // placement's inner poses are not read again).
  bool Repose(const AssemblyDocument& asmDoc);

  // Where each leaf stands in the assembly flattened at another pose, in the
  // leaves' order, for PlacedAt; nullopt when `flat` is not the same leaves
  // posed (an assembly cut that moved makes another shape of one).
  std::optional<std::vector<glm::dmat4>>
  WorldsIn(const std::vector<assembly::FlatInstance>& flat) const;
  // These leaves standing at `worlds`: what Leaves of the posed assembly
  // are, without reading a document, on any thread.
  Leaves PlacedAt(const std::vector<glm::dmat4>& worlds) const;
  // For a Take on a worker, called on the main thread: the bodies not yet
  // meshed are copied into `copies` (shared by every Leaves of one job), and
  // Take meshes the copy (collide::WarmOnCopies): the same mesh, filed where
  // Take would file it. `within`: only the bodies there, all the Takes ask.
  void MeshOnCopies(const std::shared_ptr<collide::ShapeCopies>& copies,
                    const Reach* within = nullptr);

private:
  struct L {
    FieldLeaf leaf;
    // the body's shape: the leaf's own handle on it, so that leaves handed
    // to a worker outlive an edit of the part
    std::shared_ptr<const CADShape> shape;
    const Document* part = nullptr; // compared, never read
    uint64_t identity = 0;
    // what Repose reads: the top-level placement the leaf was made at, its
    // box in its own frame, and what its identity hashes besides its place
    glm::dmat4 rootAt{1.0};
    Box local;
    // What the leaf's shape is: its part's chain hash (TipChainHash, what
    // baked geometry is checked by), the same in every process; 0 when the
    // part has none, and then its instance and version, salted per process.
    uint64_t content = 0;
    uint64_t instance = 0, version = 0;
    bool mirrored = false;
    uint64_t createdBy = 0; // the feature that made its body
  };
  // `l`'s inverse, box and identity from its world placement
  static void Place(L& l);
  std::vector<L> m_leaves;
  // the bodies a panel had before its openings, which its leaves point into
  // (BodiesBefore): kept alive as long as they are
  std::vector<std::shared_ptr<const std::vector<Body>>> m_held;
  std::string m_error;
  std::shared_ptr<const collide::ShapeCopies> m_copies;
};

// Hands a solve the field of the box it reads (core/RouteSolve.h).
using FieldFor =
    std::function<std::shared_ptr<const Field>(const Reach& reads)>;

// Routes against each other
// (docs/assemblies/routing.md#routes-keep-clear-of-each-other).

// Whether `r` is steered clear of what is around it: a hose or a cable
// keeping a clearance. Nothing moves a rigid line or a run keeping none.
bool Steers(const Route& r);
// The order the routes are solved in, as indices into `routes`: those that
// do not steer, then the rest; within each higher `priority` first, then
// lower id. A route keeping a clearance is held clear of the runs before
// it, never after: a later route yields.
std::vector<size_t> SolveOrder(const std::vector<const Route*>& routes);
std::vector<size_t> SolveOrder(const std::vector<Route>& routes);

// One route's run, as the routes after it are measured against it.
struct Tube {
  uint64_t route = 0;
  std::string name;
  std::optional<double> clearanceMm;
  std::vector<uint64_t> bundledWith;
  std::shared_ptr<const Solved> run;
  // per branch: its centreline and radius (TubeLine without the pad)
  std::vector<std::shared_ptr<const TubeLine>> lines;
  std::vector<Box> boxes; // per branch, grown by its radius and deflection
  std::vector<size_t> branchOf; // per line: its branch in run->branches
  // a hash of the route id and its run, to the nanometre
  uint64_t identity = 0;
};
Tube MakeTube(const Route& r, std::shared_ptr<const Solved> run);

// The stretch a later route shares with an earlier one's run, per branch
// of the earlier run: arc-length intervals along it
// (docs/assemblies/routing.md#routes-keep-clear-of-each-other). A stop of
// each shares when the two stand at one point along one axis (one bore
// holds both runs), or -- the pair bundled by name, either naming the
// other in `bundled_with` -- when they stand nearer than the pair can keep
// clear (centre to centre under both radii and its clearance). Around each
// shared stop: the later stop's stub and the lead over which the later run
// can bend clear of the earlier (BundleLeadMm); between two shared stops
// next to each other along both runs, the whole span.
struct SharedStretch {
  // per line of the tube (Tube::lines), the intervals along its branch
  std::vector<std::vector<std::pair<double, double>>> perBranch;
  bool named = false; // one names the other in bundled_with
  bool Any() const {
    for (const auto& b : perBranch)
      if (!b.empty())
        return true;
    return false;
  }
};
// The size of a run as a stretch reads it: its radius and the radius it
// bends no tighter than (a loom's: its whole bundle's).
struct RunSize {
  double radiusMm = 0.0, bendMm = 0.0;
};
RunSize SizeOf(const Section& s);
SharedStretch SharedStretches(const Route& r,
                              const std::vector<ResolvedNode>& nodes,
                              const RunSize& size, const Tube& t);
// The shortest run along which a tube leaving a place beside another,
// bending away from it at its minimum radius `bendMm` (0: square at once)
// while the other holds its line, comes `apartMm` further from it: on its
// arc R (1 - cos(s / R)), straight on past a quarter turn. Only the later
// route of a pair moves, so the lead is its own.
double BundleLeadMm(double apartMm, double bendMm);

// The leaves of the tubes among `before` that `r` (of `size`) is measured
// against within `reads`, each with the stretch it shares with `r`, and
// their key: a hash over each one's identity, branch, pad and shared
// stretch, 0 when there are none.
std::vector<FieldLeaf> TubeLeaves(const Route& r,
                                  const std::vector<ResolvedNode>& nodes,
                                  const RunSize& size,
                                  const std::vector<Tube>& before,
                                  const Reach& reads, uint64_t* key);
// A field key over bodies and tubes: the bodies' alone when no tube is in
// reach, so a run with no other route near keeps the key it had.
uint64_t CombineKeys(uint64_t bodies, uint64_t tubes);
// `bodies` with `tubes` added (null stays null: nothing to measure).
std::shared_ptr<const Field> WithTubes(std::shared_ptr<const Field> bodies,
                                       std::vector<FieldLeaf> tubes);

// The gap between two routes, measured from the later one's side as its
// solve measures it: its run's probes (outside its own stops' stubs)
// against the earlier one's tube. `limitMm` the larger clearance the two
// keep (none: measured, not checked).
struct PairGap {
  uint64_t earlier = 0, later = 0;
  std::string earlierName, laterName;
  FieldGap gap; // gapMm the true gap, the pad added back
  std::optional<double> limitMm;
  // bundled: measured outside the stretch the two share (Shares), or along
  // its whole length though one names the other (NamedOnly)
  FieldLeaf::Bundle bundle = FieldLeaf::Bundle::None;
};
struct PairRoute {
  const Route* route = nullptr;
  std::shared_ptr<const Solved> run;
  std::vector<ResolvedNode> nodes;
};
// Every pair of `routes` (in SolveOrder) within the horizon of the larger
// clearance, a bundled pair measured outside the stretch it shares (a
// later route's size its run's section's). `only`, when not 0, only the
// pairs with that route in them.
std::vector<PairGap> PairGaps(const std::vector<PairRoute>& routes,
                              uint64_t only = 0);
// The route_clearance row of route `id` from the pairs it is in: the
// tightest against its limit (fail before pass), or nullopt when no pair
// of it is checked and it keeps no clearance.
std::optional<Check> RouteClearanceCheck(const Route& r,
                                         const std::vector<PairGap>& pairs);
// The solve's own route_clearance row: `g`, the run's least gap to the
// routes in `field` (Measure::Routes), each pair's limit its pad over r's
// clearance.
Check RouteClearanceRow(const Route& r, const Field& field, const FieldGap& g);

// How far past its `clearanceMm` a clearance looks for the nearest body:
// one further than that is reported as "nothing within" it.
inline constexpr double kClearanceHorizonMm = 50.0;

// The clearance check's row (docs/assemblies/routing.md#clearance) of a
// route that declares `clearanceMm`: `g` looked for within `horizonMm` of
// the run's surface.
Check ClearanceCheck(const Route& r, const FieldGap& g, double limitMm,
                     double horizonMm);

} // namespace route
