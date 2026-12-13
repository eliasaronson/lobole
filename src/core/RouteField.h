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
#include <string>
#include <vector>

class CADShape;
struct Route;

namespace collide {
class Mesh;
}

namespace route {

struct ResolvedNode;
struct Resolution;

// One body near a route.
struct FieldLeaf {
  std::string path; // "Systems (car)/Cooling/Radiator", what a row names
  uint64_t root = 0;
  std::vector<uint64_t> inner;
  size_t body = 0; // its index among the part's bodies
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
};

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
  std::vector<char> Own(const Route& r) const;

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
                 std::vector<FieldGap>* nearest = nullptr) const;

private:
  std::vector<FieldLeaf> m_leaves;
};

// The points Worst measures on one branch: its centreline at 2 mm at most,
// outside each stop's stub and a diameter along it.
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

  // Leaf `i` (path order) without its mesh, its body's shape and the
  // identity Key hashes: what a caller copies to answer Key and Take on
  // another thread (KeyOver, Meeting), meshing the shapes itself.
  const FieldLeaf& LeafAt(size_t i) const { return m_leaves[i].leaf; }
  const CADShape* ShapeAt(size_t i) const { return m_leaves[i].shape; }
  uint64_t IdentityAt(size_t i) const { return m_leaves[i].identity; }

  // The leaves placed again from `asmDoc`'s top-level placements, as a
  // drag moves them: no flatten, no shape read. True when one moved. Each
  // leaf keeps its place inside its top-level occurrence (a flexible
  // placement's inner poses are not read again).
  bool Repose(const AssemblyDocument& asmDoc);

private:
  struct L {
    FieldLeaf leaf;
    const CADShape* shape = nullptr;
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
  std::string m_error;
};

// Hands a solve the field of the box it reads (core/RouteSolve.h).
using FieldFor =
    std::function<std::shared_ptr<const Field>(const Reach& reads)>;

// How far past its `clearanceMm` a clearance looks for the nearest body:
// one further than that is reported as "nothing within" it.
inline constexpr double kClearanceHorizonMm = 50.0;

// The clearance check's row (docs/assemblies/routing.md#clearance) of a
// route that declares `clearanceMm`: `g` looked for within `horizonMm` of
// the run's surface.
Check ClearanceCheck(const Route& r, const FieldGap& g, double limitMm,
                     double horizonMm);

} // namespace route
