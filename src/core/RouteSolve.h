// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// The route solve (docs/assemblies/routing.md#where-the-solve-runs): pure. It
// reads the occurrences' placements after the mates have solved, resolves
// every node of a route to the assembly's frame, and builds the centreline
// and its checks. It writes nothing; the app writes the route's part
// (ui/RouteActions.h) when the key below changed.

#include "core/AssemblySolve.h"
#include "core/Occurrence.h"
#include "core/Route.h"
#include "core/RouteField.h"

#include <memory>
#include <string>
#include <vector>

namespace route {

class AskedLog;

// The section `r` is built with: its library type, or its custom section
// stated in full. nullopt with `why` naming what is missing.
std::optional<Section> ResolveSection(const Route& r,
                                      const std::vector<RouteType>& project,
                                      std::string* why);

// A node as resolved: where it is, the frame's axis for a stop, and the
// frame's route block when it has one.
struct ResolvedNode {
  uint64_t id = 0;
  std::string label; // "'Barb' (node 1)"
  bool stop = false;
  glm::dvec3 at{0.0};
  glm::dvec3 z{0.0, 0.0, 1.0};
  std::optional<double> boreMm, stubMm, internalMm;
  double radiusMm = 0.0; // a soft via's: the run passes within it
  // The placement the node is held in (a stop's frame, a via's part): what
  // a steering point is carried in from one pose to the next.
  glm::dmat4 frame{1.0};
  double swivelDeg = 0.0;
  glm::dvec3 swivelAxis{0.0};
  bool hasSwivelAxis = false;
};

// The solver's revision: hashed into every resolution's key, so a run a
// build with other solving code saved
// (docs/assemblies/routing.md#a-saved-solution) is not read as this build's
// answer. Raise it with any change to what a build returns for the same inputs.
inline constexpr int kSolverRevision = 3;

struct Resolution {
  std::vector<ResolvedNode> nodes;
  std::string error; // a node that does not resolve, named
  // What a solve of this route reads: its content, its section, every
  // node's resolved frame and label, and kSolverRevision. Equal keys solve
  // to equal runs, in this process or another.
  uint64_t key = 0;
};

Resolution Resolve(const AssemblyDocument& asmDoc, const Route& r,
                   const Section& section, const assembly::PartResolver& parts,
                   const assembly::AssemblyResolver& assemblies);

// The run through resolved nodes, with its checks: nullptr with `why` when
// it cannot be built (a rigid line whose straights are too short for its
// bends, one that doubles back; a hose whose fixed length is shorter than
// the run taut: does_not_reach). A check that fails is not an error: a line
// bent tighter than its tube allows is a design finding, and it is built.
//
// A hose or cable that states `clearance_mm` is held clear of the bodies in
// `around` (docs/assemblies/routing.md#clearance): its run blind first --
// clear, that is the answer, bit for bit -- then, where it is not, its
// length, via directions and soft vias placed clear, then steering points
// added off the bodies it still comes too near. Its `clearance` row says
// what it measured; with no field it is `unchecked`. A rigid line is
// measured, never steered.
//
// `seeds`, when given, are steering points an earlier solve of the route
// kept -- the previous sample of a motion, the run before a drag -- carried
// to where its nodes stand now (CarrySteering). The solve starts from them
// before it looks for points of its own, so a run steered round one side
// of a body stays on that side while it still clears there
// (docs/assemblies/routing.md#over-a-motion).
struct SteerSeed {
  glm::dvec3 at{0.0};
  std::string body; // the body it held the run off
};
std::shared_ptr<const Solved>
Build(const Route& r, const Section& section, const Resolution& nodes,
      std::string* why, const Field* around = nullptr,
      const std::vector<SteerSeed>* seeds = nullptr);
// The same, the field asked of `around` for the region the blind run says
// the solve can read (Solved::reads), on the calling thread; only a route
// with `clearance_mm` asks. `log`, when given, gathers what the solve asked
// of the field (core/RouteAsked.h).
std::shared_ptr<const Solved>
BuildAround(const Route& r, const Section& section, const Resolution& nodes,
            std::string* why, const FieldFor& around,
            const std::vector<SteerSeed>* seeds = nullptr,
            AskedLog* log = nullptr);

// The region a BuildAround of `r` would ask its field for (Solved::reads:
// its blind run, grown), without measuring or steering anything: what a
// caller that must fetch the field ahead of the solve -- on another thread
// than the one solving -- takes it over. Empty for a route without
// `clearance_mm`, and for one that does not build.
Reach BlindReads(const Route& r, const Section& section,
                 const Resolution& nodes);

// `s`'s steering points carried to where `to` places the route's nodes:
// each in the frame of the declared node nearest it (ResolvedNode::frame,
// as the solve kept it in Solved::nodeFrames).
std::vector<SteerSeed> CarrySteering(const Solved& s, const Resolution& to);

// Which way a stop should point (docs/assemblies/routing.md#checks): per
// stop ending a span under its bend radius or folded, the direction within
// 90 degrees of where it points -- where the solve turned it, for one with
// `swivel_deg` -- that raises the tightest radius of its spans most without
// making another span tighter, each candidate built as the solve builds it
// (its own length allocation). A stop no turn helps is left out. `solved`:
// the run the document has, read for which spans fail (else a blind solve's).
// `radiusMm` infinite: its spans run straight. `sample` is the caller's.
struct DirectionAdvice {
  uint64_t node = 0;
  glm::dvec3 direction{0.0};
  double angleDeg = 0.0;
  double radiusMm = 0.0;
  int sample = -1;
};
std::vector<DirectionAdvice> AdviseDirections(const Route& r,
                                              const Section& section,
                                              const Resolution& res,
                                              const Solved* solved = nullptr);

// Why `r` cannot be added or set as it stands, before anything resolves:
// too few nodes, a section neither typed nor stated, a length mode a rigid
// line has no use for, slack and a fixed length both. "" when it can.
std::string ShapeRefusal(const Route& r);

// The other hand of a route (Route::mirrorOf,
// docs/assemblies/routing.md#a-routes-other-hand): `r` takes its source's
// definition -- kind, section, lengths, tree, wires -- with every node
// reflected: a stop onto the Frame standing at its reflection and pointing
// its reflected way (of several, the one named as the source's; none, or
// two alike, is the refusal naming the stop), a via onto the other hand of
// its part where one stands there, else its own part at the reflected
// point. True with nothing to do for a route that mirrors nothing; false
// with `why`, `r` unchanged, when it cannot be derived.
bool DeriveMirror(const AssemblyDocument& asmDoc, Route& r,
                  const assembly::PartResolver& parts,
                  const assembly::AssemblyResolver& subs, std::string* why);

// The tree a route's segments make -- or, with none, the chain of its nodes
// in order -- as indices into `nodes`: each edge, and per node the edges
// touching it in segment order (a breakout's first two are its trunk).
// nullopt with `why` for a segment naming no node, a loop, a route in
// pieces.
struct Tree {
  std::vector<std::pair<size_t, size_t>> edges;
  std::vector<std::vector<size_t>> touching;
  size_t Degree(size_t node) const { return touching[node].size(); }
};
std::optional<Tree> MakeTree(const Route& r, std::string* why);
// The same over node ids in order (a resolution's).
std::optional<Tree>
MakeTree(const std::vector<uint64_t>& ids,
         const std::vector<std::pair<uint64_t, uint64_t>>& segments,
         std::string* why);

// How many times Build has run in this process: what a test counts to show
// that an unchanged route does no work.
uint64_t BuildCount();
// The same, on the calling thread only: what a test counts to show that a
// solve left to a worker did not run on the frame.
uint64_t ThreadBuildCount();

} // namespace route
