// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// A route against what is around it, and over a motion
// (docs/assemblies/routing.md#clearance, #over-a-motion): the clearance of
// its tube to every other body, and its checks re-solved at every sample a
// motion study stored, at the length it was cut to. Pure: the assembly, a
// study's samples and the resolvers in, the rows out. The route solve itself
// is core/RouteSolve.h.

#include "core/AssemblySolve.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"
#include "core/Route.h"
#include "core/RouteSolve.h"

#include <glm/glm.hpp>

#include <atomic>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace collide {
struct ShapeCopies;
}

namespace route {

// The assembly as a study's sample left it: every top-level placement, and
// every moving occurrence inside a flexible placement.
AssemblyDocument PosedAt(const AssemblyDocument& asmDoc,
                         const motion::Sample& s);

// The bodies a run is measured against at one pose: every visible,
// non-reference body of the flattened assembly but the route parts', each
// with its world placement and box (route::Leaves). `to`, when not empty,
// narrows them to the leaves under those occurrences (paths of ids from the
// top: a root, or a root and the ids inside it). Main thread: a clearance
// fetches the meshes of the bodies near the run.
class Neighbours {
public:
  Neighbours(const AssemblyDocument& asmDoc,
             const assembly::PartResolver& parts,
             const assembly::AssemblyResolver& assemblies,
             const std::vector<std::vector<uint64_t>>& to = {});
  explicit Neighbours(Leaves leaves) : m_leaves(std::move(leaves)) {}
  const std::string& Error() const { return m_leaves.Error(); }

  using Gap = FieldGap;
  // The least gap between `s`'s tube and the bodies, looked for within
  // `horizonMm` of its surface (none nearer: `any` false): Field::Worst over
  // the bodies near the run. A stop's own part is not measured, nor is
  // anything within a stop's stub (and a diameter) of it along the run: the
  // fitting it is in, the clip it passes. `nearest`, when given, gets the
  // nearest few bodies, one row each.
  Gap Clearance(const Route& r, const Solved& s, const Resolution& res,
                double horizonMm, std::vector<Gap>* nearest = nullptr) const;
  const Leaves& All() const { return m_leaves; }

private:
  Leaves m_leaves;
};

// A route's checks over a motion study (docs/assemblies/routing.md
// #over-a-motion). Each sample's poses the assembly (PosedAt), the route is
// resolved there and built at the length it was cut to (its fixed length,
// else the length it has now: a hose is cut once), and the worst of each
// check is kept with the sample it is at.
struct MotionIn {
  const AssemblyDocument* asmDoc = nullptr;
  assembly::PartResolver parts;
  assembly::AssemblyResolver assemblies;
  const motion::Result* run = nullptr;
  std::vector<RouteType> projectTypes;
  std::vector<const Route*> routes;
  bool clearance = true; // measure the routes that declare clearance_mm
  std::vector<std::vector<uint64_t>> clearanceTo;
};
struct PoseRow {
  size_t index = 0;
  double t = 0.0, driver = 0.0;
  bool built = false;
  std::string error;
  double lengthMm = 0.0, tautMm = 0.0, reachMm = 0.0;
  double minRadiusMm = 0.0; // 0: straight
  std::optional<double> clearanceMm;
  std::string nearest;
  // the nearest other route built at this sample, and its gap
  // (docs/assemblies/routing.md#routes-keep-clear-of-each-other)
  std::optional<double> routeGapMm;
  std::string nearestRoute;
  size_t steered = 0; // the steering points the run took at this sample
  // each stop with `swivel_deg`: its id, `z` as held, and `turnedDeg`
  std::vector<SolvedNode> turned;
};

// The route as a motion holds it (docs/assemblies/routing.md
// #over-a-motion): cut once. A chain keeps the lengths it has now -- each
// span stating slack is cut to the length it has, and the rest of the run,
// when any span states nothing, to what it has (a fixed length stays). A
// tree takes its slack again at every sample. `r.solved` is read; without
// one only a fixed length can be held.
struct Held {
  Route route;
  std::string mode;      // "bent", "fixed", "as cut", "slack"
  double lengthMm = 0.0; // the whole run's
};
Held HoldOverMotion(const Route& r);

struct RouteMotion {
  uint64_t route = 0;
  std::string error;  // the route could not be checked at all
  bool moves = false; // a node moves relative to the others
  double heldLengthMm = 0.0;
  std::string held; // "fixed", "as cut" (slack or taut), "slack" (a tree)
  std::vector<Check> checks;
  std::vector<PoseRow> poses;
  // What every sample built: the route held (HoldOverMotion), and each stop
  // with `swivel_deg` the direction chosen at the worst sample, in its
  // frame's coordinates, by node id (ResolveHeld applies them).
  Route heldRoute;
  std::vector<std::pair<uint64_t, glm::dvec3>> heldZ;
};
std::vector<RouteMotion> OverMotion(const MotionIn& in);

// OverMotion in two steps, for a caller that runs the second off the main
// thread (docs/assemblies/routing.md#over-a-motion): PrepareOverMotion reads
// the documents -- every route resolved at every sample, where every body
// stands there -- and OverMotion works on that alone, the samples side by
// side. A row is the one a single thread gives, to the bit.
struct MotionWork;
std::shared_ptr<MotionWork> PrepareOverMotion(const MotionIn& in);
// Who runs it: whether to stop (the answer is then no answer), and what to
// call as each route is done with at each sample (MotionSteps of them in
// all), from any of its threads.
struct Progress {
  const std::atomic<bool>* cancel = nullptr;
  std::function<void()> step;
  bool Stop() const { return cancel != nullptr && cancel->load(); }
};
size_t MotionSteps(const MotionWork& work);
std::vector<RouteMotion> OverMotion(MotionWork& work,
                                    const Progress& progress = {});
// The bodies not yet meshed are meshed on copies (Leaves::MeshOnCopies).
void MeshOnCopies(MotionWork& work,
                  const std::shared_ptr<collide::ShapeCopies>& copies);
// Route `k` of `work` as held at sample `si` (ResolveHeld), `m` its answer.
Resolution HeldAt(const MotionWork& work, size_t k, size_t si,
                  const RouteMotion& m);

// Whether `a` is the worse of two rows of one check over a motion: a fail
// before anything else, then the smaller bend radius or clearance, the
// larger reach a cut length must cover (does_not_reach), and the larger
// value of the rest (clip_spacing, length_change, moves, builds). What
// OverMotion keeps per sample, and route_report {studies} per study.
bool WorseOverMotion(const Check& a, const Check& b);

// The held route resolved at a pose, its turned stops pointing as the
// motion holds them (swivel spent): what OverMotion builds at that sample.
Resolution ResolveHeld(const RouteMotion& m, const AssemblyDocument& posed,
                       const Section& section,
                       const assembly::PartResolver& parts,
                       const assembly::AssemblyResolver& assemblies);

} // namespace route
