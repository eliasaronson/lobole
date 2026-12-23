// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// A routing problem (docs/assemblies/routing.md#a-problem-as-a-file): what
// the solve of some routes reads and nothing else -- each route with its
// section and its nodes as resolved, the bodies within a stated region as
// the triangles the solve asks, and the runs it keeps clear of -- so it can
// be solved, timed or searched without the project it came from. Written to
// a folder and read back (core/io), it solves to the same bits.

#include "core/Occurrence.h"
#include "core/RouteField.h"
#include "core/RouteSolve.h"

#include <memory>
#include <string>
#include <vector>

namespace route {

// The part a node is held on, as Resolve found it: what a via point's part
// coordinates are taken in.
struct NodeHold {
  uint64_t occurrence = 0;
  std::vector<uint64_t> innerPath;
  glm::dmat4 world{1.0};
  bool mirrored = false; // the opposite hand: its coordinates' Y reflected
  glm::dvec3 ToWorld(glm::dvec3 p) const;
  glm::dvec3 ToPart(const glm::dvec3& p) const;
};

struct ProblemRoute {
  Route route; // the definition: no run, no keys
  Section section;
  Resolution res;
  std::vector<NodeHold> holds; // one a node
};

struct Problem {
  // The routes to solve, in SolveOrder.
  std::vector<ProblemRoute> routes;
  // The bodies whose box meets `region`, with their meshes, in the order a
  // Field keeps them. A solve that would read further is refused: what is
  // there is not in the problem.
  std::vector<FieldLeaf> bodies;
  Reach region;
  // The other routes near, as they run. Those solved before a route are
  // what it keeps clear of; a later one yields to it.
  struct Other {
    Route route;
    std::shared_ptr<const Solved> run;
  };
  std::vector<Other> others;
};

// The boxes round the routes' nodes a problem of `routes` is asked over:
// what each blind solve reads, and with `marginMm` every body within that of
// the box round each route's nodes.
Reach ProblemRegion(const std::vector<ProblemRoute>& routes,
                    double marginMm = 0.0);

// Route `i` of `p` solved as the assembly's solve does it: against the
// bodies in its reach and the runs before it -- the problem's others and
// `solved`, the problem's own routes solved so far (by index, null: not
// yet). Null with `why` when it does not build, or reads outside the
// problem's region.
std::shared_ptr<const Solved>
SolveProblem(const Problem& p, size_t i,
             const std::vector<std::shared_ptr<const Solved>>& solved,
             std::string* why);
// `r` in the place of route `i`, changed: its own nodes, say. `field`, when
// given, gets what it was solved against.
std::shared_ptr<const Solved>
SolveProblemRoute(const Problem& p, const ProblemRoute& r, size_t i,
                  const std::vector<std::shared_ptr<const Solved>>& solved,
                  std::string* why,
                  std::shared_ptr<const Field>* field = nullptr);
// Every route, each against those before it.
struct ProblemRun {
  std::shared_ptr<const Solved> run;
  std::string why;
};
std::vector<ProblemRun> SolveProblem(const Problem& p);

// What a run is, to the bit: its branches' samples and its checks. Two runs
// alike have one.
uint64_t RunDigest(const Solved& s);

} // namespace route

namespace DocumentIO {
// The folder form: `problem.json` and `problem.bin`. Write makes the folder
// and refuses, `error` saying why, one that holds anything else; Read
// refuses a malformed one naming what is wrong.
bool WriteRouteProblem(const route::Problem& p, const std::string& folder,
                       std::string* error);
bool ReadRouteProblem(const std::string& folder, route::Problem& out,
                      std::string* error);
} // namespace DocumentIO
