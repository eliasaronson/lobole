// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// The workers of the live re-route (docs/assemblies/routing.md#in-the-gui):
// route solves run off the frame while something is dragged. A solve is
// given copies and touches nothing else, so the one question is how long a
// worker lives -- and the answer is: no longer than this object. Its
// destructor stops and joins every worker, so a solve never runs on into a
// tab that is not its own, nor into the app's teardown.

#include "core/RouteSolve.h"

#include <glm/glm.hpp>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <stop_token>
#include <string>
#include <vector>

namespace ui {

class RouteLiveSolver {
public:
  // What one solve built: the run's centreline per branch, or why not.
  struct Result {
    uint64_t route = 0;
    uint64_t key = 0;      // the resolution's: what the solve read
    uint64_t fieldKey = 0; // the field's (0: none)
    std::vector<std::vector<glm::dvec3>> lines;
    // A route keeping a clearance: the stretches of `lines` nearer a body
    // than it (drawn in the error colour), the steering points it took,
    // and its clearance row's status ("" without one).
    std::vector<std::vector<glm::dvec3>> tooNear;
    std::vector<glm::dvec3> steered;
    std::string clearance;
    std::string error;
    double ms = 0.0; // the solve's wall time on its worker
  };
  // What a route keeping a clearance is solved against
  // (docs/assemblies/routing.md#in-the-gui): the bodies near it, their
  // meshes fetched on the main thread, and the key over them. No steering
  // points carried from the run before: the line drawn is the run the
  // release writes, a pure function of what it reads.
  struct Around {
    std::shared_ptr<const route::Field> field;
    uint64_t key = 0;
  };

  RouteLiveSolver();
  // Asks every worker to stop and waits for it: at most the solve it is in.
  ~RouteLiveSolver();
  RouteLiveSolver(const RouteLiveSolver&) = delete;
  RouteLiveSolver& operator=(const RouteLiveSolver&) = delete;

  // Queues a solve of `route` as resolved (`res.key` names it). Latest wins:
  // one still waiting for that route is replaced, and one running is let
  // finish first, so a route's results arrive in the order asked.
  void Submit(uint64_t routeId, Route route, route::Section section,
              route::Resolution res, Around around);
  void Submit(uint64_t routeId, Route route, route::Section section,
              route::Resolution res);
  // The key of the newest solve of `routeId` waiting or running, 0 = none.
  [[nodiscard]] uint64_t InFlight(uint64_t routeId) const;
  // That solve's field key (0: none, or no field).
  [[nodiscard]] uint64_t InFlightField(uint64_t routeId) const;
  // Whether a solve of `routeId` waits for a worker (not yet started).
  [[nodiscard]] bool Waiting(uint64_t routeId) const;
  // What finished since the last call, oldest first.
  [[nodiscard]] std::vector<Result> Take();
  // Forgets what waits and what finished; a solve running now finishes and
  // its result is dropped. What a change of document calls.
  void Clear();
  // Solves waiting or running.
  [[nodiscard]] size_t Busy() const;

  // Worker threads alive in this process, over every solver: what a test
  // reads to show that none outlived its solver.
  [[nodiscard]] static int WorkersAlive();
  // A test's: called on the worker before each solve, with the token that a
  // stop of the solver trips -- so a test can hold a solve in flight and
  // still be let go by the destructor.
  void SetBeforeSolve(std::function<void(std::stop_token)> hook);

private:
  struct State;
  std::unique_ptr<State> m_state;
};

} // namespace ui
