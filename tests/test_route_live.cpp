// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// The workers of the live re-route (docs/assemblies/routing.md#in-the-gui,
// ui/RouteLive.h): they give the run Build gives, the newest solve asked of
// a route wins, a change of document drops what is in flight, and no worker
// outlives its solver -- destroyed with a solve running, it joins it.

#include "core/RouteSolve.h"
#include "ui/RouteLive.h"

#include <catch2/catch_test_macros.hpp>

#include <atomic>
#include <chrono>
#include <thread>

namespace {

using ui::RouteLiveSolver;

route::Resolution Run(uint64_t key, double aside = 120.0) {
  route::Resolution res;
  res.key = key;
  for (int i = 0; i < 2; i++) {
    route::ResolvedNode n;
    n.id = static_cast<uint64_t>(i + 1);
    n.label = "node " + std::to_string(n.id);
    n.stop = true;
    n.at = i == 0 ? glm::dvec3(0.0) : glm::dvec3(300.0, aside, 0.0);
    n.z = i == 0 ? glm::dvec3(1, 0, 0) : glm::dvec3(-1, 0, 0);
    res.nodes.push_back(n);
  }
  return res;
}

route::Section Section() {
  route::Section s;
  s.odMm = 8.0;
  s.wallMm = 2.0;
  s.minBendRadiusMm = 10.0;
  s.formerRadiusMm = 10.0;
  return s;
}

Route Hose() {
  Route r;
  r.kind = RouteKind::Hose;
  r.name = "Hose";
  r.slackPct = 5.0;
  return r;
}

// Waits for `done`, a hang guard's while: true when it came.
template <typename F> bool Until(F&& done) {
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(30);
  while (!done()) {
    if (std::chrono::steady_clock::now() > deadline)
      return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return true;
}

// A hook that holds each solve until it is let go or the solver stops.
struct Gate {
  std::atomic<int> entered{0};
  std::atomic<bool> open{false};
  std::atomic<int> stopped{0};
  auto Hook() {
    return [this](std::stop_token stop) {
      entered.fetch_add(1);
      while (!open.load() && !stop.stop_requested())
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      if (stop.stop_requested())
        stopped.fetch_add(1);
    };
  }
};

} // namespace

TEST_CASE("A live solve gives the run Build gives", "[route]") {
  RouteLiveSolver solver;
  solver.Submit(7, Hose(), Section(), Run(11));
  std::vector<RouteLiveSolver::Result> got;
  REQUIRE(Until([&] {
    for (auto& r : solver.Take())
      got.push_back(std::move(r));
    return !got.empty();
  }));
  REQUIRE(got.size() == 1);
  CHECK(got[0].route == 7);
  CHECK(got[0].key == 11);
  CHECK(got[0].error.empty());
  std::string why;
  const auto built = route::Build(Hose(), Section(), Run(11), &why);
  REQUIRE(built);
  REQUIRE(got[0].lines.size() == 1);
  REQUIRE(got[0].lines[0].size() == built->samples.size());
  for (size_t i = 0; i < built->samples.size(); i++)
    CHECK(glm::length(got[0].lines[0][i] - built->samples[i]) < 1e-12);
  CHECK(solver.Busy() == 0);
  CHECK(solver.InFlight(7) == 0);
}

TEST_CASE("A run that does not build comes back as its reason", "[route]") {
  RouteLiveSolver solver;
  Route cut = Hose();
  cut.slackPct.reset();
  cut.fixedLengthMm = 50.0; // 300 mm apart
  solver.Submit(3, cut, Section(), Run(5));
  std::vector<RouteLiveSolver::Result> got;
  REQUIRE(Until([&] {
    for (auto& r : solver.Take())
      got.push_back(std::move(r));
    return !got.empty();
  }));
  CHECK(got[0].lines.empty());
  CHECK(!got[0].error.empty());
}

TEST_CASE("A solver destroyed with a solve in flight joins its worker",
          "[route]") {
  Gate gate;
  {
    RouteLiveSolver solver;
    solver.SetBeforeSolve(gate.Hook());
    solver.Submit(1, Hose(), Section(), Run(5));
    REQUIRE(Until([&] { return gate.entered.load() == 1; }));
    CHECK(solver.Busy() == 1);
    CHECK(RouteLiveSolver::WorkersAlive() == 1);
    // The gate is never opened: the destructor's stop is what lets it go.
  }
  CHECK(gate.stopped.load() == 1);
  CHECK(RouteLiveSolver::WorkersAlive() == 0);
}

TEST_CASE("Clearing drops the solve in flight and the one waiting", "[route]") {
  Gate gate;
  RouteLiveSolver solver;
  solver.SetBeforeSolve(gate.Hook());
  solver.Submit(1, Hose(), Section(), Run(5));
  REQUIRE(Until([&] { return gate.entered.load() == 1; }));
  solver.Submit(1, Hose(), Section(), Run(6, 140.0));
  CHECK(solver.InFlight(1) == 6); // the newest asked
  CHECK(solver.Busy() == 2);
  solver.Clear(); // the document changed under them
  gate.open = true;
  REQUIRE(Until([&] { return solver.Busy() == 0; }));
  CHECK(solver.Take().empty()); // neither was for this document
  // The solver goes on working for the new one.
  solver.Submit(1, Hose(), Section(), Run(9, 160.0));
  std::vector<RouteLiveSolver::Result> got;
  REQUIRE(Until([&] {
    for (auto& r : solver.Take())
      got.push_back(std::move(r));
    return !got.empty();
  }));
  CHECK(got[0].key == 9);
}

TEST_CASE("The newest solve asked of a route wins", "[route]") {
  Gate gate;
  RouteLiveSolver solver;
  solver.SetBeforeSolve(gate.Hook());
  solver.Submit(1, Hose(), Section(), Run(5));
  REQUIRE(Until([&] { return gate.entered.load() == 1; }));
  solver.Submit(1, Hose(), Section(), Run(6, 140.0));
  solver.Submit(1, Hose(), Section(), Run(7, 160.0)); // replaces 6
  CHECK(solver.Busy() == 2);
  gate.open = true;
  std::vector<uint64_t> keys;
  REQUIRE(Until([&] {
    for (const auto& r : solver.Take())
      keys.push_back(r.key);
    return solver.Busy() == 0 && keys.size() >= 2;
  }));
  // The one running was let finish, then the newest: in the order asked.
  CHECK(keys == std::vector<uint64_t>{5, 7});
}

TEST_CASE("Forty routes moved at once share a few workers", "[route]") {
  Gate gate;
  std::vector<RouteLiveSolver::Result> got;
  {
    RouteLiveSolver solver;
    solver.SetBeforeSolve(gate.Hook());
    for (uint64_t id = 1; id <= 40; id++)
      solver.Submit(id, Hose(), Section(), Run(100 + id, 100.0 + id));
    // Every worker there will be is in a solve, and they are few.
    REQUIRE(Until([&] {
      return gate.entered.load() == RouteLiveSolver::WorkersAlive() &&
             gate.entered.load() >= 1;
    }));
    CHECK(RouteLiveSolver::WorkersAlive() <= 4);
    CHECK(solver.Busy() == 40);
    gate.open = true;
    REQUIRE(Until([&] {
      for (auto& r : solver.Take())
        got.push_back(std::move(r));
      return got.size() == 40;
    }));
    for (const auto& r : got) {
      CHECK(r.key == 100 + r.route);
      CHECK(r.error.empty());
    }
  }
  CHECK(RouteLiveSolver::WorkersAlive() == 0);
}
