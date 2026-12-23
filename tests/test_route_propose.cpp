// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// A proposed path (docs/assemblies/routing.md#a-proposed-path) where the
// answer is known by drawing it: a wall with one hole, a U round a block, a
// closed box, two hoses that want one gap. Every "clear" is the real
// solve's, asked again here through the nodes proposed.

#include "core/MeshCollide.h"
#include "core/RoutePropose.h"

#include <BRepPrimAPI_MakeBox.hxx>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <atomic>
#include <cmath>
#include <string>

using Catch::Matchers::ContainsSubstring;

namespace {

route::FieldLeaf Block(const std::string& name, uint64_t root, glm::dvec3 lo,
                       glm::dvec3 hi) {
  route::FieldLeaf l;
  l.path = name;
  l.root = root;
  l.box.Add(lo);
  l.box.Add(hi);
  l.mesh = collide::Mesh::Build(
      BRepPrimAPI_MakeBox(gp_Pnt(lo.x, lo.y, lo.z), gp_Pnt(hi.x, hi.y, hi.z))
          .Shape());
  l.deflectionMm = l.mesh->Deflection();
  return l;
}

constexpr double kOd = 10.0, kClear = 5.0, kBend = 30.0;

struct End {
  glm::dvec3 at, z;
};

route::ProblemRoute Hose(uint64_t id, const std::string& name,
                         const std::vector<End>& ends) {
  route::ProblemRoute r;
  r.route.id = id;
  r.route.name = name;
  r.route.kind = RouteKind::Hose;
  r.route.clearanceMm = kClear;
  r.route.section.odMm = kOd;
  r.route.section.minBendRadiusMm = kBend;
  r.section.odMm = kOd;
  r.section.minBendRadiusMm = kBend;
  for (size_t i = 0; i < ends.size(); i++) {
    RouteNode n;
    n.id = i + 1;
    n.kind = RouteNodeKind::Stop;
    n.at.occurrenceId = 1000;
    n.at.anchor.frameId = i + 1;
    r.route.nodes.push_back(n);
    route::ResolvedNode x;
    x.id = n.id;
    x.label = "node " + std::to_string(n.id);
    x.stop = true;
    x.at = ends[i].at;
    x.z = glm::normalize(ends[i].z);
    x.stubMm = 15.0;
    r.res.nodes.push_back(x);
    route::NodeHold h;
    h.occurrence = 1000;
    r.holds.push_back(h);
  }
  return r;
}

route::Problem Make(std::vector<route::ProblemRoute> routes,
                    std::vector<route::FieldLeaf> bodies) {
  route::Problem p;
  p.routes = std::move(routes);
  p.bodies = std::move(bodies);
  double margin = 0.0;
  for (const route::ProblemRoute& r : p.routes)
    margin = std::max(margin, route::ProposeMarginMm(r));
  p.region = route::ProblemRegion(p.routes, margin);
  return p;
}

// `p`'s routes with the nodes proposed, solved as the assembly would.
std::vector<route::ProblemRun> Accepted(route::Problem p,
                                        const std::vector<route::Proposal>& g) {
  for (size_t i = 0; i < g.size(); i++) {
    route::ProblemRoute& r = p.routes[i];
    const auto stops = r.res.nodes;
    r.route.nodes = g[i].nodes;
    r.res.nodes.clear();
    r.holds.clear();
    for (size_t k = 0; k < g[i].nodes.size(); k++) {
      const RouteNode& n = g[i].nodes[k];
      route::ResolvedNode x;
      if (n.kind == RouteNodeKind::Stop) {
        x = stops.at(n.id - 1);
      } else {
        x.id = n.id;
        x.label = "node " + std::to_string(n.id);
        x.at = n.pointMm;
        x.radiusMm = n.radiusMm;
      }
      r.res.nodes.push_back(x);
      route::NodeHold h;
      h.occurrence = 1000;
      r.holds.push_back(h);
    }
  }
  return route::SolveProblem(p);
}

bool Clear(const std::shared_ptr<const route::Solved>& s) {
  if (!s)
    return false;
  for (const route::Check& c : s->checks)
    if ((c.name == "clearance" || c.name == "route_clearance" ||
         c.name == "bend_radius") &&
        c.status != "pass")
      return false;
  return true;
}

size_t Vias(const route::Proposal& g) {
  size_t n = 0;
  for (const RouteNode& x : g.nodes)
    n += x.kind == RouteNodeKind::Via ? 1 : 0;
  return n;
}

// A wall across the way at x = 200 with a square hole at (y, z).
std::vector<route::FieldLeaf> Wall(double y, double z, double half) {
  const double x0 = 197.0, x1 = 203.0, far = 900.0;
  return {
      Block("Wall low", 1, {x0, -far, -far}, {x1, far, z - half}),
      Block("Wall high", 2, {x0, -far, z + half}, {x1, far, far}),
      Block("Wall left", 3, {x0, -far, z - half}, {x1, y - half, z + half}),
      Block("Wall right", 4, {x0, y + half, z - half}, {x1, far, z + half})};
}

} // namespace

TEST_CASE("A path is proposed through the one hole of a wall",
          "[route][route_propose]") {
  const route::Problem p = Make(
      {Hose(1, "Hose", {{{0, 0, 0}, {1, 0, 0}}, {{400, 0, 0}, {-1, 0, 0}}})},
      Wall(90.0, 60.0, 20.0));
  const std::vector<route::Proposal> got = route::ProposePaths(p);
  REQUIRE(got.size() == 1);
  const route::Proposal& g = got[0];
  CHECK_FALSE(g.local.clear); // the solve alone does not find it
  REQUIRE(g.status == "clear");
  CHECK(g.stopped.empty());
  CHECK(g.blocked.empty());
  CHECK(Vias(g) >= 1);
  CHECK(Vias(g) <= 2);
  // accepted, it is the run that was judged, and it goes through the hole
  const std::vector<route::ProblemRun> run = Accepted(p, got);
  REQUIRE(Clear(run[0].run));
  CHECK(route::RunDigest(*run[0].run) == route::RunDigest(*g.best.run));
  bool through = false;
  for (size_t k = 1; k < run[0].run->samples.size(); k++) {
    const glm::dvec3 a = run[0].run->samples[k - 1], b = run[0].run->samples[k];
    if ((a.x - 200.0) * (b.x - 200.0) <= 0.0) {
      through = true;
      CHECK(std::abs(b.y - 90.0) <= 20.0 - 0.5 * kOd - kClear + 0.2);
      CHECK(std::abs(b.z - 60.0) <= 20.0 - 0.5 * kOd - kClear + 0.2);
    }
  }
  CHECK(through);
  // the hole's middle by straight lines is the shortest there is
  const double least = 2.0 * std::sqrt(200.0 * 200 + 90.0 * 90 + 60.0 * 60);
  CHECK(g.best.run->lengthMm < 1.25 * least);
}

TEST_CASE("A path is proposed round a block between two ports that face away",
          "[route][route_propose]") {
  const route::Problem p = Make(
      {Hose(1, "Hose", {{{-60, 0, 0}, {-1, 0, 0}}, {{60, 0, 0}, {1, 0, 0}}})},
      {Block("Block", 1, {-55, -120, -120}, {55, 120, 120})});
  const route::Proposal g = route::ProposePaths(p)[0];
  REQUIRE(g.status == "clear");
  CHECK_FALSE(g.local.clear);
  CHECK(Vias(g) <= 4);
  CHECK(Clear(Accepted(p, {g})[0].run));
  // over the nearer face and back: no shorter than the taut line round it
  CHECK(g.best.run->lengthMm > 2.0 * 120.0 + 110.0);
  CHECK(g.best.run->lengthMm < 700.0);
}

TEST_CASE("Where the solve alone is clear no via is proposed",
          "[route][route_propose]") {
  const route::Proposal g = route::ProposePaths(Make(
      {Hose(1, "Hose", {{{0, 0, 0}, {1, 0, 0}}, {{400, 0, 0}, {-1, 0, 0}}})},
      {Block("Near", 1, {150, 11, -50}, {250, 60, 50})}))[0];
  CHECK(g.status == "clear");
  CHECK(g.local.clear);
  CHECK(Vias(g) == 0);
}

TEST_CASE("Ends shut off from one another have no path, and what shuts them "
          "is named",
          "[route][route_propose]") {
  // the far end in a closed box of six sheets
  std::vector<route::FieldLeaf> box{
      Block("Box floor", 1, {250, -100, -103}, {450, 100, -100}),
      Block("Box lid", 2, {250, -100, 100}, {450, 100, 103}),
      Block("Box front", 3, {247, -103, -103}, {250, 103, 103}),
      Block("Box back", 4, {450, -103, -103}, {453, 103, 103}),
      Block("Box left", 5, {247, -103, -103}, {453, -100, 103}),
      Block("Box right", 6, {247, 100, -103}, {453, 103, 103})};
  const route::Proposal g = route::ProposePaths(Make(
      {Hose(1, "Hose", {{{0, 0, 0}, {1, 0, 0}}, {{400, 0, 0}, {-1, 0, 0}}})},
      box))[0];
  CHECK(g.status == "no_path");
  CHECK_FALSE(g.best.clear);
  REQUIRE(g.blocked.size() == 1);
  CHECK(g.blocked[0].from == 1);
  CHECK(g.blocked[0].to == 2);
  CHECK_THAT(g.blocked[0].body, ContainsSubstring("Box"));
  CHECK(g.blocked[0].needMm == Catch::Approx(kClear));
  CHECK(g.blocked[0].gapMm < 0.0);
}

TEST_CASE("Two routes that want one gap: one takes it, the other goes round",
          "[route][route_propose]") {
  // a wall with a hole for one hose, and another further off
  const double x0 = 197, x1 = 203, far = 900;
  std::vector<route::FieldLeaf> wall{
      Block("Low", 1, {x0, -far, -far}, {x1, far, -16}),
      Block("High", 2, {x0, -far, 16}, {x1, far, far}),
      Block("Left", 3, {x0, -far, -16}, {x1, -16, 16}),
      Block("Between", 4, {x0, 16, -16}, {x1, 84, 16}),
      Block("Right", 5, {x0, 116, -16}, {x1, far, 16})};
  const route::Problem p = Make(
      {Hose(1, "First", {{{0, 25, 0}, {1, 0, 0}}, {{400, 25, 0}, {-1, 0, 0}}}),
       Hose(2, "Second",
            {{{0, 45, 0}, {1, 0, 0}}, {{400, 45, 0}, {-1, 0, 0}}})},
      wall);
  const std::vector<route::Proposal> got = route::ProposePaths(p);
  REQUIRE(got.size() == 2);
  CHECK(got[0].status == "clear");
  CHECK(got[1].status == "clear");
  const std::vector<route::ProblemRun> run = Accepted(p, got);
  double y[2] = {0, 0};
  for (int i = 0; i < 2; i++) {
    REQUIRE(Clear(run[i].run));
    for (const glm::dvec3& q : run[i].run->samples)
      if (std::abs(q.x - 200.0) < 3.0)
        y[i] = q.y;
  }
  CHECK(std::abs(y[0] - y[1]) > 60.0); // not the same hole
}

TEST_CASE("Equal problems get equal proposals, and a cancelled one none",
          "[route][route_propose]") {
  const route::Problem p = Make(
      {Hose(1, "Hose", {{{0, 0, 0}, {1, 0, 0}}, {{400, 0, 0}, {-1, 0, 0}}})},
      Wall(90.0, 60.0, 20.0));
  const route::Proposal a = route::ProposePaths(p)[0];
  const route::Proposal b = route::ProposePaths(p)[0];
  REQUIRE(a.best.run);
  REQUIRE(b.best.run);
  CHECK(route::RunDigest(*a.best.run) == route::RunDigest(*b.best.run));
  CHECK(a.at == b.at);
  CHECK(a.solves == b.solves);
  const std::atomic<bool> cancel{true};
  CHECK(route::ProposePaths(p, {}, &cancel).empty());
  // a limit that stops it is said
  route::ProposeLimits few;
  few.states = 50;
  CHECK_THAT(route::ProposePaths(p, few)[0].stopped,
             ContainsSubstring("places and headings"));
  few = {};
  few.solves = 2;
  CHECK_THAT(route::ProposePaths(p, few)[0].stopped,
             ContainsSubstring("solves are spent"));
}

TEST_CASE("What no path is proposed for is named", "[route][route_propose]") {
  Route r = Hose(1, "Hose", {{{0, 0, 0}, {1, 0, 0}}, {{400, 0, 0}, {-1, 0, 0}}})
                .route;
  CHECK(route::ProposeRefusal(r).empty());
  Route hard = r;
  hard.kind = RouteKind::Rigid;
  CHECK_THAT(route::ProposeRefusal(hard), ContainsSubstring("hard line"));
  Route tree = r;
  tree.segments = {{1, 2}};
  CHECK_THAT(route::ProposeRefusal(tree), ContainsSubstring("branches"));
  Route bare = r;
  bare.clearanceMm.reset();
  CHECK_THAT(route::ProposeRefusal(bare), ContainsSubstring("clearance_mm"));
  Route other = r;
  other.mirrorOf = Route::Mirror{7, {}, {0, 1, 0}};
  CHECK_THAT(route::ProposeRefusal(other), ContainsSubstring("route 7"));
}
