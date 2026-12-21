// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// The path a route takes (docs/assemblies/routing.md#flexible-routes): the
// Hermite span a hose or cable bends least along, at its taut length or at a
// length it is given, and the rigid line's stub, driven through a route.

#include "core/RouteHermite.h"
#include "core/RouteSolve.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <cmath>
#include <random>

using Catch::Matchers::ContainsSubstring;
constexpr double kPiOver2 = 1.5707963267948966;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;
namespace H = route::hermite;

namespace {

route::ResolvedNode Port(uint64_t id, glm::dvec3 at, glm::dvec3 z,
                         std::optional<double> stub = std::nullopt) {
  route::ResolvedNode n;
  n.id = id;
  n.label = "node " + std::to_string(id);
  n.stop = true;
  n.at = at;
  n.z = glm::normalize(z);
  n.stubMm = stub;
  return n;
}

route::ResolvedNode Point(uint64_t id, glm::dvec3 at) {
  route::ResolvedNode n;
  n.id = id;
  n.label = "node " + std::to_string(id);
  n.at = at;
  return n;
}

route::Section HoseSection(double minR = 10.0) {
  route::Section s;
  s.odMm = 8.0;
  s.wallMm = 2.0;
  s.minBendRadiusMm = minR;
  s.formerRadiusMm = minR;
  return s;
}

std::shared_ptr<const route::Solved>
Solve(const Route& r, const route::Section& s,
      std::vector<route::ResolvedNode> nodes, std::string* why = nullptr) {
  route::Resolution res;
  res.nodes = std::move(nodes);
  return route::Build(r, s, res, why);
}

Route Hose() {
  Route r;
  r.kind = RouteKind::Hose;
  r.name = "Hose";
  return r;
}

} // namespace

TEST_CASE("Two coaxial facing ports are joined by a straight", "[route]") {
  const H::Span s = H::Taut({{0, 0, 0}, {1, 0, 0}, {250, 0, 0}, {1, 0, 0}});
  CHECK_THAT(H::Length(s), WithinAbs(250.0, 1e-6));
  CHECK_THAT(H::Energy(s), WithinAbs(0.0, 1e-12));
  CHECK(std::isinf(H::MinRadius(s)));
  // Through a route: the stubs and the span, end to end.
  const auto solved =
      Solve(Hose(), HoseSection(),
            {Port(1, {0, 0, 0}, {1, 0, 0}), Port(2, {300, 0, 0}, {-1, 0, 0})});
  REQUIRE(solved);
  CHECK_THAT(solved->lengthMm, WithinAbs(300.0, 1e-6));
  CHECK(solved->minRadiusMm == 0.0);
  CHECK(solved->lengthMode == "taut");
}

// A cubic is no half circle: the U of least L x integral(kappa^2 ds) bends
// to about 0.9 d/2 at its tip and rounder towards its ends.
TEST_CASE("Two antiparallel ports make a U of about half their distance",
          "[route]") {
  for (const double d : {40.0, 100.0, 400.0}) {
    const H::Span s = H::Taut({{0, 0, 0}, {1, 0, 0}, {0, d, 0}, {-1, 0, 0}});
    glm::dvec3 at{0.0};
    const double r = H::MinRadius(s, &at);
    INFO("d " << d << ": smallest radius " << r);
    CHECK(r > 0.85 * d / 2.0);
    CHECK(r < 1.05 * d / 2.0);
    // It bulges out the way the ports point.
    CHECK(at.x > 0.0);
  }
}

TEST_CASE("Mirror-symmetric ends give a mirror-symmetric span", "[route]") {
  const glm::dvec3 t0 = glm::normalize(glm::dvec3(1, 1, 0.3));
  const glm::dvec3 t1 = glm::normalize(glm::dvec3(1, -1, -0.3));
  const H::Ends e{{0, 0, 0}, t0, {120, 0, 0}, t1};
  for (const H::Span& s : {H::Taut(e), H::AtLength(e, 200.0, 0.0).span}) {
    CHECK_THAT(glm::length(s.m0), WithinRel(glm::length(s.m1), 1e-4));
    for (double t : {0.1, 0.3, 0.5}) {
      const glm::dvec3 a = s.At(t), b = s.At(1.0 - t);
      CHECK_THAT(a.x, WithinAbs(120.0 - b.x, 1e-2));
      CHECK_THAT(a.y, WithinAbs(b.y, 1e-2));
      CHECK_THAT(a.z, WithinAbs(b.z, 1e-2));
    }
  }
}

TEST_CASE("No slack is the taut run, and a fixed length is met", "[route]") {
  const std::vector<route::ResolvedNode> nodes = {
      Port(1, {0, 0, 0}, {1, 0, 0}), Point(2, {150, 80, 20}),
      Port(3, {300, 100, 0}, {0, -1, 0})};
  Route taut = Hose();
  const auto a = Solve(taut, HoseSection(), nodes);
  Route zero = Hose();
  zero.slackPct = 0.0;
  const auto b = Solve(zero, HoseSection(), nodes);
  REQUIRE(a);
  REQUIRE(b);
  CHECK(a->lengthMm == b->lengthMm);
  CHECK(a->hermiteTangents == b->hermiteTangents);
  CHECK(a->segments.size() == 2);

  Route slack = Hose();
  slack.slackPct = 10.0;
  const auto c = Solve(slack, HoseSection(), nodes);
  REQUIRE(c);
  CHECK_THAT(c->lengthMm, WithinAbs(a->lengthMm * 1.1, 0.01));
  CHECK(c->lengthMode == "slack");

  for (const double L : {a->lengthMm + 0.5, 420.0, 600.0}) {
    Route fixed = Hose();
    fixed.fixedLengthMm = L;
    const auto f = Solve(fixed, HoseSection(), nodes);
    REQUIRE(f);
    CHECK_THAT(f->lengthMm, WithinAbs(L, 0.01));
    // the segments add up to it
    double sum = 0.0;
    for (const auto& s : f->segments)
      sum += s.lengthMm;
    CHECK_THAT(sum, WithinAbs(L, 0.01));
  }
  // Shorter than the shortest run that keeps its radius: does_not_reach,
  // naming the shortfall from that.
  REQUIRE(a->reachMm > 0.0);
  CHECK(a->reachMm <= a->tautMm + 1e-9);
  Route shorter = Hose();
  shorter.fixedLengthMm = a->reachMm - 20.0;
  std::string why;
  CHECK_FALSE(Solve(shorter, HoseSection(), nodes, &why));
  CHECK_THAT(why, ContainsSubstring("does_not_reach"));
  CHECK_THAT(why, ContainsSubstring("20 mm short"));
}

// The shortest run that keeps a radius
// (docs/assemblies/routing.md#reach): a quarter turn between (0, 0) along X
// and (100, 100) along Y on a 30 mm radius is an eighth turn, a straight of
// 70 sqrt 2 at 45 degrees and an eighth turn.
TEST_CASE("Arc-straight-arc is the shortest run that keeps its radius",
          "[route]") {
  const H::Ends e{{0, 0, 0}, {1, 0, 0}, {100, 100, 0}, {0, 1, 0}};
  const H::Csc c = H::ArcStraightArc(e, 30.0);
  REQUIRE(c.ok);
  const double want = 30.0 * kPiOver2 + 70.0 * std::sqrt(2.0);
  CHECK_THAT(c.lengthMm, WithinAbs(want, 1e-6));
  // its pieces are the path: as long, and as round
  CHECK_THAT(H::Length(c.pieces), WithinRel(want, 1e-4));
  CHECK_THAT(H::MinRadius(c.pieces), WithinRel(30.0, 2e-3));
  CHECK(glm::length(c.pieces.front().p0 - e.p0) < 1e-9);
  CHECK(glm::length(c.pieces.back().p1 - e.p1) < 1e-9);
  // on a larger radius it is longer, up to the one arc of 100
  const H::Csc one = H::ArcStraightArc(e, 100.0);
  REQUIRE(one.ok);
  CHECK_THAT(one.lengthMm, WithinAbs(100.0 * kPiOver2, 1e-6));
  // a length between: the largest radius that makes it
  const H::Csc mid = H::ArcStraightArcOfLength(e, 150.0, 30.0);
  REQUIRE(mid.ok);
  CHECK(mid.radiusMm > 30.0);
  CHECK(mid.radiusMm < 100.0);
  CHECK_THAT(mid.lengthMm, WithinAbs(150.0, 1e-3));
  CHECK(H::MinRadius(mid.pieces) >= 0.99 * mid.radiusMm);
  // shorter than the shortest on its radius: none
  CHECK_FALSE(H::ArcStraightArcOfLength(e, want - 1.0, 30.0).ok);
}

// friction-routing.md 9: the cubic that bends least between two ends 90
// degrees apart is ~25 % longer than the shortest run keeping the radius,
// and a cut length between the two was refused as not reaching.
TEST_CASE("A cut length between the shortest and the least-bending run "
          "reaches, keeping its radius",
          "[route]") {
  // ends 532 mm apart, a quarter turn between their directions
  const std::vector<route::ResolvedNode> nodes = {
      Port(1, {0, 0, 0}, {1, 0, 0}, 0.0),
      Port(2, {400, 350, 0}, {0, -1, 0}, 0.0)};
  const auto taut = Solve(Hose(), HoseSection(33.0), nodes);
  REQUIRE(taut);
  INFO("taut " << taut->tautMm << ", reach " << taut->reachMm);
  CHECK(taut->reachMm < taut->tautMm - 20.0);
  Route mid = Hose();
  mid.fixedLengthMm = 0.5 * (taut->reachMm + taut->tautMm);
  std::string why;
  const auto m = Solve(mid, HoseSection(33.0), nodes, &why);
  INFO(why);
  REQUIRE(m);
  CHECK_THAT(m->lengthMm, WithinAbs(*mid.fixedLengthMm, 0.01));
  CHECK(m->checks.front().name == "bend_radius");
  CHECK(m->checks.front().status == "pass");
  bool reachRow = false;
  for (const route::Check& c : m->checks)
    if (c.name == "does_not_reach") {
      reachRow = true;
      CHECK(c.status == "pass");
      CHECK_THAT(c.limit, WithinAbs(taut->reachMm, 1e-6));
    }
  CHECK(reachRow);
}

// friction-routing.md 1: slack between two coaxial clips folded the span
// back on its own axis, and its radius read 0, a straight.
TEST_CASE("A span that folds back reads as a fold, not as a straight",
          "[route]") {
  const H::Span fold{{0, 0, 0}, {35, 0, 0}, {204.6, 0, 0}, {204.6, 0, 0}};
  glm::dvec3 at{0.0};
  CHECK(H::MinRadius(fold, &at) == 0.0);
  CHECK_THAT(at.y, WithinAbs(0.0, 1e-9)); // on the clips' axis, turning back
  CHECK(at.x > 0.0);
  CHECK(at.x < 35.0);
  // A route through two coaxial clips gives its slack to the span that
  // can bend, and the clips' span stays straight.
  const std::vector<route::ResolvedNode> nodes = {
      Port(1, {0, 0, 0}, {1, 0, 0}), Port(2, {100, 0, 0}, {1, 0, 0}),
      Port(3, {135, 0, 0}, {1, 0, 0}), Port(4, {300, 120, 0}, {0, -1, 0})};
  Route slack = Hose();
  slack.slackPct = 4.0;
  std::string why;
  const auto s = Solve(slack, HoseSection(20.0), nodes, &why);
  INFO(why);
  REQUIRE(s);
  REQUIRE(s->segments.size() == 3);
  CHECK_THAT(s->segments[1].lengthMm, WithinAbs(35.0, 0.05));
  // All coaxial, the slack bows a span sideways. More than a span can bow for
  // is still a fold, and does not build.
  std::vector<route::ResolvedNode> line = {
      Port(1, {0, 0, 0}, {1, 0, 0}), Port(2, {100, 0, 0}, {1, 0, 0}),
      Port(3, {135, 0, 0}, {1, 0, 0}), Port(4, {300, 0, 0}, {-1, 0, 0})};
  const auto bowed = Solve(slack, HoseSection(20.0), line, &why);
  INFO(why);
  REQUIRE(bowed);
  CHECK_THAT(bowed->lengthMm, WithinAbs(300.0 * 1.04, 0.01));
  CHECK(bowed->minRadiusMm >= 20.0);
  slack.slackPct = 80.0;
  CHECK_FALSE(Solve(slack, HoseSection(20.0), line, &why));
  CHECK_THAT(why, ContainsSubstring("fold"));
}

// friction-routing.md (the loom): a polyline's corner pinned as a via kinks
// a bundle that bends on 90 mm; a soft via lets it pass where it bends
// least, within its radius.
TEST_CASE("A soft via lets the run round a corner within its radius",
          "[route]") {
  const auto corner = [](double radius) {
    route::ResolvedNode v = Point(2, {200, 0, 0});
    v.radiusMm = radius;
    return std::vector<route::ResolvedNode>{
        Port(1, {0, 0, 0}, {1, 0, 0}, 0.0), v,
        Port(3, {200, 200, 0}, {0, -1, 0}, 0.0)};
  };
  const auto hard = Solve(Hose(), HoseSection(90.0), corner(0.0));
  REQUIRE(hard);
  CHECK(hard->checks.front().status == "fail");
  CHECK_FALSE(hard->nodes[1].soft);
  const auto soft = Solve(Hose(), HoseSection(90.0), corner(60.0));
  REQUIRE(soft);
  INFO("hard " << hard->minRadiusMm << " mm, soft " << soft->minRadiusMm
               << " mm, moved " << soft->nodes[1].offsetMm << " mm");
  CHECK(soft->minRadiusMm > 1.4 * hard->minRadiusMm);
  // A ball that reaches the quarter circle of 200 lets the run take it:
  // its 90 mm bend passes.
  const auto round = Solve(Hose(), HoseSection(90.0), corner(100.0));
  REQUIRE(round);
  CHECK(round->checks.front().status == "pass");
  CHECK(soft->nodes[1].soft);
  CHECK(soft->nodes[1].offsetMm > 5.0);
  CHECK(soft->nodes[1].offsetMm <= 60.0 + 1e-9);
  // it moved inside the corner, toward the run's inside
  CHECK(soft->nodes[1].at.x < 200.0);
  CHECK(soft->nodes[1].at.y > 0.0);
  CHECK(soft->lengthMm < hard->lengthMm);
}

TEST_CASE("A soft via is a via's, in a hose's or cable's middle", "[route]") {
  Route r = Hose();
  r.section.odMm = 8.0;
  r.section.wallMm = 2.0;
  r.section.minBendRadiusMm = 20.0;
  RouteNode a, v, b;
  a.id = 1;
  a.kind = RouteNodeKind::Stop;
  v.id = 2;
  v.kind = RouteNodeKind::Via;
  v.radiusMm = 10.0;
  b.id = 3;
  b.kind = RouteNodeKind::Stop;
  r.nodes = {a, v, b};
  CHECK(route::ShapeRefusal(r).empty());
  Route stop = r;
  stop.nodes[0].radiusMm = 10.0;
  CHECK_THAT(route::ShapeRefusal(stop), ContainsSubstring("is a stop"));
  Route rigid = r;
  rigid.kind = RouteKind::Rigid;
  CHECK_THAT(route::ShapeRefusal(rigid), ContainsSubstring("hard line"));
  Route end = r;
  end.nodes[2].kind = RouteNodeKind::Via;
  end.nodes[2].radiusMm = 5.0;
  CHECK_THAT(route::ShapeRefusal(end), ContainsSubstring("an end"));
  Route negative = r;
  negative.nodes[1].radiusMm = -1.0;
  CHECK_THAT(route::ShapeRefusal(negative), ContainsSubstring("above 0"));
  // a breakout is held
  Route tree = r;
  RouteNode c;
  c.id = 4;
  c.kind = RouteNodeKind::Stop;
  tree.nodes.push_back(c);
  tree.segments = {{1, 2}, {2, 3}, {2, 4}};
  CHECK_THAT(route::ShapeRefusal(tree), ContainsSubstring("breakout"));
}

TEST_CASE("Moving an end 1 mm moves the run a little", "[route]") {
  Route r = Hose();
  r.fixedLengthMm = 500.0;
  std::shared_ptr<const route::Solved> last;
  for (double x = 200.0; x <= 260.0; x += 1.0) {
    std::string why;
    const auto s = Solve(
        r, HoseSection(5.0),
        {Port(1, {0, 0, 0}, {1, 0, 0}), Port(2, {x, 120, 30}, {1, 0.2, 0})},
        &why);
    INFO(why);
    REQUIRE(s);
    if (last) {
      REQUIRE(s->samples.size() == last->samples.size());
      double worst = 0.0;
      for (size_t i = 0; i < s->samples.size(); i++)
        worst = std::max(worst, glm::length(s->samples[i] - last->samples[i]));
      INFO("x " << x);
      CHECK(worst < 5.0);
    }
    last = s;
  }
}

TEST_CASE("A hose bent too tight takes the roundest shape and says so",
          "[route]") {
  // Antiparallel ports 40 mm apart: a U of ~20 mm radius at best.
  const std::vector<route::ResolvedNode> nodes = {
      Port(1, {0, 0, 0}, {1, 0, 0}, 0.0), Port(2, {0, 40, 0}, {1, 0, 0}, 0.0)};
  const auto ok = Solve(Hose(), HoseSection(15.0), nodes);
  REQUIRE(ok);
  CHECK(ok->checks.front().name == "bend_radius");
  CHECK(ok->checks.front().status == "pass");
  const auto tight = Solve(Hose(), HoseSection(40.0), nodes);
  REQUIRE(tight); // built: a finding, not an error
  CHECK(tight->checks.front().status == "fail");
  CHECK(tight->checks.front().where.has_value());
}

TEST_CASE("A run bent tighter than its own radius does not build", "[route]") {
  // Antiparallel ports 6 mm apart: a U of ~3 mm radius, under the 4 mm
  // tube's own radius -- no tube can be swept along it.
  const std::vector<route::ResolvedNode> nodes = {
      Port(1, {0, 0, 0}, {1, 0, 0}, 0.0), Port(2, {0, 6, 0}, {1, 0, 0}, 0.0)};
  std::string why;
  CHECK_FALSE(Solve(Hose(), HoseSection(10.0), nodes, &why));
  CHECK(why.find("fold through itself") != std::string::npos);
}

// A via's direction is the chord of its neighbours, however near: beside a
// clip on the laid run it pointed away from the way the run went there, and
// the few millimetres between them folded.
TEST_CASE("A clip on the laid run beside a via does not fold it", "[route]") {
  const std::vector<route::ResolvedNode> nodes = {
      Port(1, {0, 0, 0}, {0.8, 0.5, 0.3}), Point(2, {110, 62, -15}),
      Point(3, {220, 37, 38}), Port(4, {320, 0, 0}, {-0.9, 0.1, 0.2})};
  int turned = 0;
  for (const double slack : {0.0, 5.0}) {
    Route r = Hose();
    if (slack > 0.0)
      r.slackPct = slack;
    const auto laid = Solve(r, HoseSection(30.0), nodes);
    REQUIRE(laid);
    for (const size_t via : {size_t{1}, size_t{2}})
      for (const double off : {-12.0, -4.0, -2.0, 2.0, 4.0, 12.0}) {
        // where the run passes `off` beyond the via, and which way
        const double at = laid->nodeS[via] + off;
        size_t k = 0;
        while (k + 2 < laid->samples.size() && laid->sampleS[k + 1] < at)
          k++;
        const glm::dvec3 a = laid->samples[k], b = laid->samples[k + 1];
        const double f =
            (at - laid->sampleS[k]) / (laid->sampleS[k + 1] - laid->sampleS[k]);
        std::vector<route::ResolvedNode> clipped = nodes;
        clipped.insert(clipped.begin() + static_cast<std::ptrdiff_t>(via) +
                           (off > 0.0 ? 1 : 0),
                       Port(9, a + f * (b - a), b - a, 0.0));
        INFO("slack " << slack << ", " << off << " mm past via " << via + 1);
        std::string why;
        const auto s = Solve(r, HoseSection(30.0), clipped, &why);
        INFO(why);
        CHECK(s);
        if (!s)
          continue;
        CHECK(why.empty());
        // the same run, near enough: no loop thrown to take a short span
        CHECK_THAT(s->lengthMm, WithinRel(laid->lengthMm, 0.03));
        turned += s->minRadiusMm >= 8.0 ? 1 : 0;
      }
  }
  CHECK(turned > 0);
}

TEST_CASE("Nodes listed out of order are refused as a fold, not laid in loops",
          "[route]") {
  // The GUI's case (routes/panel_removes_and_moves_nodes): a hose's first via
  // dragged below its last stop. No node stands beside another, so no via's
  // direction is in doubt; laid another way the run would build, looping.
  const std::vector<route::ResolvedNode> nodes = {
      Port(1, {40, 20, 20}, {1, 0, 0}), Point(3, {150, 100, 20}),
      Port(4, {300, 140, 20}, {-1, 0, 0}), Point(2, {150, -40, 20})};
  route::Section hose = HoseSection(50.0);
  hose.odMm = 17.5;
  Route r = Hose();
  r.slackPct = 5.0;
  std::string why;
  CHECK_FALSE(Solve(r, hose, nodes, &why));
  INFO(why);
  CHECK(why.find("fold") != std::string::npos);
}

TEST_CASE("Slack goes where it bends the run least, not into a fold",
          "[route]") {
  // Two nearly coaxial ports and a via off their line: shared in proportion
  // to taut length, the slack went into the longer, straighter span, which
  // can only lengthen by folding back, and made a cusp.
  const std::vector<route::ResolvedNode> nodes = {
      Port(1, {0, 0, 0}, {1, 0, 0}), Point(2, {120, 45, 0}),
      Port(3, {400, 30, 0}, {-1, -0.05, 0})};
  const auto taut = Solve(Hose(), HoseSection(20.0), nodes);
  REQUIRE(taut);
  Route slack = Hose();
  slack.slackPct = 5.0;
  const auto s = Solve(slack, HoseSection(20.0), nodes);
  REQUIRE(s);
  CHECK_THAT(s->lengthMm, WithinAbs(taut->lengthMm * 1.05, 0.01));
  INFO("taut " << taut->minRadiusMm << " mm, 5 % slack " << s->minRadiusMm
               << " mm");
  CHECK(s->minRadiusMm > 0.5 * taut->minRadiusMm);

  // A via all but on the line still turns to take its share; two facing
  // ports with nothing between bow sideways.
  const std::vector<route::ResolvedNode> onLine = {
      Port(1, {0, 0, 0}, {1, 0, 0}), Point(2, {300, 1, 0}),
      Port(3, {400, 1.5, 0}, {-1, 0, 0})};
  const auto v = Solve(slack, HoseSection(20.0), onLine);
  REQUIRE(v);
  CHECK(v->checks.front().status == "pass");
  const std::vector<route::ResolvedNode> straight = {
      Port(1, {0, 0, 0}, {1, 0, 0}), Port(3, {400, 1.5, 0}, {-1, 0, 0})};
  const auto bow = Solve(slack, HoseSection(20.0), straight);
  REQUIRE(bow);
  CHECK(bow->checks.front().status == "pass");
}

// The car's front motor lead (OD 11.6, 43.2 mm minimum bend) at the pose where
// its ends point along each other: 2 % of slack folded on an 11.8 mm radius,
// where four arcs of 150 mm take it.
TEST_CASE("A few millimetres of slack between ends in line bow the run",
          "[route]") {
  route::Section lead;
  lead.odMm = 11.6;
  lead.minBendRadiusMm = 43.2;
  lead.formerRadiusMm = 43.2;
  // what a real cable's shape is held to: its length, its radius all along,
  // no corner between its pieces, and no more turning than a bow has
  const auto check = [&](const route::Solved& s, double length) {
    CHECK_THAT(s.lengthMm, WithinAbs(length, 0.01));
    CHECK(s.minRadiusMm >= 43.2);
    CHECK(s.checks.front().name == "bend_radius");
    CHECK(s.checks.front().status == "pass");
    double along = 0.0, turned = 0.0;
    const auto& pts = s.branches.front().samples;
    for (size_t i = 1; i < pts.size(); i++)
      along += glm::length(pts[i] - pts[i - 1]);
    CHECK_THAT(along, WithinRel(length, 0.001)); // its chords
    for (size_t i = 2; i < pts.size(); i++) {
      const glm::dvec3 a = pts[i - 1] - pts[i - 2], b = pts[i] - pts[i - 1];
      const double la = glm::length(a), lb = glm::length(b);
      if (la < 1e-9 || lb < 1e-9)
        continue;
      const double turn =
          std::acos(std::clamp(glm::dot(a, b) / (la * lb), -1.0, 1.0));
      // the chords of an arc turn by their length over its radius
      CHECK(turn <= 0.5 * (la + lb) / 43.2 * 1.02 + 1e-6);
      turned += turn;
    }
    return turned;
  };
  Route r = Hose();
  for (const double slack : {0.05, 1.0, 4.0, 12.0, 40.0}) {
    INFO(slack << " mm of slack over 200 mm");
    r.fixedLengthMm = 200.0 + slack;
    std::string why;
    const auto s = Solve(r, lead,
                         {Port(1, {0, 0, 0}, {1, 0, 0}, 0.0),
                          Port(2, {200, 0, 0}, {-1, 0, 0}, 0.0)},
                         &why);
    INFO(why);
    REQUIRE(s);
    CHECK(check(*s, 200.0 + slack) < 2.0 * M_PI);
    // ends that lean nowhere: it hangs, in the plane of its axis
    double lowest = 0.0;
    for (const glm::dvec3& p : s->branches.front().samples) {
      CHECK_THAT(p.y, WithinAbs(0.0, 1e-6));
      CHECK(p.z < 1e-6);
      lowest = std::min(lowest, p.z);
    }
    CHECK(lowest < -std::sqrt(slack));
  }
  // Ends leaning a little, any way: always a run that keeps its radius, and a
  // small move of an end is a small move of the bow.
  glm::dvec3 last{0.0};
  for (int k = 0; k <= 72; k++) {
    const double a = k * M_PI / 36.0;
    const glm::dvec3 lean(0.0, 0.12 * std::cos(a), 0.12 * std::sin(a));
    INFO("leaning " << k * 5 << " degrees round");
    r.fixedLengthMm = 212.0;
    std::string why;
    const auto s =
        Solve(r, lead,
              {Port(1, {0, 0, 0}, glm::dvec3(1, 0, 0) + lean, 0.0),
               Port(2, {200, 0, 0}, glm::dvec3(-1, 0, 0) + 0.5 * lean, 0.0)},
              &why);
    INFO(why);
    REQUIRE(s);
    check(*s, 212.0);
    const auto& pts = s->branches.front().samples;
    const glm::dvec3 mid = pts[pts.size() / 2];
    if (k > 0)
      CHECK(glm::length(mid - last) < 10.0);
    last = mid;
  }
}

// The span's length and bending are the taut search's inner loop, worked out
// a Gauss point at a time from weights computed once; they must be what
// Span::D1 and D2 give, summed in the same order -- bit for bit where the
// compiler does not fuse a multiply and an add (x86-64's baseline).
TEST_CASE("A span's length and energy are D1's and D2's, bit for bit",
          "[route]") {
  // The 32-point Gauss-Legendre rule, as RouteHermite.cpp finds it.
  constexpr int n = 32;
  double x[n], w[n];
  for (int i = 0; i < (n + 1) / 2; i++) {
    double z = std::cos(M_PI * (i + 0.75) / (n + 0.5));
    double pp = 0.0;
    for (int it = 0; it < 100; it++) {
      double p1 = 1.0, p2 = 0.0;
      for (int j = 0; j < n; j++) {
        const double p3 = p2;
        p2 = p1;
        p1 = ((2.0 * j + 1.0) * z * p2 - j * p3) / (j + 1);
      }
      pp = n * (z * p1 - p2) / (z * z - 1.0);
      const double z1 = z;
      z = z1 - p1 / pp;
      if (std::abs(z - z1) < 1e-15)
        break;
    }
    const double wt = 2.0 / ((1.0 - z * z) * pp * pp);
    x[i] = 0.5 * (1.0 - z);
    x[n - 1 - i] = 0.5 * (1.0 + z);
    w[i] = w[n - 1 - i] = 0.5 * wt;
  }
  std::mt19937_64 rng(3);
  std::uniform_real_distribution<double> u(-300.0, 300.0);
  for (int k = 0; k < 500; k++) {
    route::hermite::Span s;
    s.p0 = {u(rng), u(rng), u(rng)};
    s.p1 = {u(rng), u(rng), u(rng)};
    s.m0 = {u(rng), u(rng), u(rng)};
    s.m1 = k % 7 == 0 ? glm::dvec3(0.0) : glm::dvec3(u(rng), u(rng), u(rng));
    double L = 0.0, E = 0.0;
    for (int i = 0; i < n; i++) {
      const glm::dvec3 d1 = s.D1(x[i]), d2 = s.D2(x[i]);
      const double sp = glm::length(d1);
      L += w[i] * sp;
      const double c = glm::length(glm::cross(d1, d2));
      const double spf = std::max(sp, 1e-9);
      E += w[i] * c * c / (spf * spf * spf * spf * spf);
    }
#if defined(__x86_64__) && !defined(__FMA__)
    CHECK(route::hermite::Length(s) == L);
    CHECK(route::hermite::Energy(s) == E);
#else
    CHECK_THAT(route::hermite::Length(s), WithinRel(L, 1e-13));
    CHECK_THAT(route::hermite::Energy(s), WithinRel(E, 1e-12));
#endif
  }
}
