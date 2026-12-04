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

using Catch::Matchers::ContainsSubstring;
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
  // Shorter than taut: does_not_reach, naming the shortfall.
  Route shorter = Hose();
  shorter.fixedLengthMm = a->lengthMm - 20.0;
  std::string why;
  CHECK_FALSE(Solve(shorter, HoseSection(), nodes, &why));
  CHECK_THAT(why, ContainsSubstring("does_not_reach"));
  CHECK_THAT(why, ContainsSubstring("20 mm short"));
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
  // ports with nothing between have nowhere to put length but a fold, and
  // the check says so.
  const std::vector<route::ResolvedNode> onLine = {
      Port(1, {0, 0, 0}, {1, 0, 0}), Point(2, {300, 1, 0}),
      Port(3, {400, 1.5, 0}, {-1, 0, 0})};
  const auto v = Solve(slack, HoseSection(20.0), onLine);
  REQUIRE(v);
  CHECK(v->checks.front().status == "pass");
  const std::vector<route::ResolvedNode> straight = {
      Port(1, {0, 0, 0}, {1, 0, 0}), Port(3, {400, 1.5, 0}, {-1, 0, 0})};
  // (folded tighter than its own radius, no tube can follow it: it does
  // not build, and the error says where to put a via)
  std::string why;
  CHECK_FALSE(Solve(slack, HoseSection(20.0), straight, &why));
  CHECK_THAT(why, ContainsSubstring("via point off"));
}
