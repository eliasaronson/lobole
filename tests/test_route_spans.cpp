// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// A route's length per span and a stop free to turn
// (docs/assemblies/routing.md#flexible-routes), solved through
// route::Resolve and route::Build on a small assembly: a route that states
// no span solves exactly as it did before spans existed, a stated span gets
// its own length (vias inside it, on a tree), a swivel turns a stop that
// folds held into one that builds, and the advice names the turn the solve
// itself would build.

#include "core/AssemblySolve.h"
#include "core/Document.h"
#include "core/Occurrence.h"
#include "core/RouteSolve.h"
#include "core/features/FrameFeature.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <memory>
#include <string>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

constexpr double kPi = 3.14159265358979323846;

void AddFrame(Document& d, const std::string& name, glm::dvec3 o,
              glm::dvec3 z) {
  auto f = std::make_unique<FrameFeature>(name, FrameKind::Explicit);
  for (int i = 0; i < 3; i++)
    f->origin[i] = o[i];
  f->zAxis = glm::normalize(z);
  f->xAxis =
      std::abs(f->zAxis.z) < 0.9 ? glm::dvec3(0, 0, 1) : glm::dvec3(1, 0, 0);
  f->route = FrameRoute{ExprValue{12.0}, std::nullopt, std::nullopt};
  d.AddFeature(std::move(f));
}

// Fixed parts, each one Frame at its origin; placed where asked.
struct Bench {
  std::vector<std::unique_ptr<Document>> parts;
  AssemblyDocument asmDoc;
  std::vector<uint64_t> occ, frame;
  // Adds a part with one Frame along `z`, placed at `at`; returns its index.
  size_t Add(glm::dvec3 at, glm::dvec3 z) {
    auto d = std::make_unique<Document>();
    AddFrame(*d, "F", {0, 0, 0}, z);
    d->Regenerate();
    frame.push_back(d->GetFeature(0)->GetId());
    parts.push_back(std::move(d));
    Occurrence o;
    o.name = "P" + std::to_string(parts.size());
    o.partId = parts.size();
    o.fixed = true;
    o.position = at;
    occ.push_back(asmDoc.AddOccurrence(std::move(o)));
    return parts.size() - 1;
  }
  assembly::PartResolver Parts() {
    return [this](uint64_t id, uint64_t) -> const Document* {
      return id >= 1 && id <= parts.size() ? parts[id - 1].get() : nullptr;
    };
  }
  void Solve() { (void)assembly::Solve(asmDoc, Parts()); }
  RouteNode Stop(uint64_t id, size_t part) const {
    RouteNode n;
    n.id = id;
    n.name = "S" + std::to_string(id);
    n.kind = RouteNodeKind::Stop;
    n.at.occurrenceId = occ[part];
    n.at.anchor.frameId = frame[part];
    return n;
  }
  RouteNode Via(uint64_t id, size_t part, glm::dvec3 p,
                double radius = 0.0) const {
    RouteNode n;
    n.id = id;
    n.name = "V" + std::to_string(id);
    n.kind = RouteNodeKind::Via;
    n.at.occurrenceId = occ[part];
    n.pointMm = p;
    n.radiusMm = radius;
    return n;
  }
  route::Resolution Resolve(const Route& r) {
    std::string why;
    const auto sec = route::ResolveSection(r, {}, &why);
    REQUIRE(sec);
    route::Resolution res = route::Resolve(asmDoc, r, *sec, Parts(), nullptr);
    INFO(res.error);
    REQUIRE(res.error.empty());
    return res;
  }
  // The route built where its parts stand; null with `why` when it does not.
  std::shared_ptr<const route::Solved> Build(const Route& r, std::string* why) {
    const auto sec = route::ResolveSection(r, {}, why);
    REQUIRE(sec);
    return route::Build(r, *sec, Resolve(r), why);
  }
};

Route Hose(double rMin = 30.0) {
  Route h;
  h.id = 7;
  h.name = "Hose";
  h.kind = RouteKind::Hose;
  h.section.odMm = 6.0;
  h.section.wallMm = 1.0;
  h.section.minBendRadiusMm = rMin;
  return h;
}

// Every number a run is made of, bit for bit.
uint64_t Fingerprint(const route::Solved& s) {
  uint64_t h = 1469598103934665603ull;
  const auto mix = [&](double v) {
    const uint64_t b = std::bit_cast<uint64_t>(v);
    for (int k = 0; k < 8; k++) {
      h ^= (b >> (8 * k)) & 0xff;
      h *= 1099511628211ull;
    }
  };
  for (const route::Solved::Branch& b : s.branches) {
    for (const glm::dvec3& p : b.hermitePoints)
      mix(p.x), mix(p.y), mix(p.z);
    for (const glm::dvec3& t : b.hermiteTangents)
      mix(t.x), mix(t.y), mix(t.z);
    for (const glm::dvec3& p : b.samples)
      mix(p.x), mix(p.y), mix(p.z);
    mix(b.lengthMm);
  }
  for (const route::Solved::Segment& g : s.segments)
    mix(g.lengthMm), mix(g.tautMm), mix(g.reachMm), mix(g.minRadiusMm);
  for (const route::SolvedNode& n : s.nodes)
    mix(n.at.x), mix(n.at.y), mix(n.at.z);
  mix(s.lengthMm);
  return h;
}

// The bench every solve-level case below runs on: a port at the origin
// pointing +X, two clips along X, a port up and to the side pointing -Y.
struct Layout {
  Bench b;
  size_t a = 0, c1 = 0, c2 = 0, z = 0;
  Layout() {
    a = b.Add({0, 0, 0}, {1, 0, 0});
    c1 = b.Add({120, 0, 0}, {1, 0, 0});
    c2 = b.Add({240, 30, 0}, {1, 0.2, 0});
    z = b.Add({380, 120, 0}, {0, -1, 0});
    b.Solve();
  }
};

} // namespace

// The numbers below are what the solve built before `spans` existed
// (commit f696bf531's RouteSolve.cpp), for routes that state none: the
// span allocation must leave every such route exactly as it was.
TEST_CASE("A route without spans solves bit for bit as before spans",
          "[route]") {
  Layout L;
  Bench& b = L.b;
  struct Case {
    const char* name;
    Route r;
    uint64_t expect;
  };
  std::vector<Case> cases;
  {
    Route r = Hose();
    r.nodes = {b.Stop(1, L.a), b.Stop(2, L.c1), b.Stop(3, L.c2),
               b.Stop(4, L.z)};
    r.slackPct = 10.0;
    cases.push_back({"clips, slack", r, 0x9785b15bcb0360ceull});
  }
  {
    Route r = Hose();
    r.nodes = {b.Stop(1, L.a), b.Via(2, L.c1, {60, 40, 0}), b.Stop(3, L.c2),
               b.Stop(4, L.z)};
    r.slackPct = 15.0;
    cases.push_back({"via turned, slack", r, 0x9b62b821c144c7deull});
  }
  {
    Route r = Hose();
    r.nodes = {b.Stop(1, L.a), b.Stop(2, L.z)};
    r.slackPct = 8.0;
    cases.push_back({"one span, slack", r, 0x3f45a36e7045097bull});
  }
  {
    Route r = Hose();
    r.nodes = {b.Stop(1, L.a), b.Stop(2, L.c1), b.Stop(4, L.z)};
    cases.push_back({"taut", r, 0x5ec8089f839a201eull});
  }
  {
    Route r = Hose();
    r.nodes = {b.Stop(1, L.a), b.Stop(2, L.c1), b.Stop(4, L.z)};
    std::string why;
    const auto taut = b.Build(r, &why);
    REQUIRE(taut);
    r.fixedLengthMm = 0.5 * (taut->tautMm + taut->reachMm);
    cases.push_back({"fixed under taut", r, 0xe1bdcf26411c9f49ull});
    Route longer = r;
    longer.fixedLengthMm = taut->tautMm + 50.0;
    cases.push_back({"fixed over taut", longer, 0x59cdb0d168b1be49ull});
  }
  {
    Route r = Hose();
    r.nodes = {b.Stop(1, L.a), b.Via(2, L.c1, {60, 40, 0}, 15.0),
               b.Stop(4, L.z)};
    r.slackPct = 5.0;
    cases.push_back({"soft via", r, 0x8a3d90133755fdbbull});
  }
  {
    const size_t d = b.Add({-60, 240, 0}, {0, -1, 0});
    b.Solve();
    Route r = Hose();
    r.nodes = {b.Stop(1, L.a), b.Via(2, L.c1, {-40, 60, 0}), b.Stop(4, L.z),
               b.Stop(6, d)};
    r.segments = {{1, 2}, {2, 4}, {2, 6}};
    r.slackPct = 3.0;
    cases.push_back({"tree, slack", r, 0xa517ba9a58657ab9ull});
  }
  // The bits are the compiler's as much as the solver's: recorded with GCC 16
  // (shell.nix), and other compilers round the same sums another way.
#if !defined(__GNUC__) || defined(__clang__) || __GNUC__ < 16
  SKIP("the fingerprints are GCC 16's");
#endif
  for (const Case& c : cases) {
    DYNAMIC_SECTION(c.name) {
      std::string why;
      const auto s = b.Build(c.r, &why);
      INFO(why);
      REQUIRE(s);
      const uint64_t got = Fingerprint(*s);
      char hex[32];
      std::snprintf(hex, sizeof hex, "0x%016llx",
                    static_cast<unsigned long long>(got));
      INFO(c.name << ": " << hex);
      CHECK(got == c.expect);
    }
  }
}

namespace {

// The length of the segments of `s` lying in the span from `a` to `b`.
double SpanLength(const route::Solved& s, uint64_t a, uint64_t b,
                  double route::Solved::Segment::* field =
                      &route::Solved::Segment::lengthMm) {
  double sum = 0.0;
  for (const route::Solved::Segment& g : s.segments)
    if (g.span && ((g.span->first == a && g.span->second == b) ||
                   (g.span->first == b && g.span->second == a)))
      sum += g.*field;
  return sum;
}

double TightestOf(const route::Solved& s, uint64_t stop) {
  double r = std::numeric_limits<double>::infinity();
  for (const route::Solved::Segment& g : s.segments)
    if (g.span && (g.span->first == stop || g.span->second == stop) &&
        g.tightestAt)
      r = std::min(r, g.minRadiusMm);
  return r;
}

double AngleDeg(const glm::dvec3& a, const glm::dvec3& b) {
  return std::acos(std::clamp(glm::dot(glm::normalize(a), glm::normalize(b)),
                              -1.0, 1.0)) *
         180.0 / kPi;
}

// Points the Frame of bench part `part` along `z`.
void TurnFrame(Bench& b, size_t part, const glm::dvec3& z) {
  auto* f = dynamic_cast<FrameFeature*>(b.parts[part]->GetFeature(0));
  REQUIRE(f != nullptr);
  f->zAxis = glm::normalize(z);
  f->xAxis = glm::normalize(glm::cross(f->zAxis, std::abs(f->zAxis.z) < 0.9
                                                     ? glm::dvec3(0, 0, 1)
                                                     : glm::dvec3(1, 0, 0)));
  b.parts[part]->Regenerate();
  b.Solve();
}

} // namespace

TEST_CASE("A span stating slack is its taut length times 1 + slack, and "
          "the rest stays as it was",
          "[route]") {
  Layout L;
  Bench& b = L.b;
  Route base = Hose();
  base.nodes = {b.Stop(1, L.a), b.Stop(2, L.c1), b.Stop(3, L.c2),
                b.Stop(4, L.z)};
  std::string why;
  const auto taut = b.Build(base, &why);
  REQUIRE(taut);
  Route r = base;
  r.spans = {{3, 4, 20.0, std::nullopt}};
  const auto s = b.Build(r, &why);
  INFO(why);
  REQUIRE(s);
  CHECK_THAT(SpanLength(*s, 3, 4),
             WithinRel(1.2 * SpanLength(*taut, 3, 4), 1e-6));
  CHECK_THAT(SpanLength(*s, 1, 2), WithinAbs(SpanLength(*taut, 1, 2), 1e-9));
  CHECK_THAT(SpanLength(*s, 2, 3), WithinAbs(SpanLength(*taut, 2, 3), 1e-9));
  CHECK(s->lengthMode == "taut"); // the route's own: the rest is taut
}

TEST_CASE("A span with via points inside takes its length over them",
          "[route]") {
  Layout L;
  Bench& b = L.b;
  Route base = Hose();
  // a via on the first clip's part, 60 before it and 40 to the side
  base.nodes = {b.Stop(1, L.a), b.Via(5, L.c1, {-60, 40, 0}), b.Stop(3, L.c2),
                b.Stop(4, L.z)};
  std::string why;
  const auto taut = b.Build(base, &why);
  REQUIRE(taut);
  const double tautSpan = SpanLength(*taut, 1, 3);
  Route r = base;
  r.spans = {{1, 3, std::nullopt, tautSpan + 40.0}};
  const auto s = b.Build(r, &why);
  INFO(why);
  REQUIRE(s);
  // two segments, one span, its whole length
  size_t inSpan = 0;
  for (const route::Solved::Segment& g : s->segments)
    inSpan += g.span && g.span->first == 1 && g.span->second == 3 ? 1 : 0;
  CHECK(inSpan == 2);
  CHECK_THAT(SpanLength(*s, 1, 3), WithinAbs(tautSpan + 40.0, 1e-3));
  CHECK_THAT(SpanLength(*s, 3, 4), WithinAbs(SpanLength(*taut, 3, 4), 1e-9));
  // through the via, where it was declared
  const glm::dvec3 via = b.Resolve(r).nodes[1].at;
  CHECK_THAT(s->nodes[1].at.x, WithinAbs(via.x, 1e-9));
  CHECK_THAT(s->nodes[1].at.y, WithinAbs(via.y, 1e-9));
}

TEST_CASE("A span on a branch of a tree builds at its length", "[route]") {
  Layout L;
  Bench& b = L.b;
  // a third end above the breakout, pointing down at it
  const size_t d = b.Add({100, 150, 0}, {0, -1, 0});
  b.Solve();
  Route base = Hose();
  base.nodes = {b.Stop(1, L.a), b.Via(2, L.c1, {-40, 40, 0}), b.Stop(3, L.c2),
                b.Stop(4, L.z), b.Stop(6, d)};
  base.segments = {{1, 2}, {2, 3}, {3, 4}, {2, 6}};
  base.slackPct = 5.0;
  std::string why;
  const auto before = b.Build(base, &why);
  INFO(why);
  REQUIRE(before);
  REQUIRE(before->branches.size() == 3);
  Route r = base;
  const double taut34 =
      SpanLength(*before, 3, 4, &route::Solved::Segment::tautMm);
  r.spans = {{3, 4, std::nullopt, taut34 + 30.0}};
  const auto s = b.Build(r, &why);
  INFO(why);
  REQUIRE(s);
  CHECK_THAT(SpanLength(*s, 3, 4), WithinAbs(taut34 + 30.0, 1e-3));
  // the span's branch is the one it lies on, and the others still build
  CHECK(s->branches.size() == 3);
}

TEST_CASE("A stop free to turn builds where the one held folds, and turns "
          "no further than its cone",
          "[route]") {
  Bench b;
  const size_t a = b.Add({0, 0, 0}, {1, 0, 0});
  const size_t z = b.Add({220, 0, 0}, {-1, 0, 0});
  b.Solve();
  // Two facing coaxial ports with 140 mm more than the gap: held, more than the
  // run can bow for, and a fold.
  Route held = Hose();
  held.nodes = {b.Stop(1, a), b.Stop(2, z)};
  held.fixedLengthMm = 360.0;
  std::string why;
  CHECK_FALSE(b.Build(held, &why));
  CHECK_THAT(why, ContainsSubstring("fold"));
  // the fold's error says which turn would take it
  CHECK_THAT(why, ContainsSubstring("degrees toward"));

  for (const double cone : {30.0, 45.0}) {
    DYNAMIC_SECTION("a " << cone << " degree cone") {
      Route free = held;
      free.nodes[0].swivelDeg = cone;
      const auto s = b.Build(free, &why);
      INFO(why);
      REQUIRE(s);
      REQUIRE(s->nodes[0].z);
      const glm::dvec3 frameZ = b.Resolve(free).nodes[0].z;
      const double turned = AngleDeg(*s->nodes[0].z, frameZ);
      CHECK(turned > 1.0);
      CHECK(turned <= cone + 1e-6);
      CHECK_THAT(s->nodes[0].turnedDeg, WithinAbs(turned, 1e-6));
      CHECK(s->minRadiusMm > 0.5 * 6.0);
      // the run leaves along the turned direction
      const glm::dvec3 leave =
          s->branches[0].samples[1] - s->branches[0].samples[0];
      CHECK(AngleDeg(leave, *s->nodes[0].z) < 1e-6);
    }
  }
  SECTION("about one axis of its frame") {
    Route free = held;
    free.nodes[0].swivelDeg = 135.0;
    free.nodes[0].about = "y";
    const auto s = b.Build(free, &why);
    INFO(why);
    REQUIRE(s);
    const glm::dvec3 axis = glm::normalize(
        glm::dvec3(b.Resolve(free).nodes[0].frame[1])); // the frame's Y
    CHECK_THAT(glm::dot(*s->nodes[0].z, axis), WithinAbs(0.0, 1e-9));
    CHECK(s->nodes[0].turnedDeg <= 135.0 + 1e-6);
  }
}

TEST_CASE("The advice is the turn the solve itself builds, from where each "
          "stop points now",
          "[route]") {
  Layout L;
  Bench& b = L.b;
  Route r = Hose(80.0); // tighter bends than its parts allow
  r.nodes = {b.Stop(1, L.a), b.Stop(2, L.c1), b.Stop(4, L.z)};
  r.slackPct = 10.0;
  std::string why;
  const auto sec = route::ResolveSection(r, {}, &why);
  REQUIRE(sec);
  const auto s = b.Build(r, &why);
  INFO(why);
  REQUIRE(s);
  const auto advice = route::AdviseDirections(r, *sec, b.Resolve(r), s.get());
  REQUIRE_FALSE(advice.empty());
  const std::map<uint64_t, size_t> partOf = {{1, L.a}, {2, L.c1}, {4, L.z}};
  for (const route::DirectionAdvice& adv : advice) {
    DYNAMIC_SECTION("stop " << adv.node) {
      const size_t part = partOf.at(adv.node);
      const glm::dvec3 was = b.Resolve(r)
                                 .nodes[adv.node == 1   ? 0
                                        : adv.node == 2 ? 1
                                                        : 2]
                                 .z;
      CHECK_THAT(adv.angleDeg, WithinAbs(AngleDeg(adv.direction, was), 1e-6));
      CHECK(adv.angleDeg > 0.0);
      CHECK(adv.angleDeg <= 90.0 + 1e-6);
      const double now = TightestOf(*s, adv.node);
      CHECK(adv.radiusMm > now);
      // turned so, the route builds its spans at that radius
      TurnFrame(b, part, adv.direction);
      const auto turned = b.Build(r, &why);
      INFO(why);
      REQUIRE(turned);
      CHECK(TightestOf(*turned, adv.node) >= adv.radiusMm * (1.0 - 1e-6));
      TurnFrame(b, part, was);
    }
  }

  SECTION("a stop that turned is advised from where it turned to") {
    Route free = r;
    free.nodes[2].swivelDeg = 5.0; // the far port, not enough to help
    const auto fs = b.Build(free, &why);
    INFO(why);
    REQUIRE(fs);
    REQUIRE(fs->nodes[2].turnedDeg > 1.0);
    const auto again =
        route::AdviseDirections(free, *sec, b.Resolve(free), fs.get());
    bool advised = false;
    for (const route::DirectionAdvice& adv : again)
      if (adv.node == 4) {
        advised = true;
        CHECK_THAT(adv.angleDeg,
                   WithinAbs(AngleDeg(adv.direction, *fs->nodes[2].z), 1e-6));
      }
    CHECK(advised);
  }

  SECTION("a stop no turn helps has no row") {
    // straight and taut between coaxial ports: nothing fails
    Bench c;
    const size_t a = c.Add({0, 0, 0}, {1, 0, 0});
    const size_t z = c.Add({220, 0, 0}, {-1, 0, 0});
    c.Solve();
    Route line = Hose();
    line.nodes = {c.Stop(1, a), c.Stop(2, z)};
    const auto ls = c.Build(line, &why);
    REQUIRE(ls);
    CHECK(
        route::AdviseDirections(line, *sec, c.Resolve(line), ls.get()).empty());
  }
}
