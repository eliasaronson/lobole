// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Where clips can hold a run (docs/assemblies/routing.md#clip-sites),
// searched on small assemblies through route::FindClipSites: a hose beside a
// plate gets the supports its spacing asks for, each seated; a gap in the
// plate moves a site to its window's edge; a window with no surface is
// unsupported with the stretch it leaves; a hard line's sites stay off its
// bends; a surface not square to the run is turned down by that rule; and
// no spacing is refused.

#include "cad/CADKernel.h"
#include "core/AssemblySolve.h"
#include "core/Document.h"
#include "core/MeshCollide.h"
#include "core/Occurrence.h"
#include "core/RouteField.h"
#include "core/RouteSites.h"
#include "core/RouteSolve.h"
#include "core/features/FrameFeature.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <glm/gtc/quaternion.hpp>

#include <cmath>
#include <cstdlib>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <vector>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;

namespace {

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

// Ports on one part (part 1, at the origin) and plates, each a part of its
// own placed where asked.
struct Bench {
  std::vector<std::unique_ptr<Document>> parts;
  AssemblyDocument asmDoc;
  uint64_t portsOcc = 0;
  std::vector<uint64_t> frames;
  Route r;

  Bench() {
    parts.push_back(std::make_unique<Document>());
    Occurrence o;
    o.name = "Ports";
    o.partId = 1;
    o.fixed = true;
    portsOcc = asmDoc.AddOccurrence(o);
  }
  void Port(glm::dvec3 at, glm::dvec3 z) {
    AddFrame(*parts[0], "F" + std::to_string(frames.size()), at, z);
    parts[0]->Regenerate();
    frames.push_back(parts[0]->GetFeature(frames.size())->GetId());
  }
  // A box from `lo`, `size` along X, Y, Z, placed at `at` turned `q`.
  void Plate(const std::string& name, glm::dvec3 lo, glm::dvec3 size,
             glm::dvec3 at = glm::dvec3(0.0),
             glm::dquat q = glm::dquat(1, 0, 0, 0)) {
    auto d = std::make_unique<Document>();
    d->AddFeature(
        std::make_unique<BoxFeature>(name, lo, size.x, size.y, size.z));
    d->Regenerate();
    parts.push_back(std::move(d));
    Occurrence o;
    o.name = name;
    o.partId = parts.size();
    o.fixed = true;
    o.position = at;
    o.orientation = q;
    asmDoc.AddOccurrence(o);
  }
  assembly::PartResolver Parts() {
    return [this](uint64_t id, uint64_t) -> const Document* {
      return id >= 1 && id <= parts.size() ? parts[id - 1].get() : nullptr;
    };
  }
  RouteNode Stop(uint64_t id, size_t frame) const {
    RouteNode n;
    n.id = id;
    n.kind = RouteNodeKind::Stop;
    n.at.occurrenceId = portsOcc;
    n.at.anchor.frameId = frames[frame];
    return n;
  }
  RouteNode Via(uint64_t id, glm::dvec3 p) const {
    RouteNode n;
    n.id = id;
    n.kind = RouteNodeKind::Via;
    n.at.occurrenceId = portsOcc;
    n.pointMm = p;
    return n;
  }
  route::Resolution res;
  std::shared_ptr<const route::Solved> solved;
  std::shared_ptr<const route::Field> field;
  void Solve() {
    (void)assembly::Solve(asmDoc, Parts());
    std::string why;
    const auto sec = route::ResolveSection(r, {}, &why);
    REQUIRE(sec);
    res = route::Resolve(asmDoc, r, *sec, Parts(), nullptr);
    INFO(res.error);
    REQUIRE(res.error.empty());
    solved = route::Build(r, *sec, res, &why);
    INFO(why);
    REQUIRE(solved);
    const route::Leaves leaves(asmDoc, Parts(), nullptr);
    REQUIRE(leaves.Error().empty());
    route::Box all;
    all.Add(glm::dvec3(-1e5));
    all.Add(glm::dvec3(1e5));
    field = leaves.Take(route::Reach{{all}});
  }
  route::Sites Sites(double spacing, double reach = 20.0, double width = 10.0) {
    route::SitesIn in;
    in.route = &r;
    in.solved = solved.get();
    in.nodes = &res.nodes;
    in.spacingMm = spacing;
    in.clip.reachMm = reach;
    in.clip.widthMm = width;
    in.clip.boreMm = r.section.odMm;
    in.maxStandOffMm = reach;
    in.on = field.get();
    return route::FindClipSites(in);
  }
};

// A hose from (0,0,0) along +X to (1000,0,0), straight, 10 mm across.
void StraightHose(Bench& b) {
  b.Port({0, 0, 0}, {1, 0, 0});
  b.Port({1000, 0, 0}, {-1, 0, 0});
  b.r.id = 1;
  b.r.name = "Hose";
  b.r.kind = RouteKind::Hose;
  b.r.section.odMm = 10.0;
  b.r.section.wallMm = 2.0;
  b.r.section.minBendRadiusMm = 40.0;
  b.r.nodes = {b.Stop(1, 0), b.Stop(2, 1)};
}

// A 1 m plate whose top face is 20 mm under the run, from x0 to x1.
void PlateUnder(Bench& b, const std::string& name, double x0, double x1) {
  b.Plate(name, {x0, -30, -50}, {x1 - x0, 10, 100});
}

const route::SiteCandidate& Chosen(const route::SiteWindow& w) {
  REQUIRE(w.chosen >= 0);
  return w.candidates[static_cast<size_t>(w.chosen)];
}

} // namespace

TEST_CASE("A hose beside a plate gets the supports its spacing asks, each "
          "seated",
          "[route][route_sites]") {
  Bench b;
  StraightHose(b);
  PlateUnder(b, "Plate", -100, 1100);
  b.Solve();
  const route::Sites s = b.Sites(250.0);
  INFO(s.error);
  REQUIRE(s.error.empty());
  REQUIRE(s.supports.size() == 3);
  double prev = 0.0;
  for (const route::SiteWindow& w : s.supports) {
    const route::SiteCandidate& c = Chosen(w);
    CHECK(c.on == "Plate");
    CHECK(c.standOffMm == 0.0);
    CHECK_THAT(c.offsetMm, WithinAbs(20.0, 1e-6));
    CHECK(c.normal.y > 0.999);
    CHECK(c.sMm - prev <= 250.0 + 1e-6);
    prev = c.sMm;
    // the bore on the run, the seat on the plate
    CHECK_THAT(c.boreFrame[3].y, WithinAbs(0.0, 1e-6));
  }
  CHECK(1000.0 - prev <= 250.0 + 1e-6);
  CHECK(s.longestMm <= 250.0 + 1e-6);
  // a looser spacing wants fewer
  CHECK(b.Sites(400.0).supports.size() == 2);
  // the plate further than the clip reaches: stood off by the difference
  const route::Sites far = b.Sites(250.0, 15.0);
  REQUIRE(far.supports.size() == 3);
  CHECK_THAT(Chosen(far.supports[0]).standOffMm, WithinAbs(5.0, 1e-6));
  // nearer than it reaches: the clip would stand in the plate
  const route::Sites near = b.Sites(250.0, 25.0);
  REQUIRE(near.supports.size() == 3);
  CHECK(near.supports[0].chosen < 0);
  CHECK_THAT(near.supports[0].why, ContainsSubstring("nearer than the clip"));
}

TEST_CASE("A gap in the plate moves a site to its window's edge",
          "[route][route_sites]") {
  Bench b;
  StraightHose(b);
  PlateUnder(b, "Left", -100, 410);
  PlateUnder(b, "Right", 600, 1100);
  b.Solve();
  const route::Sites s = b.Sites(300.0);
  REQUIRE(s.error.empty());
  REQUIRE(s.supports.size() == 3);
  const route::SiteWindow& mid = s.supports[1];
  CHECK_THAT(mid.loMm, WithinAbs(400.0, 1e-6));
  CHECK_THAT(mid.hiMm, WithinAbs(600.0, 1e-6));
  const route::SiteCandidate& c = Chosen(mid);
  CHECK(c.on == "Left");
  CHECK(c.sMm < 410.0);
  CHECK(c.sMm >= 400.0);
  // the edge itself is no seat
  bool edge = false;
  for (const route::SiteCandidate& r : s.rejected)
    edge = edge || r.rule == "edge";
  CHECK(edge);
  CHECK(s.longestMm <= 300.0 + 1e-6);
}

TEST_CASE("A window with no surface is unsupported, with the stretch it "
          "leaves",
          "[route][route_sites]") {
  Bench b;
  StraightHose(b);
  PlateUnder(b, "Plate", -100, 450);
  b.Solve();
  const route::Sites s = b.Sites(300.0);
  REQUIRE(s.supports.size() == 3);
  CHECK(s.supports[0].chosen >= 0);
  CHECK(s.supports[1].chosen >= 0);
  const route::SiteWindow& last = s.supports[2];
  CHECK(last.chosen < 0);
  CHECK(last.candidates.empty());
  CHECK_THAT(last.why, ContainsSubstring("no surface"));
  CHECK_THAT(last.stretchMm,
             WithinAbs(1000.0 - Chosen(s.supports[1]).sMm, 1e-6));
  CHECK(s.longestMm > 300.0);
}

TEST_CASE("A hard line's sites stay off its bends", "[route][route_sites]") {
  Bench b;
  b.Port({0, 0, 0}, {1, 0, 0});
  b.Port({500, 500, 0}, {0, -1, 0});
  b.r.id = 1;
  b.r.name = "Line";
  b.r.kind = RouteKind::Rigid;
  b.r.section.odMm = 4.75;
  b.r.section.wallMm = 0.7;
  b.r.section.minBendRadiusMm = 10.0;
  b.r.nodes = {b.Stop(1, 0), b.Via(2, {500, 0, 0}), b.Stop(3, 1)};
  b.Plate("Floor", {-100, -100, -30}, {700, 700, 10});
  b.Solve();
  const route::Sites s = b.Sites(300.0, 20.0, 10.0);
  REQUIRE(s.error.empty());
  REQUIRE(!s.supports.empty());
  // the bend's tangent length on the 10 mm former, and half the clip
  const double keep = 10.0 * std::tan(M_PI / 4.0) + 5.0;
  bool bend = false;
  for (const route::SiteWindow& w : s.supports)
    for (const route::SiteCandidate& c : w.candidates) {
      const double d = std::max(std::abs(c.at.x - 500.0), std::abs(c.at.y));
      CHECK(d >= keep - 1e-6);
    }
  for (const route::SiteCandidate& c : s.rejected)
    bend = bend || c.rule == "bend";
  CHECK(bend);
}

TEST_CASE("A surface not square to the run is turned down by that rule",
          "[route][route_sites]") {
  Bench b;
  StraightHose(b);
  // the plate turned 30 degrees about Z: its face leans along the run
  b.Plate("Ramp", {-600, -30, -50}, {1200, 10, 100}, {500, 0, 0},
          glm::angleAxis(M_PI / 6.0, glm::dvec3(0, 0, 1)));
  b.Solve();
  const route::Sites s = b.Sites(250.0, 20.0, 10.0);
  REQUIRE(s.error.empty());
  bool square = false;
  for (const route::SiteCandidate& c : s.rejected)
    square = square || (c.rule == "square" && c.on == "Ramp");
  CHECK(square);
  for (const route::SiteWindow& w : s.supports)
    CHECK(w.candidates.empty());
}

TEST_CASE("The search judges its places side by side and answers as one "
          "thread does",
          "[route][route_sites]") {
  Bench b;
  StraightHose(b);
  PlateUnder(b, "Left", -100, 410);
  PlateUnder(b, "Right", 600, 1100);
  b.Plate("Ramp", {-300, -30, -50}, {600, 10, 100}, {500, 0, 20},
          glm::angleAxis(M_PI / 6.0, glm::dvec3(0, 0, 1)));
  b.Solve();
  const char* was = std::getenv("LOBOLE_SWEEP_THREADS");
  const std::string before = was ? was : "";
  setenv("LOBOLE_SWEEP_THREADS", "1", 1);
  const route::Sites one = b.Sites(150.0);
  setenv("LOBOLE_SWEEP_THREADS", "8", 1);
  const route::Sites many = b.Sites(150.0);
  if (was)
    setenv("LOBOLE_SWEEP_THREADS", before.c_str(), 1);
  else
    unsetenv("LOBOLE_SWEEP_THREADS");
  REQUIRE(one.error.empty());
  REQUIRE(one.supports.size() == many.supports.size());
  const auto same = [](const route::SiteCandidate& x,
                       const route::SiteCandidate& y) {
    CHECK(x.on == y.on);
    CHECK(x.rule == y.rule);
    CHECK(x.rejected == y.rejected);
    CHECK(x.sMm == y.sMm);
    CHECK(x.at == y.at);
    CHECK(x.offsetMm == y.offsetMm);
    CHECK(x.standOffMm == y.standOffMm);
  };
  for (size_t i = 0; i < one.supports.size(); i++) {
    const route::SiteWindow &x = one.supports[i], &y = many.supports[i];
    CHECK(x.chosen == y.chosen);
    CHECK(x.nearestBody == y.nearestBody);
    CHECK(x.why == y.why);
    REQUIRE(x.candidates.size() == y.candidates.size());
    for (size_t k = 0; k < x.candidates.size(); k++)
      same(x.candidates[k], y.candidates[k]);
  }
  REQUIRE(one.rejected.size() == many.rejected.size());
  REQUIRE(!one.rejected.empty());
  for (size_t k = 0; k < one.rejected.size(); k++)
    same(one.rejected[k], many.rejected[k]);
}

TEST_CASE("No spacing is refused", "[route][route_sites]") {
  Bench b;
  StraightHose(b);
  PlateUnder(b, "Plate", -100, 1100);
  b.Solve();
  const route::Sites s = b.Sites(0.0);
  CHECK_THAT(s.error, ContainsSubstring("spacing_mm"));
  CHECK(s.supports.empty());
}

TEST_CASE("Over a motion, a site on a part that moves away from the run is "
          "rejected naming the sample",
          "[route][route_sites]") {
  Bench b;
  b.Port({0, 0, 0}, {1, 0, 0});
  b.Port({600, 0, 0}, {-1, 0, 0});
  b.r.id = 1;
  b.r.name = "Hose";
  b.r.kind = RouteKind::Hose;
  b.r.section.odMm = 10.0;
  b.r.section.wallMm = 2.0;
  b.r.section.minBendRadiusMm = 40.0;
  b.r.nodes = {b.Stop(1, 0), b.Stop(2, 1)};
  PlateUnder(b, "Floor", -100, 260);
  PlateUnder(b, "Arm", 340, 700);
  const uint64_t armOcc = b.asmDoc.GetOccurrences().back().id;
  b.asmDoc.GetOccurrences().back().fixed = false;
  b.Solve();
  Route held = b.r;
  held.solved = b.solved;

  // Without the study the second support sits on the arm.
  route::SitesIn in;
  in.route = &held;
  in.solved = b.solved.get();
  in.nodes = &b.res.nodes;
  in.spacingMm = 250.0;
  in.clip.reachMm = 20.0;
  in.clip.widthMm = 10.0;
  in.clip.boreMm = 10.0;
  in.maxStandOffMm = 20.0;
  in.on = b.field.get();
  const route::Sites still = route::FindClipSites(in);
  REQUIRE(still.supports.size() == 2);
  CHECK(Chosen(still.supports[0]).on == "Floor");
  CHECK(Chosen(still.supports[1]).on == "Arm");

  // The arm drops 60 mm a sample: a clip on it would pull the hose, cut
  // taut as it is, further than it reaches.
  motion::Result run;
  for (int k = 0; k < 5; k++) {
    motion::Sample smp;
    smp.t = k / 4.0;
    smp.value = -60.0 * k;
    for (const Occurrence& o : b.asmDoc.GetOccurrences()) {
      glm::dmat4 m = o.Rigid();
      if (o.id == armOcc)
        m = glm::translate(glm::dmat4(1.0), glm::dvec3(0, -60.0 * k, 0)) * m;
      smp.worlds.push_back({o.id, m});
    }
    run.samples.push_back(smp);
  }
  route::SitesMotionIn mi;
  mi.motion.asmDoc = &b.asmDoc;
  mi.motion.parts = b.Parts();
  mi.motion.run = &run;
  mi.route = &held;
  std::string why;
  mi.section = *route::ResolveSection(held, {}, &why);
  mi.clipBoreMm = 10.0;
  in.overMotion = route::ClipSitesOverMotion(
      *route::PrepareClipSitesOverMotion(mi), *b.field, &why);
  INFO(why);
  REQUIRE(in.overMotion);
  const route::Sites moved = route::FindClipSites(in);
  REQUIRE(moved.supports.size() == 2);
  CHECK(Chosen(moved.supports[0]).on == "Floor");
  CHECK(Chosen(moved.supports[0]).checkedOverMotion);
  const route::SiteWindow& w = moved.supports[1];
  CHECK(w.chosen < 0);
  CHECK_THAT(w.why, ContainsSubstring("sample"));
  bool motion = false;
  for (const route::SiteCandidate& c : moved.rejected)
    if (c.rule == "motion") {
      motion = true;
      CHECK(c.on == "Arm");
      CHECK(c.sample > 0);
    }
  CHECK(motion);
}

TEST_CASE("No clip sits on a stop's stub", "[route][route_sites]") {
  Bench b;
  b.Port({0, 0, 0}, {1, 0, 0});
  b.Port({300, 0, 0}, {-1, 0, 0});
  b.r.id = 1;
  b.r.name = "Hose";
  b.r.kind = RouteKind::Hose;
  b.r.section.odMm = 10.0;
  b.r.section.wallMm = 2.0;
  b.r.section.minBendRadiusMm = 40.0;
  b.r.nodes = {b.Stop(1, 0), b.Stop(2, 1)};
  PlateUnder(b, "Plate", -100, 400);
  b.Solve();
  // One support, anywhere from 10 to 290 mm along: the first 15 mm (one
  // and a half diameters of stub) and half the clip's width are the
  // port's.
  const route::Sites s = b.Sites(290.0);
  REQUIRE(s.error.empty());
  REQUIRE(s.supports.size() == 1);
  CHECK_THAT(s.supports[0].loMm, WithinAbs(10.0, 1e-6));
  bool stub = false;
  for (const route::SiteCandidate& c : s.rejected)
    stub = stub || c.rule == "stub";
  CHECK(stub);
  for (const route::SiteCandidate& c : s.supports[0].candidates) {
    CHECK(c.sMm >= 20.0 - 1e-6);
    CHECK(c.sMm <= 280.0 + 1e-6);
  }
}

TEST_CASE("A loom's sites are judged on the bundle of the branch they are on",
          "[route][route_sites]") {
  // A trunk from A along +X to B carrying six 1.5 mm2 wires, and a branch
  // from a breakout at (500, 0) up to C carrying one 0.5 mm2 wire: the
  // trunk's bundle is 9.2 mm across, the branch's 4.0. A 6 mm clip passes
  // the branch and not the trunk, and leaves the branch's bundle 11 degrees
  // of play where the whole loom's section would leave it none.
  Bench b;
  b.Port({0, 0, 0}, {1, 0, 0});
  b.Port({1000, 0, 0}, {-1, 0, 0});
  b.Port({500, 600, 0}, {0, -1, 0});
  b.r.id = 1;
  b.r.name = "Loom";
  b.r.kind = RouteKind::Cable;
  b.r.nodes = {b.Stop(1, 0), b.Stop(2, 1), b.Stop(3, 2), b.Via(4, {500, 0, 0})};
  b.r.segments = {{1, 4}, {4, 2}, {4, 3}};
  for (int i = 0; i < 6; i++) {
    RouteWire w;
    w.name = "P" + std::to_string(i);
    w.from = 1;
    w.to = 2;
    w.type = "flry_b_1_5";
    b.r.wires.push_back(w);
  }
  RouteWire sig;
  sig.name = "SIG";
  sig.from = 1;
  sig.to = 3;
  sig.type = "flry_b_0_5";
  b.r.wires.push_back(sig);
  b.r.sleeve = "dr25_tw_sleeve";
  // under the trunk, and beside the branch at each of its windows, turned 8
  // degrees about Z: their faces 8 degrees off square to the branch
  PlateUnder(b, "Under", -100, 1100);
  for (const double y : {112.5, 362.5})
    b.Plate("Beside", {-5, -40, -50}, {10, 80, 100}, {535, y, 0},
            glm::angleAxis(8.0 * M_PI / 180.0, glm::dvec3(0, 0, 1)));
  b.Solve();
  route::SitesIn in;
  in.route = &b.r;
  in.solved = b.solved.get();
  in.nodes = &b.res.nodes;
  in.spacingMm = 250.0;
  in.clip.reachMm = 20.0;
  in.clip.widthMm = 10.0;
  in.clip.boreMm = 6.0;
  in.maxStandOffMm = 20.0;
  in.on = b.field.get();
  const route::Sites s = route::FindClipSites(in);
  REQUIRE(s.error.empty());
  bool fit = false;
  for (const route::SiteCandidate& c : s.rejected)
    fit = fit || c.rule == "fit";
  CHECK(fit);
  int onBranch = 0;
  for (const route::SiteWindow& w : s.supports) {
    const double od = b.solved->branches[w.branch].diameterMm;
    INFO("branch " << w.branch << " " << od << " mm: " << w.why);
    if (od > 6.0) {
      CHECK(w.candidates.empty());
      continue;
    }
    REQUIRE(w.chosen >= 0);
    CHECK(Chosen(w).on == "Beside");
    onBranch++;
  }
  CHECK(onBranch == 2);
}

TEST_CASE("A short branch between two breakouts that no clip holds is bridged "
          "by the clips round it",
          "[route][route_sites]") {
  // A trunk along X with breakouts at 400 and 520, a 130 mm tail up from the
  // first and down from the second, and nothing to clip the 120 mm between
  // them to. Plates under the trunk far from each breakout and near it: half
  // the spacing from each, the far ones serve their own branches, and leave
  // 440 mm of run through the two breakouts unheld.
  const auto loom = [](Bench& b, bool near, bool between) {
    b.Port({0, 0, 0}, {1, 0, 0});
    b.Port({920, 0, 0}, {-1, 0, 0});
    b.Port({400, 130, 0}, {0, -1, 0});
    b.Port({520, -130, 0}, {0, 1, 0});
    b.r.id = 1;
    b.r.name = "Loom";
    b.r.kind = RouteKind::Cable;
    b.r.section.odMm = 5.0;
    b.r.section.minBendRadiusMm = 15.0;
    b.r.nodes = {b.Stop(1, 0), b.Stop(2, 1),          b.Stop(3, 2),
                 b.Stop(4, 3), b.Via(5, {400, 0, 0}), b.Via(6, {520, 0, 0})};
    b.r.segments = {{1, 5}, {5, 6}, {6, 2}, {5, 3}, {6, 4}};
    // (along Z beside the run, so the tails' own bends meet nothing)
    const auto under = [&](const std::string& name, double x0, double x1) {
      b.Plate(name, {x0, -40, -30}, {x1 - x0, 80, 10});
    };
    under("Far left", 205, 240);
    under("Far right", 680, 715);
    if (near) {
      under("Near left", 345, 370);
      under("Near right", 550, 575);
    }
    if (between)
      under("Between", 440, 480);
    b.Solve();
  };
  // how far from breakout `node` the chosen site of the trunk there is
  const auto off = [](const Bench& b, const route::Sites& s, uint64_t node,
                      uint64_t end) {
    for (const route::SiteWindow& w : s.supports) {
      const route::Solved::Branch& br = b.solved->branches[w.branch];
      const bool front = br.nodes.front() == node && br.nodes.back() == end;
      if (!front && !(br.nodes.back() == node && br.nodes.front() == end))
        continue;
      const double at = Chosen(w).sMm;
      return front ? at : br.lengthMm - at;
    }
    return std::numeric_limits<double>::infinity();
  };
  {
    Bench b;
    loom(b, true, false);
    const route::Sites s = b.Sites(400.0);
    REQUIRE(s.error.empty());
    REQUIRE(s.bridged.size() == 1);
    CHECK(b.solved->branches[s.bridged[0]].nodes ==
          std::vector<uint64_t>{5, 6});
    CHECK(s.supports.size() == 2);
    const double through = off(b, s, 5, 1) + 120.0 + off(b, s, 6, 2);
    CHECK(through <= 400.0);
    CHECK(s.longestMm <= 400.0);
    CHECK(s.longestMm >= through - 1.0);
  }
  {
    // the clips round it have nowhere nearer to go: it wants one, and says
    // that none can be had
    Bench b;
    loom(b, false, false);
    const route::Sites s = b.Sites(400.0);
    CHECK(s.bridged.empty());
    REQUIRE(s.supports.size() == 3);
    CHECK(off(b, s, 5, 1) + 120.0 + off(b, s, 6, 2) > 400.0);
    size_t none = 0;
    for (const route::SiteWindow& w : s.supports)
      none += w.chosen < 0 ? 1 : 0;
    CHECK(none == 1);
  }
  {
    // a clip can hold it: it does, and the others keep their windows
    Bench b;
    loom(b, true, true);
    const route::Sites s = b.Sites(400.0);
    CHECK(s.bridged.empty());
    REQUIRE(s.supports.size() == 3);
    for (const route::SiteWindow& w : s.supports)
      CHECK(w.chosen >= 0);
  }
}

TEST_CASE("A clip's clearance is to the nearest body, and only bodies that "
          "could be nearest are measured",
          "[route][route_sites]") {
  Bench b;
  StraightHose(b);
  PlateUnder(b, "Plate", -100, 1100);
  // Rods along the run over it, at distances no order of their names gives,
  // one standing where a clip would: each turned, so its box is no bound of
  // its own.
  for (int i = 0; i < 24; i++) {
    const double up = 14.0 + static_cast<double>((i * 37) % 24);
    b.Plate("Rod " + std::to_string(i), {-40, 0, 0}, {80, 3, 3},
            {40.0 * i, i == 12 ? 2.0 : up, (i % 5) * 4.0 - 8.0},
            glm::angleAxis(0.1 * i, glm::normalize(glm::dvec3(1, 2, 1))));
  }
  b.Solve();
  route::SitesIn in;
  in.route = &b.r;
  in.solved = b.solved.get();
  in.nodes = &b.res.nodes;
  in.spacingMm = 150.0;
  in.clip.reachMm = 20.0;
  in.clip.widthMm = 10.0;
  in.clip.boreMm = 10.0;
  in.maxStandOffMm = 20.0;
  // a block standing for the clip: from the seat to a little over the run
  in.clip.mesh = collide::Cached(CADKernel::Instance().CreateBox(
      glm::dvec3(-7, -20, -5), glm::dvec3(7, 7, 5)));
  std::vector<route::FieldLeaf> plate;
  for (const route::FieldLeaf& l : b.field->Leaves())
    if (l.path == "Plate")
      plate.push_back(l);
  const route::Field on(plate);
  in.on = &on;
  in.keepClear = b.field.get();
  const uint64_t t0 = route::ClipClearanceTests();
  const route::Sites all = route::FindClipSites(in);
  const uint64_t tests = route::ClipClearanceTests() - t0;
  REQUIRE(all.error.empty());
  const auto placesOf = [](const route::Sites& s) {
    std::map<double, route::SiteCandidate> by;
    for (const route::SiteWindow& w : s.supports)
      for (const route::SiteCandidate& c : w.candidates)
        by[c.sMm] = c;
    for (const route::SiteCandidate& c : s.rejected)
      by[c.sMm] = c;
    return by;
  };
  // Against each body alone, in the field's order: the first it runs into,
  // else the first of the least.
  struct Least {
    double mm = std::numeric_limits<double>::infinity();
    std::string of;
  };
  std::map<double, Least> want;
  uint64_t alone = 0, ranInto = 0;
  const uint64_t w0 = route::ClipOverlapWalks();
  for (const route::FieldLeaf& l : b.field->Leaves()) {
    const route::Field one(std::vector<route::FieldLeaf>{l});
    in.keepClear = &one;
    const uint64_t a0 = route::ClipClearanceTests();
    const route::Sites s = route::FindClipSites(in);
    alone += route::ClipClearanceTests() - a0;
    for (const auto& [at, c] : placesOf(s)) {
      if (c.clearOf.empty())
        continue;
      const double d = c.rule == "clearance" ? -1.0 : *c.clearanceMm;
      ranInto += d < 0.0 || d == 0.0;
      Least& w = want[at];
      if (d < w.mm)
        w = {d, c.clearOf};
    }
  }
  const uint64_t overlapWalks = route::ClipOverlapWalks() - w0;
  size_t met = 0, measured = 0;
  for (const auto& [at, c] : placesOf(all)) {
    INFO("at " << at);
    const auto it = want.find(at);
    if (it == want.end()) {
      CHECK(c.clearOf.empty());
      continue;
    }
    CHECK(c.clearOf == it->second.of);
    if (it->second.mm < 0.0) {
      CHECK(c.rule == "clearance");
      met++;
    } else {
      REQUIRE(c.clearanceMm);
      CHECK(*c.clearanceMm == it->second.mm);
      measured++;
    }
  }
  CHECK(met > 0);
  CHECK(measured > 20);
  INFO(tests << " asked together, " << alone << " each body alone");
  CHECK(tests * 10 < alone * 8);
  // The walk that tells a touch from an overlap is asked only where the
  // distance is 0; more than that says nothing crosses.
  CHECK(overlapWalks == ranInto);
}

TEST_CASE("A clip among long round tubes is measured near its nearest points, "
          "not down their slivers",
          "[route][route_sites]") {
  Bench b;
  StraightHose(b);
  PlateUnder(b, "Plate", -100, 1100);
  // A frame's tubes across and along the run: each one's triangles are
  // slivers its whole length, whose boxes are the tube's.
  auto frame = std::make_unique<Document>();
  for (int i = 0; i < 16; i++)
    frame->AddFeature(std::make_unique<CylinderFeature>(
        "Tube " + std::to_string(i),
        glm::dvec3(60.0 * i - 300.0, 45.0 + (i * 7) % 11, -400.0),
        glm::normalize(glm::dvec3(0.7 - 0.05 * i, 0.04 * (i % 3), 1.0)), 12.7,
        900.0));
  frame->Regenerate();
  b.parts.push_back(std::move(frame));
  Occurrence o;
  o.name = "Frame";
  o.partId = b.parts.size();
  o.fixed = true;
  b.asmDoc.AddOccurrence(o);
  b.Solve();
  route::SitesIn in;
  in.route = &b.r;
  in.solved = b.solved.get();
  in.nodes = &b.res.nodes;
  in.spacingMm = 150.0;
  in.clip.reachMm = 20.0;
  in.clip.widthMm = 30.0;
  in.clip.boreMm = 10.0;
  in.maxStandOffMm = 20.0;
  // round, as a clip's band is
  in.clip.mesh = collide::Cached(CADKernel::Instance().CreateCylinder(
      glm::dvec3(0, 0, -15), glm::dvec3(0, 0, 1), 9.0, 30.0));
  std::vector<route::FieldLeaf> plate, others;
  for (const route::FieldLeaf& l : b.field->Leaves())
    (l.path == "Plate" ? plate : others).push_back(l);
  const route::Field on(plate);
  in.on = &on;
  in.keepClear = b.field.get();
  const uint64_t t0 = collide::testing::TriangleTests();
  const route::Sites s = route::FindClipSites(in);
  const uint64_t tests = collide::testing::TriangleTests() - t0;
  REQUIRE(s.error.empty());
  // Each as far as the two meshes are, found without a bound.
  size_t measured = 0;
  uint64_t whole = 0;
  for (const route::SiteWindow& w : s.supports)
    for (const route::SiteCandidate& c : w.candidates) {
      INFO("at " << c.sMm);
      if (!c.clearanceMm)
        continue;
      const glm::dmat4 xf = route::ClipBoreFrame(
          in.clip, c.at, route::ClipAxis(b.r, c.direction, c.normal), c.normal);
      const uint64_t w0 = collide::testing::TriangleTests();
      double least = std::numeric_limits<double>::infinity();
      for (const route::FieldLeaf& l : others)
        least = std::min(least,
                         in.clip.mesh->Closest(xf, *l.mesh, l.world).distance);
      whole += collide::testing::TriangleTests() - w0;
      CHECK_THAT(*c.clearanceMm, WithinAbs(least, 1e-9));
      measured++;
    }
  REQUIRE(measured > 10);
  INFO(tests << " triangle pairs for the search, " << whole
             << " for its sites' bodies without a bound");
  CHECK(tests * 15 < whole);
}
