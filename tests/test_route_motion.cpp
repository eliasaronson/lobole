// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Routes over a motion and against their neighbours
// (docs/assemblies/routing.md#over-a-motion, #clearance): a hose on a
// slider-crank's slider, cut once, re-solved at every sample of the
// crank's half turn, must reach at both ends of the stroke; kept clear of a
// post, steered at every sample and keeping its side; a tube's gap to a
// body beside it.

#include "core/AssemblySolve.h"
#include "core/Document.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"
#include "core/Parallel.h"
#include "core/RouteAsked.h"
#include "core/RouteField.h"
#include "core/RouteMotion.h"
#include "core/RouteSolve.h"
#include "core/features/FrameFeature.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <glm/gtc/quaternion.hpp>

#include <atomic>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;

namespace {

constexpr double kPi = 3.14159265358979323846;

// A Frame `name` at `o`, its Z along `z` (X square to it).
void AddFrame(Document& d, const std::string& name, glm::dvec3 o,
              glm::dvec3 z = {0, 0, 1}, double bore = 0.0) {
  auto f = std::make_unique<FrameFeature>(name, FrameKind::Explicit);
  for (int i = 0; i < 3; i++)
    f->origin[i] = o[i];
  f->zAxis = glm::normalize(z);
  f->xAxis = std::abs(z.z) < 0.9 ? glm::dvec3(0, 0, 1) : glm::dvec3(1, 0, 0);
  if (bore > 0.0)
    f->route = FrameRoute{ExprValue{bore}, std::nullopt, std::nullopt};
  d.AddFeature(std::move(f));
}

uint64_t FrameId(const Document& d, size_t i) {
  return d.GetFeature(static_cast<int>(i))->GetId();
}

// The slider-crank: ground (part 1, fixed), a crank of 40 (part 2) on a
// revolute at the origin, a rod of 120 (part 3) and a slider (part 4) on a
// slide along X. Built with the crank at 90 degrees, the slider at
// sqrt(120^2 - 40^2) = 113.1; driving the crank 0..180 degrees takes it
// from 160 to 80. A hose loops out of the plane from a port on the ground
// at (120, 100) to a port 30 above the slider's origin, both pointing
// along +Z: its ends are 70 apart across the stroke's middle and 81 at
// either end of it.
struct SliderCrank {
  std::unique_ptr<Document> ground, crank, rod, slider, post;
  AssemblyDocument asmDoc;
  uint64_t gOcc = 0, cOcc = 0, rOcc = 0, sOcc = 0, crankMate = 0;
  assembly::PartResolver Parts() {
    return [this](uint64_t id, uint64_t) -> const Document* {
      switch (id) {
      case 1:
        return ground.get();
      case 2:
        return crank.get();
      case 3:
        return rod.get();
      case 4:
        return slider.get();
      case 5:
        return post.get();
      }
      return nullptr;
    };
  }
};

std::unique_ptr<SliderCrank> MakeSliderCrank() {
  auto r = std::make_unique<SliderCrank>();
  const double s0 = std::sqrt(120.0 * 120.0 - 40.0 * 40.0);
  r->ground = std::make_unique<Document>();
  AddFrame(*r->ground, "O", {0, 0, 0});
  AddFrame(*r->ground, "rail", {0, 0, 0}, {1, 0, 0});
  AddFrame(*r->ground, "port", {120, 100, 0}, {0, 0, 1}, 12.0);
  r->ground->Regenerate();
  r->crank = std::make_unique<Document>();
  AddFrame(*r->crank, "O", {0, 0, 0});
  AddFrame(*r->crank, "A", {40, 0, 0});
  r->crank->Regenerate();
  r->rod = std::make_unique<Document>();
  AddFrame(*r->rod, "A", {0, 0, 0});
  AddFrame(*r->rod, "B", {120, 0, 0});
  r->rod->Regenerate();
  r->slider = std::make_unique<Document>();
  AddFrame(*r->slider, "B", {0, 0, 0});
  AddFrame(*r->slider, "rail", {0, 0, 0}, {1, 0, 0});
  AddFrame(*r->slider, "port", {0, 30, 0}, {0, 0, 1}, 12.0);
  r->slider->Regenerate();

  const auto occ = [&](const char* name, uint64_t part, glm::dvec3 at,
                       double angle, bool fixed) {
    Occurrence o;
    o.name = name;
    o.partId = part;
    o.fixed = fixed;
    o.position = at;
    o.orientation = glm::angleAxis(angle, glm::dvec3(0, 0, 1));
    return r->asmDoc.AddOccurrence(std::move(o));
  };
  const double rodAngle = std::atan2(-40.0, s0);
  r->gOcc = occ("Ground", 1, {0, 0, 0}, 0.0, true);
  r->cOcc = occ("Crank", 2, {0, 0, 0}, kPi / 2.0, false);
  r->rOcc = occ("Rod", 3, {0, 40, 0}, rodAngle, false);
  r->sOcc = occ("Slider", 4, {s0, 0, 0}, 0.0, false);
  const auto join = [&](const char* name, MateType type, uint64_t a,
                        const Document& pa, size_t fa, uint64_t b,
                        const Document& pb, size_t fb, double rotation,
                        double offset) {
    Mate m;
    m.name = name;
    m.type = type;
    m.a.occurrenceId = a;
    m.a.anchor.frameId = FrameId(pa, fa);
    m.b.occurrenceId = b;
    m.b.anchor.frameId = FrameId(pb, fb);
    m.flipped = false;
    m.rotation = rotation;
    m.offset = offset;
    return r->asmDoc.AddMate(m);
  };
  r->crankMate = join("crank", MateType::Revolute, r->gOcc, *r->ground, 0,
                      r->cOcc, *r->crank, 0, kPi / 2.0, 0.0);
  join("pin", MateType::Revolute, r->cOcc, *r->crank, 1, r->rOcc, *r->rod, 0,
       rodAngle - kPi / 2.0, 0.0);
  join("wrist", MateType::Revolute, r->rOcc, *r->rod, 1, r->sOcc, *r->slider, 0,
       -rodAngle, 0.0);
  join("slide", MateType::Slider, r->gOcc, *r->ground, 1, r->sOcc, *r->slider,
       1, 0.0, s0);
  const assembly::SolveReport rep = assembly::Solve(r->asmDoc, r->Parts());
  REQUIRE(rep.erroredMates == 0);
  return r;
}

Route Hose(const SliderCrank& sc, std::optional<double> fixedMm) {
  Route r;
  r.id = 100;
  r.name = "Hose";
  r.kind = RouteKind::Hose;
  r.section.odMm = 10.0;
  r.section.wallMm = 2.0;
  r.section.minBendRadiusMm = 30.0;
  r.fixedLengthMm = fixedMm;
  RouteNode a, b;
  a.id = 1;
  a.name = "Ground port";
  a.kind = RouteNodeKind::Stop;
  a.at.occurrenceId = sc.gOcc;
  a.at.anchor.frameId = FrameId(*sc.ground, 2);
  b.id = 2;
  b.name = "Slider port";
  b.kind = RouteNodeKind::Stop;
  b.at.occurrenceId = sc.sOcc;
  b.at.anchor.frameId = FrameId(*sc.slider, 2);
  r.nodes = {a, b};
  return r;
}

// Solves `r` where the parts stand, as a solve of the assembly would.
void SolveHere(SliderCrank& sc, Route& r) {
  std::string why;
  const auto sec = route::ResolveSection(r, {}, &why);
  REQUIRE(sec);
  const route::Resolution res =
      route::Resolve(sc.asmDoc, r, *sec, sc.Parts(), nullptr);
  REQUIRE(res.error.empty());
  r.solved = route::Build(r, *sec, res, &why);
  INFO(why);
  REQUIRE(r.solved);
}

const route::Check* Find(const route::RouteMotion& m, const std::string& name) {
  for (const route::Check& c : m.checks)
    if (c.name == name)
      return &c;
  return nullptr;
}

} // namespace

TEST_CASE("A hose on a slider-crank reaches at both ends of the stroke, and "
          "a shorter cut does not",
          "[route]") {
  auto sc = MakeSliderCrank();
  MotionStudy study;
  study.name = "half turn";
  study.driverMate = sc->crankMate;
  study.driverDof = MateDof::Rotation;
  study.from = 0.0;
  study.to = kPi;
  study.samples = 13;
  study.checkClash = false;
  const motion::Result run =
      motion::Run(sc->asmDoc, sc->Parts(), nullptr, study);
  REQUIRE(run.error.empty());
  for (const motion::Sample& s : run.samples)
    REQUIRE(s.solved);

  // Taut where it stands now (mid-stroke), cut to that: over the study it
  // is held at that length, and it does not reach at the ends of the
  // stroke, where its ends stand furthest apart.
  Route taut = Hose(*sc, std::nullopt);
  SolveHere(*sc, taut);
  route::MotionIn in;
  in.asmDoc = &sc->asmDoc;
  in.parts = sc->Parts();
  in.run = &run;
  in.routes = {&taut};
  const auto asCut = route::OverMotion(in);
  REQUIRE(asCut.size() == 1);
  INFO(asCut[0].error);
  REQUIRE(asCut[0].error.empty());
  CHECK(asCut[0].moves);
  CHECK(asCut[0].held == "as cut");
  REQUIRE(asCut[0].poses.size() == 13);
  // The slider at each end: the needed length largest there, the same at
  // both (the port is half-way along the stroke).
  const double ends =
      std::max(asCut[0].poses.front().reachMm, asCut[0].poses.back().reachMm);
  CHECK_THAT(asCut[0].poses.front().reachMm,
             WithinAbs(asCut[0].poses.back().reachMm, 0.5));
  for (const route::PoseRow& p : asCut[0].poses)
    CHECK(p.reachMm <= ends + 1e-6);
  const route::Check* reach = Find(asCut[0], "does_not_reach");
  REQUIRE(reach != nullptr);
  CHECK(reach->status == "fail");
  CHECK((reach->sample == 0 || reach->sample == 12));
  const route::Check* change = Find(asCut[0], "length_change");
  REQUIRE(change != nullptr);
  CHECK(change->value > 1.0);

  // Cut long enough for both ends: it reaches at every sample, keeping its
  // radius; 10 mm shorter, it fails at an end of the stroke.
  Route ok = Hose(*sc, ends + 5.0);
  SolveHere(*sc, ok);
  in.routes = {&ok};
  const auto good = route::OverMotion(in);
  REQUIRE(good[0].error.empty());
  CHECK(good[0].held == "fixed");
  CHECK(Find(good[0], "does_not_reach")->status == "pass");
  const route::Check* bend = Find(good[0], "bend_radius");
  REQUIRE(bend != nullptr);
  INFO(bend->note);
  CHECK(bend->status == "pass");
  CHECK(Find(good[0], "builds") == nullptr);
  for (const route::PoseRow& p : good[0].poses)
    CHECK_THAT(p.lengthMm, WithinAbs(ends + 5.0, 0.01));

  Route shortCut = Hose(*sc, ends - 10.0);
  SolveHere(*sc, shortCut); // it reaches where it stands now
  in.routes = {&shortCut};
  const auto bad = route::OverMotion(in);
  REQUIRE(bad[0].error.empty());
  const route::Check* miss = Find(bad[0], "does_not_reach");
  REQUIRE(miss != nullptr);
  CHECK(miss->status == "fail");
  CHECK((miss->sample == 0 || miss->sample == 12));
  CHECK_THAT(miss->note, ContainsSubstring("short there"));
  // the end poses say why they do not build
  CHECK_THAT(bad[0].poses.front().error, ContainsSubstring("does_not_reach"));
}

TEST_CASE("A route's clearance is its tube's gap to the bodies beside it",
          "[route]") {
  // Two coaxial ports 300 apart along X and a block 20 to 40 off the run:
  // the 10 mm hose's surface is 15 from it.
  auto ports = std::make_unique<Document>();
  AddFrame(*ports, "a", {0, 0, 0}, {1, 0, 0});
  AddFrame(*ports, "b", {300, 0, 0}, {-1, 0, 0});
  ports->Regenerate();
  auto block = std::make_unique<Document>();
  block->AddFeature(std::make_unique<BoxFeature>(
      "Block", glm::dvec3(100, 20, -10), 100.0, 20.0, 20.0));
  block->Regenerate();
  AssemblyDocument a;
  Occurrence po;
  po.name = "Ports";
  po.partId = 1;
  po.fixed = true;
  const uint64_t pOcc = a.AddOccurrence(po);
  Occurrence bo;
  bo.name = "Block";
  bo.partId = 2;
  bo.fixed = true;
  const uint64_t bOcc = a.AddOccurrence(bo);
  const assembly::PartResolver parts = [&](uint64_t id,
                                           uint64_t) -> const Document* {
    return id == 1 ? ports.get() : id == 2 ? block.get() : nullptr;
  };
  Route r;
  r.id = 9;
  r.name = "Hose";
  r.kind = RouteKind::Hose;
  r.section.odMm = 10.0;
  r.section.wallMm = 2.0;
  r.section.minBendRadiusMm = 30.0;
  r.clearanceMm = 10.0;
  RouteNode n1, n2;
  n1.id = 1;
  n1.kind = RouteNodeKind::Stop;
  n1.at.occurrenceId = pOcc;
  n1.at.anchor.frameId = FrameId(*ports, 0);
  n2 = n1;
  n2.id = 2;
  n2.at.anchor.frameId = FrameId(*ports, 1);
  r.nodes = {n1, n2};
  std::string why;
  const auto sec = route::ResolveSection(r, {}, &why);
  REQUIRE(sec);
  const route::Resolution res = route::Resolve(a, r, *sec, parts, nullptr);
  REQUIRE(res.error.empty());
  const auto solved = route::Build(r, *sec, res, &why);
  REQUIRE(solved);

  const route::Neighbours near(a, parts, nullptr);
  REQUIRE(near.Error().empty());
  std::vector<route::Neighbours::Gap> nearest;
  const auto g = near.Clearance(r, *solved, res, 60.0, &nearest);
  REQUIRE(g.any);
  CHECK_FALSE(g.inside);
  CHECK(g.body == "Block");
  // to the block's mesh, less its deflection: 15 at most, not far under
  CHECK(g.gapMm <= 15.0 + 1e-6);
  CHECK(g.gapMm > 14.0);
  CHECK(route::ClearanceCheck(r, g, 10.0, 60.0).status == "pass");
  CHECK(route::ClearanceCheck(r, g, 20.0, 70.0).status == "fail");
  CHECK_THAT(route::ClearanceCheck(r, g, 10.0, 60.0).note,
             ContainsSubstring("without sag"));
  REQUIRE(nearest.size() == 1);

  // Narrowed to the ports' own occurrence there is nothing to measure
  // against: a stop's own part holds the run.
  const route::Neighbours own(a, parts, nullptr, {{pOcc}});
  CHECK_FALSE(own.Clearance(r, *solved, res, 60.0).any);

  // The block moved over the run: the run passes through it.
  a.FindById(bOcc)->position = {0, -30, 0};
  const route::Neighbours through(a, parts, nullptr);
  const auto in = through.Clearance(r, *solved, res, 60.0);
  REQUIRE(in.any);
  CHECK(in.inside);
  CHECK(in.gapMm < 0.0);
  CHECK(route::ClearanceCheck(r, in, 10.0, 60.0).status == "fail");
}

// The slider-crank's hose, kept `clearanceMm` 4 clear, its section bending
// to `minBendMm`, and a 6 mm post standing upright from `postLo`: the run
// over the half turn, steered at every sample as its solve would.
std::vector<route::RouteMotion> PostCase(glm::dvec3 postLo, double minBendMm,
                                         double slackPct) {
  // The slider-crank's hose, and a post standing beside its run: at every
  // sample the run is built as its solve would build it there, steered
  // round the post, each sample's points carried from the one before.
  auto sc = MakeSliderCrank();
  sc->post = std::make_unique<Document>();
  sc->post->AddFeature(
      std::make_unique<BoxFeature>("Post", postLo, 6.0, 6.0, 300.0));
  sc->post->Regenerate();
  Occurrence po;
  po.name = "Post";
  po.partId = 5;
  po.fixed = true;
  sc->asmDoc.AddOccurrence(po);
  MotionStudy study;
  study.name = "half turn";
  study.driverMate = sc->crankMate;
  study.driverDof = MateDof::Rotation;
  study.from = 0.0;
  study.to = kPi;
  study.samples = 13;
  study.checkClash = false;
  const motion::Result run =
      motion::Run(sc->asmDoc, sc->Parts(), nullptr, study);
  REQUIRE(run.error.empty());

  Route hose = Hose(*sc, std::nullopt);
  hose.slackPct = slackPct;
  hose.section.minBendRadiusMm = minBendMm;
  hose.clearanceMm = 4.0;
  std::string why;
  const auto sec = route::ResolveSection(hose, {}, &why);
  REQUIRE(sec);
  {
    const route::Resolution res =
        route::Resolve(sc->asmDoc, hose, *sec, sc->Parts(), nullptr);
    const route::Leaves leaves(sc->asmDoc, sc->Parts(), nullptr);
    hose.solved = route::BuildAround(
        hose, *sec, res, &why,
        [&](const route::Reach& reads) { return leaves.Take(reads); });
    REQUIRE(hose.solved);
  }
  route::MotionIn in;
  in.asmDoc = &sc->asmDoc;
  in.parts = sc->Parts();
  in.run = &run;
  in.routes = {&hose};
  const auto m = route::OverMotion(in);
  REQUIRE(m[0].error.empty());
  return m;
}

TEST_CASE("A hose kept clear over a motion is steered at every sample and "
          "keeps its side",
          "[route]") {
  SECTION("a post beside the run: steered clear where it comes near") {
    const auto m = PostCase({89, 62, -100}, 15.0, 10.0);
    size_t steered = 0;
    for (const route::PoseRow& p : m[0].poses) {
      INFO("sample " << p.index);
      REQUIRE(p.built);
      REQUIRE(p.clearanceMm.has_value());
      CHECK(*p.clearanceMm >= 4.0 - 1e-6); // the run judged is the one built
      CHECK(p.nearest == "Post");
      steered += p.steered;
    }
    // the stroke's end brings the post near: steered there, not before
    CHECK(m[0].poses.front().steered == 0);
    CHECK(m[0].poses.back().steered > 0);
    CHECK(steered > 0);
    const route::Check* c = Find(m[0], "clearance");
    REQUIRE(c != nullptr);
    INFO(c->note);
    CHECK(c->status == "pass");
    CHECK(Find(m[0], "builds") == nullptr); // it kept its side
    // one answer, every time
    const auto again = PostCase({89, 62, -100}, 15.0, 10.0);
    for (size_t i = 0; i < m[0].poses.size(); i++) {
      CHECK(again[0].poses[i].lengthMm == m[0].poses[i].lengthMm);
      CHECK(again[0].poses[i].clearanceMm == m[0].poses[i].clearanceMm);
    }
  }
  SECTION("a post the run sweeps across: it says where it changes sides") {
    // the run's line crosses the post mid-stroke: steered round one side
    // early, through it, then round the other
    const auto m = PostCase({126, 62, -100}, 5.0, 30.0);
    const route::Check* b = Find(m[0], "builds");
    REQUIRE(b != nullptr);
    INFO(b->note);
    CHECK(b->status == "fail");
    CHECK_THAT(b->note, ContainsSubstring("passes 'Post' on the other side"));
    CHECK(b->sample > 0);
    CHECK(Find(m[0], "clearance")->status == "fail");
  }
}

TEST_CASE("Per-span lengths and swivel_deg work over a motion study",
          "[route]") {
  auto sc = MakeSliderCrank();
  AddFrame(*sc->ground, "gport2", {120, 220, 0}, {0, -1, 0}, 12.0);
  AddFrame(*sc->ground, "clip", {120, 140, 0}, {0, -1, 0}, 12.0);
  sc->ground->Regenerate();

  MotionStudy study;
  study.name = "half turn";
  study.driverMate = sc->crankMate;
  study.driverDof = MateDof::Rotation;
  study.from = 0.0;
  study.to = kPi;
  study.samples = 9;
  study.checkClash = false;
  const motion::Result run =
      motion::Run(sc->asmDoc, sc->Parts(), nullptr, study);
  REQUIRE(run.error.empty());

  RouteNode gPort, gClip, sPort;
  gPort.id = 1;
  gPort.name = "Ground port";
  gPort.kind = RouteNodeKind::Stop;
  gPort.at.occurrenceId = sc->gOcc;
  gPort.at.anchor.frameId = FrameId(*sc->ground, 3);
  gClip.id = 2;
  gClip.name = "Clip";
  gClip.kind = RouteNodeKind::Stop;
  gClip.at.occurrenceId = sc->gOcc;
  gClip.at.anchor.frameId = FrameId(*sc->ground, 4);
  sPort.id = 3;
  sPort.name = "Slider port";
  sPort.kind = RouteNodeKind::Stop;
  sPort.at.occurrenceId = sc->sOcc;
  sPort.at.anchor.frameId = FrameId(*sc->slider, 2);

  SECTION("spans emits length_change and does_not_reach per stated span") {
    Route h = Hose(*sc, std::nullopt);
    h.section.minBendRadiusMm = 15.0;
    h.nodes = {gPort, gClip, sPort};
    // Ground-to-Clip (1->2) stays taut; Clip-to-Slider (2->3) takes the stroke
    // cut 2 mm over its reach here so it builds now and falls short at stroke
    // ends.
    SolveHere(*sc, h);
    const double seg23Reach = h.solved->segments[1].reachMm;
    h.spans = {{2, 3, std::nullopt, seg23Reach + 2.0}};
    SolveHere(*sc, h);

    route::MotionIn in;
    in.asmDoc = &sc->asmDoc;
    in.parts = sc->Parts();
    in.run = &run;
    in.routes = {&h};
    const auto m = route::OverMotion(in);
    REQUIRE(m.size() == 1);
    REQUIRE(m[0].error.empty());

    const route::Check* lcFixed = nullptr;
    const route::Check* lcMove = nullptr;
    const route::Check* dnr23 = nullptr;
    for (const route::Check& c : m[0].checks) {
      if (c.name == "length_change") {
        if (c.span && c.span->first == 2 && c.span->second == 3)
          lcMove = &c;
        else if (!c.span)
          lcFixed = &c;
      } else if (c.name == "does_not_reach" && c.span && c.span->first == 2 &&
                 c.span->second == 3) {
        dnr23 = &c;
      }
    }
    REQUIRE(lcMove != nullptr);
    REQUIRE(lcFixed != nullptr);
    REQUIRE(dnr23 != nullptr);
    CHECK(lcMove->value > 1.0);
    CHECK_THAT(lcFixed->value, WithinAbs(0.0, 1e-6));
    CHECK(dnr23->status == "fail");
  }

  SECTION("every span stated holds over the motion at its cut lengths") {
    // Both spans state a length, the first above taut so it is built at a
    // length met to the solve's tolerance, not exactly: the run is held at
    // its spans' lengths, not at a total the spans must add up to.
    // a clip off the port's axis, so the first span can take a length
    AddFrame(*sc->ground, "clip2", {150, 140, 0}, {0, -1, 0}, 12.0);
    sc->ground->Regenerate();
    RouteNode offClip = gClip;
    offClip.at.anchor.frameId = FrameId(*sc->ground, 5);
    Route h = Hose(*sc, std::nullopt);
    h.section.minBendRadiusMm = 15.0;
    h.nodes = {gPort, offClip, sPort};
    SolveHere(*sc, h);
    const double taut12 = h.solved->segments[0].tautMm;
    h.spans = {{1, 2, std::nullopt, taut12 + 4.0}, {2, 3, 30.0, std::nullopt}};
    SolveHere(*sc, h);
    const double cut23 = h.solved->segments[1].lengthMm;
    // the premise: the first span is built to its length only to the
    // solve's tolerance, so a held total would not add up exactly
    CHECK(h.solved->segments[0].lengthMm != taut12 + 4.0);

    route::MotionIn in;
    in.asmDoc = &sc->asmDoc;
    in.parts = sc->Parts();
    in.run = &run;
    in.routes = {&h};
    const auto m = route::OverMotion(in);
    REQUIRE(m.size() == 1);
    REQUIRE(m[0].error.empty());
    CHECK_FALSE(m[0].heldRoute.fixedLengthMm.has_value());
    REQUIRE(m[0].heldRoute.spans.size() == 2);
    CHECK(*m[0].heldRoute.spans[1].lengthMm == cut23);
    for (const route::PoseRow& p : m[0].poses) {
      INFO("sample " << p.index << ": " << p.error);
      CHECK(p.built);
      CHECK(p.error.find("no span left") == std::string::npos);
    }
  }

  SECTION("swivel_deg turns once, as the worst sample wants, and holds it") {
    Route h = Hose(*sc, std::nullopt);
    h.section.minBendRadiusMm = 80.0;
    h.slackPct = 10.0;
    h.nodes[0].swivelDeg = 45.0;
    SolveHere(*sc, h);

    route::MotionIn in;
    in.asmDoc = &sc->asmDoc;
    in.parts = sc->Parts();
    in.run = &run;
    in.routes = {&h};
    const auto m = route::OverMotion(in);
    REQUIRE(m.size() == 1);
    REQUIRE(m[0].error.empty());
    REQUIRE(m[0].poses.size() == run.samples.size());

    // Each sample solved on its own, the stop free to turn there: the
    // worst is the one whose own best bends tightest.
    std::string why;
    const auto sec = route::ResolveSection(h, {}, &why);
    REQUIRE(sec);
    const route::Held held = route::HoldOverMotion(h);
    size_t worst = 0;
    double worstR = std::numeric_limits<double>::infinity();
    std::vector<glm::dvec3> ownZ(run.samples.size());
    for (size_t si = 0; si < run.samples.size(); si++) {
      const AssemblyDocument posed =
          route::PosedAt(sc->asmDoc, run.samples[si]);
      const route::Resolution res =
          route::Resolve(posed, held.route, *sec, sc->Parts(), nullptr);
      REQUIRE(res.error.empty());
      const auto s = route::Build(held.route, *sec, res, &why);
      INFO(why);
      REQUIRE(s);
      REQUIRE(s->nodes[0].z);
      ownZ[si] = *s->nodes[0].z;
      const double r = s->minRadiusMm > 0.0
                           ? s->minRadiusMm
                           : std::numeric_limits<double>::infinity();
      if (r < worstR) {
        worstR = r;
        worst = si;
      }
    }
    // Node 1 sits on fixed Ground: held in its frame is held in the world,
    // the same at every sample, and the worst sample's own choice.
    const double firstDeg = m[0].poses[0].turned.at(0).turnedDeg;
    CHECK(firstDeg > 0.0);
    CHECK(firstDeg <= 45.0 + 1e-6);
    for (const route::PoseRow& p : m[0].poses) {
      REQUIRE(p.built);
      REQUIRE(p.turned.size() == 1);
      REQUIRE(p.turned[0].z.has_value());
      CHECK(p.turned[0].id == 1);
      CHECK_THAT(p.turned[0].turnedDeg, WithinAbs(firstDeg, 1e-9));
      CHECK_THAT(glm::length(*p.turned[0].z - ownZ[worst]),
                 WithinAbs(0.0, 1e-9));
    }
    // and it is a choice: another sample alone would turn it elsewhere
    bool differs = false;
    for (size_t si = 0; si < ownZ.size(); si++)
      differs = differs || glm::length(ownZ[si] - ownZ[worst]) > 1e-6;
    CHECK(differs);
  }
}

TEST_CASE("Over a motion each route keeps clear of the runs built before it "
          "at every sample, and keeps its worst gap",
          "[route]") {
  // The slider-crank's hose, and a second one 15 mm beside it along X:
  // ten-millimetre hoses keeping 4 mm want 14 between centrelines, and
  // the two loops lean together at the ends of the stroke.
  auto sc = MakeSliderCrank();
  AddFrame(*sc->ground, "port2", {135, 100, 0}, {0, 0, 1}, 12.0);
  sc->ground->Regenerate();
  AddFrame(*sc->slider, "port2", {15, 30, 0}, {0, 0, 1}, 12.0);
  sc->slider->Regenerate();
  MotionStudy study;
  study.name = "half turn";
  study.driverMate = sc->crankMate;
  study.driverDof = MateDof::Rotation;
  study.from = 0.0;
  study.to = kPi;
  study.samples = 9;
  study.checkClash = false;
  const motion::Result run =
      motion::Run(sc->asmDoc, sc->Parts(), nullptr, study);
  REQUIRE(run.error.empty());

  const auto over = [&](std::optional<double> clearance) {
    Route first = Hose(*sc, std::nullopt);
    first.slackPct = 10.0;
    Route second = first;
    second.id = 101;
    second.name = "Second";
    second.nodes[0].at.anchor.frameId = FrameId(*sc->ground, 3);
    second.nodes[1].at.anchor.frameId = FrameId(*sc->slider, 3);
    second.clearanceMm = clearance;
    std::string why;
    for (Route* r : {&first, &second}) {
      const auto sec = route::ResolveSection(*r, {}, &why);
      REQUIRE(sec);
      const route::Resolution res =
          route::Resolve(sc->asmDoc, *r, *sec, sc->Parts(), nullptr);
      r->solved = route::Build(*r, *sec, res, &why);
      INFO(why);
      REQUIRE(r->solved);
    }
    route::MotionIn in;
    in.asmDoc = &sc->asmDoc;
    in.parts = sc->Parts();
    in.run = &run;
    // listed later first: the order is the solve's, not the list's
    in.routes = {&second, &first};
    const uint64_t flat = route::Leaves::MadeCount();
    auto m = route::OverMotion(in);
    // the assembly is flattened for its leaves once, not at every sample
    CHECK(route::Leaves::MadeCount() - flat == (clearance ? 1 : 0));

    // Read once, then worked on alone: the parts moved and the routes gone
    // between the two, on one thread, the rows are the same to the bit.
    const std::shared_ptr<route::MotionWork> work =
        route::PrepareOverMotion(in);
    Occurrence* moved = sc->asmDoc.FindById(sc->gOcc);
    const glm::dvec3 stood = moved->position;
    moved->position += glm::dvec3(40, 0, 0);
    second.nodes.clear();
    std::vector<route::RouteMotion> alone;
    route::RunStore::Shared().Clear(); // built again, not handed back
    parallel::For(
        2,
        [&](size_t i) {
          // (inside a loop its share of one thread)
          if (i == 0)
            alone = route::OverMotion(*work);
        },
        1);
    moved->position = stood;
    REQUIRE(alone.size() == m.size());
    for (size_t k = 0; k < m.size(); k++) {
      REQUIRE(alone[k].poses.size() == m[k].poses.size());
      for (size_t i = 0; i < m[k].poses.size(); i++) {
        CHECK(alone[k].poses[i].lengthMm == m[k].poses[i].lengthMm);
        CHECK(alone[k].poses[i].clearanceMm == m[k].poses[i].clearanceMm);
        CHECK(alone[k].poses[i].routeGapMm == m[k].poses[i].routeGapMm);
        CHECK(alone[k].poses[i].steered == m[k].poses[i].steered);
      }
      REQUIRE(alone[k].checks.size() == m[k].checks.size());
      for (size_t i = 0; i < m[k].checks.size(); i++) {
        CHECK(alone[k].checks[i].name == m[k].checks[i].name);
        CHECK(alone[k].checks[i].value == m[k].checks[i].value);
        CHECK(alone[k].checks[i].sample == m[k].checks[i].sample);
        CHECK(alone[k].checks[i].note == m[k].checks[i].note);
      }
    }
    // stopped, it ends without waiting on a sample that never comes
    const std::atomic<bool> cancel{true};
    size_t steps = 0;
    std::mutex counting;
    (void)route::OverMotion(*route::PrepareOverMotion(in),
                            {&cancel, [&] {
                               std::lock_guard lock(counting);
                               steps++;
                             }});
    CHECK(steps == route::MotionSteps(*work));
    return m;
  };
  // Neither keeps a clearance: measured, not checked, and not moved.
  const auto blind = over(std::nullopt);
  REQUIRE(blind.size() == 2);
  double blindLeast = std::numeric_limits<double>::infinity();
  for (const route::PoseRow& p : blind[0].poses) {
    REQUIRE(p.built);
    REQUIRE(p.routeGapMm.has_value());
    CHECK(p.nearestRoute == "Hose");
    blindLeast = std::min(blindLeast, *p.routeGapMm);
  }
  CHECK(Find(blind[0], "route_clearance") == nullptr);
  CHECK(blindLeast < 4.0); // they come nearer than the clearance asked

  // The second keeps 4 mm: steered off the first wherever it can, its
  // worst gap kept with the sample it is at -- and the first, which does
  // not steer, answers the same pair.
  const auto kept = over(4.0);
  REQUIRE(kept.size() == 2);
  double least = std::numeric_limits<double>::infinity();
  size_t at = 0;
  for (const route::PoseRow& p : kept[0].poses) {
    REQUIRE(p.built);
    REQUIRE(p.routeGapMm.has_value());
    if (*p.routeGapMm < least) {
      least = *p.routeGapMm;
      at = p.index;
    }
  }
  CHECK(least > blindLeast);
  CHECK(least > 3.9); // steered off at every sample, to within its probes
  for (size_t i = 0; i < kept[0].poses.size(); i++)
    CHECK(*kept[0].poses[i].routeGapMm >= *blind[0].poses[i].routeGapMm - 1e-9);
  const route::Check* c = Find(kept[0], "route_clearance");
  REQUIRE(c != nullptr);
  INFO(c->note);
  // the row is the measure of the run as built, not of the solve's
  // choices: a steer can land a few hundredths short, and says so
  CHECK(c->status == (c->value >= c->limit ? "pass" : "fail"));
  CHECK(c->value == least);
  CHECK(c->sample == static_cast<int>(at));
  CHECK_THAT(c->note, ContainsSubstring("route 'Hose'"));
  const route::Check* other = Find(kept[1], "route_clearance");
  REQUIRE(other != nullptr);
  CHECK(other->value == least);
  CHECK(other->status == c->status);
}
