// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "CostCheck.h"
#include "core/AssemblyLoopSolve.h"
#include "core/AssemblySolve.h"
#include "core/Document.h"
#include "core/Handedness.h"
#include "core/Occurrence.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/SketchFeature.h"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include "core/MotionStudy.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <memory>

using Catch::Matchers::WithinAbs;

namespace {

glm::dmat4 AtX(double x) {
  return glm::translate(glm::dmat4(1.0), glm::dvec3(x, 0.0, 0.0));
}

// A revolute joint about Z between two connector frames, with no flip so its
// adjustment is exactly Rz(rotation) — the algebra in the four-bar below is
// then checkable by hand.
assembly::LoopMate Revolute(uint64_t id, uint64_t a, const glm::dmat4& fa,
                            uint64_t b, const glm::dmat4& fb, double seed) {
  assembly::LoopMate m;
  m.id = id;
  m.type = MateType::Revolute;
  m.aOcc = a;
  m.bOcc = b;
  m.fa = fa;
  m.fb = fb;
  m.flipped = false;
  m.rotation = seed;
  return m;
}

assembly::LoopMate Fastened(uint64_t id, uint64_t a, const glm::dmat4& fa,
                            uint64_t b, const glm::dmat4& fb) {
  assembly::LoopMate m;
  m.id = id;
  m.type = MateType::Fastened;
  m.aOcc = a;
  m.bOcc = b;
  m.fa = fa;
  m.fb = fb;
  m.flipped = false;
  return m;
}

bool Lists(const std::vector<uint64_t>& v, uint64_t id) {
  return std::find(v.begin(), v.end(), id) != v.end();
}

static const SketchPlane kXY(PlaneType::XY);

std::unique_ptr<Document> BuildBox() {
  auto doc = std::make_unique<Document>();
  auto sk = std::make_unique<SketchFeature>("Sketch", kXY);
  sk->AddRectangle({0, 0}, {4, 4});
  doc->AddFeature(std::move(sk));
  const uint64_t sketchId = doc->GetFeature(0)->GetId();
  doc->AddFeature(std::make_unique<ExtrudeFeature>("Pad", sketchId, 3.0,
                                                   ExtrudeMode::NewBody));
  doc->Regenerate();
  return doc;
}

Occurrence MakeOcc(uint64_t partId, glm::dvec3 pos, bool fixed = false) {
  Occurrence o;
  o.partId = partId;
  o.position = pos;
  o.fixed = fixed;
  return o;
}

// A fastened mate between two occurrence ORIGINS — no geometry to resolve, so
// several of them between the same pair are exactly consistent by
// construction. The flange case in miniature.
Mate OriginMate(uint64_t a, uint64_t b, double offset = 0.0) {
  Mate m;
  m.type = MateType::Fastened;
  m.a.occurrenceId = a;
  m.a.anchor.origin = true;
  m.b.occurrenceId = b;
  m.b.anchor.origin = true;
  m.flipped = false;
  m.offset = offset;
  return m;
}

} // namespace

// ---------------------------------------------------------------------------
// The numeric core, on hand-built problems (no geometry, no Document).
// ---------------------------------------------------------------------------

TEST_CASE("A loop-free problem never enters the numeric pass",
          "[assembly][solve][loops]") {
  assembly::LoopProblem p;
  p.mates.push_back(Revolute(1, 10, glm::dmat4(1.0), 20, glm::dmat4(1.0), 0.0));
  p.tree.push_back({0, 10, 20, false});
  p.anchor.emplace_back(10, glm::dmat4(1.0));

  const assembly::LoopSolution s = assembly::SolveLoops(p);
  CHECK_FALSE(s.ran);
  CHECK(s.dof == 0);
}

TEST_CASE("EvaluateTree places a chain the way the A3 pass does",
          "[assembly][solve][loops]") {
  assembly::LoopProblem p;
  // Ground -> crank about the origin, crank's far end 40 mm out.
  p.mates.push_back(Revolute(1, 10, glm::dmat4(1.0), 20, glm::dmat4(1.0),
                             glm::half_pi<double>()));
  p.tree.push_back({0, 10, 20, false});
  p.anchor.emplace_back(10, glm::dmat4(1.0));

  const auto world = assembly::EvaluateTree(p, p.mates);
  REQUIRE(world.count(20) == 1);
  // A quarter turn about Z takes the crank's local +X to world +Y.
  const glm::dvec3 tip = glm::dvec3(world.at(20) * glm::dvec4(40, 0, 0, 1));
  CHECK_THAT(tip.x, WithinAbs(0.0, 1e-4));
  CHECK_THAT(tip.y, WithinAbs(40.0, 1e-4));
}

TEST_CASE("A four-bar linkage closes and reports one degree of freedom",
          "[assembly][solve][loops]") {
  // Parallelogram crank-rocker: ground pivots 100 apart, crank and rocker
  // both 40, coupler 100. Mobility 1, and the solution family is
  // theta2 = -theta1, theta3 = theta1, theta4 = theta1.
  //
  //   occ 10 ground (fixed)   20 crank   30 coupler   40 rocker
  assembly::LoopProblem p;
  p.mates.push_back( // J1 ground-crank
      Revolute(1, 10, glm::dmat4(1.0), 20, glm::dmat4(1.0), 0.3));
  p.mates.push_back( // J2 crank-coupler
      Revolute(2, 20, AtX(40.0), 30, glm::dmat4(1.0), 0.0));
  p.mates.push_back( // J3 coupler-rocker
      Revolute(3, 30, AtX(100.0), 40, AtX(40.0), 0.0));
  p.mates.push_back( // J4 rocker-ground
      Revolute(4, 10, AtX(100.0), 40, glm::dmat4(1.0), 0.0));
  p.tree.push_back({0, 10, 20, false});
  p.tree.push_back({1, 20, 30, false});
  p.tree.push_back({2, 30, 40, false});
  p.cut.push_back(3); // J4 closes the loop
  p.anchor.emplace_back(10, glm::dmat4(1.0));

  const assembly::LoopSolution s = assembly::SolveLoops(p);
  REQUIRE(s.unavailable.empty());
  CHECK(s.ran);
  CHECK(s.converged);
  CHECK(s.residualMm < 1e-3);

  // Four joint angles, three independent loop equations (the other three rows
  // are identically zero because the axes are parallel) => one DOF. Grubler
  // would have said 6*3 - 5*4 = -2 here.
  CHECK(s.dof == 1);
  CHECK(s.conflicting.empty());

  // And the joint that CLOSES the loop is not called redundant. Three of its
  // six rows are structurally zero (the axes are parallel, so the loop cannot
  // say anything about z or tilt) — but remove it and there is no linkage
  // left, so "some dependent rows" must not read as "this mate does nothing".
  CHECK(s.redundant.empty());

  // Closure: the rocker's ground pivot must sit on the ground pivot at x=100.
  REQUIRE(s.world.count(40) == 1);
  const glm::dvec3 pivot = glm::dvec3(s.world.at(40)[3]);
  CHECK_THAT(pivot.x, WithinAbs(100.0, 1e-3));
  CHECK_THAT(pivot.y, WithinAbs(0.0, 1e-3));
  CHECK_THAT(pivot.z, WithinAbs(0.0, 1e-3));

  // Every joint axis is Z, so a closed loop must have its rotations sum: the
  // three tree joints carry the rocker exactly as far round as the cut joint
  // says it went. Branch-INDEPENDENT, which matters — a four-bar with equal
  // opposite links has two assembly modes (parallelogram and crossed) and
  // both are correct answers. Which one LM lands on is a property of the
  // seed, not of the mechanism.
  const double sum = static_cast<double>(s.solved[0].rotation) +
                     s.solved[1].rotation + s.solved[2].rotation;
  CHECK_THAT(sum, WithinAbs(s.solved[3].rotation, 1e-4));
}

TEST_CASE("A four-bar seeded on a branch stays on it",
          "[assembly][solve][loops]") {
  // The same linkage seeded at an exact parallelogram pose
  // (theta2 = -theta1, theta3 = theta4 = theta1). It is already closed, so
  // the solver must recognise that and leave it alone rather than wander to
  // the crossed branch — "turn the crank and the rocker follows" depends on
  // the solve tracking the configuration it was given.
  constexpr double kTheta = 0.3;
  assembly::LoopProblem p;
  p.mates.push_back(
      Revolute(1, 10, glm::dmat4(1.0), 20, glm::dmat4(1.0), kTheta));
  p.mates.push_back(Revolute(2, 20, AtX(40.0), 30, glm::dmat4(1.0), -kTheta));
  p.mates.push_back(Revolute(3, 30, AtX(100.0), 40, AtX(40.0), kTheta));
  p.mates.push_back(Revolute(4, 10, AtX(100.0), 40, glm::dmat4(1.0), kTheta));
  p.tree.push_back({0, 10, 20, false});
  p.tree.push_back({1, 20, 30, false});
  p.tree.push_back({2, 30, 40, false});
  p.cut.push_back(3);
  p.anchor.emplace_back(10, glm::dmat4(1.0));

  const assembly::LoopSolution s = assembly::SolveLoops(p);
  REQUIRE(s.unavailable.empty());
  CHECK(s.converged);
  CHECK(s.dof == 1);
  CHECK(s.conflicting.empty());

  const double t1 = s.solved[0].rotation;
  CHECK_THAT(t1, WithinAbs(kTheta, 1e-4));
  CHECK_THAT(s.solved[1].rotation, WithinAbs(-kTheta, 1e-4));
  CHECK_THAT(s.solved[2].rotation, WithinAbs(kTheta, 1e-4));
  CHECK_THAT(s.solved[3].rotation, WithinAbs(kTheta, 1e-4));

  // The coupler stays horizontal, which is what makes it a parallelogram.
  REQUIRE(s.world.count(30) == 1);
  const glm::dvec3 along = glm::dvec3(s.world.at(30) * glm::dvec4(1, 0, 0, 0));
  CHECK_THAT(along.x, WithinAbs(1.0, 1e-4));
  CHECK_THAT(along.y, WithinAbs(0.0, 1e-4));
}

TEST_CASE("A redundant but consistent mate is named, not failed",
          "[assembly][solve][loops]") {
  // Two parts held by three identical fastened mates: the flange with three
  // bolts. Nothing is free, nothing conflicts, two mates say nothing new.
  assembly::LoopProblem p;
  p.mates.push_back(Fastened(1, 10, glm::dmat4(1.0), 20, glm::dmat4(1.0)));
  p.mates.push_back(Fastened(2, 10, AtX(25.0), 20, AtX(25.0)));
  p.mates.push_back(Fastened(3, 10, AtX(50.0), 20, AtX(50.0)));
  p.tree.push_back({0, 10, 20, false});
  p.cut.push_back(1);
  p.cut.push_back(2);
  p.anchor.emplace_back(10, glm::dmat4(1.0));

  const assembly::LoopSolution s = assembly::SolveLoops(p);
  REQUIRE(s.unavailable.empty());
  CHECK(s.converged);
  CHECK(s.dof == 0);
  CHECK(s.conflicting.empty());
  CHECK(s.redundant.size() == 2);
  CHECK(Lists(s.redundant, 2));
  CHECK(Lists(s.redundant, 3));
}

TEST_CASE("A hinge hanging off a loop keeps the angle it was posed at",
          "[assembly][solve][loops]") {
  // The flange above, with a lid on it: two parts bolted twice (a loop the
  // solver has to close) and a revolute joining a third part to one of them
  // — a bridge, on no cycle, so nothing about the loop depends on its angle.
  //
  // It came out of the grill, where the lid's hinge is nowhere near the two
  // bolts that hold its handle on. Damping is RELATIVE to the diagonal, and
  // an unconstrained column has none, so the solve gave that DOF whatever
  // satisfied 0 = 0: the lid stood 443 degrees open while the loop closed to
  // a ten-thousandth of a millimetre.
  assembly::LoopProblem p;
  p.mates.push_back(Fastened(1, 10, glm::dmat4(1.0), 20, glm::dmat4(1.0)));
  p.mates.push_back(Fastened(2, 10, AtX(25.0), 20, AtX(25.0)));
  p.mates.push_back(Revolute(3, 30, glm::dmat4(1.0), 10, glm::dmat4(1.0), 0.0));
  p.tree.push_back({0, 10, 20, false});
  p.tree.push_back({2, 10, 30, true});
  p.cut.push_back(1);
  p.anchor.emplace_back(10, glm::dmat4(1.0));

  const assembly::LoopSolution s = assembly::SolveLoops(p);
  REQUIRE(s.unavailable.empty());
  CHECK(s.converged);
  CHECK_THAT(s.solved[2].rotation, WithinAbs(0.0, 1e-9));
  // And a pose that is NOT zero is just as much a pose.
  p.mates[2].rotation = 0.75;
  const assembly::LoopSolution posed = assembly::SolveLoops(p);
  REQUIRE(posed.unavailable.empty());
  CHECK(posed.converged);
  CHECK_THAT(posed.solved[2].rotation, WithinAbs(0.75, 1e-9));
}

TEST_CASE("A loop that cannot close reports how far off it is",
          "[assembly][solve][loops]") {
  // Same pair, two fastened mates demanding placements 10 mm apart.
  assembly::LoopProblem p;
  p.mates.push_back(Fastened(1, 10, glm::dmat4(1.0), 20, glm::dmat4(1.0)));
  p.mates.push_back(Fastened(2, 10, AtX(10.0), 20, glm::dmat4(1.0)));
  p.tree.push_back({0, 10, 20, false});
  p.cut.push_back(1);
  p.anchor.emplace_back(10, glm::dmat4(1.0));

  const assembly::LoopSolution s = assembly::SolveLoops(p);
  REQUIRE(s.unavailable.empty());
  CHECK_FALSE(s.converged);
  CHECK_THAT(s.residualMm, WithinAbs(10.0, 1e-6));
  CHECK(s.conflicting.size() == 1);
  CHECK(Lists(s.conflicting, 2));
  // A mate that did not close is a conflict, never a redundancy.
  CHECK(s.redundant.empty());
}

TEST_CASE("A slider loop resolves its own offset", "[assembly][solve][loops]") {
  // Ground -> slider -> block, and a second fastened mate pinning the block
  // 12 mm along. The slider's offset is an UNKNOWN, so the loop closes by
  // solving for it rather than by failing.
  assembly::LoopProblem p;
  assembly::LoopMate slide;
  slide.id = 1;
  slide.type = MateType::Slider;
  slide.aOcc = 10;
  slide.bOcc = 20;
  slide.flipped = false;
  slide.offset = 0.0; // seeded wrong on purpose
  p.mates.push_back(slide);
  p.mates.push_back(
      Fastened(2, 10, glm::translate(glm::dmat4(1.0), glm::dvec3(0, 0, 12.0)),
               20, glm::dmat4(1.0)));
  p.tree.push_back({0, 10, 20, false});
  p.cut.push_back(1);
  p.anchor.emplace_back(10, glm::dmat4(1.0));

  const assembly::LoopSolution s = assembly::SolveLoops(p);
  REQUIRE(s.unavailable.empty());
  CHECK(s.converged);
  CHECK_THAT(s.solved[0].offset, WithinAbs(12.0, 1e-3));
  CHECK(s.dof == 0); // the one DOF was consumed closing the loop
  CHECK(s.conflicting.empty());
}

// ---------------------------------------------------------------------------
// Through the real placement pass.
// ---------------------------------------------------------------------------

TEST_CASE("Solve reports a consistent loop instead of erroring on it",
          "[assembly][solve][loops]") {
  auto box = BuildBox();
  const assembly::PartResolver resolve = [&](uint64_t, uint64_t) {
    return box.get();
  };

  AssemblyDocument asmDoc;
  const uint64_t a = asmDoc.AddOccurrence(MakeOcc(1, {0, 0, 0}, true));
  const uint64_t b = asmDoc.AddOccurrence(MakeOcc(1, {50, 50, 50}));
  asmDoc.AddMate(OriginMate(a, b));
  const uint64_t m2 = asmDoc.AddMate(OriginMate(a, b));
  const uint64_t m3 = asmDoc.AddMate(OriginMate(a, b));

  const assembly::SolveReport r = assembly::Solve(asmDoc, resolve);

  CHECK(r.loopMates == 2);
  CHECK(r.loopsClosed);
  CHECK(r.dof == 0);
  CHECK(r.erroredMates == 0); // the A3 pass called this "over-constrained"
  CHECK(r.redundantMates.size() == 2);
  CHECK(Lists(r.redundantMates, m2));
  CHECK(Lists(r.redundantMates, m3));
  for (const Mate& m : asmDoc.GetMates())
    CHECK(m.error.empty());
}

TEST_CASE("Solve still errors when a loop genuinely conflicts",
          "[assembly][solve][loops]") {
  auto box = BuildBox();
  const assembly::PartResolver resolve = [&](uint64_t, uint64_t) {
    return box.get();
  };

  AssemblyDocument asmDoc;
  const uint64_t a = asmDoc.AddOccurrence(MakeOcc(1, {0, 0, 0}, true));
  const uint64_t b = asmDoc.AddOccurrence(MakeOcc(1, {50, 50, 50}));
  asmDoc.AddMate(OriginMate(a, b, 0.0));
  const uint64_t bad = asmDoc.AddMate(OriginMate(a, b, 7.0));

  const assembly::SolveReport r = assembly::Solve(asmDoc, resolve);

  CHECK(r.loopMates == 1);
  CHECK_FALSE(r.loopsClosed);
  CHECK(r.erroredMates == 1);
  CHECK_THAT(r.residualMm, WithinAbs(7.0, 1e-3));
  const Mate* m = asmDoc.FindMateById(bad);
  REQUIRE(m != nullptr);
  // The number is the point: 7 mm is a modelling error, 0.02 mm is tolerance.
  CHECK(m->error.find("does not close") != std::string::npos);
  CHECK(m->error.find("7") != std::string::npos);
}

TEST_CASE("A loop-free assembly reports nothing from the loop pass",
          "[assembly][solve][loops]") {
  auto box = BuildBox();
  const assembly::PartResolver resolve = [&](uint64_t, uint64_t) {
    return box.get();
  };

  AssemblyDocument asmDoc;
  const uint64_t a = asmDoc.AddOccurrence(MakeOcc(1, {0, 0, 0}, true));
  const uint64_t b = asmDoc.AddOccurrence(MakeOcc(1, {50, 50, 50}));
  asmDoc.AddMate(OriginMate(a, b));

  const assembly::SolveReport r = assembly::Solve(asmDoc, resolve);
  CHECK(r.loopMates == 0);
  CHECK(r.loopsClosed);
  CHECK(r.redundantMates.empty());
  CHECK_THAT(r.residualMm, WithinAbs(0.0, 1e-12));
}

TEST_CASE("Two rails on one slide leave a degree of freedom",
          "[assembly][solve][loops]") {
  // The same pair joined by two sliders along the same axis: a carriage on two
  // parallel rails. The loop closes only when the two offsets agree, which
  // leaves one free DOF (slide them together) — and the cut mate is only
  // PARTLY dependent (five of its six rows are structurally zero), so it must
  // not be reported redundant either.
  const auto rail = [](uint64_t id, double seed) {
    assembly::LoopMate m;
    m.id = id;
    m.type = MateType::Slider;
    m.aOcc = 10;
    m.bOcc = 20;
    m.flipped = false;
    m.offset = seed;
    return m;
  };
  assembly::LoopProblem p;
  p.mates.push_back(rail(1, 0.0));
  p.mates.push_back(rail(2, 10.0)); // disagrees with the first on purpose
  p.tree.push_back({0, 10, 20, false});
  p.cut.push_back(1);
  p.anchor.emplace_back(10, glm::dmat4(1.0));

  const assembly::LoopSolution s = assembly::SolveLoops(p);
  REQUIRE(s.unavailable.empty());
  CHECK(s.converged);
  CHECK(s.dof == 1); // two offsets, one independent equation between them
  CHECK(s.conflicting.empty());
  CHECK(s.redundant.empty());
  // They had to meet somewhere.
  CHECK_THAT(s.solved[0].offset, WithinAbs(s.solved[1].offset, 1e-4));
}

TEST_CASE("A relation from another anchor's mate drives a loop's slide",
          "[assembly][solve][loops]") {
  // A cam turning on one fixed occurrence (10) and a follower slide whose
  // loop is grounded on ANOTHER fixed occurrence (30): the woodcutter's
  // panels, each fixed. The relation sets the slide from the cam's turn; the
  // loop (two rails, one free slide) must close around that value, not move
  // it back to where it was seeded. The relation was dropped when its mates
  // were in two components, and the slide stayed at 0.
  const auto rail = [](uint64_t id, double seed) {
    assembly::LoopMate m;
    m.id = id;
    m.type = MateType::Slider;
    m.aOcc = 30;
    m.bOcc = 40;
    m.flipped = false;
    m.offset = seed;
    return m;
  };
  assembly::LoopProblem p;
  p.mates.push_back(Revolute(1, 10, glm::dmat4(1.0), 20, glm::dmat4(1.0), 0.5));
  p.mates.push_back(rail(2, 0.0));
  p.mates.push_back(rail(3, 0.0));
  p.tree.push_back({0, 10, 20, false});
  p.tree.push_back({1, 30, 40, false});
  p.cut.push_back(2);
  p.anchor.emplace_back(10, glm::dmat4(1.0));
  p.anchor.emplace_back(30, AtX(500.0));
  p.pinned.push_back({0, MateDof::Rotation, 0.5});
  assembly::LoopRelation r;
  r.mateA = 0;
  r.mateB = 1;
  r.dofA = MateDof::Rotation;
  r.dofB = MateDof::Offset;
  r.ratio = 10.0; // mm per radian
  p.relations.push_back(r);

  const assembly::LoopSolution s = assembly::SolveLoops(p);
  REQUIRE(s.unavailable.empty());
  CHECK(s.converged);
  CHECK(s.conflicting.empty());
  CHECK_THAT(static_cast<double>(s.solved[0].rotation), WithinAbs(0.5, 1e-6));
  CHECK_THAT(s.solved[1].offset, WithinAbs(5.0, 1e-4));
  CHECK_THAT(s.solved[2].offset, WithinAbs(5.0, 1e-4));
}

TEST_CASE("Independent loops are solved independently",
          "[assembly][solve][loops]") {
  // Two separate carriages, each on its own pair of rails. They share no
  // occurrence, so they are two components and must not be assembled into one
  // system — a Jacobian spanning both is quadratic in the size of the model
  // for loops that are each four parts wide.
  const auto rail = [](uint64_t id, uint64_t a, uint64_t b, double seed) {
    assembly::LoopMate m;
    m.id = id;
    m.type = MateType::Slider;
    m.aOcc = a;
    m.bOcc = b;
    m.flipped = false;
    m.offset = seed;
    return m;
  };
  assembly::LoopProblem p;
  p.mates.push_back(rail(1, 10, 20, 0.0));
  p.mates.push_back(rail(2, 10, 20, 10.0));
  p.mates.push_back(rail(3, 30, 40, 0.0));
  p.mates.push_back(rail(4, 30, 40, -6.0));
  p.tree.push_back({0, 10, 20, false});
  p.tree.push_back({2, 30, 40, false});
  p.cut.push_back(1);
  p.cut.push_back(3);
  p.anchor.emplace_back(10, glm::dmat4(1.0));
  p.anchor.emplace_back(30, glm::dmat4(1.0));

  const assembly::LoopSolution s = assembly::SolveLoops(p);
  REQUIRE(s.unavailable.empty());
  CHECK(s.converged);
  CHECK(s.conflicting.empty());
  CHECK(s.dof == 2); // one per carriage, summed over the components
  // Each pair met on its own, and neither was dragged toward the other.
  CHECK_THAT(s.solved[0].offset, WithinAbs(s.solved[1].offset, 1e-4));
  CHECK_THAT(s.solved[2].offset, WithinAbs(s.solved[3].offset, 1e-4));
  CHECK(s.world.count(20) == 1);
  CHECK(s.world.count(40) == 1);
}

TEST_CASE("A loop leaves a mate tree elsewhere in the document alone",
          "[assembly][solve][loops]") {
  // Two disjoint groups: one with a loop, one a plain tree. The loop pass
  // only returns placements for components it actually solved, so Solve has
  // to MERGE them over what the walk produced — replacing would silently
  // strand every occurrence in the other group at its stored transform.
  auto box = BuildBox();
  const assembly::PartResolver resolve = [&](uint64_t, uint64_t) {
    return box.get();
  };

  AssemblyDocument asmDoc;
  const uint64_t a = asmDoc.AddOccurrence(MakeOcc(1, {0, 0, 0}, true));
  const uint64_t b = asmDoc.AddOccurrence(MakeOcc(1, {50, 50, 50}));
  const uint64_t c = asmDoc.AddOccurrence(MakeOcc(1, {0, 0, 0}, true));
  const uint64_t d = asmDoc.AddOccurrence(MakeOcc(1, {90, 90, 90}));
  asmDoc.AddMate(OriginMate(a, b)); // the looped group
  asmDoc.AddMate(OriginMate(a, b));
  asmDoc.AddMate(OriginMate(c, d)); // an untouched tree

  const assembly::SolveReport r = assembly::Solve(asmDoc, resolve);
  CHECK(r.loopMates == 1);
  CHECK(r.loopsClosed);
  CHECK(r.erroredMates == 0);

  // Both followers were pulled onto their anchors: the one in the loop AND
  // the one in the tree.
  const Occurrence* ob = asmDoc.FindById(b);
  const Occurrence* od = asmDoc.FindById(d);
  REQUIRE(ob != nullptr);
  REQUIRE(od != nullptr);
  CHECK(glm::length(ob->position) < 1e-3);
  CHECK(glm::length(od->position) < 1e-3);
}

TEST_CASE("A driven DOF is HELD while the loop closes around it",
          "[assembly][solve][loops]") {
  // The defect the single-cylinder engine found
  // (generators/README.md#single-cylinder-and-air-cooled-engines): a closed
  // loop has one more unknown than it has equations, so the least-squares step
  // is free to move ANY of them — including the one the caller just drove.
  // Setting a crank to 90 degrees and reading back 67 is not a tolerance; it is
  // the solver answering a different question.
  //
  // The same four-bar, with J1 driven to a quarter turn.
  const auto build = [](double drive, bool pin) {
    assembly::LoopProblem p;
    p.mates.push_back(
        Revolute(1, 10, glm::dmat4(1.0), 20, glm::dmat4(1.0), drive));
    p.mates.push_back(Revolute(2, 20, AtX(40.0), 30, glm::dmat4(1.0), 0.0));
    p.mates.push_back(Revolute(3, 30, AtX(100.0), 40, AtX(40.0), 0.0));
    p.mates.push_back(Revolute(4, 10, AtX(100.0), 40, glm::dmat4(1.0), 0.0));
    p.tree.push_back({0, 10, 20, false});
    p.tree.push_back({1, 20, 30, false});
    p.tree.push_back({2, 30, 40, false});
    p.cut.push_back(3);
    p.anchor.emplace_back(10, glm::dmat4(1.0));
    if (pin)
      p.pinned.push_back({0, MateDof::Rotation, drive});
    return p;
  };

  const double drive = 3.14159265358979 / 2.0; // 90 degrees
  SECTION("pinned, it stays where it was driven") {
    const assembly::LoopSolution s = assembly::SolveLoops(build(drive, true));
    REQUIRE(s.ran);
    CHECK(s.converged);
    CHECK(s.residualMm < 1e-3);
    CHECK_THAT(static_cast<double>(s.solved[0].rotation),
               WithinAbs(drive, 1e-4));
    // And the linkage really closed AROUND it. Checked branch-independently:
    // a four-bar with equal opposite links has two assembly modes and both
    // are correct, so what is pinned is the closure — the rocker's ground
    // pivot back on the ground pivot — not which mode it landed in.
    REQUIRE(s.world.count(40) == 1);
    const glm::dvec3 pivot = glm::dvec3(s.world.at(40)[3]);
    CHECK_THAT(pivot.x, WithinAbs(100.0, 1e-3));
    CHECK_THAT(pivot.y, WithinAbs(0.0, 1e-3));
  }
  SECTION("a pin does not break a loop that has nothing to pin") {
    assembly::LoopProblem p = build(drive, true);
    p.pinned[0].dof = MateDof::Offset; // a revolute does not slide
    const assembly::LoopSolution s = assembly::SolveLoops(p);
    CHECK(s.ran);
    CHECK(s.converged); // the row is skipped, not a bad column
  }
}

// ---------------------------------------------------------------------------
// Naming the mate that keeps a loop open
// (docs/assemblies/solver.md#naming-the-mate-that-keeps-a-loop-open).
// ---------------------------------------------------------------------------

namespace {

glm::dmat4 Tilted(glm::dvec3 axis, double degrees) {
  return glm::rotate(glm::dmat4(1.0), glm::radians(degrees),
                     glm::normalize(axis));
}

// A crank-rocker that is NOT a parallelogram, so it has no special poses to
// hide in: ground pivots 100 apart, crank 30, coupler 90, rocker 60.
//
//   occ 10 ground (fixed)   20 crank   30 coupler   40 rocker
//   J1 ground-crank, J2 crank-coupler, J3 coupler-rocker: the tree
//   J4 ground-rocker: the cut
//
// `fault` is composed onto one connector frame; index = mate, side = a|b.
assembly::LoopProblem CrankRocker(size_t faultMate = 99, char side = 'a',
                                  const glm::dmat4& fault = glm::dmat4(1.0)) {
  assembly::LoopProblem p;
  p.mates.push_back(Revolute(1, 10, glm::dmat4(1.0), 20, glm::dmat4(1.0), 1.2));
  p.mates.push_back(Revolute(2, 20, AtX(30.0), 30, glm::dmat4(1.0), -0.8));
  p.mates.push_back(Revolute(3, 30, AtX(90.0), 40, AtX(60.0), 1.0));
  p.mates.push_back(Revolute(4, 10, AtX(100.0), 40, glm::dmat4(1.0), 1.0));
  p.tree.push_back({0, 10, 20, false});
  p.tree.push_back({1, 20, 30, false});
  p.tree.push_back({2, 30, 40, false});
  p.cut.push_back(3);
  p.anchor.emplace_back(10, glm::dmat4(1.0));
  // Seed at a closed pose of the CORRECT linkage, as a document that was
  // right until one connector moved would be.
  const assembly::LoopSolution closed = assembly::SolveLoops(p);
  for (size_t i = 0; i < p.mates.size(); i++)
    p.mates[i].rotation = closed.solved[i].rotation;
  if (faultMate < p.mates.size()) {
    glm::dmat4& f = side == 'b' ? p.mates[faultMate].fb : p.mates[faultMate].fa;
    f = f * fault;
  }
  p.diagnose = true;
  return p;
}

} // namespace

TEST_CASE("A tilted tree revolute is named, not the cut mate that fails",
          "[assembly][solve][loops][diagnose]") {
  // J2's crank-side connector tilted 30 degrees about its own Y: the coupler
  // leaves the plane and the loop fails at J4, three joints away. A tilt at
  // J3 or J4 closes it TOO — a loop with two extra unknowns has as many
  // unknowns as equations — but only as a rigid spatial linkage at one
  // pose. Undoing the fault at J2 gives back the four-bar's one DOF.
  const assembly::LoopSolution s =
      assembly::SolveLoops(CrankRocker(1, 'a', Tilted({0, 1, 0}, 30.0)));
  REQUIRE(s.unavailable.empty());
  CHECK_FALSE(s.converged);
  REQUIRE(s.conflicting.size() == 1);
  CHECK(s.conflicting[0] == 4); // the error lands on the cut...
  REQUIRE(s.diagnoses.size() == 1);
  const assembly::LoopDiagnosis& d = s.diagnoses[0];
  REQUIRE(d.suspects.size() == 1);
  CHECK(d.suspects[0].mate == 2); // ...and the diagnosis names the fault
  CHECK(d.suspects[0].connector == 'a');
  CHECK_THAT(glm::degrees(d.suspects[0].tiltRad), WithinAbs(30.0, 0.5));
  CHECK(d.suspects[0].dof == 1);

  // The others that closed did so rigidly — that is what ruled them out.
  int closedRigid = 0;
  for (const assembly::LoopTiltTrial& t : d.trials)
    if (t.closes && t.mate != 2)
      closedRigid += t.dof == 0 ? 1 : 0;
  CHECK(closedRigid >= 2);
}

TEST_CASE("The diagnosis finds a tilt on either connector of any joint",
          "[assembly][solve][loops][diagnose]") {
  SECTION("the cut mate's own connector") {
    const assembly::LoopSolution s =
        assembly::SolveLoops(CrankRocker(3, 'a', Tilted({1, 1, 0}, 30.0)));
    REQUIRE(s.diagnoses.size() == 1);
    REQUIRE(s.diagnoses[0].suspects.size() == 1);
    CHECK(s.diagnoses[0].suspects[0].mate == 4);
    CHECK(s.diagnoses[0].suspects[0].connector == 'a');
  }
  SECTION("a B connector, which a tilt on A cannot express") {
    // The rocker's end of J3. Tilting only A sides named J1 and J2 here —
    // both wrong — because neither can make the axes parallel again.
    const assembly::LoopSolution s =
        assembly::SolveLoops(CrankRocker(2, 'b', Tilted({0, 1, 0}, 20.0)));
    REQUIRE(s.diagnoses.size() == 1);
    REQUIRE(s.diagnoses[0].suspects.size() == 1);
    CHECK(s.diagnoses[0].suspects[0].mate == 3);
    CHECK(s.diagnoses[0].suspects[0].connector == 'b');
    CHECK_THAT(glm::degrees(s.diagnoses[0].suspects[0].tiltRad),
               WithinAbs(20.0, 0.5));
  }
  SECTION("a tilt about the link's own line is a real tie") {
    // Tilting J2's crank connector about the crank's own length is the same
    // as J1's crank connector turned the same way: both lie on that line.
    // Two suspects, and neither is claimed.
    const assembly::LoopSolution s =
        assembly::SolveLoops(CrankRocker(1, 'a', Tilted({1, 0, 0}, 30.0)));
    REQUIRE(s.diagnoses.size() == 1);
    const auto& sus = s.diagnoses[0].suspects;
    REQUIRE(sus.size() == 2);
    CHECK(((sus[0].mate == 1 && sus[1].mate == 2) ||
           (sus[0].mate == 2 && sus[1].mate == 1)));
  }
}

TEST_CASE("A loop that closes runs no diagnosis",
          "[assembly][solve][loops][diagnose]") {
  const assembly::LoopSolution s = assembly::SolveLoops(CrankRocker());
  REQUIRE(s.unavailable.empty());
  CHECK(s.converged);
  CHECK(s.conflicting.empty());
  CHECK(s.diagnoses.empty());
}

TEST_CASE("A rotation mismatch at one point names every joint that absorbs it",
          "[assembly][solve][loops][diagnose]") {
  // Three revolutes all at the origin, the loop's own connector tilted 30
  // degrees. Every joint sits at the same point, so a tilt of either
  // ground-side connector is the same correction: the numbers cannot tell
  // them apart, and the diagnosis says so rather than picking one.
  assembly::LoopProblem p;
  const glm::dmat4 I(1.0);
  p.mates.push_back(Revolute(1, 10, I, 20, I, 0.0));
  p.mates.push_back(Revolute(2, 20, I, 30, I, 0.0));
  p.mates.push_back(Revolute(3, 10, Tilted({1, 0, 0}, 30.0), 30, I, 0.0));
  p.tree.push_back({0, 10, 20, false});
  p.tree.push_back({1, 20, 30, false});
  p.cut.push_back(2);
  p.anchor.emplace_back(10, I);
  p.diagnose = true;

  const assembly::LoopSolution s = assembly::SolveLoops(p);
  REQUIRE(s.diagnoses.size() == 1);
  const auto& sus = s.diagnoses[0].suspects;
  REQUIRE(sus.size() >= 2);
  bool hasFault = false;
  for (const assembly::LoopTiltTrial& t : sus) {
    CHECK_THAT(glm::degrees(t.tiltRad), WithinAbs(30.0, 0.5));
    hasFault |= t.mate == 3;
  }
  CHECK(hasFault);
}

TEST_CASE("A translation fault is not blamed on any axis",
          "[assembly][solve][loops][diagnose]") {
  // J4's pin shifted 5 mm along its own axis: no tilt anywhere puts the
  // rocker's plane back on the ground's, so there is no suspect and the
  // message stays the plain one.
  const assembly::LoopSolution s = assembly::SolveLoops(CrankRocker(
      3, 'b', glm::translate(glm::dmat4(1.0), glm::dvec3(0, 0, 5.0))));
  REQUIRE(s.unavailable.empty());
  CHECK_FALSE(s.converged);
  CHECK_THAT(s.residualMm, WithinAbs(5.0, 1e-3));
  REQUIRE(s.diagnoses.size() == 1);
  CHECK(s.diagnoses[0].suspects.empty());
  for (const assembly::LoopTiltTrial& t : s.diagnoses[0].trials)
    CHECK_FALSE(t.closes);
}

TEST_CASE("Each conflicting mate reports its own residual",
          "[assembly][solve][loops]") {
  // One pair, three fastened mates: the first places it, the other two
  // demand 7 mm and 3 mm. Each is off by its own amount, not the worst.
  assembly::LoopProblem p;
  p.mates.push_back(Fastened(1, 10, glm::dmat4(1.0), 20, glm::dmat4(1.0)));
  p.mates.push_back(Fastened(2, 10, AtX(7.0), 20, glm::dmat4(1.0)));
  p.mates.push_back(Fastened(3, 10, AtX(3.0), 20, glm::dmat4(1.0)));
  p.tree.push_back({0, 10, 20, false});
  p.cut.push_back(1);
  p.cut.push_back(2);
  p.anchor.emplace_back(10, glm::dmat4(1.0));
  p.diagnose = true;

  const assembly::LoopSolution s = assembly::SolveLoops(p);
  REQUIRE(s.conflicting.size() == 2);
  REQUIRE(s.conflictingMm.size() == 2);
  for (size_t k = 0; k < 2; k++)
    CHECK_THAT(s.conflictingMm[k],
               WithinAbs(s.conflicting[k] == 2 ? 7.0 : 3.0, 1e-6));
  CHECK_THAT(s.residualMm, WithinAbs(7.0, 1e-6));
  // No axis-carrying mate, so nothing to tilt and nothing to suspect.
  REQUIRE(s.diagnoses.size() == 1);
  CHECK(s.diagnoses[0].trials.empty());
  CHECK(s.diagnoses[0].suspects.empty());
}

// ---- Through the real placement pass -------------------------------------

namespace {

// A link part: nothing but named Frame features, which is all a mate needs.
std::unique_ptr<Document> Link(const std::vector<glm::dvec3>& origins) {
  auto doc = std::make_unique<Document>();
  for (size_t i = 0; i < origins.size(); i++) {
    auto fr = std::make_unique<FrameFeature>("f" + std::to_string(i),
                                             FrameKind::Explicit);
    for (int c = 0; c < 3; c++)
      fr->origin[c] = origins[i][c];
    doc->AddFeature(std::move(fr));
  }
  doc->Regenerate();
  return doc;
}

FrameFeature& FrameOf(Document& part, size_t index) {
  return *dynamic_cast<FrameFeature*>(part.GetFeature(index));
}

Mate FrameMate(const std::string& name, uint64_t a, uint64_t fa, uint64_t b,
               uint64_t fb) {
  Mate m;
  m.name = name;
  m.type = MateType::Revolute;
  m.a.occurrenceId = a;
  m.a.anchor.frameId = fa;
  m.b.occurrenceId = b;
  m.b.anchor.frameId = fb;
  m.flipped = false;
  return m;
}

} // namespace

TEST_CASE("Solve names the tilted connector in the failing mate's error",
          "[assembly][solve][loops][diagnose]") {
  auto ground = Link({{0, 0, 0}, {100, 0, 0}});
  auto crank = Link({{0, 0, 0}, {30, 0, 0}});
  auto coupler = Link({{0, 0, 0}, {90, 0, 0}});
  auto rocker = Link({{0, 0, 0}, {60, 0, 0}});
  const std::vector<Document*> parts{ground.get(), crank.get(), coupler.get(),
                                     rocker.get()};
  const assembly::PartResolver resolve = [&](uint64_t id,
                                             uint64_t) -> const Document* {
    return id >= 1 && id <= parts.size() ? parts[id - 1] : nullptr;
  };
  const auto frameId = [&](size_t part, size_t i) {
    return parts[part]->GetFeature(i)->GetId();
  };

  AssemblyDocument asmDoc;
  Occurrence o = MakeOcc(1, {0, 0, 0}, true);
  o.name = "ground";
  const uint64_t g = asmDoc.AddOccurrence(o);
  o = MakeOcc(2, {0, 40, 0});
  o.name = "crank";
  const uint64_t c = asmDoc.AddOccurrence(o);
  o = MakeOcc(3, {0, 80, 0});
  o.name = "coupler";
  const uint64_t k = asmDoc.AddOccurrence(o);
  o = MakeOcc(4, {0, 120, 0});
  o.name = "rocker";
  const uint64_t r = asmDoc.AddOccurrence(o);
  asmDoc.AddMate(FrameMate("main bearing", g, frameId(0, 0), c, frameId(1, 0)));
  asmDoc.AddMate(FrameMate("crank pin", c, frameId(1, 1), k, frameId(2, 0)));
  asmDoc.AddMate(FrameMate("rocker pin", k, frameId(2, 1), r, frameId(3, 1)));
  Mate seed = FrameMate("rocker pivot", g, frameId(0, 1), r, frameId(3, 0));
  const uint64_t cut = asmDoc.AddMate(seed);
  // Start the crank up and the rocker back so the solve lands on an open
  // (non-folded) pose.
  asmDoc.GetMates()[0].rotation = 1.2;
  asmDoc.GetMates()[1].rotation = -0.8;
  asmDoc.GetMates()[2].rotation = 1.0;
  asmDoc.GetMates()[3].rotation = 1.0;

  // Built right: it closes, and the diagnosis has nothing to say.
  const assembly::SolveReport ok = assembly::Solve(asmDoc, resolve);
  REQUIRE(ok.loopMates == 1);
  REQUIRE(ok.loopsClosed);
  CHECK(ok.diagnoses.empty());
  for (const Mate& m : asmDoc.GetMates()) {
    CHECK(m.error.empty());
    CHECK(m.residualMm == 0.0);
  }
  // Closed as APPLIED: the occurrences written back put each mate's two
  // frames on one another -- the cut mate's too -- read from the placements
  // everything downstream uses, not from the loop solver's own matrices.
  const auto worldFrame = [&](uint64_t occ, size_t part, size_t i) {
    const Occurrence* o = asmDoc.FindById(occ);
    REQUIRE(o != nullptr);
    return glm::translate(glm::dmat4(1.0), o->position) *
           glm::mat4_cast(o->orientation) * FrameOf(*parts[part], i).Matrix();
  };
  const struct {
    uint64_t oa;
    size_t pa, fa;
    uint64_t ob;
    size_t pb, fb;
  } joints[] = {{g, 0, 0, c, 1, 0},
                {c, 1, 1, k, 2, 0},
                {k, 2, 1, r, 3, 1},
                {g, 0, 1, r, 3, 0}};
  for (const auto& j : joints) {
    const glm::dmat4 a = worldFrame(j.oa, j.pa, j.fa);
    const glm::dmat4 b = worldFrame(j.ob, j.pb, j.fb);
    INFO("joint " << j.oa << "/" << j.fa << " to " << j.ob << "/" << j.fb);
    CHECK(glm::length(glm::dvec3(a[3]) - glm::dvec3(b[3])) < 1e-3);
    CHECK(glm::dot(glm::dvec3(a[2]), glm::dvec3(b[2])) > 0.9999);
  }

  // Now the crank pin's frame is tilted 30 degrees about its Y.
  FrameFeature& pin = FrameOf(*crank, 1);
  const double t = glm::radians(30.0);
  pin.zAxis = glm::dvec3(std::sin(t), 0.0, std::cos(t));
  pin.xAxis = glm::dvec3(std::cos(t), 0.0, -std::sin(t));
  crank->Regenerate();

  const assembly::SolveReport bad = assembly::Solve(asmDoc, resolve);
  CHECK_FALSE(bad.loopsClosed);
  const Mate* m = asmDoc.FindMateById(cut);
  REQUIRE(m != nullptr);
  INFO(m->error);
  // The existing words and number stay...
  CHECK(m->error.find("does not close") != std::string::npos);
  CHECK(m->residualMm > 1.0);
  CHECK_THAT(m->residualMm, WithinAbs(bad.residualMm, 1e-9));
  // ...and the mate that is wrong is named, with the tilt that fixes it.
  CHECK(m->error.find("'crank pin' connector A (crank)") != std::string::npos);
  CHECK(m->error.find("30.0") != std::string::npos);
  REQUIRE(bad.diagnoses.size() == 1);
  REQUIRE(bad.diagnoses[0].suspects.size() == 1);
  CHECK(bad.diagnoses[0].suspects[0].mate == asmDoc.GetMates()[1].id);

  // A motion sample's solve does not diagnose: the plain message only.
  const assembly::SolveReport quiet =
      assembly::Solve(asmDoc, resolve, nullptr, {}, /*diagnose=*/false);
  CHECK(quiet.diagnoses.empty());
  CHECK(m->error.find("does not close") != std::string::npos);
  CHECK(m->error.find("crank pin") == std::string::npos);
  (void)c;
  (void)k;
}

// ---------------------------------------------------------------------------
// Coupled loops: Theo Jansen's leg (docs/assemblies/solver.md#coupled-loops).
// Eight bodies, ten revolutes, three independent loops and one degree of
// freedom -- the walker's leg, which no single four-bar or slider exercises:
// its three "knees" are each a dyad with a mirror branch, and a sweep that
// jumped to one would still close every loop exactly.
// ---------------------------------------------------------------------------

namespace {

// Jansen's "holy numbers", mm (a crank of 15).
struct JansenLengths {
  double a = 38.0, b = 41.5, c = 39.3, d = 40.1, e = 55.8, f = 39.4, g = 36.7,
         h = 65.7, i = 49.0, j = 50.0, k = 61.9, l = 7.8, m = 15.0;
};

// The point at distance r1 from p and r2 from q, on `side` (+1 left of p->q).
glm::dvec2 Dyad(glm::dvec2 p, double r1, glm::dvec2 q, double r2, double side) {
  const glm::dvec2 d = q - p;
  const double L = glm::length(d);
  const double along = (r1 * r1 - r2 * r2 + L * L) / (2.0 * L);
  const double h = std::sqrt(std::max(0.0, r1 * r1 - along * along));
  const glm::dvec2 u = d / L;
  return p + along * u + side * h * glm::dvec2(-u.y, u.x);
}

// Every joint of the leg at crank angle `theta`, by circle intersections on
// the built branch: the leg's own published kinematics, independent of the
// solver. O the crank axis, B the frame pivot, A the crank pin, C and E the
// upper and lower joints, D the upper triangle's outer vertex, F the knee and
// G the foot.
struct JansenPose {
  glm::dvec2 O, A, B, C, D, E, F, G;
};
JansenPose JansenAt(const JansenLengths& L, double theta) {
  JansenPose p;
  p.O = {0.0, 0.0};
  p.B = {-L.a, -L.l};
  p.A = {L.m * std::cos(theta), L.m * std::sin(theta)};
  p.C = Dyad(p.A, L.j, p.B, L.b, -1.0);
  p.E = Dyad(p.A, L.k, p.B, L.c, +1.0);
  p.D = Dyad(p.B, L.d, p.C, L.e, +1.0);
  p.F = Dyad(p.D, L.f, p.E, L.g, -1.0);
  p.G = Dyad(p.E, L.i, p.F, L.h, +1.0);
  return p;
}

double Cross(glm::dvec2 u, glm::dvec2 v) { return u.x * v.y - u.y * v.x; }

// The knees' signed angles: which side of the line through its two other
// joints each dyad's vertex is on. A sweep on the built branch keeps all
// three signs.
std::array<double, 3> Knees(const JansenPose& p) {
  return {Cross(p.A - p.C, p.B - p.C), Cross(p.A - p.E, p.B - p.E),
          Cross(p.D - p.F, p.E - p.F)};
}

glm::dmat4 At2(glm::dvec2 v) {
  return glm::translate(glm::dmat4(1.0), glm::dvec3(v, 0.0));
}

// A point of a body in its local frame, which has its origin at `origin` and
// its x axis along `toward`, both world.
glm::dvec2 LocalOf(glm::dvec2 origin, glm::dvec2 toward, glm::dvec2 point) {
  const glm::dvec2 x = glm::normalize(toward - origin);
  const glm::dvec2 y(-x.y, x.x);
  const glm::dvec2 d = point - origin;
  return {glm::dot(d, x), glm::dot(d, y)};
}

double AngleOf(glm::dvec2 from, glm::dvec2 to) {
  const glm::dvec2 d = to - from;
  return std::atan2(d.y, d.x);
}

//   occ 10 frame (fixed)  20 crank  30 j  40 k  50 triangle BCD  60 c
//       70 f  80 triangle EFG (the foot)
// Each body's frame has its origin at its first joint and x toward its
// second; the triangles' third vertex is placed in it once, at the built
// pose, which is where the leg's geometry lives.
struct JansenLeg {
  assembly::LoopProblem p;
  glm::dvec2 gLocal; // the foot in the EFG body's frame
};

JansenLeg BuildJansenLeg(const JansenLengths& L, double theta0) {
  const JansenPose q = JansenAt(L, theta0);
  JansenLeg leg;
  assembly::LoopProblem& p = leg.p;
  const double phi[] = {0.0,
                        theta0,
                        AngleOf(q.A, q.C),
                        AngleOf(q.A, q.E),
                        AngleOf(q.B, q.C),
                        AngleOf(q.B, q.E),
                        AngleOf(q.D, q.F),
                        AngleOf(q.E, q.F)};
  const auto body = [&](uint64_t occ) { return phi[occ / 10 - 1]; };
  const glm::dvec2 dLocal = LocalOf(q.B, q.C, q.D);
  leg.gLocal = LocalOf(q.E, q.F, q.G);
  // Each joint: the two bodies and where it is in each one's frame.
  struct J {
    uint64_t id, a;
    glm::dvec2 pa;
    uint64_t b;
    glm::dvec2 pb;
  };
  const J joints[] = {
      {1, 10, {0, 0}, 20, {0, 0}},       // O
      {2, 20, {L.m, 0}, 30, {0, 0}},     // A: crank-j
      {3, 20, {L.m, 0}, 40, {0, 0}},     // A: crank-k
      {4, 10, {-L.a, -L.l}, 50, {0, 0}}, // B: frame-BCD
      {5, 10, {-L.a, -L.l}, 60, {0, 0}}, // B: frame-c
      {6, 50, dLocal, 70, {0, 0}},       // D: BCD-f
      {7, 60, {L.c, 0}, 80, {0, 0}},     // E: c-EFG
      {8, 30, {L.j, 0}, 50, {L.b, 0}},   // C: j-BCD (cut)
      {9, 40, {L.k, 0}, 60, {L.c, 0}},   // E: k-c (cut)
      {10, 70, {L.f, 0}, 80, {L.g, 0}},  // F: f-EFG (cut)
  };
  for (const J& jt : joints)
    p.mates.push_back(Revolute(jt.id, jt.a, At2(jt.pa), jt.b, At2(jt.pb),
                               body(jt.b) - body(jt.a)));
  p.tree = {{0, 10, 20, false}, {1, 20, 30, false}, {2, 20, 40, false},
            {3, 10, 50, false}, {4, 10, 60, false}, {5, 50, 70, false},
            {6, 60, 80, false}};
  p.cut = {7, 8, 9};
  p.anchor.emplace_back(10, glm::dmat4(1.0));
  p.pinned.push_back({0, MateDof::Rotation, theta0});
  return leg;
}

glm::dvec2 WorldOf(const assembly::LoopSolution& s, uint64_t occ,
                   glm::dvec2 local) {
  return glm::dvec2(s.world.at(occ) * glm::dvec4(local, 0.0, 1.0));
}

} // namespace

TEST_CASE("A Jansen leg has one degree of freedom and walks its own curve",
          "[assembly][solve][loops][jansen]") {
  const JansenLengths L;
  constexpr double kDeg = 3.14159265358979323846 / 180.0;
  JansenLeg leg = BuildJansenLeg(L, 0.0);
  const std::array<double, 3> built = Knees(JansenAt(L, 0.0));

  // Seeded exactly closed: the solver confirms it, and the rank says one
  // degree of freedom -- eight bodies, ten revolutes, three loops.
  assembly::LoopProblem free = leg.p;
  free.pinned.clear();
  assembly::LoopSolution s = assembly::SolveLoops(free);
  REQUIRE(s.unavailable.empty());
  REQUIRE(s.converged);
  CHECK(s.dof == 1);
  CHECK(s.conflicting.empty());
  CHECK(s.redundant.empty());
  // Driven, the crank takes that one: nothing is left free.
  s = assembly::SolveLoops(leg.p);
  REQUIRE(s.converged);
  CHECK(s.dof == 0);

  // A full turn of the crank at 2 degrees a step, each solve seeded from the
  // last (as a motion study's is): it must close at every step, stay on the
  // built branch -- every knee keeps its sign -- and put the foot where the
  // leg's own kinematics do.
  double worstFoot = 0.0;
  double lowest = 1e9, highest = -1e9, minX = 1e9, maxX = -1e9;
  for (int deg = 2; deg <= 360; deg += 2) {
    const double theta = deg * kDeg;
    leg.p.pinned[0].value = theta;
    leg.p.mates[0].rotation = theta;
    s = assembly::SolveLoops(leg.p);
    INFO("crank at " << deg << " deg");
    REQUIRE(s.converged);
    CHECK(s.residualMm < 1e-3); // the solver's closing tolerance
    for (size_t i = 0; i < leg.p.mates.size(); i++)
      leg.p.mates[i].rotation = s.solved[i].rotation;

    JansenPose solved;
    solved.A = WorldOf(s, 20, {L.m, 0});
    solved.B = {-L.a, -L.l};
    solved.C = WorldOf(s, 30, {L.j, 0});
    solved.E = WorldOf(s, 40, {L.k, 0});
    solved.D = WorldOf(s, 70, {0, 0});
    solved.F = WorldOf(s, 70, {L.f, 0});
    solved.G = WorldOf(s, 80, leg.gLocal);
    const std::array<double, 3> knees = Knees(solved);
    for (int k = 0; k < 3; k++) {
      INFO("knee " << k);
      CHECK(knees[k] * built[k] > 0.0);
    }
    const JansenPose ref = JansenAt(L, theta);
    worstFoot = std::max(worstFoot, glm::length(solved.G - ref.G));
    lowest = std::min(lowest, solved.G.y);
    highest = std::max(highest, solved.G.y);
    minX = std::min(minX, solved.G.x);
    maxX = std::max(maxX, solved.G.x);
  }
  // The foot is on Jansen's curve at every step, to the solver's tolerance.
  CHECK(worstFoot < 1e-3);
  // ...and the curve is the one he published for these numbers: a stride
  // sweeping 67.9 mm under a 15 mm crank, lifting 22.5 mm, its lowest
  // point 91.8 below the crank axis.
  CHECK_THAT(lowest, WithinAbs(-91.83, 0.02));
  CHECK_THAT(highest - lowest, WithinAbs(22.46, 0.02));
  CHECK_THAT(maxX - minX, WithinAbs(67.90, 0.02));
}

// ---------------------------------------------------------------------------
// Mate limits in a loop (docs/assemblies/README.md#mate-limits): the bounded
// step, the limit that holds a loop named on its mate, and its cost.
// ---------------------------------------------------------------------------

namespace {

// The parallelogram four-bar of the first tests, J1 pinned at `drive`.
assembly::LoopProblem FourBar(double seed, double drive) {
  assembly::LoopProblem p;
  p.mates.push_back(
      Revolute(1, 10, glm::dmat4(1.0), 20, glm::dmat4(1.0), seed));
  p.mates.push_back(Revolute(2, 20, AtX(40.0), 30, glm::dmat4(1.0), -seed));
  p.mates.push_back(Revolute(3, 30, AtX(100.0), 40, AtX(40.0), seed));
  p.mates.push_back(Revolute(4, 10, AtX(100.0), 40, glm::dmat4(1.0), seed));
  p.tree.push_back({0, 10, 20, false});
  p.tree.push_back({1, 20, 30, false});
  p.tree.push_back({2, 30, 40, false});
  p.cut.push_back(3);
  p.anchor.emplace_back(10, glm::dmat4(1.0));
  p.pinned.push_back({0, MateDof::Rotation, drive});
  return p;
}

const assembly::LoopLimit* LimitOn(const assembly::LoopSolution& s,
                                   uint64_t mate) {
  for (const assembly::LoopLimit& l : s.limits)
    if (l.mate == mate)
      return &l;
  return nullptr;
}

} // namespace

TEST_CASE("A four-bar driven until a follower's limit binds stops there and "
          "names it",
          "[assembly][solve][loops][limits]") {
  // The rocker (J4) may turn to 0.5 rad. The crank is driven to 0.3 (the
  // parallelogram puts the rocker at 0.3: inside) and then to 0.8 (it would
  // be 0.8: past).
  assembly::LoopProblem p = FourBar(0.3, 0.3);
  p.mates[3].rotationRange = MateRange{-0.5, 0.5};
  const assembly::LoopSolution inside = assembly::SolveLoops(p);
  REQUIRE(inside.unavailable.empty());
  CHECK(inside.converged);
  CHECK(inside.limits.empty());

  p.pinned[0].value = 0.8;
  p.mates[0].rotation = 0.8;
  const assembly::LoopSolution held = assembly::SolveLoops(p);
  CHECK_FALSE(held.converged);
  const assembly::LoopLimit* l = LimitOn(held, 4);
  REQUIRE(l != nullptr);
  CHECK(l->value == RangedValue::Rotation);
  CHECK(l->upper);
  CHECK(l->bound == 0.5);
  // AT the limit, not past it and not short of it.
  CHECK(held.solved[3].rotation == 0.5);
  // The crank was driven, so it is where it was driven to; the loop is
  // what cannot close.
  CHECK(held.conflicting.size() == 1);
}

TEST_CASE("A loop whose branch a limit makes unreachable stays on it and "
          "says so",
          "[assembly][solve][loops][limits]") {
  // The rocker may turn from -1.4 to 0.5 rad. Driven to 0.6 the
  // parallelogram branch needs the rocker at 0.6 -- past its limit -- while
  // the crossed branch puts it at -1.25, inside. The solve does not jump
  // there: it stays on the branch it was seeded on, held at the limit.
  assembly::LoopProblem p = FourBar(0.3, 0.6);
  p.mates[0].rotation = 0.6;
  p.mates[3].rotationRange = MateRange{-1.4, 0.5};
  const assembly::LoopSolution s = assembly::SolveLoops(p);
  CHECK_FALSE(s.converged);
  const assembly::LoopLimit* l = LimitOn(s, 4);
  REQUIRE(l != nullptr);
  CHECK(l->upper);
  CHECK(s.solved[3].rotation == 0.5);
  // Still the parallelogram's side: the coupler turned back by about as
  // much as the crank turned forward, not the crossed branch's -1.25.
  CHECK(s.solved[1].rotation < 0.0);
  CHECK(s.solved[1].rotation > -0.8);
}

TEST_CASE("A ball's cone holds a loop at its tilt",
          "[assembly][solve][loops][limits]") {
  // A part on a ball at the origin, and a fastened cut that wants it tilted
  // 30 degrees about X. A 40-degree cone lets it; a 20-degree one holds it
  // at 20 and says so.
  const auto build = [](double coneDeg) {
    assembly::LoopProblem p;
    assembly::LoopMate ball;
    ball.id = 1;
    ball.type = MateType::Ball;
    ball.aOcc = 10;
    ball.bOcc = 20;
    ball.flipped = false;
    ball.coneRad = ExprAngle::FromDegrees(coneDeg);
    p.mates.push_back(ball);
    p.mates.push_back(Fastened(
        2, 10,
        glm::rotate(glm::dmat4(1.0), glm::radians(30.0), glm::dvec3(1, 0, 0)) *
            AtX(50.0),
        20, AtX(50.0)));
    p.tree.push_back({0, 10, 20, false});
    p.cut.push_back(1);
    p.anchor.emplace_back(10, glm::dmat4(1.0));
    return p;
  };
  const auto tilt = [](const assembly::LoopMate& m) {
    const glm::dvec3 z = glm::normalize(m.ballRotation) * glm::dvec3(0, 0, 1);
    return glm::degrees(std::acos(std::clamp(z.z, -1.0, 1.0)));
  };
  const assembly::LoopSolution wide = assembly::SolveLoops(build(40.0));
  CHECK(wide.converged);
  CHECK(wide.limits.empty());
  CHECK_THAT(tilt(wide.solved[0]), WithinAbs(30.0, 1e-3));

  const assembly::LoopSolution narrow = assembly::SolveLoops(build(20.0));
  CHECK_FALSE(narrow.converged);
  const assembly::LoopLimit* l = LimitOn(narrow, 1);
  REQUIRE(l != nullptr);
  CHECK(l->value == RangedValue::Cone);
  CHECK_THAT(tilt(narrow.solved[0]), WithinAbs(20.0, 1e-6));
}

TEST_CASE("A ball a loop already closes is solved to exactly what it was",
          "[assembly][solve][loops]") {
  // A converged loop takes no step, and a ball must come back bit for bit:
  // the solve writes its mates back, and a quaternion normalized again
  // moved its last digit on every solve, so each re-solve of a suspension
  // (two ball joints in loops) changed the assembly's input key and turned
  // every requirement over it stale with nothing changed
  // (docs/requirements/README.md#input-hashes-read-the-design).
  const glm::dquat at(0.9445758498150831, 8.326672684688677e-17,
                      1.6653345369377353e-16, 0.3282932590628597);
  assembly::LoopProblem p;
  assembly::LoopMate ball;
  ball.id = 1;
  ball.type = MateType::Ball;
  ball.aOcc = 10;
  ball.bOcc = 20;
  ball.flipped = false;
  ball.ballRotation = at;
  p.mates.push_back(ball);
  p.mates.push_back(
      Fastened(2, 10, glm::mat4_cast(at) * AtX(50.0), 20, AtX(50.0)));
  p.tree.push_back({0, 10, 20, false});
  p.cut.push_back(1);
  p.anchor.emplace_back(10, glm::dmat4(1.0));
  for (int i = 0; i < 3; i++) {
    const assembly::LoopSolution s = assembly::SolveLoops(p);
    REQUIRE(s.converged);
    const glm::dquat got = s.solved[0].ballRotation;
    CHECK(got.w == at.w);
    CHECK(got.x == at.x);
    CHECK(got.y == at.y);
    CHECK(got.z == at.z);
    p.mates[0].ballRotation = got;
  }
}

TEST_CASE("Solve names the limit that holds a loop on its mate, and a motion "
          "study stops at it",
          "[assembly][solve][loops][limits][motion]") {
  // The crank-rocker of the diagnosis test, as a document: crank 30,
  // coupler 90, rocker 60, ground pivots 100 apart.
  auto ground = Link({{0, 0, 0}, {100, 0, 0}});
  auto crank = Link({{0, 0, 0}, {30, 0, 0}});
  auto coupler = Link({{0, 0, 0}, {90, 0, 0}});
  auto rocker = Link({{0, 0, 0}, {60, 0, 0}});
  const std::vector<Document*> parts{ground.get(), crank.get(), coupler.get(),
                                     rocker.get()};
  const assembly::PartResolver resolve = [&](uint64_t id,
                                             uint64_t) -> const Document* {
    return id >= 1 && id <= parts.size() ? parts[id - 1] : nullptr;
  };
  const auto frameId = [&](size_t part, size_t i) {
    return parts[part]->GetFeature(i)->GetId();
  };
  AssemblyDocument asmDoc;
  const uint64_t g = asmDoc.AddOccurrence(MakeOcc(1, {0, 0, 0}, true));
  const uint64_t c = asmDoc.AddOccurrence(MakeOcc(2, {0, 40, 0}));
  const uint64_t k = asmDoc.AddOccurrence(MakeOcc(3, {0, 80, 0}));
  const uint64_t r = asmDoc.AddOccurrence(MakeOcc(4, {0, 120, 0}));
  const uint64_t drive = asmDoc.AddMate(
      FrameMate("main bearing", g, frameId(0, 0), c, frameId(1, 0)));
  asmDoc.AddMate(FrameMate("crank pin", c, frameId(1, 1), k, frameId(2, 0)));
  asmDoc.AddMate(FrameMate("rocker pin", k, frameId(2, 1), r, frameId(3, 1)));
  const uint64_t pivot = asmDoc.AddMate(
      FrameMate("rocker pivot", g, frameId(0, 1), r, frameId(3, 0)));
  asmDoc.GetMates()[0].rotation = 1.2;
  asmDoc.GetMates()[1].rotation = -0.8;
  asmDoc.GetMates()[2].rotation = 1.0;
  asmDoc.GetMates()[3].rotation = 1.0;
  const assembly::SolveReport free = assembly::Solve(asmDoc, resolve);
  REQUIRE(free.loopsClosed);
  // Read where the rocker swings over a turn of the crank, then limit it to
  // the middle of that swing so a full turn must reach the limit.
  MotionStudy turn;
  turn.name = "turn";
  turn.driverMate = drive;
  turn.from = 1.2;
  turn.to = 1.2 + 2.0 * 3.14159265358979;
  turn.samples = 73;
  turn.checkClash = false;
  const motion::Result swing = motion::Run(asmDoc, resolve, nullptr, turn);
  REQUIRE(swing.error.empty());
  REQUIRE(swing.clean);
  double lo = 1e9, hi = -1e9;
  for (const motion::Sample& s : swing.samples)
    for (const motion::Sample::MateValue& v : s.mates)
      if (v.mate == pivot) {
        lo = std::min(lo, v.rotation);
        hi = std::max(hi, v.rotation);
      }
  REQUIRE(hi - lo > 0.2);
  const double stop = 0.5 * (lo + hi);
  Mate* pm = asmDoc.FindMateById(pivot);
  const double at = pm->rotation;
  pm->rotationRange =
      at <= stop ? MateRange{lo - 1.0, stop} : MateRange{stop, hi + 1.0};

  const motion::Result held = motion::Run(asmDoc, resolve, nullptr, turn);
  REQUIRE(held.error.empty());
  REQUIRE(held.stoppedBy);
  CHECK(held.stoppedBy->mate == pivot);
  CHECK(held.stoppedBy->name == "rocker pivot");
  CHECK_THAT(held.stoppedBy->bound, WithinAbs(stop, 1e-12));
  CHECK(held.samples.size() < swing.samples.size());
  CHECK_FALSE(held.samples.back().solved);
  CHECK_THAT(held.stoppedBy->atValue,
             WithinAbs(held.samples.back().value, 1e-12));

  // The document solved at the sample the run stopped at carries it on the
  // mate whose limit it is.
  asmDoc.FindMateById(drive)->rotation = held.stoppedBy->atValue;
  const assembly::SolveReport rep =
      assembly::Solve(asmDoc, resolve, nullptr, {drive, MateDof::Rotation});
  CHECK_FALSE(rep.loopsClosed);
  bool named = false;
  for (const assembly::SolveReport::Limit& l : rep.limits)
    named = named || (l.mate == pivot && l.loop);
  CHECK(named);
  INFO(asmDoc.FindMateById(pivot)->error);
  CHECK(asmDoc.FindMateById(pivot)->error.find("held at its rotation") !=
        std::string::npos);
  (void)k;
}

// ---- What limits cost -------------------------------------------------------
//
// Limits must not slow a solve they do not touch, and a loop RESTING on
// its limits must still close without creeping. Three loops that load the
// solver -- a 192-bolt flange with a lid on a hinge, a closed chain of 64
// links and one of 199 -- solved free, with wide limits that never bind, and
// with every fourth joint held at a limit the solve presses against. CPU
// time, a ratio within one run (docs/ui/testing.md#tests-that-time-things);
// LOBOLE_LIMIT_TIMINGS=1 prints the numbers docs/assemblies/solver.md
// quotes.

namespace {

// A regular closed polygon of `n` revolute links, `len` mm each: link i is
// occurrence 100+i, the ground (link 0) fixed; joint i joins link i's far
// end to link i+1 (the last joins back to the ground, the cut). Seeded off
// closure by a smooth wobble, so the solve has work to do.
assembly::LoopProblem Chain(int n, double len = 10.0) {
  assembly::LoopProblem p;
  const double turn = 2.0 * 3.14159265358979 / n;
  for (int i = 0; i < n; i++) {
    const uint64_t a = 100 + static_cast<uint64_t>(i);
    const uint64_t b = i + 1 < n ? a + 1 : 100;
    p.mates.push_back(Revolute(static_cast<uint64_t>(i + 1), a, AtX(len), b,
                               glm::dmat4(1.0),
                               turn + 0.02 * std::sin(0.7 * i)));
    if (i + 1 < n)
      p.tree.push_back({static_cast<size_t>(i), a, b, false});
  }
  p.cut.push_back(static_cast<size_t>(n - 1));
  p.anchor.emplace_back(100, glm::dmat4(1.0));
  return p;
}

// 192 bolts on a 200 mm circle between a fixed flange and a cover, and a
// lid on a hinge off the cover.
assembly::LoopProblem BoltPattern() {
  assembly::LoopProblem p;
  for (int i = 0; i < 192; i++) {
    const double t = 2.0 * 3.14159265358979 * i / 192;
    const glm::dmat4 at = glm::translate(
        glm::dmat4(1.0), glm::dvec3(100 * std::cos(t), 100 * std::sin(t), 0));
    p.mates.push_back(Fastened(static_cast<uint64_t>(i + 1), 10, at, 20, at));
    if (i == 0)
      p.tree.push_back({0, 10, 20, false});
    else
      p.cut.push_back(static_cast<size_t>(i));
  }
  p.mates.push_back(Revolute(500, 20, AtX(120.0), 30, glm::dmat4(1.0), 0.4));
  p.tree.push_back({192, 20, 30, false});
  p.anchor.emplace_back(10, glm::dmat4(1.0));
  return p;
}

double CpuSecondsOf(const assembly::LoopProblem& p, int reps,
                    assembly::LoopSolution* out) {
  const std::clock_t t0 = std::clock();
  for (int i = 0; i < reps; i++)
    *out = assembly::SolveLoops(p);
  return double(std::clock() - t0) / CLOCKS_PER_SEC / reps;
}

// Wide limits that never bind: every revolute free to turn a whole turn
// either side of where it is.
void WideLimits(assembly::LoopProblem& p) {
  for (assembly::LoopMate& m : p.mates)
    if (m.type == MateType::Revolute)
      m.rotationRange = MateRange{m.rotation - 6.3, m.rotation + 6.3};
}

// Every fourth revolute held where it is seeded, against the way the free
// solve moved it: the loop rests on those limits and closes by the rest.
// Returns how many are held.
int RestingLimits(assembly::LoopProblem& p,
                  const assembly::LoopSolution& free) {
  int held = 0;
  for (size_t i = 0; i < p.mates.size(); i += 4) {
    assembly::LoopMate& m = p.mates[i];
    if (m.type != MateType::Revolute)
      continue;
    const double moved = free.solved[i].rotation - m.rotation;
    if (std::abs(moved) < 1e-9)
      continue;
    m.rotationRange = moved > 0 ? MateRange{m.rotation - 1.0, m.rotation}
                                : MateRange{m.rotation, m.rotation + 1.0};
    held++;
  }
  return held;
}

} // namespace

TEST_CASE("Limits that do not bind cost a loop nothing; resting on them it "
          "still closes",
          "[assembly][solve][loops][limits]") {
  const bool print = std::getenv("LOBOLE_LIMIT_TIMINGS") != nullptr;
  struct Case {
    const char* name;
    assembly::LoopProblem p;
    int reps;
  };
  Case cases[] = {{"192-bolt pattern", BoltPattern(), 20},
                  {"64-link chain", Chain(64), 10},
                  {"199-link chain", Chain(199), 2}};
  for (Case& c : cases) {
    INFO(c.name);
    assembly::LoopSolution free, wide, resting;
    // Warm once: the first solve pays for allocations the rest reuse.
    (void)assembly::SolveLoops(c.p);
    (void)CpuSecondsOf(c.p, 1, &free);
    REQUIRE(free.converged);
    assembly::LoopProblem w = c.p;
    WideLimits(w);
    assembly::LoopProblem r = c.p;
    const int held = RestingLimits(r, free);
    // The arms side by side, five times, each judged by the round that came
    // out best. CPU time depends on the core (an E-core spends ~3 times a
    // P-core's seconds) and on a loaded machine the scheduler moves the
    // thread between them: timed one arm after the other, a move between
    // the arms failed the ratio. Adjacent runs share a core far more often,
    // and a real cost in the limit path still raises every round.
    double tFree = 0, tWide = 0, tRest = 0;
    double wideExcess = 1e9, restExcess = 1e9; // over the allowance, s
    for (int round = 0; round < 5; round++) {
      const double f = CpuSecondsOf(c.p, c.reps, &free);
      const double wd = CpuSecondsOf(w, c.reps, &wide);
      const double rs = CpuSecondsOf(r, c.reps, &resting);
      if (wd - 1.5 * f < wideExcess) {
        wideExcess = wd - 1.5 * f;
        tFree = f;
        tWide = wd;
      }
      if (rs - 4.0 * f < restExcess) {
        restExcess = rs - 4.0 * f;
        tRest = rs;
      }
    }
    CHECK(wide.converged);
    CHECK(wide.limits.empty());
    CHECK(wide.iterations == free.iterations);
    if (print)
      std::printf("limits cost: %-18s %3d dof  free %8.2f ms (%d it)  "
                  "wide %8.2f ms (%d it)  resting on %d limits %8.2f ms "
                  "(%d it, %s)\n",
                  c.name, free.dof + 0, tFree * 1e3, free.iterations,
                  tWide * 1e3, wide.iterations, held, tRest * 1e3,
                  resting.iterations, resting.converged ? "closed" : "OPEN");
    // A cost check, as a ratio within one run: wide limits are a box the
    // step never meets, so the solve is the free one.
    CHECK_COST(wideExcess <= 2e-3);
    if (held > 0) {
      // Resting on its limits the loop still closes -- the other joints
      // take the motion -- and every held joint is AT its limit, not crept
      // off it.
      CHECK(resting.converged);
      CHECK(resting.iterations <= 3 * std::max(free.iterations, 5));
      for (size_t i = 0; i < r.mates.size(); i++)
        if (r.mates[i].rotationRange) {
          const MateRange& g = *r.mates[i].rotationRange;
          CHECK(resting.solved[i].rotation >= g.min);
          CHECK(resting.solved[i].rotation <= g.max);
        }
      CHECK_COST(restExcess <= 5e-3);
    }
  }
}

TEST_CASE("A four-bar of mirrored parts closes through their mates, as the "
          "mirror image",
          "[assembly][solve][loops][mirror]") {
  // Links whose pins are off their own X axis, so nothing about them is
  // symmetric under the part's reflection: the mirrored four-bar's frames
  // are the mirror image, made proper (hand::MirroredFrame), and the loop
  // solver composes only those
  // (docs/assemblies/README.md#mirrored-occurrences).
  auto ground = Link({{0, 0, 0}, {100, 12, 0}});
  auto crank = Link({{0, 0, 0}, {24, 18, 0}});
  auto coupler = Link({{0, 0, 0}, {86, -20, 0}});
  auto rocker = Link({{0, 0, 0}, {50, 30, 0}});
  const std::vector<Document*> parts{ground.get(), crank.get(), coupler.get(),
                                     rocker.get()};
  const assembly::PartResolver resolve = [&](uint64_t id,
                                             uint64_t) -> const Document* {
    return id >= 1 && id <= parts.size() ? parts[id - 1] : nullptr;
  };
  const auto frameId = [&](size_t part, size_t i) {
    return parts[part]->GetFeature(i)->GetId();
  };
  struct Built {
    AssemblyDocument doc;
    uint64_t occ[4] = {};
  };
  const auto build = [&](bool mirror) {
    Built b;
    for (uint64_t i = 0; i < 4; i++) {
      Occurrence o = MakeOcc(i + 1, {0, 40.0 * i, 0}, i == 0);
      o.mirror = mirror;
      b.occ[i] = b.doc.AddOccurrence(o);
    }
    b.doc.AddMate(
        FrameMate("main", b.occ[0], frameId(0, 0), b.occ[1], frameId(1, 0)));
    b.doc.AddMate(FrameMate("crank pin", b.occ[1], frameId(1, 1), b.occ[2],
                            frameId(2, 0)));
    b.doc.AddMate(FrameMate("rocker pin", b.occ[2], frameId(2, 1), b.occ[3],
                            frameId(3, 1)));
    b.doc.AddMate(FrameMate("rocker pivot", b.occ[0], frameId(0, 1), b.occ[3],
                            frameId(3, 0)));
    // The opposite hand turns the opposite way: every seed negated.
    const double sense = mirror ? -1.0 : 1.0;
    const double seeds[] = {1.1, -0.7, 0.9, 1.0};
    for (size_t i = 0; i < 4; i++)
      b.doc.GetMates()[i].rotation = sense * seeds[i];
    return b;
  };
  Built left = build(false), right = build(true);
  const assembly::SolveReport rl = assembly::Solve(left.doc, resolve);
  const assembly::SolveReport rr = assembly::Solve(right.doc, resolve);
  REQUIRE(rl.loopMates == 1);
  REQUIRE(rr.loopMates == 1);
  REQUIRE(rl.loopsClosed);
  CHECK(rr.loopsClosed);
  CHECK(rr.erroredMates == 0);
  CHECK(rr.dof == rl.dof);

  // Every pin of the mirrored four-bar stands at the mirror image of the
  // left's, read from the placements written back.
  const auto pin = [&](const Built& b, size_t part, size_t i) {
    const Occurrence* o = b.doc.FindById(b.occ[part]);
    const glm::dmat4 f = FrameOf(*parts[part], i).Matrix();
    return glm::dvec3(o->Rigid() * (o->mirror ? hand::MirroredFrame(f) : f) *
                      glm::dvec4(0, 0, 0, 1));
  };
  for (size_t part = 0; part < 4; part++)
    for (size_t i = 0; i < 2; i++) {
      const glm::dvec3 l = pin(left, part, i), r = pin(right, part, i);
      INFO("link " << part << " pin " << i);
      CHECK(glm::length(r - glm::dvec3(l.x, -l.y, l.z)) < 1e-3);
    }
}

// ---------------------------------------------------------------------------
// The same inputs give the same pose
// (docs/assemblies/solver.md#the-same-inputs-give-the-same-pose).
// ---------------------------------------------------------------------------

namespace {

assembly::LoopMate BallMate(uint64_t id, uint64_t a, const glm::dmat4& fa,
                            uint64_t b, const glm::dmat4& fb) {
  assembly::LoopMate m;
  m.id = id;
  m.type = MateType::Ball;
  m.aOcc = a;
  m.bOcc = b;
  m.fa = fa;
  m.fb = fb;
  m.flipped = false;
  return m;
}

// A steering linkage in miniature: a rack sliding along X, a tie rod on a
// ball at each end, an upright turning about a tilted kingpin. Every joint
// it needs and one it does not: the tie rod is free to spin about the line
// through its two balls, which no input sets.
//
//   occ 10 ground (fixed)   20 rack   30 tie rod   40 upright
assembly::LoopProblem Steering(double rack) {
  const glm::dmat4 slide =
      glm::rotate(glm::dmat4(1.0), glm::radians(90.0), glm::dvec3(0, 1, 0));
  const glm::dmat4 kingpin =
      glm::translate(glm::dmat4(1.0), glm::dvec3(260.0, 330.0, 40.0)) *
      glm::rotate(glm::dmat4(1.0), glm::radians(10.0), glm::dvec3(1, 0, 0));
  const glm::dvec3 arm(-40.0, -60.0, -40.0); // the steering arm, on the upright
  const glm::dvec3 inner(200.0, 0.0, 0.0);   // the rack end, on the rack
  const glm::dvec3 outer = glm::dvec3(kingpin * glm::dvec4(arm, 1.0));
  const auto at = [](const glm::dvec3& v) {
    return glm::translate(glm::dmat4(1.0), v);
  };
  assembly::LoopProblem p;
  assembly::LoopMate rackMate;
  rackMate.id = 1;
  rackMate.type = MateType::Slider;
  rackMate.aOcc = 10;
  rackMate.bOcc = 20;
  rackMate.fa = slide;
  rackMate.fb = slide;
  rackMate.flipped = false;
  rackMate.offset = 0.0;
  p.mates.push_back(rackMate);
  p.mates.push_back(BallMate(2, 20, at(inner), 30, glm::dmat4(1.0)));
  p.mates.push_back(BallMate(3, 30, at(outer - inner), 40, at(arm)));
  p.mates.push_back(Revolute(4, 10, kingpin, 40, glm::dmat4(1.0), 0.0));
  p.tree.push_back({0, 10, 20, false});
  p.tree.push_back({1, 20, 30, false});
  p.tree.push_back({3, 10, 40, false});
  p.cut.push_back(2);
  p.anchor.emplace_back(10, glm::dmat4(1.0));
  p.pinned.push_back({0, MateDof::Offset, rack});
  return p;
}

// The largest difference between two solutions' placements, mm (a rotation
// read as its columns' change, so at 1 mm from the origin).
double Apart(const assembly::LoopSolution& a, const assembly::LoopSolution& b) {
  double worst = 0.0;
  for (const auto& [id, m] : a.world) {
    const auto it = b.world.find(id);
    if (it == b.world.end())
      return 1e30;
    for (int c = 0; c < 4; c++)
      for (int r = 0; r < 3; r++)
        worst = std::max(worst, std::abs(m[c][r] - it->second[c][r]));
  }
  return worst;
}

} // namespace

TEST_CASE("A rack set back to a value puts its linkage back where that value "
          "put it",
          "[assembly][solve][loops]") {
  // Set the rack to 5, -5 and 5 mm again, each solve seeded from the one
  // before as a document's is: the third must stand where the first did.
  // Seeded from the last pose and stopped at its tolerance, the tie rod's
  // spin came back wherever each step happened to leave it.
  assembly::LoopProblem p = Steering(0.0);
  std::vector<assembly::LoopSolution> at;
  for (double rack : {5.0, -5.0, 5.0, -5.0}) {
    p.pinned[0].value = rack;
    const assembly::LoopSolution s = assembly::SolveLoops(p);
    REQUIRE(s.converged);
    CHECK(s.dof == 1); // the tie rod's spin
    p.mates = s.solved;
    at.push_back(s);
  }
  INFO("5 then 5 again apart by " << Apart(at[0], at[2]) << " mm; -5 by "
                                  << Apart(at[1], at[3]));
  CHECK(Apart(at[0], at[2]) < 1e-9);
  CHECK(Apart(at[1], at[3]) < 1e-9);
}

TEST_CASE("A tie rod keeps the spin it was seeded at",
          "[assembly][solve][loops]") {
  // Nothing holds a part between two balls from turning about the line
  // through them, so only where it was placed says where it stands about
  // that line, and the solve keeps that. Seeded turned 0.4 rad about the
  // line -- the loop still closed, every mate satisfied -- and the rack then
  // moved, it stands 0.4 rad about the line it ends on from one seeded
  // straight, and every other part where that one's does.
  const assembly::LoopProblem straight = Steering(3.0);
  assembly::LoopProblem turned = straight;
  // Turn the tie rod (occ 30) about its own line, which runs from its
  // origin (the inner ball) to the outer ball: both balls change, the
  // inner on its B side, the outer on its A side.
  const glm::dvec3 u = glm::normalize(glm::dvec3(turned.mates[2].fa[3]));
  const glm::dquat by = glm::angleAxis(0.4, u);
  turned.mates[1].ballRotation = turned.mates[1].ballRotation * by;
  turned.mates[2].ballRotation =
      glm::conjugate(by) * turned.mates[2].ballRotation;
  const assembly::LoopSolution a = assembly::SolveLoops(straight);
  const assembly::LoopSolution b = assembly::SolveLoops(turned);
  REQUIRE(a.converged);
  REQUIRE(b.converged);
  for (uint64_t occ : {20, 40}) {
    const glm::dmat4 &ma = a.world.at(occ), &mb = b.world.at(occ);
    double apart = 0.0;
    for (int c = 0; c < 4; c++)
      for (int r = 0; r < 3; r++)
        apart = std::max(apart, std::abs(ma[c][r] - mb[c][r]));
    INFO("occurrence " << occ << " apart by " << apart << " mm");
    CHECK(apart < 1e-9);
  }
  // The tie rod: the one turned from the other about the solved line.
  const glm::dmat4 &ta = a.world.at(30), &tb = b.world.at(30);
  const glm::dvec3 line = glm::normalize(
      glm::dvec3(ta * glm::dvec4(glm::dvec3(straight.mates[2].fa[3]), 1.0)) -
      glm::dvec3(ta[3]));
  const glm::dquat rel = glm::normalize(
      glm::quat_cast(glm::dmat3(tb) * glm::transpose(glm::dmat3(ta))));
  const glm::dquat expect = glm::angleAxis(0.4, line);
  INFO("relative turn " << rel.w << " " << rel.x << " " << rel.y << " "
                        << rel.z);
  CHECK(std::abs(std::abs(glm::dot(rel, expect)) - 1.0) < 1e-12);
  CHECK(glm::length(glm::dvec3(tb[3]) - glm::dvec3(ta[3])) < 1e-9);
}

TEST_CASE("A settled linkage solved again keeps its bits",
          "[assembly][solve][loops]") {
  // The solve writes its mates back, and a key over the assembly reads them:
  // a pose solved again from itself must not move by a rounding step.
  assembly::LoopProblem p = Steering(7.0);
  const assembly::LoopSolution first = assembly::SolveLoops(p);
  REQUIRE(first.converged);
  p.mates = first.solved;
  const assembly::LoopSolution again = assembly::SolveLoops(p);
  REQUIRE(again.converged);
  for (size_t i = 0; i < p.mates.size(); i++) {
    INFO("mate " << p.mates[i].id);
    CHECK(again.solved[i].offset == first.solved[i].offset);
    CHECK(again.solved[i].rotation == first.solved[i].rotation);
    CHECK(again.solved[i].ballRotation.w == first.solved[i].ballRotation.w);
    CHECK(again.solved[i].ballRotation.x == first.solved[i].ballRotation.x);
    CHECK(again.solved[i].ballRotation.y == first.solved[i].ballRotation.y);
    CHECK(again.solved[i].ballRotation.z == first.solved[i].ballRotation.z);
  }
}

namespace {

// A frame at `at` whose Z runs along `dir`.
glm::dmat4 AlongZ(const glm::dvec3& at, const glm::dvec3& dir) {
  const glm::dvec3 z = glm::normalize(dir);
  const glm::dvec3 helper =
      std::abs(z.z) < 0.9 ? glm::dvec3(0, 0, 1) : glm::dvec3(1, 0, 0);
  const glm::dvec3 x = glm::normalize(glm::cross(helper, z));
  const glm::dvec3 y = glm::cross(z, x);
  glm::dmat4 m(1.0);
  m[0] = glm::dvec4(x, 0.0);
  m[1] = glm::dvec4(y, 0.0);
  m[2] = glm::dvec4(z, 0.0);
  m[3] = glm::dvec4(at, 1.0);
  return m;
}

// One front corner of a double-wishbone car as a generator builds it, at the
// moment its upright hangs on two balls: the lower ball joint and the tie
// rod's outer rod end. The upper ball joint is not mated yet; its hardware
// is fastened to the upright where the upright then stands. The points are
// the FS car's (mm): every part is drawn in place, so every occurrence
// stands at the identity and every ball closes as built. The outer rod
// end's two connectors are 3 degrees apart (the rod end's body along the
// tie rod, its ball on the upright's bolt), so its ball carries that tilt.
//
//   occ 10 chassis (fixed)   20 lower wishbone   30 upright
//       40 tie rod           50 rack
const glm::dvec3 kLif(-84.32, 185.0, 81.01), kLir(145.93, 185.0, 117.59);
const glm::dvec3 kLbj(-8.96, 571.92, 105.17), kUbj(7.36, 548.66, 289.17);
const glm::dvec3 kTro(85.18, 538.39, 154.44), kTri(85.18, 164.3, 127.68);
const glm::dvec3 kSpin(0.0, 1.0, 0.0174524); // the wheel's spin axis

assembly::LoopProblem CornerOnTwoBalls() {
  assembly::LoopProblem p;
  p.mates.push_back(Revolute(1, 10, AlongZ(kLif, kLir - kLif), 20,
                             AlongZ(kLif, kLir - kLif), 0.0));
  p.mates.push_back(
      BallMate(2, 20, AlongZ(kLbj, {0, 0, 1}), 30, AlongZ(kLbj, {0, 0, 1})));
  assembly::LoopMate rack;
  rack.id = 3;
  rack.type = MateType::Slider;
  rack.aOcc = 10;
  rack.bOcc = 50;
  rack.fa = AlongZ({0, 0, 0}, {0, 1, 0});
  rack.fb = rack.fa;
  rack.flipped = false;
  p.mates.push_back(rack);
  p.mates.push_back(BallMate(4, 50, AlongZ(kTri, kTro - kTri), 40,
                             AlongZ(kTri, kTro - kTri)));
  const glm::dmat4 body = AlongZ(kTro, kTro - kTri);
  const glm::dmat4 bolt =
      body * glm::rotate(glm::dmat4(1.0), glm::radians(3.0), {1, 0, 0});
  assembly::LoopMate outer = BallMate(5, 40, body, 30, bolt);
  // Closed as built: B = A * fa * ball * fb^-1 with A = B = identity.
  outer.ballRotation = glm::normalize(
      glm::quat_cast(glm::transpose(glm::dmat3(body)) * glm::dmat3(bolt)));
  p.mates.push_back(outer);
  p.tree.push_back({0, 10, 20, false});
  p.tree.push_back({1, 20, 30, false});
  p.tree.push_back({2, 10, 50, false});
  p.tree.push_back({3, 50, 40, false});
  p.cut.push_back(4);
  p.anchor.emplace_back(10, glm::dmat4(1.0));
  p.pinned.push_back({0, MateDof::Rotation, 0.0}); // the wheel at ride height
  p.pinned.push_back({2, MateDof::Offset, 0.0});   // the rack centred
  return p;
}

// Camber of a spin axis, degrees (negative: the top leans inboard).
double CamberDeg(const glm::dvec3& a) {
  return glm::degrees(std::atan2(-a.z, a.y));
}

} // namespace

TEST_CASE("An upright on two balls stands where it was built",
          "[assembly][solve][loops]") {
  // The upright is free to turn about the line through its two balls until
  // the upper ball joint is mated, and nothing but where it was built says
  // where it stands about that line. Turned to where its balls were least
  // tilted, it stood 4.9 mm off at the upper ball joint; the hardware
  // fastened there as it lay then held it so, and the car's camber read
  // -2.52 deg for -1.00.
  const assembly::LoopProblem p = CornerOnTwoBalls();
  const assembly::LoopSolution s = assembly::SolveLoops(p);
  REQUIRE(s.converged);
  const glm::dmat4 up = s.world.at(30);
  const glm::dvec3 ubj = glm::dvec3(up * glm::dvec4(kUbj, 1.0));
  INFO("the upper ball joint moved " << glm::length(ubj - kUbj) << " mm");
  CHECK(glm::length(ubj - kUbj) < 1e-9);
  const glm::dvec3 axis = glm::dmat3(up) * kSpin;
  CHECK_THAT(CamberDeg(axis),
             Catch::Matchers::WithinAbs(CamberDeg(kSpin), 1e-9));
  CHECK(glm::length(glm::dvec3(up * glm::dvec4(kLbj, 1.0)) - kLbj) < 1e-9);
  CHECK(glm::length(glm::dvec3(up * glm::dvec4(kTro, 1.0)) - kTro) < 1e-9);
}
