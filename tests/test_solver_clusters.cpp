// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// The rigid-cluster solve, a prototype behind LOBOLE_SOLVER_CLUSTERS
// (docs/plans/joints-as-mates.md#the-solver-first-rigid-clusters): the same
// assembly solved with the clusters off and on must place every occurrence
// alike and give every mate the same status, while the loop pass sees only
// what can move.

#include <catch2/catch_test_macros.hpp>

#include "CostCheck.h"
#include "core/AssemblyLoopSolve.h"
#include "core/AssemblySolve.h"
#include "core/Document.h"
#include "core/Occurrence.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/SketchFeature.h"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <set>

namespace {

std::unique_ptr<Document> Box() {
  auto doc = std::make_unique<Document>();
  auto sk =
      std::make_unique<SketchFeature>("Sketch", SketchPlane(PlaneType::XY));
  sk->AddRectangle({0, 0}, {4, 4});
  doc->AddFeature(std::move(sk));
  const uint64_t sketchId = doc->GetFeature(0)->GetId();
  doc->AddFeature(std::make_unique<ExtrudeFeature>("Pad", sketchId, 3.0,
                                                   ExtrudeMode::NewBody));
  doc->Regenerate();
  return doc;
}

// Origin to origin, so no geometry needs resolving: the connector frames are
// the occurrences' own, and dx/dy/offset place b off a.
Mate Between(MateType type, uint64_t a, uint64_t b, double dx, double dy,
             double offset = 0.0, double rotation = 0.0) {
  Mate m;
  m.type = type;
  m.a.occurrenceId = a;
  m.a.anchor.origin = true;
  m.b.occurrenceId = b;
  m.b.anchor.origin = true;
  m.flipped = false;
  m.dx = dx;
  m.dy = dy;
  m.offset = offset;
  m.rotation = rotation;
  return m;
}

uint64_t Add(AssemblyDocument& doc, glm::dvec3 at, bool fixed = false) {
  Occurrence o;
  o.partId = 1;
  o.position = at;
  o.fixed = fixed;
  return doc.AddOccurrence(o);
}

struct Rig {
  AssemblyDocument doc;
  std::vector<uint64_t> cranks; // one per mechanism
  uint64_t badWeld = 0;
};

// An n x n welded grid of tubes 100 mm apart, every cell a closed loop of
// fastened mates, with `mechanisms` parallelogram four-bars hung on its
// first row: crank 40, coupler 100, rocker 40, the closing revolute at the
// coupler's tip. Pins (origins fastened off a link) put each joint where
// the linkage needs it. The first mechanism's coupler is seeded `kink` rad
// off, so its loop has work to do; the others are seeded closed.
Rig WeldedFrame(int n, int mechanisms, double kink, double weldError = 0.0,
                double zFault = 0.0) {
  Rig r;
  AssemblyDocument& d = r.doc;
  std::vector<uint64_t> tube(static_cast<size_t>(n * n));
  for (int i = 0; i < n; i++)
    for (int j = 0; j < n; j++)
      tube[static_cast<size_t>(i * n + j)] =
          Add(d, {i * 100.0, j * 100.0, 0.0}, i == 0 && j == 0);
  const auto at = [&](int i, int j) {
    return tube[static_cast<size_t>(i * n + j)];
  };
  for (int i = 0; i + 1 < n; i++)
    for (int j = 0; j < n; j++)
      d.AddMate(Between(MateType::Fastened, at(i, j), at(i + 1, j), 100, 0));
  for (int i = 0; i < n; i++)
    for (int j = 0; j + 1 < n; j++) {
      const uint64_t id = d.AddMate(
          Between(MateType::Fastened, at(i, j), at(i, j + 1), 0,
                  100 + (i == n - 1 && j == n - 2 ? weldError : 0.0)));
      if (i == n - 1 && j == n - 2)
        r.badWeld = id;
    }
  const double theta = 0.6;
  for (int k = 0; k < mechanisms; k++) {
    const uint64_t g = at(k % n, k / n % n);
    const uint64_t crank = Add(d, {});
    const uint64_t pb = Add(d, {});
    const uint64_t coupler = Add(d, {});
    const uint64_t pc = Add(d, {});
    const uint64_t pd = Add(d, {});
    const uint64_t rocker = Add(d, {});
    const uint64_t pr = Add(d, {});
    r.cranks.push_back(d.AddMate(
        Between(MateType::Revolute, g, crank, 0, 0, 50.0 + k, theta)));
    d.AddMate(Between(MateType::Fastened, crank, pb, 40, 0));
    d.AddMate(Between(MateType::Revolute, pb, coupler, 0, 0, 0,
                      -theta + (k == 0 ? kink : 0.0)));
    d.AddMate(Between(MateType::Fastened, coupler, pc, 100, 0));
    d.AddMate(Between(MateType::Fastened, g, pd, 100, 0,
                      50.0 + k + (k == 0 ? zFault : 0.0)));
    d.AddMate(Between(MateType::Revolute, pd, rocker, 0, 0, 0, theta));
    d.AddMate(Between(MateType::Fastened, rocker, pr, 40, 0));
    d.AddMate(Between(MateType::Revolute, pc, pr, 0, 0, 0, theta));
  }
  return r;
}

struct Outcome {
  assembly::SolveReport report;
  AssemblyDocument doc;
  double ms = 0.0;
};

Outcome SolveWith(const AssemblyDocument& doc, bool clusters,
                  const assembly::PartResolver& resolve,
                  const assembly::Driven& driven = {}) {
  Outcome o{{}, doc, 0.0};
  assembly::SetSolverClusters(clusters);
  const auto t0 = std::chrono::steady_clock::now();
  o.report = assembly::Solve(o.doc, resolve, nullptr, driven);
  o.ms = std::chrono::duration<double, std::milli>(
             std::chrono::steady_clock::now() - t0)
             .count();
  assembly::SetSolverClusters(std::nullopt);
  return o;
}

// Every occurrence placed alike, every mate's status the same.
void CheckSame(const Outcome& off, const Outcome& on, double tolMm) {
  const auto& a = off.doc.GetOccurrences();
  const auto& b = on.doc.GetOccurrences();
  REQUIRE(a.size() == b.size());
  double dt = 0.0, dr = 0.0;
  for (size_t i = 0; i < a.size(); i++) {
    dt = std::max(dt, glm::length(a[i].position - b[i].position));
    const glm::dquat q = glm::inverse(a[i].orientation) * b[i].orientation;
    dr = std::max(dr, 2.0 * std::atan2(glm::length(glm::dvec3(q.x, q.y, q.z)),
                                       std::abs(q.w)));
  }
  INFO("max translation " << dt << " mm, rotation " << dr << " rad");
  // The loops close to the solver's own tolerance both ways, by different
  // paths (each component weighs a rotation by its own spread), so the two
  // agree to that tolerance and not to the last bit.
  CHECK(dt < tolMm);
  CHECK(dr < tolMm * 0.1);
  const std::set<uint64_t> ra(off.report.redundantMates.begin(),
                              off.report.redundantMates.end());
  const std::set<uint64_t> rb(on.report.redundantMates.begin(),
                              on.report.redundantMates.end());
  CHECK(ra == rb);
  for (size_t i = 0; i < off.doc.GetMates().size(); i++) {
    const Mate& ma = off.doc.GetMates()[i];
    const Mate& mb = on.doc.GetMates()[i];
    INFO("mate " << ma.id << ": off '" << ma.error << "', on '" << mb.error
                 << "'");
    CHECK(ma.error.empty() == mb.error.empty());
  }
  CHECK(off.report.erroredMates == on.report.erroredMates);
  CHECK(off.report.loopsClosed == on.report.loopsClosed);
}

} // namespace

TEST_CASE("Clusters off or on, a welded frame with mechanisms solves alike",
          "[assembly][solve][loops][clusters]") {
  auto box = Box();
  const assembly::PartResolver resolve = [&](uint64_t, uint64_t) {
    return box.get();
  };
  const int n = 6, mechanisms = 3;
  Rig rig = WeldedFrame(n, mechanisms, 0.1);
  const assembly::Driven drive{rig.cranks[0], MateDof::Rotation, {}};
  const Outcome off = SolveWith(rig.doc, false, resolve, drive);
  const Outcome on = SolveWith(rig.doc, true, resolve, drive);
  const int frameLoops = (n - 1) * (n - 1);
  // Every weld that closes a frame cell is redundant and consistent, both
  // ways; with clusters on it never reached the loop problem.
  CHECK(off.report.loopsClosed);
  CHECK(off.report.loopMates == frameLoops + mechanisms);
  CHECK(on.report.loopMates == frameLoops + mechanisms);
  CHECK(static_cast<int>(on.report.redundantMates.size()) == frameLoops);
  CHECK(off.report.dof == on.report.dof);
  CheckSame(off, on, 1e-4);
}

TEST_CASE("Clusters off or on, a weld that does not close is named alike",
          "[assembly][solve][loops][clusters]") {
  auto box = Box();
  const assembly::PartResolver resolve = [&](uint64_t, uint64_t) {
    return box.get();
  };
  Rig rig = WeldedFrame(4, 2, 0.05, 0.5);
  const assembly::Driven drive{rig.cranks[0], MateDof::Rotation, {}};
  const Outcome off = SolveWith(rig.doc, false, resolve, drive);
  const Outcome on = SolveWith(rig.doc, true, resolve, drive);
  CHECK_FALSE(off.report.loopsClosed);
  CHECK_FALSE(on.report.loopsClosed);
  // The weld seeded 0.5 mm long is a tree edge; the weld that then closes
  // its cell says so, both ways.
  for (const Outcome* o : {&off, &on}) {
    int named = 0;
    for (const Mate& m : o->doc.GetMates())
      named += m.error.find("does not close (off by 0.5") != std::string::npos;
    CHECK(named == 1);
    CHECK(o->report.erroredMates == 1);
  }
  // The mechanisms close regardless: a weld the frame cannot close moves
  // no linkage hung on it.
  CheckSame(off, on, 1e-4);
}

TEST_CASE("Split at anchors, two mechanisms on one ground are two problems",
          "[assembly][solve][loops][clusters]") {
  // Two parallelogram four-bars on anchor 10, hand-built (LoopProblem).
  const auto rev = [](uint64_t id, uint64_t a, glm::dmat4 fa, uint64_t b,
                      glm::dmat4 fb, double seed) {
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
  };
  const auto x = [](double v) {
    return glm::translate(glm::dmat4(1.0), glm::dvec3(v, 0.0, 0.0));
  };
  assembly::LoopProblem p;
  for (int k = 0; k < 2; k++) {
    const uint64_t base = 100 * (k + 1);
    const size_t m0 = p.mates.size();
    // crank (base) at A, coupler (base+1) from its tip, rocker (base+2) at
    // D = (100, 0), the closing joint at the coupler's tip.
    p.mates.push_back(
        rev(base + 1, 10, glm::dmat4(1.0), base, glm::dmat4(1.0), 0.6));
    p.mates.push_back(
        rev(base + 2, base, x(40), base + 1, glm::dmat4(1.0), -0.6 + 0.05));
    p.mates.push_back(
        rev(base + 3, 10, x(100), base + 2, glm::dmat4(1.0), 0.6));
    p.mates.push_back(rev(base + 4, base + 1, x(100), base + 2, x(40), 0.6));
    p.tree.push_back({m0, 10, base, false});
    p.tree.push_back({m0 + 1, base, base + 1, false});
    p.tree.push_back({m0 + 2, 10, base + 2, false});
    p.cut.push_back(m0 + 3);
    p.pinned.push_back({m0, MateDof::Rotation, 0.6});
  }
  p.anchor.emplace_back(10, glm::dmat4(1.0));

  const assembly::LoopSolution joined = assembly::SolveLoops(p);
  p.splitAtAnchors = true;
  const assembly::LoopSolution split = assembly::SolveLoops(p);
  CHECK(joined.stats.size() == 1);
  REQUIRE(split.stats.size() == 2);
  CHECK(split.stats[0].cols == 4); // its own four revolutes, not eight
  REQUIRE(joined.converged);
  REQUIRE(split.converged);
  CHECK(joined.dof == split.dof);
  for (const auto& [id, m] : joined.world) {
    const auto it = split.world.find(id);
    REQUIRE(it != split.world.end());
    CHECK(glm::length(glm::dvec3(m[3]) - glm::dvec3(it->second[3])) < 1e-4);
  }
}

TEST_CASE("A big welded frame: what the clusters save",
          "[assembly][solve][loops][clusters][slow]") {
  auto box = Box();
  const assembly::PartResolver resolve = [&](uint64_t, uint64_t) {
    return box.get();
  };
  const int n = 20, mechanisms = 8;
  Rig rig = WeldedFrame(n, mechanisms, 0.1);
  const assembly::Driven drive{rig.cranks[0], MateDof::Rotation, {}};
  const Outcome off = SolveWith(rig.doc, false, resolve, drive);
  const Outcome on = SolveWith(rig.doc, true, resolve, drive);
  std::printf("welded frame %dx%d (%d loops) + %d four-bars: clusters off "
              "%.1f ms, on %.1f ms\n",
              n, n, (n - 1) * (n - 1), mechanisms, off.ms, on.ms);
  CheckSame(off, on, 1e-4);

  // One linkage that cannot close (its rocker's pivot 1 mm off its plane):
  // the solve diagnoses it, re-solving its component twice per axis mate.
  Rig bad = WeldedFrame(n, mechanisms, 0.1, 0.0, 1.0);
  const Outcome badOff = SolveWith(bad.doc, false, resolve, drive);
  const Outcome badOn = SolveWith(bad.doc, true, resolve, drive);
  std::printf("the same with one linkage that cannot close (diagnosed): "
              "clusters off %.1f ms, on %.1f ms\n",
              badOff.ms, badOn.ms);
  CHECK_FALSE(badOff.report.loopsClosed);
  CheckSame(badOff, badOn, 1e-3);
  NOT_A_COST_CHECK("a measurement for the pre-study; the times are printed");
}

// ---- Holding mates (SolverHoldingPrefix): a joint holds, it does not drive.
// An arm turns on a revolute off a fixed ground; a fitting is held on the
// arm by a fastened mate named as a joint's.

namespace {

struct HeldRig {
  AssemblyDocument doc;
  uint64_t ground = 0, arm = 0, fitting = 0, pivot = 0, joint = 0;
};

HeldRig ArmWithFitting(bool fittingFixed, double theta) {
  HeldRig r;
  r.ground = Add(r.doc, {}, true);
  r.arm = Add(r.doc, {});
  r.fitting = Add(r.doc, {});
  r.pivot = r.doc.AddMate(
      Between(MateType::Revolute, r.ground, r.arm, 0, 0, 0, theta));
  Mate j = Between(MateType::Fastened, r.arm, r.fitting, 40, 0);
  j.name = "J clamp the fitting";
  r.joint = r.doc.AddMate(j);
  if (fittingFixed) {
    // Where the arm at `theta` holds it: the design pose.
    HeldRig at = ArmWithFitting(false, theta);
    auto box = Box();
    assembly::Solve(at.doc, [&](uint64_t, uint64_t) { return box.get(); });
    Occurrence* f = r.doc.FindById(r.fitting);
    f->position = at.doc.FindById(at.fitting)->position;
    f->orientation = at.doc.FindById(at.fitting)->orientation;
    f->fixed = true;
  }
  return r;
}

double ArmAngle(const AssemblyDocument& doc, uint64_t arm) {
  const glm::dvec3 x = glm::dmat3(doc.FindById(arm)->Rigid())[0];
  return std::atan2(x.y, x.x);
}

struct HoldingPrefix {
  explicit HoldingPrefix(std::string p) {
    assembly::SetSolverHoldingPrefix(std::move(p));
  }
  ~HoldingPrefix() { assembly::SetSolverHoldingPrefix(std::nullopt); }
};

} // namespace

TEST_CASE("A holding mate places the part nothing else places: it follows",
          "[assembly][solve][clusters][holding]") {
  auto box = Box();
  const assembly::PartResolver resolve = [&](uint64_t, uint64_t) {
    return box.get();
  };
  const HoldingPrefix on("J ");
  for (const bool clusters : {false, true}) {
    for (const double theta : {0.3, 0.9}) {
      HeldRig r = ArmWithFitting(false, theta);
      const Outcome o = SolveWith(r.doc, clusters, resolve);
      INFO("clusters " << clusters << ", theta " << theta);
      CHECK(o.report.erroredMates == 0);
      CHECK(o.report.loopMates == 0); // it placed: no loop, no check
      CHECK(o.report.holdingMates.empty());
      CHECK(o.report.heldApartMates.empty());
      CHECK(std::abs(ArmAngle(o.doc, r.arm) - theta) < 1e-9);
      // 40 mm out along the turned arm.
      const glm::dvec3 at = o.doc.FindById(r.fitting)->position;
      CHECK(glm::length(at - glm::dvec3(40 * std::cos(theta),
                                        40 * std::sin(theta), 0)) < 1e-9);
    }
  }
}

TEST_CASE("A fixed part held on a moving one is held apart, and the "
          "mechanism still moves",
          "[assembly][solve][clusters][holding]") {
  auto box = Box();
  const assembly::PartResolver resolve = [&](uint64_t, uint64_t) {
    return box.get();
  };
  for (const bool clusters : {false, true}) {
    INFO("clusters " << clusters);
    // As an ordinary fastened mate, the fixed fitting LOCKS the arm: the
    // revolute closes a loop and the turn asked of it is undone.
    {
      HeldRig r = ArmWithFitting(true, 0.3);
      r.doc.FindMateById(r.pivot)->rotation = 0.9;
      const Outcome o = SolveWith(r.doc, clusters, resolve);
      CHECK(std::abs(ArmAngle(o.doc, r.arm) - 0.3) < 1e-6);
    }
    const HoldingPrefix on("J ");
    // At the design pose it holds.
    {
      HeldRig r = ArmWithFitting(true, 0.3);
      const Outcome o = SolveWith(r.doc, clusters, resolve);
      CHECK(o.report.erroredMates == 0);
      CHECK(o.report.holdingMates == std::vector<uint64_t>{r.joint});
      CHECK(o.report.heldApartMates.empty());
      CHECK(o.doc.FindMateById(r.joint)->error.empty());
    }
    // Turned, the arm goes where it is driven; the joint is held apart,
    // naming both sides, and the solve is not failed by it.
    {
      HeldRig r = ArmWithFitting(true, 0.3);
      r.doc.FindMateById(r.pivot)->rotation = 0.9;
      const Outcome o = SolveWith(r.doc, clusters, resolve);
      CHECK(std::abs(ArmAngle(o.doc, r.arm) - 0.9) < 1e-9);
      CHECK(o.report.erroredMates == 0);
      CHECK(o.report.loopsClosed);
      CHECK(o.report.holdingMates.empty());
      CHECK(o.report.heldApartMates == std::vector<uint64_t>{r.joint});
      const Mate& j = *o.doc.FindMateById(r.joint);
      CHECK(j.error.starts_with("held apart by "));
      CHECK(j.residualMm > 10.0);
    }
  }
}
