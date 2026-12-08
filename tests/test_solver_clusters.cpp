// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Rigid clusters (docs/assemblies/solver.md#rigid-clusters): the same
// assembly solved with the clusters off and on must place every occurrence
// alike and give every mate the same status, while the loop pass sees only
// what can move. And joint mates, which hold rather than drive
// (docs/assemblies/solver.md#holding-mates).

#include <catch2/catch_test_macros.hpp>

#include "CostCheck.h"
#include "core/AssemblyLoopSolve.h"
#include "core/AssemblySolve.h"
#include "core/Document.h"
#include "core/Occurrence.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/HoleFeature.h"
#include "core/features/SketchFeature.h"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <optional>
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

// ---- Joint mates hold; they do not drive
// (docs/assemblies/solver.md#holding-mates). An arm (a 40 x 4 x 3 plate)
// turns on a revolute off a fixed ground; a fitting (a 4 x 4 x 3 block) is
// welded on the arm's top, 30 mm out.

namespace {

std::unique_ptr<Document> Block(double x, double y, double z,
                                std::optional<glm::dvec2> holeAt = {}) {
  auto doc = std::make_unique<Document>();
  doc->AddFeature(
      std::make_unique<BoxFeature>("Block", glm::dvec3(0.0), x, y, z));
  if (holeAt) {
    auto at = std::make_unique<SketchFeature>(
        "At", SketchPlane(glm::vec3(0, 0, static_cast<float>(z)),
                          glm::vec3(0, 0, 1), glm::vec3(1, 0, 0)));
    at->AddEntity(sketch::Point{*holeAt, 1});
    doc->AddFeature(std::move(at));
    auto hole = std::make_unique<HoleFeature>(
        "Drill", doc->GetFeature(1)->GetId(), HoleKind::Simple, 1.5, z);
    hole->through = true;
    doc->AddFeature(std::move(hole));
  }
  doc->Regenerate();
  return doc;
}

// The planar face of a part's one body whose outward normal is `dir`.
ElementRef Facing(const Document& doc, const glm::dvec3& dir) {
  const Body& b = doc.GetBodies().front();
  for (const auto& [index, name] : b.elementMap.names) {
    glm::dvec3 c(0.0), n(0.0), u(0.0);
    if (b.shape.FacePlane(index, c, n, u) && glm::dot(n, dir) > 0.999)
      return ElementRef{b.createdBy, name};
  }
  return {};
}

enum : uint64_t { kArmPart = 1, kFittingPart = 2, kGroundPart = 3 };

struct Parts {
  std::map<uint64_t, std::unique_ptr<Document>> docs;
  std::map<uint64_t, std::unique_ptr<AssemblyDocument>> assemblies;
  Parts() {
    docs[kArmPart] = Block(40, 4, 3);
    docs[kFittingPart] = Block(4, 4, 3);
    docs[kGroundPart] = Block(4, 4, 3);
  }
  assembly::PartResolver Resolve() const {
    return [this](uint64_t id, uint64_t) -> const Document* {
      const auto it = docs.find(id);
      return it == docs.end() ? nullptr : it->second.get();
    };
  }
  assembly::AssemblyResolver Assemblies() const {
    return [this](uint64_t id) -> const AssemblyDocument* {
      const auto it = assemblies.find(id);
      return it == assemblies.end() ? nullptr : it->second.get();
    };
  }
};

uint64_t Named(AssemblyDocument& doc, const std::string& name, uint64_t part,
               glm::dvec3 at, bool fixed = false) {
  Occurrence o;
  o.name = name;
  o.partId = part;
  o.position = at;
  o.fixed = fixed;
  return doc.AddOccurrence(o);
}

// A weld between a's face facing `da` and b's facing `db`, its pose read
// off where the parts stand at the first solve.
Mate WeldMate(const Parts& parts, uint64_t a, uint64_t aPart, glm::dvec3 da,
              uint64_t b, uint64_t bPart, glm::dvec3 db) {
  Mate m;
  m.name = "Weld";
  m.joint = MateJoint{JointKind::Weld, std::nullopt};
  m.a.occurrenceId = a;
  m.a.anchor.face = Facing(*parts.docs.at(aPart), da);
  m.b.occurrenceId = b;
  m.b.anchor.face = Facing(*parts.docs.at(bPart), db);
  m.derivePose = true;
  return m;
}

struct HeldRig {
  AssemblyDocument doc;
  uint64_t ground = 0, arm = 0, fitting = 0, pivot = 0, joint = 0;
};

// Solved once at the arm's stored pose (the weld reads its pose there),
// then turned to `theta`.
HeldRig ArmWithFitting(const Parts& parts, double theta) {
  HeldRig r;
  r.ground = Named(r.doc, "Ground", kGroundPart, {}, true);
  r.arm = Named(r.doc, "Arm", kArmPart, {});
  r.fitting = Named(r.doc, "Fitting", kFittingPart, {30, 0, 3});
  r.pivot =
      r.doc.AddMate(Between(MateType::Revolute, r.ground, r.arm, 0, 0, 0, 0.0));
  r.joint = r.doc.AddMate(WeldMate(parts, r.arm, kArmPart, {0, 0, 1}, r.fitting,
                                   kFittingPart, {0, 0, -1}));
  assembly::Solve(r.doc, parts.Resolve());
  r.doc.FindMateById(r.pivot)->rotation = theta;
  assembly::Solve(r.doc, parts.Resolve());
  return r;
}

double ArmAngle(const AssemblyDocument& doc, uint64_t arm) {
  const glm::dvec3 x = glm::dmat3(doc.FindById(arm)->Rigid())[0];
  return std::atan2(x.y, x.x);
}

} // namespace

TEST_CASE("A joint mate places the part nothing else places: it follows",
          "[assembly][solve][clusters][holding]") {
  const Parts parts;
  for (const bool clusters : {false, true}) {
    for (const double theta : {0.3, 0.9}) {
      HeldRig r = ArmWithFitting(parts, 0.0);
      r.doc.FindMateById(r.pivot)->rotation = theta;
      const Outcome o = SolveWith(r.doc, clusters, parts.Resolve());
      INFO("clusters " << clusters << ", theta " << theta);
      CHECK(o.report.erroredMates == 0);
      CHECK(o.report.loopMates == 0); // it placed: no loop, no check
      CHECK(o.report.holdingMates.empty());
      CHECK(o.report.heldApartMates.empty());
      CHECK(o.doc.FindMateById(r.joint)->hold == HoldState::Placed);
      CHECK(std::abs(ArmAngle(o.doc, r.arm) - theta) < 1e-9);
      // 30 mm out along the turned arm, on its top.
      const glm::dvec3 at = o.doc.FindById(r.fitting)->position;
      CHECK(glm::length(at - glm::dvec3(30 * std::cos(theta),
                                        30 * std::sin(theta), 3)) < 1e-9);
    }
  }
}

TEST_CASE("A fixed part held on a moving one is held apart, and the "
          "mechanism still moves",
          "[assembly][solve][clusters][holding]") {
  const Parts parts;
  for (const bool clusters : {false, true}) {
    INFO("clusters " << clusters);
    // At the design pose it holds.
    HeldRig r = ArmWithFitting(parts, 0.3);
    r.doc.FindById(r.fitting)->fixed = true;
    {
      const Outcome o = SolveWith(r.doc, clusters, parts.Resolve());
      CHECK(o.report.erroredMates == 0);
      CHECK(o.report.holdingMates == std::vector<uint64_t>{r.joint});
      CHECK(o.report.heldApartMates.empty());
      CHECK(o.doc.FindMateById(r.joint)->error.empty());
      CHECK(o.doc.FindMateById(r.joint)->hold == HoldState::Holding);
    }
    // Turned, the arm goes where it is driven -- a weld does not lock it,
    // as an ordinary fastened mate to the fixed fitting would -- and the
    // joint is held apart, naming both sides, without failing the solve.
    {
      AssemblyDocument turned = r.doc;
      turned.FindMateById(r.pivot)->rotation = 0.9;
      const Outcome o = SolveWith(turned, clusters, parts.Resolve());
      CHECK(std::abs(ArmAngle(o.doc, r.arm) - 0.9) < 1e-9);
      CHECK(o.report.erroredMates == 0);
      CHECK(o.report.loopsClosed);
      CHECK(o.report.loopMates == 0);
      CHECK(o.report.holdingMates.empty());
      CHECK(o.report.heldApartMates == std::vector<uint64_t>{r.joint});
      const Mate& j = *o.doc.FindMateById(r.joint);
      CHECK(j.hold == HoldState::HeldApart);
      CHECK_FALSE(MateErrored(j));
      INFO(j.error);
      CHECK(j.error.starts_with("held apart by "));
      CHECK(j.error.find("'Arm'") != std::string::npos);
      CHECK(j.error.find("'Fitting'") != std::string::npos);
      CHECK(j.residualMm > 1.0);
    }
  }
}

TEST_CASE("A joint with both sides placed is judged by its faces, not its "
          "connectors",
          "[assembly][solve][clusters][holding]") {
  const Parts parts;
  HeldRig r = ArmWithFitting(parts, 0.0);
  Occurrence& f = *r.doc.FindById(r.fitting);
  f.fixed = true;
  // Slid 2 mm along the arm's top: the connectors are 2 mm apart, the
  // faces still touch -- a weld that holds.
  f.position.x += 2.0;
  {
    const Outcome o = SolveWith(r.doc, true, parts.Resolve());
    const Mate& j = *o.doc.FindMateById(r.joint);
    INFO(j.error);
    CHECK(j.hold == HoldState::Holding);
    CHECK(o.report.holdingMates == std::vector<uint64_t>{r.joint});
  }
  // Lifted 0.2 mm off it: apart, by the faces' gap.
  f.position.z += 0.2;
  {
    const Outcome o = SolveWith(r.doc, true, parts.Resolve());
    const Mate& j = *o.doc.FindMateById(r.joint);
    INFO(j.error);
    CHECK(j.hold == HoldState::HeldApart);
    CHECK(j.error.starts_with("held apart by 0.2"));
    CHECK(std::abs(j.residualMm - 0.2) < 1e-6);
  }
}

TEST_CASE("A hole drilled through a welded face moves nothing it holds",
          "[assembly][solve][clusters][holding]") {
  Parts parts;
  HeldRig r = ArmWithFitting(parts, 0.0);
  const glm::dvec3 before = r.doc.FindById(r.fitting)->position;
  CHECK(glm::length(before - glm::dvec3(30, 0, 3)) < 1e-9);
  // The arm's top drilled at x = 10 after the weld: its face is renamed
  // (followed) and its centroid moves; the weld's frame stands on the face's
  // plane, not at its centroid, so the fitting stays where it is.
  parts.docs[kArmPart] = Block(40, 4, 3, glm::dvec2(10, 2));
  {
    const Outcome o = SolveWith(r.doc, true, parts.Resolve());
    const Mate& j = *o.doc.FindMateById(r.joint);
    INFO(j.error);
    CHECK(j.error.empty());
    CHECK(j.hold == HoldState::Placed);
    CHECK(glm::length(o.doc.FindById(r.fitting)->position - before) < 1e-9);
  }
  // Fixed where it stands, the weld through the drilled face holds.
  r.doc.FindById(r.fitting)->fixed = true;
  {
    const Outcome o = SolveWith(r.doc, true, parts.Resolve());
    const Mate& j = *o.doc.FindMateById(r.joint);
    INFO(j.error);
    CHECK(j.hold == HoldState::Holding);
  }
}

TEST_CASE("Welds that close a loop are checks, not loop or redundant mates",
          "[assembly][solve][clusters][holding]") {
  const Parts parts;
  // Two blocks on a fixed plate, side by side, each welded to the plate and
  // to each other: a closed triangle of welds.
  AssemblyDocument d;
  const uint64_t plate = Named(d, "Plate", kArmPart, {}, true);
  const uint64_t b1 = Named(d, "B1", kFittingPart, {0, 0, 3});
  const uint64_t b2 = Named(d, "B2", kFittingPart, {4, 0, 3});
  d.AddMate(WeldMate(parts, plate, kArmPart, {0, 0, 1}, b1, kFittingPart,
                     {0, 0, -1}));
  d.AddMate(WeldMate(parts, plate, kArmPart, {0, 0, 1}, b2, kFittingPart,
                     {0, 0, -1}));
  const uint64_t closing = d.AddMate(WeldMate(
      parts, b1, kFittingPart, {1, 0, 0}, b2, kFittingPart, {-1, 0, 0}));
  for (const bool clusters : {false, true}) {
    INFO("clusters " << clusters);
    const Outcome o = SolveWith(d, clusters, parts.Resolve());
    CHECK(o.report.erroredMates == 0);
    CHECK(o.report.loopMates == 0);
    CHECK(o.report.redundantMates.empty());
    CHECK(o.report.holdingMates == std::vector<uint64_t>{closing});
    CHECK(glm::length(o.doc.FindById(b2)->position - glm::dvec3(4, 0, 3)) <
          1e-9);
  }
}

TEST_CASE("A joint held apart names the part inside a sub-assembly",
          "[assembly][solve][clusters][holding]") {
  Parts parts;
  // The arm inside a placed unit that turns on the ground.
  auto unit = std::make_unique<AssemblyDocument>();
  const uint64_t inner = Named(*unit, "Plate", kArmPart, {}, true);
  parts.assemblies[50] = std::move(unit);
  AssemblyDocument d;
  const uint64_t ground = Named(d, "Ground", kGroundPart, {}, true);
  Occurrence u;
  u.name = "Unit";
  u.partId = 50;
  u.refKind = OccurrenceRef::Assembly;
  const uint64_t unitOcc = d.AddOccurrence(u);
  const uint64_t fitting = Named(d, "Fitting", kFittingPart, {30, 0, 3}, true);
  const uint64_t pivot =
      d.AddMate(Between(MateType::Revolute, ground, unitOcc, 0, 0, 0, 0.0));
  Mate w = WeldMate(parts, unitOcc, kArmPart, {0, 0, 1}, fitting, kFittingPart,
                    {0, 0, -1});
  w.a.innerPath = {inner};
  const uint64_t joint = d.AddMate(w);
  assembly::Solve(d, parts.Resolve(), parts.Assemblies());
  CHECK(d.FindMateById(joint)->hold == HoldState::Holding);
  d.FindMateById(pivot)->rotation = 0.5;
  const assembly::SolveReport rep =
      assembly::Solve(d, parts.Resolve(), parts.Assemblies());
  const Mate& j = *d.FindMateById(joint);
  INFO(j.error);
  CHECK(rep.heldApartMates == std::vector<uint64_t>{joint});
  CHECK(j.error.find("'Unit/Plate'") != std::string::npos);
  CHECK(j.error.find("'Fitting'") != std::string::npos);
}
