// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Mate reactions (docs/assemblies/README.md#mate-reactions): the statics of
// a posed assembly, checked through the real pipeline -- parts with Frames,
// mates, assembly::Solve, a motion study's samples -- against what a hand
// solves for the same linkage, and against virtual work.

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "CostCheck.h"
#include "TestPaths.h"
#include "core/AssemblySolve.h"
#include "core/Conventions.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/MateReactions.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/SketchFeature.h"
#include "core/fem/FemStudy.h"
#include "core/io/Serialization.h"

#include <Eigen/Dense>
#include <nlohmann/json.hpp>

#include <cmath>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <random>
#include <string>
#include <vector>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;

namespace {

struct FrameAt {
  std::string name;
  glm::dvec3 at{0.0};
  glm::dvec3 z{0.0, 0.0, 1.0};
};

// Every part is drawn in WORLD coordinates and placed at the origin, so a
// Frame's coordinates are where it stands, and every mate joins two Frames
// that coincide: each mate holds at its zero value.
struct Rig {
  std::vector<std::unique_ptr<Document>> parts;
  AssemblyDocument asmDoc;
  std::map<std::string, uint64_t> occ;
  std::map<std::string, std::map<std::string, uint64_t>> frames;
  std::map<std::string, uint64_t> mate;

  assembly::PartResolver Parts() const {
    return [this](uint64_t id, uint64_t) -> const Document* {
      return id >= 1 && id <= parts.size() ? parts[id - 1].get() : nullptr;
    };
  }

  void Body(const std::string& name, const std::vector<FrameAt>& fs,
            bool fixed = false, std::unique_ptr<Document> base = nullptr) {
    auto doc = base ? std::move(base) : std::make_unique<Document>();
    for (const FrameAt& f : fs) {
      auto fr = std::make_unique<FrameFeature>(f.name, FrameKind::Explicit);
      for (int k = 0; k < 3; k++)
        fr->origin[k] = f.at[k];
      const glm::dvec3 z = glm::normalize(f.z);
      const glm::dvec3 hint =
          std::abs(z.x) < 0.9 ? glm::dvec3(1, 0, 0) : glm::dvec3(0, 1, 0);
      fr->zAxis = z;
      fr->xAxis = glm::normalize(hint - glm::dot(hint, z) * z);
      doc->AddFeature(std::move(fr));
      frames[name][f.name] = doc->GetFeatures().back()->GetId();
    }
    doc->Regenerate();
    parts.push_back(std::move(doc));
    Occurrence o;
    o.name = name;
    o.partId = parts.size();
    o.fixed = fixed;
    occ[name] = asmDoc.AddOccurrence(std::move(o));
  }

  uint64_t Join(const std::string& name, MateType type, const std::string& a,
                const std::string& fa, const std::string& b,
                const std::string& fb) {
    Mate m;
    m.name = name;
    m.type = type;
    m.flipped = false;
    m.a.occurrenceId = occ.at(a);
    m.a.anchor.frameId = frames.at(a).at(fa);
    m.b.occurrenceId = occ.at(b);
    m.b.anchor.frameId = frames.at(b).at(fb);
    mate[name] = asmDoc.AddMate(m);
    return mate[name];
  }

  void SolveOk() {
    const assembly::SolveReport rep = assembly::Solve(asmDoc, Parts());
    REQUIRE(rep.erroredMates == 0);
    REQUIRE(rep.loopsClosed);
  }

  reactions::Prepared Prepare(const reactions::Request& r) const {
    const bool needMass = reactions::NeedsMass(r);
    const assembly::AssemblyMass mass =
        assembly::MassProperties(asmDoc, Parts());
    return reactions::Prepare(asmDoc, Parts(), nullptr, r,
                              needMass ? &mass : nullptr);
  }

  // Solved where the document stands.
  std::pair<reactions::Problem, reactions::Solution>
  React(const reactions::Request& r) const {
    const reactions::Prepared p = Prepare(r);
    reactions::Problem pr = reactions::At(
        p, [&](uint64_t id) { return asmDoc.FindById(id)->Rigid(); });
    reactions::Solution s = reactions::Solve(pr);
    return {std::move(pr), std::move(s)};
  }

  size_t Row(const reactions::Problem& p, const std::string& name) const {
    for (size_t k = 0; k < p.joints.size(); k++)
      if (p.joints[k].mate == mate.at(name))
        return k;
    FAIL("no joint " << name);
    return 0;
  }
};

reactions::LoadSpec PointLoad(uint64_t occurrence, glm::dvec3 at,
                              glm::dvec3 force) {
  reactions::LoadSpec l;
  l.occurrence = occurrence;
  l.pointMm = at;
  l.forceN = force;
  return l;
}

void CheckVec(const glm::dvec3& got, const glm::dvec3& want, double tol) {
  CHECK_THAT(got.x, WithinAbs(want.x, tol));
  CHECK_THAT(got.y, WithinAbs(want.y, tol));
  CHECK_THAT(got.z, WithinAbs(want.z, tol));
}

// The loads and the ground's reaction balance, to 1e-9 of the load.
void CheckBalance(const reactions::Solution& s, double scale) {
  CHECK(glm::length(s.appliedForceN + s.groundForceN) < 1e-9 * scale);
  CHECK(glm::length(s.appliedMomentNmm + s.groundMomentNmm) <
        1e-9 * scale * 1000.0);
}

} // namespace

// ---------------------------------------------------------------------------
// A lever on a pin, its end on a strut: the closed form.
// ---------------------------------------------------------------------------

TEST_CASE("A lever on a revolute with its end on a strut: the pin, the strut "
          "and the holding torque against the closed form",
          "[assembly][reactions]") {
  // Ground pin at the origin (axis Z); the lever along X to 100; a strut
  // from the lever's end straight down to the ground at (100, -50). A load
  // of 100 N down at x = 60: the strut carries 60 N, the pin 40 N.
  Rig r;
  r.Body("ground", {{"pin", {0, 0, 0}}, {"foot", {100, -50, 0}}}, true);
  r.Body("lever", {{"pin", {0, 0, 0}}, {"end", {100, 0, 0}}});
  r.Body("strut", {{"top", {100, 0, 0}}, {"bottom", {100, -50, 0}}});
  r.Join("pin", MateType::Revolute, "ground", "pin", "lever", "pin");
  r.Join("end", MateType::Ball, "lever", "end", "strut", "top");
  r.Join("foot", MateType::Ball, "ground", "foot", "strut", "bottom");
  r.SolveOk();

  reactions::Request req;
  req.loads.push_back(PointLoad(r.occ["lever"], {60, 0, 0}, {0, -100, 0}));
  const auto [p, s] = r.React(req);

  // On the lever from the ground: 40 N up at the pin, no moment about Z.
  const reactions::JointReaction& pin = s.joints[r.Row(p, "pin")];
  CheckVec(pin.forceN, {0, 40, 0}, 1e-9);
  CHECK_THAT(pin.momentNmm.z, WithinAbs(0.0, 1e-9));
  // On the strut from the lever: 60 N down, along the strut (a two-force
  // member carries its load along its line), and a ball carries no moment.
  const reactions::JointReaction& end = s.joints[r.Row(p, "end")];
  CheckVec(end.forceN, {0, -60, 0}, 1e-9);
  CheckVec(end.momentNmm, {0, 0, 0}, 1e-9);
  const reactions::JointReaction& foot = s.joints[r.Row(p, "foot")];
  CheckVec(foot.forceN, {0, 60, 0}, 1e-9); // the ground pushes it up
  CHECK(s.determinate);
  CheckBalance(s, 100.0);

  // Without the strut the lever turns: refused, naming the pin and the
  // torque on it (100 N at 60 mm).
  Rig bare;
  bare.Body("ground", {{"pin", {0, 0, 0}}}, true);
  bare.Body("lever", {{"pin", {0, 0, 0}}});
  bare.Join("pin", MateType::Revolute, "ground", "pin", "lever", "pin");
  bare.SolveOk();
  reactions::Request free;
  free.loads.push_back(PointLoad(bare.occ["lever"], {60, 0, 0}, {0, -100, 0}));
  CHECK_THROWS_WITH(bare.React(free), ContainsSubstring("mate 'pin'") &&
                                          ContainsSubstring("6000 N*mm") &&
                                          ContainsSubstring("hold"));
  // Held, the pin answers what holds it: 6000 N*mm about +Z on the lever.
  free.hold.push_back({bare.mate["pin"]});
  const auto [hp, hs] = bare.React(free);
  const reactions::JointReaction& held = hs.joints[bare.Row(hp, "pin")];
  CHECK_THAT(held.heldMomentNmm.z, WithinAbs(6000.0, 1e-6));
  CheckVec(held.forceN, {0, 100, 0}, 1e-9);
  CheckBalance(hs, 100.0);
}

TEST_CASE("A slider carries nothing along its slide; held, it answers the "
          "force that holds it",
          "[assembly][reactions]") {
  // A carriage on a slider along X, loaded across and along it.
  Rig r;
  r.Body("rail", {{"way", {0, 0, 0}, {1, 0, 0}}}, true);
  r.Body("carriage", {{"way", {0, 0, 0}, {1, 0, 0}}});
  r.Join("slide", MateType::Slider, "rail", "way", "carriage", "way");
  r.SolveOk();

  reactions::Request across;
  across.loads.push_back(
      PointLoad(r.occ["carriage"], {20, 0, 10}, {0, 0, -50}));
  const auto [p, s] = r.React(across);
  const reactions::JointReaction& j = s.joints[r.Row(p, "slide")];
  CHECK_THAT(glm::dot(j.forceN, glm::dvec3(1, 0, 0)), WithinAbs(0.0, 1e-9));
  CheckVec(j.forceN, {0, 0, 50}, 1e-9);
  // Against the moment the load's lever arm makes about the joint point.
  CheckVec(j.momentNmm, {0, -1000, 0}, 1e-9);

  reactions::Request along = across;
  along.loads[0].forceN = {30, 0, -50};
  CHECK_THROWS_WITH(r.React(along), ContainsSubstring("mate 'slide'") &&
                                        ContainsSubstring("slides") &&
                                        ContainsSubstring("30 N"));
  along.hold.push_back({r.mate["slide"]});
  const auto [hp, hs] = r.React(along);
  // The hold pushes back along the connector's Z (world X).
  CHECK_THAT(hs.joints[r.Row(hp, "slide")].heldForceN.z,
             WithinAbs(-30.0, 1e-9));
  CheckBalance(hs, 60.0);
}

// ---------------------------------------------------------------------------
// A four-bar with its crank held: virtual work over a motion study.
// ---------------------------------------------------------------------------

namespace {

glm::dvec2 Dyad(glm::dvec2 p, double r1, glm::dvec2 q, double r2) {
  const glm::dvec2 d = q - p;
  const double L = glm::length(d);
  const double along = (r1 * r1 - r2 * r2 + L * L) / (2.0 * L);
  const double h = std::sqrt(std::max(0.0, r1 * r1 - along * along));
  const glm::dvec2 u = d / L;
  return p + along * u + h * glm::dvec2(-u.y, u.x);
}

} // namespace

TEST_CASE("A four-bar with its crank held: the holding torque does the "
          "load's work at every sample of a motion study",
          "[assembly][reactions][motion]") {
  const glm::dvec2 O(0, 0), B(100, 0);
  const double th = glm::radians(60.0);
  const glm::dvec2 A(40 * std::cos(th), 40 * std::sin(th));
  const glm::dvec2 C = Dyad(A, 90, B, 70);
  const glm::dvec3 P = glm::dvec3((A + C) * 0.5, 0.0) + glm::dvec3(0, 12, 0);
  Rig r;
  r.Body("ground", {{"O", {O, 0}}, {"B", {B, 0}}}, true);
  r.Body("crank", {{"O", {O, 0}}, {"A", {A, 0}}});
  r.Body("coupler", {{"A", {A, 0}}, {"C", {C, 0}}});
  r.Body("rocker", {{"B", {B, 0}}, {"C", {C, 0}}});
  r.Join("crank pivot", MateType::Revolute, "ground", "O", "crank", "O");
  r.Join("crank pin", MateType::Revolute, "crank", "A", "coupler", "A");
  r.Join("rocker pin", MateType::Revolute, "coupler", "C", "rocker", "C");
  r.Join("rocker pivot", MateType::Revolute, "ground", "B", "rocker", "B");
  r.SolveOk();

  MotionStudy study;
  study.driverMate = r.mate["crank pivot"];
  study.driverDof = MateDof::Rotation;
  study.from = 0.0;
  study.to = glm::radians(30.0);
  study.samples = 31;
  study.checkClash = false;
  const motion::Result run = motion::Run(r.asmDoc, r.Parts(), nullptr, study);
  REQUIRE(run.error.empty());
  REQUIRE(run.samples.size() == 31);

  const glm::dvec3 F(15, -80, 0);
  reactions::Request req;
  req.loads.push_back(PointLoad(r.occ["coupler"], P, F));
  req.hold.push_back({r.mate["crank pivot"]});
  const reactions::Prepared prep = r.Prepare(req);

  const auto worldIn = [&](const motion::Sample& s, uint64_t occ) {
    for (const auto& [id, w] : s.worlds)
      if (id == occ)
        return w;
    return r.asmDoc.FindById(occ)->Rigid();
  };
  const auto pointAt = [&](size_t i) {
    return glm::dvec3(worldIn(run.samples[i], r.occ["coupler"]) *
                      glm::dvec4(P, 1.0));
  };
  for (size_t i = 1; i + 1 < run.samples.size(); i++) {
    const motion::Sample& smp = run.samples[i];
    REQUIRE(smp.solved);
    const reactions::Problem pr =
        reactions::At(prep, [&](uint64_t occ) { return worldIn(smp, occ); });
    const reactions::Solution s = reactions::Solve(pr);
    const double tau = s.joints[r.Row(pr, "crank pivot")].heldMomentNmm.z;
    // Virtual work: tau dtheta + F . dp = 0, dp/dtheta from the two
    // neighbouring solved poses.
    const glm::dvec3 dp = (pointAt(i + 1) - pointAt(i - 1)) /
                          (run.samples[i + 1].value - run.samples[i - 1].value);
    const double want = -glm::dot(F, dp);
    CHECK_THAT(tau, WithinAbs(want, 2e-3 * std::abs(want) + 1e-6));
    CheckBalance(s, glm::length(F));
    // The two-force-free coupler: the pins carry the in-plane load, and
    // only the out-of-plane rows of a planar loop in 3D are shared.
    CHECK(s.residualN < 1e-9);
  }
}

// ---------------------------------------------------------------------------
// A double-wishbone corner, against the statics written by hand.
// ---------------------------------------------------------------------------

namespace {

glm::dvec3 Unit(glm::dvec3 a, glm::dvec3 b) { return glm::normalize(b - a); }

struct Corner {
  // x back, y outward, z up; mm.
  glm::dvec3 ucaF{-120, 300, 280}, ucaR{130, 300, 270}, ubj{0, 520, 300};
  glm::dvec3 lcaF{-150, 250, 120}, lcaR{150, 250, 110}, lbj{5, 560, 110};
  glm::dvec3 tieIn{80, 260, 150}, tieOut{85, 545, 160};
  glm::dvec3 pl{0, 500, 130}, rp{10, 280, 420};
  glm::dvec3 pivot{0, 230, 400}, axis{1, 0, 0};
  glm::dvec3 rd{0, 200, 470}, df{0, -40, 480};
  glm::dvec3 patch{0, 560, -100}, centre{0, 560, 150};
};

// The upright's equilibrium (6) and the lower arm's moment about its axis
// (1), with the upper arm's legs, the tie rod and the push rod as two-force
// links: what a hand does for a corner, seven unknowns.
struct HandCorner {
  double tUf, tUr, tTie, tPush, tDamper;
  glm::dvec3 lbj; // on the upright
};
HandCorner SolveByHand(const Corner& c, const glm::dvec3& tyre) {
  const glm::dvec3 uF = Unit(c.ubj, c.ucaF), uR = Unit(c.ubj, c.ucaR);
  const glm::dvec3 uT = Unit(c.tieOut, c.tieIn), uP = Unit(c.pl, c.rp);
  const glm::dvec3 o = c.centre;
  Eigen::Matrix<double, 7, 7> A = Eigen::Matrix<double, 7, 7>::Zero();
  Eigen::Matrix<double, 7, 1> b = Eigen::Matrix<double, 7, 1>::Zero();
  const std::pair<glm::dvec3, glm::dvec3> cols[] = {
      {c.ubj, uF},        {c.ubj, uR},        {c.lbj, {1, 0, 0}},
      {c.lbj, {0, 1, 0}}, {c.lbj, {0, 0, 1}}, {c.tieOut, uT}};
  for (int j = 0; j < 6; j++) {
    const glm::dvec3 m = glm::cross(cols[j].first - o, cols[j].second);
    for (int k = 0; k < 3; k++) {
      A(k, j) = cols[j].second[k];
      A(3 + k, j) = m[k];
    }
  }
  const glm::dvec3 mt = glm::cross(c.patch - o, tyre);
  for (int k = 0; k < 3; k++) {
    b(k) = -tyre[k];
    b(3 + k) = -mt[k];
  }
  const glm::dvec3 ax = Unit(c.lcaF, c.lcaR);
  const glm::dvec3 e[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  for (int j = 0; j < 3; j++)
    A(6, 2 + j) = -glm::dot(glm::cross(c.lbj - c.lcaF, e[j]), ax);
  A(6, 6) = glm::dot(glm::cross(c.pl - c.lcaF, uP), ax);
  const Eigen::Matrix<double, 7, 1> x = A.fullPivLu().solve(b);
  HandCorner h;
  h.tUf = x(0);
  h.tUr = x(1);
  h.lbj = {x(2), x(3), x(4)};
  h.tTie = x(5);
  h.tPush = x(6);
  // The rocker: the push rod pulls it toward pl, the damper holds it.
  const glm::dvec3 fP = -h.tPush * uP;
  const glm::dvec3 uD = Unit(c.rd, c.df);
  const double mp = glm::dot(glm::cross(c.rp - c.pivot, fP), c.axis);
  const double md = glm::dot(glm::cross(c.rd - c.pivot, uD), c.axis);
  h.tDamper = -mp / md;
  return h;
}

} // namespace

TEST_CASE("A double wishbone with ball joints at the upright: the seven "
          "member forces against the statics written by hand",
          "[assembly][reactions]") {
  const Corner c;
  const glm::dvec3 damperAxis = glm::normalize(c.rd - c.df);
  Rig r;
  r.Body("frame",
         {{"ucaF", c.ucaF},
          {"ucaR", c.ucaR},
          {"lcaF", c.lcaF, c.lcaR - c.lcaF},
          {"lcaR", c.lcaR, c.lcaR - c.lcaF},
          {"tieIn", c.tieIn},
          {"pivot", c.pivot, c.axis},
          {"df", c.df}},
         true);
  r.Body("upright", {{"ubj", c.ubj}, {"lbj", c.lbj}, {"tieOut", c.tieOut}});
  r.Body("ucaF", {{"in", c.ucaF}, {"out", c.ubj}});
  r.Body("ucaR", {{"in", c.ucaR}, {"out", c.ubj}});
  r.Body("lca", {{"F", c.lcaF, c.lcaR - c.lcaF},
                 {"R", c.lcaR, c.lcaR - c.lcaF},
                 {"lbj", c.lbj},
                 {"pl", c.pl}});
  r.Body("tie", {{"in", c.tieIn}, {"out", c.tieOut}});
  r.Body("push", {{"low", c.pl}, {"up", c.rp}});
  r.Body("rocker", {{"pivot", c.pivot, c.axis}, {"rp", c.rp}, {"rd", c.rd}});
  r.Body("cylinder", {{"eye", c.df}, {"bore", c.df, damperAxis}});
  r.Body("rod", {{"bore", c.df, damperAxis}, {"eye", c.rd}});
  r.Join("uca front in", MateType::Ball, "frame", "ucaF", "ucaF", "in");
  r.Join("uca front out", MateType::Ball, "ucaF", "out", "upright", "ubj");
  r.Join("uca rear in", MateType::Ball, "frame", "ucaR", "ucaR", "in");
  r.Join("uca rear out", MateType::Ball, "ucaR", "out", "upright", "ubj");
  r.Join("lca front", MateType::Revolute, "frame", "lcaF", "lca", "F");
  r.Join("lca rear", MateType::Revolute, "frame", "lcaR", "lca", "R");
  r.Join("lbj", MateType::Ball, "lca", "lbj", "upright", "lbj");
  r.Join("tie in", MateType::Ball, "frame", "tieIn", "tie", "in");
  r.Join("tie out", MateType::Ball, "tie", "out", "upright", "tieOut");
  r.Join("push low", MateType::Ball, "lca", "pl", "push", "low");
  r.Join("push up", MateType::Ball, "push", "up", "rocker", "rp");
  r.Join("rocker", MateType::Revolute, "frame", "pivot", "rocker", "pivot");
  r.Join("damper frame", MateType::Ball, "frame", "df", "cylinder", "eye");
  r.Join("damper", MateType::Slider, "cylinder", "bore", "rod", "bore");
  r.Join("damper rocker", MateType::Ball, "rod", "eye", "rocker", "rd");
  r.SolveOk();

  const glm::dvec3 cases[] = {
      {0, 0, 3000}, {-1800, 0, 2600}, {0, 2200, 2900}, {900, -1400, 4100}};
  for (const glm::dvec3& tyre : cases) {
    INFO("tyre force " << tyre.x << ", " << tyre.y << ", " << tyre.z);
    reactions::Request req;
    req.loads.push_back(PointLoad(r.occ["upright"], c.patch, tyre));
    req.hold.push_back({r.mate["damper"]});
    const auto [p, s] = r.React(req);
    const HandCorner h = SolveByHand(c, tyre);
    const double tol = 1e-7 * glm::length(tyre);
    const auto on = [&](const char* m) { return s.joints[r.Row(p, m)]; };
    // A link in tension pulls the upright toward the frame.
    CheckVec(on("uca front out").forceN, h.tUf * Unit(c.ubj, c.ucaF), tol);
    CheckVec(on("uca rear out").forceN, h.tUr * Unit(c.ubj, c.ucaR), tol);
    CheckVec(on("lbj").forceN, h.lbj, tol);
    CheckVec(on("tie out").forceN, h.tTie * Unit(c.tieOut, c.tieIn), tol);
    // On the push rod from the lower arm: the rod's tension pulls the arm
    // toward the rocker, so the arm pulls it back.
    CheckVec(on("push low").forceN, -h.tPush * Unit(c.pl, c.rp), tol);
    // The damper's held force along its slide: its tension.
    CHECK_THAT(std::abs(on("damper").heldForceN.z),
               WithinAbs(std::abs(h.tDamper), tol));
    for (const char* m :
         {"uca front out", "uca rear out", "lbj", "tie out", "push low"})
      CHECK_FALSE(on(m).indeterminate);
    // Two pivots on one axis cannot split the arm's axial force: shared.
    CHECK(on("lca front").indeterminate);
    CHECK(on("lca rear").indeterminate);
    CHECK_FALSE(s.determinate);
    CheckBalance(s, glm::length(tyre));
  }
}

// ---------------------------------------------------------------------------
// Over-constrained, and inertial.
// ---------------------------------------------------------------------------

TEST_CASE("A plate on four fastened mates is indeterminate: the four are "
          "named and their forces sum to the load",
          "[assembly][reactions]") {
  Rig r;
  const glm::dvec3 corners[] = {
      {0, 0, 0}, {200, 0, 0}, {200, 120, 0}, {0, 120, 0}};
  std::vector<FrameAt> g, plate;
  for (int i = 0; i < 4; i++) {
    g.push_back({"c" + std::to_string(i), corners[i]});
    plate.push_back({"c" + std::to_string(i), corners[i]});
  }
  r.Body("base", g, true);
  r.Body("plate", plate);
  for (int i = 0; i < 4; i++)
    r.Join("bolt " + std::to_string(i), MateType::Fastened, "base",
           "c" + std::to_string(i), "plate", "c" + std::to_string(i));
  r.SolveOk();
  reactions::Request req;
  const glm::dvec3 F(120, -40, -900);
  req.loads.push_back(PointLoad(r.occ["plate"], {150, 30, 20}, F));
  const auto [p, s] = r.React(req);
  CHECK_FALSE(s.determinate);
  CHECK(s.sharedAmong.size() == 4);
  glm::dvec3 sum(0.0);
  for (int i = 0; i < 4; i++) {
    const reactions::JointReaction& j =
        s.joints[r.Row(p, "bolt " + std::to_string(i))];
    CHECK(j.indeterminate);
    sum += j.forceN;
  }
  CheckVec(sum, -F, 1e-9 * glm::length(F));
  CheckBalance(s, glm::length(F));
}

namespace {

// The least-norm answer of the WHOLE system in one matrix, by a different
// factorization than Solve's: what solving it block by block has to equal.
// Moments are weighed at `scale` about `centre`, as Solve weighs them.
std::vector<Eigen::VectorXd> WholeLeastNorm(const reactions::Problem& p) {
  glm::dvec3 centre(0.0);
  for (const reactions::Joint& j : p.joints)
    centre += j.pointMm;
  for (const reactions::Load& l : p.loads)
    centre += l.pointMm;
  centre /= static_cast<double>(p.joints.size() + p.loads.size());
  double scale = 1.0;
  for (const reactions::Joint& j : p.joints)
    scale = std::max(scale, glm::length(j.pointMm - centre));
  for (const reactions::Load& l : p.loads)
    scale = std::max(scale, glm::length(l.pointMm - centre));
  std::map<uint64_t, int> row;
  for (const reactions::Body& b : p.bodies)
    if (!b.ground)
      row.emplace(b.occurrence, static_cast<int>(row.size()));
  const int rows = 6 * static_cast<int>(row.size());
  const auto wrench = [&](Eigen::VectorXd& col, uint64_t occ, double sign,
                          glm::dvec3 f, glm::dvec3 m, glm::dvec3 at) {
    if (!row.count(occ))
      return;
    m += glm::cross(at - centre, f);
    for (int k = 0; k < 3; k++) {
      col(6 * row[occ] + k) += sign * f[k];
      col(6 * row[occ] + 3 + k) += sign * m[k] / scale;
    }
  };
  // Free: a revolute's turn, a ball's three; everything else fastened.
  const auto carries = [](const reactions::Joint& j, int c) {
    return !(j.type == MateType::Revolute && c == 5) &&
           !(j.type == MateType::Ball && c >= 3);
  };
  Eigen::MatrixXd A = Eigen::MatrixXd::Zero(rows, 6 * p.joints.size());
  for (size_t k = 0; k < p.joints.size(); k++)
    for (int c = 0; c < 6; c++) {
      const reactions::Joint& j = p.joints[k];
      if (!carries(j, c))
        continue;
      const glm::dvec3 axis = j.axes[c % 3];
      const glm::dvec3 f = c < 3 ? axis : glm::dvec3(0.0);
      const glm::dvec3 m = c < 3 ? glm::dvec3(0.0) : axis * scale;
      Eigen::VectorXd col = Eigen::VectorXd::Zero(rows);
      wrench(col, j.b, 1.0, f, m, j.pointMm);
      wrench(col, j.a, -1.0, f, m, j.pointMm);
      A.col(6 * k + c) = col;
    }
  Eigen::VectorXd rhs = Eigen::VectorXd::Zero(rows);
  for (const reactions::Load& l : p.loads)
    wrench(rhs, l.occurrence, -1.0, l.forceN, l.momentNmm, l.pointMm);
  Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd> cod(A);
  cod.setThreshold(1e-9);
  const Eigen::VectorXd x = cod.solve(rhs);
  std::vector<Eigen::VectorXd> out;
  for (size_t k = 0; k < p.joints.size(); k++) {
    const glm::dmat3& axes = p.joints[k].axes;
    glm::dvec3 f(0.0), m(0.0);
    for (int c = 0; c < 3; c++) {
      f += axes[c] * x(6 * k + c);
      m += axes[c] * x(6 * k + 3 + c) * scale;
    }
    Eigen::VectorXd both(6);
    both << f.x, f.y, f.z, m.x, m.y, m.z;
    out.push_back(both);
  }
  return out;
}

// A statics problem written straight down: body 0 is the ground.
struct Graph {
  reactions::Problem p;
  std::mt19937 rng{7};
  double Uniform(double lo, double hi) {
    return std::uniform_real_distribution<double>(lo, hi)(rng);
  }
  glm::dvec3 Point() {
    return {Uniform(-500, 500), Uniform(-500, 500), Uniform(-500, 500)};
  }
  void Bodies(int n) {
    for (int i = 0; i < n; i++) {
      reactions::Body b;
      b.occurrence = static_cast<uint64_t>(i) + 1;
      b.name = "body " + std::to_string(i);
      b.ground = i == 0;
      p.bodies.push_back(b);
    }
  }
  void Join(int a, int b, MateType type = MateType::Fastened) {
    reactions::Joint j;
    j.mate = p.joints.size() + 1;
    j.name = "mate " + std::to_string(j.mate);
    j.type = type;
    j.a = static_cast<uint64_t>(a) + 1;
    j.b = static_cast<uint64_t>(b) + 1;
    j.pointMm = Point();
    const glm::dvec3 z = glm::normalize(Point());
    const glm::dvec3 x = glm::normalize(glm::cross(z, Point()));
    j.axes = glm::dmat3(x, glm::cross(z, x), z);
    p.joints.push_back(j);
  }
  void Load(int body) {
    reactions::Load l;
    l.occurrence = static_cast<uint64_t>(body) + 1;
    l.pointMm = Point();
    l.forceN = Point();
    l.momentNmm = 100.0 * Point();
    p.loads.push_back(l);
  }
};

} // namespace

TEST_CASE("Solved block by block, the reactions are the whole system's "
          "least-norm ones",
          "[assembly][reactions]") {
  Graph g;
  g.Bodies(12);
  // A plate on four mates; from it a tree, a closed loop of revolutes and
  // welds, a loop on that loop's far body, and a second way to the ground.
  for (int i = 0; i < 4; i++)
    g.Join(0, 1);
  g.Join(1, 2);
  g.Join(3, 2); // against the walk: a is the far side
  g.Join(2, 4, MateType::Revolute);
  g.Join(4, 5);
  g.Join(5, 2);
  g.Join(5, 6);
  g.Join(6, 7, MateType::Ball);
  g.Join(7, 5);
  g.Join(7, 5);
  g.Join(1, 8);
  g.Join(8, 9, MateType::Revolute);
  g.Join(9, 0);
  // Apart from all that, on the ground by one mate, and one no load reaches.
  g.Join(0, 10);
  g.Join(11, 0);
  for (const int b : {3, 4, 6, 7, 8, 10})
    g.Load(b);
  const reactions::Solution s = reactions::Solve(g.p);
  const std::vector<Eigen::VectorXd> whole = WholeLeastNorm(g.p);
  double size = 0.0;
  for (const Eigen::VectorXd& w : whole)
    size = std::max(size, w.norm());
  for (size_t k = 0; k < g.p.joints.size(); k++) {
    INFO(g.p.joints[k].name);
    const glm::dvec3 f(whole[k](0), whole[k](1), whole[k](2));
    const glm::dvec3 m(whole[k](3), whole[k](4), whole[k](5));
    CHECK(glm::length(s.joints[k].forceN - f) < 1e-9 * size);
    CHECK(glm::length(s.joints[k].momentNmm - m) < 1e-9 * size);
  }
  // Which are shared: every loop's, and neither the tree's nor the single
  // mates between.
  const auto shared = [&](size_t mate) {
    return s.joints[mate - 1].indeterminate;
  };
  for (const size_t mate : {1, 2, 3, 4, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16})
    CHECK(shared(mate));
  for (const size_t mate : {5, 6, 17, 18})
    CHECK_FALSE(shared(mate));
  CHECK(s.joints[17].unloaded);
  CHECK(s.residualN < 1e-9 * size);
}

TEST_CASE("A free mate past a loop is refused by its name and its own load",
          "[assembly][reactions]") {
  Graph g;
  g.Bodies(5);
  g.Join(0, 1);
  g.Join(1, 2);
  g.Join(2, 0);
  g.Join(2, 3, MateType::Revolute); // free, and loaded beyond it
  g.Join(3, 4);
  g.Load(4);
  const reactions::Joint& pin = g.p.joints[3];
  const reactions::Load& l = g.p.loads[0];
  const double torque = std::abs(
      glm::dot(pin.axes[2],
               l.momentNmm + glm::cross(l.pointMm - pin.pointMm, l.forceN)));
  char want[64];
  std::snprintf(want, sizeof want, "with %.6g N*mm", torque);
  REQUIRE_THROWS_WITH(
      reactions::Solve(g.p),
      ContainsSubstring("mate 'mate 4' (revolute, id 4) turns") &&
          ContainsSubstring(want));
}

// A frame with ninety parts bolted and welded to it at several points each
// held run_study 3-4 s on the main thread: every mate is six unknowns, and
// one matrix of them all was factored whole
// (docs/assemblies/README.md#mate-reactions).
TEST_CASE("The reactions of a frame with a hundred parts on it cost "
          "milliseconds",
          "[assembly][reactions]") {
  Graph g;
  g.Bodies(100);
  g.Join(0, 1);
  for (int b = 2; b < 100; b++) {
    for (int k = 0; k < 5; k++)
      g.Join(b % 9 == 0 ? b - 1 : 1, b);
    g.Load(b);
  }
  REQUIRE(g.p.joints.size() == 491);
  const std::clock_t t0 = std::clock();
  const reactions::Solution s = reactions::Solve(g.p);
  const double cpu = double(std::clock() - t0) / CLOCKS_PER_SEC;
  INFO("CPU seconds: " << cpu);
  CHECK_COST(cpu < 0.5);
  CheckBalance(s, 1e5);
}

namespace {

std::unique_ptr<Document> SteelBlock() {
  static const SketchPlane kXY(PlaneType::XY);
  auto doc = std::make_unique<Document>();
  auto sk = std::make_unique<SketchFeature>("Sketch", kXY);
  sk->AddRectangle({0, 0}, {40, 40});
  doc->AddFeature(std::move(sk));
  const uint64_t sketchId = doc->GetFeature(0)->GetId();
  auto pad = std::make_unique<ExtrudeFeature>("Pad", sketchId, 30.0,
                                              ExtrudeMode::NewBody);
  pad->SetMaterial("steel");
  doc->AddFeature(std::move(pad));
  return doc;
}

} // namespace

TEST_CASE("acceleration_g and gravity load each moving part's mass at its "
          "centre of gravity",
          "[assembly][reactions]") {
  Rig r;
  r.Body("ground", {{"seat", {0, 0, 0}}}, true);
  r.Body("block", {{"seat", {0, 0, 0}}}, false, SteelBlock());
  r.Join("bolted", MateType::Fastened, "ground", "seat", "block", "seat");
  r.SolveOk();
  const assembly::AssemblyMass am =
      assembly::MassProperties(r.asmDoc, r.Parts());
  double m = 0.0;
  glm::dvec3 cog(0.0);
  for (const assembly::OccurrenceMass& om : am.occurrences)
    if (om.occurrenceId == r.occ["block"]) {
      REQUIRE(om.massKnown);
      m = om.massG / 1000.0;
      cog = om.centerOfMass;
    }
  REQUIRE(m > 0.0);
  CheckVec(cog, {20, 20, 15}, 1e-6);
  const double g = glm::length(conv::kGravity);

  reactions::Request req;
  req.accelerationG = {1.5, 0, 0};
  {
    const auto [p, s] = r.React(req);
    const reactions::JointReaction& j = s.joints[r.Row(p, "bolted")];
    // Braking at 1.5 g: the block's inertia pushes it -X; the bolt holds
    // it with m g 1.5 +X, at the lever arm its centre of gravity gives.
    const glm::dvec3 inertia = -m * g * glm::dvec3(1.5, 0, 0);
    CheckVec(j.forceN, -inertia, 1e-9);
    CheckVec(j.momentNmm, -glm::cross(cog, inertia), 1e-6);
  }
  reactions::Request weight;
  weight.gravity = true;
  const auto [p, s] = r.React(weight);
  CheckVec(s.joints[r.Row(p, "bolted")].forceN, {0, 0, m * g}, 1e-9);
  CheckBalance(s, m * g);

  // On a slider along X, the inertia does work on the slide: refused.
  Rig slide;
  slide.Body("ground", {{"seat", {0, 0, 0}, {1, 0, 0}}}, true);
  slide.Body("block", {{"seat", {0, 0, 0}, {1, 0, 0}}}, false, SteelBlock());
  slide.Join("rail", MateType::Slider, "ground", "seat", "block", "seat");
  slide.SolveOk();
  CHECK_THROWS_WITH(slide.React(req), ContainsSubstring("mate 'rail'"));
}

TEST_CASE("A gear relation carries torque between the mates it ties, by its "
          "ratio",
          "[assembly][reactions]") {
  // Two shafts on revolutes, geared 1:-2 (b turns -2 times a). A torque of
  // 100 N*mm on b is held at a: virtual work says 100 * 2 = 200 at a.
  Rig r;
  r.Body("case", {{"a", {0, 0, 0}}, {"b", {60, 0, 0}}}, true);
  r.Body("pinion", {{"a", {0, 0, 0}}});
  r.Body("wheel", {{"b", {60, 0, 0}}});
  r.Join("pinion shaft", MateType::Revolute, "case", "a", "pinion", "a");
  r.Join("wheel shaft", MateType::Revolute, "case", "b", "wheel", "b");
  Relation rel;
  rel.name = "mesh";
  rel.kind = RelationKind::Gear;
  rel.mateA = r.mate["pinion shaft"];
  rel.mateB = r.mate["wheel shaft"];
  rel.ratio = -2.0;
  r.asmDoc.AddRelation(rel);
  r.SolveOk();

  reactions::Request req;
  reactions::LoadSpec torque;
  torque.occurrence = r.occ["wheel"];
  torque.pointMm = glm::dvec3(60, 0, 0);
  torque.momentNmm = {0, 0, 100};
  req.loads.push_back(torque);
  // Unheld, the train turns: refused naming one of its mates.
  CHECK_THROWS_WITH(r.React(req), ContainsSubstring("shaft'"));
  req.hold.push_back({r.mate["pinion shaft"]});
  const auto [p, s] = r.React(req);
  // tau_a da + 100 db = 0, db = -2 da: tau_a = 200.
  CHECK_THAT(s.joints[r.Row(p, "pinion shaft")].heldMomentNmm.z,
             WithinAbs(200.0, 1e-6));
  // The relation takes the torque off the wheel's shaft, and puts the
  // pinion's share against the hold; the shafts' bearings carry no torque
  // of their own.
  CHECK_THAT(s.joints[r.Row(p, "wheel shaft")].relationMomentNmm.z,
             WithinAbs(-100.0, 1e-6));
  CHECK_THAT(s.joints[r.Row(p, "wheel shaft")].momentNmm.z,
             WithinAbs(0.0, 1e-6));
  CHECK_THAT(s.joints[r.Row(p, "pinion shaft")].relationMomentNmm.z,
             WithinAbs(-200.0, 1e-6));
  CheckBalance(s, 100.0);
}

TEST_CASE("A reaction request reads back as written and refuses what it does "
          "not know",
          "[assembly][reactions]") {
  const nlohmann::json j = nlohmann::json::parse(R"({
    "loads": [{"occurrence": 3, "point_mm": [1, 2, 3], "force_n": [0, 0, -10],
               "frame": "part", "name": "tyre"},
              {"occurrence": 4, "anchor": {"frame": 7},
               "moment_n_mm": [0, 0, 5]}],
    "gravity": true, "acceleration_g": [0, 1.4, 0], "hold": [{"mate": 9}]})");
  const reactions::Request r = reactions::ParseRequest(j);
  CHECK(r.loads.size() == 2);
  CHECK(r.loads[0].inPart);
  CHECK(r.loads[1].anchor.has_value());
  CHECK(reactions::ParseRequest(reactions::RequestJson(r)) == r);

  CHECK_THROWS_WITH(
      reactions::ParseRequest(nlohmann::json::parse(
          R"({"loads": [{"occurrence": 3, "point_mm": [0,0,0], "force": [1,0,0]}]})")),
      ContainsSubstring("unknown key 'force'") && ContainsSubstring("force_n"));
  CHECK_THROWS_WITH(reactions::ParseRequest(nlohmann::json::parse(
                        R"({"loads": [{"occurrence": 3, "point_mm": [0,0,0],
                            "force_n": [1,0,0], "frame": "world"}]})")),
                    ContainsSubstring("'assembly'"));
  CHECK_THROWS_WITH(
      reactions::ParseRequest(nlohmann::json::parse(R"({"hold": [{"mate": 1,
                        "dof": "rotation"}]})")),
      ContainsSubstring("unknown key 'dof'"));
}

TEST_CASE("A wrench carried into a mirrored placement's part reads as the "
          "part was modelled",
          "[assembly][reactions][mirror]") {
  // A placement turned a quarter about Z and moved; on its mirror image a
  // point and a force flip their y, and a moment (an axial vector) its x
  // and z.
  const glm::dmat4 world =
      glm::dmat4(glm::dvec4(0, 1, 0, 0), glm::dvec4(-1, 0, 0, 0),
                 glm::dvec4(0, 0, 1, 0), glm::dvec4(10, 20, 30, 1));
  const glm::dvec3 p(10 - 2, 20 + 1, 30 + 3); // local (1, 2, 3)
  const glm::dvec3 f(-5, 4, 6);               // local (4, 5, 6)
  const glm::dvec3 m(-8, 7, 9);               // local (7, 8, 9)
  const reactions::InPart plain = reactions::ToPart(world, false, p, f, m);
  CheckVec(plain.pointMm, {1, 2, 3}, 1e-12);
  CheckVec(plain.forceN, {4, 5, 6}, 1e-12);
  CheckVec(plain.momentNmm, {7, 8, 9}, 1e-12);
  const reactions::InPart mirrored = reactions::ToPart(world, true, p, f, m);
  CheckVec(mirrored.pointMm, {1, -2, 3}, 1e-12);
  CheckVec(mirrored.forceN, {4, -5, 6}, 1e-12);
  CheckVec(mirrored.momentNmm, {-7, 8, -9}, 1e-12);
}

// ---------------------------------------------------------------------------
// Reaction cases (docs/assemblies/README.md#reaction-cases).
// ---------------------------------------------------------------------------

TEST_CASE("A reaction case solves as its request does, where the assembly "
          "stands and at a motion study's sample",
          "[assembly][reactions][motion]") {
  Rig r;
  r.Body("ground", {{"pin", {0, 0, 0}}}, true);
  r.Body("lever", {{"pin", {0, 0, 0}}});
  r.Join("pin", MateType::Revolute, "ground", "pin", "lever", "pin");
  r.SolveOk();
  ReactionCase c;
  c.name = "hand";
  c.request.loads.push_back(
      PointLoad(r.occ["lever"], {60, 0, 0}, {0, -100, 0}));
  c.request.hold.push_back({r.mate["pin"]});
  const reactions::SolvedCase here =
      reactions::SolveCase(r.asmDoc, r.Parts(), nullptr, c, nullptr, nullptr);
  const int k = reactions::JointOf(here, r.mate["pin"]);
  REQUIRE(k >= 0);
  CHECK_THAT(here.solution.joints[k].heldMomentNmm.z, WithinAbs(6000.0, 1e-6));
  // Each side's wrench in its part's coordinates, opposite.
  const reactions::InPart onLever = reactions::OnSide(here, k, false);
  const reactions::InPart onGround = reactions::OnSide(here, k, true);
  CheckVec(onLever.forceN, {0, 100, 0}, 1e-9);
  CheckVec(onGround.forceN, {0, -100, 0}, 1e-9);
  CHECK(reactions::JointOf(here, 999) == -1);

  // At a motion study's sample: the lever turned 60 degrees, the torque
  // halves (the load turns with nothing: it is in the assembly's frame).
  MotionStudy study;
  study.driverMate = r.mate["pin"];
  study.driverDof = MateDof::Rotation;
  study.from = 0.0;
  study.to = glm::radians(60.0);
  study.samples = 3;
  study.checkClash = false;
  c.motionStudy = r.asmDoc.AddMotionStudy(study);
  const motion::Result run =
      motion::Run(r.asmDoc, r.Parts(), nullptr,
                  *r.asmDoc.FindMotionStudyById(c.motionStudy));
  REQUIRE(run.error.empty());
  c.sample = 2;
  const reactions::SolvedCase at =
      reactions::SolveCase(r.asmDoc, r.Parts(), nullptr, c, nullptr, &run);
  CHECK_THAT(
      at.solution.joints[reactions::JointOf(at, r.mate["pin"])].heldMomentNmm.z,
      WithinAbs(3000.0, 1e-6));
  // Refused: no run, a sample past it, a study gone.
  CHECK_THROWS_WITH(
      reactions::SolveCase(r.asmDoc, r.Parts(), nullptr, c, nullptr, nullptr),
      ContainsSubstring("run_motion_study first"));
  c.sample = 3;
  CHECK_THROWS_WITH(
      reactions::SolveCase(r.asmDoc, r.Parts(), nullptr, c, nullptr, &run),
      ContainsSubstring("whose run has 3"));
  c.motionStudy = 999;
  CHECK_THROWS_WITH(
      reactions::SolveCase(r.asmDoc, r.Parts(), nullptr, c, nullptr, &run),
      ContainsSubstring("no longer has"));
}

TEST_CASE("A weld's joint point is where the weld is, not where its "
          "connector stands",
          "[assembly][reactions]") {
  // A tab welded on top of a fixed bar and pressed at the middle of its
  // top. A joint's connector stands on the face where the part's origin
  // projects onto it -- the tab's corner -- but the weld runs round the
  // tab's foot: its joint point is the middle of those toe lines, so the
  // press passes straight through it, with no moment.
  Rig r;
  auto bar = std::make_unique<Document>();
  bar->AddFeature(
      std::make_unique<BoxFeature>("Bar", glm::dvec3(0.0), 100.0, 20.0, 20.0));
  auto tab = std::make_unique<Document>();
  tab->AddFeature(
      std::make_unique<BoxFeature>("Tab", glm::dvec3(0.0), 20.0, 20.0, 5.0));
  r.Body("bar", {}, true, std::move(bar));
  r.Body("tab", {}, false, std::move(tab));
  r.asmDoc.FindById(r.occ["tab"])->position = {40, 0, 20};
  const auto facing = [](const Document& doc, const glm::dvec3& dir) {
    const Body& b = doc.GetBodies().front();
    for (const auto& [index, name] : b.elementMap.names) {
      glm::dvec3 c(0.0), n(0.0), u(0.0);
      if (b.shape.FacePlane(index, c, n, u) && glm::dot(n, dir) > 0.999)
        return ElementRef{b.createdBy, name};
    }
    return ElementRef{};
  };
  Mate weld;
  weld.name = "weld";
  weld.joint = MateJoint{JointKind::Weld, std::nullopt};
  weld.a.occurrenceId = r.occ["bar"];
  weld.a.anchor.face = facing(*r.parts[0], {0, 0, 1});
  weld.b.occurrenceId = r.occ["tab"];
  weld.b.anchor.face = facing(*r.parts[1], {0, 0, -1});
  REQUIRE(!weld.a.anchor.face.name.empty());
  REQUIRE(!weld.b.anchor.face.name.empty());
  r.mate["weld"] = r.asmDoc.AddMate(weld);

  reactions::Request req;
  req.loads.push_back(PointLoad(r.occ["tab"], {10, 10, 5}, {0, 0, -100}));
  const auto [p, s] = r.React(req);
  const size_t k = r.Row(p, "weld");
  CheckVec(p.joints[k].pointMm, {50, 10, 20}, 1e-6);
  CheckVec(s.joints[k].forceN, {0, 0, 100}, 1e-9);
  CheckVec(s.joints[k].momentNmm, {0, 0, 0}, 1e-6);
  CheckBalance(s, 100.0);
}

namespace {
// A case solved the way the app solves it: under its configuration
// (UnderConfiguration's copy when that is not the active one).
reactions::SolvedCase SolveUnder(const Rig& r, const ReactionCase& c,
                                 const motion::Result* run) {
  const std::unique_ptr<AssemblyDocument> copy = reactions::UnderConfiguration(
      r.asmDoc, reactions::CaseConfiguration(r.asmDoc, c), r.Parts(), nullptr,
      c.motionStudy == 0);
  return reactions::SolveCase(copy ? *copy : r.asmDoc, r.Parts(), nullptr, c,
                              nullptr, run);
}
} // namespace

TEST_CASE("A reaction case is solved under its configuration: the mates it "
          "takes out carry nothing, whichever is active",
          "[assembly][reactions][motion]") {
  // The lever on its pin and strut (40 N and 60 N under 100 N at x = 60),
  // and a brace fastening its end to the ground beside them: the
  // idealisation a kinematic model keeps beside the hardware. With the
  // brace in, the statics share the load by least norm; the case's
  // configuration takes it out, and the closed form is back.
  Rig r;
  r.Body("ground",
         {{"pin", {0, 0, 0}}, {"foot", {100, -50, 0}}, {"end", {100, 0, 0}}},
         true);
  r.Body("lever", {{"pin", {0, 0, 0}}, {"end", {100, 0, 0}}});
  r.Body("strut", {{"top", {100, 0, 0}}, {"bottom", {100, -50, 0}}});
  r.Join("pin", MateType::Revolute, "ground", "pin", "lever", "pin");
  r.Join("end", MateType::Ball, "lever", "end", "strut", "top");
  r.Join("foot", MateType::Ball, "ground", "foot", "strut", "bottom");
  r.Join("brace", MateType::Fastened, "ground", "end", "lever", "end");
  r.SolveOk();
  Configuration& path = r.asmDoc.AddConfiguration("load path");
  path.suppressedMates = {r.mate["brace"]};
  const uint64_t loadPath = path.id;
  Configuration& turns = r.asmDoc.AddConfiguration("turns");
  turns.suppressedMates = {r.mate["brace"], r.mate["end"], r.mate["foot"]};
  const uint64_t turning = turns.id;

  ReactionCase c;
  c.name = "press";
  c.request.loads.push_back(
      PointLoad(r.occ["lever"], {60, 0, 0}, {0, -100, 0}));
  const auto pinForce = [&](const reactions::SolvedCase& s) {
    return s.solution.joints[reactions::JointOf(s, r.mate["pin"])].forceN;
  };
  // Unset, where it stands: the active configuration, the base, braced.
  REQUIRE(r.asmDoc.ActiveConfiguration() == 0);
  const reactions::SolvedCase braced = SolveUnder(r, c, nullptr);
  CHECK_FALSE(braced.solution.determinate);
  // Under the load path: the strut's 60 N and the pin's 40 N, determinate,
  // and the brace is not in the statics at all.
  c.configuration = loadPath;
  CHECK(reactions::CaseConfiguration(r.asmDoc, c) == loadPath);
  const reactions::SolvedCase held = SolveUnder(r, c, nullptr);
  CHECK(held.solution.determinate);
  CheckVec(pinForce(held), {0, 40, 0}, 1e-9);
  CheckVec(
      held.solution.joints[reactions::JointOf(held, r.mate["foot"])].forceN,
      {0, 60, 0}, 1e-9);
  CHECK(reactions::JointOf(held, r.mate["brace"]) == -1);
  // The same whichever configuration the tab has active.
  r.asmDoc.SetActiveConfigurationRaw(turning);
  CheckVec(pinForce(SolveUnder(r, c, nullptr)), {0, 40, 0}, 1e-9);
  // ...and the base named is the base, braced, though another is active.
  c.configuration = 0;
  CHECK_FALSE(SolveUnder(r, c, nullptr).solution.determinate);
  r.asmDoc.SetActiveConfigurationRaw(0);

  // At a motion sample the case is solved under the configuration the study
  // ran under, not the active one: the lever turned 60 degrees on its pin
  // alone, held there, carries half its torque (3000 N*mm). Under the
  // active base the strut and the brace would hold it instead.
  MotionStudy study;
  study.driverMate = r.mate["pin"];
  study.driverDof = MateDof::Rotation;
  study.from = 0.0;
  study.to = glm::radians(60.0);
  study.samples = 3;
  study.checkClash = false;
  study.configuration = turning;
  ReactionCase atRun;
  atRun.name = "held turned";
  atRun.request.loads.push_back(
      PointLoad(r.occ["lever"], {60, 0, 0}, {0, -100, 0}));
  atRun.request.hold.push_back({r.mate["pin"]});
  atRun.motionStudy = r.asmDoc.AddMotionStudy(study);
  atRun.sample = 2;
  const motion::Result run =
      motion::Run(r.asmDoc, r.Parts(), nullptr,
                  *r.asmDoc.FindMotionStudyById(atRun.motionStudy));
  REQUIRE(run.error.empty());
  CHECK(reactions::CaseConfiguration(r.asmDoc, atRun) == turning);
  const reactions::SolvedCase turned = SolveUnder(r, atRun, &run);
  CHECK_THAT(turned.solution.joints[reactions::JointOf(turned, r.mate["pin"])]
                 .heldMomentNmm.z,
             WithinAbs(3000.0, 1e-6));
  CHECK(reactions::JointOf(turned, r.mate["end"]) == -1);

  // Refused: a configuration the assembly does not have, naming those it
  // has; a hold on a mate the configuration takes out.
  c.configuration = 999;
  CHECK_THROWS_WITH(SolveUnder(r, c, nullptr),
                    ContainsSubstring("does not have") &&
                        ContainsSubstring("load path") &&
                        ContainsSubstring("0 = the base"));
  c.configuration = loadPath;
  c.request.hold.push_back({r.mate["brace"]});
  CHECK_THROWS_WITH(SolveUnder(r, c, nullptr),
                    ContainsSubstring("has no free degree"));
  c.request.hold = {{r.mate["pin"]}};
  c.configuration = turning;
  c.request.hold.push_back({r.mate["foot"]});
  CHECK_THROWS_WITH(SolveUnder(r, c, nullptr),
                    ContainsSubstring("suppressed in the configuration it is "
                                      "solved under"));
}

TEST_CASE("A reaction case reads back as written and refuses what it does "
          "not know",
          "[assembly][reactions][golden]") {
  namespace fs = std::filesystem;
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "v285-reaction-cases.json";
  fs::path expectPath = golden;
  expectPath.replace_extension(".expect.json");
  nlohmann::json expect;
  std::ifstream(expectPath) >> expect;
  auto loaded = DocumentIO::LoadAssembly(golden.string());
  REQUIRE(loaded.has_value());
  const std::vector<ReactionCase>& cases = (*loaded)->GetReactionCases();
  REQUIRE(cases.size() == expect.at("reaction_cases").size());
  for (size_t i = 0; i < cases.size(); i++) {
    const nlohmann::json& e = expect.at("reaction_cases").at(i);
    CHECK(cases[i].id == e.at("id").get<uint64_t>());
    CHECK(cases[i].name == e.at("name").get<std::string>());
    CHECK(cases[i].request.loads.size() == e.at("loads").get<size_t>());
    CHECK(cases[i].request.gravity == e.at("gravity").get<bool>());
    std::vector<uint64_t> hold;
    for (const reactions::HoldSpec& h : cases[i].request.hold)
      hold.push_back(h.mate);
    CHECK(hold == e.at("hold").get<std::vector<uint64_t>>());
    CHECK(cases[i].motionStudy == e.at("motion_study").get<uint64_t>());
    CHECK(cases[i].sample == e.at("sample").get<size_t>());
    CHECK(DocumentIO::ReactionCaseFromJson(
              DocumentIO::ReactionCaseToJson(cases[i])) == cases[i]);
  }
  // A new case takes an id past the loaded ones.
  CHECK((*loaded)->AddReactionCase(ReactionCase{.name = "next"}) > 4);

  const auto refusal = [](const char* text) {
    try {
      (void)DocumentIO::ReactionCaseFromJson(nlohmann::json::parse(text));
    } catch (const std::exception& e) {
      return std::string(e.what());
    }
    return std::string();
  };
  CHECK_THAT(refusal(R"({"id": 1, "name": "a", "graviy": true})"),
             ContainsSubstring("unknown reaction case key 'graviy'") &&
                 ContainsSubstring("gravity"));
  CHECK_THAT(refusal(R"({"id": 1, "name": ""})"),
             ContainsSubstring("has no name"));
  CHECK_THAT(refusal(R"({"id": 1, "name": "a", "motion_study": 2})"),
             ContainsSubstring("go together"));
  CHECK_THAT(
      refusal(R"({"id": 1, "name": "a", "motion_study": 0, "sample": 0})"),
      ContainsSubstring("not 0"));
  CHECK_THAT(refusal(R"({"id": 1, "name": "a", "hold": [{"mate": 1,
                        "dof": "x"}]})"),
             ContainsSubstring("reaction case 'a'") &&
                 ContainsSubstring("unknown key 'dof'"));
}

TEST_CASE("A study's reaction and spread loads refuse what they do not take",
          "[fem][reactions][golden]") {
  // Each a study as the file holds it, with one load changed.
  const auto refusal = [](const char* model, const char* load) {
    nlohmann::json j = {
        {"id", 10},
        {"name", "S"},
        {"type", "Study"},
        {"mesh_size", 4.0},
        {"loads", nlohmann::json::array({nlohmann::json::parse(load)})}};
    if (std::string(model) == "beam")
      j["model"] = "beam";
    try {
      (void)DocumentIO::StudyFromJson(j);
    } catch (const std::exception& e) {
      return std::string(e.what());
    }
    return std::string();
  };
  const char* reaction =
      R"({"id": 1, "type": "mate_reaction", "magnitude": 0.0,
          "assembly": 3, "reaction_case": 7, "mate": 5)";
  const auto with = [&](const char* rest) {
    static std::string s;
    s = std::string(reaction) + rest;
    return s.c_str();
  };
  CHECK(refusal("solid", with("}")).empty());
  CHECK(refusal("beam", with("}")).empty());
  CHECK_THAT(refusal("solid", with(R"(, "side": "c"})")),
             ContainsSubstring("side is 'a' or 'b'"));
  CHECK_THAT(refusal("solid", with(R"(, "force_n": [1, 0, 0]})")),
             ContainsSubstring("force_n is a spread load's"));
  CHECK_THAT(refusal("solid", R"({"id": 1, "type": "mate_reaction",
                                  "magnitude": 0.0, "assembly": 3,
                                  "mate": 5})"),
             ContainsSubstring("names its reaction_case"));
  CHECK_THAT(refusal("beam", with(R"(, "points_mm": [[0, 0, 0]]})")),
             ContainsSubstring("takes no point, joint or face"));
  CHECK_THAT(refusal("solid", R"({"id": 1, "type": "force", "magnitude": 1.0,
                                  "direction": [1, 0, 0], "mate": 5,
                                  "face": {"feature_id": 1,
                                           "element": "f"}})"),
             ContainsSubstring("mate is a mate_reaction load's"));
  CHECK_THAT(refusal("solid", R"({"id": 1, "type": "pressure",
                                  "magnitude": 1.0, "moment_n_mm": [1, 0, 0],
                                  "face": {"feature_id": 1,
                                           "element": "f"}})"),
             ContainsSubstring("moment_n_mm is a remote or a spread load's"));
  const char* spread =
      R"({"id": 1, "type": "spread", "magnitude": 0.0,
          "points_mm": [[0, 0, 0], [100, 0, 0], [0, 100, 0]])";
  const auto spreadWith = [&](const char* rest) {
    static std::string s;
    s = std::string(spread) + rest;
    return s.c_str();
  };
  CHECK(refusal("beam", spreadWith(R"(, "point_mm": [10, 10, 10],
                                    "force_n": [0, 0, -1]})"))
            .empty());
  CHECK_THAT(refusal("beam", spreadWith(R"(, "force_n": [0, 0, -1]})")),
             ContainsSubstring("needs point_mm and force_n"));
  CHECK_THAT(refusal("beam", spreadWith(R"(, "point_mm": [10, 10, 10],
                                          "force_n": [0, 0, -1],
                                          "point_mm_expr": ["a", "b"]})")),
             ContainsSubstring("point_mm_expr is three texts"));
  CHECK_THAT(refusal("solid", R"({"id": 1, "type": "spread",
                                  "magnitude": 0.0, "point_mm": [0, 0, 0],
                                  "force_n": [0, 0, -1],
                                  "face": {"feature_id": 1,
                                           "element": "f"}})"),
             ContainsSubstring("beam"));
}

// ---------------------------------------------------------------------------
// Inertia at a driver speed and the run's worst instant
// (docs/assemblies/README.md#inertia-at-a-driver-speed, #worst-cases).
// ---------------------------------------------------------------------------

namespace {

// A mass item riding on an occurrence at a point of its part, with its own
// inertia about that point (part axes), or none: a point mass.
void Weigh(Rig& r, const std::string& on, double g, glm::dvec3 at,
           std::optional<glm::dmat3> inertia = std::nullopt) {
  MassItem item;
  item.name = on + " mass";
  item.massG = g;
  item.basis = MassBasis::Measured;
  item.place = MassItem::Place::On;
  item.occurrence = {r.occ.at(on)};
  item.positionMm = at;
  item.inertiaGmm2 = inertia;
  REQUIRE(MassItemRefusal(item).empty());
  r.asmDoc.AddMassItem(item);
}

// A slider-crank, crank r and rod l, its slide along X through the crank's
// axis: drawn at top dead centre (the crank along +X).
struct SliderCrank {
  double r, l;
  double piston = 500.0, rod = 300.0; // g
  double rodInertia = 0.0;            // g mm^2 about its centre, Z
  Rig rig;
  explicit SliderCrank(double r_ = 40.0, double l_ = 160.0) : r(r_), l(l_) {
    const glm::dvec3 O(0, 0, 0), A(r, 0, 0), P(r + l, 0, 0);
    rodInertia = rod * l * l / 12.0;
    rig.Body("ground", {{"O", O}, {"rail", P, {1, 0, 0}}}, true);
    rig.Body("crank", {{"O", O}, {"A", A}});
    rig.Body("rod", {{"A", A}, {"P", P}});
    rig.Body("piston", {{"P", P}, {"rail", P, {1, 0, 0}}});
    rig.Join("crank pivot", MateType::Revolute, "ground", "O", "crank", "O");
    rig.Join("crank pin", MateType::Revolute, "crank", "A", "rod", "A");
    rig.Join("wrist pin", MateType::Revolute, "rod", "P", "piston", "P");
    rig.Join("rail", MateType::Slider, "ground", "rail", "piston", "rail");
    Weigh(rig, "piston", piston, P);
    Weigh(rig, "rod", rod, (A + P) * 0.5,
          glm::dmat3(rodInertia, 0, 0, 0, rodInertia, 0, 0, 0, rodInertia));
    rig.SolveOk();
  }
  // The closed form at crank angle t: the piston's x, the rod's centre and
  // its angle.
  double X(double t) const {
    return r * std::cos(t) +
           std::sqrt(l * l - r * r * std::sin(t) * std::sin(t));
  }
  glm::dvec2 RodCentre(double t) const {
    return 0.5 * (glm::dvec2(r * std::cos(t), r * std::sin(t)) +
                  glm::dvec2(X(t), 0.0));
  }
  double RodAngle(double t) const {
    return std::atan2(-r * std::sin(t), X(t) - r * std::cos(t));
  }
  // A full turn at `n` samples, the run ending where it started.
  motion::Result Turn(int n, uint64_t* studyId = nullptr) {
    MotionStudy study;
    study.name = "turn";
    study.driverMate = rig.mate["crank pivot"];
    study.driverDof = MateDof::Rotation;
    study.from = 0.0;
    study.to = 2.0 * M_PI;
    study.samples = n;
    study.checkClash = false;
    const uint64_t id = rig.asmDoc.AddMotionStudy(study);
    if (studyId != nullptr)
      *studyId = id;
    motion::Result run = motion::Run(rig.asmDoc, rig.Parts(), nullptr,
                                     *rig.asmDoc.FindMotionStudyById(id));
    REQUIRE(run.error.empty());
    REQUIRE(run.samples.size() == static_cast<size_t>(n));
    for (const motion::Sample& s : run.samples)
      REQUIRE(s.solved);
    return run;
  }
};

// A first and a second derivative of the closed form, by a fine central
// difference (the closed form is smooth; this is not what is under test).
template <class F> auto D1(F f, double t, double h = 1e-4) {
  return (f(t + h) - f(t - h)) / (2.0 * h);
}
template <class F> auto D2(F f, double t, double h = 1e-4) {
  return (f(t + h) - 2.0 * f(t) + f(t - h)) / (h * h);
}

} // namespace

TEST_CASE("A slider-crank at speed: the piston's inertia against the closed "
          "form and the crank's torque against the rate of kinetic energy",
          "[assembly][reactions][motion]") {
  SliderCrank sc;
  const motion::Result run = sc.Turn(145);
  const double rpm = 3000.0, w = rpm * 2.0 * M_PI / 60.0;
  reactions::Request req;
  req.speedRpm = rpm;
  req.hold.push_back({sc.rig.mate["crank pivot"]});
  const reactions::Prepared prep = sc.rig.Prepare(req);
  CHECK_THAT(prep.speed, WithinAbs(w, 1e-12));

  // m r w^2, the scale of everything here, in N.
  const double peak = sc.piston * 1e-6 * sc.r * w * w;
  const double peakT = peak * sc.r * 2.0;
  for (size_t i = 0; i < run.samples.size(); i++) {
    const double t = run.samples[i].value;
    INFO("sample " << i << " at " << glm::degrees(t) << " deg");
    const reactions::Problem pr = reactions::AtSample(prep, run, i);
    const reactions::Solution s = reactions::Solve(pr);
    CHECK(s.residualN < 1e-6 * peak);
    // The rod pushes the piston with what accelerates it: m x'' w^2 along
    // the slide, the slide carrying none along itself.
    const auto x = [&](double u) { return sc.X(u); };
    const double want = sc.piston * 1e-6 * D2(x, t) * w * w;
    const glm::dvec3 onPiston = s.joints[sc.rig.Row(pr, "wrist pin")].forceN +
                                s.joints[sc.rig.Row(pr, "rail")].forceN;
    CHECK_THAT(onPiston.x, WithinAbs(want, 2e-3 * peak));
    // ...which is the textbook m r w^2 (cos t + (r/l) cos 2t), short of the
    // series' later terms ((r/l)^3 of it).
    const double series =
        -peak * (std::cos(t) + sc.r / sc.l * std::cos(2.0 * t));
    CHECK_THAT(onPiston.x, WithinAbs(series, 0.02 * peak));
    // The hold puts in what the parts' kinetic energy gains:
    // tau = sum m c' . c'' w^2 + I phi' phi'' w^2 (N*mm).
    const auto rc = [&](double u) { return sc.RodCentre(u); };
    const auto phi = [&](double u) { return sc.RodAngle(u); };
    const double tau = (sc.piston * D1(x, t) * D2(x, t) +
                        sc.rod * glm::dot(D1(rc, t), D2(rc, t)) +
                        sc.rodInertia * D1(phi, t) * D2(phi, t)) *
                       w * w * 1e-6;
    CHECK_THAT(s.joints[sc.rig.Row(pr, "crank pivot")].heldMomentNmm.z,
               WithinAbs(tau, 3e-3 * peakT));
    // Each moving body's share is answered: the piston's is -m a.
    for (const reactions::Inertial& in : pr.inertia)
      if (in.occurrence == sc.rig.occ["piston"])
        CHECK_THAT(in.forceN.x, WithinAbs(-want, 2e-3 * peak));
  }

  // Unheld, the inertia turns the linkage: the statics refuses it (a case
  // refuses it sooner, naming the driver: CheckSpeed).
  reactions::Request free = req;
  free.hold.clear();
  const reactions::Prepared freePrep = sc.rig.Prepare(free);
  CHECK_THROWS_WITH(reactions::Solve(reactions::AtSample(freePrep, run, 10)),
                    ContainsSubstring("free degree of freedom"));
}

TEST_CASE("A disc spinning on a revolute: balanced it carries nothing, "
          "off-centre m e w^2 turning with it, tilted its gyroscopic moment",
          "[assembly][reactions][motion]") {
  const double m = 1000.0, Id = 2.0e5, Ia = 4.0e5; // g, g mm^2
  const double rpm = 600.0, w = rpm * 2.0 * M_PI / 60.0;
  const auto spin = [&](double e, double tilt) {
    Rig r;
    r.Body("ground", {{"shaft", {0, 0, 0}}}, true);
    r.Body("disc", {{"shaft", {0, 0, 0}}});
    r.Join("shaft", MateType::Revolute, "ground", "shaft", "disc", "shaft");
    const glm::dmat3 rot(glm::rotate(glm::dmat4(1.0), tilt, {1, 0, 0}));
    Weigh(r, "disc", m, {e, 0, 0},
          rot * glm::dmat3(Id, 0, 0, 0, Id, 0, 0, 0, Ia) * glm::transpose(rot));
    r.SolveOk();
    MotionStudy study;
    study.driverMate = r.mate["shaft"];
    study.from = 0.0;
    study.to = 2.0 * M_PI;
    study.samples = 73;
    study.checkClash = false;
    const motion::Result run = motion::Run(r.asmDoc, r.Parts(), nullptr, study);
    REQUIRE(run.error.empty());
    reactions::Request req;
    req.speedRpm = rpm;
    req.hold.push_back({r.mate["shaft"]});
    const reactions::Prepared prep = r.Prepare(req);
    std::vector<std::pair<double, reactions::JointReaction>> out;
    for (size_t i = 0; i < run.samples.size(); i++) {
      const reactions::Problem pr = reactions::AtSample(prep, run, i);
      out.push_back({run.samples[i].value,
                     reactions::Solve(pr).joints[r.Row(pr, "shaft")]});
    }
    return out;
  };
  for (const auto& [t, j] : spin(0.0, 0.0)) {
    CHECK(glm::length(j.forceN) < 1e-9);
    CHECK(glm::length(j.momentNmm) < 1e-6);
    CHECK(std::abs(j.heldMomentNmm.z) < 1e-6);
  }
  // Off-centre by e: the shaft pulls it in, m e w^2 toward the axis.
  const double e = 2.0, pull = m * 1e-6 * e * w * w;
  for (const auto& [t, j] : spin(e, 0.0)) {
    INFO("at " << glm::degrees(t) << " deg");
    CheckVec(j.forceN, -pull * glm::dvec3(std::cos(t), std::sin(t), 0.0),
             2e-3 * pull);
    CHECK(std::abs(j.heldMomentNmm.z) < 1e-3 * pull);
  }
  // Tilted by b on its shaft: w^2 (Ia - Id) sin b cos b about an axis
  // across it, turning with it.
  const double b = glm::radians(10.0);
  const double gyro = w * w * (Ia - Id) * std::sin(b) * std::cos(b) * 1e-6;
  for (const auto& [t, j] : spin(0.0, b)) {
    INFO("at " << glm::degrees(t) << " deg");
    CHECK(glm::length(j.forceN) < 1e-9);
    CHECK_THAT(glm::length(j.momentNmm), WithinAbs(gyro, 2e-3 * gyro));
    CHECK(std::abs(j.momentNmm.z) < 1e-6 * gyro);
  }
}

TEST_CASE("A worst case stands where the run's worst is, per quantity, and "
          "moves when the mechanism does",
          "[assembly][reactions][motion]") {
  const auto chosen = [](SliderCrank& sc, reactions::Quantity q,
                         const char* mate = "rail") {
    uint64_t studyId = 0;
    const motion::Result run = sc.Turn(145, &studyId);
    ReactionCase c;
    c.name = "worst";
    c.request.speedRpm = 3000.0;
    c.request.hold.push_back({sc.rig.mate["crank pivot"]});
    c.motionStudy = studyId;
    c.worst = ReactionCase::Worst{sc.rig.mate[mate], q};
    const assembly::AssemblyMass mass =
        assembly::MassProperties(sc.rig.asmDoc, sc.rig.Parts());
    const reactions::SolvedCase solved = reactions::SolveCase(
        sc.rig.asmDoc, sc.rig.Parts(), nullptr, c, &mass, &run);
    // What mate_reactions {study} reads: every sample, the largest.
    const reactions::Prepared prep = sc.rig.Prepare(c.request);
    size_t best = 0;
    double most = -1.0;
    for (size_t i = 0; i < run.samples.size(); i++) {
      const reactions::Problem pr = reactions::AtSample(prep, run, i);
      const reactions::Solution s = reactions::Solve(pr);
      const size_t k = sc.rig.Row(pr, mate);
      const double v = reactions::QuantityOf(pr.joints[k], s.joints[k], q);
      if (v > most * (1.0 + 1e-9) + 1e-12) {
        most = v;
        best = i;
      }
    }
    REQUIRE(solved.sample.has_value());
    CHECK(*solved.sample == best);
    CHECK(solved.driver == run.samples[best].value);
    const reactions::WorstAt at =
        reactions::WorstSample(prep, run, sc.rig.mate[mate], q);
    CHECK(at.sample == best);
    CHECK_THAT(at.value, WithinAbs(most, 1e-9 * most));
    return best;
  };
  // The piston's side thrust peaks where the rod leans most against the
  // piston's inertia; its moment about the rail elsewhere.
  SliderCrank shortCrank(40.0, 160.0);
  const size_t side = chosen(shortCrank, reactions::Quantity::Force);
  CHECK(side != 0);
  // A longer crank on the same rod moves the instant.
  SliderCrank longCrank(60.0, 160.0);
  CHECK(chosen(longCrank, reactions::Quantity::Force) != side);
  // At the wrist pin the force and the shear (across the pin's Z) are the
  // same push, so they peak at the same instant: top dead centre.
  SliderCrank pin(40.0, 160.0);
  CHECK(chosen(pin, reactions::Quantity::Shear, "wrist pin") ==
        chosen(pin, reactions::Quantity::Force, "wrist pin"));
}

TEST_CASE("Inertia at speed and worst cases refuse what they cannot answer",
          "[assembly][reactions][motion]") {
  SliderCrank sc;
  uint64_t studyId = 0;
  motion::Result run = sc.Turn(73, &studyId);
  ReactionCase c;
  c.name = "at speed";
  c.request.speedRpm = 3000.0;
  c.request.hold.push_back({sc.rig.mate["crank pivot"]});
  const auto mass = assembly::MassProperties(sc.rig.asmDoc, sc.rig.Parts());
  const auto solveMass = [&](const ReactionCase& rc, const motion::Result* rn) {
    return reactions::SolveCase(sc.rig.asmDoc, sc.rig.Parts(), nullptr, rc,
                                &mass, rn);
  };
  // A speed where the assembly stands: nothing moves.
  CHECK_THROWS_WITH(solveMass(c, &run), ContainsSubstring("stands at a motion "
                                                          "study"));
  c.motionStudy = studyId;
  c.sample = 5;
  CHECK_NOTHROW(solveMass(c, &run));
  // The unit the study's driver is not in.
  ReactionCase wrong = c;
  wrong.request.speedRpm.reset();
  wrong.request.speedMmS = 100.0;
  CHECK_THROWS_WITH(solveMass(wrong, &run),
                    ContainsSubstring("speed_rpm, not speed_mm_s"));
  // An unheld driver: the inertia turns it.
  ReactionCase unheld = c;
  unheld.request.hold.clear();
  CHECK_THROWS_WITH(solveMass(unheld, &run),
                    ContainsSubstring("mate 'crank pivot'") &&
                        ContainsSubstring("hold: [{mate:"));
  // A neighbour across a branch jump, a neighbour the run did not solve.
  motion::Result jumped = run;
  jumped.samples[6].branchJump = motion::Sample::BranchJump{};
  jumped.samples[6].branchJump->name = "crank pin";
  CHECK_THROWS_WITH(solveMass(c, &jumped), ContainsSubstring("jumped branch") &&
                                               ContainsSubstring("sample 6"));
  motion::Result unsolved = run;
  unsolved.samples[4].solved = false;
  CHECK_THROWS_WITH(solveMass(c, &unsolved),
                    ContainsSubstring("neighbouring sample 4"));
  // A worst case reads every sample: an unsolved one anywhere refuses it.
  ReactionCase worst = c;
  worst.worst =
      ReactionCase::Worst{sc.rig.mate["wrist pin"], reactions::Quantity::Force};
  CHECK_NOTHROW(solveMass(worst, &run));
  unsolved.samples[4].solved = true;
  unsolved.samples[40].solved = false;
  CHECK_THROWS_WITH(solveMass(worst, &unsolved),
                    ContainsSubstring("sample 40") &&
                        ContainsSubstring("worst of the run could be there"));
  // `hold` on a mate not held; a mate the statics does not have.
  worst.worst->quantity = reactions::Quantity::Hold;
  CHECK_THROWS_WITH(solveMass(worst, &run), ContainsSubstring("not held"));
  worst.worst = ReactionCase::Worst{999, reactions::Quantity::Force};
  CHECK_THROWS_WITH(solveMass(worst, &run),
                    ContainsSubstring("carries nothing the statics"));
  // An unknown quantity, named against the words there are.
  CHECK_THROWS_WITH(reactions::ParseQuantity("torq"),
                    ContainsSubstring("force, shear, axial, moment, bending, "
                                      "torque, hold") &&
                        ContainsSubstring("'torq'"));
  CHECK(reactions::ParseQuantity("bending") == reactions::Quantity::Bending);
  // Both speeds; a speed of nothing.
  CHECK_THROWS_WITH(reactions::ParseRequest(nlohmann::json::parse(
                        R"({"speed_rpm": 10, "speed_mm_s": 5})")),
                    ContainsSubstring("not both"));
  CHECK_THROWS_WITH(
      reactions::ParseRequest(nlohmann::json::parse(R"({"speed_rpm": 0})")),
      ContainsSubstring("above 0"));
}

TEST_CASE("A case's configuration reads back as written",
          "[assembly][reactions][golden]") {
  namespace fs = std::filesystem;
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "v307-reaction-case-configuration.json";
  fs::path expectPath = golden;
  expectPath.replace_extension(".expect.json");
  nlohmann::json expect;
  std::ifstream(expectPath) >> expect;
  auto loaded = DocumentIO::LoadAssembly(golden.string());
  REQUIRE(loaded.has_value());
  const std::vector<ReactionCase>& cases = (*loaded)->GetReactionCases();
  REQUIRE(cases.size() == expect.at("reaction_cases").size());
  for (size_t i = 0; i < cases.size(); i++) {
    const nlohmann::json& e = expect.at("reaction_cases").at(i);
    const ReactionCase& c = cases[i];
    CHECK(c.id == e.at("id").get<uint64_t>());
    CHECK(c.name == e.at("name").get<std::string>());
    CHECK(c.configuration ==
          (e.contains("configuration")
               ? std::optional<uint64_t>(e.at("configuration").get<uint64_t>())
               : std::nullopt));
    CHECK(DocumentIO::ReactionCaseFromJson(DocumentIO::ReactionCaseToJson(c)) ==
          c);
  }
  // Unset, at a sample of a study this file does not hold: the active one;
  // named, its own.
  CHECK(reactions::CaseConfiguration(**loaded, cases[2]) ==
        (*loaded)->ActiveConfiguration());
  CHECK(reactions::CaseConfiguration(**loaded, cases[0]) == 7);
  try {
    (void)DocumentIO::ReactionCaseFromJson(nlohmann::json::parse(
        R"({"id": 1, "name": "a", "configuration": "load path"})"));
    FAIL("a configuration by name was read");
  } catch (const std::exception& e) {
    CHECK_THAT(std::string(e.what()), ContainsSubstring("configuration's id"));
  }
}

TEST_CASE("A worst case and a speed read back as written",
          "[assembly][reactions][golden]") {
  namespace fs = std::filesystem;
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "v306-reaction-case-worst.json";
  fs::path expectPath = golden;
  expectPath.replace_extension(".expect.json");
  nlohmann::json expect;
  std::ifstream(expectPath) >> expect;
  auto loaded = DocumentIO::LoadAssembly(golden.string());
  REQUIRE(loaded.has_value());
  const std::vector<ReactionCase>& cases = (*loaded)->GetReactionCases();
  REQUIRE(cases.size() == expect.at("reaction_cases").size());
  for (size_t i = 0; i < cases.size(); i++) {
    const nlohmann::json& e = expect.at("reaction_cases").at(i);
    const ReactionCase& c = cases[i];
    CHECK(c.id == e.at("id").get<uint64_t>());
    CHECK(c.name == e.at("name").get<std::string>());
    CHECK(c.request.gravity == e.at("gravity").get<bool>());
    CHECK(c.motionStudy == e.at("motion_study").get<uint64_t>());
    if (e.contains("worst_mate")) {
      REQUIRE(c.worst.has_value());
      CHECK(c.worst->mate == e.at("worst_mate").get<uint64_t>());
      CHECK(reactions::QuantityName(c.worst->quantity) ==
            e.at("worst_quantity").get<std::string>());
    } else {
      CHECK(!c.worst);
      CHECK(c.sample == e.at("sample").get<size_t>());
    }
    CHECK(c.request.speedRpm ==
          (e.contains("speed_rpm")
               ? std::optional<double>(e.at("speed_rpm").get<double>())
               : std::nullopt));
    CHECK(c.request.speedMmS ==
          (e.contains("speed_mm_s")
               ? std::optional<double>(e.at("speed_mm_s").get<double>())
               : std::nullopt));
    CHECK(DocumentIO::ReactionCaseFromJson(DocumentIO::ReactionCaseToJson(c)) ==
          c);
  }
  const auto refusal = [](const char* text) {
    try {
      (void)DocumentIO::ReactionCaseFromJson(nlohmann::json::parse(text));
    } catch (const std::exception& e) {
      return std::string(e.what());
    }
    return std::string();
  };
  CHECK_THAT(refusal(R"({"id": 1, "name": "a", "motion_study": 2, "sample": 3,
                        "worst": {"mate": 4, "quantity": "force"}})"),
             ContainsSubstring("not both"));
  CHECK_THAT(refusal(R"({"id": 1, "name": "a", "motion_study": 2,
                        "worst": {"mate": 4, "quantity": "push"}})"),
             ContainsSubstring("'push'") && ContainsSubstring("bending"));
  CHECK_THAT(refusal(R"({"id": 1, "name": "a", "speed_rpm": 10,
                        "speed_mm_s": 5, "motion_study": 2, "sample": 0})"),
             ContainsSubstring("not both"));
  CHECK_THAT(refusal(R"({"id": 1, "name": "a", "speed_rpm": 10})"),
             ContainsSubstring("has none"));
  CHECK_THAT(refusal(R"({"id": 1, "name": "a",
                        "worst": {"mate": 4, "quantity": "force"}})"),
             ContainsSubstring("go together"));
}
