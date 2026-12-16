// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Sizing a frame's members from a ladder
// (docs/simulation/README.md#sizing-the-members): the search on frames whose
// answer is worked by hand. The same through the app, with the sizes applied
// to real Pipes, is tests/size_members_smoke.py.

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "core/fem/FemBeamSizing.h"
#include "core/fem/FemSolver.h"
#include "core/tube/Rules.h"

#include <cmath>
#include <numbers>
#include <string>
#include <vector>

using namespace fem::beam;
using Catch::Approx;

namespace {

const std::vector<SizeStep> kLadder = {{"16x1", 16.0, 1.0},
                                       {"19.05x1.245", 19.05, 1.245},
                                       {"25.4x1.2", 25.4, 1.2},
                                       {"25.4x1.65", 25.4, 1.65},
                                       {"25.4x2.4", 25.4, 2.4}};

MemberInput Tube(const std::string& name, glm::dvec3 a, glm::dvec3 b,
                 const SizeStep& size = kLadder.front()) {
  MemberInput m;
  m.frame.name = m.body = name;
  m.frame.path = m.frame.centreline = {a, b};
  m.frame.outerDiameter = size.od;
  m.wall = size.wall;
  m.material = Material{205000.0, 0.29, 7850.0, 435.0, "steel"};
  return m;
}

fem::Load PointLoad(uint64_t id, fem::LoadType type, glm::dvec3 at,
                    glm::dvec3 force = glm::dvec3(0.0)) {
  fem::Load l;
  l.id = id;
  l.type = type;
  l.pointsMm.push_back({ExprValue(at.x), ExprValue(at.y), ExprValue(at.z)});
  if (glm::length(force) > 0.0) {
    l.direction = glm::normalize(force);
    l.magnitude = glm::length(force);
  }
  return l;
}

StudyInputs Inputs(std::vector<MemberInput> members,
                   std::vector<fem::Load> loads) {
  StudyInputs in;
  in.study.id = 1;
  in.study.name = "Sizing";
  in.study.model = fem::StudyModel::Beam;
  in.study.loads = std::move(loads);
  in.part.members = std::move(members);
  return in;
}

SizingResult Search(const SizingProblem& p, const SizingControl& control = {}) {
  SizingResult r;
  std::string err;
  const bool ok = SizeMembers(p, control, r, &err);
  INFO(err);
  REQUIRE(ok);
  return r;
}

// A post, an arm off its top and an outrigger off the arm's end, loaded down
// at the tip: the section forces are statics, whatever the sizes.
constexpr double kPost = 400.0, kArm = 300.0, kOut = 150.0, kLoad = 400.0;
std::vector<MemberInput> Crank(double side = 1.0) {
  const glm::dvec3 top(0, 0, kPost), end(kArm * side, 0, kPost);
  return {Tube("Post", {0, 0, 0}, top), Tube("Arm", top, end),
          Tube("Outrigger", end, end + glm::dvec3(0, kOut, 0))};
}
std::vector<fem::Load> CrankLoads(double side = 1.0) {
  return {PointLoad(1, fem::LoadType::Fixed, {0, 0, 0}),
          PointLoad(2, fem::LoadType::Force, {kArm * side, kOut, kPost},
                    {0, 0, -kLoad})};
}
std::vector<SizingGroup> Alone(const std::vector<std::string>& names) {
  std::vector<SizingGroup> out;
  for (const std::string& n : names)
    out.push_back({{n}, kLadder});
  return out;
}

// The combined stress of a section, worked here from D and t alone.
double ByHand(const SizeStep& s, double n, double m, double t, double v) {
  const double R = s.od / 2, r = R - s.wall, pi = std::numbers::pi;
  const double a = pi * (R * R - r * r);
  const double i = pi / 4 * (std::pow(R, 4) - std::pow(r, 4));
  const double sigma = n / a + m * R / i;
  const double tau = t * R / (2 * i) + 2 * v / a;
  return std::sqrt(sigma * sigma + 3 * tau * tau);
}

} // namespace

TEST_CASE("Sizing: a three-member frame lands where a hand walk of the ladder "
          "does",
          "[fem][beam][sizing]") {
  SizingProblem p;
  p.studies.push_back(Inputs(Crank(), CrankLoads()));
  constexpr double kAllowable = 197.0;
  p.studies[0].study.limits.allowableMPa = kAllowable;
  p.groups = Alone({"Post", "Arm", "Outrigger"});
  const SizingResult r = Search(p);
  CHECK(r.feasible);
  CHECK(r.stoppedBy == "holds");
  // Each member's own moments: the first rung that holds.
  const double bend[3] = {kLoad * std::hypot(kArm, kOut), kLoad * kArm,
                          kLoad * kOut};
  const double twist[3] = {0.0, kLoad * kOut, 0.0};
  const double axial[3] = {kLoad, 0.0, 0.0};
  const double shear[3] = {0.0, kLoad, kLoad};
  size_t longest = 0;
  for (int m = 0; m < 3; m++) {
    size_t rung = 0;
    while (ByHand(kLadder[rung], axial[m], bend[m], twist[m], shear[m]) >
           kAllowable)
      rung++;
    INFO("member " << m << " by hand on " << kLadder[rung].designation);
    CHECK(r.rung[m] == rung);
    CHECK(r.last.worst[m].ratio <= 1.0);
    longest = std::max(longest, rung);
  }
  CHECK(r.rung == std::vector<size_t>{4, 3, 2});
  // A round for each step of the one that climbs highest, and the last.
  CHECK(r.rounds.size() == longest + 1);
  CHECK(r.rounds.front().moves.size() == 3);
  CHECK(r.rounds.back().moves.empty());

  // The sizes, solved again from nothing, hold.
  SizingProblem again;
  std::vector<MemberInput> members = Crank();
  for (size_t m = 0; m < members.size(); m++) {
    members[m].frame.outerDiameter = kLadder[r.rung[m]].od;
    members[m].wall = kLadder[r.rung[m]].wall;
  }
  again.studies.push_back(Inputs(members, CrankLoads()));
  again.studies[0].study.limits.allowableMPa = kAllowable;
  again.groups = p.groups;
  SizingReading now;
  std::string err;
  REQUIRE(JudgeSizes(again, now, &err));
  CHECK(now.Holds());
}

TEST_CASE("Sizing: buckling steps a strut that its stress would leave",
          "[fem][beam][sizing]") {
  // 1500 mm of 16x1 under 2 kN: 42 MPa, and 1.67 of its Euler load.
  SizingProblem p;
  p.studies.push_back(Inputs(
      {Tube("Strut", {0, 0, 0}, {0, 0, 1500})},
      {PointLoad(1, fem::LoadType::Fixed, {0, 0, 0}),
       PointLoad(2, fem::LoadType::Force, {0, 0, 1500}, {0, 0, -2000})}));
  p.groups = Alone({"Strut"});
  const auto euler = [](const SizeStep& s) {
    const double pi = std::numbers::pi;
    const double i =
        pi / 64 * (std::pow(s.od, 4) - std::pow(s.od - 2 * s.wall, 4));
    return pi * pi * 205000.0 * i / (1500.0 * 1500.0);
  };
  for (const double factor : {1.0, 2.0, 3.0}) {
    p.studies[0].study.limits.bucklingSafety = factor;
    const SizingResult r = Search(p);
    size_t rung = 0;
    while (2000.0 * factor > euler(kLadder[rung]))
      rung++;
    INFO("factor " << factor);
    CHECK(r.feasible);
    CHECK(r.rung[0] == rung);
    CHECK(r.last.worst[0].kind == "buckling");
    CHECK(r.last.worst[0].ratio ==
          Approx(2000.0 * factor / euler(kLadder[rung])).epsilon(1e-6));
    REQUIRE(!r.rounds.front().moves.empty());
    CHECK(r.rounds.front().moves[0].kind == "buckling");
  }
}

TEST_CASE("Sizing: a pair sized together moves together", "[fem][beam]"
                                                          "[sizing]") {
  // Two cranks apart, the right one alone loaded hard.
  std::vector<MemberInput> members = Crank();
  std::vector<fem::Load> loads = CrankLoads();
  for (MemberInput m : Crank()) {
    m.body = m.frame.name = m.body + " R";
    for (glm::dvec3& q : m.frame.path)
      q.y += 2000.0;
    members.push_back(m);
  }
  loads.push_back(PointLoad(3, fem::LoadType::Fixed, {0, 2000, 0}));
  loads.push_back(PointLoad(4, fem::LoadType::Force, {kArm, 2000 + kOut, kPost},
                            {0, 0, -kLoad / 10}));
  SizingProblem p;
  p.studies.push_back(Inputs(members, loads));
  p.studies[0].study.limits.allowableMPa = 197.0;
  for (const char* n : {"Post", "Arm", "Outrigger"})
    p.groups.push_back({{n, std::string(n) + " R"}, kLadder});
  const SizingResult r = Search(p);
  CHECK(r.feasible);
  // What the loaded side needs; alone, the other stays at the bottom.
  CHECK(r.rung == std::vector<size_t>{4, 3, 2});
  p.groups = Alone({"Post", "Post R"});
  for (const char* n : {"Arm", "Outrigger", "Arm R", "Outrigger R"})
    p.groups.push_back({{n}, kLadder});
  const SizingResult apart = Search(p);
  CHECK(apart.rung[0] == 4);
  CHECK(apart.rung[1] == 0);
}

TEST_CASE("Sizing: a ladder too short is infeasible, naming what is over",
          "[fem][beam][sizing]") {
  SizingProblem p;
  p.studies.push_back(Inputs(Crank(), CrankLoads()));
  p.studies[0].study.limits.allowableMPa = 197.0;
  p.groups = Alone({"Post", "Arm", "Outrigger"});
  for (SizingGroup& g : p.groups)
    g.ladder.resize(3); // to 25.4x1.2
  const SizingResult r = Search(p);
  CHECK_FALSE(r.feasible);
  CHECK(r.stoppedBy == "ladders");
  REQUIRE(r.last.over.size() == 2); // the outrigger holds on it
  CHECK(r.last.over[0].member == "Post");
  CHECK(r.last.over[1].member == "Arm");
  for (const SizingVerdict& v : r.last.over) {
    CHECK(v.kind == "stress");
    CHECK(v.ratio > 1.0);
  }
  // A cap on the rounds is not a pass either.
  p.groups = Alone({"Post", "Arm", "Outrigger"});
  p.maxRounds = 2;
  const SizingResult capped = Search(p);
  CHECK_FALSE(capped.feasible);
  CHECK(capped.stoppedBy == "max_rounds");
  CHECK(capped.rounds.size() == 2);
  CHECK(!capped.last.over.empty());
}

TEST_CASE("Sizing: the neighbour of a member at the top of its ladder relieves "
          "it",
          "[fem][beam][sizing]") {
  // Two cantilevers meeting at their tips share the load by their stiffness;
  // the long one's size is given.
  SizingProblem p;
  p.studies.push_back(
      Inputs({Tube("Held", {0, 0, 0}, {800, 0, 0}, kLadder[2]),
              Tube("Beside", {800, -800, 0}, {800, 0, 0})},
             {PointLoad(1, fem::LoadType::Fixed, {0, 0, 0}),
              PointLoad(2, fem::LoadType::Fixed, {800, -800, 0}),
              PointLoad(3, fem::LoadType::Force, {800, 0, 0}, {0, 0, -300})}));
  p.groups = {{{"Held"}, {kLadder[2]}}, {{"Beside"}, kLadder}};
  SizingReading now;
  std::string err;
  REQUIRE(JudgeSizes(p, now, &err));
  // An allowable Held alone is over, and holds beside the largest tube.
  p.studies[0].part.members[1].frame.outerDiameter = kLadder.back().od;
  p.studies[0].part.members[1].wall = kLadder.back().wall;
  SizingReading relieved;
  REQUIRE(JudgeSizes(p, relieved, &err));
  p.studies[0].part.members[1].frame.outerDiameter = kLadder.front().od;
  p.studies[0].part.members[1].wall = kLadder.front().wall;
  REQUIRE(now.worst[1].ratio < now.worst[0].ratio);
  REQUIRE(relieved.worst[0].ratio < now.worst[1].ratio);
  p.studies[0].study.limits.allowableMPa =
      435.0 * (0.5 * (now.worst[0].ratio + now.worst[1].ratio));
  const SizingResult r = Search(p);
  CHECK(r.feasible);
  bool relief = false;
  for (const SizingRound& round : r.rounds)
    for (const SizingMove& m : round.moves)
      if (m.kind == "relief") {
        relief = true;
        CHECK(m.group == 1);
        CHECK(m.because.member == "Held");
      }
  CHECK(relief);
}

TEST_CASE("Sizing: a stiffness target is reached on the members that store "
          "most per gram",
          "[fem][beam][sizing]") {
  SizingProblem p;
  p.studies.push_back(Inputs(Crank(), CrankLoads()));
  p.groups = Alone({"Post", "Arm", "Outrigger"});
  for (MemberInput& m : p.studies[0].part.members) {
    m.frame.outerDiameter = kLadder[2].od;
    m.wall = kLadder[2].wall;
  }
  for (SizingGroup& g : p.groups)
    g.ladder.erase(g.ladder.begin(), g.ladder.begin() + 2);
  SizingTarget t;
  t.requirement = 7;
  t.atLeast = false;
  t.measure = {{"quantity", "displacement_at"}, {"at", {kArm, kOut, kPost}}};
  t.bound = 1e9;
  p.targets.push_back(t);
  const SizingResult loose = Search(p);
  REQUIRE(loose.feasible);
  REQUIRE(loose.rounds.size() == 1); // it holds as it is
  const double was = loose.last.targets[0].value;
  p.targets[0].bound = 0.75 * was;
  const SizingResult r = Search(p);
  CHECK(r.feasible);
  CHECK(r.last.targets[0].met);
  CHECK(r.last.targets[0].value <= 0.75 * was);
  // One step a round, each for the target, and the round before did not
  // meet it.
  REQUIRE(r.rounds.size() >= 2);
  CHECK(r.rounds[r.rounds.size() - 2].targets[0] > 0.75 * was);
  for (size_t i = 0; i + 1 < r.rounds.size(); i++) {
    REQUIRE(r.rounds[i].moves.size() == 1);
    CHECK(r.rounds[i].moves[0].kind == "stiffness");
  }
  // The outrigger, a short member at the load, stores least per gram: the
  // post and the arm go first.
  CHECK(r.rounds[0].moves[0].group != 2);
  // One it cannot reach.
  p.targets[0].bound = 0.01 * was;
  const SizingResult never = Search(p);
  CHECK_FALSE(never.feasible);
  CHECK(never.stoppedBy == "ladders");
  CHECK(never.last.over.empty());
  CHECK_FALSE(never.last.targets[0].met);
}

TEST_CASE("Sizing: a search asked to stop answers cancelled, and a member "
          "with no limit is refused",
          "[fem][beam][sizing]") {
  SizingProblem p;
  p.studies.push_back(Inputs(Crank(), CrankLoads()));
  p.studies[0].study.limits.allowableMPa = 197.0;
  p.groups = Alone({"Post", "Arm", "Outrigger"});
  int rounds = 0;
  SizingControl control;
  control.progress = [&](int done, int) { rounds = done; };
  control.cancelled = [&] { return rounds >= 2; };
  const SizingResult r = Search(p, control);
  CHECK_FALSE(r.feasible);
  CHECK(r.stoppedBy == "cancelled");
  CHECK(r.rounds.size() == 2);

  p.studies[0].study.limits.allowableMPa = 0.0;
  for (MemberInput& m : p.studies[0].part.members)
    m.material.yieldMPa = 0.0;
  SizingReading now;
  std::string err;
  CHECK_FALSE(JudgeSizes(p, now, &err));
  CHECK(err.find("no yield strength") != std::string::npos);
}
