// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Beam elements for tube frames (docs/simulation/README.md#beam-studies):
// the model a frame is read into, and the element against closed forms.

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "core/fem/FemBeam.h"

#include <cmath>
#include <numbers>
#include <string>
#include <vector>

using namespace fem::beam;
using Catch::Approx;

namespace {

const Material kSteel{210000.0, 0.30, 7850.0, 435.0, "steel"};

// A member along `pts` (corners joined by straights, each straight cut into
// `per` pieces), OD and wall.
MemberInput Member(const std::string& name, std::vector<glm::dvec3> pts,
                   double od = 25.4, double wall = 1.65, int per = 1) {
  MemberInput m;
  m.frame.name = name;
  m.body = name;
  m.frame.outerDiameter = od;
  m.wall = wall;
  m.material = kSteel;
  for (size_t i = 0; i + 1 < pts.size(); i++)
    for (int k = 0; k < per; k++)
      m.frame.path.push_back(pts[i] +
                             (pts[i + 1] - pts[i]) * (double(k) / per));
  if (!pts.empty())
    m.frame.path.push_back(pts.back());
  m.frame.centreline = m.frame.path;
  return m;
}

Support Fixed(int node, uint64_t id = 1) {
  Support s;
  s.node = node;
  s.hold.fill(true);
  s.id = id;
  return s;
}

Support Pinned(int node, uint64_t id = 1) {
  Support s;
  s.node = node;
  s.hold = {true, true, true, false, false, false};
  s.id = id;
  return s;
}

CaseResult SolveOne(const FrameModel& model, std::vector<Support> supports,
                    std::vector<std::pair<int, std::array<double, 6>>> loads,
                    glm::dvec3 gravity = glm::dvec3(0.0)) {
  CaseLoads c;
  c.name = "case";
  c.nodal = std::move(loads);
  c.gravity = gravity;
  Solution sol;
  std::string err;
  const bool ok = Solve(model, supports, {c}, sol, &err);
  INFO(err);
  REQUIRE(ok);
  REQUIRE(sol.cases.size() == 1);
  return sol.cases[0];
}

FrameModel Build(const std::vector<MemberInput>& members,
                 const std::vector<Anchor>& anchors) {
  FrameModel model;
  std::string err;
  const bool ok = BuildFrameModel(members, anchors, model, &err);
  INFO(err);
  REQUIRE(ok);
  return model;
}

Anchor At(glm::dvec3 p, bool link = false) {
  Anchor a;
  a.point = p;
  a.link = link;
  return a;
}

} // namespace

TEST_CASE("Beam: a cantilever, a twisted and a pulled tube hold their closed "
          "forms",
          "[fem][beam]") {
  const double L = 800.0, P = 200.0;
  const Section s = Section::Tube(25.4, 1.65, kSteel.poisson);
  const double E = kSteel.youngMPa, G = kSteel.ShearMPa();
  for (const int per : {1, 7}) {
    const FrameModel model =
        Build({Member("Tube", {{0, 0, 0}, {L, 0, 0}}, 25.4, 1.65, per)},
              {At({0, 0, 0}), At({L, 0, 0})});
    const int root = model.anchorNodes[0], tip = model.anchorNodes[1];
    // Tip force: bending plus the Timoshenko shear term, exact at the node.
    const CaseResult bend =
        SolveOne(model, {Fixed(root)}, {{tip, {0, 0, -P, 0, 0, 0}}});
    const double want = P * L * L * L / (3 * E * s.inertia) +
                        P * L / (s.shearFactor * G * s.area);
    CHECK(-bend.u[tip][2] == Approx(want).epsilon(1e-9));
    // The root's section: M = P L, its stress M c / I.
    const std::vector<MemberPeak> peaks = MemberPeaks(model, bend);
    CHECK(peaks[0].moment == Approx(P * L).epsilon(1e-9));
    CHECK(peaks[0].bendingStress ==
          Approx(P * L * 12.7 / s.inertia).epsilon(1e-9));
    CHECK(peaks[0].combinedAtMm == Approx(0.0).margin(1e-9));
    // The reaction holds the load.
    REQUIRE(bend.reactions.size() == 1);
    CHECK(bend.reactions[0].second[2] == Approx(P).epsilon(1e-9));
    CHECK(bend.reactions[0].second[4] == Approx(-P * L).epsilon(1e-9));

    const double T = 50000.0;
    const CaseResult twist =
        SolveOne(model, {Fixed(root)}, {{tip, {0, 0, 0, T, 0, 0}}});
    CHECK(twist.u[tip][3] == Approx(T * L / (G * s.polar)).epsilon(1e-9));
    CHECK(MemberPeaks(model, twist)[0].combined ==
          Approx(std::sqrt(3.0) * T * 12.7 / s.polar).epsilon(1e-9));

    const double F = 10000.0;
    const CaseResult pull =
        SolveOne(model, {Fixed(root)}, {{tip, {F, 0, 0, 0, 0, 0}}});
    CHECK(pull.u[tip][0] == Approx(F * L / (E * s.area)).epsilon(1e-9));
    // The axial force signed, tension positive: pulled, then pushed.
    const MemberPeak pulled = MemberPeaks(model, pull)[0];
    CHECK(pulled.axial == Approx(F).epsilon(1e-9));
    CHECK(pulled.axialMax == Approx(F).epsilon(1e-9));
    CHECK(pulled.axialMin == Approx(F).epsilon(1e-9));
    const CaseResult push =
        SolveOne(model, {Fixed(root)}, {{tip, {-F, 0, 0, 0, 0, 0}}});
    const MemberPeak pushed = MemberPeaks(model, push)[0];
    CHECK(pushed.axial == Approx(F).epsilon(1e-9));
    CHECK(pushed.axialMax == Approx(-F).epsilon(1e-9));
    CHECK(pushed.axialMin == Approx(-F).epsilon(1e-9));
  }
}

TEST_CASE("Beam: gravity is a consistent line load", "[fem][beam]") {
  // A cantilever under its own weight: q L^4 / 8EI + q L^2 / (2 k G A).
  const double L = 1000.0;
  const Section s = Section::Tube(25.4, 1.65, kSteel.poisson);
  const FrameModel model =
      Build({Member("Tube", {{0, 0, 0}, {L, 0, 0}}, 25.4, 1.65, 10)},
            {At({0, 0, 0}), At({L, 0, 0})});
  const int root = model.anchorNodes[0], tip = model.anchorNodes[1];
  const CaseResult r =
      SolveOne(model, {Fixed(root)}, {}, glm::dvec3(0, 0, -9.81));
  const double q = 7850.0 * s.area * 9.81 * 1e-9; // N/mm
  const double want =
      q * std::pow(L, 4) / (8 * kSteel.youngMPa * s.inertia) +
      q * L * L / (2 * s.shearFactor * kSteel.ShearMPa() * s.area);
  CHECK(-r.u[tip][2] == Approx(want).epsilon(1e-9));
  CHECK(r.reactions[0].second[2] == Approx(q * L).epsilon(1e-9));
  CHECK(model.MassKg() == Approx(7850.0 * s.area * L * 1e-9).epsilon(1e-12));
}

TEST_CASE("Beam: a ring of bent tube under a diametral load", "[fem][beam]") {
  // Two half rings, each a chain of chords, end to end: the bend
  // discretisation against the ring's closed form by Castigliano, bending,
  // stretch and shear, dD = (W R^3 / EI) (pi/4 (1 + a + b) - 2/pi),
  // a = I / (A R^2), b = E I / (k G A R^2). Roark's thick ring (Table 9.2
  // case 1) adds the curved beam's coupling of bending and stretch, which a
  // chain of straight elements does not have: (1 - a + b) pi/4 - 2 (1 -
  // a)^2 / pi, 0.2 % less here (R/OD = 10), and of order I / (A R^2).
  const double R = 200.0, W = 1000.0, od = 20.0, wall = 2.0;
  const int n = 90; // chords per half: 2 degrees each
  std::vector<glm::dvec3> right, left;
  for (int i = 0; i <= n; i++) {
    const double t = -std::numbers::pi / 2 + std::numbers::pi * i / n;
    right.push_back({R * std::cos(t), R * std::sin(t), 0});
    left.push_back({-R * std::cos(t), R * std::sin(t), 0});
  }
  MemberInput a = Member("Right", {}, od, wall),
              b = Member("Left", {}, od, wall);
  a.frame.path = right;
  b.frame.path = left;
  a.frame.mitredTo = {"Left"};
  const FrameModel model = Build({a, b}, {At({0, -R, 0}), At({0, R, 0})});
  CHECK(model.joints.size() == 2);
  const CaseResult r = SolveOne(model, {Fixed(model.anchorNodes[0])},
                                {{model.anchorNodes[1], {0, -W, 0, 0, 0, 0}}});
  const Section s = Section::Tube(od, wall, kSteel.poisson);
  const double EI = kSteel.youngMPa * s.inertia;
  const double al = s.inertia / (s.area * R * R);
  const double be = EI / (s.shearFactor * kSteel.ShearMPa() * s.area * R * R);
  const double base = W * R * R * R / EI;
  const double want =
      base * (std::numbers::pi / 4 * (1 + al + be) - 2 / std::numbers::pi);
  const double roark = base * ((1 - al + be) * std::numbers::pi / 4 -
                               2 * (1 - al) * (1 - al) / std::numbers::pi);
  const double got = -r.u[model.anchorNodes[1]][1];
  // Chords of 2 degrees: the polygon's error is 2e-4 of the answer.
  CHECK(got == Approx(want).epsilon(5e-4));
  CHECK(got == Approx(roark).epsilon(3e-3));
}

TEST_CASE("Beam: a portal frame sways as slope-deflection says",
          "[fem][beam]") {
  // Two columns h, a beam L, fixed feet, P across the top. Slope-deflection
  // (bending only): theta = 3 a psi / (2a + 3b), (4a/h)(6 psi - 3 theta) = P,
  // a = E Ic / h, b = E Ib / L. Slender members: the axial and shear
  // deformation it leaves out are a few tenths of a percent.
  const double h = 1500.0, L = 2000.0, P = 1000.0, od = 25.4, wall = 2.4;
  MemberInput left = Member("Left", {{0, 0, 0}, {0, 0, h}}, od, wall);
  MemberInput right = Member("Right", {{L, 0, 0}, {L, 0, h}}, od, wall);
  MemberInput beam = Member("Beam", {{0, 0, h}, {L, 0, h}}, od, wall);
  beam.frame.mitredTo = {"Left", "Right"};
  const FrameModel model =
      Build({left, right, beam}, {At({0, 0, 0}), At({L, 0, 0}), At({0, 0, h})});
  const CaseResult r = SolveOne(
      model, {Fixed(model.anchorNodes[0], 1), Fixed(model.anchorNodes[1], 2)},
      {{model.anchorNodes[2], {P, 0, 0, 0, 0, 0}}});
  const double EI = kSteel.youngMPa * Section::Tube(od, wall, 0.3).inertia;
  const double a = EI / h, b = EI / L;
  // psi from the shear equation with theta = c psi:
  const double c = 3 * a / (2 * a + 3 * b);
  const double psi = P * h / (4 * a * (6 - 3 * c));
  CHECK(r.u[model.anchorNodes[2]][0] == Approx(psi * h).epsilon(5e-3));
}

TEST_CASE("Beam: an eccentric joint is an exact rigid link", "[fem][beam]") {
  // An L-frame: an arm along x, fixed at its root; a second member along y
  // whose path starts `e` above the arm's end (a gap joint). Loaded along x
  // at its tip, by unit load: P b^3/3EI + P b/(kGA) (the second member
  // bending), P a/EA (the arm pulled), and P a (e^2 + b^2)/EI (the arm bent
  // by the moment the link carries, its rotation swinging the tip).
  const double a = 600.0, b = 120.0, e = 25.0, P = 100.0, od = 40.0, wall = 2.0;
  MemberInput arm = Member("Arm", {{0, 0, 0}, {a, 0, 0}}, od, wall);
  MemberInput leg = Member("Leg", {{a, 0, e}, {a, b, e}}, od, wall);
  const FrameModel model = Build({arm, leg}, {At({0, 0, 0}), At({a, b, e})});
  REQUIRE(model.joints.size() == 1);
  CHECK(model.joints[0].linked);
  CHECK(model.joints[0].joint.eccentricity == Approx(e).epsilon(1e-9));
  CHECK(model.links.size() == 1);
  const CaseResult r = SolveOne(model, {Fixed(model.anchorNodes[0])},
                                {{model.anchorNodes[1], {P, 0, 0, 0, 0, 0}}});
  const Section s = Section::Tube(od, wall, kSteel.poisson);
  const double E = kSteel.youngMPa, G = kSteel.ShearMPa();
  const double want = P * b * b * b / (3 * E * s.inertia) +
                      P * b / (s.shearFactor * G * s.area) +
                      P * a / (E * s.area) +
                      P * a * (e * e + b * b) / (E * s.inertia);
  CHECK(r.u[model.anchorNodes[1]][0] == Approx(want).epsilon(1e-9));
}

TEST_CASE("Beam: the model is built from the design", "[fem][beam]") {
  // A floor rectangle with a shallow diagonal coped onto the rails: the
  // diagonal joins both corners, so the bay is braced.
  const glm::dvec3 a{0, 0, 0}, b{1200, 0, 0}, c{1200, 780, 0}, d{0, 780, 0};
  std::vector<MemberInput> frame = {
      Member("Rail L", {a, b}), Member("Rail R", {d, c}),
      Member("Front", {a, d}), Member("Rear", {b, c}),
      Member("Diagonal", {a, c}, 19.05, 1.245)};
  frame[2].frame.copedTo = {"Rail L", "Rail R"};
  frame[3].frame.copedTo = {"Rail L", "Rail R"};
  frame[4].frame.copedTo = {"Rail L", "Rail R"};
  const FrameModel model = Build(frame, {});
  int diagonal = 0;
  for (const ModelJoint& j : model.joints)
    if (j.joint.a == 4)
      diagonal++;
  CHECK(diagonal == 2);
  CHECK(model.unattached.empty());
  // Four corners, each one node: every joint merged.
  for (const ModelJoint& j : model.joints)
    CHECK(j.nodeA == j.nodeB);
  CHECK(model.nodes.size() == 4);

  // An end with no cope joins the nearest path within one OD.
  std::vector<MemberInput> post = {
      Member("Rail", {{0, 0, 0}, {1000, 0, 0}}),
      Member("Post", {{500, 0, 10}, {500, 0, 600}})};
  const FrameModel p = Build(post, {});
  REQUIRE(p.joints.size() == 1);
  CHECK(p.joints[0].joint.kind == tube::FrameJoint::Kind::Near);
  CHECK(p.joints[0].linked);       // 10 mm off: an eccentric joint
  CHECK(p.unattached.size() == 3); // the rail's ends and the post's top

  // A point too far from every path is refused, unless it is a tab.
  FrameModel m;
  std::string err;
  CHECK_FALSE(BuildFrameModel(post, {At({500, 200, 0})}, m, &err));
  CHECK(err.find("link: true") != std::string::npos);
  CHECK(BuildFrameModel(post, {At({500, 200, 0}, true)}, m, &err));
  CHECK(m.links.size() == 2);
  CHECK(m.nodes[m.anchorNodes[0]].member == -1);
}

TEST_CASE("Beam: a point named on a body lands on that body's member, not "
          "the nearest path",
          "[fem][beam]") {
  // A rail held at both ends and a brace standing off it at 45 degrees
  // from x = 500, free at its top. A tab welded on the rail just past the
  // node lies 30 mm from the rail's path and 7 mm from the brace's: the
  // nearest path is the brace's, which carries a load put there; named on
  // the rail's body, the rail carries it and the brace nothing.
  std::vector<MemberInput> frame = {
      Member("Rail", {{0, 0, 0}, {1000, 0, 0}}, 25.4, 1.65, 4),
      Member("Brace", {{500, 0, 0}, {800, 0, 300}})};
  frame[0].createdBy = 11;
  frame[1].createdBy = 12;
  const glm::dvec3 tab{540, 0, 30};
  const auto braceLoad = [&](uint64_t onBody) {
    Anchor a = At(tab, true);
    a.onBody = onBody;
    const FrameModel m = Build(frame, {a, At({0, 0, 0}), At({1000, 0, 0})});
    const CaseResult r =
        SolveOne(m, {Fixed(m.anchorNodes[1], 1), Fixed(m.anchorNodes[2], 2)},
                 {{m.anchorNodes[0], {0, 0, -1000, 0, 0, 0}}});
    double carried = 0.0;
    for (size_t e = 0; e < m.elements.size(); e++)
      if (m.members[m.elements[e].member].body == "Brace")
        for (const EndForces& f : r.ends[e])
          carried = std::max({carried, f.axial, f.shear, f.moment});
    return carried;
  };
  CHECK(braceLoad(0) > 100.0); // the nearest path: the brace's
  CHECK(braceLoad(11) < 1e-6); // the rail's body: the rail's
  // A body no member is: refused, naming it.
  Anchor stray = At(tab, true);
  stray.onBody = 99;
  FrameModel m;
  std::string err;
  CHECK_FALSE(BuildFrameModel(frame, {stray}, m, &err));
  CHECK(err.find("feature 99") != std::string::npos);
  CHECK(err.find("its tubes only") != std::string::npos);
}

TEST_CASE("Beam: a frame held on a line is refused, naming the axis",
          "[fem][beam]") {
  // Pinned at three points on one line, the frame turns about it.
  const FrameModel model = Build(
      {Member("Rail", {{0, 0, 0}, {1000, 0, 0}}, 25.4, 1.65, 4),
       Member("Post", {{500, 0, 0}, {500, 0, 600}})},
      {At({0, 0, 0}), At({500, 0, 0}), At({1000, 0, 0}), At({500, 0, 600})});
  std::vector<Support> held = {Pinned(model.anchorNodes[0], 1),
                               Pinned(model.anchorNodes[1], 2),
                               Pinned(model.anchorNodes[2], 3)};
  const std::string why = FreeRigidMotion(model, held);
  CHECK(why.find("free to turn about an axis along (1, 0, 0)") !=
        std::string::npos);
  Solution sol;
  std::string err;
  CaseLoads c;
  c.nodal = {{model.anchorNodes[3], {0, 100, 0, 0, 0, 0}}};
  CHECK_FALSE(Solve(model, held, {c}, sol, &err));
  CHECK(err == why);

  // Two FIXED supports on that line a metre from the frame's first node hold
  // its rotation: their rotations weigh as their translations do. Measured
  // about that node, the rotation read as free.
  const FrameModel far =
      Build({Member("Post", {{0, 400, 0}, {1000, 400, 0}}),
             Member("Rail", {{1000, 0, 0}, {1000, 800, 0}}, 25.4, 1.65, 4)},
            {At({1000, 0, 0}), At({1000, 800, 0})});
  Support a = Fixed(far.anchorNodes[0], 1), b = Fixed(far.anchorNodes[1], 2);
  CHECK(FreeRigidMotion(far, {a, b}).empty());
}

TEST_CASE("Beam: a couple through points, and the rotation it reads back",
          "[fem][beam]") {
  std::string err;
  // Vertical forces signed by their lever: the generator's torsion load.
  const auto f =
      CoupleForces({{0, -300, 50}, {0, 300, 50}, {0, -200, 0}}, {0, 0, 0},
                   {1, 0, 0}, 1e6, glm::dvec3(0, 0, 1), &err);
  REQUIRE(f.size() == 3);
  double sum = 0.0;
  const std::vector<glm::dvec3> p = {{0, -300, 50}, {0, 300, 50}, {0, -200, 0}};
  for (size_t i = 0; i < 3; i++)
    sum += glm::cross(p[i], f[i]).x;
  CHECK(sum == Approx(1e6));
  CHECK(glm::length(f[0]) == Approx(glm::length(f[2])));
  // Square to the axis and the lever.
  const auto g = CoupleForces({{0, 0, 100}, {0, 0, -100}}, {0, 0, 0}, {1, 0, 0},
                              1e4, std::nullopt, &err);
  REQUIRE(g.size() == 2);
  CHECK(g[0].y == Approx(-50.0));
  CHECK(g[1].y == Approx(50.0));
}

TEST_CASE("Beam: a spread load is the bolt group's least-norm share",
          "[fem][beam]") {
  std::string err;
  const std::vector<glm::dvec3> p = {
      {0, 0, 0}, {120, 0, 0}, {120, 80, 0}, {0, 80, 0}, {60, 40, 0}};
  const glm::dvec3 at(70, 30, 95), force(392.4, -196.2, -785);
  // A force alone: generators/fs_ev's bolt_group (numpy's lstsq) answers
  // these for the same bolts.
  const auto f = SpreadForces(p, at, force, glm::dvec3(0.0), &err);
  REQUIRE(f.size() == 5);
  const double want[5][3] = {{82.2530769231, -44.8996153846, -134.522916667},
                             {82.2530769231, -33.5803846154, -510.589583333},
                             {74.7069230769, -33.5803846154, -179.477083333},
                             {74.7069230769, -44.8996153846, 196.589583333},
                             {78.48, -39.24, -157}};
  for (size_t i = 0; i < 5; i++)
    for (int k = 0; k < 3; k++)
      CHECK(f[i][k] == Approx(want[i][k]).epsilon(1e-9));
  // With a moment: the sum is the force, the moments about the point the
  // moment.
  const glm::dvec3 moment(1e4, -2e4, 3e4);
  const auto g = SpreadForces(p, at, force, moment, &err);
  REQUIRE(g.size() == 5);
  glm::dvec3 sum(0.0), turn(0.0);
  for (size_t i = 0; i < 5; i++) {
    sum += g[i];
    turn += glm::cross(p[i] - at, g[i]);
  }
  CHECK(glm::length(sum - force) < 1e-9 * glm::length(force));
  CHECK(glm::length(turn - moment) < 1e-9 * glm::length(moment));
  // One point carries no moment; points on a line none about it: refused.
  CHECK(SpreadForces({{0, 0, 0}}, at, force, glm::dvec3(0.0), &err).empty());
  CHECK(err.find("one point carries no moment") != std::string::npos);
  CHECK(SpreadForces({{0, 0, 0}, {100, 0, 0}}, {50, 0, 0}, glm::dvec3(0.0),
                     {100, 0, 0}, &err)
            .empty());
  CHECK(err.find("on a line") != std::string::npos);
  // One point under a force at itself carries it.
  const auto one =
      SpreadForces({{5, 5, 5}}, {5, 5, 5}, force, glm::dvec3(0.0), &err);
  REQUIRE(one.size() == 1);
  CHECK(glm::length(one[0] - force) < 1e-9 * glm::length(force));
}

TEST_CASE("Beam: the section's von Mises is its true maximum round the tube",
          "[fem][beam]") {
  const Section s = Section::Tube(25.4, 1.65, 0.3);
  const double c = 12.7, V = 1000.0, T = 20000.0, M = 50000.0;
  // Shear alone: 2V/A at the neutral axis, sqrt(3) times that.
  CHECK(SectionVonMises(s, {0, V, 0, 0, 0, 0}) ==
        Approx(std::sqrt(3.0) * 2 * V / s.area).epsilon(1e-9));
  // Torsion and shear add on one side of the neutral axis.
  CHECK(SectionVonMises(s, {0, 0, V, T, 0, 0}) ==
        Approx(std::sqrt(3.0) * (T * c / s.polar + 2 * V / s.area))
            .epsilon(1e-9));
  // Bending and its shear are a quarter turn apart: the larger of the two,
  // not their sum (the fibre's bending, here).
  double at = 0.0;
  const double mv = SectionVonMises(s, {0, V, 0, 0, 0, M}, &at);
  CHECK(mv ==
        Approx(std::max(M * c / s.inertia, std::sqrt(3.0) * 2 * V / s.area))
            .epsilon(1e-4));
  CHECK((at == Approx(0.0).margin(1e-9) || at == Approx(180.0)));
  // Axial and bending add at one fibre.
  CHECK(SectionVonMises(s, {1000, 0, 0, 0, M, 0}) ==
        Approx(1000 / s.area + M * c / s.inertia).epsilon(1e-4));
}

TEST_CASE("Beam: a second program's translations are completed with this "
          "model's rotations",
          "[fem][beam]") {
  // CompleteGiven (docs/simulation/README.md#a-beam-study-on-calculix):
  // handed the in-house translations, the rotations it solves are the
  // in-house ones, for a frame with a bend, a link and a torque.
  const double a = 600.0, b = 300.0, e = 25.0, od = 40.0, wall = 2.0;
  MemberInput arm = Member("Arm", {{0, 0, 0}, {a, 0, 0}}, od, wall, 3);
  MemberInput leg = Member("Leg", {{a, 0, e}, {a, b, e}}, od, wall, 2);
  const FrameModel model = Build({arm, leg}, {At({0, 0, 0}), At({a, b, e})});
  REQUIRE(model.links.size() == 1);
  CaseLoads c;
  c.nodal = {{model.anchorNodes[1], {100, -50, 80, 2e4, 0, 0}}};
  c.gravity = {0, 0, -9.81};
  const std::vector<Support> supports{Fixed(model.anchorNodes[0])};
  Solution own;
  std::string err;
  REQUIRE(Solve(model, supports, {c}, own, &err));
  GivenCase g;
  for (const auto& u : own.cases[0].u)
    g.translation.push_back({u[0], u[1], u[2]});
  g.sections.resize(model.elements.size());
  Solution done;
  const bool ok = CompleteGiven(model, supports, {c}, {g}, "given", done, &err);
  INFO(err);
  REQUIRE(ok);
  CHECK(done.solver == "given");
  double worst = 0.0, largest = 0.0;
  for (size_t n = 0; n < model.nodes.size(); n++)
    for (int k = 3; k < 6; k++) {
      worst = std::max(worst,
                       std::abs(done.cases[0].u[n][k] - own.cases[0].u[n][k]));
      largest = std::max(largest, std::abs(own.cases[0].u[n][k]));
    }
  CHECK(largest > 0.0);
  CHECK(worst < 1e-9 * largest);
}

TEST_CASE("Beam: the result drawn on a tube is the beam's at its surface",
          "[fem][beam]") {
  // SampleSurface (docs/simulation/README.md#the-result-drawn-on-the-tubes):
  // a cantilever along x under a tip force along -z. A point on the tube's
  // top at the tip moves as the tip node does plus the section's turn
  // carrying it; at the root it reads the root end's combined stress; half
  // way the bending stress is half the root's; the axial force is signed.
  const double L = 800.0, P = 200.0, od = 25.4, wall = 1.65;
  const FrameModel model =
      Build({Member("Tube", {{0, 0, 0}, {L, 0, 0}}, od, wall, 4)},
            {At({0, 0, 0}), At({L, 0, 0})});
  const int tip = model.anchorNodes[1];
  const CaseResult r = SolveOne(model, {Fixed(model.anchorNodes[0])},
                                {{tip, {-1000.0, 0, -P, 0, 0, 0}}});
  const double c = 0.5 * od;
  const SurfaceSample atTip =
      SampleSurface(model, r, 0, {L, 0, c}, MemberField::Displacement);
  const glm::dvec3 u(r.u[tip][0], r.u[tip][1], r.u[tip][2]);
  const glm::dvec3 th(r.u[tip][3], r.u[tip][4], r.u[tip][5]);
  const glm::dvec3 want = u + glm::cross(th, glm::dvec3(0, 0, c));
  CHECK(atTip.displacement.x == Approx(want.x).epsilon(1e-9));
  CHECK(atTip.displacement.z == Approx(want.z).epsilon(1e-9));
  CHECK(atTip.value == Approx(glm::length(want)).epsilon(1e-9));
  // The cubic between the ends: a quarter of the way along the tip
  // element the centreline is the cantilever's own curve, which the cubic
  // holds exactly for an end load.
  const Section s = Section::Tube(od, wall, kSteel.poisson);
  const double EI = kSteel.youngMPa * s.inertia;
  const double x = 0.9 * L;
  const double v = P * x * x * (3 * L - x) / (6 * EI) +
                   P * x / (s.shearFactor * kSteel.ShearMPa() * s.area);
  CHECK(-SampleSurface(model, r, 0, {x, 0, 0}, MemberField::Displacement)
             .displacement.z == Approx(v).epsilon(1e-3));
  const double rootCombined = r.ends[model.members[0].elements[0]][0].combined;
  CHECK(SampleSurface(model, r, 0, {0, c, 0}, MemberField::Combined).value ==
        Approx(rootCombined).epsilon(1e-12));
  const double rootBending =
      r.ends[model.members[0].elements[0]][0].bendingStress;
  CHECK(SampleSurface(model, r, 0, {0.5 * L, 0, -c}, MemberField::Bending)
            .value == Approx(0.5 * rootBending).epsilon(1e-9));
  CHECK(SampleSurface(model, r, 0, {0.3 * L, c, 0}, MemberField::AxialForce)
            .value == Approx(-1000.0).epsilon(1e-9));
  CHECK(SampleSurface(model, r, 0, {0.3 * L, c, 0}, MemberField::AxialStress)
            .value == Approx(-1000.0 / s.area).epsilon(1e-9));
  CHECK(SampleSurface(model, r, 0, {0, c, 0}, MemberField::FactorOfSafety)
            .value == Approx(kSteel.yieldMPa / rootCombined).epsilon(1e-12));
}

TEST_CASE("Beam: a strut's buckling ratio is its force over Euler's load",
          "[fem][beam]") {
  // 1200 mm, braced by a tie at 800: Euler's length is the 800 below it.
  const double od = 25.4, wall = 1.65, force = 5000.0;
  const std::vector<MemberInput> members = {
      Member("Strut", {{0, 0, 0}, {0, 0, 1200}}, od, wall),
      Member("Tie", {{0, 0, 800}, {600, 0, 800}}, od, wall),
      Member("Bent", {{0, 2000, 0}, {0, 2000, 500}, {300, 2000, 900}})};
  const FrameModel m =
      Build(members, {At({0, 0, 0}), At({0, 0, 1200}), At({600, 0, 800})});
  CHECK(m.members[0].bucklingLengthMm == Approx(800.0));
  CHECK(m.members[1].bucklingLengthMm == Approx(600.0));
  CHECK(m.members[2].bent);
  CHECK_FALSE(EulerLoadN(m.members[2]).has_value());
  const double pi = std::numbers::pi;
  const double i = pi / 64 * (std::pow(od, 4) - std::pow(od - 2 * wall, 4));
  const double euler = pi * pi * 210000.0 * i / (800.0 * 800.0);
  REQUIRE(EulerLoadN(m.members[0]).has_value());
  CHECK(*EulerLoadN(m.members[0]) == Approx(euler));

  // The strut alone, so its force is the load's.
  const FrameModel alone =
      Build({Member("Strut", {{0, 0, 0}, {0, 0, 800}}, od, wall)},
            {At({0, 0, 0}), At({0, 0, 800})});
  for (const double sign : {-1.0, 1.0}) {
    const CaseResult r =
        SolveOne(alone, {Fixed(alone.anchorNodes[0])},
                 {{alone.anchorNodes[1], {0, 0, sign * force, 0, 0, 0}}});
    const MemberPeak p = MemberPeaks(alone, r)[0];
    const MemberRatios ratios =
        RatiosOf(alone.members[0], p, CaseLimits{290.0, 1.5});
    REQUIRE(ratios.buckling.has_value());
    CHECK(*ratios.buckling ==
          Approx(sign < 0 ? 1.5 * force / euler : 0.0).margin(1e-9));
    REQUIRE(ratios.stress.has_value());
    CHECK(*ratios.stress == Approx(p.combined / 290.0));
    // No allowable stated: the material's yield.
    CHECK(*RatiosOf(alone.members[0], p, CaseLimits{}).stress ==
          Approx(p.combined / 435.0));
  }
}

TEST_CASE("Beam: a two-bar truss pushes one bar and pulls the other",
          "[fem][beam]") {
  const FrameModel m =
      Build({Member("Left", {{-500, 0, 0}, {0, 0, 500}}),
             Member("Right", {{500, 0, 0}, {0, 0, 500}})},
            {At({-500, 0, 0}), At({500, 0, 0}), At({0, 0, 500})});
  const double force = 1000.0;
  const CaseResult r =
      SolveOne(m, {Fixed(m.anchorNodes[0], 1), Fixed(m.anchorNodes[1], 2)},
               {{m.anchorNodes[2], {force, 0, 0, 0, 0, 0}}});
  const std::vector<MemberPeak> p = MemberPeaks(m, r);
  // Pushed towards +x: the left bar pulls and the right one pushes, each
  // P / (2 cos 45). The joints are rigid, which takes a part in a thousand.
  const double bar = force / std::sqrt(2.0);
  CHECK(p[0].axialMax == Approx(bar).epsilon(0.005));
  CHECK(p[0].axialMin == Approx(bar).epsilon(0.005));
  CHECK(p[1].axialMax == Approx(-bar).epsilon(0.005));
  CHECK(p[1].axialMin == Approx(-bar).epsilon(0.005));
  CHECK(p[1].axial == Approx(bar).epsilon(0.005));
}

TEST_CASE("Beam: the members' strain energy is the work the loads do",
          "[fem][beam]") {
  // Bent, twisted, sheared and pulled at once, on a frame with a corner.
  const FrameModel m =
      Build({Member("Post", {{0, 0, 0}, {0, 0, 400}}, 25.4, 1.65),
             Member("Arm", {{0, 0, 400}, {300, 0, 400}}, 19.05, 1.245),
             Member("Out", {{300, 0, 400}, {300, 150, 400}}, 16.0, 1.0)},
            {At({0, 0, 0}), At({300, 150, 400})});
  const std::array<double, 6> f = {120.0, -80.0, -400.0, 5000.0, 0.0, 9000.0};
  const CaseResult r =
      SolveOne(m, {Fixed(m.anchorNodes[0])}, {{m.anchorNodes[1], f}});
  double work = 0.0, stored = 0.0;
  for (int k = 0; k < 6; k++)
    work += 0.5 * f[k] * r.u[m.anchorNodes[1]][k];
  for (const MemberPeak& p : MemberPeaks(m, r)) {
    CHECK(p.strainEnergyMJ > 0.0);
    stored += p.strainEnergyMJ;
  }
  CHECK(stored == Approx(work).epsilon(1e-6));

  // A line load: half the work of w over the deflection, and the moment
  // between the nodes is a parabola, which the end values alone miss.
  const FrameModel beam =
      Build({Member("Beam", {{0, 0, 0}, {1000, 0, 0}}, 25.4, 1.65, 1)},
            {At({0, 0, 0})});
  const CaseResult g =
      SolveOne(beam, {Fixed(beam.anchorNodes[0])}, {}, glm::dvec3(0, 0, -9.81));
  const Section& s = beam.members[0].section;
  const double w = 9.81 * 7850.0 * s.area * 1e-9, L = 1000.0;
  const double bending =
      w * w * std::pow(L, 5) / (40.0 * kSteel.youngMPa * s.inertia);
  const double shearing = w * w * std::pow(L, 3) /
                          (6.0 * s.shearFactor * kSteel.ShearMPa() * s.area);
  CHECK(MemberPeaks(beam, g)[0].strainEnergyMJ ==
        Approx(bending + shearing).epsilon(1e-6));
}
