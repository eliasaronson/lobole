// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// A reading over a motion study (docs/requirements/README.md#motion-values),
// on a run written by hand: an arm turning about Z, its tip at 10 mm. The
// numbers are the arm's own -- a sine and its slope -- so what is checked
// is the reading, the unwrap and the take, not a solver.

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "core/Angles.h"
#include "core/Document.h"
#include "core/MotionStudy.h"
#include "core/MotionValue.h"
#include "core/Occurrence.h"
#include "core/Requirements.h"
#include "core/features/FrameFeature.h"

#include <glm/gtc/matrix_transform.hpp>

#include <cmath>
#include <memory>
#include <vector>

using Catch::Approx;
using Catch::Matchers::ContainsSubstring;
using json = nlohmann::json;

namespace {

struct Rig {
  AssemblyDocument asmDoc;
  uint64_t arm = 0, frame = 0;
  MotionStudy study;
  motion::Result result;
};

// The arm turned through `fromDeg`..`toDeg` in `n` samples.
Rig MakeRig(double fromDeg, double toDeg, int n) {
  Rig r;
  Occurrence f;
  f.name = "frame";
  f.partId = 1;
  r.frame = r.asmDoc.AddOccurrence(f);
  Occurrence a;
  a.name = "arm";
  a.partId = 2;
  r.arm = r.asmDoc.AddOccurrence(a);
  r.study.id = 99;
  r.study.driverDof = MateDof::Rotation;
  for (int i = 0; i < n; i++) {
    const double deg = fromDeg + (toDeg - fromDeg) * i / (n - 1);
    motion::Sample s;
    s.value = angles::ToRadians(deg);
    s.worlds.emplace_back(r.frame, glm::dmat4(1.0));
    s.worlds.emplace_back(
        r.arm, glm::rotate(glm::dmat4(1.0), s.value, glm::dvec3(0, 0, 1)));
    r.result.samples.push_back(s);
  }
  return r;
}

json Tip(uint64_t arm) {
  return {{"occurrence", arm}, {"point_mm", {10, 0, 0}}};
}

motionvalue::Series Run(const Rig& r, const json& m) {
  const motionvalue::Spec spec = motionvalue::ParseSpec(m, false);
  return motionvalue::Evaluate(r.asmDoc, nullptr, nullptr, r.study, r.result,
                               spec);
}

double Taken(const Rig& r, const json& m) {
  const motionvalue::Spec spec = motionvalue::ParseSpec(m, true);
  return motionvalue::TakeOf(motionvalue::Evaluate(r.asmDoc, nullptr, nullptr,
                                                   r.study, r.result, spec),
                             spec)
      .value;
}

} // namespace

TEST_CASE("a position over a turn is its sine; its slope the cosine",
          "[motion][requirements]") {
  const Rig r = MakeRig(0, 90, 91);
  const json pos = {
      {"quantity", "position"}, {"a", Tip(r.arm)}, {"along", {0, 1, 0}}};
  const motionvalue::Series s = Run(r, {{"reading", pos}});
  REQUIRE(s.y.size() == 91);
  CHECK(s.xUnit == "deg");
  CHECK(s.yUnit == "mm");
  CHECK(s.y[30] == Approx(10 * std::sin(angles::ToRadians(30.0))));
  CHECK(Taken(r, {{"reading", pos}, {"take", "at"}, {"at", 30.5}}) ==
        Approx(10 * std::sin(angles::ToRadians(30.5))).epsilon(1e-4));
  // mm per degree of the driver.
  CHECK(Taken(r, {{"reading", pos}, {"take", "slope"}, {"at", 30.0}}) ==
        Approx(10 * std::cos(angles::ToRadians(30.0)) * M_PI / 180)
            .epsilon(1e-4));
  CHECK(Taken(r, {{"reading", pos}, {"take", "max"}}) == Approx(10.0));
  CHECK(Taken(r, {{"reading", pos}, {"take", "span"}}) == Approx(10.0));
}

TEST_CASE("a reading against another reading: the slope of one on the other",
          "[motion][requirements]") {
  // y = 10 sin t against x = 10 cos t: dy/dx = -cot t, -1 at 45 degrees.
  const Rig r = MakeRig(10, 80, 71);
  const json y = {
      {"quantity", "position"}, {"a", Tip(r.arm)}, {"along", {0, 1, 0}}};
  const json x = {
      {"quantity", "position"}, {"a", Tip(r.arm)}, {"along", {1, 0, 0}}};
  const double at = 10 * std::cos(angles::ToRadians(45.0));
  CHECK(
      Taken(r,
            {{"reading", y}, {"against", x}, {"take", "slope"}, {"at", at}}) ==
      Approx(-1.0).epsilon(1e-3));
  const motionvalue::Spec spec = motionvalue::ParseSpec(
      {{"reading", y}, {"against", x}, {"take", "slope"}, {"at", at}}, true);
  CHECK(motionvalue::TakeOf(motionvalue::Evaluate(r.asmDoc, nullptr, nullptr,
                                                  r.study, r.result, spec),
                            spec)
            .unit == "mm/mm");
}

TEST_CASE("an angle about an axis is signed, and followed through 180",
          "[motion][requirements]") {
  const Rig r = MakeRig(0, 360, 37);
  const json ang = {{"quantity", "angle"},
                    {"a", {{"occurrence", r.arm}, {"direction", {1, 0, 0}}}},
                    {"b", {1, 0, 0}},
                    {"about", {0, 0, 1}}};
  const motionvalue::Series s = Run(r, {{"reading", ang}});
  CHECK(s.y[9] == Approx(90.0));
  CHECK(s.y[27] == Approx(270.0)); // not -90: the curve is one curve
  CHECK(Taken(r, {{"reading", ang}, {"take", "span"}}) == Approx(360.0));
  // Seen along -Z it turns the other way.
  json neg = ang;
  neg["about"] = {0, 0, -1};
  CHECK(Run(r, {{"reading", neg}}).y[9] == Approx(-90.0));
  // Without `about`: the angle between, 0..180.
  json between = ang;
  between.erase("about");
  CHECK(Run(r, {{"reading", between}}).y[27] == Approx(90.0));
}

TEST_CASE("a value no sample brackets, or one the curve passes twice, is "
          "refused, never extrapolated",
          "[motion][requirements]") {
  const Rig r = MakeRig(0, 360, 37);
  const json pos = {
      {"quantity", "position"}, {"a", Tip(r.arm)}, {"along", {0, 1, 0}}};
  const json x = {
      {"quantity", "position"}, {"a", Tip(r.arm)}, {"along", {1, 0, 0}}};
  CHECK_THROWS_WITH(Taken(r, {{"reading", pos}, {"take", "at"}, {"at", 400}}),
                    ContainsSubstring("not extrapolated"));
  CHECK_THROWS_WITH(
      Taken(r, {{"reading", pos}, {"against", x}, {"take", "at"}, {"at", 0}}),
      ContainsSubstring("turns back"));
  Rig unsolved = MakeRig(0, 90, 10);
  unsolved.result.samples[4].solved = false;
  CHECK_THROWS_WITH(Run(unsolved, {{"reading", pos}}),
                    ContainsSubstring("did not solve"));
  json gone = pos;
  gone["a"]["occurrence"] = 777;
  CHECK_THROWS_WITH(Run(r, {{"reading", gone}}),
                    ContainsSubstring("occurrence 777"));
}

TEST_CASE("a motion value's spec is refused naming what is accepted",
          "[motion][requirements]") {
  const json tip = {{"occurrence", 2}, {"point_mm", {1, 0, 0}}};
  const json pos = {{"quantity", "position"}, {"a", tip}, {"along", {0, 1, 0}}};
  using motionvalue::ParseSpec;
  CHECK_THROWS_WITH(
      ParseSpec({{"reading", {{"quantity", "camber"}}}, {"take", "max"}}, true),
      ContainsSubstring("accepted: angle, distance, position, mate"));
  CHECK_THROWS_WITH(ParseSpec({{"reading", pos}, {"take", "mean"}}, true),
                    ContainsSubstring("accepted: at, slope, min, max, span"));
  CHECK_THROWS_WITH(ParseSpec({{"reading", pos}}, true),
                    ContainsSubstring("take: is required"));
  CHECK_THROWS_WITH(ParseSpec({{"reading", pos}, {"take", "slope"}}, true),
                    ContainsSubstring("at: is required"));
  CHECK_THROWS_WITH(
      ParseSpec({{"reading", pos}, {"take", "max"}, {"at", 3}}, true),
      ContainsSubstring("read only by take at and slope"));
  json flat = pos;
  flat["along"] = {0, 0, 0};
  CHECK_THROWS_WITH(ParseSpec({{"reading", flat}, {"take", "max"}}, true),
                    ContainsSubstring("has no length"));
  json both = pos;
  both["a"]["anchor"] = {{"origin", true}};
  CHECK_THROWS_WITH(ParseSpec({{"reading", both}, {"take", "max"}}, true),
                    ContainsSubstring("ONE of `point_mm`"));
  json extra = pos;
  extra["about"] = {0, 0, 1};
  CHECK_THROWS_WITH(ParseSpec({{"reading", extra}, {"take", "max"}}, true),
                    ContainsSubstring("unknown key 'about'"));
}

namespace {

// A link part built from named Explicit Frame features at its joints.
std::unique_ptr<Document> MakeLinkPart(const std::vector<glm::dvec3>& joints) {
  auto doc = std::make_unique<Document>();
  for (size_t i = 0; i < joints.size(); i++) {
    auto fr = std::make_unique<FrameFeature>("j" + std::to_string(i),
                                             FrameKind::Explicit);
    fr->origin[0] = joints[i].x;
    fr->origin[1] = joints[i].y;
    fr->origin[2] = joints[i].z;
    doc->AddFeature(std::move(fr));
  }
  doc->Regenerate();
  return doc;
}

// Planar linkage helper in XY plane (with Frame features at joints).
struct PlanarLinkage {
  std::vector<std::unique_ptr<Document>> parts;
  AssemblyDocument asmDoc;
  std::vector<uint64_t> occ;
  std::vector<uint64_t> mates;
  std::vector<double> angle;

  assembly::PartResolver Parts() const {
    return [this](uint64_t id, uint64_t) -> const Document* {
      return id >= 1 && id <= parts.size() ? parts[id - 1].get() : nullptr;
    };
  }

  void AddLink(const char* name, const std::vector<glm::dvec2>& joints,
               bool fixed = false) {
    const glm::dvec2 o0 = fixed ? glm::dvec2(0.0) : joints[0];
    const double phi = fixed ? 0.0
                             : std::atan2(joints[1].y - joints[0].y,
                                          joints[1].x - joints[0].x);
    const glm::dvec2 x(std::cos(phi), std::sin(phi)), y(-x.y, x.x);
    std::vector<glm::dvec3> local;
    for (const glm::dvec2& j : joints)
      local.emplace_back(glm::dot(j - o0, x), glm::dot(j - o0, y), 0.0);
    parts.push_back(MakeLinkPart(local));
    Occurrence o;
    o.name = name;
    o.partId = parts.size();
    o.fixed = fixed;
    o.position = glm::dvec3(o0, 0.0);
    o.orientation = glm::angleAxis(phi, glm::dvec3(0.0, 0.0, 1.0));
    occ.push_back(asmDoc.AddOccurrence(std::move(o)));
    angle.push_back(phi);
  }

  uint64_t Join(const char* name, size_t a, size_t ja, size_t b, size_t jb) {
    Mate m;
    m.rotation = angle[b] - angle[a];
    m.name = name;
    m.type = MateType::Revolute;
    m.flipped = false;
    m.a.occurrenceId = occ[a];
    m.a.anchor.frameId = parts[a]->GetFeature(ja)->GetId();
    m.b.occurrenceId = occ[b];
    m.b.anchor.frameId = parts[b]->GetFeature(jb)->GetId();
    mates.push_back(asmDoc.AddMate(m));
    return mates.back();
  }

  json FramePoint(size_t k, size_t j) const {
    return {{"occurrence", occ[k]},
            {"anchor", {{"frame", parts[k]->GetFeature(j)->GetId()}}}};
  }
};

// Solve planar four-bar at crank angle `theta2` (elbow-up):
// O2 = (0,0), O4 = (d,0), |O2 A| = r2, |A B| = r3, |O4 B| = r4.
void SolveFourBar(double d, double r2, double r3, double r4, double theta2,
                  glm::dvec2& A, glm::dvec2& B) {
  A = {r2 * std::cos(theta2), r2 * std::sin(theta2)};
  const glm::dvec2 toO4 = glm::dvec2(d, 0.0) - A;
  const double s = glm::length(toO4);
  const double alpha = std::atan2(toO4.y, toO4.x);
  const double c =
      std::clamp((s * s + r3 * r3 - r4 * r4) / (2.0 * s * r3), -1.0, 1.0);
  const double theta3 = alpha + std::acos(c);
  B = A + glm::dvec2(r3 * std::cos(theta3), r3 * std::sin(theta3));
}

// Solve symmetric double-wishbone corner in YZ plane (normal [1, 0, 0])
// for lower wishbone angle `delta` (radians) from built pose.
struct WishboneStatic {
  glm::dvec3 ui{0, 300, 350};
  glm::dvec3 uo0{0, 600, 380};
  glm::dvec3 li{0, 220, 180};
  glm::dvec3 lo0{0, 620, 160};
  glm::dvec3 hub0{0, 650, 270};
  double tyreR = 250.0;
};

// Closed-form roll-centre height of a symmetric double-wishbone corner at
// lower-wishbone deflection `delta` (rad from static).
std::pair<double, double> ClosedFormWishboneRcZ(const WishboneStatic& g,
                                                double delta) {
  const auto yz = [](const glm::dvec3& p) { return glm::dvec2(p.y, p.z); };
  const glm::dvec2 ui = yz(g.ui), li = yz(g.li);
  const double rL = glm::length(yz(g.lo0) - li);
  const double rC = glm::length(yz(g.uo0) - yz(g.lo0));
  const double rU = glm::length(yz(g.uo0) - ui);
  const double a0 = std::atan2(g.lo0.z - g.li.z, g.lo0.y - g.li.y);
  const glm::dvec2 lo =
      li + rL * glm::dvec2(std::cos(a0 + delta), std::sin(a0 + delta));
  const glm::dvec2 toUi = ui - lo;
  const double s = glm::length(toUi);
  const double alpha = std::atan2(toUi.y, toUi.x);
  const double c =
      std::clamp((s * s + rC * rC - rU * rU) / (2.0 * s * rC), -1.0, 1.0);
  // Upright goes up-and-slightly-in from lo0 to uo0 -> elbow-up (+acos)
  // vs -acos: match lo0 -> uo0 orientation.
  const double phiC0 = std::atan2(g.uo0.z - g.lo0.z, g.uo0.y - g.lo0.y);
  const double phiPlus = alpha + std::acos(c);
  const double phiMinus = alpha - std::acos(c);
  const double phiC = std::abs(phiPlus - phiC0) <= std::abs(phiMinus - phiC0)
                          ? phiPlus
                          : phiMinus;
  const glm::dvec2 uo = lo + rC * glm::dvec2(std::cos(phiC), std::sin(phiC));
  const double dPhi = phiC - phiC0;

  // Hub & wheel spin axis rotated with upright around lo.
  const glm::dvec2 hubOff = yz(g.hub0) - yz(g.lo0);
  const double cs = std::cos(dPhi), sn = std::sin(dPhi);
  const glm::dvec2 hub = lo + glm::dvec2(cs * hubOff.x - sn * hubOff.y,
                                         sn * hubOff.x + cs * hubOff.y);
  // Contact patch: lowest point along -Z on circle of axis (cs, sn).
  const glm::dvec2 patch = hub + g.tyreR * glm::dvec2(sn, -cs);

  // Instant centre = intersection of (ui -> uo) and (li -> lo) in YZ.
  const glm::dvec2 d1 = uo - ui, d2 = lo - li;
  const double det = d1.x * d2.y - d1.y * d2.x;
  const double t1 = ((li.x - ui.x) * d2.y - (li.y - ui.y) * d2.x) / det;
  const glm::dvec2 ic = ui + t1 * d1;

  // Line from patch through ic meets symmetry plane y = 0 at RC height.
  const double rcZ =
      patch.y + (ic.y - patch.y) * (0.0 - patch.x) / (ic.x - patch.x);
  return {hub.y, rcZ};
}

} // namespace

TEST_CASE("four-bar coupler instant centre agrees across three constructions "
          "and refuses at a parallelogram",
          "[motion][requirements]") {
  const double d = 100.0, r2 = 40.0, r3 = 90.0, r4 = 70.0;
  const double theta20 = angles::ToRadians(50.0);
  glm::dvec2 A0, B0;
  SolveFourBar(d, r2, r3, r4, theta20, A0, B0);

  PlanarLinkage fourBar;
  fourBar.AddLink("ground", {{0, 0}, {d, 0}}, true);
  fourBar.AddLink("crank", {{0, 0}, A0});
  fourBar.AddLink("coupler", {A0, B0});
  fourBar.AddLink("rocker", {{d, 0}, B0});
  const uint64_t drive = fourBar.Join("crank_pivot", 0, 0, 1, 0);
  fourBar.Join("pin_a", 1, 1, 2, 0);
  fourBar.Join("pin_b", 2, 1, 3, 1);
  fourBar.Join("rocker_pivot", 3, 0, 0, 1);

  MotionStudy study;
  study.id = 101;
  study.driverMate = drive;
  study.driverDof = MateDof::Rotation;
  study.from = angles::ToRadians(-25.0);
  study.to = angles::ToRadians(25.0);
  study.samples = 101;
  study.checkClash = false;
  const motion::Result res =
      motion::Run(fourBar.asmDoc, fourBar.Parts(), nullptr, study);
  REQUIRE(res.error.empty());
  REQUIRE(res.samples.size() == 101);

  const json O2 = fourBar.FramePoint(0, 0);
  const json O4 = fourBar.FramePoint(0, 1);
  const json A = fourBar.FramePoint(1, 1);
  const json B = fourBar.FramePoint(2, 1);
  const json zPlane = {{"normal", {0, 0, 1}}};

  const json icDirect = {
      {"instant_centre", {{"of", fourBar.occ[2]}, {"plane", zPlane}}}};
  const json icRelGround = {{"instant_centre",
                             {{"of", fourBar.occ[2]},
                              {"relative_to", fourBar.occ[0]},
                              {"plane", zPlane}}}};
  const json icCranks = {
      {"intersect", {{{"through", {O2, A}}}, {{"through", {O4, B}}}}},
      {"plane", zPlane}};
  const json lineA = {
      {"point", A},
      {"direction",
       {{"square_to",
         {{"direction", {{"velocity", {{"of", A}}}}}, {"in", zPlane}}}}}};
  const json lineB = {
      {"point", B},
      {"direction",
       {{"square_to",
         {{"direction", {{"velocity", {{"of", B}}}}}, {"in", zPlane}}}}}};
  const json icVel = {{"intersect", {lineA, lineB}}, {"plane", zPlane}};

  const auto evalPt = [&](const json& pt, const glm::dvec3& along) {
    const motionvalue::Spec spec =
        motionvalue::ParseSpec({{"reading",
                                 {{"quantity", "position"},
                                  {"a", pt},
                                  {"along", {along.x, along.y, along.z}}}},
                                {"take", "min"}},
                               true);
    return motionvalue::Evaluate(fourBar.asmDoc, fourBar.Parts(), nullptr,
                                 study, res, spec);
  };

  const auto xDirect = evalPt(icDirect, {1, 0, 0});
  const auto yDirect = evalPt(icDirect, {0, 1, 0});
  const auto xRel = evalPt(icRelGround, {1, 0, 0});
  const auto xCranks = evalPt(icCranks, {1, 0, 0});
  const auto yCranks = evalPt(icCranks, {0, 1, 0});
  const auto xVel = evalPt(icVel, {1, 0, 0});
  const auto yVel = evalPt(icVel, {0, 1, 0});

  REQUIRE(xDirect.pointsMm.has_value());
  REQUIRE(xCranks.pointsMm.has_value());
  REQUIRE(xVel.pointsMm.has_value());
  for (size_t i = 0; i < xDirect.y.size(); i++) {
    CHECK(xDirect.y[i] == Approx(xCranks.y[i]).margin(1e-2));
    CHECK(yDirect.y[i] == Approx(yCranks.y[i]).margin(1e-2));
    CHECK(xDirect.y[i] == Approx(xRel.y[i]).margin(1e-6));
    CHECK(xDirect.y[i] == Approx(xVel.y[i]).margin(1e-2));
    CHECK(yDirect.y[i] == Approx(yVel.y[i]).margin(1e-2));
    CHECK((*xDirect.pointsMm)[i].x == Approx(xDirect.y[i]));
    CHECK((*xDirect.pointsMm)[i].y == Approx(yDirect.y[i]));
  }

  // Relative instant centre of coupler wrt crank is pin A.
  const json icCouplerRelCrank = {{"instant_centre",
                                   {{"of", fourBar.occ[2]},
                                    {"relative_to", fourBar.occ[1]},
                                    {"plane", zPlane}}}};
  const auto distToPinA = motionvalue::Evaluate(
      fourBar.asmDoc, fourBar.Parts(), nullptr, study, res,
      motionvalue::ParseSpec(
          {{"reading",
            {{"quantity", "distance"}, {"a", icCouplerRelCrank}, {"b", A}}},
           {"take", "max"}},
          true));
  for (double dist : distToPinA.y)
    CHECK(dist == Approx(0.0).margin(1e-2));

  // Parallelogram four-bar: coupler only translates, crank lines are parallel.
  PlanarLinkage para;
  para.AddLink("ground", {{0, 0}, {100, 0}}, true);
  para.AddLink("crank", {{0, 0}, {20, 40}});
  para.AddLink("coupler", {{20, 40}, {120, 40}});
  para.AddLink("rocker", {{100, 0}, {120, 40}});
  const uint64_t pDrive = para.Join("crank_pivot", 0, 0, 1, 0);
  para.Join("pin_a", 1, 1, 2, 0);
  para.Join("pin_b", 2, 1, 3, 1);
  para.Join("rocker_pivot", 3, 0, 0, 1);

  MotionStudy pStudy;
  pStudy.id = 102;
  pStudy.driverMate = pDrive;
  pStudy.driverDof = MateDof::Rotation;
  pStudy.from = angles::ToRadians(-15.0);
  pStudy.to = angles::ToRadians(15.0);
  pStudy.samples = 17;
  pStudy.checkClash = false;
  const motion::Result pRes =
      motion::Run(para.asmDoc, para.Parts(), nullptr, pStudy);
  REQUIRE(pRes.error.empty());

  const json pIc = {
      {"instant_centre", {{"of", para.occ[2]}, {"plane", zPlane}}}};
  CHECK_THROWS_WITH(
      motionvalue::Evaluate(
          para.asmDoc, para.Parts(), nullptr, pStudy, pRes,
          motionvalue::ParseSpec(
              {{"reading",
                {{"quantity", "position"}, {"a", pIc}, {"along", {0, 1, 0}}}}},
              false)),
      ContainsSubstring("only translates"));

  // Parallel lines (within 1e-9) in intersect are refused.
  const json parallelCross = {
      {"intersect",
       {{{"point", {{"occurrence", para.occ[0]}, {"point_mm", {0, 0, 0}}}},
         {"direction", {1, 0, 0}}},
        {{"point", {{"occurrence", para.occ[0]}, {"point_mm", {0, 50, 0}}}},
         {"direction", {1, 5e-10, 0}}}}},
      {"plane", zPlane}};
  CHECK_THROWS_WITH(
      motionvalue::Evaluate(para.asmDoc, para.Parts(), nullptr, pStudy, pRes,
                            motionvalue::ParseSpec({{"reading",
                                                     {{"quantity", "position"},
                                                      {"a", parallelCross},
                                                      {"along", {0, 1, 0}}}}},
                                                   false)),
      ContainsSubstring("parallel"));
}

TEST_CASE("symmetric double wishbone roll-centre height and migration slope",
          "[motion][requirements]") {
  const WishboneStatic g;
  // Build in YZ plane by rotating XY-plane Frame points or placing YZ Explicit
  // Frames directly, with a revolute mate axis along world X ([1, 0, 0]).
  // FrameFeature's Z axis is the revolute axis: use orientation so Frame Z = X.
  const glm::dquat zAsX =
      glm::angleAxis(angles::ToRadians(90.0), glm::dvec3(0, 1, 0));
  auto makePart = [&](const std::vector<glm::dvec3>& pts) {
    auto doc = std::make_unique<Document>();
    for (size_t i = 0; i < pts.size(); i++) {
      auto fr = std::make_unique<FrameFeature>("f" + std::to_string(i),
                                               FrameKind::Explicit);
      fr->origin[0] = pts[i].x;
      fr->origin[1] = pts[i].y;
      fr->origin[2] = pts[i].z;
      // Align Frame Z with world +X so revolute joints turn in the YZ plane.
      fr->zAxis = {1, 0, 0};
      fr->xAxis = {0, 0, -1};
      doc->AddFeature(std::move(fr));
    }
    doc->Regenerate();
    return doc;
  };

  std::vector<std::unique_ptr<Document>> parts;
  AssemblyDocument asmDoc;
  const auto partsResolver = [&](uint64_t id, uint64_t) -> const Document* {
    return id >= 1 && id <= parts.size() ? parts[id - 1].get() : nullptr;
  };
  const auto addOcc = [&](const char* name, std::unique_ptr<Document> doc,
                          bool fixed) {
    parts.push_back(std::move(doc));
    Occurrence o;
    o.name = name;
    o.partId = parts.size();
    o.fixed = fixed;
    return asmDoc.AddOccurrence(std::move(o));
  };
  (void)zAsX;
  const uint64_t chassis = addOcc("chassis", makePart({g.ui, g.li}), true);
  const uint64_t lca = addOcc("lca", makePart({g.li, g.lo0}), false);
  const uint64_t uca = addOcc("uca", makePart({g.ui, g.uo0}), false);
  const uint64_t upright =
      addOcc("upright", makePart({g.lo0, g.uo0, g.hub0}), false);

  const auto join = [&](const char* name, uint64_t oa, size_t pa, size_t fa,
                        uint64_t ob, size_t pb, size_t fb) {
    Mate m;
    m.name = name;
    m.type = MateType::Revolute;
    m.flipped = false;
    m.a.occurrenceId = oa;
    m.a.anchor.frameId = parts[pa]->GetFeature(fa)->GetId();
    m.b.occurrenceId = ob;
    m.b.anchor.frameId = parts[pb]->GetFeature(fb)->GetId();
    return asmDoc.AddMate(m);
  };
  const uint64_t drive = join("lca_in", chassis, 0, 1, lca, 1, 0);
  join("uca_in", chassis, 0, 0, uca, 2, 0);
  join("lca_out", lca, 1, 1, upright, 3, 0);
  join("uca_out", uca, 2, 1, upright, 3, 1);

  MotionStudy study;
  study.id = 201;
  study.driverMate = drive;
  study.driverDof = MateDof::Rotation;
  study.from = angles::ToRadians(-5.0);
  study.to = angles::ToRadians(5.0);
  study.samples = 41;
  study.checkClash = false;
  const motion::Result res = motion::Run(asmDoc, partsResolver, nullptr, study);
  REQUIRE(res.error.empty());

  const json hub = {{"occurrence", upright},
                    {"anchor", {{"frame", parts[3]->GetFeature(2)->GetId()}}}};
  const json uiPt = {{"occurrence", chassis},
                     {"anchor", {{"frame", parts[0]->GetFeature(0)->GetId()}}}};
  const json liPt = {{"occurrence", chassis},
                     {"anchor", {{"frame", parts[0]->GetFeature(1)->GetId()}}}};
  const json uoPt = {{"occurrence", upright},
                     {"anchor", {{"frame", parts[3]->GetFeature(1)->GetId()}}}};
  const json loPt = {{"occurrence", upright},
                     {"anchor", {{"frame", parts[3]->GetFeature(0)->GetId()}}}};

  const json patchL = {
      {"lowest_on",
       {{"circle",
         {{"centre", hub},
          {"axis", {{"occurrence", upright}, {"direction", {0, 1, 0}}}},
          {"radius_mm", g.tyreR}}},
        {"along", {0, 0, -1}}}}};
  const json frontPlane = {{"normal", {1, 0, 0}}};
  const json symPlane = {{"normal", {0, 1, 0}}};

  // Contact patch velocity -> square_to -> line, intersected with its mirror.
  const json lineL = {{"point", patchL},
                      {"direction",
                       {{"square_to",
                         {{"direction", {{"velocity", {{"of", patchL}}}}},
                          {"in", frontPlane}}}}}};
  const json lineR = {
      {"point", {{"mirror", {{"point", patchL}, {"plane", symPlane}}}}},
      {"direction",
       {{"mirror",
         {{"direction", lineL.at("direction")}, {"plane", symPlane}}}}}};
  const json rc = {{"intersect", {lineL, lineR}}, {"plane", frontPlane}};

  // Same RC built from link lines (ui--uo x li--lo) + mirror.
  const json icLinks = {
      {"intersect", {{{"through", {uiPt, uoPt}}}, {{"through", {liPt, loPt}}}}},
      {"plane", frontPlane}};
  const json rcLinks = {
      {"intersect",
       {{{"through", {patchL, icLinks}}},
        {{"through",
          {{{"mirror", {{"point", patchL}, {"plane", symPlane}}}},
           {{"mirror", {{"point", icLinks}, {"plane", symPlane}}}}}}}}},
      {"plane", frontPlane}};

  const json rcZ = {{"quantity", "position"}, {"a", rc}, {"along", {0, 0, 1}}};
  const json rcLinksZ = {
      {"quantity", "position"}, {"a", rcLinks}, {"along", {0, 0, 1}}};
  const json wheelTravel = {
      {"quantity", "position"}, {"a", hub}, {"along", {0, 0, 1}}};

  const auto [hubStatic, rcStatic] = ClosedFormWishboneRcZ(g, 0.0);
  const auto [hubPlus, rcPlus] = ClosedFormWishboneRcZ(g, 1e-4);
  const auto [hubMinus, rcMinus] = ClosedFormWishboneRcZ(g, -1e-4);
  const double fdSlope = (rcPlus - rcMinus) / (hubPlus - hubMinus);

  const motionvalue::Spec rcAtSpec =
      motionvalue::ParseSpec({{"reading", rcZ},
                              {"against", wheelTravel},
                              {"take", "at"},
                              {"at", hubStatic}},
                             true);
  const motionvalue::Series rcSeries = motionvalue::Evaluate(
      asmDoc, partsResolver, nullptr, study, res, rcAtSpec);
  REQUIRE(rcSeries.pointsMm.has_value());
  CHECK(motionvalue::TakeOf(rcSeries, rcAtSpec).value ==
        Approx(rcStatic).margin(5e-2));
  CHECK((*rcSeries.pointsMm)[20].y == Approx(0.0).margin(1e-6));
  CHECK((*rcSeries.pointsMm)[20].z == Approx(rcStatic).margin(1e-2));

  const motionvalue::Spec rcLinksAt =
      motionvalue::ParseSpec({{"reading", rcLinksZ},
                              {"against", wheelTravel},
                              {"take", "at"},
                              {"at", hubStatic}},
                             true);
  CHECK(
      motionvalue::TakeOf(motionvalue::Evaluate(asmDoc, partsResolver, nullptr,
                                                study, res, rcLinksAt),
                          rcLinksAt)
          .value == Approx(rcStatic).margin(1e-2));

  const motionvalue::Spec rcSlopeSpec =
      motionvalue::ParseSpec({{"reading", rcZ},
                              {"against", wheelTravel},
                              {"take", "slope"},
                              {"at", hubStatic}},
                             true);
  const double gotSlope = motionvalue::TakeOf(rcSeries, rcSlopeSpec).value;
  CHECK((gotSlope > 0.0) == (fdSlope > 0.0));
  CHECK(gotSlope == Approx(fdSlope).margin(1e-2));
}

TEST_CASE("lowest_on, mirror, and formula readings match closed forms",
          "[motion][requirements]") {
  const Rig r = MakeRig(10, 40, 31);
  // Circle on arm centred at (10, 0, 0) with local axis (0, 1, 0), radius 5.
  // At 30 deg (sample 20) about Z, local Y points along (-sin 30, cos 30, 0).
  // `along` = (0, 1, 0): radial component is
  //   (0, 1, 0) - cos(30) * (-sin(30), cos(30), 0)
  //   = (sin(30)*cos(30), sin^2(30), 0) -> unit = (cos 30, sin 30, 0).
  const json lowest = {
      {"lowest_on",
       {{"circle",
         {{"centre", Tip(r.arm)},
          {"axis", {{"occurrence", r.arm}, {"direction", {0, 1, 0}}}},
          {"radius_mm", 5.0}}},
        {"along", {0, 1, 0}}}}};
  const double t30 = angles::ToRadians(30.0);
  const glm::dvec3 expectedLowest(10.0 * std::cos(t30) + 5.0 * std::cos(t30),
                                  10.0 * std::sin(t30) + 5.0 * std::sin(t30),
                                  0.0);
  const auto sLow = motionvalue::Evaluate(
      r.asmDoc, nullptr, nullptr, r.study, r.result,
      motionvalue::ParseSpec(
          {{"reading",
            {{"quantity", "position"}, {"a", lowest}, {"along", {1, 0, 0}}}}},
          false));
  REQUIRE(sLow.pointsMm.has_value());
  CHECK(sLow.y[20] == Approx(expectedLowest.x));
  CHECK((*sLow.pointsMm)[20].x == Approx(expectedLowest.x));
  CHECK((*sLow.pointsMm)[20].y == Approx(expectedLowest.y));
  CHECK((*sLow.pointsMm)[20].z == Approx(0.0).margin(1e-12));

  // Mirror across plane x = 3 (normal [1, 0, 0], through [3, 0, 0] on frame).
  const json mirroredPt = {
      {"mirror",
       {{"point", Tip(r.arm)},
        {"plane",
         {{"normal", {1, 0, 0}},
          {"through", {{"occurrence", r.frame}, {"point_mm", {3, 0, 0}}}}}}}}};
  const auto sMir =
      motionvalue::Evaluate(r.asmDoc, nullptr, nullptr, r.study, r.result,
                            motionvalue::ParseSpec({{"reading",
                                                     {{"quantity", "position"},
                                                      {"a", mirroredPt},
                                                      {"along", {1, 0, 0}}}}},
                                                   false));
  CHECK(sMir.y[20] == Approx(6.0 - 10.0 * std::cos(t30)));

  // Mirror a direction across plane with normal [0, 1, 0].
  const json mirDir = {
      {"mirror",
       {{"direction", {{"occurrence", r.arm}, {"direction", {1, 0, 0}}}},
        {"plane", {{"normal", {0, 1, 0}}}}}}};
  const auto sMirDir =
      motionvalue::Evaluate(r.asmDoc, nullptr, nullptr, r.study, r.result,
                            motionvalue::ParseSpec({{"reading",
                                                     {{"quantity", "angle"},
                                                      {"a", mirDir},
                                                      {"b", {1, 0, 0}},
                                                      {"about", {0, 0, 1}}}}},
                                                   false));
  CHECK(sMirDir.y[20] == Approx(-30.0));

  // Formula reading over named readings + project variables.
  const SymbolTable vars{
      {"wheelbase", 1550.0}, {"cog_h", 300.0}, {"bias", 0.65}};
  const json formulaSpec = {
      {"readings",
       {{"ang",
         {{"quantity", "angle"},
          {"a", {{"occurrence", r.arm}, {"direction", {1, 0, 0}}}},
          {"b", {1, 0, 0}},
          {"about", {0, 0, 1}}}},
        {"pos",
         {{"quantity", "position"}, {"a", Tip(r.arm)}, {"along", {0, 1, 0}}}}}},
      {"expression", "tan(ang) * wheelbase / cog_h * bias * 100 + pos"},
      {"unit", "%"},
      {"take", "at"},
      {"at", 30.0}};
  const motionvalue::Spec parsed = motionvalue::ParseSpec(formulaSpec, true);
  const motionvalue::Series sf = motionvalue::Evaluate(
      r.asmDoc, nullptr, nullptr, r.study, r.result, parsed, vars);
  const motionvalue::Value vf = motionvalue::TakeOf(sf, parsed);
  const double expected =
      std::tan(t30) * 1550.0 / 300.0 * 0.65 * 100.0 + 10.0 * std::sin(t30);
  CHECK(vf.value == Approx(expected));
  CHECK(vf.unit == "%");

  // Formula without explicit `unit` defaults to unitless.
  json noUnit = formulaSpec;
  noUnit.erase("unit");
  const motionvalue::Spec noUnitSpec = motionvalue::ParseSpec(noUnit, true);
  CHECK(motionvalue::Evaluate(r.asmDoc, nullptr, nullptr, r.study, r.result,
                              noUnitSpec, vars)
            .yUnit == "unitless");
}

TEST_CASE("constructed motion value refusals name accepted constructions",
          "[motion][requirements]") {
  const json tip = {{"occurrence", 2}, {"point_mm", {1, 0, 0}}};
  const json pos = {{"quantity", "position"}, {"a", tip}, {"along", {0, 1, 0}}};
  using motionvalue::ParseSpec;

  // Unknown point construction names accepted constructions.
  json badPt = pos;
  badPt["a"] = {{"centroid", {{"of", 2}}}};
  CHECK_THROWS_WITH(
      ParseSpec({{"reading", badPt}, {"take", "max"}}, true),
      ContainsSubstring("intersect, instant_centre, lowest_on, mirror"));

  // Unknown direction construction names accepted constructions.
  json badDir = {{"quantity", "angle"},
                 {"a", {{"tangent", {{"of", tip}}}}},
                 {"b", {1, 0, 0}}};
  CHECK_THROWS_WITH(ParseSpec({{"reading", badDir}, {"take", "max"}}, true),
                    ContainsSubstring("velocity, square_to, mirror"));

  // Unknown line shape names accepted line forms.
  json badLine = pos;
  badLine["a"] = {{"intersect", {{{"ray", tip}}, {{"through", {tip, tip}}}}},
                  {"plane", {{"normal", {0, 0, 1}}}}};
  CHECK_THROWS_WITH(
      ParseSpec({{"reading", badLine}, {"take", "max"}}, true),
      ContainsSubstring("{through: [point, point]} or {point, direction}"));

  // Formula vs reading errors.
  CHECK_THROWS_WITH(ParseSpec({{"reading", pos},
                               {"readings", {{"x", pos}}},
                               {"expression", "x"},
                               {"take", "max"}},
                              true),
                    ContainsSubstring("ONE of `reading` and a formula"));
  CHECK_THROWS_WITH(
      ParseSpec({{"readings", {{"x", pos}}}, {"take", "max"}}, true),
      ContainsSubstring("needs both `readings`"));
  CHECK_THROWS_WITH(ParseSpec({{"readings", {{"sin", pos}}},
                               {"expression", "sin"},
                               {"take", "max"}},
                              true),
                    ContainsSubstring("not a name an expression can use"));
  CHECK_THROWS_WITH(
      ParseSpec(
          {{"readings", {{"x", pos}}}, {"expression", "x +"}, {"take", "max"}},
          true),
      ContainsSubstring("does not parse"));
  CHECK_THROWS_WITH(
      ParseSpec({{"reading", pos}, {"unit", "%"}, {"take", "max"}}, true),
      ContainsSubstring("only for a formula reading"));

  // Non-positive circle radius in lowest_on.
  json badRad = pos;
  badRad["a"] = {
      {"lowest_on",
       {{"circle", {{"centre", tip}, {"axis", {0, 1, 0}}, {"radius_mm", 0.0}}},
        {"along", {0, 0, -1}}}}};
  CHECK_THROWS_WITH(ParseSpec({{"reading", badRad}, {"take", "max"}}, true),
                    ContainsSubstring("more than 0 mm"));

  // Runtime geometric refusals: square_to along normal, lowest_on along axis.
  const Rig r = MakeRig(0, 20, 5);
  json alongNormal = pos;
  alongNormal["a"] = {
      {"lowest_on",
       {{"circle",
         {{"centre", Tip(r.arm)}, {"axis", {0, 0, 1}}, {"radius_mm", 5.0}}},
        {"along", {0, 0, 1}}}}};
  CHECK_THROWS_WITH(Run(r, {{"reading", alongNormal}}),
                    ContainsSubstring("circle's axis"));

  const json sqSame = {
      {"quantity", "angle"},
      {"a",
       {{"square_to",
         {{"direction", {0, 0, 1}}, {"in", {{"normal", {0, 0, 1}}}}}}}},
      {"b", {1, 0, 0}}};
  CHECK_THROWS_WITH(Run(r, {{"reading", sqSame}}),
                    ContainsSubstring("plane's normal"));
}

TEST_CASE("motion_value requirements accept formula readings and respect "
          "shadowing",
          "[motion][requirements]") {
  const json px = {{"quantity", "position"},
                   {"a", {{"occurrence", 2}, {"point_mm", {10, 0, 0}}}},
                   {"along", {1, 0, 0}}};
  req::Requirement req;
  req.id = 1;
  req.name = "formula mv";
  req.bound.kind = "at_most";
  req.bound.value = 100.0;
  req.measure = {{"kind", "motion_value"},
                 {"document", 1},
                 {"study", 99},
                 {"readings", {{"x", px}}},
                 {"expression", "x * k_scale"},
                 {"unit", "mm"},
                 {"take", "at"},
                 {"at", 30.0}};
  req::Validate(req.measure, req.bound);
  CHECK(req::ReadsName(req, "k_scale"));
  CHECK_FALSE(req::ReadsName(req, "x")); // `x` is shadowed by readings.x
  CHECK(req::RenameIn(req, "k_scale", "k_new"));
  CHECK(req.measure.at("expression").get<std::string>() == "x * k_new");
  CHECK_FALSE(req::RenameIn(req, "x", "x_proj"));
  CHECK(req.measure.at("expression").get<std::string>() == "x * k_new");
}
