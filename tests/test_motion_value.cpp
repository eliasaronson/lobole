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
#include "core/MotionValue.h"
#include "core/Occurrence.h"

#include <glm/gtc/matrix_transform.hpp>

#include <cmath>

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
