// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// The size that builds, past the blends
// (docs/modeling/README.md#the-size-that-fits): a Draft's angle, an Offset
// Face's distance, a taper and a Rib's thickness that do not build say the size
// that does. Each case checks the answer by what it is for -- the size is
// built, to the closed-form volume where there is one, and 2 % past it is not
// -- and the search by what it may cost (fit::Budget).

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "CostCheck.h"
#include "TestPaths.h"
#include "core/Document.h"
#include "core/ElementHistory.h"
#include "core/Measure.h"
#include "core/SizeFit.h"
#include "core/features/DraftFeature.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/FilletFeature.h"
#include "core/features/OffsetFaceFeature.h"
#include "core/features/RibFeature.h"
#include "core/features/SketchFeature.h"
#include "core/io/Serialization.h"

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepTools.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinRel;

namespace {

// The face of `b` whose plane has normal `n` and passes through `p`.
std::string PlaneFace(const Body& b, const glm::dvec3& n, const glm::dvec3& p) {
  for (const auto& [i, name] : b.elementMap.names) {
    glm::dvec3 c, fn, u;
    if (b.shape.FacePlane(i, c, fn, u) &&
        glm::length(glm::normalize(fn) - n) < 1e-6 &&
        std::abs(glm::dot(c - p, n)) < 1e-6)
      return name;
  }
  return {};
}

std::string Brep(const CADShape& s) {
  std::ostringstream out;
  BRepTools::Write(s.GetShape(), out);
  return out.str();
}

// A 30 x 20 x 10 block with a pocket 2 mm in from every side, 8 deep: its
// walls are 2 mm thick.
Body PocketedBlock() {
  const TopoDS_Shape block = BRepPrimAPI_MakeBox(30.0, 20.0, 10.0).Shape();
  const TopoDS_Shape pocket =
      BRepPrimAPI_MakeBox(gp_Pnt(2, 2, 2), gp_Pnt(28, 18, 11)).Shape();
  Body b;
  b.name = "Block";
  b.createdBy = 1;
  b.shape = CADShape(BRepAlgoAPI_Cut(block, pocket).Shape());
  topo::NamePrimitiveElements(b.shape, "1", b.elementMap);
  return b;
}

struct Tapered {
  Document doc;
  ExtrudeFeature* ext = nullptr;
};

void TaperedSquare(Tapered& t, double a, double length, double deg) {
  auto sk = std::make_unique<SketchFeature>("S", SketchPlane(PlaneType::XY));
  const glm::dvec2 p[4] = {
      {-a / 2, -a / 2}, {a / 2, -a / 2}, {a / 2, a / 2}, {-a / 2, a / 2}};
  for (int i = 0; i < 4; ++i)
    sk->AddEntity(sketch::Line{p[i], p[(i + 1) % 4]});
  t.doc.AddFeature(std::move(sk));
  auto ext = std::make_unique<ExtrudeFeature>("T", t.doc.GetFeature(0)->GetId(),
                                              length, ExtrudeMode::NewBody);
  ext->taperDeg = deg;
  t.doc.AddFeature(std::move(ext));
  t.ext = dynamic_cast<ExtrudeFeature*>(t.doc.GetFeature(1));
}

// The frustum a square of side a leaned in by `deg` over `length` sweeps.
double Frustum(double a, double length, double deg) {
  const double k = std::tan(deg * std::numbers::pi / 180.0);
  return (std::pow(a, 3) - std::pow(a - 2 * k * length, 3)) / (6 * k);
}

} // namespace

TEST_CASE("RoundUp3 keeps three significant digits, upward", "[fit]") {
  CHECK(fit::RoundUp3(1.4925) == 1.5);
  CHECK(fit::RoundUp3(2.866025) == 2.87);
  CHECK(fit::RoundUp3(10.0) == 10.0);
  CHECK(fit::RoundUp3(0.0123001) == 0.0124);
}

TEST_CASE("The search spends at most three times the failing build",
          "[fit][budget]") {
  NOT_A_COST_CHECK("a fake clock: the budget's arithmetic, not a timing");
  double now = 0.0;
  const auto clock = [&] { return now; };
  // Each candidate costs what the failing build did: three of them.
  for (const double draw : {0.2, 1.0, 3.9}) {
    INFO("draw " << draw);
    now = 0.0;
    fit::Budget budget(draw, clock);
    int built = 0;
    fit::LargestThatBuilds(
        100.0, std::nullopt,
        [&](double) {
          now += draw;
          ++built;
          return false;
        },
        [&] { return budget.Spent(); }, {.steps = 20});
    CHECK(budget.SpentS() <= budget.AllowanceS() + 1e-12);
    CHECK(budget.SpentS() <= std::max(fit::kSearchLeastS, 3.0 * draw) + 1e-12);
    CHECK(built >= 1);
  }
  // Past 4 s the failing build is not searched at all.
  now = 0.0;
  fit::Budget none(4.5, clock);
  CHECK(none.None());
  CHECK(none.Spent());
  int built = 0;
  fit::LargestThatBuilds(
      100.0, std::nullopt,
      [&](double) {
        ++built;
        return false;
      },
      [&] { return none.Spent(); });
  CHECK(built == 0);
}

TEST_CASE("A taper past its closing angle names the largest that builds",
          "[extrude][taper][fit]") {
  // A 20 mm square over 10 mm closes at atan(10 / 10) = 45 degrees.
  Tapered t;
  TaperedSquare(t, 20.0, 10.0, 50.0);
  INFO(t.ext->GetError());
  REQUIRE(t.ext->GetFitHint().has_value());
  const FitHint h = *t.ext->GetFitHint();
  CHECK(h.param == "taper_deg");
  CHECK(h.unit == "deg");
  CHECK(h.side == "at_most");
  CHECK(h.basis == "bound");
  CHECK(h.askedMm == 50.0);
  REQUIRE(h.fitsMm.has_value());
  CHECK(*h.fitsMm < 45.0);
  CHECK(*h.fitsMm > 44.0);
  CHECK_THAT(t.ext->GetError(), ContainsSubstring("under 45 degrees"));
  CHECK_THAT(t.ext->GetError(),
             ContainsSubstring("the largest taper that builds is " +
                               fit::Mm(*h.fitsMm) + "°"));
  // 2 % past it does not build; at it, the frustum's volume.
  t.ext->taperDeg = *h.fitsMm * 1.02;
  CHECK_FALSE(t.doc.Regenerate());
  t.ext->taperDeg = *h.fitsMm;
  REQUIRE(t.doc.Regenerate());
  CHECK_FALSE(t.ext->GetFitHint().has_value());
  CHECK_THAT(t.doc.GetBodies()[0].shape.Volume(),
             WithinRel(Frustum(20.0, 10.0, *h.fitsMm), 1e-6));
  // Leaning out the same: the size keeps its sign.
  Tapered out;
  auto sk = std::make_unique<SketchFeature>("S", SketchPlane(PlaneType::XY));
  {
    const glm::dvec2 p[4] = {{-10, -10}, {10, -10}, {10, 10}, {-10, 10}};
    for (int i = 0; i < 4; ++i)
      sk->AddEntity(sketch::Line{p[i], p[(i + 1) % 4]});
    sk->AddEntity(sketch::Circle{{0, 0}, 4.0});
  }
  out.doc.AddFeature(std::move(sk));
  auto ext = std::make_unique<ExtrudeFeature>(
      "T", out.doc.GetFeature(0)->GetId(), 10.0, ExtrudeMode::NewBody);
  ext->taperDeg = -25.0;
  out.doc.AddFeature(std::move(ext));
  const auto* e = dynamic_cast<ExtrudeFeature*>(out.doc.GetFeature(1));
  REQUIRE(e->GetFitHint().has_value());
  REQUIRE(e->GetFitHint()->fitsMm.has_value());
  CHECK(*e->GetFitHint()->fitsMm < 0.0);
  CHECK(*e->GetFitHint()->fitsMm > -21.81);
}

TEST_CASE("An inward offset through the body names the largest that builds",
          "[direct_edit][fit]") {
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("B", glm::vec3(0), 20, 20, 20));
  REQUIRE(doc.Regenerate());
  const uint64_t id = doc.GetFeature(0)->GetId();
  const std::string top = PlaneFace(doc.GetBodies()[0], {0, 0, 1}, {0, 0, 20});
  REQUIRE_FALSE(top.empty());
  const std::string before = Brep(doc.GetBodies()[0].shape);
  doc.AddFeature(std::make_unique<OffsetFaceFeature>(
      "Off", id, std::vector<ElementRef>{{id, top}}, -25.0));
  auto* off = dynamic_cast<OffsetFaceFeature*>(doc.GetFeature(1));
  INFO(off->GetError());
  REQUIRE(off->GetFitHint().has_value());
  const FitHint h = *off->GetFitHint();
  CHECK(h.param == "distance_mm");
  CHECK(h.unit == "mm");
  CHECK(h.basis == "bound");
  CHECK(h.askedMm == -25.0);
  REQUIRE(h.fitsMm.has_value());
  CHECK(*h.fitsMm > -20.0);
  CHECK(*h.fitsMm < -19.0);
  // The fact stays in the sentence, the size after it.
  CHECK_THAT(off->GetError(), ContainsSubstring("it is 20 mm thick there; "
                                                "the largest offset that "
                                                "builds is " +
                                                fit::Mm(*h.fitsMm) + " mm"));
  // The search left the body it was handed as it found it, and cost no
  // more than the budget's half second: nothing was built at -25.
  CHECK(Brep(doc.GetBodies()[0].shape) == before);
  CHECK_COST(fit::LastSearchCost().searchS <= fit::kSearchLeastS + 0.05);
  // 2 % past it does not build; at it, the block that is left.
  off->distance = *h.fitsMm * 1.02;
  CHECK_FALSE(doc.Regenerate());
  off->distance = *h.fitsMm;
  REQUIRE(doc.Regenerate());
  CHECK_THAT(doc.GetBodies()[0].shape.Volume(),
             WithinRel(400.0 * (20.0 + *h.fitsMm), 1e-6));
}

TEST_CASE("A draft that runs a wall into the pocket beside it names the "
          "angle that builds",
          "[draft][fit]") {
  const Body block = PocketedBlock();
  const std::string wall = PlaneFace(block, {-1, 0, 0}, {0, 0, 0});
  REQUIRE_FALSE(wall.empty());
  const std::string before = Brep(block.shape);
  std::vector<std::unique_ptr<Feature>> none;
  // The wall's top moves 10 tan(a): into the pocket past atan(2 / 10).
  const double limit = std::atan(0.2) * 180.0 / std::numbers::pi;
  const auto draftAt = [&](double deg, DraftFeature& d) {
    std::vector<Body> bodies{block};
    d.angleDeg = deg;
    RegenContext ctx{bodies, none, 0};
    const bool ok = d.Execute(ctx);
    return std::pair{ok, ok ? bodies[0].shape.Volume() : 0.0};
  };
  for (const double sign : {1.0, -1.0}) {
    INFO("sign " << sign);
    DraftFeature d("D", 1, {ElementRef{1, wall}}, 30.0);
    const auto [ok, v] = draftAt(sign * 30.0, d);
    if (ok)
      continue; // leaning out: nothing in the way
    INFO(d.GetError());
    REQUIRE(d.GetFitHint().has_value());
    const FitHint h = *d.GetFitHint();
    CHECK(h.param == "angle_deg");
    CHECK(h.unit == "deg");
    REQUIRE(h.fitsMm.has_value());
    CHECK(sign * *h.fitsMm > 0.0);
    CHECK(std::abs(*h.fitsMm) <= limit * 1.001);
    CHECK_THAT(d.GetError(), ContainsSubstring("the largest angle that builds "
                                               "is " +
                                               fit::Mm(*h.fitsMm) + "°"));
    // The body handed in is as it was.
    CHECK(Brep(block.shape) == before);
    // What the search cost: inside three times the failing build, at least
    // the budget's half second (docs/modeling/README.md#what-a-search-costs).
    const fit::SearchCost cost = fit::LastSearchCost();
    CHECK_COST(cost.searchS <=
               std::max(fit::kSearchLeastS, 3.0 * cost.drawS) + 0.05);
    // Dragged further past the limit, the same draft does not search again.
    const std::uint64_t searched = fit::CandidatesBuilt();
    CHECK_FALSE(draftAt(sign * 40.0, d).first);
    CHECK(fit::CandidatesBuilt() == searched);
    REQUIRE(d.GetFitHint().has_value());
    CHECK(d.GetFitHint()->fitsMm == h.fitsMm);
    // At it a valid solid; 2 % past it, not.
    DraftFeature at("D", 1, {ElementRef{1, wall}}, 0.0);
    const auto [built, volume] = draftAt(*h.fitsMm, at);
    INFO(at.GetError());
    CHECK(built);
    // The wall leaned in by a: a wedge of 10 x 10 tan(a) / 2 x 20 gone.
    const double k = std::tan(std::abs(*h.fitsMm) * std::numbers::pi / 180.0);
    CHECK_THAT(volume, WithinRel(block.shape.Volume() - 50.0 * k * 20.0, 1e-6));
    DraftFeature past("D", 1, {ElementRef{1, wall}}, 0.0);
    // Searched to three digits: within 2 % of the limit, and 2 % past the
    // limit does not build.
    CHECK(std::abs(*h.fitsMm) > limit / 1.02);
    CHECK_FALSE(draftAt(sign * limit * 1.02, past).first);
    return;
  }
  FAIL("neither way built a refusal");
}

TEST_CASE("A mixed fillet tries two passes before any size", "[fillet][fit]") {
  using Calls = std::vector<std::pair<PassOrder, int>>;
  // Only the concave-first order is kept.
  {
    Calls calls;
    const TwoPasses got = TryTwoPasses(
        [&](PassOrder o, int k) {
          calls.push_back({o, k});
          return o == PassOrder::ConcaveFirst || k == 0;
        },
        [] { return false; });
    REQUIRE(got.kept.has_value());
    CHECK(*got.kept == PassOrder::ConcaveFirst);
    CHECK(got.passes == 4);
    CHECK(calls == Calls{{PassOrder::ConvexFirst, 0},
                         {PassOrder::ConvexFirst, 1},
                         {PassOrder::ConcaveFirst, 0},
                         {PassOrder::ConcaveFirst, 1}});
  }
  // Convex first kept: the other order is not tried.
  {
    const TwoPasses got =
        TryTwoPasses([](PassOrder, int) { return true; }, [] { return false; });
    REQUIRE(got.kept.has_value());
    CHECK(*got.kept == PassOrder::ConvexFirst);
    CHECK(got.passes == 2);
  }
  // A first pass that fails skips its second.
  {
    const TwoPasses got = TryTwoPasses([](PassOrder, int k) { return k != 0; },
                                       [] { return false; });
    CHECK_FALSE(got.kept.has_value());
    CHECK_FALSE(got.stopped);
    CHECK(got.passes == 2);
  }
  // The four builds stop at the budget: each as costly as the one build.
  {
    double now = 0.0;
    fit::Budget budget(1.0, [&] { return now; });
    const TwoPasses got = TryTwoPasses(
        [&](PassOrder, int) {
          now += 1.0;
          return false;
        },
        [&] { return budget.Spent(); });
    CHECK_FALSE(got.kept.has_value());
    CHECK(got.passes <= 3);
    CHECK(budget.SpentS() <= 3.0);
  }
  {
    double now = 0.0;
    fit::Budget budget(1.0, [&] { return now; });
    int n = 0;
    const TwoPasses got = TryTwoPasses(
        [&](PassOrder, int k) {
          now += 1.0;
          ++n;
          return k == 0;
        },
        [&] { return budget.Spent(); });
    CHECK(got.stopped);
    CHECK(n == 3);
  }
}

TEST_CASE("The stopping elements are named by their kind", "[fit]") {
  const std::string s = fit::StoppingElements(
      {"A", "B", "C"}, 1.5, [](size_t k) { return k != 1; },
      [] { return false; }, 64, {}, 0,
      {.kind = "face", .unit = "°", .apart = "draft them apart"});
  CHECK(s == "; alone at 1.5°, face 'B' does not build either: leave it "
             "out");
}

TEST_CASE("Every feature with a fit field is in the list a refusal names",
          "[fit][conventions]") {
  namespace fs = std::filesystem;
  const fs::path dir = fs::path(TestSourceDir()) / "src/core/features";
  const std::vector<std::string>& listed = fit::FitFeatureTypes();
  std::vector<std::string> found;
  for (const auto& entry : fs::directory_iterator(dir)) {
    if (entry.path().extension() != ".h")
      continue;
    std::ifstream in(entry.path());
    const std::string text((std::istreambuf_iterator<char>(in)),
                           std::istreambuf_iterator<char>());
    if (text.find("FitParams() const override") == std::string::npos)
      continue;
    // The type names TypeName() returns: every literal in its body.
    const size_t at = text.find("std::string TypeName() const override");
    REQUIRE(at != std::string::npos);
    const size_t end = text.find('}', at);
    const std::string body = text.substr(at, end - at);
    for (size_t q = body.find('"'); q != std::string::npos;
         q = body.find('"', body.find('"', q + 1) + 1)) {
      const size_t close = body.find('"', q + 1);
      found.push_back(body.substr(q + 1, close - q - 1));
    }
  }
  REQUIRE_FALSE(found.empty());
  for (const std::string& type : found) {
    INFO(type << " answers FitParams but is not in fit::FitFeatureTypes");
    CHECK(std::find(listed.begin(), listed.end(), type) != listed.end());
  }
  for (const std::string& type : listed) {
    INFO(type << " is in fit::FitFeatureTypes but answers no FitParams");
    CHECK(std::find(found.begin(), found.end(), type) != found.end());
  }
}

// A Fillet only two passes build (docs/modeling/README.md#a-mixed-fillet-is-
// tried-in-two-passes), from the action matrix's body.fillet_all: every
// sharp edge of the thread-flank golden's body rounded 0.236079, where the
// one build of all 42 is not a solid to keep, and neither kind builds alone
// but the one the order puts first.
TEST_CASE("A fillet only two passes build keeps that and says the order",
          "[fillet][fit]") {
  auto loaded = DocumentIO::Load((std::filesystem::path(TestSourceDir()) /
                                  "tests" / "golden" / "v173-thread-flank.json")
                                     .string());
  REQUIRE(loaded.has_value());
  Document& doc = **loaded;
  REQUIRE(doc.Regenerate());
  const double r = 0.236079;
  const std::vector<std::string> names = {
      "1/face0;G2[1/face0;M2|2/face28;M2].0",
      "1/face0;G2[1/face0;M2|2/face34;M2]",
      "1/face0;G2[1/face0;M2|2/face36;M2]",
      "1/face0;G2[1/face0;M2|2/face30;M2].0",
      "1/face1;U0;M2",
      "1/face0;G2[1/face1;M2|2/face34;M2]",
      "1/face0;G2[1/face0;M2|2/face40;M2]",
      "1/face0;G2[1/face0;M2|1/face1;M2]",
      "2/face34;U1",
      "1/face0;G2[1/face0;M2|2/face22;M2].0",
      "2/face28;U1",
      "1/face0;G2[1/face0;M2|2/face28;M2].1",
      "1/face0;G2[1/face0;M2|2/face30;M2].1",
      "1/face0;G2[1/face0;M2|2/face24;M2].0",
      "2/face30;U1",
      "2/face36;U1;M2",
      "1/face1;G2[1/face0;M2|2/face41;M2].0",
      "1/face1;G2[2/face36;M2|2/face40;M2]",
      "1/face1;G2[1/face0;M2|2/face41;M2].1",
      "2/face40;U1;M2",
      "2/face24;U1",
      "1/face0;G2[1/face0;M2|2/face16;M2].0",
      "2/face22;U1",
      "1/face0;G2[1/face0;M2|2/face22;M2].1",
      "1/face0;G2[1/face0;M2|2/face24;M2].1",
      "1/face0;G2[1/face0;M2|2/face18;M2].0",
      "2/face18;U1",
      "1/face0;G2[1/face0;M2|2/face10;M2]",
      "2/face16;U1",
      "1/face0;G2[1/face0;M2|2/face16;M2].1",
      "1/face0;G2[1/face0;M2|2/face18;M2].1",
      "1/face0;G2[1/face0;M2|2/face12;M2]",
      "2/face12;U1",
      "2/face10;U1;M2",
      "1/face2;G2[1/face0;M2|2/face11;M2].0",
      "1/face0;G2[1/face0;M2|1/face2;M2]",
      "1/face2;U0;M2",
      "1/face0;G2[1/face2;M2|2/face12;M2]",
      "1/face0;G2[1/face0;M2|2/face6;M2]",
      "2/face11;U0;M2",
      "1/face2;G2[2/face10;M2|2/face6;M2]",
      "1/face2;G2[1/face0;M2|2/face11;M2].1"};
  std::vector<ElementRef> refs;
  for (const std::string& n : names)
    refs.push_back({1, n});
  const Body base = doc.GetBodies().at(0);
  std::vector<int> indices;
  for (const std::string& n : names) {
    const auto e = base.elementMap.ResolveEdge(n);
    REQUIRE(e.has_value());
    indices.push_back(*e);
  }
  // Two passes run only where the one build of all of them is not kept:
  // the warning below is that record.
  const auto passes = FilletPasses(base, indices);
  REQUIRE(passes.has_value());
  doc.AddFeature(std::make_unique<FilletFeature>("All", refs, r));
  Feature* f = doc.GetFeature(doc.FeatureCount() - 1);
  INFO(f->GetError());
  REQUIRE(f->GetError().empty());
  CHECK_THAT(f->GetWarning(), ContainsSubstring("built in two passes, the "));
  const bool convexFirst =
      f->GetWarning().find("the convex rounds first") != std::string::npos;
  const CADShape& built = doc.GetBodies().at(0).shape;
  CHECK(Measure::InvalidReasons(built).empty());
  // Every picked edge rounded, and nothing else: no sharp edge it was given
  // is left, and the volume moved is a round's, under the reach the feature
  // holds every blend to (a few mm3 on a part of hundreds).
  const double moved = built.Volume() - base.shape.Volume();
  INFO("the rounds moved " << moved << " mm3"
                           << (convexFirst ? ", convex first"
                                           : ", concave first"));
  CHECK(moved != 0.0);
  CHECK(std::abs(moved) < 0.05 * base.shape.Volume());
  for (const std::string& n : names)
    CHECK_FALSE(doc.GetBodies().at(0).elementMap.ResolveEdge(n).has_value());
}
