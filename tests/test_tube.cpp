// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "core/Angles.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/Measure.h"
#include "core/features/CopeFeature.h"
#include "core/features/CurveFeature.h"
#include "core/features/DatumAxisFeature.h"
#include "core/features/DatumPlaneFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/PipeFeature.h"
#include "core/io/Serialization.h"
#include "core/tube/Check.h"
#include "core/tube/Rules.h"

#include <algorithm>
#include <cmath>

using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

// The shop: steel, and a bender. The SIZE is deliberately not here — a tube
// frame is several at once, and each member's Pipe carries its own.
tube::TubeRules Shop() {
  tube::TubeRules r;
  r.material = "steel";
  return r;
}

// 25.4 x 2.4, the size a Formula Student rulebook names for a main hoop.
constexpr double kHoopOD = 25.4;
constexpr double kHoopWall = 2.4;

bool Has(const tube::CheckResult& r, const std::string& kind) {
  return std::any_of(r.violations.begin(), r.violations.end(),
                     [&](const tube::Violation& v) { return v.kind == kind; });
}

// A member whose every straight is comfortably long, so a test can plant one
// fault at a time.
tube::Member Easy(double radius, double angle = 90.0, double od = kHoopOD,
                  double wall = kHoopWall) {
  tube::Member m;
  m.name = "Member";
  m.outerDiameter = od;
  m.wallThickness = wall;
  m.bends = {{angle, radius, 300.0, 0.0}, {angle, radius, 300.0, 90.0}};
  double used = 0.0;
  for (const tube::Bend& b : m.bends)
    used += b.straightBefore +
            tube::BendArcLength(angles::ToRadians(b.angleDeg), b.radius);
  m.length = used + 300.0; // a generous tail
  return m;
}

} // namespace

TEST_CASE("The chromoly sizes a Formula Student frame is bought in are stocked",
          "[tube]") {
  // At their exact walls: 0.049" is 1.245 mm, 0.058" is 1.473 mm. A real FS
  // frame's CAD models them so, and every member of it was refused as
  // unstocked.
  for (const char* s :
       {"28.575x1.473", "25.4x1.245", "19.05x1.245", "15.875x1.245", "25x1"}) {
    INFO(s);
    CHECK(tube::LookupSize("steel", s, nullptr).has_value());
  }
}

TEST_CASE("A tube size is looked up, never rounded to a neighbour", "[tube]") {
  const auto s = tube::LookupSize("steel", "25.4x2.4", nullptr);
  REQUIRE(s.has_value());
  CHECK_THAT(s->outerDiameter, WithinAbs(25.4, 1e-9));
  CHECK_THAT(s->wallThickness, WithinAbs(2.4, 1e-9));

  // A wall 0.05 mm off the stocked one is a DIFFERENT tube, and substituting
  // it is how a frame comes back lighter than its rulebook allows.
  std::string err;
  CHECK_FALSE(tube::LookupSize("steel", "25.4x2.45", &err).has_value());
  CHECK(err.find("not a stocked size") != std::string::npos);
  // The NEAREST sizes, not the table's first — a refusal that opens with the
  // biggest tube in the list is one nobody can act on.
  CHECK(err.find("25.4x2.4") != std::string::npos);
  CHECK(err.find("38.1") == std::string::npos);

  err.clear();
  CHECK_FALSE(tube::LookupSize("unobtainium", "25.4x2.4", &err).has_value());
  CHECK(err.find("no tube data") != std::string::npos);
  CHECK(err.find("steel") != std::string::npos); // names what IS carried
}

TEST_CASE("The minimum former is decided by D/t, not D", "[tube]") {
  // Same outside diameter, thinner wall, bigger former — which is the whole
  // point of the rule: the thin one has nothing holding the inside up.
  const double thick = tube::MinBendRadius("steel", 25.4, 2.4); // D/t 10.6
  const double thin = tube::MinBendRadius("steel", 25.4, 1.2);  // D/t 21.2
  CHECK(thin > thick);
  CHECK_THAT(thick, WithinRel(2.0 * 25.4, 1e-9));
  CHECK_THAT(thin, WithinRel(3.0 * 25.4, 1e-9));

  // Stainless work-hardens, so it wants more former than steel of the same
  // stock, and the provenance says which band answered.
  CHECK(tube::MinBendRadius("stainless_steel", 25.4, 2.4) > thick);
  CHECK(tube::MinBendRadiusSource("steel", 25.4, 2.4) == "table:steel D/t<15");
}

TEST_CASE("Wall thinning is the outer fibre's extra travel", "[tube]") {
  // t_out = t * R / (R + D/2): at R = 2D the outer fibre runs (R + D/2)/R
  // further, and the wall gives up exactly that fraction.
  const double od = 25.4, wall = 2.4, r = 2.0 * od;
  CHECK_THAT(tube::WallAfterBend(od, wall, r),
             WithinRel(wall * r / (r + od / 2.0), 1e-12));
  CHECK_THAT(tube::WallThinning(od, wall, r),
             WithinRel((od / 2.0) / (r + od / 2.0), 1e-12));
  // A tighter former thins more.
  CHECK(tube::WallThinning(od, wall, r / 2.0) >
        tube::WallThinning(od, wall, r));
  // And a straight tube loses nothing.
  CHECK_THAT(tube::WallThinning(od, wall, 1e9), WithinAbs(0.0, 1e-6));
}

TEST_CASE("Unset rules derive from the MEMBER's stock, never from a literal",
          "[tube]") {
  const tube::TubeRules r = Shop();
  // The same shop, two members: a limit that came from the document rather
  // than from the tube would be wrong for one of them.
  CHECK_THAT(r.EffectiveMinStraight(25.4), WithinRel(2.0 * 25.4, 1e-9));
  CHECK_THAT(r.EffectiveMinStraight(19.05), WithinRel(2.0 * 19.05, 1e-9));
  CHECK_THAT(r.EffectiveTailLength(25.4), WithinRel(1.5 * 25.4, 1e-9));
  CHECK_THAT(r.EffectiveMaxThinning(), WithinAbs(0.25, 1e-9));

  tube::TubeRules set = r;
  set.minStraight = 40.0;
  CHECK_THAT(set.EffectiveMinStraight(25.4), WithinAbs(40.0, 1e-9));
}

TEST_CASE("An empty die set means any former; a real one refuses", "[tube]") {
  tube::TubeRules r = Shop();
  CHECK_THAT(*r.FormerFor(63.5), WithinAbs(63.5, 1e-9)); // nobody declared

  r.formerRadii = {76.2, 101.6};
  CHECK_THAT(*r.FormerFor(76.2), WithinAbs(76.2, 1e-9));
  CHECK_THAT(*r.FormerFor(80.0), WithinAbs(101.6, 1e-9)); // the next one up
  CHECK_FALSE(r.FormerFor(120.0).has_value()); // refused, not substituted
}

TEST_CASE("Rules that cannot be stored say why", "[tube]") {
  CHECK(tube::Validate(tube::TubeRules{}).empty()); // not a tube part: fine

  tube::TubeRules r = Shop();
  CHECK(tube::Validate(r).empty());

  r.material = "unobtainium";
  CHECK(tube::Validate(r).find("no tube data") != std::string::npos);

  r = Shop();
  r.formerRadii = {-5.0};
  CHECK(tube::Validate(r).find("positive") != std::string::npos);

  r.formerRadii.clear();
  r.maxThinning = 1.5;
  CHECK(tube::Validate(r).find("FRACTION") != std::string::npos);
}

TEST_CASE("check_tube finds each fault, and says what it did not look at",
          "[tube]") {
  const tube::TubeRules r = Shop();

  SECTION("a clean member is clean, and still says what was checked") {
    const auto res = tube::Check({Easy(76.2)}, r);
    CHECK(res.violations.empty());
    CHECK(res.membersChecked == 1);
    CHECK(res.bendsChecked == 2);
    // Ovality and springback need a machine, which this build has no model
    // of — "no violations" must not read as "all clear" on those.
    CHECK(res.notChecked.size() == 2);
  }

  SECTION("a former under the minimum") {
    const auto res = tube::Check({Easy(30.0)}, r);
    CHECK(Has(res, "bend_below_minimum_radius"));
    CHECK(res.violations.front().required > res.violations.front().actual);
  }

  SECTION("a former nobody owns") {
    tube::TubeRules dies = r;
    dies.formerRadii = {76.2, 101.6};
    const auto res = tube::Check({Easy(88.0)}, dies);
    CHECK(Has(res, "radius_not_in_die_set"));
    CHECK_FALSE(Has(res, "bend_below_minimum_radius")); // it is legal, just
                                                        // not owned
    CHECK(res.violations.front().message.find("101.60") != std::string::npos);
  }

  SECTION("two bends too close to clamp between") {
    tube::Member m = Easy(76.2);
    m.bends[1].straightBefore = 10.0;
    const auto res = tube::Check({m}, r);
    CHECK(Has(res, "straight_below_clamp_minimum"));
  }

  SECTION("nothing left to grip past the last bend") {
    tube::Member m = Easy(76.2);
    m.length -= 290.0; // a 10 mm tail
    const auto res = tube::Check({m}, r);
    CHECK(Has(res, "tail_below_gripper_minimum"));
  }

  SECTION("a member of a size nobody stocks cannot be ordered") {
    // A frame is several sizes at once, so the size is the MEMBER's — and a
    // member drawn at a wall nobody rolls is a member nobody can buy,
    // whatever its bends do.
    tube::Member odd = Easy(76.2, 90.0, 25.4, 2.05);
    const auto res = tube::Check({odd}, r);
    CHECK(Has(res, "size_not_stocked"));
    CHECK(res.violations.front().message.find("25.4x2.4") !=
          std::string::npos); // names the nearest that IS stocked
  }

  SECTION("each member is judged on ITS OWN stock, not the document's") {
    // The same former, two members: legal under the thick one and not under
    // the thin one. A limit read off the document would have missed it.
    const auto thick = tube::Check({Easy(60.0, 90.0, 25.4, 2.4)}, r);
    const auto thin = tube::Check({Easy(60.0, 90.0, 25.4, 1.2)}, r);
    CHECK_FALSE(Has(thick, "bend_below_minimum_radius"));
    CHECK(Has(thin, "bend_below_minimum_radius"));
  }

  SECTION("an outer wall pulled thinner than the rulebook allows") {
    // The radius rule and the wall rule are not the same rule. At the
    // tightest former this stock legally takes, the bend PASSES on radius and
    // thins 20% — fine by the slack default, and not fine for a team that has
    // to show 12%. That declared limit is what this check is for.
    tube::TubeRules strict = r;
    strict.maxThinning = 0.12;
    const double minR = tube::MinBendRadius(r.material, kHoopOD, kHoopWall);
    const auto res = tube::Check({Easy(minR)}, strict);
    CHECK_FALSE(Has(res, "bend_below_minimum_radius"));
    CHECK(Has(res, "wall_thinning_over_limit"));
    // And the same bend is accepted when nobody demanded better.
    CHECK_FALSE(Has(tube::Check({Easy(minR)}, r), "wall_thinning_over_limit"));
  }
}

TEST_CASE("Editing one tube member skips unrelated datums, paths, pipes and "
          "copes",
          "[tube][document]") {
  Document doc;
  const auto add = [&](std::unique_ptr<Feature> f) {
    Feature* raw = f.get();
    doc.AddFeature(std::move(f));
    return raw->GetId();
  };

  auto f0 = std::make_unique<FrameFeature>("F0", FrameKind::Explicit);
  const uint64_t f0Id = add(std::move(f0));

  auto makeLine = [](const std::string& name, glm::dvec3 a, glm::dvec3 b) {
    auto cv = std::make_unique<CurveFeature>(name, Curve3DKind::FitSpline);
    cv->points = {a, b};
    return cv;
  };
  auto makePipe = [](const std::string& name, uint64_t pathId,
                     double od = 25.4) {
    auto p = std::make_unique<PipeFeature>(name, pathId, od, 2.0,
                                           ExtrudeMode::NewBody);
    return p;
  };

  // Member 1 & 2 (crossing at origin); member 3 & 4 (crossing at x = 200, z =
  // 50, completely disjoint from members 1 & 2).
  const uint64_t c1Id =
      add(makeLine("C1", {-150.0, 0.0, 0.0}, {150.0, 0.0, 0.0}));
  auto p1Feat = makePipe("P1", c1Id);
  const uint64_t p1Id = add(std::move(p1Feat));

  const uint64_t c2Id =
      add(makeLine("C2", {0.0, -100.0, 0.0}, {0.0, 100.0, 0.0}));
  const uint64_t p2Id = add(makePipe("P2", c2Id));

  auto dp = std::make_unique<DatumPlaneFeature>("DP", DatumPlaneKind::Offset);
  dp->offset = 30.0;
  doc.AddFeature(std::move(dp));

  doc.AddFeature(
      std::make_unique<DatumAxisFeature>("DA", DatumAxisKind::GlobalZ));

  const uint64_t c3Id =
      add(makeLine("C3", {200.0, -100.0, 50.0}, {200.0, 100.0, 50.0}));
  const uint64_t p3Id = add(makePipe("P3", c3Id));

  const uint64_t c4Id =
      add(makeLine("C4", {200.0, 0.0, -50.0}, {200.0, 0.0, 150.0}));
  auto p4Feat = makePipe("P4", c4Id);
  p4Feat->SetMaterial("steel");
  p4Feat->SetAppearance(
      {glm::vec3{0.2f, 0.4f, 0.8f}, std::nullopt, std::nullopt});
  const uint64_t p4Id = add(std::move(p4Feat));

  auto cope12 = std::make_unique<CopeFeature>("Cope12", p2Id,
                                              std::vector<uint64_t>{p1Id});
  cope12->gap = 0.05;
  doc.AddFeature(std::move(cope12));

  auto cope34 = std::make_unique<CopeFeature>("Cope34", p4Id,
                                              std::vector<uint64_t>{p3Id});
  cope34->gap = 0.05;
  doc.AddFeature(std::move(cope34));

  doc.ClearRegenCache();
  REQUIRE(doc.Regenerate());
  REQUIRE(doc.LastRegenStats().executed == 13);
  REQUIRE(doc.LastRegenStats().cached == 0);
  REQUIRE(doc.GetBodies().size() == 4);

  // Move C1 slightly in Y (still crosses P2 cleanly so Cope12 must update).
  auto c1Edit = makeLine("C1", {-150.0, 2.0, 0.0}, {150.0, 2.0, 0.0});
  c1Edit->SetId(c1Id);
  REQUIRE(doc.ReplaceFeature(1, std::move(c1Edit)));

  // Prefix F0 hits chain cache (1); only C1, P1, and Cope12 execute (3);
  // C2, P2, DP, DA, C3, P3, C4, P4, Cope34 all hit the selective cache (9).
  CHECK(doc.LastRegenStats().executed == 3);
  CHECK(doc.LastRegenStats().cached == 10);

  struct Snap {
    uint64_t createdBy;
    double volume;
    glm::dvec3 bmin;
    glm::dvec3 bmax;
    size_t mapSize;
    int faces;
    std::string material;
    std::optional<glm::vec3> color;
  };
  const auto snapBodies = [](const Document& d) {
    std::vector<Snap> out;
    for (const Body& b : d.GetBodies()) {
      glm::dvec3 mn(0), mx(0);
      b.shape.GetBoundingBox(mn, mx, true);
      out.push_back({b.createdBy, b.shape.Volume(), mn, mx,
                     b.elementMap.names.size(), b.shape.FaceCount(), b.material,
                     b.appearance.color});
    }
    return out;
  };

  const std::vector<Snap> selective = snapBodies(doc);
  REQUIRE(selective.size() == 4);
  CHECK(selective[3].material == "steel");
  REQUIRE(selective[3].color.has_value());
  CHECK_THAT(selective[3].color->z, WithinRel(0.8f, 1e-5f));

  // Must match a completely cold rebuild body-for-body.
  doc.ClearRegenCache();
  REQUIRE(doc.Regenerate());
  CHECK(doc.LastRegenStats().executed == 13);
  const std::vector<Snap> cold = snapBodies(doc);
  REQUIRE(cold.size() == selective.size());
  for (size_t i = 0; i < cold.size(); i++) {
    CHECK(selective[i].createdBy == cold[i].createdBy);
    CHECK_THAT(selective[i].volume, WithinRel(cold[i].volume, 1e-9));
    CHECK_THAT(glm::length(selective[i].bmin - cold[i].bmin),
               WithinAbs(0.0, 1e-6));
    CHECK_THAT(glm::length(selective[i].bmax - cold[i].bmax),
               WithinAbs(0.0, 1e-6));
    CHECK(selective[i].mapSize == cold[i].mapSize);
    CHECK(selective[i].faces == cold[i].faces);
    CHECK(selective[i].material == cold[i].material);
    CHECK(selective[i].color == cold[i].color);
  }

  // Frame-driven Curve3D + body-bound FromElement Frame:
  // A Frame-anchored Curve3D follows moves of its Frame (even though the
  // Curve3D JSON only says {"frame": id}), and a body-bound FromElement Frame
  // still re-runs as FullChain when an upstream body changes.
  std::string p1Face;
  for (const auto& [idx, name] : doc.GetBodies()[0].elementMap.names) {
    if (const auto info = Measure::DescribeFaceAt(doc.GetBodies()[0], idx);
        info && info->kind == "plane") {
      p1Face = name;
      break;
    }
  }
  REQUIRE(!p1Face.empty());
  auto bodyBound =
      std::make_unique<FrameFeature>("OnP1", FrameKind::FromElement);
  bodyBound->elements = {ElementRef{p1Id, p1Face}};
  doc.AddFeature(std::move(bodyBound));

  auto fRef = std::make_unique<FrameFeature>("FRef", FrameKind::Through);
  fRef->throughOrigin = DatumPoint{f0Id, {0, 0, 0}, {}};
  fRef->toward = DatumPoint{0, {100.0, 0.0, 0.0}, {}};
  const uint64_t fRefId = add(std::move(fRef));

  auto cFrame =
      std::make_unique<CurveFeature>("CFrame", Curve3DKind::FitSpline);
  cFrame->points = {{0, 0, 0}, {0, 0, 50}};
  cFrame->pointFrames = {fRefId, 0};
  const uint64_t cFrameId = add(std::move(cFrame));
  doc.AddFeature(makePipe("PFrame", cFrameId));
  REQUIRE(doc.Regenerate());

  auto f0Moved = std::make_unique<FrameFeature>("F0", FrameKind::Explicit);
  f0Moved->origin[1] = 10.0;
  f0Moved->SetId(f0Id);
  REQUIRE(doc.ReplaceFeature(0, std::move(f0Moved)));
  // Executed: F0, FRef, OnP1 (FullChain), CFrame (refers FRef), PFrame.
  // Cached: C1, P1, C2, P2, DP, DA, C3, P3, C4, P4, Cope12, Cope34 (12).
  CHECK(doc.LastRegenStats().executed == 5);
  CHECK(doc.LastRegenStats().cached == 12);

  // Moving C1 again also invalidates body-bound OnP1 (FullChain), while
  // independent FRef/CFrame/PFrame and C2..Cope34 stay cached.
  auto c1Edit2 = makeLine("C1", {-150.0, 3.0, 0.0}, {150.0, 3.0, 0.0});
  c1Edit2->SetId(c1Id);
  REQUIRE(doc.ReplaceFeature(1, std::move(c1Edit2)));
  CHECK(doc.LastRegenStats().executed == 4); // C1, P1, Cope12, OnP1
  CHECK(doc.LastRegenStats().cached == 13);
}

namespace {

struct BodySnap {
  uint64_t createdBy = 0;
  double volume = 0.0;
  glm::dvec3 lo{0.0}, hi{0.0};
  size_t names = 0;
  int faces = 0;
};

std::vector<BodySnap> SnapBodies(const Document& d) {
  std::vector<BodySnap> out;
  for (const Body& b : d.GetBodies()) {
    BodySnap s;
    s.createdBy = b.createdBy;
    s.volume = b.shape.Volume();
    b.shape.GetBoundingBox(s.lo, s.hi, true);
    s.names = b.elementMap.names.size();
    s.faces = b.shape.FaceCount();
    out.push_back(s);
  }
  return out;
}

// What the warm regeneration left against a cold rebuild of the same
// features, body for body, and every feature's error with it.
void CheckWarmMatchesCold(Document& doc) {
  const std::vector<BodySnap> warm = SnapBodies(doc);
  std::vector<std::string> warmErrors;
  for (size_t i = 0; i < doc.FeatureCount(); i++)
    warmErrors.push_back(doc.GetFeature(i)->GetError());
  doc.ClearRegenCache();
  doc.Regenerate();
  const std::vector<BodySnap> cold = SnapBodies(doc);
  REQUIRE(cold.size() == warm.size());
  for (size_t i = 0; i < cold.size(); i++) {
    INFO("body " << i);
    CHECK(warm[i].createdBy == cold[i].createdBy);
    CHECK_THAT(warm[i].volume, WithinRel(cold[i].volume, 1e-9));
    CHECK_THAT(glm::length(warm[i].lo - cold[i].lo), WithinAbs(0.0, 1e-6));
    CHECK_THAT(glm::length(warm[i].hi - cold[i].hi), WithinAbs(0.0, 1e-6));
    CHECK(warm[i].names == cold[i].names);
    CHECK(warm[i].faces == cold[i].faces);
  }
  for (size_t i = 0; i < doc.FeatureCount(); i++) {
    INFO("feature " << doc.GetFeature(i)->GetName());
    CHECK(warmErrors[i] == doc.GetFeature(i)->GetError());
  }
}

std::unique_ptr<CurveFeature> Line3(const std::string& name, glm::dvec3 a,
                                    glm::dvec3 b) {
  auto cv = std::make_unique<CurveFeature>(name, Curve3DKind::FitSpline);
  cv->points = {a, b};
  return cv;
}

double VolumeOf(const Document& doc, uint64_t createdBy) {
  double v = 0.0;
  for (const Body& b : doc.GetBodies())
    if (b.createdBy == createdBy)
      v += b.shape.Volume();
  return v;
}

// Replaces feature `id` with `edit(copy)` through the command stack, as an
// edit does.
template <typename F, typename Edit>
void Modify(Document& doc, CommandStack& stack, uint64_t id, Edit edit) {
  size_t index = 0;
  auto* f = dynamic_cast<F*>(doc.FindFeatureById(id, &index));
  REQUIRE(f != nullptr);
  const nlohmann::json before = DocumentIO::FeatureToJson(*f);
  F changed = *f;
  edit(changed);
  REQUIRE(stack.Execute(std::make_unique<ModifyFeatureCommand>(
                            index, before, DocumentIO::FeatureToJson(changed)),
                        doc));
}

} // namespace

TEST_CASE("A selective regeneration builds what a cold one does after every "
          "kind of upstream edit",
          "[tube][document]") {
  Document doc;
  CommandStack stack;
  const auto add = [&](std::unique_ptr<Feature> f) {
    Feature* raw = f.get();
    doc.AddFeature(std::move(f));
    return raw->GetId();
  };
  REQUIRE(doc.SetParameter("lift", "0"));
  // A frame a curve stands on, and a curve whose point reads a variable.
  auto frame = std::make_unique<FrameFeature>("F", FrameKind::Explicit);
  frame->origin[0] = 200.0;
  const uint64_t frameId = add(std::move(frame));
  // A tee: P2 lands on the side of P1.
  const uint64_t c1 = add(Line3("C1", {-150, 0, 0}, {150, 0, 0}));
  const uint64_t p1 = add(std::make_unique<PipeFeature>("P1", c1, 25.4, 2.0));
  const uint64_t c2 = add(Line3("C2", {0, 0, 0}, {0, 100, 0}));
  const uint64_t p2 = add(std::make_unique<PipeFeature>("P2", c2, 20.0, 2.0));
  // A post that is no tube, on P2's far end.
  const uint64_t post = add(std::make_unique<BoxFeature>(
      "Post", glm::dvec3(-20, 80, -20), 40.0, 40.0, 40.0));
  // A corner on bent paths: P3 and P4 meet end to end at (200, 0, 100).
  auto c3 = Line3("C3", {200, 0, 0}, {200, 0, 100});
  c3->kind = Curve3DKind::BentPath;
  c3->pointFrames = {frameId, 0};
  const uint64_t c3Id = add(std::move(c3));
  const uint64_t p3 = add(std::make_unique<PipeFeature>("P3", c3Id, 20.0, 2.0));
  auto c4 = Line3("C4", {200, 0, 100}, {300, 0, 100});
  c4->kind = Curve3DKind::BentPath;
  c4->pointsExpr = {Vec3Exprs{}, Vec3Exprs{"", "", "100 + lift"}};
  const uint64_t c4Id = add(std::move(c4));
  const uint64_t p4 = add(std::make_unique<PipeFeature>("P4", c4Id, 20.0, 2.0));
  const uint64_t teeCope = add(std::make_unique<CopeFeature>(
      "Tee", p2, std::vector<uint64_t>{p1, post}));
  const uint64_t corner = add(std::make_unique<CopeFeature>(
      "Corner", p3, std::vector<uint64_t>{}, std::vector<uint64_t>{p4}));
  REQUIRE(doc.Regenerate());
  for (size_t i = 0; i < doc.FeatureCount(); i++) {
    INFO(doc.GetFeature(i)->GetName());
    REQUIRE(doc.GetFeature(i)->GetError().empty());
  }
  (void)teeCope;
  (void)corner;
  const double p2Before = VolumeOf(doc, p2);
  const double p3Before = VolumeOf(doc, p3);

  SECTION("the non-tube neighbour moved re-cuts the cope") {
    Modify<BoxFeature>(doc, stack, post, [](BoxFeature& b) {
      b.position = glm::dvec3(-20, 70, -20);
    });
    CHECK(VolumeOf(doc, p2) < p2Before);
    CheckWarmMatchesCold(doc);
  }
  SECTION("the side it lands on grows") {
    Modify<PipeFeature>(doc, stack, p1,
                        [](PipeFeature& p) { p.outerDiameter = 40.0; });
    CHECK(VolumeOf(doc, p2) < p2Before);
    CheckWarmMatchesCold(doc);
  }
  SECTION("the mitre partner's path turns") {
    Modify<CurveFeature>(doc, stack, c4Id, [](CurveFeature& c) {
      c.points[1] = glm::dvec3(250, 80, 100); // its z is "100 + lift"
    });
    CHECK(VolumeOf(doc, p3) != p3Before);
    CheckWarmMatchesCold(doc);
  }
  SECTION("a variable a path's point reads moves") {
    REQUIRE(doc.SetParameter("lift", "50"));
    REQUIRE(doc.Regenerate());
    CHECK(VolumeOf(doc, p3) != p3Before);
    CheckWarmMatchesCold(doc);
  }
  SECTION("the frame a path stands on is suppressed and back") {
    Modify<FrameFeature>(doc, stack, frameId,
                         [](FrameFeature& f) { f.SetSuppressed(true); });
    CheckWarmMatchesCold(doc);
    Modify<FrameFeature>(doc, stack, frameId,
                         [](FrameFeature& f) { f.SetSuppressed(false); });
    CHECK_THAT(VolumeOf(doc, p3), WithinRel(p3Before, 1e-9));
    CheckWarmMatchesCold(doc);
  }
  SECTION("undo and redo") {
    Modify<CurveFeature>(doc, stack, c1, [](CurveFeature& c) {
      c.points = {glm::dvec3(-150, 0, 3), glm::dvec3(150, 0, 3)};
    });
    const double moved = VolumeOf(doc, p2);
    CheckWarmMatchesCold(doc);
    stack.Undo(doc);
    CHECK_THAT(VolumeOf(doc, p2), WithinRel(p2Before, 1e-9));
    CheckWarmMatchesCold(doc);
    stack.Redo(doc);
    CHECK_THAT(VolumeOf(doc, p2), WithinRel(moved, 1e-9));
    CheckWarmMatchesCold(doc);
  }
}
