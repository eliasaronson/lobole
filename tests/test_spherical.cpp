// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Spherical plain bearings and rod ends as generated standard parts
// (docs/parts/README.md#spherical-plain-bearings-and-rod-ends): the tables
// against SKF's catalogue, the bodies against the rows, the swivel as a ball
// mate inside its tilt angle, the thread as an interface of its hand.
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "core/AssemblySolve.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/MassProps.h"
#include "core/Measure.h"
#include "core/ThreadStandards.h"
#include "core/features/BooleanFeature.h"
#include "core/features/HoleFeature.h"
#include "core/features/SketchFeature.h"
#include "core/features/SphericalFeatures.h"
#include "core/features/ThreadFeature.h"
#include "core/io/Serialization.h"
#include "core/parts/SphericalTable.h"
#include "remote/RemoteAssembly.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/BearingActions.h"
#include "ui/DocumentSlots.h"
#include "ui/SphericalActions.h"

#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>
#include <set>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

constexpr double kPi = std::numbers::pi;

// The face of `body` named "<feature>/<role>".
std::optional<Measure::FaceInfo> Role(const Body& body, const char* role) {
  const std::string want = std::to_string(body.createdBy) + "/" + role;
  for (const auto& [index, name] : body.elementMap.names)
    if (name == want)
      return Measure::DescribeFaceAt(body, index);
  return std::nullopt;
}

double SteelMassG(const Body& body) {
  const auto mass = Measure::MassOfBodies({body}, nullptr, "");
  REQUIRE(mass);
  REQUIRE(mass->massKnown);
  return mass->massG;
}

} // namespace

TEST_CASE("The spherical plain bearing table is SKF's ISO 12240-1 series E",
          "[parts][swivel]") {
  // SKF PUB BU/P1 06116/1 EN, table 2.1: d, D, B, C, dk, alpha.
  struct Want {
    const char* designation;
    double d, D, B, C, dk, alpha;
  };
  const Want wants[] = {
      {"GE 6 E", 6, 14, 6, 4, 10, 13},
      {"GE 12 E", 12, 22, 10, 7, 18, 10},
      {"GE 20 ES", 20, 35, 16, 12, 29, 9},
      {"GE 25 ES", 25, 42, 20, 16, 35.5, 7},
      {"GE 80 ES", 80, 120, 55, 45, 105, 6},
  };
  for (const Want& w : wants) {
    INFO(w.designation);
    const parts::SphericalBearingRow* r =
        parts::FindSphericalBearing(w.designation);
    REQUIRE(r != nullptr);
    CHECK(r->d == w.d);
    CHECK(r->D == w.D);
    CHECK(r->B == w.B);
    CHECK(r->C == w.C);
    CHECK(r->dk == w.dk);
    CHECK(r->alphaDeg == w.alpha);
  }
  CHECK(parts::AllSphericalBearings().size() == 16);
  for (const parts::SphericalBearingRow& r : parts::AllSphericalBearings()) {
    INFO(r.designation);
    // The ball is inside the outer ring and wider than it, the bore inside
    // the ball: what lets it swivel at all.
    CHECK(r.d < r.dk);
    CHECK(r.dk < r.D);
    CHECK(r.C < r.B);
    CHECK(r.B < r.dk);
  }

  std::string why;
  CHECK(parts::FindSphericalBearing("GE 20 ES-2RS", &why) == nullptr);
  CHECK_THAT(why, ContainsSubstring("\"GE 20 ES\""));
  CHECK_THAT(why, ContainsSubstring("suffix"));
  CHECK(parts::FindSphericalBearing("GE12E", &why) == nullptr);
  CHECK_THAT(why, ContainsSubstring("\"GE 12 E\""));
  CHECK(parts::FindSphericalBearing("GE 13 E", &why) == nullptr);
  CHECK_THAT(why, ContainsSubstring("GE 80 ES"));
}

TEST_CASE("The rod end table is SKF's ISO 12240-4 series K and E",
          "[parts][swivel]") {
  // tables 6.6 (SIKAC..M), 6.7 (SAKAC..M), 6.1 (SI..E), 6.3 (SA..E).
  struct Want {
    const char* designation;
    bool male, right;
    const char* thread;
    double d, B, dk, C1, d2, h, l, alpha;
  };
  const Want wants[] = {
      {"SIKAC 8 M", false, true, "M8", 8, 12, 15.8, 9.5, 25, 36, 12, 14},
      {"SILKAC 8 M", false, false, "M8", 8, 12, 15.8, 9.5, 25, 36, 12, 14},
      {"SAKAC 8 M", true, true, "M8", 8, 12, 15.8, 9, 25, 42, 25, 14},
      {"SALKAC 30 M", true, false, "M30x2", 30, 37, 50.8, 25, 71, 110, 66, 17},
      {"SIKAC 20 M", false, true, "M20x1.5", 20, 25, 34.9, 18.5, 51, 77, 30,
       14},
      {"SI 10 E", false, true, "M10", 10, 9, 16, 7.5, 30, 43, 15, 12},
      {"SAL 20 ES", true, false, "M20x1.5", 20, 16, 29, 13.5, 54, 78, 43, 9},
  };
  for (const Want& w : wants) {
    INFO(w.designation);
    const parts::RodEndRow* r = parts::FindRodEnd(w.designation);
    REQUIRE(r != nullptr);
    CHECK(r->male == w.male);
    CHECK(r->rightHand == w.right);
    CHECK(r->thread == w.thread);
    CHECK(r->d == w.d);
    CHECK(r->B == w.B);
    CHECK(r->dk == w.dk);
    CHECK(r->C1 == w.C1);
    CHECK(r->d2 == w.d2);
    CHECK(r->h == w.h);
    CHECK(r->threadLen == w.l);
    CHECK(r->alphaDeg == w.alpha);
  }
  // 12 series-K sizes and 9 series-E, each female and male, each hand.
  CHECK(parts::AllRodEnds().size() == (12 + 9) * 4);
  std::set<std::string> seen;
  for (const parts::RodEndRow& r : parts::AllRodEnds()) {
    INFO(r.designation);
    CHECK(seen.insert(r.designation).second);
    std::string why;
    CHECK(threads::Resolve(r.thread, &why).has_value()); // every thread is one
    // A female's thread stops short of the eye.
    if (!r.male)
      CHECK(r.h - r.threadLen > r.d2 / 2.0);
  }
  std::string why;
  CHECK(parts::FindRodEnd("SIKAC 10 M/VZ019", &why) == nullptr);
  CHECK_THAT(why, ContainsSubstring("\"SIKAC 10 M\""));
  CHECK(parts::FindRodEnd("SIKAC 9 M", &why) == nullptr);
  CHECK_THAT(why, ContainsSubstring("SILKAC"));
  CHECK_THAT(why, ContainsSubstring("left-hand"));
}

TEST_CASE("A spherical plain bearing's pieces have the row's dimensions",
          "[parts][swivel]") {
  const parts::SphericalBearingRow& r = *parts::FindSphericalBearing("GE 12 E");
  Document outer;
  outer.AddFeature(std::make_unique<SphericalBearingFeature>("O", "GE 12 E"));
  INFO(outer.GetFeature(0)->GetError());
  REQUIRE(outer.GetBodies().size() == 1);
  const Body& o = outer.GetBodies()[0];
  REQUIRE(Role(o, swivel::kOutside));
  CHECK_THAT(Role(o, swivel::kOutside)->radius, WithinAbs(r.D / 2, 1e-6));
  REQUIRE(Role(o, swivel::kSphere));
  CHECK(Role(o, swivel::kSphere)->kind == "sphere");
  CHECK_THAT(Role(o, swivel::kSideA)->centroid.z, WithinAbs(-r.C / 2, 1e-6));
  CHECK_THAT(Role(o, swivel::kSideB)->centroid.z, WithinAbs(r.C / 2, 1e-6));
  // Its volume: the ring, less its two chamfers (Pappus), less the
  // sphere's zone between the side planes.
  const double R = r.D / 2, h = r.C / 2, a = r.dk / 2, c = r.r2Min;
  const double ring =
      kPi * R * R * r.C - 2 * (c * c / 2) * 2 * kPi * (R - c / 3);
  const double zone = kPi * (2 * a * a * h - 2 * h * h * h / 3);
  CHECK_THAT(o.shape.Volume(), WithinRel(ring - zone, 1e-6));

  Document inner;
  inner.AddFeature(std::make_unique<SphericalInnerRingFeature>("I", "GE 12 E"));
  INFO(inner.GetFeature(0)->GetError());
  REQUIRE(inner.GetBodies().size() == 1);
  const Body& i = inner.GetBodies()[0];
  CHECK_THAT(Role(i, swivel::kBore)->radius, WithinAbs(r.d / 2, 1e-6));
  CHECK_THAT(Role(i, swivel::kSideA)->centroid.z, WithinAbs(-r.B / 2, 1e-6));
  // Steel, the two pieces weigh what the catalogue says, within the drawing
  // simplifications (no lubrication groove, no chamfers on the ball).
  CHECK_THAT(SteelMassG(o) + SteelMassG(i), WithinRel(r.massKg * 1000, 0.15));
}

TEST_CASE("A rod end's housing has its row's eye, shank and thread",
          "[parts][swivel]") {
  for (const char* des : {"SIKAC 8 M", "SALKAC 8 M"}) {
    INFO(des);
    const parts::RodEndRow& r = *parts::FindRodEnd(des);
    Document doc;
    doc.AddFeature(std::make_unique<RodEndFeature>("R", des));
    INFO(doc.GetFeature(0)->GetError());
    REQUIRE(doc.GetBodies().size() == 1);
    const Body& b = doc.GetBodies()[0];
    CHECK_THAT(Role(b, swivel::kOutside)->radius, WithinAbs(r.d2 / 2, 1e-6));
    CHECK_THAT(Role(b, swivel::kShankEnd)->centroid.x, WithinAbs(r.h, 1e-6));
    const auto thread = Role(b, swivel::kThread);
    REQUIRE(thread);
    const threads::Standard m8 = *threads::Lookup("M8");
    CHECK_THAT(
        thread->radius,
        WithinAbs((r.male ? m8.majorDia : threads::TapDrill(m8)) / 2, 1e-6));
    // The thread is a region of its own hand, the catalogue's length long.
    REQUIRE(b.threadRegions.size() == 1);
    CHECK(b.threadRegions[0].external == r.male);
    CHECK(b.threadRegions[0].rightHand == r.rightHand);
    CHECK(b.threadRegions[0].designation == "M8");
    const auto spans = Measure::ThreadSpansOf(b, glm::dmat4(1.0));
    REQUIRE(spans.size() == 1);
    CHECK_THAT(spans[0].length, WithinAbs(r.threadLen, 1e-6));
    CHECK(spans[0].rightHand == r.rightHand);
  }
}

TEST_CASE("The new pieces round-trip", "[parts][swivel]") {
  for (auto make :
       {+[]() -> std::unique_ptr<Feature> {
          return std::make_unique<RodEndFeature>("R", "SI 12 E");
        },
        +[]() -> std::unique_ptr<Feature> {
          return std::make_unique<SphericalBearingFeature>("O", "GE 30 ES");
        },
        +[]() -> std::unique_ptr<Feature> {
          return std::make_unique<SphericalInnerRingFeature>("I", "SAKAC 12 M");
        }}) {
    Document doc;
    doc.AddFeature(make());
    const nlohmann::json j = DocumentIO::FeatureToJson(*doc.GetFeature(0));
    INFO(j.dump());
    INFO(doc.GetFeature(0)->GetError());
    REQUIRE(doc.GetBodies().size() == 1);
    Document reloaded;
    reloaded.AddFeature(DocumentIO::FeatureFromJson(j));
    REQUIRE(reloaded.GetBodies().size() == 1);
    CHECK(DocumentIO::FeatureToJson(*reloaded.GetFeature(0)) == j);
    CHECK_THAT(reloaded.GetBodies()[0].shape.Volume(),
               WithinAbs(doc.GetBodies()[0].shape.Volume(), 1e-9));
  }
  // An unknown designation from a file is refused naming the carried ones.
  Document doc;
  doc.AddFeature(std::make_unique<RodEndFeature>("R", "SIKAC 7 M"));
  CHECK(doc.GetBodies().empty());
  CHECK_THAT(doc.GetFeature(0)->GetError(), ContainsSubstring("SIKAC: 5"));
}

namespace {

struct Rig {
  ui::AppState state;
  size_t blockTab = 0;
  uint64_t blockPart = 0;
  uint64_t blockOcc = 0;
  ElementRef bore; // the tapped bore
};

// A Ø30 x 20 block with a blind tap-drill bore 15 deep from its top face,
// threaded M8 of the given hand with engagement; placed once in "Rig", which
// is left active.
void BuildRig(Rig& rig, bool rightHand, bool threadIt = true) {
  ui::AppState& state = rig.state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  rig.blockTab = ui::AddPart(state, "Block");
  ui::SetActivePart(state, rig.blockTab);
  rig.blockPart = state.parts[rig.blockTab].id;
  Document& doc = *state.document;
  doc.AddFeature(std::make_unique<CylinderFeature>(
      "Block", glm::dvec3(0, 0, 0), glm::dvec3(0, 0, 1), 15.0, 20.0));
  doc.AddFeature(std::make_unique<CylinderFeature>(
      "Hole", glm::dvec3(0, 0, 5), glm::dvec3(0, 0, 1),
      threads::TapDrill(*threads::Lookup("M8")) / 2.0, 20.0));
  doc.AddFeature(std::make_unique<BooleanFeature>(
      "Cut", doc.GetFeature(0)->GetId(), doc.GetFeature(1)->GetId(),
      BooleanOp::Subtract));
  REQUIRE(doc.Regenerate());
  const Body& body = doc.GetBodies().front();
  for (const auto& [index, mapped] : body.elementMap.names) {
    const auto face = Measure::DescribeFaceAt(body, index);
    if (face && face->kind == "cylinder" && face->radius < 5.0)
      rig.bore = ElementRef{body.createdBy, mapped};
  }
  REQUIRE(rig.bore.IsSet());
  if (threadIt) {
    auto thread = std::make_unique<ThreadFeature>("M8", rig.bore, "M8", 1.25);
    thread->rightHanded = rightHand;
    thread->allowEngagement = true;
    doc.AddFeature(std::move(thread));
    REQUIRE(doc.Regenerate());
    INFO(doc.GetFeature(doc.FeatureCount() - 1)->GetError());
    REQUIRE(doc.GetFeature(doc.FeatureCount() - 1)->GetError().empty());
    REQUIRE(doc.GetBodies().front().threadRegions.size() == 1);
  }
  ui::SetActivePart(state, ui::AddAssembly(state, "Rig"));
  Occurrence occ;
  occ.partId = rig.blockPart;
  occ.name = "Block";
  occ.fixed = true;
  rig.blockOcc = state.assembly->AddOccurrence(occ);
}

const Body& BodyOf(ui::AppState& state, uint64_t occ) {
  const Occurrence* o = state.assembly->FindById(occ);
  REQUIRE(o != nullptr);
  const Document* doc = ui::OccurrencePartDoc(state, *o);
  REQUIRE(doc != nullptr);
  REQUIRE(doc->GetBodies().size() == 1);
  return doc->GetBodies()[0];
}

glm::dmat4 WorldOf(ui::AppState& state, uint64_t occ) {
  return ui::OccurrenceMatrix(*state.assembly->FindById(occ));
}

} // namespace

TEST_CASE("A rod end is two pieces and a swivel, and one BOM row",
          "[actions][parts][swivel]") {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  std::string error;
  CHECK(ui::AddRodEnd(state, "SIKAC 8 M", {}, {1, 0, 0, 0}, &error).outer == 0);
  CHECK_THAT(error, ContainsSubstring("ASSEMBLY"));
  ui::SetActivePart(state, ui::AddAssembly(state, "Rig"));
  const size_t tabs = state.parts.size();
  CHECK(ui::AddRodEnd(state, "SIKAC 9 M", {}, {1, 0, 0, 0}, &error).outer == 0);
  CHECK(state.parts.size() == tabs); // a refusal leaves no tab
  CHECK(state.assemblyHistory.undo.empty());

  const ui::SwivelPlacement a =
      ui::AddRodEnd(state, "SIKAC 8 M", {}, {1, 0, 0, 0}, &error);
  REQUIRE(a.outer != 0);
  const ui::SwivelPlacement b =
      ui::AddRodEnd(state, "SIKAC 8 M", {100, 0, 0}, {1, 0, 0, 0}, &error);
  REQUIRE(b.outer != 0);
  const ui::SwivelPlacement g = ui::AddSphericalBearing(
      state, "GE 12 E", {0, 50, 0}, {1, 0, 0, 0}, &error);
  REQUIRE(g.outer != 0);
  CHECK(state.assembly->GetOccurrences().size() == 6);
  CHECK(state.assemblyHistory.undo.size() == 3); // one step each

  const Mate* swivelMate = state.assembly->FindMateById(a.mate);
  REQUIRE(swivelMate != nullptr);
  CHECK(swivelMate->type == MateType::Ball);
  CHECK(swivelMate->a.occurrenceId == a.inner);
  CHECK(swivelMate->b.occurrenceId == a.outer);
  REQUIRE(swivelMate->coneRad);
  CHECK_THAT(swivelMate->coneRad->value, WithinAbs(14.0 * kPi / 180, 1e-12));
  // As placed, nothing moves.
  CHECK(ui::SolveActiveAssembly(state) == 0);
  CHECK(glm::length(state.assembly->FindById(a.outer)->position) < 1e-9);
  CHECK(glm::length(state.assembly->FindById(a.inner)->position) < 1e-9);

  // Two rod ends and a bearing are two rows; each ball is in its row's mass.
  const ui::BomTable bom = ui::ComputeBom(state);
  REQUIRE(bom.rows.size() == 2);
  for (const ui::BomRow& row : bom.rows) {
    INFO(row.partName);
    CHECK(row.bought());
    if (row.designation == "SIKAC 8 M") {
      CHECK(row.standard == "iso12240-4");
      CHECK(row.quantity == 2);
      const double housing = SteelMassG(BodyOf(state, a.outer));
      const double ball = SteelMassG(BodyOf(state, a.inner));
      CHECK_THAT(row.unitMassG, WithinAbs(housing + ball, 1e-6));
      // ...heavier than the catalogue's 43 g, and by a known amount: the
      // shank is drawn round at its d4 max, without its wrench flats.
      CHECK(row.unitMassG > 43.0);
      CHECK(row.unitMassG < 43.0 * 1.6);
    } else {
      CHECK(row.designation == "GE 12 E");
      CHECK(row.standard == "iso12240-1");
      CHECK(row.quantity == 1);
    }
  }
  CHECK(bom.warnings.empty());
}

TEST_CASE("A rod end on a pin swivels within its tilt angle",
          "[actions][parts][swivel]") {
  // A Ø8 pin, grounded, through a SIKAC 8 M's ball.
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  const size_t pinTab = ui::AddPart(state, "Pin");
  ui::SetActivePart(state, pinTab);
  const uint64_t pinPart = state.parts[pinTab].id;
  state.document->AddFeature(std::make_unique<CylinderFeature>(
      "Pin", glm::dvec3(0, 0, -20), glm::dvec3(0, 0, 1), 4.0, 40.0));
  REQUIRE(state.document->Regenerate());
  ElementRef pinFace;
  {
    const Body& pinBody = state.document->GetBodies().front();
    for (const auto& [index, mapped] : pinBody.elementMap.names)
      if (Measure::DescribeFaceAt(pinBody, index)->kind == "cylinder")
        pinFace = ElementRef{pinBody.createdBy, mapped};
  }
  REQUIRE(pinFace.IsSet());
  ui::SetActivePart(state, ui::AddAssembly(state, "Link"));
  Occurrence pin;
  pin.partId = pinPart;
  pin.name = "Pin";
  pin.fixed = true;
  const uint64_t pinOcc = state.assembly->AddOccurrence(pin);

  std::string error;
  const ui::SwivelPlacement rod =
      ui::AddRodEnd(state, "SIKAC 8 M", {}, {1, 0, 0, 0}, &error);
  REQUIRE(rod.outer != 0);
  // The ball on the pin, as placed.
  const uint64_t ballFeature = BodyOf(state, rod.inner).createdBy;
  Mate onPin;
  onPin.name = "On pin";
  onPin.type = MateType::Fastened;
  onPin.a.occurrenceId = pinOcc;
  onPin.a.anchor.face = pinFace;
  onPin.b.occurrenceId = rod.inner;
  onPin.b.anchor.face = {ballFeature, std::to_string(ballFeature) + "/bore"};
  REQUIRE(ui::AddMateAsPlaced(state, onPin) != 0);
  REQUIRE(ui::SolveActiveAssembly(state) == 0);

  // Tilt the housing 10 degrees: inside the catalogue's 14, so it stands;
  // the ball stays on the pin.
  const auto tilt = [&](double deg) {
    Mate* m = state.assembly->FindMateById(rod.mate);
    REQUIRE(m != nullptr);
    m->ballRotation = glm::angleAxis(deg * kPi / 180, glm::dvec3(1, 0, 0));
    return m;
  };
  CHECK(assembly::MateOutsideRange(*tilt(10.0)).empty());
  CHECK(ui::SolveActiveAssembly(state) == 0);
  const glm::dvec3 housingZ =
      glm::dvec3(WorldOf(state, rod.outer) * glm::dvec4(0, 0, 1, 0));
  const glm::dvec3 ballZ =
      glm::dvec3(WorldOf(state, rod.inner) * glm::dvec4(0, 0, 1, 0));
  CHECK_THAT(std::acos(std::clamp(glm::dot(housingZ, ballZ), -1.0, 1.0)) * 180 /
                 kPi,
             WithinAbs(10.0, 1e-6));
  CHECK_THAT(ballZ.z, WithinAbs(1.0, 1e-9)); // the ball is still on the pin
  // The swivel's centre stays on the pin's axis.
  const glm::dvec3 centre =
      glm::dvec3(WorldOf(state, rod.outer) * glm::dvec4(0, 0, 0, 1));
  CHECK(glm::length(centre) < 1e-6);
  // The pin is only in the ball: at that tilt it does not touch the housing.
  const Document* pinDoc = ui::PartDocById(state, pinPart);
  REQUIRE(pinDoc != nullptr);
  const auto clash = Measure::ContactBetween(
      {BodyOf(state, rod.outer)}, WorldOf(state, rod.outer),
      pinDoc->GetBodies(), WorldOf(state, pinOcc));
  REQUIRE(clash);
  CHECK(clash->volume < 1e-6);
  // Nor does the ball clash with the housing it tilted in.
  const auto ballInHousing = Measure::ContactBetween(
      {BodyOf(state, rod.outer)}, WorldOf(state, rod.outer),
      {BodyOf(state, rod.inner)}, WorldOf(state, rod.inner));
  REQUIRE(ballInHousing);
  CHECK(ballInHousing->volume < 1e-6);

  // Past 14 degrees is outside the cone, and said so.
  CHECK_THAT(assembly::MateOutsideRange(*tilt(20.0)),
             ContainsSubstring("cone"));
}

TEST_CASE("fit_rod_end takes the rod end of the hole's thread and hand",
          "[actions][parts][swivel]") {
  Rig rig;
  BuildRig(rig, /*rightHand=*/false);
  ui::AppState& state = rig.state;
  const ui::RimPick pick{rig.blockOcc, rig.bore, {}};

  // A tapped M8 LH hole takes the LH male rod ends, two series of them.
  ui::RodEndRequest dry;
  dry.dryRun = true;
  ui::RodEndFit fit = ui::FitRodEnd(state, pick, dry);
  CHECK_FALSE(fit.ok);
  CHECK(fit.candidates == std::vector<std::string>{"SALKAC 8 M", "SAL 8 E"});
  CHECK_THAT(fit.why, ContainsSubstring("Say which"));

  // A right-hand one is refused naming what it takes, as is another size or
  // a female.
  dry.designation = "SAKAC 8 M";
  fit = ui::FitRodEnd(state, pick, dry);
  CHECK_FALSE(fit.ok);
  CHECK_THAT(fit.why, ContainsSubstring("is right-hand"));
  CHECK_THAT(fit.why, ContainsSubstring("SALKAC 8 M"));
  dry.designation = "SALKAC 10 M";
  fit = ui::FitRodEnd(state, pick, dry);
  CHECK_FALSE(fit.ok);
  CHECK_THAT(fit.why, ContainsSubstring("threaded M10"));
  dry.designation = "SILKAC 8 M";
  fit = ui::FitRodEnd(state, pick, dry);
  CHECK_FALSE(fit.ok);
  CHECK_THAT(fit.why, ContainsSubstring("female"));
  CHECK(state.assembly->GetOccurrences().size() == 1); // refused, unchanged

  // The series says which. The shank goes in from the top face by the
  // shorter thread: the hole's 15 (the SALKAC's is 25), its axis down the
  // hole, the eye above it.
  dry.designation.clear();
  dry.series = "K";
  fit = ui::FitRodEnd(state, pick, dry);
  INFO(fit.why);
  REQUIRE(fit.ok);
  CHECK(fit.designation == "SALKAC 8 M");
  CHECK_FALSE(fit.rightHand);
  CHECK_THAT(fit.engagementMm, WithinAbs(15.0, 1e-6));
  const parts::RodEndRow& row = *parts::FindRodEnd("SALKAC 8 M");
  CHECK_THAT(fit.position.z, WithinAbs(20.0 - 15.0 + row.h, 1e-6));
  CHECK_THAT((fit.orientation * glm::dvec3(1, 0, 0)).z, WithinAbs(-1, 1e-9));

  ui::RodEndRequest place = dry;
  place.dryRun = false;
  fit = ui::FitRodEnd(state, pick, place);
  REQUIRE(fit.ok);
  REQUIRE(fit.placed.outer != 0);
  CHECK(fit.threadMate != 0);
  CHECK(state.assemblyHistory.undo.size() == 1);
  const glm::dvec3 before =
      state.assembly->FindById(fit.placed.outer)->position;
  CHECK(ui::SolveActiveAssembly(state) == 0);
  CHECK(glm::length(state.assembly->FindById(fit.placed.outer)->position -
                    before) < 1e-6);

  // Screwed in, its thread engages the hole's: no clash.
  const Document* block = ui::PartDocById(state, rig.blockPart);
  REQUIRE(block != nullptr);
  const auto contact = Measure::ContactBetween(
      {BodyOf(state, fit.placed.outer)}, WorldOf(state, fit.placed.outer),
      block->GetBodies(), WorldOf(state, rig.blockOcc));
  REQUIRE(contact);
  CHECK(contact->engagedThreadPairs == 1);
  CHECK(contact->volume < 1e-6);
}

TEST_CASE("A thread of the other hand is not engaged", "[parts][swivel]") {
  // A RH male rod end in a RH and in a LH tapped hole, placed the same way:
  // the RH hole engages it, the LH one is a clash of the thread's overlap.
  for (bool holeRight : {true, false}) {
    INFO(holeRight);
    Rig rig;
    BuildRig(rig, holeRight);
    ui::AppState& state = rig.state;
    std::string error;
    const parts::RodEndRow& row = *parts::FindRodEnd("SAKAC 8 M");
    // The shank (+X) down the hole, 12 in: the eye h - 12 above the top.
    const glm::dquat down = glm::angleAxis(kPi / 2, glm::dvec3(0, 1, 0));
    const ui::SwivelPlacement rod = ui::AddRodEnd(
        state, "SAKAC 8 M", {0, 0, 20.0 - 12.0 + row.h}, down, &error);
    REQUIRE(rod.outer != 0);
    const Document* block = ui::PartDocById(state, rig.blockPart);
    REQUIRE(block != nullptr);
    const auto contact = Measure::ContactBetween(
        {BodyOf(state, rod.outer)}, WorldOf(state, rod.outer),
        block->GetBodies(), WorldOf(state, rig.blockOcc));
    REQUIRE(contact);
    if (holeRight) {
      CHECK(contact->engagedThreadPairs == 1);
      CHECK(contact->volume < 1e-6);
    } else {
      CHECK(contact->engagedThreadPairs == 0);
      CHECK(contact->volume > 1.0);
    }
  }
}

TEST_CASE("fit_rod_end refuses a face with no thread",
          "[actions][parts][swivel]") {
  Rig rig;
  BuildRig(rig, true, /*threadIt=*/false);
  const ui::RodEndFit fit = ui::FitRodEnd(
      rig.state, ui::RimPick{rig.blockOcc, rig.bore, {}}, ui::RodEndRequest{});
  CHECK_FALSE(fit.ok);
  CHECK_THAT(fit.why, ContainsSubstring("no thread"));
}

TEST_CASE("A bought part is named where it is placed", "[actions][parts]") {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  ui::SetActivePart(state, ui::AddAssembly(state, "Rig"));
  const auto call = [&](const std::string& method,
                        const nlohmann::json& params) {
    const remote::RpcParams p{params};
    const auto r = remote::HandleAssemblyRpc(state, method, p);
    REQUIRE(r.has_value());
    return *r;
  };
  const auto nameOf = [&](uint64_t id) {
    const Occurrence* o = state.assembly->FindById(id);
    REQUIRE(o != nullptr);
    return o->name;
  };

  const nlohmann::json rod =
      call("add_rod_end",
           {{"designation", "SIKAC 8 M"}, {"name", "Pushrod FL outer"}});
  CHECK(nameOf(rod.at("occurrence").get<uint64_t>()) == "Pushrod FL outer");
  CHECK(nameOf(rod.at("inner").get<uint64_t>()) ==
        "Pushrod FL outer inner ring");
  const nlohmann::json bolt =
      call("add_fastener", {{"standard", "iso4017"},
                            {"size", "M8"},
                            {"length", 35.0},
                            {"name", "LCA FL front bolt"}});
  CHECK(nameOf(bolt.at("occurrence").get<uint64_t>()) == "LCA FL front bolt");
  const nlohmann::json bearing =
      call("add_bearing", {{"designation", "6200"}, {"name", "Rocker FL"}});
  CHECK(nameOf(bearing.at("occurrence").get<uint64_t>()) == "Rocker FL");
  // Without a name it is the designation, as before.
  const nlohmann::json plain =
      call("add_fastener",
           {{"standard", "iso4017"}, {"size", "M8"}, {"length", 35.0}});
  CHECK(nameOf(plain.at("occurrence").get<uint64_t>()) == "ISO 4017 M8x35");
  // A name that is not one is refused before anything is placed.
  const size_t before = state.assembly->GetOccurrences().size();
  const size_t steps = state.assemblyHistory.undo.size();
  CHECK_THROWS_WITH(
      call("add_rod_end", {{"designation", "SIKAC 8 M"}, {"name", ""}}),
      ContainsSubstring("non-empty string"));
  CHECK_THROWS_WITH(call("add_fastener", {{"standard", "iso4017"},
                                          {"size", "M8"},
                                          {"length", 35.0},
                                          {"name", 3}}),
                    ContainsSubstring("non-empty string"));
  CHECK(state.assembly->GetOccurrences().size() == before);
  CHECK(state.assemblyHistory.undo.size() == steps);
  // Named in the placement's own undo step: one undo takes both away.
  REQUIRE(ui::UndoAssembly(state));
  CHECK(state.assembly->GetOccurrences().size() == before - 1);
  REQUIRE(ui::UndoAssembly(state)); // the bearing
  REQUIRE(ui::UndoAssembly(state)); // the named bolt
  REQUIRE(ui::UndoAssembly(state)); // the rod end, both pieces at once
  CHECK(state.assembly->GetOccurrences().empty());
}

TEST_CASE("A swivel's ball turned by hand stays turned through the solve",
          "[actions][parts][swivel]") {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  ui::SetActivePart(state, ui::AddAssembly(state, "Rig"));
  const auto call = [&](const std::string& method,
                        const nlohmann::json& params) {
    const remote::RpcParams p{params};
    const auto r = remote::HandleAssemblyRpc(state, method, p);
    REQUIRE(r.has_value());
    return *r;
  };
  std::string error;
  const ui::SwivelPlacement rod =
      ui::AddRodEnd(state, "SIKAC 8 M", {10, 20, 30}, {1, 0, 0, 0}, &error);
  REQUIRE(rod.outer != 0);
  call("set_occurrence_fixed", {{"occurrence", rod.outer}, {"fixed", true}});
  const glm::dmat4 housing = WorldOf(state, rod.outer);

  // The ball onto a bolt 40 degrees round its bore and 5 degrees off it:
  // inside the swivel's cone, so the mate leaves that rotation free.
  const glm::dquat want =
      glm::normalize(glm::angleAxis(glm::radians(5.0), glm::dvec3(1, 0, 0)) *
                     glm::angleAxis(glm::radians(40.0), glm::dvec3(0, 0, 1)));
  const nlohmann::json out = call(
      "set_occurrence_transform",
      {{"occurrence", rod.inner},
       {"transform", {{"orientation", {want.x, want.y, want.z, want.w}}}}});
  CHECK(out.at("solve").at("errored_mates").get<int>() == 0);
  CHECK(out.at("solve").at("kept_in_mates") ==
        nlohmann::json::array({rod.mate}));
  const Occurrence* ball = state.assembly->FindById(rod.inner);
  CHECK(std::abs(glm::dot(ball->orientation, want)) ==
        Catch::Approx(1.0).margin(1e-9));
  // Its centre is the swivel's, and the housing did not move.
  CHECK(glm::length(ball->position - glm::dvec3(10, 20, 30)) < 1e-9);
  const glm::dmat4 after = WorldOf(state, rod.outer);
  for (int c = 0; c < 4; c++)
    CHECK(glm::length(after[c] - housing[c]) < 1e-9);

  // Past the cone it is held at the cone, not refused and not put back.
  const glm::dquat far =
      glm::angleAxis(glm::radians(60.0), glm::dvec3(1, 0, 0));
  call("set_occurrence_transform",
       {{"occurrence", rod.inner},
        {"transform", {{"orientation", {far.x, far.y, far.z, far.w}}}}});
  const Mate* swivel = state.assembly->FindMateById(rod.mate);
  REQUIRE(swivel != nullptr);
  REQUIRE(swivel->coneRad.has_value());
  const glm::dvec3 z =
      glm::mat3_cast(state.assembly->FindById(rod.inner)->orientation)[2];
  CHECK(std::acos(std::clamp(z.z, -1.0, 1.0)) ==
        Catch::Approx(swivel->coneRad->value).margin(1e-6));
}

TEST_CASE("A rod end screwed into a tapped Hole engages its thread",
          "[actions][parts][swivel]") {
  // A Hole's tapped fit drills the tap maker's size (M8: 6.8), not D - P
  // (6.75): the engagement check took only the one and left the rod end in
  // the hole a 157 mm3 clash, `engaged_thread_pairs` 0.
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  ui::SetActivePart(state, ui::AddPart(state, "Block"));
  const uint64_t blockPart = state.parts[state.activePart].id;
  Document& doc = *state.document;
  doc.AddFeature(std::make_unique<CylinderFeature>(
      "Block", glm::dvec3(0, 0, 0), glm::dvec3(0, 0, 1), 15.0, 20.0));
  auto mouth = std::make_unique<SketchFeature>(
      "Mouth",
      SketchPlane(glm::vec3(0, 0, 20), glm::vec3(0, 0, 1), glm::vec3(1, 0, 0)));
  mouth->AddEntity(sketch::Point{{0, 0}, 1});
  doc.AddFeature(std::move(mouth));
  auto hole = std::make_unique<HoleFeature>(
      "Tapped", doc.GetFeature(doc.FeatureCount() - 1)->GetId(),
      HoleKind::Simple, 1.0, 15.0);
  hole->fitThread = "M8";
  hole->fitKind = "tapped";
  doc.AddFeature(std::move(hole));
  REQUIRE(doc.Regenerate());
  REQUIRE(doc.GetFeature(doc.FeatureCount() - 1)->GetError().empty());
  const Body& body = doc.GetBodies().front();
  REQUIRE(body.threadRegions.size() == 1);
  const ElementRef bore = body.threadRegions.front().face;
  ui::SetActivePart(state, ui::AddAssembly(state, "Rig"));
  Occurrence occ;
  occ.partId = blockPart;
  occ.name = "Block";
  occ.fixed = true;
  const uint64_t blockOcc = state.assembly->AddOccurrence(occ);

  ui::RodEndRequest place;
  place.series = "K";
  const ui::RodEndFit fit =
      ui::FitRodEnd(state, ui::RimPick{blockOcc, bore, {}}, place);
  INFO(fit.why);
  REQUIRE(fit.ok);
  // Placed as the interference RPC places them: world-space copies.
  const auto contact = Measure::ContactBetween(
      ui::OccurrenceSubtreeBodies(state, blockOcc), glm::dmat4(1.0),
      ui::OccurrenceSubtreeBodies(state, fit.placed.outer), glm::dmat4(1.0));
  REQUIRE(contact);
  CHECK(contact->engagedThreadPairs == 1);
  CHECK(contact->volume < 1e-6);
}
