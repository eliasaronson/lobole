// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Pattern mates (docs/assemblies/README.md#pattern-mates): a part placed by
// its holes. Every alignment is measured on the bores the regenerated parts
// have, placed where the solve put their occurrences -- never on the
// patterns' own numbers.

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "core/AssemblySolve.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/ElementOrigin.h"
#include "core/PatternMate.h"
#include "core/features/FrameFeature.h"
#include "core/features/HoleFeature.h"
#include "core/features/HolePatternFeature.h"
#include "core/io/Serialization.h"
#include "ui/AppActionsInternal.h" // SlotAssembly
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/DerivedActions.h"
#include "ui/DocumentSlots.h"
#include "ui/PatternMateActions.h"

#include "TestIO.h"
#include "TestPaths.h"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include <filesystem>
#include <map>
#include <memory>
#include <string>
#include <vector>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
namespace fs = std::filesystem;

namespace {

std::string FaceFacing(const Body& body, const glm::dvec3& n) {
  for (const auto& [idx, name] : body.elementMap.names) {
    glm::dvec3 c, nrm, u;
    if (body.shape.FacePlane(idx, c, nrm, u) && glm::dot(nrm, n) > 1 - 1e-9)
      return name;
  }
  return {};
}

struct Bore {
  glm::dvec3 point;
  glm::dvec3 axis;
};

std::map<uint32_t, Bore> BoresOf(const Document& doc, uint64_t holeId,
                                 const glm::dmat4& place) {
  std::map<uint32_t, Bore> out;
  for (const Body& b : doc.GetBodies())
    for (const auto& [idx, name] : b.elementMap.names) {
      const topo::ElementOrigin o = topo::DecodeElementName(name);
      if (!o.ok || o.madeBy != holeId || o.role != topo::ElementRole::Bore)
        continue;
      glm::dvec3 origin, axis, x;
      REQUIRE(b.shape.FaceAxis(idx, origin, axis, x));
      out[o.entity] = {glm::dvec3(place * glm::dvec4(origin, 1.0)),
                       glm::normalize(glm::dmat3(place) * axis)};
    }
  return out;
}

double FromLine(const glm::dvec3& p, const Bore& b) {
  const glm::dvec3 v = p - b.point;
  return glm::length(v - glm::dot(v, b.axis) * b.axis);
}

uint64_t LastId(const Document& doc) {
  return doc.GetFeature(doc.FeatureCount() - 1)->GetId();
}

std::unique_ptr<HoleFeature> ThroughHoleOn(uint64_t pattern) {
  auto ho = std::make_unique<HoleFeature>("Holes", 0, HoleKind::Simple, 1, 1);
  ho->patternId = pattern;
  ho->fitKind = "normal";
  ho->through = true;
  return ho;
}

ui::AppState MakeState() {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state, "Tab");
  return state;
}

// A 60 x 40 x 6 plate with a pattern on its top face and a Hole on it.
std::pair<uint64_t, uint64_t> TabWithPattern(Document& doc,
                                             std::vector<glm::dvec2> points = {
                                                 {-12, 4}, {12, 4}, {0, -9}}) {
  doc.AddFeature(
      std::make_unique<BoxFeature>("Tab", glm::vec3(-30, -20, 0), 60, 40, 6));
  const uint64_t box = LastId(doc);
  auto hp = std::make_unique<HolePatternFeature>("Tab holes");
  hp->face = {box, FaceFacing(doc.GetBodies()[0], {0, 0, 1})};
  hp->pointExprs.assign(points.size(), Vec2Exprs{});
  hp->points = std::move(points);
  hp->origin[0] = 5;
  hp->origin[1] = -2;
  hp->rotationDeg = ExprValue(30.0);
  hp->thread = "M5";
  doc.AddFeature(std::move(hp));
  const uint64_t pat = LastId(doc);
  doc.AddFeature(ThroughHoleOn(pat));
  REQUIRE(doc.Regenerate());
  return {pat, LastId(doc)};
}

// An 80 x 60 x 2 panel: a copy of `pattern` of part `source` on its bottom
// face, with a Hole on it.
std::pair<uint64_t, uint64_t> PanelWithCopy(ui::AppState& state,
                                            uint64_t source, uint64_t pattern,
                                            bool follow = true) {
  Document& doc = *state.document;
  doc.AddFeature(
      std::make_unique<BoxFeature>("Panel", glm::vec3(-40, -30, 0), 80, 60, 2));
  const uint64_t box = LastId(doc);
  auto hp = std::make_unique<HolePatternFeature>("Panel holes");
  hp->face = {box, FaceFacing(doc.GetBodies()[0], {0, 0, -1})};
  hp->origin[0] = -7;
  hp->origin[1] = 4;
  hp->rotationDeg = ExprValue(70.0);
  hp->facing = HolePatternFeature::Facing::Opposed;
  hp->follow = follow;
  REQUIRE(ui::PointPatternAt(state, *hp, source, pattern).empty());
  REQUIRE(state.commands->Execute(
      std::make_unique<AddFeatureCommand>(std::move(hp)), doc));
  const uint64_t copy = LastId(doc);
  REQUIRE(state.commands->Execute(
      std::make_unique<AddFeatureCommand>(ThroughHoleOn(copy)), doc));
  return {copy, LastId(doc)};
}

// A panel whose own pattern (no link) has `points`, on its bottom face.
std::pair<uint64_t, uint64_t> PanelWithPoints(Document& doc,
                                              std::vector<glm::dvec2> points) {
  doc.AddFeature(
      std::make_unique<BoxFeature>("Panel", glm::vec3(-40, -30, 0), 80, 60, 2));
  const uint64_t box = LastId(doc);
  auto hp = std::make_unique<HolePatternFeature>("Panel holes");
  hp->face = {box, FaceFacing(doc.GetBodies()[0], {0, 0, -1})};
  hp->pointExprs.assign(points.size(), Vec2Exprs{});
  hp->points = std::move(points);
  hp->thread = "M5";
  doc.AddFeature(std::move(hp));
  const uint64_t pat = LastId(doc);
  doc.AddFeature(ThroughHoleOn(pat));
  REQUIRE(doc.Regenerate());
  return {pat, LastId(doc)};
}

void MovePoint(ui::AppState& state, uint64_t id, size_t i, double du) {
  size_t index = 0;
  auto* hp = dynamic_cast<HolePatternFeature*>(
      state.document->FindFeatureById(id, &index));
  REQUIRE(hp != nullptr);
  const nlohmann::json before = DocumentIO::FeatureToJson(*hp);
  HolePatternFeature changed = *hp;
  changed.points.at(i).x += du;
  REQUIRE(state.commands->Execute(
      std::make_unique<ModifyFeatureCommand>(
          index, before, DocumentIO::FeatureToJson(changed)),
      *state.document));
}

void MoveOrigin(ui::AppState& state, uint64_t id, double du) {
  size_t index = 0;
  auto* hp = dynamic_cast<HolePatternFeature*>(
      state.document->FindFeatureById(id, &index));
  REQUIRE(hp != nullptr);
  const nlohmann::json before = DocumentIO::FeatureToJson(*hp);
  HolePatternFeature changed = *hp;
  changed.origin[0] += du;
  REQUIRE(state.commands->Execute(
      std::make_unique<ModifyFeatureCommand>(
          index, before, DocumentIO::FeatureToJson(changed)),
      *state.document));
}

Connector On(uint64_t occ, uint64_t pattern) {
  Connector c;
  c.occurrenceId = occ;
  c.anchor.patternId = pattern;
  return c;
}

// An assembly placing the tab fixed at an awkward pose and the panel loose
// somewhere else. Returns {asm slot, tab occurrence, panel occurrence}.
struct Rig {
  size_t slot = 0;
  uint64_t tab = 0, panel = 0;
};
Rig MakeRig(ui::AppState& state, uint64_t tabPart, uint64_t panelPart,
            bool mirrorPanel = false) {
  Rig r;
  r.slot = ui::AddAssembly(state, "Rig");
  AssemblyDocument& a = *state.assembly;
  Occurrence ot;
  ot.name = "Tab";
  ot.partId = tabPart;
  ot.fixed = true;
  ot.position = {10, -40, 300};
  ot.orientation = glm::angleAxis(0.7, glm::normalize(glm::dvec3(1, 2, 3)));
  r.tab = a.AddOccurrence(ot);
  Occurrence op;
  op.name = "Panel";
  op.partId = panelPart;
  op.position = {500, 0, 0};
  op.mirror = mirrorPanel;
  r.panel = a.AddOccurrence(op);
  return r;
}

// Every bore of the panel lies on its bore of the tab, as the two stand.
void CheckBoresMeet(ui::AppState& state, const Rig& r, uint64_t holeTab,
                    uint64_t holePanel, bool byId = true) {
  const AssemblyDocument& a = *state.assembly;
  const assembly::PartResolver parts = ui::PartResolverFor(state);
  const Occurrence& ot = *a.FindById(r.tab);
  const Occurrence& op = *a.FindById(r.panel);
  const auto ba =
      BoresOf(*assembly::PlacedPartOf(parts, ot), holeTab, ot.Rigid());
  const auto bb =
      BoresOf(*assembly::PlacedPartOf(parts, op), holePanel, op.Rigid());
  REQUIRE(!ba.empty());
  REQUIRE(ba.size() == bb.size());
  for (const auto& [id, bore] : ba) {
    INFO("hole " << id);
    double best = 1e9;
    for (const auto& [idb, other] : bb)
      if (!byId || idb == id) {
        CHECK_THAT(std::abs(glm::dot(bore.axis, other.axis)),
                   WithinAbs(1.0, 1e-9));
        best = std::min(best, FromLine(other.point, bore));
      }
    CHECK_THAT(best, WithinAbs(0.0, 1e-6));
  }
}

} // namespace

TEST_CASE("A pattern mate places a copy's part with every bore on its bore",
          "[assembly][pattern][solver]") {
  ui::AppState state = MakeState();
  const uint64_t tab = state.parts[0].id;
  const auto [pat, holeA] = TabWithPattern(*state.document);
  const size_t panelSlot = ui::AddPart(state, "Panel");
  const uint64_t panel = state.parts[panelSlot].id;
  const auto [copy, holeB] = PanelWithCopy(state, tab, pat);
  const Rig r = MakeRig(state, tab, panel);

  const std::vector<ui::PatternPair> pairs = {
      {On(r.tab, pat), On(r.panel, copy)}};
  const ui::PatternMatePlan plan = ui::PlanPatternMates(state, pairs, false);
  REQUIRE(plan.ok);
  CHECK(plan.holes == std::vector<int>{3});
  CHECK(plan.comparisons.at(0).linked);
  const std::vector<uint64_t> ids =
      ui::AddPatternMates(state, pairs, plan, "", 0.0, "", false);
  REQUIRE(ids.size() == 1);
  const Mate& m = *state.assembly->FindMateById(ids[0]);
  CHECK(assembly::IsPatternMate(m));
  CHECK(m.name == "Pattern");
  CHECK(m.type == MateType::Fastened);
  CHECK(m.flipped);
  CHECK(m.error.empty());
  CheckBoresMeet(state, r, holeA, holeB);

  // Placed by its pattern, the panel follows a tab moved anywhere.
  ui::SnapshotAssembly(state);
  Occurrence* ot = state.assembly->FindById(r.tab);
  ot->position = {-80, 12, 4};
  ot->orientation = glm::angleAxis(2.1, glm::dvec3(0, 1, 0));
  REQUIRE(ui::SolveActiveAssembly(state) == 0);
  CheckBoresMeet(state, r, holeA, holeB);

  // An offset (a gasket) stands the panel off along the tab's joint Z.
  SECTION("with an offset") {
    REQUIRE(ui::UndoAssembly(state));
    REQUIRE(ui::UndoAssembly(state)); // the mate
    const ui::PatternMatePlan withGap =
        ui::PlanPatternMates(state, pairs, false, 1.5);
    REQUIRE(withGap.ok);
    const auto gap =
        ui::AddPatternMates(state, pairs, withGap, "Gasket", 1.5, "", false);
    REQUIRE(gap.size() == 1);
    const auto side = assembly::ResolveConnectorPattern(
        On(r.tab, pat), *state.assembly, ui::PartResolverFor(state),
        ui::AssemblyResolverFor(state));
    REQUIRE(side);
    const glm::dmat4 tabFrame = state.assembly->FindById(r.tab)->Rigid() *
                                assembly::PlacedJointFrame(*side);
    const auto panelSide = assembly::ResolveConnectorPattern(
        On(r.panel, copy), *state.assembly, ui::PartResolverFor(state),
        ui::AssemblyResolverFor(state));
    const glm::dmat4 panelFrame = state.assembly->FindById(r.panel)->Rigid() *
                                  assembly::PlacedJointFrame(*panelSide);
    const glm::dvec3 d = glm::dvec3(panelFrame[3]) - glm::dvec3(tabFrame[3]);
    CHECK_THAT(glm::dot(d, glm::dvec3(tabFrame[2])), WithinAbs(1.5, 1e-9));
  }
}

TEST_CASE("A pattern mate on a mirrored occurrence compares its layout as "
          "placed",
          "[assembly][pattern][solver]") {
  ui::AppState state = MakeState();
  const uint64_t tab = state.parts[0].id;
  const auto [pat, holeA] =
      TabWithPattern(*state.document, {{-12, 4}, {15, 4}, {0, -9}});
  const size_t panelSlot = ui::AddPart(state, "Panel");
  const uint64_t panel = state.parts[panelSlot].id;
  // On the mirror image u is negated, and the mate turns b over (v
  // negated): this layout is the tab's only as the mirror image places it.
  // The tab's pattern stands at origin (5, -2), turned 30 degrees; the
  // panel's at its own origin, unturned -- the layouts compare in their
  // joint frames, so neither matters.
  const auto [own, holeB] =
      PanelWithPoints(*state.document, {{12, -4}, {-15, -4}, {0, 9}});
  SECTION("mirrored, it lines up") {
    const Rig r = MakeRig(state, tab, panel, /*mirrorPanel=*/true);
    const std::vector<ui::PatternPair> pairs = {
        {On(r.tab, pat), On(r.panel, own)}};
    const ui::PatternMatePlan plan = ui::PlanPatternMates(state, pairs, false);
    INFO(plan.why);
    REQUIRE(plan.ok);
    CHECK_FALSE(plan.comparisons.at(0).linked);
    const auto ids = ui::AddPatternMates(state, pairs, plan, "", 0, "", false);
    REQUIRE(ids.size() == 1);
    CHECK(state.assembly->FindMateById(ids[0])->error.empty());
    CheckBoresMeet(state, r, holeA, holeB, /*byId=*/false);
  }
  SECTION("not mirrored, it is refused naming the hole and the distance") {
    const Rig r = MakeRig(state, tab, panel);
    const ui::PatternMatePlan plan = ui::PlanPatternMates(
        state, {{On(r.tab, pat), On(r.panel, own)}}, false);
    CHECK_FALSE(plan.ok);
    CHECK_THAT(plan.why, ContainsSubstring("do not match: hole"));
    CHECK_THAT(plan.why, ContainsSubstring("mm off"));
    CHECK(state.assembly->MateCount() == 0);
  }
}

TEST_CASE("add_mate {patterns}' plan refuses before anything is made",
          "[assembly][pattern]") {
  ui::AppState state = MakeState();
  const uint64_t tab = state.parts[0].id;
  const auto [pat, holeA] = TabWithPattern(*state.document);
  const size_t panelSlot = ui::AddPart(state, "Panel");
  const uint64_t panel = state.parts[panelSlot].id;

  SECTION("layouts 1.2 mm apart, not linked") {
    // The tab's layout as the panel would carry it, one hole 1.2 mm out.
    const auto [own, holeB] =
        PanelWithPoints(*state.document, {{-12, -4}, {13.2, -4}, {0, 9}});
    (void)holeB;
    const Rig r = MakeRig(state, tab, panel);
    const ui::PatternMatePlan plan = ui::PlanPatternMates(
        state, {{On(r.tab, pat), On(r.panel, own)}}, false);
    CHECK_FALSE(plan.ok);
    CHECK_THAT(plan.why, ContainsSubstring("hole 1 is 1.20 mm off"));
    CHECK(plan.badPair == 0);
  }
  SECTION("one hole in all") {
    ui::SetActivePart(state, 0);
    // A single-hole pattern on the tab, and its copy.
    auto hp = std::make_unique<HolePatternFeature>("One");
    const auto* tabPat = dynamic_cast<const HolePatternFeature*>(
        state.document->FindFeatureById(pat));
    hp->face = tabPat->face;
    hp->points = {{0, 0}};
    hp->pointExprs.assign(1, Vec2Exprs{});
    state.document->AddFeature(std::move(hp));
    const uint64_t one = LastId(*state.document);
    REQUIRE(state.document->Regenerate());
    ui::SetActivePart(state, panelSlot);
    const auto [copy, holeB] = PanelWithCopy(state, tab, one);
    (void)holeB;
    const Rig r = MakeRig(state, tab, panel);
    const ui::PatternMatePlan plan = ui::PlanPatternMates(
        state, {{On(r.tab, one), On(r.panel, copy)}}, false);
    CHECK_FALSE(plan.ok);
    CHECK(plan.oneHole);
    CHECK_THAT(plan.why, ContainsSubstring("one hole in all"));
    CHECK_THAT(plan.why, ContainsSubstring("revolute"));
  }
  SECTION("holes all on one axis, however many") {
    // A single hole through the tab, a pattern on each face of it, and the
    // panel's two on each of its faces: two pairs, two holes, one axis --
    // two mates at the ends of one pin, about which the panel still turns.
    const auto single = [&](Document& doc, uint64_t box, glm::dvec3 n,
                            glm::dvec2 at, const char* name) {
      auto hp = std::make_unique<HolePatternFeature>(name);
      hp->face = {box, FaceFacing(doc.GetBodies()[0], n)};
      hp->points = {at};
      hp->pointExprs.assign(1, Vec2Exprs{});
      hp->thread = "M5";
      doc.AddFeature(std::move(hp));
      REQUIRE(doc.Regenerate());
      return LastId(doc);
    };
    ui::SetActivePart(state, 0);
    const uint64_t tabBox = state.document->GetFeatures().front()->GetId();
    const uint64_t top =
        single(*state.document, tabBox, {0, 0, 1}, {0, 0}, "Top");
    const uint64_t under =
        single(*state.document, tabBox, {0, 0, -1}, {0, 0}, "Under");
    ui::SetActivePart(state, panelSlot);
    state.document->AddFeature(std::make_unique<BoxFeature>(
        "Panel", glm::vec3(-40, -30, 0), 80, 60, 2));
    const uint64_t panelBox = LastId(*state.document);
    const uint64_t below =
        single(*state.document, panelBox, {0, 0, -1}, {0, 0}, "Below");
    const uint64_t above =
        single(*state.document, panelBox, {0, 0, 1}, {0, 0}, "Above");
    const Rig r = MakeRig(state, tab, panel);
    const ui::PatternMatePlan plan =
        ui::PlanPatternMates(state,
                             {{On(r.tab, top), On(r.panel, below)},
                              {On(r.tab, under), On(r.panel, above)}},
                             false);
    CHECK_FALSE(plan.ok);
    CHECK_FALSE(plan.oneHole);
    CHECK(plan.oneAxis);
    CHECK_THAT(plan.why, ContainsSubstring("'Panel' would be located by 2 "
                                           "holes all on one axis"));
    CHECK_THAT(plan.why, ContainsSubstring("revolute"));
    CHECK(state.assembly->MateCount() == 0);

    // Off the axis, the same two single holes locate it.
    ui::SetActivePart(state, panelSlot);
    const uint64_t aside =
        single(*state.document, panelBox, {0, 0, 1}, {10, 0}, "Aside");
    ui::SetActivePart(state, 0);
    const uint64_t tabAside =
        single(*state.document, tabBox, {0, 0, -1}, {10, 0}, "Tab aside");
    ui::SetActivePart(state, r.slot);
    const ui::PatternMatePlan off =
        ui::PlanPatternMates(state,
                             {{On(r.tab, top), On(r.panel, below)},
                              {On(r.tab, tabAside), On(r.panel, aside)}},
                             false);
    INFO(off.why);
    CHECK(off.ok);
    CHECK_FALSE(off.oneAxis);
  }
  SECTION("Bolted mates that hold the parts elsewhere") {
    const auto [copy, holeB] = PanelWithCopy(state, tab, pat);
    (void)holeB;
    const Rig r = MakeRig(state, tab, panel);
    // A Bolted mate holding the panel where it lies, 500 mm away -- renamed:
    // it is recognised by its mark, not its name.
    Mate bolted;
    bolted.type = MateType::Fastened;
    bolted.name = "Clamp screws";
    bolted.bolted = true;
    bolted.a.occurrenceId = r.tab;
    bolted.a.anchor.origin = true;
    bolted.b.occurrenceId = r.panel;
    bolted.b.anchor.origin = true;
    REQUIRE(
        ui::DeriveMateFromPlacement(state, bolted, assembly::MateDerive::Pose));
    const uint64_t boltedId = state.assembly->AddMate(bolted);
    REQUIRE(ui::SolveActiveAssembly(state) == 0);
    const std::vector<ui::PatternPair> pairs = {
        {On(r.tab, pat), On(r.panel, copy)}};
    const ui::PatternMatePlan refused =
        ui::PlanPatternMates(state, pairs, false);
    CHECK_FALSE(refused.ok);
    CHECK_THAT(refused.why, ContainsSubstring("Clamp screws (" +
                                              std::to_string(boltedId) + ")"));
    CHECK_THAT(refused.why, ContainsSubstring("replace_fastener_mates"));
    CHECK(state.assembly->MateCount() == 1);
    const ui::PatternMatePlan replaced =
        ui::PlanPatternMates(state, pairs, true);
    REQUIRE(replaced.ok);
    CHECK(replaced.conflicting == std::vector<uint64_t>{boltedId});
    const auto ids =
        ui::AddPatternMates(state, pairs, replaced, "", 0, "", true);
    REQUIRE(ids.size() == 1);
    CHECK(state.assembly->FindMateById(boltedId) == nullptr);
    CHECK(state.assembly->MateCount() == 1);
    // One undo step takes both back.
    REQUIRE(ui::UndoAssembly(state));
    CHECK(state.assembly->FindMateById(boltedId) != nullptr);
    CHECK(state.assembly->MateCount() == 1);
  }
}

TEST_CASE("A copy behind its source: the solve says the holes do not line up",
          "[assembly][pattern][solver][links]") {
  ui::AppState state = MakeState();
  const uint64_t tab = state.parts[0].id;
  const auto [pat, holeA] = TabWithPattern(*state.document);
  const size_t panelSlot = ui::AddPart(state, "Panel");
  const uint64_t panel = state.parts[panelSlot].id;
  const auto [copy, holeB] = PanelWithCopy(state, tab, pat, /*follow=*/false);
  (void)holeB;
  const Rig r = MakeRig(state, tab, panel);
  const std::vector<ui::PatternPair> pairs = {
      {On(r.tab, pat), On(r.panel, copy)}};
  const ui::PatternMatePlan plan = ui::PlanPatternMates(state, pairs, false);
  REQUIRE(plan.ok);
  const auto ids = ui::AddPatternMates(state, pairs, plan, "", 0, "", false);
  REQUIRE(ids.size() == 1);
  const glm::dvec3 placed = state.assembly->FindById(r.panel)->position;

  // Hole 1 moves 1.2 mm in the tab; the copy does not follow.
  ui::SetActivePart(state, 0);
  MovePoint(state, pat, 1, 1.2);
  CHECK(ui::RefreshLinks(state).empty());
  ui::SetActivePart(state, r.slot);
  (void)ui::SolveActiveAssembly(state);
  const Mate& m = *state.assembly->FindMateById(ids[0]);
  CHECK_THAT(m.error,
             ContainsSubstring("holes do not line up: hole 1 is 1.20 mm off"));
  CHECK_THAT(m.error, ContainsSubstring("'Panel/Panel holes' is behind "
                                        "'Tab/Tab holes'"));
  CHECK_THAT(m.misalignedMm, WithinAbs(1.2, 1e-9));
  // The placement stands.
  CHECK_THAT(glm::length(state.assembly->FindById(r.panel)->position - placed),
             WithinAbs(0.0, 1e-9));
  // A new mate on the same pair is refused, saying the copy is stale.
  const ui::PatternMatePlan again = ui::PlanPatternMates(state, pairs, false);
  CHECK_FALSE(again.ok);
  CHECK_THAT(again.why, ContainsSubstring("is behind"));

  // Taking the copy clears it.
  ui::SetActivePart(state, panelSlot);
  REQUIRE(ui::UpdateDerived(state, copy).empty());
  ui::SetActivePart(state, r.slot);
  (void)ui::SolveActiveAssembly(state);
  CHECK(state.assembly->FindMateById(ids[0])->error.empty());
  CHECK(state.assembly->FindMateById(ids[0])->misalignedMm == 0.0);
}

TEST_CASE("A gate that updates a copy moves the part its pattern mate places",
          "[assembly][pattern][links]") {
  ui::AppState state = MakeState();
  const uint64_t tab = state.parts[0].id;
  const auto [pat, holeA] = TabWithPattern(*state.document);
  const size_t panelSlot = ui::AddPart(state, "Panel");
  const uint64_t panel = state.parts[panelSlot].id;
  const auto [copy, holeB] = PanelWithCopy(state, tab, pat);
  const Rig r = MakeRig(state, tab, panel);
  const std::vector<ui::PatternPair> pairs = {
      {On(r.tab, pat), On(r.panel, copy)}};
  const auto plan = ui::PlanPatternMates(state, pairs, false);
  REQUIRE(plan.ok);
  REQUIRE(ui::AddPatternMates(state, pairs, plan, "", 0, "", false).size() ==
          1);
  const glm::dvec3 placed = state.assembly->FindById(r.panel)->position;

  SECTION("a hole moved: the copy's hole moves in the panel, the panel stays") {
    ui::SetActivePart(state, 0);
    MovePoint(state, pat, 1, 3.0);
    // The gate, from the tab's tab: it takes the copy and the assembly,
    // on another tab, follows.
    const auto took = ui::RefreshLinks(state);
    REQUIRE(took.size() == 1);
    CHECK(took[0].partId == panel);
    const AssemblyDocument* a = ui::SlotAssembly(state, r.slot);
    CHECK_THAT(glm::length(a->FindById(r.panel)->position - placed),
               WithinAbs(0.0, 1e-9));
    ui::SetActivePart(state, r.slot);
    CHECK(state.assembly->GetMates().front().error.empty());
    CheckBoresMeet(state, r, holeA, holeB);
  }
  SECTION("the pattern's origin moved: the panel moves with it") {
    ui::SetActivePart(state, 0);
    MoveOrigin(state, pat, 4.0);
    // Nothing for a gate to take (the copy's holes are in its own frame);
    // the assembly, shown again, solves the part that changed.
    CHECK(ui::RefreshLinks(state).empty());
    ui::SetActivePart(state, r.slot);
    CHECK_THAT(
        glm::length(state.assembly->FindById(r.panel)->position - placed),
        WithinAbs(4.0, 1e-6));
    CheckBoresMeet(state, r, holeA, holeB);
  }
}

TEST_CASE("A second pattern mate into one rigid cluster is judged in closed "
          "form",
          "[assembly][pattern][solver][cluster]") {
  ui::AppState state = MakeState();
  // A bracket with a frame on its top face and a two-hole pattern on it.
  Document& br = *state.document;
  br.AddFeature(std::make_unique<BoxFeature>("Bracket", glm::vec3(-20, -20, 0),
                                             40, 40, 6));
  auto fr = std::make_unique<FrameFeature>("Seat", FrameKind::Explicit);
  fr->origin[2] = 6;
  fr->zAxis = {0, 0, 1};
  fr->xAxis = {1, 0, 0};
  br.AddFeature(std::move(fr));
  auto hp = std::make_unique<HolePatternFeature>("Bracket holes");
  hp->frameId = LastId(br);
  hp->points = {{-10, 0}, {10, 0}};
  hp->pointExprs.assign(2, Vec2Exprs{});
  hp->thread = "M5";
  br.AddFeature(std::move(hp));
  const uint64_t pat = LastId(br);
  REQUIRE(br.Regenerate());
  const uint64_t bracket = state.parts[0].id;

  // A panel spanning two brackets 100 mm apart, a copy on a frame at each.
  const size_t panelSlot = ui::AddPart(state, "Panel");
  const uint64_t panel = state.parts[panelSlot].id;
  Document& pd = *state.document;
  pd.AddFeature(std::make_unique<BoxFeature>("Panel", glm::vec3(-20, -20, 0),
                                             140, 40, 2));
  uint64_t copies[2] = {0, 0};
  for (int k = 0; k < 2; k++) {
    auto f = std::make_unique<FrameFeature>("J" + std::to_string(k + 1),
                                            FrameKind::Explicit);
    f->origin[0] = 100.0 * k;
    f->zAxis = {0, 0, 1};
    f->xAxis = {1, 0, 0};
    pd.AddFeature(std::move(f));
    auto cp =
        std::make_unique<HolePatternFeature>("Holes " + std::to_string(k + 1));
    cp->frameId = LastId(pd);
    cp->facing = HolePatternFeature::Facing::Same;
    REQUIRE(ui::PointPatternAt(state, *cp, bracket, pat).empty());
    pd.AddFeature(std::move(cp));
    copies[k] = LastId(pd);
  }
  REQUIRE(pd.Regenerate());

  ui::AddAssembly(state, "Frame");
  AssemblyDocument& a = *state.assembly;
  uint64_t brackets[2];
  for (int k = 0; k < 2; k++) {
    Occurrence o;
    o.name = "Bracket " + std::to_string(k + 1);
    o.partId = bracket;
    o.fixed = true;
    o.position = {100.0 * k, 0, 0};
    brackets[k] = a.AddOccurrence(o);
  }
  Occurrence op;
  op.name = "Panel";
  op.partId = panel;
  op.position = {30, 40, 50};
  const uint64_t pocc = a.AddOccurrence(op);
  const std::vector<ui::PatternPair> pairs = {
      {On(brackets[0], pat), On(pocc, copies[0])},
      {On(brackets[1], pat), On(pocc, copies[1])}};
  const ui::PatternMatePlan plan = ui::PlanPatternMates(state, pairs, false);
  REQUIRE(plan.ok);
  const auto ids = ui::AddPatternMates(state, pairs, plan, "", 0, "", false);
  REQUIRE(ids.size() == 2);
  CHECK(state.assembly->FindMateById(ids[1])->name == "Pattern 2");

  const assembly::SolveReport ok = ui::SolveActiveAssemblyReport(state);
  CHECK(ok.erroredMates == 0);
  // The panel sits on the brackets' top faces, its J1 on bracket 1's seat.
  CHECK_THAT(glm::length(a.FindById(pocc)->position - glm::dvec3(0, 0, 6)),
             WithinAbs(0.0, 1e-9));
  // The second closes inside the ground cluster: redundant, never a cut.
  CHECK(std::count(ok.redundantMates.begin(), ok.redundantMates.end(),
                   ids[1]) == 1);

  // Bracket 2 half a millimetre out: the second does not close.
  ui::SnapshotAssembly(state);
  a.FindById(brackets[1])->position.x += 0.5;
  const assembly::SolveReport off = ui::SolveActiveAssemblyReport(state);
  CHECK(off.erroredMates == 1);
  CHECK_THAT(a.FindMateById(ids[1])->error,
             ContainsSubstring("loop does not close (off by 0.5"));
  CHECK(a.FindMateById(ids[0])->error.empty());
}

TEST_CASE("The pattern-mate golden loads and writes its pattern anchors",
          "[assembly][pattern][golden]") {
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "v273-pattern-mate.json";
  auto doc = testio::LoadAssembly(golden.string());
  REQUIRE(doc != nullptr);
  REQUIRE(doc->MateCount() == 2);
  const Mate& m = doc->GetMates().front();
  CHECK(assembly::IsPatternMate(m));
  CHECK(m.a.anchor.patternId == 5);
  CHECK(m.b.anchor.patternId == 7);
  CHECK(doc->GetMates()[1].offset.value == 1.5);
  const nlohmann::json j = DocumentIO::MateToJson(m);
  CHECK(j.at("a").at("anchor") == nlohmann::json{{"pattern", 5}});
  // A pattern beside a frame is one anchor too many, and refused.
  nlohmann::json bad = j;
  bad["a"]["anchor"]["frame"] = 3;
  CHECK_THROWS_WITH(DocumentIO::MateFromJson(bad),
                    ContainsSubstring("one of them"));
  // ... and a joint does not stand on a pattern.
  Mate joint = m;
  joint.joint = MateJoint{};
  CHECK_THROWS_WITH(DocumentIO::CheckJointMate(joint),
                    ContainsSubstring("a pattern"));
}
