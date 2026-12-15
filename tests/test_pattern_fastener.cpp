// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Fasteners in a pattern (docs/assemblies/README.md#fasteners-in-a-pattern):
// fit_fastener {pattern} filling every hole of a joint a pattern mate
// locates, the hardware alone where a pattern mate holds the parts, the
// fastener mate's mark, and check_fasteners' `no_hole` and `misaligned`.
// Every joint is derived by the real fit from regenerated parts placed by the
// solve, and compared with what the rim path derives on the same hole.

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "core/AssemblySolve.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/Measure.h"
#include "core/PatternMate.h"
#include "core/features/FastenerFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/HoleFeature.h"
#include "core/features/HolePatternFeature.h"
#include "core/features/LoftFeature.h"
#include "core/features/SketchFeature.h"
#include "core/io/Serialization.h"
#include "core/io/SerializationInternal.h" // kVersion
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/DerivedActions.h"
#include "ui/DocumentSlots.h"
#include "ui/PatternMateActions.h"

#include "TestIO.h"
#include "TestPaths.h"

#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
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

// A 60 x 40 x 6 tab: an M5 pattern of three holes on its top face, turned and
// moved off the part origin, drilled through when `drill`.
uint64_t TabWithPattern(Document& doc, bool drill = true) {
  doc.AddFeature(
      std::make_unique<BoxFeature>("Tab", glm::vec3(-30, -20, 0), 60, 40, 6));
  const uint64_t box = LastId(doc);
  auto hp = std::make_unique<HolePatternFeature>("Tab holes");
  hp->face = {box, FaceFacing(doc.GetBodies()[0], {0, 0, 1})};
  hp->points = {{-12, 4}, {12, 4}, {0, -9}};
  hp->pointExprs.assign(hp->points.size(), Vec2Exprs{});
  hp->origin[0] = 5;
  hp->origin[1] = -2;
  hp->rotationDeg = ExprValue(30.0);
  hp->thread = "M5";
  doc.AddFeature(std::move(hp));
  const uint64_t pat = LastId(doc);
  if (drill)
    doc.AddFeature(ThroughHoleOn(pat));
  REQUIRE(doc.Regenerate());
  return pat;
}

// An 80 x 60 x 2 panel carrying a copy of the tab's pattern on its bottom
// face, drilled through when `drill`.
uint64_t PanelWithCopy(ui::AppState& state, uint64_t tab, uint64_t pattern,
                       bool drill = true) {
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
  REQUIRE(ui::PointPatternAt(state, *hp, tab, pattern).empty());
  REQUIRE(state.commands->Execute(
      std::make_unique<AddFeatureCommand>(std::move(hp)), doc));
  const uint64_t copy = LastId(doc);
  if (drill)
    REQUIRE(state.commands->Execute(
        std::make_unique<AddFeatureCommand>(ThroughHoleOn(copy)), doc));
  return copy;
}

Connector On(uint64_t occ, uint64_t pattern) {
  Connector c;
  c.occurrenceId = occ;
  c.anchor.patternId = pattern;
  return c;
}

// The tab fixed at an awkward pose, the panel placed on it by a pattern mate
// (`mate` its id, 0 when `patternMate` is false and the panel is left where
// a first solve with the mate put it, fixed there).
struct Rig {
  uint64_t tab = 0, panel = 0, mate = 0;
  uint64_t tabPattern = 0, panelPattern = 0;
};
Rig MakeRig(ui::AppState& state, bool patternMate = true,
            bool drillTab = true) {
  Rig r;
  const uint64_t tab = state.parts[0].id;
  r.tabPattern = TabWithPattern(*state.document, drillTab);
  const size_t panelSlot = ui::AddPart(state, "Panel");
  const uint64_t panel = state.parts[panelSlot].id;
  r.panelPattern = PanelWithCopy(state, tab, r.tabPattern);
  ui::SetActivePart(state, ui::AddAssembly(state, "Rig"));
  AssemblyDocument& a = *state.assembly;
  Occurrence ot;
  ot.name = "Tab";
  ot.partId = tab;
  ot.fixed = true;
  ot.position = {10, -40, 300};
  ot.orientation = glm::angleAxis(0.7, glm::normalize(glm::dvec3(1, 2, 3)));
  r.tab = a.AddOccurrence(ot);
  Occurrence op;
  op.name = "Panel";
  op.partId = panel;
  op.position = {500, 0, 0};
  r.panel = a.AddOccurrence(op);
  const std::vector<ui::PatternPair> pairs = {
      {On(r.tab, r.tabPattern), On(r.panel, r.panelPattern)}};
  const ui::PatternMatePlan plan = ui::PlanPatternMates(state, pairs, false);
  REQUIRE(plan.ok);
  const auto ids = ui::AddPatternMates(state, pairs, plan, "", 0, "", false);
  REQUIRE(ids.size() == 1);
  r.mate = ids[0];
  if (!patternMate) {
    // Where the mate put it, held there by nothing but being fixed.
    a.RemoveMate(r.mate);
    a.FindById(r.panel)->fixed = true;
    r.mate = 0;
    REQUIRE(ui::SolveActiveAssembly(state) == 0);
  }
  return r;
}

const HolePatternFeature& PatternOf(ui::AppState& state, uint64_t partSlotId,
                                    uint64_t id) {
  const Document* d = ui::PartDocById(state, partSlotId);
  REQUIRE(d != nullptr);
  const auto* hp =
      dynamic_cast<const HolePatternFeature*>(d->FindFeatureById(id));
  REQUIRE(hp != nullptr);
  return *hp;
}

size_t Occurrences(const ui::AppState& state) {
  return state.assembly->GetOccurrences().size();
}

} // namespace

TEST_CASE("fit_fastener {pattern} fills every hole of a joint a pattern mate "
          "locates, with the rim path's joints and no Bolted mate",
          "[parts][pattern][assembly]") {
  ui::AppState state = MakeState();
  const Rig r = MakeRig(state);
  const uint64_t panelPart = state.parts[1].id;
  const HolePatternFeature& copy = PatternOf(state, panelPart, r.panelPattern);
  const ui::PatternPick pick{r.panel, {}, r.panelPattern};

  ui::FastenerRequest request;
  request.dryRun = true;
  const ui::PatternFastenerFit dry =
      ui::FitFastenersToPattern(state, pick, request);
  INFO(dry.why);
  REQUIRE(dry.ok);
  CHECK(dry.label == "Panel/Panel holes");
  CHECK(dry.locatedBy == r.mate);
  REQUIRE(dry.fits.size() == 3);
  CHECK(Occurrences(state) == 2);

  // Each joint is the one the rim path derives on the same hole: the head on
  // the panel's far face, through 2 mm of panel and 6 of tab.
  for (size_t k = 0; k < dry.fits.size(); k++) {
    INFO("hole " << dry.holes[k]);
    std::string why;
    const auto rim = ui::RimOfPatternHole(*ui::PartDocById(state, panelPart),
                                          copy, dry.holes[k], &why);
    REQUIRE(rim);
    const ui::FastenerFit one =
        ui::FitFastenerToHole(state, ui::RimPick{r.panel, *rim}, request);
    REQUIRE(one.ok);
    CHECK(dry.fits[k].size == "M5");
    CHECK(one.size == dry.fits[k].size);
    CHECK_THAT(dry.fits[k].grip, WithinAbs(8.0, 1e-6));
    CHECK(one.length == dry.fits[k].length);
    REQUIRE(one.plan.size() == dry.fits[k].plan.size());
    for (size_t i = 0; i < one.plan.size(); i++)
      CHECK_THAT(
          glm::length(one.plan[i].position - dry.fits[k].plan[i].position),
          WithinAbs(0.0, 1e-9));
  }

  // Placed: one joint per hole, the hardware only, as ONE undo step.
  request.dryRun = false;
  request.nut = "iso4032";
  const ui::PatternFastenerFit placed =
      ui::FitFastenersToPattern(state, pick, request);
  INFO(placed.why);
  REQUIRE(placed.ok);
  CHECK(placed.locatedBy == r.mate);
  REQUIRE(placed.fits.size() == 3);
  for (const ui::FastenerFit& f : placed.fits) {
    CHECK(f.placed.size() == 2); // the screw and its nut
    CHECK(f.mates.empty());
    CHECK(f.locatedBy == r.mate);
  }
  CHECK(Occurrences(state) == 2 + 6);
  CHECK(state.assembly->MateCount() == 1);
  // Every hole now has a fastener, and the stack is right.
  const ui::FastenerReport rep = ui::CheckFasteners(state);
  CHECK(rep.examined == 3);
  for (const ui::FastenerCheck& c : rep.findings)
    FAIL_CHECK(c.kind << ": " << c.why);

  // A second fill is refused for the holes that have one, and changes nothing.
  const ui::PatternFastenerFit again =
      ui::FitFastenersToPattern(state, pick, request);
  CHECK_FALSE(again.ok);
  CHECK_THAT(again.why, ContainsSubstring("already has a fastener"));
  CHECK(Occurrences(state) == 8);

  // The tab moved: the panel and every screw ride with it.
  ui::SnapshotAssembly(state);
  Occurrence* ot = state.assembly->FindById(r.tab);
  ot->position = {-80, 12, 4};
  ot->orientation = glm::angleAxis(2.1, glm::dvec3(0, 1, 0));
  REQUIRE(ui::SolveActiveAssembly(state) == 0);
  const ui::FastenerReport moved = ui::CheckFasteners(state);
  CHECK(moved.examined == 3);
  for (const ui::FastenerCheck& c : moved.findings)
    FAIL_CHECK(c.kind << ": " << c.why);
  REQUIRE(ui::UndoAssembly(state)); // the move

  // One undo takes every joint back.
  REQUIRE(ui::UndoAssembly(state));
  CHECK(Occurrences(state) == 2);
}

TEST_CASE("PlacedScrewLines reads the screws and not their nuts or washers",
          "[parts][pattern][assembly]") {
  // A nut and the washers under it stand on the screw's axis, each a
  // fastener leaf of its own: read as screws, each would be a "screw" whose
  // shank starts at its own face and runs on past the joint.
  ui::AppState state = MakeState();
  const Rig r = MakeRig(state);
  ui::FastenerRequest request;
  request.nut = "iso4032";
  request.washerUnderHead = true;
  request.washerUnderNut = true;
  const ui::PatternFastenerFit placed = ui::FitFastenersToPattern(
      state, ui::PatternPick{r.panel, {}, r.panelPattern}, request);
  INFO(placed.why);
  REQUIRE(placed.ok);
  REQUIRE(placed.fits.size() == 3);
  for (const ui::FastenerFit& f : placed.fits)
    CHECK(f.placed.size() == 4); // screw, two washers, nut
  const std::vector<ui::ScrewLine> lines = ui::PlacedScrewLines(state);
  REQUIRE(lines.size() == 3);
  for (const ui::ScrewLine& line : lines) {
    INFO(line.name);
    CHECK_THAT(line.name, ContainsSubstring("4762"));
    CHECK(line.length > 0.0);
    CHECK_THAT(line.radius, WithinAbs(2.5, 1e-9)); // M5
  }
}

TEST_CASE("ScrewThrough bounds finite screws to their shank length",
          "[parts][pattern][assembly]") {
  ui::ScrewLine screw;
  screw.name = "M6x20";
  screw.origin = {0.0, 500.0, 0.0};
  screw.axis = {0.0, -1.0, 0.0};
  screw.radius = 3.0;
  screw.length = 20.0;
  const std::vector<ui::ScrewLine> lines{screw};

  // Coaxial hole on the opposite side of the car must not read as filled.
  CHECK(ui::ScrewThrough(lines, {0.0, -500.0, 0.0}, {0.0, 1.0, 0.0}) ==
        nullptr);
  CHECK(ui::ScrewThrough(lines, {0.0, 470.0, 0.0}, {0.0, -1.0, 0.0}) ==
        nullptr);
  // A hole on the mating plane along the shank reads as filled.
  CHECK(ui::ScrewThrough(lines, {0.0, 490.0, 0.0}, {0.0, -1.0, 0.0}) ==
        &lines[0]);
}

TEST_CASE("A flat lofted shell accepts a pattern mate and fit_fastener",
          "[parts][pattern][assembly]") {
  ui::AppState state = MakeState();
  const uint64_t tabPart = state.parts[0].id;
  Document& tabDoc = *state.document;
  // Bracket sitting flush at y <= 0 behind the lofted shell (y = 0..2).
  const glm::dvec3 nrm(0.0, 1.0, 0.0);
  const glm::dvec3 origin(0.0, 0.0, 20.0);
  tabDoc.AddFeature(
      std::make_unique<BoxFeature>("Tab", glm::vec3(-20, -15, 8), 40, 15, 24));
  auto frTab = std::make_unique<FrameFeature>("Tab joint");
  frTab->origin[0] = origin.x;
  frTab->origin[1] = origin.y;
  frTab->origin[2] = origin.z;
  frTab->zAxis = nrm;
  frTab->xAxis = {1.0, 0.0, 0.0};
  tabDoc.AddFeature(std::move(frTab));
  const uint64_t frTabId = LastId(tabDoc);
  auto hpTab = std::make_unique<HolePatternFeature>("Tab holes");
  hpTab->frameId = frTabId;
  hpTab->points = {{-8.0, 0.0}, {8.0, 0.0}};
  hpTab->pointExprs.assign(2, Vec2Exprs{});
  hpTab->thread = "M5";
  tabDoc.AddFeature(std::move(hpTab));
  const uint64_t tabPat = LastId(tabDoc);
  auto hoTab =
      std::make_unique<HoleFeature>("Holes", 0, HoleKind::Simple, 1, 1);
  hoTab->patternId = tabPat;
  hoTab->fitKind = "tapped";
  hoTab->depth = 10.0;
  tabDoc.AddFeature(std::move(hoTab));
  REQUIRE(tabDoc.Regenerate());

  // Tapered lofted shell (flat B-spline side walls at y=0 and y=2).
  const size_t loftSlot = ui::AddPart(state, "LoftShell");
  const uint64_t loftPart = state.parts[loftSlot].id;
  Document& loftDoc = *state.document;
  auto wallSketch = [&](const char* nm, double z, double halfX) {
    SketchPlane pl(glm::vec3(0.0, 0.0, z), glm::vec3(0.0, 0.0, 1.0),
                   glm::vec3(1.0, 0.0, 0.0));
    auto sk = std::make_unique<SketchFeature>(nm, pl);
    const std::array<glm::vec2, 4> pts{
        {{-halfX, 0.0}, {halfX, 0.0}, {halfX, 2.0}, {-halfX, 2.0}}};
    for (size_t i = 0; i < 4; i++)
      sk->AddEntity(sketch::Line{pts[i], pts[(i + 1) % 4]});
    loftDoc.AddFeature(std::move(sk));
    return LastId(loftDoc);
  };
  const uint64_t s0 = wallSketch("S0", 0.0, 30.0);
  const uint64_t s1 = wallSketch("S1", 40.0, 20.0);
  loftDoc.AddFeature(
      std::make_unique<LoftFeature>("Shell", std::vector<uint64_t>{s0, s1}));
  auto frLoft = std::make_unique<FrameFeature>("Loft joint");
  frLoft->origin[0] = origin.x;
  frLoft->origin[1] = origin.y;
  frLoft->origin[2] = origin.z;
  frLoft->zAxis = nrm;
  frLoft->xAxis = {1.0, 0.0, 0.0};
  REQUIRE(state.commands->Execute(
      std::make_unique<AddFeatureCommand>(std::move(frLoft)), loftDoc));
  const uint64_t frLoftId = LastId(loftDoc);
  auto hpLoft = std::make_unique<HolePatternFeature>("Loft holes");
  hpLoft->frameId = frLoftId;
  hpLoft->facing = HolePatternFeature::Facing::Same;
  REQUIRE(ui::PointPatternAt(state, *hpLoft, tabPart, tabPat).empty());
  REQUIRE(state.commands->Execute(
      std::make_unique<AddFeatureCommand>(std::move(hpLoft)), loftDoc));
  const uint64_t loftPat = LastId(loftDoc);
  auto hoLoft =
      std::make_unique<HoleFeature>("Holes", 0, HoleKind::Simple, 1, 1);
  hoLoft->patternId = loftPat;
  hoLoft->fitKind = "normal";
  hoLoft->depth = 3.0;
  REQUIRE(state.commands->Execute(
      std::make_unique<AddFeatureCommand>(std::move(hoLoft)), loftDoc));

  std::string why;
  const auto rim = ui::RimOfPatternHole(
      loftDoc, PatternOf(state, loftPart, loftPat), 0, &why);
  INFO(why);
  REQUIRE(rim);
  const auto circle = Measure::RimCircleOf(loftDoc.GetBodies(), *rim);
  REQUIRE(circle);
  CHECK_THAT(circle->coveredDeg, WithinAbs(360.0, 1e-3));

  const size_t asmSlot = ui::AddAssembly(state, "Asm");
  ui::SetActivePart(state, asmSlot);
  AssemblyDocument& asmDoc = *state.assembly;
  Occurrence ot, ol;
  ot.name = "Tab";
  ot.partId = tabPart;
  ot.fixed = true;
  ol.name = "LoftShell";
  ol.partId = loftPart;
  ol.position = {10.0, 20.0, 30.0};
  const uint64_t tabOcc = asmDoc.AddOccurrence(ot);
  const uint64_t loftOcc = asmDoc.AddOccurrence(ol);
  const std::vector<ui::PatternPair> pairs = {
      {On(tabOcc, tabPat), On(loftOcc, loftPat)}};
  const ui::PatternMatePlan plan = ui::PlanPatternMates(state, pairs, false);
  INFO(plan.why);
  REQUIRE(plan.ok);
  const auto ids = ui::AddPatternMates(state, pairs, plan, "", 0, "", false);
  REQUIRE(ids.size() == 1);

  ui::FastenerRequest req;
  req.standard = "iso7380";
  const ui::PatternFastenerFit fit =
      ui::FitFastenersToPattern(state, {loftOcc, {}, loftPat}, req);
  INFO(fit.why);
  REQUIRE(fit.ok);
  CHECK(fit.fits.size() == 2);
  const ui::FastenerReport rep = ui::CheckFasteners(state);
  CHECK(rep.examined == 2);
  for (const ui::FastenerCheck& c : rep.findings)
    FAIL_CHECK(c.kind << ": " << c.why);
}

TEST_CASE("A nutted joint a pattern mate locates ends at the far face of the "
          "mated part, though its axis carries on into another",
          "[parts][pattern][assembly]") {
  ui::AppState state = MakeState();
  const Rig r = MakeRig(state);
  // A solid plate 14 mm under the tab, square across every hole's axis and
  // in no pattern: the axis carries on into it, so read off the axis alone
  // the joint was a blind hole in it and the nut was refused.
  size_t rig = 0;
  for (size_t i = 0; i < state.parts.size(); i++)
    if (state.parts[i].name == "Rig")
      rig = i;
  const size_t plateSlot = ui::AddPart(state, "Plate"); // and active
  state.document->AddFeature(std::make_unique<BoxFeature>(
      "Plate", glm::vec3(-40, -30, -30), 80, 60, 10));
  REQUIRE(state.document->Regenerate());
  ui::SetActivePart(state, rig);
  AssemblyDocument& a = *state.assembly;
  const Occurrence* ot = a.FindById(r.tab);
  Occurrence op;
  op.name = "Plate";
  op.partId = state.parts[plateSlot].id;
  op.fixed = true;
  op.position = ot->position;
  op.orientation = ot->orientation;
  a.AddOccurrence(op);
  REQUIRE(ui::SolveActiveAssembly(state) == 0);

  const ui::PatternPick pick{r.panel, {}, r.panelPattern};
  ui::FastenerRequest request;
  request.nut = "iso4032";
  const ui::PatternFastenerFit placed =
      ui::FitFastenersToPattern(state, pick, request);
  INFO(placed.why);
  REQUIRE(placed.ok);
  REQUIRE(placed.fits.size() == 3);
  // Each joint is the one the same rig without the plate gives: the panel
  // and the tab clamped, the nut on the tab's far face.
  ui::AppState bare = MakeState();
  const Rig rb = MakeRig(bare);
  request.dryRun = true;
  const ui::PatternFastenerFit alone = ui::FitFastenersToPattern(
      bare, ui::PatternPick{rb.panel, {}, rb.panelPattern}, request);
  REQUIRE(alone.ok);
  REQUIRE(alone.fits.size() == 3);
  for (size_t k = 0; k < placed.fits.size(); k++) {
    const ui::FastenerFit& f = placed.fits[k];
    CHECK_FALSE(f.blind);
    CHECK_THAT(f.grip, WithinAbs(alone.fits[k].grip, 1e-6));
    CHECK(f.length == alone.fits[k].length);
    CHECK(f.placed.size() == 2); // the screw and its nut
  }
  const ui::FastenerReport rep = ui::CheckFasteners(state);
  CHECK(rep.examined == 3);
  for (const ui::FastenerCheck& c : rep.findings)
    FAIL_CHECK(c.kind << ": " << c.why);
}

TEST_CASE("check_fasteners finds a nut inside a sub-assembly by its part, "
          "not by the occurrence the sub-assembly shares",
          "[parts][pattern][assembly]") {
  ui::AppState state = MakeState();
  const Rig r = MakeRig(state);
  ui::FastenerRequest request;
  request.nut = "iso4032";
  const ui::PatternFastenerFit placed = ui::FitFastenersToPattern(
      state, ui::PatternPick{r.panel, {}, r.panelPattern}, request);
  INFO(placed.why);
  REQUIRE(placed.ok);
  CHECK(ui::CheckFasteners(state).findings.empty());

  // The rig placed as one occurrence of a top assembly: the screws, nuts,
  // panel and tab all share its id. Keyed by that alone, the screws or panel
  // mask the nut, so with a plate behind the rig on the screws' axes the
  // check runs past the nut into the plate instead of stopping at the nut.
  size_t rig = 0;
  for (size_t i = 0; i < state.parts.size(); i++)
    if (state.parts[i].name == "Rig")
      rig = i;
  const uint64_t rigId = state.parts[rig].id;
  const Occurrence* ot = state.assembly->FindById(r.tab);
  REQUIRE(ot != nullptr);
  const glm::dvec3 tabPos = ot->position;
  const glm::dquat tabOri = ot->orientation;
  const size_t plateSlot = ui::AddPart(state, "Plate");
  state.document->AddFeature(std::make_unique<BoxFeature>(
      "Plate", glm::vec3(-40, -30, -30), 80, 60, 10));
  REQUIRE(state.document->Regenerate());
  const uint64_t plateId = state.parts[plateSlot].id;

  ui::AddAssembly(state, "Top");
  Occurrence o;
  o.name = "Rig";
  o.partId = rigId;
  o.refKind = OccurrenceRef::Assembly;
  o.fixed = true;
  o.position = {0, 0, 50};
  state.assembly->AddOccurrence(o);
  Occurrence op;
  op.name = "Plate";
  op.partId = plateId;
  op.fixed = true;
  op.position = tabPos + o.position;
  op.orientation = tabOri;
  state.assembly->AddOccurrence(op);
  REQUIRE(ui::SolveActiveAssembly(state) == 0);
  const ui::FastenerReport rep = ui::CheckFasteners(state);
  CHECK(rep.examined == 3);
  for (const ui::FastenerCheck& c : rep.findings)
    FAIL_CHECK(c.kind << ": " << c.why);
}

TEST_CASE("fit_fastener {pattern} refuses before it places anything",
          "[parts][pattern][assembly]") {
  ui::AppState state = MakeState();

  SECTION("a part not drilled") {
    const Rig r = MakeRig(state, true, /*drillTab=*/false);
    const ui::PatternFastenerFit f = ui::FitFastenersToPattern(
        state, {r.tab, {}, r.tabPattern}, ui::FastenerRequest{});
    CHECK_FALSE(f.ok);
    CHECK_THAT(f.why, ContainsSubstring("'Tab/Tab holes' has no Hole: the "
                                        "part is not drilled"));
    CHECK(Occurrences(state) == 2);
  }
  SECTION("one hole that already has a fastener") {
    const Rig r = MakeRig(state);
    const HolePatternFeature& copy =
        PatternOf(state, state.parts[1].id, r.panelPattern);
    const auto rim = ui::RimOfPatternHole(
        *ui::PartDocById(state, state.parts[1].id), copy, 2, nullptr);
    REQUIRE(rim);
    REQUIRE(ui::FitFastenerToHole(state, ui::RimPick{r.panel, *rim}, {}).ok);
    const size_t before = Occurrences(state);
    const ui::PatternFastenerFit f = ui::FitFastenersToPattern(
        state, {r.panel, {}, r.panelPattern}, ui::FastenerRequest{});
    CHECK_FALSE(f.ok);
    CHECK_THAT(f.why, ContainsSubstring("hole 2 of 'Panel/Panel holes' "
                                        "already has a fastener"));
    CHECK(Occurrences(state) == before);
  }
  SECTION("a refusal in a hole's derivation, named by its hole") {
    const Rig r = MakeRig(state);
    ui::FastenerRequest bad;
    bad.washerUnderHead = true;
    bad.washer = "iso4032"; // a nut
    const ui::PatternFastenerFit f =
        ui::FitFastenersToPattern(state, {r.panel, {}, r.panelPattern}, bad);
    CHECK_FALSE(f.ok);
    CHECK_THAT(f.why, ContainsSubstring("hole 0 of 'Panel/Panel holes': "));
    CHECK_THAT(f.why, ContainsSubstring("not a washer"));
    CHECK(Occurrences(state) == 2);
  }
  SECTION("a size that is not the pattern's thread, and a far end") {
    const Rig r = MakeRig(state);
    ui::FastenerRequest m6;
    m6.size = "M6";
    const ui::PatternFastenerFit f =
        ui::FitFastenersToPattern(state, {r.panel, {}, r.panelPattern}, m6);
    CHECK_FALSE(f.ok);
    CHECK_THAT(f.why, ContainsSubstring("a joint for M5, not M6"));
    ui::FastenerRequest far;
    far.farEnd.element = ElementRef{1, "x"};
    CHECK_THAT(
        ui::FitFastenersToPattern(state, {r.panel, {}, r.panelPattern}, far)
            .why,
        ContainsSubstring("far end"));
    CHECK(Occurrences(state) == 2);
  }
  SECTION("a feature that is no pattern") {
    const Rig r = MakeRig(state);
    const ui::PatternFastenerFit f = ui::FitFastenersToPattern(
        state, {r.panel, {}, 99999}, ui::FastenerRequest{});
    CHECK_FALSE(f.ok);
    CHECK_THAT(f.why, ContainsSubstring("its patterns: Panel holes"));
  }
}

TEST_CASE("Without a pattern mate the joint is bolted as before, and a "
          "pattern mate added later finds those mates redundant",
          "[parts][pattern][assembly][solver]") {
  ui::AppState state = MakeState();
  const Rig r = MakeRig(state, /*patternMate=*/false);
  const ui::PatternFastenerFit placed = ui::FitFastenersToPattern(
      state, {r.panel, {}, r.panelPattern}, ui::FastenerRequest{});
  INFO(placed.why);
  REQUIRE(placed.ok);
  CHECK(placed.locatedBy == 0);
  std::vector<uint64_t> bolted;
  for (const ui::FastenerFit& f : placed.fits) {
    REQUIRE(f.mates.size() == 1);
    const Mate* m = state.assembly->FindMateById(f.mates[0]);
    REQUIRE(m != nullptr);
    CHECK(m->bolted);
    bolted.push_back(m->id);
  }
  // Renamed, a fastener mate is still one.
  state.assembly->FindMateById(bolted[0])->name = "Panel screw";

  state.assembly->FindById(r.panel)->fixed = false;
  const std::vector<ui::PatternPair> pairs = {
      {On(r.tab, r.tabPattern), On(r.panel, r.panelPattern)}};
  const ui::PatternMatePlan plan = ui::PlanPatternMates(state, pairs, false);
  INFO(plan.why);
  REQUIRE(plan.ok); // consistent: they stay
  CHECK(plan.conflicting.empty());
  const auto ids = ui::AddPatternMates(state, pairs, plan, "", 0, "", false);
  REQUIRE(ids.size() == 1);
  const assembly::SolveReport rep = ui::SolveActiveAssemblyReport(state);
  CHECK(rep.erroredMates == 0);
  // The pattern mate places the panel, and the Bolted mates it now covers
  // are redundant, whichever is judged the extra one.
  const auto redundant = [&](uint64_t id) {
    return std::count(rep.redundantMates.begin(), rep.redundantMates.end(),
                      id) == 1;
  };
  int extra = 0;
  for (uint64_t id : bolted)
    extra += redundant(id) ? 1 : 0;
  extra += redundant(ids[0]) ? 1 : 0;
  CHECK(extra == 3);
}

TEST_CASE("The rim path gives a pattern-located interface no Bolted mate",
          "[parts][pattern][assembly]") {
  ui::AppState state = MakeState();
  const Rig r = MakeRig(state);
  const HolePatternFeature& tabPattern =
      PatternOf(state, state.parts[0].id, r.tabPattern);
  // From the tab's side this time: the head under the tab.
  const auto rim = ui::RimOfPatternHole(
      *ui::PartDocById(state, state.parts[0].id), tabPattern, 1, nullptr);
  REQUIRE(rim);
  const ui::FastenerFit f =
      ui::FitFastenerToHole(state, ui::RimPick{r.tab, *rim}, {});
  INFO(f.why);
  REQUIRE(f.ok);
  CHECK_THAT(f.grip, WithinAbs(8.0, 1e-6));
  CHECK(f.mates.empty());
  CHECK(f.locatedBy == r.mate);
  CHECK(state.assembly->MateCount() == 1);
  // A Fill the pattern offer for that rim names the tab's pattern.
  const auto offer = ui::PatternOfRim(state, ui::RimPick{r.tab, *rim});
  REQUIRE(offer);
  CHECK(offer->featureId == r.tabPattern);
  CHECK(offer->occurrence == r.tab);
}

TEST_CASE("check_fasteners finds a screw through a plate with no hole, and "
          "through a hole off its axis",
          "[parts][pattern][assembly]") {
  ui::AppState state = MakeState();
  const Rig r = MakeRig(state);
  // A screw fitted from the panel's hole 0, its joint judged first.
  const HolePatternFeature& copy =
      PatternOf(state, state.parts[1].id, r.panelPattern);
  const auto rim = ui::RimOfPatternHole(
      *ui::PartDocById(state, state.parts[1].id), copy, 0, nullptr);
  REQUIRE(rim);
  const ui::FastenerFit f =
      ui::FitFastenerToHole(state, ui::RimPick{r.panel, *rim}, {});
  REQUIRE(f.ok);
  REQUIRE(ui::CheckFasteners(state).findings.empty());
  const Occurrence* screw = state.assembly->FindById(f.occurrence);
  REQUIRE(screw != nullptr);
  const glm::dvec3 at = screw->position;
  const glm::dquat turn = screw->orientation;
  const glm::dvec3 x = turn * glm::dvec3(1, 0, 0);
  REQUIRE(ui::UndoAssembly(state));

  const auto findingOf = [&](const ui::FastenerReport& rep) {
    REQUIRE(rep.findings.size() == 1);
    return rep.findings.front();
  };

  SECTION("a hole 1 mm off") {
    std::string error;
    const uint64_t id = ui::AddFastener(state, "iso4762", "M5", 8.0, "",
                                        at + x * 1.0, turn, &error);
    REQUIRE(id != 0);
    const ui::FastenerCheck c = findingOf(ui::CheckFasteners(state));
    INFO(c.why);
    CHECK(c.kind == "misaligned");
    REQUIRE(c.distanceMm);
    CHECK_THAT(*c.distanceMm, WithinAbs(1.0, 1e-6));
    CHECK((c.layer == "Panel" || c.layer == "Tab"));
    CHECK_THAT(c.why, ContainsSubstring("1.00 mm off"));
  }
  SECTION("no hole at all") {
    // 15 mm along the joint, clear of every hole of the pattern.
    std::string error;
    const uint64_t id = ui::AddFastener(state, "iso4762", "M5", 8.0, "",
                                        at + x * 12.0, turn, &error);
    REQUIRE(id != 0);
    const ui::FastenerReport rep = ui::CheckFasteners(state);
    const ui::FastenerCheck c = findingOf(rep);
    INFO(c.why);
    CHECK(c.kind == "no_hole");
    CHECK(c.layer == "Panel");
    REQUIRE(c.overlapMm);
    CHECK_THAT(*c.overlapMm, WithinAbs(2.0, 1e-6));
  }
}

TEST_CASE("check_fasteners judges its screws side by side and answers as one "
          "thread does",
          "[parts][pattern][assembly]") {
  ui::AppState state = MakeState();
  const Rig r = MakeRig(state);
  const ui::PatternPick pick{r.panel, {}, r.panelPattern};
  ui::FastenerRequest request;
  request.nut = "iso4032";
  const ui::PatternFastenerFit placed =
      ui::FitFastenersToPattern(state, pick, request);
  INFO(placed.why);
  REQUIRE(placed.ok);
  REQUIRE(placed.fits.size() == 3);
  // Two screws that are wrong, after the three that are right: one through
  // the panel where it has no hole, one 1 mm off its hole.
  const Occurrence* first =
      state.assembly->FindById(placed.fits.front().occurrence);
  REQUIRE(first != nullptr);
  const glm::dvec3 at = first->position;
  const glm::dquat turn = first->orientation;
  const glm::dvec3 x = turn * glm::dvec3(1, 0, 0);
  std::string error;
  REQUIRE(ui::AddFastener(state, "iso4762", "M5", 8.0, "", at + x * 12.0, turn,
                          &error) != 0);
  REQUIRE(ui::AddFastener(state, "iso4762", "M5", 8.0, "", at + x * 1.0, turn,
                          &error) != 0);

  // Pins parallel::Workers() for one run, restoring what was there.
  struct Threads {
    explicit Threads(const char* n) {
      if (const char* was = std::getenv("LOBOLE_SWEEP_THREADS"))
        m_was = was;
      setenv("LOBOLE_SWEEP_THREADS", n, 1);
    }
    ~Threads() {
      if (m_was.empty())
        unsetenv("LOBOLE_SWEEP_THREADS");
      else
        setenv("LOBOLE_SWEEP_THREADS", m_was.c_str(), 1);
    }
    std::string m_was;
  };
  const auto run = [&](const char* n) {
    Threads pin(n);
    return ui::CheckFasteners(state);
  };
  const ui::FastenerReport serial = run("1");
  REQUIRE(serial.examined == 5);
  // (and the fitted screw in hole 0, which the one 1 mm off now crowds)
  const auto has = [&](const char* kind) {
    return std::any_of(
        serial.findings.begin(), serial.findings.end(),
        [&](const ui::FastenerCheck& c) { return c.kind == kind; });
  };
  REQUIRE(serial.findings.size() >= 2);
  CHECK(has("no_hole"));
  CHECK(has("misaligned"));
  for (const char* n : {"2", "4"}) {
    const ui::FastenerReport side = run(n);
    INFO(n << " threads");
    CHECK(side.examined == serial.examined);
    CHECK(side.skipped == serial.skipped);
    REQUIRE(side.findings.size() == serial.findings.size());
    for (size_t k = 0; k < serial.findings.size(); k++) {
      CHECK(side.findings[k].occurrence == serial.findings[k].occurrence);
      CHECK(side.findings[k].kind == serial.findings[k].kind);
      CHECK(side.findings[k].why == serial.findings[k].why);
      CHECK(side.findings[k].layer == serial.findings[k].layer);
      CHECK(side.findings[k].overlapMm == serial.findings[k].overlapMm);
      CHECK(side.findings[k].distanceMm == serial.findings[k].distanceMm);
    }
  }
}

TEST_CASE("check_fasteners {stacks} answers what each screw stands in: its "
          "class, the parts it joins in order, its nut and the thread past it",
          "[parts][pattern][assembly]") {
  ui::AppState state = MakeState();
  const Rig r = MakeRig(state);
  ui::FastenerRequest request;
  request.nut = "iso7040";
  request.washerUnderNut = true;
  request.propertyClass = "8.8";
  const ui::PatternFastenerFit placed = ui::FitFastenersToPattern(
      state, ui::PatternPick{r.panel, {}, r.panelPattern}, request);
  INFO(placed.why);
  REQUIRE(placed.ok);
  REQUIRE(placed.fits.size() == 3);

  // Asked for nothing, it answers nothing more.
  CHECK(ui::CheckFasteners(state).stacks.empty());
  const ui::FastenerReport rep = ui::CheckFasteners(state, nullptr, true);
  REQUIRE(rep.examined == 3);
  REQUIRE(rep.stacks.size() == 3);
  for (size_t k = 0; k < rep.stacks.size(); k++) {
    const ui::FastenerStack& st = rep.stacks[k];
    INFO(st.path);
    CHECK(st.standard == "iso4762");
    CHECK(st.propertyClass == "8.8");
    CHECK(st.material == "steel");
    CHECK(st.part.find("- 8.8") != std::string::npos);
    REQUIRE(st.pitchMm.has_value());
    CHECK(*st.pitchMm > 0.0);
    // The panel under the head, then the tab, then the washer and the nut.
    std::vector<std::string> order;
    for (const ui::FastenerStackLayer& l : st.layers)
      order.push_back(l.hardware.empty() ? l.part : l.hardware.substr(0, 8));
    const std::vector<std::string> want = {"Panel", "Tab", "ISO 7089",
                                           "ISO 7040"};
    CHECK(order == want);
    CHECK(st.nut.rfind("ISO 7040", 0) == 0);
    REQUIRE(st.pastNutMm.has_value());
    // The fit stands it past its lock nut by the two pitches the nut's
    // locking element holds on, no further than one stocked step.
    CHECK(*st.pastNutMm >= 2.0 * *st.pitchMm - 1e-6);
    CHECK(*st.pastNutMm < st.lengthMm);
    CHECK_THAT(*st.pastNutMm,
               WithinAbs(st.lengthMm - st.layers.back().exitMm, 1e-6));
    // Its box holds the head's face and the nut.
    for (int c = 0; c < 3; c++) {
      CHECK(st.boxMin[c] <= st.origin[c] + 1e-6);
      CHECK(st.boxMax[c] >= st.origin[c] - 1e-6);
      const double nutEnd = st.origin[c] + st.axis[c] * st.layers.back().exitMm;
      CHECK(st.boxMin[c] <= nutEnd + 1e-6);
      CHECK(st.boxMax[c] >= nutEnd - 1e-6);
    }
  }

  // The same screws made 3 mm shorter stand 3 mm less past their nuts: the
  // number is the parts as they stand, not the length the fit chose.
  const double before = *rep.stacks[0].pastNutMm;
  const Occurrence* screwOcc =
      state.assembly->FindById(rep.stacks[0].occurrence);
  REQUIRE(screwOcc != nullptr);
  Document* screwDoc = ui::PartDocById(state, screwOcc->partId);
  REQUIRE(screwDoc != nullptr);
  auto* screw = const_cast<FastenerFeature*>(SoleFastenerOf(screwDoc));
  REQUIRE(screw != nullptr);
  screw->length = static_cast<double>(screw->length) - 3.0;
  REQUIRE(screwDoc->Regenerate());
  const ui::FastenerReport shorter = ui::CheckFasteners(state, nullptr, true);
  REQUIRE(shorter.stacks.size() == 3);
  REQUIRE(shorter.stacks[0].pastNutMm.has_value());
  CHECK_THAT(*shorter.stacks[0].pastNutMm, WithinAbs(before - 3.0, 1e-6));

  // Through its lock nut but by one pitch only: long enough for the stack,
  // too short for the nut, and said so.
  const double pitch = *rep.stacks[0].pitchMm;
  screw->length = rep.stacks[0].lengthMm - before + pitch;
  REQUIRE(screwDoc->Regenerate());
  const ui::FastenerReport onePitch = ui::CheckFasteners(state);
  const auto lockShort =
      std::find_if(onePitch.findings.begin(), onePitch.findings.end(),
                   [&](const ui::FastenerCheck& c) {
                     return c.occurrence == rep.stacks[0].occurrence;
                   });
  REQUIRE(lockShort != onePitch.findings.end());
  CHECK(lockShort->kind == "too_short");
  CHECK(lockShort->why.find("lock nut") != std::string::npos);
  // ...and at two pitches it is right again.
  screw->length = rep.stacks[0].lengthMm - before + 2.0 * pitch;
  REQUIRE(screwDoc->Regenerate());
  const ui::FastenerReport twoPitch = ui::CheckFasteners(state);
  CHECK(std::none_of(twoPitch.findings.begin(), twoPitch.findings.end(),
                     [&](const ui::FastenerCheck& c) {
                       return c.occurrence == rep.stacks[0].occurrence;
                     }));
}

TEST_CASE("A fastener mate is marked, saved, and read from an older file's "
          "name once",
          "[parts][assembly][golden]") {
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "v274-bolted-mate.json";
  auto doc = testio::LoadAssembly(golden.string());
  REQUIRE(doc != nullptr);
  REQUIRE(doc->MateCount() == 2);
  // The mark stands, whatever the mate is called...
  CHECK(doc->GetMates()[0].bolted);
  CHECK(doc->GetMates()[0].name == "Clamp screw 1");
  // ... and in a file that has the mark, a name is only a name.
  CHECK_FALSE(doc->GetMates()[1].bolted);
  CHECK(DocumentIO::MateToJson(doc->GetMates()[0]).at("bolted") == true);
  CHECK_FALSE(DocumentIO::MateToJson(doc->GetMates()[1]).contains("bolted"));

  // The same file one version older: its "Bolted" mate is read as marked.
  std::ostringstream text;
  text << std::ifstream(golden).rdbuf();
  nlohmann::json older = nlohmann::json::parse(text.str());
  older["version"] = 274 - 1;
  older["mates"][0].erase("bolted");
  const fs::path tmp = fs::temp_directory_path() / "lobole-bolted-older.json";
  {
    std::ofstream out(tmp);
    out << older.dump(2);
  }
  auto old = testio::LoadAssembly(tmp.string());
  fs::remove(tmp);
  REQUIRE(old != nullptr);
  CHECK_FALSE(old->GetMates()[0].bolted); // "Clamp screw 1" was never one
  CHECK(old->GetMates()[1].bolted);       // "Bolted" was fit_fastener's

  // A joint or a pattern mate marked as a fastener mate is refused.
  nlohmann::json joint = DocumentIO::MateToJson(doc->GetMates()[0]);
  joint["mate_type"] = "revolute";
  CHECK_THROWS_WITH(DocumentIO::MateFromJson(joint),
                    ContainsSubstring("not fastened"));
  nlohmann::json notBool = DocumentIO::MateToJson(doc->GetMates()[0]);
  notBool["bolted"] = "yes";
  CHECK_THROWS_WITH(DocumentIO::MateFromJson(notBool),
                    ContainsSubstring("true or false"));
}

TEST_CASE("A mirrored pattern joint resolves farEnd, PatternOfRim, and "
          "unmirrored rims",
          "[parts][pattern][assembly]") {
  ui::AppState state = MakeState();
  const uint64_t tabId = state.parts[0].id;
  const uint64_t tabPattern = TabWithPattern(*state.document, true);
  const size_t panelSlot = ui::AddPart(state, "Panel");
  const uint64_t panelId = state.parts[panelSlot].id;
  const uint64_t panelPattern = PanelWithCopy(state, tabId, tabPattern);

  const size_t plateSlot = ui::AddPart(state, "Plate");
  state.document->AddFeature(std::make_unique<BoxFeature>(
      "Plate", glm::vec3(-40, -30, -30), 80, 60, 10));
  REQUIRE(state.document->Regenerate());
  const uint64_t plateId = state.parts[plateSlot].id;

  ui::SetActivePart(state, ui::AddAssembly(state, "Top"));
  AssemblyDocument& top = *state.assembly;
  Occurrence ot;
  ot.name = "Tab";
  ot.partId = tabId;
  ot.fixed = true;
  ot.mirror = true;
  ot.position = {10, -40, 300};
  ot.orientation = glm::angleAxis(0.7, glm::normalize(glm::dvec3(1, 2, 3)));
  const uint64_t tabOcc = top.AddOccurrence(ot);

  Occurrence op;
  op.name = "Panel";
  op.partId = panelId;
  op.mirror = true;
  op.position = {500, 0, 0};
  const uint64_t panelOcc = top.AddOccurrence(op);

  Occurrence oplate;
  oplate.name = "Plate";
  oplate.partId = plateId;
  oplate.fixed = true;
  oplate.mirror = true;
  oplate.position = ot.position;
  oplate.orientation = ot.orientation;
  top.AddOccurrence(oplate);

  const std::vector<ui::PatternPair> pairs = {
      {On(tabOcc, tabPattern), On(panelOcc, panelPattern)}};
  const ui::PatternMatePlan plan = ui::PlanPatternMates(state, pairs, false);
  INFO(plan.why);
  REQUIRE(plan.ok);
  REQUIRE(ui::AddPatternMates(state, pairs, plan, "", 0, "", false).size() ==
          1);

  const HolePatternFeature& panelCopy = PatternOf(state, panelId, panelPattern);
  std::string why;
  const std::optional<ElementRef> rim = ui::RimOfPatternHole(
      *ui::PartDocById(state, panelId), panelCopy, 0, &why);
  INFO(why);
  REQUIRE(rim);
  const std::optional<ui::PatternPick> picked =
      ui::PatternOfRim(state, ui::RimPick{panelOcc, *rim, {}});
  REQUIRE(picked);
  CHECK(picked->occurrence == panelOcc);
  CHECK(picked->innerPath.empty());
  CHECK(picked->featureId == panelPattern);

  ui::FastenerRequest req;
  req.nut = "iso4032";
  const ui::PatternFastenerFit placed = ui::FitFastenersToPattern(
      state, ui::PatternPick{panelOcc, {}, panelPattern}, req);
  INFO(placed.why);
  REQUIRE(placed.ok);
  CHECK(placed.fits.size() == 3);

  const ui::FastenerReport rep = ui::CheckFasteners(state);
  CHECK(rep.examined == 3);
  for (const ui::FastenerCheck& c : rep.findings)
    FAIL_CHECK(c.kind << ": " << c.why);
}
