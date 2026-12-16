// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Pushing an assembly cut into its parts
// (docs/assemblies/README.md#pushing-a-cut-into-the-parts): each target part
// gets the cut as its own features, and every pushed placement is then the
// solid the assembly cut made of it -- its volume and centroid, read off the
// flattened assembly before and after, as mass_properties reads them.

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "core/AssemblySolve.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/MassProps.h"
#include "core/Occurrence.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/HoleFeature.h"
#include "core/features/SketchFeature.h"
#include "core/parts/FastenerTable.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/AssemblyCutActions.h"
#include "ui/DocumentSlots.h"

#include <cmath>
#include <map>
#include <numbers>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

double HoleVolume(double d, double depth) {
  return std::numbers::pi * 0.25 * d * d * depth;
}

// A placement as the flattened assembly holds it: its volume and its world
// volume centroid.
struct Placed {
  double volume = 0.0;
  glm::dvec3 centroid{0.0};
};

// A 40 x 40 x 10 Base fixed at the origin and a 40 x 40 x 5 Lid on it, two
// parts.
struct Two {
  ui::AppState state;
  uint64_t basePart = 0, lidPart = 0, base = 0, lid = 0;
  explicit Two(bool mirrorBase = false) {
    state.document = std::make_unique<Document>();
    state.commands = std::make_unique<CommandStack>();
    ui::EnsureParts(state, "Base");
    basePart = state.parts[0].id;
    state.document->AddFeature(
        std::make_unique<BoxFeature>("Block", glm::vec3(0), 40, 40, 10));
    REQUIRE(state.document->Regenerate());
    lidPart = state.parts[ui::AddPart(state, "Lid")].id;
    state.document->AddFeature(
        std::make_unique<BoxFeature>("Block", glm::vec3(0), 40, 40, 5));
    REQUIRE(state.document->Regenerate());
    ui::AddAssembly(state, "Box");
    Occurrence o;
    o.partId = basePart;
    o.name = "Base";
    o.fixed = true;
    // Mirrored, the base's bodies are its part's reflected about the part's
    // XZ plane (y -> -y): placed 40 up in y, it is where it was.
    o.mirror = mirrorBase;
    if (mirrorBase)
      o.position = glm::dvec3(0, 40, 0);
    base = state.assembly->AddOccurrence(o);
    o = {};
    o.partId = lidPart;
    o.name = "Lid";
    o.position = glm::dvec3(0, 0, 10);
    lid = state.assembly->AddOccurrence(o);
  }
  std::map<uint64_t, Placed> Placements() {
    std::map<uint64_t, Placed> out;
    for (const assembly::FlatInstance& inst :
         ui::FlattenActiveAssembly(state)) {
      if (inst.part == nullptr)
        continue;
      const auto m = Measure::MassOfBodies(inst.part->GetBodies());
      REQUIRE(m.has_value());
      out[inst.rootOccurrenceId] = {
          m->volume, glm::dvec3(inst.world * glm::dvec4(m->centerOfMass, 1.0))};
    }
    return out;
  }
  size_t Features(uint64_t part) {
    return ui::PartDocById(state, part)->FeatureCount();
  }
  const Feature* Last(uint64_t part, size_t back = 0) {
    const Document* d = ui::PartDocById(state, part);
    return d->GetFeature(d->FeatureCount() - 1 - back);
  }
  // A cut drawn on the lid's top (z = 15), its plane's origin at (x, y).
  AssemblyCut OnTop(AssemblyCutKind kind, double x, double y) {
    AssemblyCut cut;
    cut.kind = kind;
    cut.plane.origin = glm::dvec3(x, y, 15.0);
    cut.plane.normal = glm::dvec3(0, 0, 1);
    cut.plane.xDir = glm::dvec3(1, 0, 0);
    if (kind == AssemblyCutKind::Hole)
      cut.points = {glm::dvec2(0.0)};
    return cut;
  }
  // Remakes `part`'s block to run from z0 up `thickness` in its frame, as a
  // designer would after the push, and regenerates it: what the part's own
  // features make of it now.
  void Grow(uint64_t part, double z0, double thickness) {
    Document* d = ui::PartDocById(state, part);
    auto* box = dynamic_cast<BoxFeature*>(d->GetFeature(0));
    REQUIRE(box != nullptr);
    box->position.z = z0;
    box->depth = thickness;
    REQUIRE(d->Regenerate());
    for (size_t i = 0; i < d->FeatureCount(); i++) {
      INFO(d->GetFeature(i)->GetName());
      CHECK(d->GetFeature(i)->GetError().empty());
      CHECK(d->GetFeature(i)->GetWarning().empty());
    }
  }
  uint64_t Add(AssemblyCut cut) {
    std::string why;
    const uint64_t id = ui::AddAssemblyCut(state, std::move(cut), &why);
    INFO(why);
    REQUIRE(id != 0);
    return id;
  }
};

// Every placement in `before` is in `after` with the same volume and
// centroid.
void Same(const std::map<uint64_t, Placed>& before,
          const std::map<uint64_t, Placed>& after) {
  REQUIRE(before.size() == after.size());
  for (const auto& [occ, p] : before) {
    INFO("occurrence " << occ);
    REQUIRE(after.count(occ) == 1);
    CHECK_THAT(after.at(occ).volume, WithinRel(p.volume, 1e-6));
    CHECK(glm::length(after.at(occ).centroid - p.centroid) < 1e-6);
  }
}

} // namespace

TEST_CASE("Pushing a hole writes a Hole into each part that cuts it as the "
          "assembly did, one undo step",
          "[assembly][assembly_cut]") {
  Two s;
  AssemblyCut hole = s.OnTop(AssemblyCutKind::Hole, 12.0, 25.0);
  hole.name = "Bolt";
  hole.holeDiameterMm = 6.0;
  const uint64_t id = s.Add(hole);
  const auto before = s.Placements();
  CHECK_THAT(before.at(s.base).volume,
             WithinRel(16000.0 - HoleVolume(6.0, 10.0), 1e-6));
  const size_t baseFeatures = s.Features(s.basePart);
  const size_t lidFeatures = s.Features(s.lidPart);

  const ui::PushCutResult r = ui::PushAssemblyCut(s.state, id, {}, false);
  INFO(r.why);
  REQUIRE(r.ok);
  CHECK(r.cutRemoved);
  CHECK(s.state.assembly->GetCuts().empty());
  REQUIRE(r.parts.size() == 2);
  for (const uint64_t part : {s.basePart, s.lidPart}) {
    const auto* h = dynamic_cast<const HoleFeature*>(s.Last(part));
    REQUIRE(h != nullptr);
    CHECK(h->GetName() == "Bolt");
    CHECK(h->through);
    // Its depth is read by nothing: the Hole tool's blind default (twice
    // the diameter), not the cut's 25 mm length.
    CHECK(h->depth.value == 12.0);
    CHECK(h->GetError().empty());
    CHECK(h->GetWarning().empty());
    CHECK(dynamic_cast<const SketchFeature*>(s.Last(part, 1)) != nullptr);
  }
  CHECK(s.Features(s.basePart) == baseFeatures + 2);
  // The parts carry the holes now, where the assembly drilled them.
  Same(before, s.Placements());

  // One undo step: the cut is back, the parts as designed.
  REQUIRE(ui::UndoAssembly(s.state));
  CHECK(s.state.assembly->GetCuts().size() == 1);
  CHECK(s.Features(s.basePart) == baseFeatures);
  CHECK(s.Features(s.lidPart) == lidFeatures);
  Same(before, s.Placements());
  REQUIRE(ui::RedoAssembly(s.state));
  CHECK(s.state.assembly->GetCuts().empty());
  CHECK(s.Features(s.lidPart) == lidFeatures + 2);
  Same(before, s.Placements());
}

TEST_CASE("A pushed blind hole drilled for a fit keeps its fit, depth and "
          "flat floor",
          "[assembly][assembly_cut]") {
  Two s;
  AssemblyCut hole = s.OnTop(AssemblyCutKind::Hole, 20.0, 20.0);
  hole.fitThread = "M6";
  hole.fitKind = "normal";
  // As add_assembly_cut derives it: the M6 normal clearance drill.
  hole.holeDiameterMm =
      *parts::HoleDiameter("M6", *parts::FitFromName("normal"), 0.0, nullptr);
  hole.throughAll = false;
  hole.depthMm = 7.0; // through the 5 mm lid, 2 mm into the base
  const uint64_t id = s.Add(hole);
  const auto before = s.Placements();
  const ui::PushCutResult r = ui::PushAssemblyCut(s.state, id, {}, false);
  INFO(r.why);
  REQUIRE(r.ok);
  const auto* h = dynamic_cast<const HoleFeature*>(s.Last(s.basePart));
  REQUIRE(h != nullptr);
  CHECK(h->FitThread() == "M6");
  CHECK(h->fitKind == "normal");
  CHECK_FALSE(h->through);
  CHECK(h->PointAngleUsed() == 180.0);
  Same(before, s.Placements());
}

TEST_CASE("Pushed outlines become an Extrude cut: through all, both sides "
          "and blind",
          "[assembly][assembly_cut]") {
  opening::Loop rect;
  rect.points = {{-8, -3}, {8, -3}, {8, 3}, {-8, 3}};
  opening::Loop circle;
  circle.circle = true;
  circle.center = glm::dvec2(10.0, 10.0);
  circle.radius = 2.5;

  SECTION("both sides, from the plane between the parts") {
    Two s;
    AssemblyCut slot = s.OnTop(AssemblyCutKind::Extrude, 15.0, 15.0);
    slot.plane.origin.z = 10.0;
    slot.profile = {rect, circle};
    slot.bothSides = true;
    const uint64_t id = s.Add(slot);
    const auto before = s.Placements();
    const ui::PushCutResult r = ui::PushAssemblyCut(s.state, id, {}, false);
    INFO(r.why);
    REQUIRE(r.ok);
    for (const uint64_t part : {s.basePart, s.lidPart}) {
      const auto* e = dynamic_cast<const ExtrudeFeature*>(s.Last(part));
      REQUIRE(e != nullptr);
      CHECK(e->mode == ExtrudeMode::Cut);
      CHECK(e->endMode == ExtrudeEnd::ThroughAllBoth);
      CHECK(e->GetError().empty());
    }
    Same(before, s.Placements());
  }
  SECTION("blind, into the lid only") {
    Two s;
    AssemblyCut pocket = s.OnTop(AssemblyCutKind::Extrude, 15.0, 15.0);
    pocket.profile = {rect};
    pocket.throughAll = false;
    pocket.depthMm = 3.0;
    const uint64_t id = s.Add(pocket);
    const auto before = s.Placements();
    CHECK_THAT(before.at(s.lid).volume,
               WithinRel(8000.0 - 16.0 * 6.0 * 3.0, 1e-6));
    const size_t baseFeatures = s.Features(s.basePart);
    const ui::PushCutResult r = ui::PushAssemblyCut(s.state, id, {}, false);
    INFO(r.why);
    REQUIRE(r.ok);
    REQUIRE(r.parts.size() == 1);
    CHECK(r.parts[0].partId == s.lidPart);
    CHECK(s.Features(s.basePart) == baseFeatures);
    const auto* e = dynamic_cast<const ExtrudeFeature*>(s.Last(s.lidPart));
    REQUIRE(e != nullptr);
    CHECK(e->endMode == ExtrudeEnd::Blind);
    Same(before, s.Placements());
  }
}

// What is pushed keeps the assembly cut's meaning when the part changes
// afterwards: the part's own feature is the cut as the assembly would make it
// of the part as it is now, not of the part as it stood at the push.
TEST_CASE("A pushed through cut still goes through a part grown after the "
          "push",
          "[assembly][assembly_cut]") {
  opening::Loop rect;
  rect.points = {{-8, -3}, {8, -3}, {8, 3}, {-8, 3}};
  const double slot = 16.0 * 6.0;

  SECTION("a hole from above the base, the base grown up and down") {
    Two s;
    AssemblyCut hole = s.OnTop(AssemblyCutKind::Hole, 12.0, 25.0);
    hole.holeDiameterMm = 6.0;
    const uint64_t id = s.Add(hole);
    const ui::PushCutResult r = ui::PushAssemblyCut(s.state, id, {}, false);
    INFO(r.why);
    REQUIRE(r.ok);
    // Up to just under the cut's plane (z = 15), which it drills from.
    s.Grow(s.basePart, 0.0, 14.0);
    CHECK_THAT(s.Placements().at(s.base).volume,
               WithinRel(1600.0 * 14.0 - HoleVolume(6.0, 14.0), 1e-6));
    s.Grow(s.basePart, -30.0, 40.0);
    CHECK_THAT(s.Placements().at(s.base).volume,
               WithinRel(1600.0 * 40.0 - HoleVolume(6.0, 40.0), 1e-6));
  }
  SECTION("a hole from a plane far above both parts") {
    // The part's through Hole starts on the cut's plane, 90 mm over the
    // base: farther than the base's box is across, which a through Hole's
    // bore must still reach past.
    Two s;
    AssemblyCut hole = s.OnTop(AssemblyCutKind::Hole, 12.0, 25.0);
    hole.plane.origin.z = 100.0;
    hole.holeDiameterMm = 6.0;
    const uint64_t id = s.Add(hole);
    const auto before = s.Placements();
    const ui::PushCutResult r = ui::PushAssemblyCut(s.state, id, {}, false);
    INFO(r.why);
    REQUIRE(r.ok);
    Same(before, s.Placements());
    s.Grow(s.basePart, -10.0, 40.0);
    CHECK_THAT(s.Placements().at(s.base).volume,
               WithinRel(1600.0 * 40.0 - HoleVolume(6.0, 40.0), 1e-6));
  }
  SECTION("an outline from above the base, the base grown up and down") {
    Two s;
    AssemblyCut cut = s.OnTop(AssemblyCutKind::Extrude, 15.0, 15.0);
    cut.profile = {rect};
    const uint64_t id = s.Add(cut);
    const ui::PushCutResult r = ui::PushAssemblyCut(s.state, id, {}, false);
    INFO(r.why);
    REQUIRE(r.ok);
    s.Grow(s.basePart, 0.0, 14.0);
    CHECK_THAT(s.Placements().at(s.base).volume,
               WithinRel(1600.0 * 14.0 - slot * 14.0, 1e-6));
    s.Grow(s.basePart, -30.0, 40.0);
    CHECK_THAT(s.Placements().at(s.base).volume,
               WithinRel(1600.0 * 40.0 - slot * 40.0, 1e-6));
  }
  SECTION("an outline both sides of the plane between the parts, each grown "
          "across it") {
    Two s;
    AssemblyCut cut = s.OnTop(AssemblyCutKind::Extrude, 15.0, 15.0);
    cut.plane.origin.z = 10.0;
    cut.profile = {rect};
    cut.bothSides = true;
    const uint64_t id = s.Add(cut);
    const ui::PushCutResult r = ui::PushAssemblyCut(s.state, id, {}, false);
    INFO(r.why);
    REQUIRE(r.ok);
    for (const uint64_t part : {s.basePart, s.lidPart}) {
      const auto* e = dynamic_cast<const ExtrudeFeature*>(s.Last(part));
      REQUIRE(e != nullptr);
      CHECK(e->endMode == ExtrudeEnd::ThroughAllBoth);
    }
    s.Grow(s.basePart, -5.0, 30.0); // z -5..25, the plane at 10
    s.Grow(s.lidPart, -20.0, 30.0); // z -20..10, the plane at 0
    const auto now = s.Placements();
    CHECK_THAT(now.at(s.base).volume,
               WithinRel(1600.0 * 30.0 - slot * 30.0, 1e-6));
    CHECK_THAT(now.at(s.lid).volume,
               WithinRel(1600.0 * 30.0 - slot * 30.0, 1e-6));
  }
}

TEST_CASE("A pushed blind cut keeps its depth from where the assembly cut "
          "started",
          "[assembly][assembly_cut]") {
  SECTION("a pocket in the lid, the lid grown down") {
    Two s;
    opening::Loop rect;
    rect.points = {{-8, -3}, {8, -3}, {8, 3}, {-8, 3}};
    AssemblyCut pocket = s.OnTop(AssemblyCutKind::Extrude, 15.0, 15.0);
    pocket.profile = {rect};
    pocket.throughAll = false;
    pocket.depthMm = 3.0;
    const uint64_t id = s.Add(pocket);
    const ui::PushCutResult r = ui::PushAssemblyCut(s.state, id, {}, false);
    INFO(r.why);
    REQUIRE(r.ok);
    const auto* e = dynamic_cast<const ExtrudeFeature*>(s.Last(s.lidPart));
    REQUIRE(e != nullptr);
    CHECK(e->endMode == ExtrudeEnd::Blind);
    s.Grow(s.lidPart, -15.0, 20.0); // z -15..5: its top where it was
    CHECK_THAT(s.Placements().at(s.lid).volume,
               WithinRel(1600.0 * 20.0 - 16.0 * 6.0 * 3.0, 1e-6));
  }
  SECTION("a hole through the lid into the base, the base grown up") {
    Two s;
    AssemblyCut hole = s.OnTop(AssemblyCutKind::Hole, 20.0, 20.0);
    hole.holeDiameterMm = 6.0;
    hole.throughAll = false;
    hole.depthMm = 7.0; // through the 5 mm lid, 2 mm into the base
    const uint64_t id = s.Add(hole);
    const ui::PushCutResult r = ui::PushAssemblyCut(s.state, id, {}, false);
    INFO(r.why);
    REQUIRE(r.ok);
    // Its floor stays 7 mm under the cut's plane (z = 15): the base grown
    // to z = 12 is drilled 4 mm.
    s.Grow(s.basePart, 0.0, 12.0);
    CHECK_THAT(s.Placements().at(s.base).volume,
               WithinRel(1600.0 * 12.0 - HoleVolume(6.0, 4.0), 1e-6));
  }
}

TEST_CASE("A hole cut both sides of its plane is refused, nothing changed",
          "[assembly][assembly_cut]") {
  Two s;
  AssemblyCut hole = s.OnTop(AssemblyCutKind::Hole, 12.0, 25.0);
  hole.plane.origin.z = 10.0;
  hole.holeDiameterMm = 6.0;
  hole.bothSides = true;
  const uint64_t id = s.Add(hole);
  const size_t baseFeatures = s.Features(s.basePart);
  const size_t lidFeatures = s.Features(s.lidPart);
  const uint64_t version = s.state.assembly->Version();
  const ui::PushCutResult r = ui::PushAssemblyCut(s.state, id, {}, false);
  CHECK_FALSE(r.ok);
  CHECK_THAT(r.why, ContainsSubstring("both sides"));
  CHECK_THAT(r.why, ContainsSubstring("drills one way"));
  CHECK(s.Features(s.basePart) == baseFeatures);
  CHECK(s.Features(s.lidPart) == lidFeatures);
  CHECK(s.state.assembly->Version() == version);
  CHECK(s.state.assembly->GetCuts().size() == 1);
}

TEST_CASE("Pushing some targets leaves the cut on the rest", "[assembly]"
                                                             "[assembly_cut]") {
  Two s;
  AssemblyCut hole = s.OnTop(AssemblyCutKind::Hole, 30.0, 10.0);
  hole.holeDiameterMm = 5.0;
  const uint64_t id = s.Add(hole);
  const auto before = s.Placements();
  const ui::PushCutResult r = ui::PushAssemblyCut(s.state, id, {s.lid}, false);
  INFO(r.why);
  REQUIRE(r.ok);
  CHECK_FALSE(r.cutRemoved);
  const AssemblyCut* left = s.state.assembly->FindCutById(id);
  REQUIRE(left != nullptr);
  CHECK(left->targets == std::vector<uint64_t>{s.base});
  CHECK(r.targetsLeft == std::vector<uint64_t>{s.base});
  CHECK(dynamic_cast<const HoleFeature*>(s.Last(s.lidPart)) != nullptr);
  CHECK(dynamic_cast<const HoleFeature*>(s.Last(s.basePart)) == nullptr);
  CHECK(ui::AssemblyCutStatus(s.state).at(id).error.empty());
  Same(before, s.Placements());
}

TEST_CASE("A cut pushed into a mirrored placement lands in the part's own "
          "hand",
          "[assembly][assembly_cut]") {
  Two s(/*mirrorBase=*/true);
  AssemblyCut hole = s.OnTop(AssemblyCutKind::Hole, 8.0, 31.0);
  hole.holeDiameterMm = 4.0;
  opening::Loop tri; // and an outline that is not symmetric
  tri.points = {{0, 0}, {6, 0}, {0, 9}};
  AssemblyCut wedge = s.OnTop(AssemblyCutKind::Extrude, 25.0, 12.0);
  wedge.profile = {tri};
  const uint64_t h = s.Add(hole);
  const uint64_t w = s.Add(wedge);
  const auto before = s.Placements();
  for (const uint64_t id : {h, w}) {
    const ui::PushCutResult r = ui::PushAssemblyCut(s.state, id, {}, false);
    INFO(r.why);
    REQUIRE(r.ok);
  }
  Same(before, s.Placements());
}

TEST_CASE("Another placement of a pushed part is refused unless every "
          "placement is asked for",
          "[assembly][assembly_cut]") {
  // A and B stacked, C beside them: one part.
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state, "Plate");
  const uint64_t part = state.parts[0].id;
  state.document->AddFeature(
      std::make_unique<BoxFeature>("Block", glm::vec3(0), 40, 40, 10));
  REQUIRE(state.document->Regenerate());
  ui::AddAssembly(state, "Stack");
  Occurrence o;
  o.partId = part;
  o.name = "A";
  o.fixed = true;
  const uint64_t a = state.assembly->AddOccurrence(o);
  o.name = "B";
  o.position = glm::dvec3(0, 0, 10);
  const uint64_t b = state.assembly->AddOccurrence(o);
  o.name = "C";
  o.position = glm::dvec3(200, 0, 0);
  const uint64_t c = state.assembly->AddOccurrence(o);
  AssemblyCut hole;
  hole.kind = AssemblyCutKind::Hole;
  hole.holeDiameterMm = 6.0;
  hole.points = {glm::dvec2(0.0)};
  hole.plane.origin = glm::dvec3(20, 20, 20);
  std::string why;
  const uint64_t id = ui::AddAssemblyCut(state, hole, &why);
  REQUIRE(id != 0);

  const size_t features = ui::PartDocById(state, part)->FeatureCount();
  const uint64_t version = state.assembly->Version();
  const size_t undo = state.assemblyHistory.undo.size();
  const auto unchanged = [&] {
    CHECK(ui::PartDocById(state, part)->FeatureCount() == features);
    CHECK(state.assembly->Version() == version);
    CHECK(state.assemblyHistory.undo.size() == undo);
    CHECK(state.assembly->GetCuts().size() == 1);
  };

  // All of it, and only B: C would be drilled too. A, cut the same way in
  // its frame as B, is covered by B's hole and not named.
  for (const std::vector<uint64_t>& targets :
       {std::vector<uint64_t>{}, std::vector<uint64_t>{b}}) {
    const ui::PushCutResult r = ui::PushAssemblyCut(state, id, targets, false);
    CHECK_FALSE(r.ok);
    CHECK(r.placementsRefusal);
    CHECK_THAT(r.why, ContainsSubstring("'C'"));
    CHECK_THAT(r.why, !ContainsSubstring("'A'"));
    CHECK_THAT(r.why, ContainsSubstring("all_placements"));
    unchanged();
  }

  // Asked for: one Hole in the part, and C has it too.
  const ui::PushCutResult r = ui::PushAssemblyCut(state, id, {b}, true);
  INFO(r.why);
  REQUIRE(r.ok);
  CHECK(r.cutRemoved); // A was covered, so nothing is left to cut
  CHECK(ui::PartDocById(state, part)->FeatureCount() == features + 2);
  for (const assembly::FlatInstance& inst : ui::FlattenActiveAssembly(state)) {
    double v = 0.0;
    for (const Body& body : inst.part->GetBodies())
      v += body.shape.Volume();
    INFO(inst.path);
    CHECK_THAT(v, WithinRel(16000.0 - HoleVolume(6.0, 10.0), 1e-6));
    CHECK((inst.rootOccurrenceId == a || inst.rootOccurrenceId == b ||
           inst.rootOccurrenceId == c));
  }
}

TEST_CASE("A placement cut in a different place than the other pushed one "
          "is refused",
          "[assembly][assembly_cut]") {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state, "Plate");
  const uint64_t part = state.parts[0].id;
  state.document->AddFeature(
      std::make_unique<BoxFeature>("Block", glm::vec3(0), 40, 40, 10));
  REQUIRE(state.document->Regenerate());
  ui::AddAssembly(state, "Row");
  Occurrence o;
  o.partId = part;
  o.name = "Left";
  o.fixed = true;
  state.assembly->AddOccurrence(o);
  o.name = "Right";
  o.position = glm::dvec3(100, 0, 0);
  state.assembly->AddOccurrence(o);
  // One hole near Left's corner, one in the middle of Right.
  AssemblyCut hole;
  hole.kind = AssemblyCutKind::Hole;
  hole.holeDiameterMm = 5.0;
  hole.points = {glm::dvec2(10, 10), glm::dvec2(120, 20)};
  hole.plane.origin = glm::dvec3(0, 0, 10);
  std::string why;
  const uint64_t id = ui::AddAssemblyCut(state, hole, &why);
  REQUIRE(id != 0);
  const ui::PushCutResult r = ui::PushAssemblyCut(state, id, {}, false);
  CHECK_FALSE(r.ok);
  CHECK(r.placementsRefusal);
  CHECK_THAT(r.why, ContainsSubstring("different places"));
  CHECK_THAT(r.why, ContainsSubstring("all_placements: true"));
  // Said to the GUI, it names the button beside it, not the RPC's option.
  const ui::PushCutResult gui =
      ui::PushAssemblyCut(state, id, {}, false, ui::PushCutWording::Gui);
  CHECK(gui.placementsRefusal);
  CHECK_THAT(gui.why, ContainsSubstring("Push into every placement"));
  CHECK(gui.why.find("all_placements") == std::string::npos);
  CHECK(state.assembly->GetCuts().size() == 1);
  // Asked for, the part carries both holes, so each plate has both.
  const ui::PushCutResult all = ui::PushAssemblyCut(state, id, {}, true);
  INFO(all.why);
  REQUIRE(all.ok);
  CHECK(ui::PartDocById(state, part)->FeatureCount() == 1 + 4);
  for (const assembly::FlatInstance& inst : ui::FlattenActiveAssembly(state))
    CHECK_THAT(inst.part->GetBodies()[0].shape.Volume(),
               WithinRel(16000.0 - 2.0 * HoleVolume(5.0, 10.0), 1e-6));
}

TEST_CASE("A refused push changes nothing", "[assembly][assembly_cut]") {
  Two s;
  AssemblyCut hole = s.OnTop(AssemblyCutKind::Hole, 20.0, 20.0);
  hole.holeDiameterMm = 6.0;
  const uint64_t id = s.Add(hole);
  const size_t baseFeatures = s.Features(s.basePart);
  const size_t lidFeatures = s.Features(s.lidPart);
  const uint64_t version = s.state.assembly->Version();
  const size_t undo = s.state.assemblyHistory.undo.size();
  const auto unchanged = [&] {
    CHECK(s.Features(s.basePart) == baseFeatures);
    CHECK(s.Features(s.lidPart) == lidFeatures);
    CHECK(s.state.assembly->Version() == version);
    CHECK(s.state.assemblyHistory.undo.size() == undo);
  };

  // Not a cut, not an occurrence, not one it cuts.
  CHECK_THAT(ui::PushAssemblyCut(s.state, 9999, {}, false).why,
             ContainsSubstring("not a cut"));
  CHECK_THAT(ui::PushAssemblyCut(s.state, id, {4242}, false).why,
             ContainsSubstring("not an occurrence"));
  CHECK_THAT(ui::PushAssemblyCut(s.state, id, {s.lid, s.lid}, false).why,
             ContainsSubstring("twice"));
  unchanged();

  // A bought part is not ours to cut.
  {
    partsource::Source src;
    src.kind = partsource::Kind::Bought;
    src.vendor = "Acme";
    src.partNumber = "L-5";
    ui::PartDocById(s.state, s.lidPart)->SetPartSource(src);
    const ui::PushCutResult r = ui::PushAssemblyCut(s.state, id, {}, false);
    CHECK_FALSE(r.ok);
    CHECK_THAT(r.why, ContainsSubstring("bought part"));
    CHECK_THAT(r.why, ContainsSubstring("Acme L-5"));
    ui::PartDocById(s.state, s.lidPart)->SetPartSource({});
  }
  unchanged();

  // A cut with an error: its target moved out from under it.
  AssemblyCut onlyLid = s.OnTop(AssemblyCutKind::Hole, 5.0, 5.0);
  onlyLid.holeDiameterMm = 3.0;
  onlyLid.targets = {s.lid};
  const uint64_t stale = s.Add(onlyLid);
  s.state.assembly->FindById(s.lid)->position.x += 300.0;
  s.state.assembly->BumpVersion();
  {
    const size_t undoNow = s.state.assemblyHistory.undo.size();
    const uint64_t versionNow = s.state.assembly->Version();
    const ui::PushCutResult r = ui::PushAssemblyCut(s.state, stale, {}, false);
    CHECK_FALSE(r.ok);
    CHECK_THAT(r.why, ContainsSubstring("has an error"));
    CHECK(s.state.assemblyHistory.undo.size() == undoNow);
    CHECK(s.state.assembly->Version() == versionNow);
    CHECK(s.Features(s.lidPart) == lidFeatures);
  }
}

TEST_CASE("A push into a sub-assembly placement is refused",
          "[assembly][assembly_cut]") {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state, "Plate");
  const uint64_t part = state.parts[0].id;
  state.document->AddFeature(
      std::make_unique<BoxFeature>("Block", glm::vec3(0), 40, 40, 10));
  REQUIRE(state.document->Regenerate());
  const uint64_t sub = state.parts[ui::AddAssembly(state, "Sub")].id;
  Occurrence o;
  o.partId = part;
  o.name = "Plate";
  o.fixed = true;
  state.assembly->AddOccurrence(o);
  ui::AddAssembly(state, "Top");
  Occurrence u;
  u.name = "Unit";
  u.partId = sub;
  u.refKind = OccurrenceRef::Assembly;
  u.fixed = true;
  const uint64_t unit = state.assembly->AddOccurrence(u);
  AssemblyCut hole;
  hole.kind = AssemblyCutKind::Hole;
  hole.holeDiameterMm = 6.0;
  hole.points = {glm::dvec2(0.0)};
  hole.plane.origin = glm::dvec3(20, 20, 10);
  std::string why;
  const uint64_t id = ui::AddAssemblyCut(state, hole, &why);
  INFO(why);
  REQUIRE(id != 0);
  const ui::PushCutResult r = ui::PushAssemblyCut(state, id, {}, false);
  CHECK_FALSE(r.ok);
  CHECK_THAT(r.why, ContainsSubstring("'Unit' is a sub-assembly"));
  CHECK(ui::PartDocById(state, part)->FeatureCount() == 1);
  CHECK(state.assembly->FindCutById(id)->targets.empty());
  CHECK(state.assembly->FindById(unit) != nullptr);
}
