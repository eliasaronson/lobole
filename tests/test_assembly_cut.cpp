// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Assembly cuts (docs/assemblies/README.md#assembly-cuts): a hole or an
// outline cut through the parts an assembly places, in the assembly only.
// Checked where it is read -- Flatten's leaves, MassProperties, the BOM, the
// STEP export read back -- and that the part documents stay as designed.

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "cad/CADKernel.h"
#include "core/AssemblySolve.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/Occurrence.h"
#include "core/io/Serialization.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/AssemblyCutActions.h"
#include "ui/DocumentSlots.h"
#include "ui/StepExport.h"

#include "TestPaths.h"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <numbers>

#include <unistd.h>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinRel;
using nlohmann::json;

namespace {

constexpr double kPlate = 40.0 * 40.0 * 10.0;

// Two plates stacked (B on A) and a third one well to the side (C), all of
// one part: a 40 x 40 x 10 block.
struct Stack {
  ui::AppState state;
  uint64_t part = 0, a = 0, b = 0, c = 0;
  Stack() {
    state.document = std::make_unique<Document>();
    state.commands = std::make_unique<CommandStack>();
    ui::EnsureParts(state, "Plate");
    part = state.parts[0].id;
    state.document->AddFeature(
        std::make_unique<BoxFeature>("Block", glm::vec3(0), 40, 40, 10));
    REQUIRE(state.document->Regenerate());
    ui::AddAssembly(state, "Stack");
    Occurrence o;
    o.partId = part;
    o.name = "A";
    o.fixed = true;
    a = state.assembly->AddOccurrence(o);
    o.fixed = false;
    o.name = "B";
    o.position = glm::dvec3(0, 0, 10);
    b = state.assembly->AddOccurrence(o);
    o.name = "C";
    o.position = glm::dvec3(200, 0, 0);
    c = state.assembly->AddOccurrence(o);
  }
  // Where occurrence `id`'s block stands: its world box.
  std::pair<glm::dvec3, glm::dvec3> Box(uint64_t id) {
    for (const assembly::FlatInstance& inst :
         ui::FlattenActiveAssembly(state)) {
      if (inst.rootOccurrenceId != id || inst.part == nullptr)
        continue;
      glm::dvec3 lo(1e300), hi(-1e300);
      for (int i = 0; i < 8; i++) {
        const glm::dvec3 p((i & 1) ? 40.0 : 0.0, (i & 2) ? 40.0 : 0.0,
                           (i & 4) ? 10.0 : 0.0);
        const glm::dvec3 w(inst.world * glm::dvec4(p, 1.0));
        lo = glm::min(lo, w);
        hi = glm::max(hi, w);
      }
      return {lo, hi};
    }
    FAIL("no occurrence " << id);
    return {};
  }
  void Move(uint64_t id, const glm::dvec3& by) {
    state.assembly->FindById(id)->position += by;
    state.assembly->BumpVersion();
  }
  // A hole of `diameter` down through the top of the stack's centre, drawn
  // in `on`'s frame (0: the assembly's).
  AssemblyCut Hole(double diameter, uint64_t on = 0) {
    const auto [lo, hi] = Box(b);
    AssemblyCut cut;
    cut.kind = AssemblyCutKind::Hole;
    cut.holeDiameterMm = diameter;
    cut.points = {glm::dvec2(0.0)};
    opening::Plane world;
    world.origin = glm::dvec3(0.5 * (lo.x + hi.x), 0.5 * (lo.y + hi.y), hi.z);
    world.normal = glm::dvec3(0, 0, 1);
    world.xDir = glm::dvec3(1, 0, 0);
    cut.on = on;
    cut.plane = ui::PlaneIntoCutFrame(state, on, world);
    return cut;
  }
  double VolumeOf(uint64_t id) {
    for (const assembly::FlatInstance& inst : ui::FlattenActiveAssembly(state))
      if (inst.rootOccurrenceId == id && inst.part != nullptr) {
        double v = 0.0;
        for (const Body& body : inst.part->GetBodies())
          v += body.shape.Volume();
        return v;
      }
    FAIL("no occurrence " << id);
    return 0.0;
  }
};

double HoleVolume(double d, double depth) {
  return std::numbers::pi * 0.25 * d * d * depth;
}

} // namespace

TEST_CASE("An assembly cut drills through a stack and leaves the parts as "
          "designed",
          "[assembly][assembly_cut]") {
  Stack s;
  std::string why;
  const uint64_t id = ui::AddAssemblyCut(s.state, s.Hole(6.0), &why);
  INFO(why);
  REQUIRE(id != 0);
  CHECK(s.state.assembly->FindCutById(id)->name == "Cut 1");

  // Both plates of the stack lose a 6 mm bore 10 mm long; C is untouched.
  const double hole = HoleVolume(6.0, 10.0);
  CHECK_THAT(s.VolumeOf(s.a), WithinRel(kPlate - hole, 1e-6));
  CHECK_THAT(s.VolumeOf(s.b), WithinRel(kPlate - hole, 1e-6));
  CHECK_THAT(s.VolumeOf(s.c), WithinRel(kPlate, 1e-9));
  const auto status = ui::AssemblyCutStatus(s.state);
  REQUIRE(status.count(id) == 1);
  CHECK(status.at(id).error.empty());
  REQUIRE(status.at(id).leaves.size() == 2);
  for (const assembly::CutLeaf& leaf : status.at(id).leaves)
    CHECK_THAT(leaf.removedMm3, WithinRel(hole, 1e-6));

  // The part document is as designed: one block, its full volume.
  const Document* part = ui::PartDocById(s.state, s.part);
  REQUIRE(part != nullptr);
  REQUIRE(part->GetBodies().size() == 1);
  CHECK_THAT(part->GetBodies()[0].shape.Volume(), WithinRel(kPlate, 1e-9));

  // Mass reads the cut parts.
  const assembly::AssemblyMass m =
      assembly::MassProperties(*s.state.assembly, ui::PartResolverFor(s.state),
                               ui::AssemblyResolverFor(s.state));
  CHECK_THAT(m.volume, WithinRel(3.0 * kPlate - 2.0 * hole, 1e-6));

  // The BOM: the two cut plates are a row of their own, C the plain part.
  const ui::BomTable bom = ui::ComputeBom(s.state);
  REQUIRE(bom.rows.size() == 2);
  int cutRows = 0;
  for (const ui::BomRow& row : bom.rows) {
    if (row.cutKey != 0) {
      cutRows++;
      CHECK(row.quantity == 2);
      CHECK_THAT(row.partName, ContainsSubstring("(cut in assembly)"));
      CHECK(row.cutInAssembly == std::vector<std::string>{"Cut 1"});
    } else {
      CHECK(row.quantity == 1);
      CHECK(row.cutInAssembly.empty());
    }
  }
  CHECK(cutRows == 1);

  // Removing it gives the parts back as designed.
  REQUIRE(ui::DeleteAssemblyCut(s.state, id, &why));
  CHECK(s.state.assembly->GetCuts().empty());
  CHECK_THAT(s.VolumeOf(s.a), WithinRel(kPlate, 1e-9));
}

TEST_CASE("An assembly cut follows the occurrence it is drawn on",
          "[assembly][assembly_cut]") {
  Stack s;
  std::string why;
  // Drawn on B: it rides B.
  const uint64_t id = ui::AddAssemblyCut(s.state, s.Hole(8.0, s.b), &why);
  INFO(why);
  REQUIRE(id != 0);
  const double hole = HoleVolume(8.0, 10.0);

  // The whole stack moves: the hole goes with it, both plates still cut.
  s.Move(s.a, {50, 30, 0});
  s.Move(s.b, {50, 30, 0});
  CHECK_THAT(s.VolumeOf(s.a), WithinRel(kPlate - hole, 1e-6));
  CHECK_THAT(s.VolumeOf(s.b), WithinRel(kPlate - hole, 1e-6));
  // Cut alike in their own frames, the two plates are one BOM row.
  {
    const ui::BomTable bom = ui::ComputeBom(s.state);
    REQUIRE(bom.rows.size() == 2);
    CHECK(bom.rows[0].quantity + bom.rows[1].quantity == 3);
    CHECK((bom.rows[0].quantity == 2) != (bom.rows[1].quantity == 2));
  }

  // B slides 15 mm along X on its own: the hole rides B, and A is cut where
  // the hole now is -- still through.
  s.Move(s.b, {15, 0, 0});
  CHECK_THAT(s.VolumeOf(s.a), WithinRel(kPlate - hole, 1e-6));
  CHECK_THAT(s.VolumeOf(s.b), WithinRel(kPlate - hole, 1e-6));

  // B goes off to the side: the hole leaves A, and A is whole again.
  s.Move(s.b, {300, 0, 0});
  CHECK_THAT(s.VolumeOf(s.a), WithinRel(kPlate, 1e-9));
  CHECK_THAT(s.VolumeOf(s.b), WithinRel(kPlate - hole, 1e-6));
  CHECK(ui::AssemblyCutStatus(s.state).at(id).leaves.size() == 1);

  // Drawn in the assembly's frame instead, the hole stays where it was put:
  // a plate moved out from under it is whole, and with nothing left under
  // it the cut says so.
  Stack t;
  const uint64_t fixedId = ui::AddAssemblyCut(t.state, t.Hole(8.0), &why);
  REQUIRE(fixedId != 0);
  t.Move(t.a, {100, 0, 0});
  CHECK_THAT(t.VolumeOf(t.a), WithinRel(kPlate, 1e-9));
  CHECK_THAT(t.VolumeOf(t.b), WithinRel(kPlate - hole, 1e-6));
  t.Move(t.b, {100, 0, 0});
  const auto status = ui::AssemblyCutStatus(t.state);
  CHECK(status.at(fixedId).leaves.empty());
  CHECK_THAT(status.at(fixedId).error, ContainsSubstring("removes nothing"));
}

TEST_CASE("An assembly cut that misses what it names is refused, nothing "
          "changed",
          "[assembly][assembly_cut]") {
  Stack s;
  std::string why;
  const uint64_t version = s.state.assembly->Version();

  // Named at C, which the hole does not pass through.
  AssemblyCut miss = s.Hole(6.0);
  miss.targets = {s.c};
  CHECK(ui::AddAssemblyCut(s.state, miss, &why) == 0);
  CHECK_THAT(why, ContainsSubstring("removes nothing"));
  CHECK_THAT(why, ContainsSubstring("'C'"));

  // An occurrence that is not there.
  AssemblyCut ghost = s.Hole(6.0);
  ghost.targets = {9999};
  CHECK(ui::AddAssemblyCut(s.state, ghost, &why) == 0);
  CHECK_THAT(why, ContainsSubstring("9999"));

  // Nothing under the plane at all.
  AssemblyCut air = s.Hole(6.0);
  air.plane.origin.x += 500.0;
  CHECK(ui::AddAssemblyCut(s.state, air, &why) == 0);
  CHECK_THAT(why, ContainsSubstring("removes nothing"));

  // Bad data: a hole with no size.
  AssemblyCut empty = s.Hole(6.0);
  empty.holeDiameterMm = 0.0;
  CHECK(ui::AddAssemblyCut(s.state, empty, &why) == 0);
  CHECK_FALSE(why.empty());

  CHECK(s.state.assembly->GetCuts().empty());
  CHECK(s.state.assembly->Version() == version);

  // A target narrows it: named at A only, B is left whole.
  AssemblyCut onlyA = s.Hole(6.0);
  onlyA.targets = {s.a};
  REQUIRE(ui::AddAssemblyCut(s.state, onlyA, &why) != 0);
  CHECK_THAT(s.VolumeOf(s.a), WithinRel(kPlate - HoleVolume(6.0, 10.0), 1e-6));
  CHECK_THAT(s.VolumeOf(s.b), WithinRel(kPlate, 1e-9));
}

TEST_CASE("A blind assembly cut stops at its depth, and an outline cuts a "
          "slot",
          "[assembly][assembly_cut]") {
  Stack s;
  std::string why;
  AssemblyCut blind = s.Hole(6.0);
  blind.throughAll = false;
  blind.depthMm = 15.0; // through B, half way into A
  REQUIRE(ui::AddAssemblyCut(s.state, blind, &why) != 0);
  CHECK_THAT(s.VolumeOf(s.b), WithinRel(kPlate - HoleVolume(6.0, 10.0), 1e-6));
  CHECK_THAT(s.VolumeOf(s.a), WithinRel(kPlate - HoleVolume(6.0, 5.0), 1e-6));

  Stack t;
  AssemblyCut slot = t.Hole(6.0);
  slot.kind = AssemblyCutKind::Extrude;
  slot.points.clear();
  slot.holeDiameterMm = 0.0;
  opening::Loop rect;
  rect.points = {{-10, -3}, {10, -3}, {10, 3}, {-10, 3}};
  slot.profile = {rect};
  REQUIRE(ui::AddAssemblyCut(t.state, slot, &why) != 0);
  CHECK_THAT(t.VolumeOf(t.a), WithinRel(kPlate - 20.0 * 6.0 * 10.0, 1e-6));
  CHECK_THAT(t.VolumeOf(t.b), WithinRel(kPlate - 20.0 * 6.0 * 10.0, 1e-6));
}

TEST_CASE("An assembly cut reads back from the STEP export",
          "[assembly][assembly_cut][step]") {
  Stack s;
  std::string why;
  REQUIRE(ui::AddAssemblyCut(s.state, s.Hole(6.0), &why) != 0);
  const std::filesystem::path path =
      std::filesystem::temp_directory_path() /
      ("lobole_assembly_cut_" + std::to_string(::getpid()) + ".step");
  const auto counts = ui::ExportStep(s.state, nullptr, -1, path.string());
  INFO((counts ? std::string() : counts.error()));
  REQUIRE(counts.has_value());
  std::vector<CADShape> shapes;
  REQUIRE(CADKernel::Instance().LoadSTEP(path.string(), shapes));
  std::filesystem::remove(path);
  double volume = 0.0;
  for (const CADShape& shape : shapes)
    volume += shape.Volume();
  CHECK_THAT(volume,
             WithinRel(3.0 * kPlate - 2.0 * HoleVolume(6.0, 10.0), 1e-5));
}

TEST_CASE("Assembly cuts round-trip, and their golden loads",
          "[assembly][assembly_cut][golden]") {
  Stack s;
  std::string why;
  AssemblyCut fitted = s.Hole(5.5, s.b);
  fitted.fitThread = "M5";
  fitted.fitKind = "normal";
  fitted.targets = {s.a, s.b};
  const uint64_t id = ui::AddAssemblyCut(s.state, fitted, &why);
  INFO(why);
  REQUIRE(id != 0);
  const json j =
      DocumentIO::AssemblyCutToJson(*s.state.assembly->FindCutById(id));
  CHECK(DocumentIO::AssemblyCutFromJson(j) ==
        *s.state.assembly->FindCutById(id));

  // An unknown key or kind is refused, naming what is accepted.
  json bad = j;
  bad["kind"] = "pocket";
  CHECK_THROWS_WITH(DocumentIO::AssemblyCutFromJson(bad),
                    ContainsSubstring("hole"));
  bad = j;
  bad["deep"] = 3;
  CHECK_THROWS_WITH(DocumentIO::AssemblyCutFromJson(bad),
                    ContainsSubstring("deep"));

  namespace fs = std::filesystem;
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "vNEXT-assembly-cuts.json";
  fs::path expectPath = golden;
  expectPath.replace_extension(".expect.json");
  REQUIRE(fs::exists(golden));
  json expect;
  std::ifstream(expectPath) >> expect;
  auto loaded = DocumentIO::LoadAssembly(golden.string());
  REQUIRE(loaded.has_value());
  const std::vector<AssemblyCut>& cuts = (*loaded)->GetCuts();
  REQUIRE(cuts.size() == expect.at("cuts").size());
  for (size_t i = 0; i < cuts.size(); i++) {
    const json& e = expect.at("cuts").at(i);
    CHECK(cuts[i].id == e.at("id").get<uint64_t>());
    CHECK(assemblycut::KindName(cuts[i].kind) == e.at("kind"));
    CHECK(cuts[i].on == e.at("on").get<uint64_t>());
    CHECK(cuts[i].throughAll == e.at("through_all").get<bool>());
    CHECK(cuts[i].targets == e.at("targets").get<std::vector<uint64_t>>());
    CHECK(assemblycut::LoopsOf(cuts[i]).size() == e.at("loops").get<size_t>());
  }
}
