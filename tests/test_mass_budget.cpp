// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// A design's mass budget (docs/inspect/README.md#a-parts-mass,
// docs/assemblies/README.md#mass-items, #mass-groups): what a whole part
// weighs, where each number came from, mass with no body, and the parts a
// total is read in. Each checked through
// Measure::MassOfPart and assembly::MassProperties, the functions
// mass_properties, the BOM and a requirement read.

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "core/AssemblySolve.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/MassProps.h"
#include "core/Occurrence.h"
#include "core/io/Serialization.h"

#include "TestPaths.h"

#include <filesystem>
#include <fstream>
#include <memory>

#include <unistd.h>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

uint64_t AddBlock(Document& doc, const char* name, glm::dvec3 pos,
                  glm::dvec3 size, const char* material = "steel") {
  doc.AddFeature(
      std::make_unique<BoxFeature>(name, pos, size.x, size.y, size.z));
  Feature* f = doc.GetFeature(doc.FeatureCount() - 1);
  f->SetMaterial(material);
  return f->GetId();
}

Measure::DocumentMass WeighPart(const Document& part) {
  std::string err;
  auto m = Measure::MassOfPart(part, &err);
  INFO(err);
  REQUIRE(m.has_value());
  return *m;
}

const Measure::BodyMass& Row(const Measure::DocumentMass& m,
                             const std::string& name) {
  for (const Measure::BodyMass& b : m.bodies)
    if (b.name == name)
      return b;
  FAIL("no body " << name);
  return m.bodies.front();
}

} // namespace

TEST_CASE("A part mass is shared among its bodies by volume, and follows "
          "them",
          "[mass][mass_budget]") {
  // Three blocks of 1, 2 and 3 cm^3 (x 1000 mm^3) along x.
  Document doc;
  AddBlock(doc, "A", {0, 0, 0}, {10, 10, 10});
  AddBlock(doc, "B", {100, 0, 0}, {20, 10, 10}, "rubber");
  const uint64_t c = AddBlock(doc, "C", {200, 0, 0}, {30, 10, 10}, "");
  REQUIRE(doc.Regenerate());
  CHECK_FALSE(WeighPart(doc).massKnown); // C has no material

  doc.SetPartMass(PartMass{600.0, false, MassBasis::Datasheet, "catalogue"});
  Measure::DocumentMass m = WeighPart(doc);
  REQUIRE(m.massKnown);
  CHECK_THAT(m.massG, WithinRel(600.0, 1e-12));
  CHECK_THAT(Row(m, "A").massG, WithinRel(100.0, 1e-9));
  CHECK_THAT(Row(m, "B").massG, WithinRel(200.0, 1e-9));
  CHECK_THAT(Row(m, "C").massG, WithinRel(300.0, 1e-9));
  CHECK(Row(m, "B").massSource == "part_mass");
  CHECK(Row(m, "B").basis == MassBasis::Datasheet);
  CHECK(m.bySource.size() == 1);
  CHECK_THAT(m.bySource.at("datasheet"), WithinRel(600.0, 1e-12));
  // The centre is where the shares put it, not the blocks' materials.
  const double x = (100.0 * 5 + 200.0 * 110 + 300.0 * 215) / 600.0;
  CHECK_THAT(m.centerOfMass.x, WithinRel(x, 1e-9));
  // The inertia is the bodies', each its share spread as its volume is.
  CHECK_THAT(Row(m, "A").inertiaGmm2[0][0],
             WithinRel(100.0 * (100.0 + 100.0) / 12.0, 1e-6));

  SECTION("a body with its own mass_g keeps it, and the rest share what is "
          "left") {
    doc.FindFeatureById(c)->SetMassOverride(
        MassOverride{{}, 450.0, MassBasis::Measured});
    REQUIRE(doc.Regenerate());
    const Measure::DocumentMass k = WeighPart(doc);
    CHECK_THAT(k.massG, WithinRel(600.0, 1e-12));
    CHECK(Row(k, "C").massG == 450.0);
    CHECK(Row(k, "C").massSource == "mass_override");
    CHECK_THAT(Row(k, "A").massG, WithinRel(50.0, 1e-9));
    CHECK_THAT(Row(k, "B").massG, WithinRel(100.0, 1e-9));
    CHECK_THAT(k.bySource.at("measured"), WithinRel(450.0, 1e-12));
    CHECK_THAT(k.bySource.at("datasheet"), WithinRel(150.0, 1e-9));
    SECTION("and a part mass below it is refused, naming both") {
      doc.SetPartMass(PartMass{400.0});
      std::string err;
      CHECK_FALSE(Measure::MassOfPart(doc, &err).has_value());
      CHECK_THAT(err, ContainsSubstring("less than"));
    }
  }
  SECTION("a body added later takes its share") {
    AddBlock(doc, "D", {300, 0, 0}, {60, 10, 10});
    REQUIRE(doc.Regenerate());
    const Measure::DocumentMass k = WeighPart(doc);
    CHECK_THAT(k.massG, WithinRel(600.0, 1e-12));
    CHECK_THAT(Row(k, "D").massG, WithinRel(300.0, 1e-9));
    CHECK_THAT(Row(k, "A").massG, WithinRel(50.0, 1e-9));
  }
  SECTION("the mirrored hand weighs the same, its centre reflected") {
    const Measure::DocumentMass r = WeighPart(doc.Mirrored());
    CHECK_THAT(r.massG, WithinRel(600.0, 1e-12));
    CHECK_THAT(r.centerOfMass.x, WithinRel(m.centerOfMass.x, 1e-9));
    CHECK_THAT(r.centerOfMass.y, WithinAbs(-m.centerOfMass.y, 1e-9));
  }
  SECTION("it round-trips with the part, and a bad one is refused") {
    const auto dir = std::filesystem::temp_directory_path() /
                     ("lobole-mass-budget-" + std::to_string(::getpid()));
    std::filesystem::create_directories(dir);
    const std::string path = (dir / "part.json").string();
    REQUIRE(DocumentIO::Save(doc, path));
    nlohmann::json j = nlohmann::json::parse(std::ifstream(path));
    REQUIRE(j.contains("part_mass"));
    CHECK(j.at("part_mass").at("basis") == "datasheet");
    auto back = DocumentIO::Load(path);
    REQUIRE(back);
    CHECK((*back)->GetPartMass() == doc.GetPartMass());
    j["part_mass"]["basis"] = "guess";
    std::ofstream(path) << j.dump();
    auto refused = DocumentIO::Load(path);
    REQUIRE_FALSE(refused);
    CHECK_THAT(refused.error(),
               ContainsSubstring("measured, datasheet, estimate"));
    std::filesystem::remove_all(dir);
    CHECK(PartMassRefusal(PartMass{1.0, true}) != "");
    CHECK(PartMassRefusal(PartMass{{}, false, MassBasis::Estimate}) != "");
  }
}

TEST_CASE("A part mass from its source follows the catalogue",
          "[mass][mass_budget]") {
  Document doc;
  AddBlock(doc, "Housing", {0, 0, 0}, {10, 10, 10});
  AddBlock(doc, "Cover", {20, 0, 0}, {10, 10, 10}, "rubber");
  REQUIRE(doc.Regenerate());
  partsource::Source src;
  src.kind = partsource::Kind::Bought;
  src.vendor = "Acme";
  src.partNumber = "M-1";
  src.catalogueMassG = 3550.0;
  doc.SetPartSource(src);
  doc.SetPartMass(PartMass{{}, true, MassBasis::Datasheet});
  CHECK_THAT(WeighPart(doc).massG, WithinRel(3550.0, 1e-12));
  // The catalogue edited: the part weighs the new number at the next read.
  src.catalogueMassG = 3600.0;
  doc.SetPartSource(src);
  const Measure::DocumentMass m = WeighPart(doc);
  CHECK_THAT(m.massG, WithinRel(3600.0, 1e-12));
  CHECK_THAT(Row(m, "Cover").massG, WithinRel(1800.0, 1e-9));
  // A source without one leaves the mass unknown, saying why.
  src.catalogueMassG.reset();
  doc.SetPartSource(src);
  std::string why;
  CHECK_FALSE(Measure::MassOfPart(doc, &why).has_value());
  CHECK_THAT(why, ContainsSubstring("catalogue"));
}

TEST_CASE("An assembly's total weighs a part mass and says by source",
          "[mass][mass_budget][assembly]") {
  Document motor;
  AddBlock(motor, "Motor", {0, 0, 0}, {10, 10, 10}, "aluminum_6061_t6");
  REQUIRE(motor.Regenerate());
  motor.SetPartMass(PartMass{1000.0, false, MassBasis::Datasheet});
  Document frame;
  AddBlock(frame, "Frame", {0, 0, 0}, {10, 10, 10});
  REQUIRE(frame.Regenerate());
  const assembly::PartResolver resolve = [&](uint64_t id, uint64_t) {
    return id == 1 ? &motor : &frame;
  };
  AssemblyDocument asmDoc;
  Occurrence a;
  a.partId = 1;
  a.fixed = true;
  asmDoc.AddOccurrence(a);
  Occurrence b;
  b.partId = 2;
  b.position = {100, 0, 0};
  b.fixed = true;
  asmDoc.AddOccurrence(b);
  const assembly::AssemblyMass am = assembly::MassProperties(asmDoc, resolve);
  REQUIRE(am.massKnown);
  const double steel = 7850.0 * 1e-3;
  CHECK_THAT(am.massG, WithinRel(1000.0 + steel, 1e-9));
  CHECK_THAT(am.bySource.at("datasheet"), WithinRel(1000.0, 1e-12));
  CHECK_THAT(am.bySource.at("material"), WithinRel(steel, 1e-9));
  CHECK(am.overridden.size() == 1);
}

namespace {

// Two blocks of steel, 1000 mm3 each (7.85 g), one at the origin and one at
// x = 100: the modelled design a mass item is added to.
struct TwoBlocks {
  Document a, b;
  AssemblyDocument asmDoc;
  uint64_t occA = 0, occB = 0;
  assembly::PartResolver resolve;
  TwoBlocks() {
    AddBlock(a, "A", {0, 0, 0}, {10, 10, 10});
    REQUIRE(a.Regenerate());
    AddBlock(b, "B", {0, 0, 0}, {10, 10, 10});
    REQUIRE(b.Regenerate());
    resolve = [this](uint64_t id, uint64_t) -> const Document* {
      return id == 1 ? &a : id == 2 ? &b : nullptr;
    };
    Occurrence oa;
    oa.partId = 1;
    oa.name = "A";
    oa.fixed = true;
    occA = asmDoc.AddOccurrence(oa);
    Occurrence ob;
    ob.partId = 2;
    ob.name = "B";
    ob.position = {100, 0, 0};
    ob.fixed = true;
    occB = asmDoc.AddOccurrence(ob);
  }
  assembly::AssemblyMass Weigh(bool items = true) const {
    assembly::MassOptions o;
    o.items = items;
    return assembly::MassProperties(asmDoc, resolve, nullptr, nullptr, o);
  }
};

constexpr double kBlockG = 7850.0 * 1e-3; // a 10 mm steel cube

MassItem PointItem(const char* name, double g, glm::dvec3 at) {
  MassItem item;
  item.name = name;
  item.massG = g;
  item.basis = MassBasis::Estimate;
  item.place = MassItem::Place::At;
  item.positionMm = at;
  return item;
}

} // namespace

TEST_CASE("A mass item at a point moves the total, its centre and inertia",
          "[mass][mass_budget][assembly]") {
  TwoBlocks t;
  const assembly::AssemblyMass bare = t.Weigh();
  REQUIRE(bare.massKnown);
  t.asmDoc.AddMassItem(PointItem("Wiring", 100.0, {0, 50, 0}));
  const assembly::AssemblyMass am = t.Weigh();
  REQUIRE(am.massKnown);
  CHECK_THAT(am.massG, WithinRel(2 * kBlockG + 100.0, 1e-9));
  // The centre: every mass's moment over the total.
  const glm::dvec3 cA(5, 5, 5), cB(105, 5, 5), cI(0, 50, 0);
  const glm::dvec3 c =
      (kBlockG * cA + kBlockG * cB + 100.0 * cI) / (2 * kBlockG + 100.0);
  CHECK_THAT(am.centerOfMass.x, WithinRel(c.x, 1e-9));
  CHECK_THAT(am.centerOfMass.y, WithinRel(c.y, 1e-9));
  // A point mass adds m d^2 about the new centre: Izz grows by at least
  // the item's own share.
  const double dz2 = (cI.x - c.x) * (cI.x - c.x) + (cI.y - c.y) * (cI.y - c.y);
  CHECK(am.inertiaGmm2[2][2] > bare.inertiaGmm2[2][2] + 100.0 * dz2 * 0.99);
  CHECK_THAT(am.bySource.at("estimate"), WithinRel(100.0, 1e-12));
  CHECK_THAT(am.bySource.at("material"), WithinRel(2 * kBlockG, 1e-9));
  REQUIRE(am.items.size() == 1);
  CHECK(am.items[0].place == "at");
  // items: false weighs the modelled design alone.
  const assembly::AssemblyMass modelled = t.Weigh(false);
  CHECK_THAT(modelled.massG, WithinRel(bare.massG, 1e-12));
  CHECK(modelled.items.empty());
}

TEST_CASE("A mass item riding on an occurrence moves with it, and lands at "
          "the mirror image on a mirrored one",
          "[mass][mass_budget][assembly]") {
  TwoBlocks t;
  MassItem item = PointItem("Sensor", 50.0, {2, 3, 4});
  item.place = MassItem::Place::On;
  item.occurrence = {t.occB};
  const uint64_t id = t.asmDoc.AddMassItem(item);
  {
    const assembly::AssemblyMass am = t.Weigh();
    REQUIRE(am.items.size() == 1);
    CHECK(am.items[0].id == id);
    CHECK_THAT(am.items[0].centerOfMass.x, WithinAbs(102.0, 1e-9));
    CHECK_THAT(am.items[0].centerOfMass.y, WithinAbs(3.0, 1e-9));
  }
  // Moved: the item goes with it.
  t.asmDoc.FindById(t.occB)->position = {100, 200, 0};
  {
    const assembly::AssemblyMass am = t.Weigh();
    CHECK_THAT(am.items[0].centerOfMass.y, WithinAbs(203.0, 1e-9));
  }
  // Mirrored: its part is reflected about its own XZ plane, the item too.
  t.asmDoc.FindById(t.occB)->mirror = true;
  {
    const assembly::AssemblyMass am = t.Weigh();
    CHECK_THAT(am.items[0].centerOfMass.y, WithinAbs(197.0, 1e-9));
    CHECK(am.massKnown);
  }
  // Hidden: it weighs nothing, as its occurrence does.
  t.asmDoc.FindById(t.occB)->visible = false;
  {
    const assembly::AssemblyMass am = t.Weigh();
    CHECK(am.items[0].hidden);
    CHECK_THAT(am.massG, WithinRel(kBlockG, 1e-9));
  }
  // Gone: unresolved, named, and the total's mass unknown.
  t.asmDoc.FindById(t.occB)->visible = true;
  t.asmDoc.RemoveOccurrence(t.occB);
  {
    const assembly::AssemblyMass am = t.Weigh();
    CHECK_FALSE(am.massKnown);
    REQUIRE(am.unknown.size() == 1);
    CHECK_THAT(am.unknown[0], ContainsSubstring("Sensor"));
    CHECK_FALSE(am.items[0].resolved);
  }
}

TEST_CASE("A spread mass item scales what it is spread over, keeping its "
          "centre",
          "[mass][mass_budget][assembly]") {
  TwoBlocks t;
  MassItem paint;
  paint.name = "Paint";
  paint.massG = kBlockG; // doubles B
  paint.basis = MassBasis::Measured;
  paint.place = MassItem::Place::Spread;
  paint.spreadOver = {{t.occB}};
  t.asmDoc.AddMassItem(paint);
  const assembly::AssemblyMass am = t.Weigh();
  REQUIRE(am.massKnown);
  CHECK_THAT(am.massG, WithinRel(3 * kBlockG, 1e-9));
  REQUIRE(am.items.size() == 1);
  CHECK_THAT(am.items[0].factor, WithinRel(2.0, 1e-12));
  CHECK_THAT(am.items[0].centerOfMass.x, WithinAbs(105.0, 1e-9));
  // B's row carries it: twice the mass, the same centre.
  const assembly::OccurrenceMass& rowB = am.occurrences[1];
  CHECK_THAT(rowB.massG, WithinRel(2 * kBlockG, 1e-9));
  CHECK_THAT(rowB.centerOfMass.x, WithinAbs(105.0, 1e-9));
  CHECK_THAT(am.bySource.at("measured"), WithinRel(kBlockG, 1e-9));
  // Two items over one occurrence add, they do not compound.
  t.asmDoc.AddMassItem(paint);
  CHECK_THAT(t.Weigh().massG, WithinRel(4 * kBlockG, 1e-9));
}

TEST_CASE("A sub-assembly's mass items come through each placement of it",
          "[mass][mass_budget][assembly]") {
  TwoBlocks t;
  AssemblyDocument corner;
  Occurrence inner;
  inner.partId = 1;
  inner.name = "Upright";
  inner.fixed = true;
  const uint64_t upright = corner.AddOccurrence(inner);
  MassItem brake = PointItem("Brake", 200.0, {0, 30, 0});
  corner.AddMassItem(brake);
  MassItem sensor = PointItem("Sensor", 10.0, {1, 2, 3});
  sensor.place = MassItem::Place::On;
  sensor.occurrence = {upright};
  corner.AddMassItem(sensor);
  AssemblyDocument car;
  Occurrence left;
  left.refKind = OccurrenceRef::Assembly;
  left.partId = 9;
  left.name = "Left";
  left.position = {0, 500, 0};
  left.fixed = true;
  car.AddOccurrence(left);
  Occurrence right = left;
  right.name = "Right";
  right.position = {0, -500, 0};
  right.mirror = true;
  car.AddOccurrence(right);
  const assembly::AssemblyResolver subs =
      [&](uint64_t id) -> const AssemblyDocument* {
    return id == 9 ? &corner : nullptr;
  };
  const assembly::AssemblyMass am =
      assembly::MassProperties(car, t.resolve, subs);
  REQUIRE(am.massKnown);
  CHECK_THAT(am.massG, WithinRel(2 * (kBlockG + 210.0), 1e-9));
  REQUIRE(am.items.size() == 4);
  // The left one as placed, the right one its mirror image about the car's
  // centre plane: the whole car is symmetric, so its centre is on y = 0.
  double yLeft = 0.0, yRight = 0.0;
  for (const assembly::ItemMass& im : am.items)
    if (im.name == "Brake")
      (im.path == "Left" ? yLeft : yRight) = im.centerOfMass.y;
  CHECK_THAT(yLeft, WithinAbs(530.0, 1e-9));
  CHECK_THAT(yRight, WithinAbs(-530.0, 1e-9));
  CHECK_THAT(am.centerOfMass.y, WithinAbs(0.0, 1e-9));
}

TEST_CASE("A mass item saves, loads and refuses what it cannot hold",
          "[mass][mass_budget][assembly][serialization]") {
  MassItem item = PointItem("Gearbox", 2500.0, {10, 20, 30});
  item.place = MassItem::Place::On;
  item.occurrence = {4, 17};
  item.frameId = 23;
  item.note = "planetary, from the supplier's sheet";
  item.basis = MassBasis::Datasheet;
  glm::dmat3 I(0.0);
  I[0][0] = 1e5;
  I[1][1] = 2e5;
  I[2][2] = 3e5;
  I[0][1] = I[1][0] = 50.0;
  item.inertiaGmm2 = I;
  item.id = 31;
  const MassItem back =
      DocumentIO::MassItemFromJson(DocumentIO::MassItemToJson(item));
  CHECK(back == item);
  MassItem spread;
  spread.id = 32;
  spread.name = "Paint";
  spread.massG = 300.0;
  spread.place = MassItem::Place::Spread;
  spread.spreadOver = {{1}, {2, 5}};
  CHECK(DocumentIO::MassItemFromJson(DocumentIO::MassItemToJson(spread)) ==
        spread);
  // Refused: an unknown key, an unknown basis, no mass, no place.
  nlohmann::json j = DocumentIO::MassItemToJson(item);
  j["colour"] = "red";
  CHECK_THROWS_WITH(DocumentIO::MassItemFromJson(j),
                    ContainsSubstring("unknown mass item key 'colour'"));
  j = DocumentIO::MassItemToJson(item);
  j["basis"] = "guess";
  CHECK_THROWS_WITH(DocumentIO::MassItemFromJson(j),
                    ContainsSubstring("unknown basis 'guess'"));
  j = DocumentIO::MassItemToJson(item);
  j["mass_g"] = 0.0;
  CHECK_THROWS_WITH(DocumentIO::MassItemFromJson(j),
                    ContainsSubstring("positive"));
  j = DocumentIO::MassItemToJson(spread);
  j["spread_over"] = nlohmann::json::array();
  CHECK_THROWS_WITH(DocumentIO::MassItemFromJson(j),
                    ContainsSubstring("spread_over"));
  MassItem bad = item;
  bad.inertiaGmm2->operator[](0)[1] = 7.0; // not symmetric
  CHECK_THAT(MassItemRefusal(bad), ContainsSubstring("symmetric"));
}

TEST_CASE("The mass items golden loads and weighs as its expect file says",
          "[mass][mass_budget][assembly][golden]") {
  namespace fs = std::filesystem;
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "vNEXT-mass-items.json";
  fs::path expectPath = golden;
  expectPath.replace_extension(".expect.json");
  nlohmann::json expect;
  std::ifstream(expectPath) >> expect;
  auto loaded = DocumentIO::LoadAssembly(golden.string());
  REQUIRE(loaded.has_value());
  const AssemblyDocument& a = **loaded;
  TwoBlocks t; // the two blocks the golden places, as parts 2 and 3
  const assembly::PartResolver resolve = [&](uint64_t id,
                                             uint64_t) -> const Document* {
    return id == 2 ? &t.a : id == 3 ? &t.b : nullptr;
  };
  const assembly::AssemblyMass am = assembly::MassProperties(a, resolve);
  REQUIRE(am.massKnown);
  REQUIRE(am.items.size() == expect.at("items").size());
  for (size_t k = 0; k < am.items.size(); k++) {
    const nlohmann::json& e = expect.at("items").at(k);
    const assembly::ItemMass& im = am.items[k];
    CHECK(im.id == e.at("id").get<uint64_t>());
    CHECK(im.name == e.at("name").get<std::string>());
    CHECK(im.place == e.at("place").get<std::string>());
    CHECK_THAT(im.massG, WithinRel(e.at("mass_g").get<double>(), 1e-12));
    if (e.contains("world_mm"))
      for (int i = 0; i < 3; i++)
        CHECK_THAT(im.centerOfMass[i],
                   WithinAbs(e.at("world_mm").at(i).get<double>(), 1e-9));
    if (e.contains("factor"))
      CHECK_THAT(im.factor, WithinRel(e.at("factor").get<double>(), 1e-9));
  }
}

TEST_CASE("Mass groups sum to the total, the nearest member taking a leaf",
          "[mass][mass_budget][assembly]") {
  TwoBlocks t;
  AssemblyDocument corner;
  Occurrence up;
  up.partId = 1;
  up.name = "Upright";
  up.fixed = true;
  const uint64_t upright = corner.AddOccurrence(up);
  Occurrence hub = up;
  hub.partId = 2;
  hub.name = "Hub";
  hub.position = {0, 0, 50};
  const uint64_t hubId = corner.AddOccurrence(hub);
  AssemblyDocument car;
  Occurrence left;
  left.refKind = OccurrenceRef::Assembly;
  left.partId = 9;
  left.name = "Left";
  left.fixed = true;
  const uint64_t leftId = car.AddOccurrence(left);
  Occurrence frame;
  frame.partId = 1;
  frame.name = "Frame";
  frame.position = {500, 0, 0};
  frame.fixed = true;
  const uint64_t frameId = car.AddOccurrence(frame);
  const uint64_t wiring =
      car.AddMassItem(PointItem("Wiring", 100.0, {250, 0, 0}));
  MassItem bolt = PointItem("Bolt", 10.0, {0, 0, 0});
  bolt.place = MassItem::Place::On;
  bolt.occurrence = {leftId, hubId};
  car.AddMassItem(bolt);
  const assembly::AssemblyResolver subs =
      [&](uint64_t id) -> const AssemblyDocument* {
    return id == 9 ? &corner : nullptr;
  };
  // The corner holds the left sub-assembly, the hub inside it is its own.
  std::vector<MassGroup> groups(2);
  groups[0].id = 100;
  groups[0].name = "corner";
  groups[0].members = {{{leftId}, 0}, {{}, wiring}};
  groups[1].id = 101;
  groups[1].name = "hub";
  groups[1].members = {{{leftId, hubId}, 0}};
  REQUIRE(MassGroupsRefusal(groups).empty());
  const assembly::AssemblyMass am =
      assembly::MassProperties(car, t.resolve, subs);
  REQUIRE(am.massKnown);
  const std::vector<assembly::MassShare> shares =
      assembly::GroupShares(am, groups);
  REQUIRE(shares.size() == 3);
  CHECK(shares[0].leaves == 1); // the upright: the hub is nearer its group
  CHECK_THAT(shares[0].massG, WithinRel(kBlockG + 100.0, 1e-9));
  CHECK(shares[1].leaves == 1);
  CHECK_THAT(shares[1].massG, WithinRel(kBlockG + 10.0, 1e-9)); // its bolt
  CHECK(shares[2].name == "ungrouped");
  CHECK(shares[2].leaves == 1); // the frame, unbudgeted
  CHECK_THAT(shares[2].massG, WithinRel(kBlockG, 1e-9));
  double sum = 0.0;
  for (const auto& sh : shares)
    sum += sh.massG;
  CHECK_THAT(sum, WithinRel(am.massG, 1e-12));
  // A selection: everything but the corner.
  const assembly::MassShare rest = assembly::ShareOf(
      am, "selection",
      [&](const std::vector<uint64_t>& c) {
        return !assembly::ChainUnder(c, {leftId});
      },
      [&](const assembly::ItemMass& im) {
        return im.on.empty() ? im.via.empty()
                             : !assembly::ChainUnder(im.on, {leftId});
      });
  CHECK_THAT(rest.massG, WithinRel(kBlockG + 100.0, 1e-9));
  CHECK_THAT(
      rest.centerOfMass.x,
      WithinRel((kBlockG * 505.0 + 100.0 * 250.0) / (kBlockG + 100.0), 1e-9));
  (void)frameId;
  // Held twice: refused.
  groups[1].members.push_back({{leftId}, 0});
  CHECK_THAT(MassGroupsRefusal(groups), ContainsSubstring("is in 'corner'"));
  groups[1].members.pop_back();
  groups[1].name = "corner";
  CHECK_THAT(MassGroupsRefusal(groups), ContainsSubstring("two mass groups"));
  groups[1].name = "ungrouped";
  CHECK_THAT(MassGroupsRefusal(groups), ContainsSubstring("ungrouped"));
}

TEST_CASE("The mass groups golden loads and weighs as its expect file says",
          "[mass][mass_budget][assembly][golden]") {
  namespace fs = std::filesystem;
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "vNEXT-mass-groups.json";
  fs::path expectPath = golden;
  expectPath.replace_extension(".expect.json");
  nlohmann::json expect;
  std::ifstream(expectPath) >> expect;
  auto loaded = DocumentIO::LoadAssembly(golden.string());
  REQUIRE(loaded.has_value());
  const AssemblyDocument& a = **loaded;
  TwoBlocks t;
  const assembly::PartResolver resolve = [&](uint64_t id,
                                             uint64_t) -> const Document* {
    return id == 2 ? &t.a : id == 3 ? &t.b : nullptr;
  };
  const assembly::AssemblyMass am = assembly::MassProperties(a, resolve);
  REQUIRE(am.massKnown);
  const auto shares = assembly::GroupShares(am, a.GetMassGroups());
  REQUIRE(shares.size() == expect.at("groups").size() + 1);
  for (size_t g = 0; g < expect.at("groups").size(); g++) {
    const nlohmann::json& e = expect.at("groups").at(g);
    CHECK(a.GetMassGroups()[g].id == e.at("id").get<uint64_t>());
    CHECK(shares[g].name == e.at("name").get<std::string>());
    CHECK(shares[g].leaves == e.at("leaves").get<int>());
    CHECK(shares[g].items == e.at("items").get<int>());
    CHECK_THAT(shares[g].massG, WithinRel(e.at("mass_g").get<double>(), 1e-9));
  }
  const nlohmann::json& u = expect.at("ungrouped");
  CHECK(shares.back().leaves == u.at("leaves").get<int>());
  CHECK(shares.back().items == u.at("items").get<int>());
  CHECK_THAT(shares.back().massG,
             WithinAbs(u.at("mass_g").get<double>(), 1e-9));
  // Saved and read back, the groups are the same.
  CHECK(DocumentIO::MassGroupsFromJson(DocumentIO::MassGroupsToJson(
            a.GetMassGroups())) == a.GetMassGroups());
}
