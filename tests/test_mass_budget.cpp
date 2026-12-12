// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// A design's mass budget (docs/inspect/README.md#a-parts-mass): what a
// whole part weighs and where each number came from. Each checked through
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
