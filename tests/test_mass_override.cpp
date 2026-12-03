// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// A body's mass override (docs/inspect/README.md#mass-overrides): what an
// envelope WEIGHS when its material's density does not say it. Checked by
// what it is for -- the mass a part reports, the centre of mass and the
// inertia built on it, the assembly's centre moving with it, a study's
// density -- through the same functions mass_properties, the BOM and FEM
// call.

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "cad/CADMaterials.h"
#include "core/AssemblySolve.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/MassProps.h"
#include "core/Occurrence.h"
#include "core/features/BooleanFeature.h"
#include "core/features/DerivedFeature.h"
#include "core/features/SplitFeature.h"
#include "core/fem/FemStudy.h"
#include "core/io/Serialization.h"

#include <cmath>
#include <limits>
#include <memory>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinRel;

namespace {

// A cube of side `s` at `pos`; returns its feature id.
uint64_t AddCube(Document& doc, const char* name, glm::dvec3 pos, double s,
                 const char* material = "") {
  doc.AddFeature(std::make_unique<BoxFeature>(name, pos, s, s, s));
  Feature* f = doc.GetFeature(doc.FeatureCount() - 1);
  f->SetMaterial(material);
  return f->GetId();
}

void Override(Document& doc, uint64_t id, MassOverride o) {
  doc.FindFeatureById(id)->SetMassOverride(o);
  REQUIRE(doc.Regenerate());
}

Measure::DocumentMass Weigh(const std::vector<Body>& bodies,
                            const std::string& occurrenceMaterial = {}) {
  std::string err;
  auto m = Measure::MassOfBodies(bodies, &err, occurrenceMaterial);
  INFO(err);
  REQUIRE(m.has_value());
  return *m;
}

MassOverride Mass(double g) { return MassOverride{{}, g}; }
MassOverride Density(double kgm3) { return MassOverride{kgm3, {}}; }

} // namespace

TEST_CASE("A mass override is what the body weighs, and its inertia scales "
          "with it",
          "[mass][materials]") {
  Document doc;
  // A 10 mm rubber cube that must weigh 500 g: an envelope.
  const uint64_t id = AddCube(doc, "Tyre", {0, 0, 0}, 10.0, "rubber");
  REQUIRE(doc.Regenerate());
  const double rubber = Weigh(doc.GetBodies()).massG;
  CHECK_THAT(rubber, WithinRel(1200.0 * 1000.0 * 1e-6, 1e-6));

  Override(doc, id, Mass(500.0));
  const Measure::DocumentMass m = Weigh(doc.GetBodies());
  REQUIRE(m.massKnown);
  REQUIRE(m.bodies.size() == 1);
  const Measure::BodyMass& bm = m.bodies.front();
  CHECK(bm.massSource == "mass_override");
  CHECK(bm.material == "rubber"); // the material is still what it IS
  CHECK(bm.massG == 500.0);       // exactly the mass asked
  CHECK_THAT(m.massG, WithinRel(500.0, 1e-12));
  CHECK(m.overridden == std::vector<std::string>{"Tyre"});
  // Spread evenly: a cube's I = m s^2 / 6 about its centre.
  CHECK_THAT(bm.inertiaGmm2[0][0], WithinRel(500.0 * 100.0 / 6.0, 1e-6));
  CHECK_THAT(m.inertiaGmm2[2][2], WithinRel(500.0 * 100.0 / 6.0, 1e-6));
  // The effective density is the one a study reads.
  CHECK_THAT(bm.density, WithinRel(500.0 / (1000.0 * 1e-6), 1e-9));

  SECTION("clearing it returns to the material, through the cache") {
    Override(doc, id, {});
    const Measure::DocumentMass back = Weigh(doc.GetBodies());
    CHECK(back.bodies.front().massSource == "material");
    CHECK(back.overridden.empty());
    CHECK_THAT(back.massG, WithinRel(rubber, 1e-12));
  }
  SECTION("a density override replaces the material's density") {
    Override(doc, id, Density(400.0));
    const Measure::DocumentMass d = Weigh(doc.GetBodies());
    CHECK(d.bodies.front().massSource == "density_override");
    CHECK_THAT(d.massG, WithinRel(400.0 * 1000.0 * 1e-6, 1e-9));
  }
  SECTION("it wins over an occurrence's material") {
    const Measure::DocumentMass occ = Weigh(doc.GetBodies(), "steel");
    CHECK(occ.bodies.front().material == "steel");
    CHECK_THAT(occ.massG, WithinRel(500.0, 1e-12));
  }
  SECTION("an override weighs a body with no material") {
    doc.FindFeatureById(id)->SetMaterial("");
    REQUIRE(doc.Regenerate());
    const Measure::DocumentMass bare = Weigh(doc.GetBodies());
    CHECK(bare.massKnown);
    CHECK_THAT(bare.massG, WithinRel(500.0, 1e-12));
  }
}

TEST_CASE("A part's centre of mass moves to the overridden body",
          "[mass][materials]") {
  Document doc;
  AddCube(doc, "Steel", {0, 0, 0}, 10.0, "steel");              // centre x 5
  const uint64_t env = AddCube(doc, "Cells", {100, 0, 0}, 10.0, // centre 105
                               "aluminum_6061_t6");
  REQUIRE(doc.Regenerate());
  const double steel = 7850.0 * 1000.0 * 1e-6;
  Override(doc, env, Mass(70.0));
  const Measure::DocumentMass m = Weigh(doc.GetBodies());
  REQUIRE(m.massKnown);
  CHECK_THAT(m.massG, WithinRel(steel + 70.0, 1e-9));
  CHECK_THAT(m.centerOfMass.x,
             WithinRel((steel * 5.0 + 70.0 * 105.0) / (steel + 70.0), 1e-9));
}

TEST_CASE("A density continues through a re-owning feature, and a mass "
          "follows its body",
          "[mass][materials][boolean]") {
  Document doc;
  const uint64_t a = AddCube(doc, "A", {0, 0, 0}, 10.0, "carbon_fibre");
  const uint64_t b = AddCube(doc, "B", {5, 0, 0}, 10.0);
  doc.AddFeature(std::make_unique<BooleanFeature>("U", a, b, BooleanOp::Union));
  const uint64_t u = doc.GetFeature(doc.FeatureCount() - 1)->GetId();
  REQUIRE(doc.Regenerate());
  REQUIRE(doc.GetBodies().size() == 1);
  const double volume = doc.GetBodies().front().shape.Volume();

  SECTION("density: set after the Boolean exists, which is a cache hit") {
    Override(doc, a, Density(400.0));
    const Measure::DocumentMass m = Weigh(doc.GetBodies());
    CHECK(m.bodies.front().massSource == "density_override");
    CHECK_THAT(m.massG, WithinRel(400.0 * volume * 1e-6, 1e-9));
  }
  SECTION("mass: the Boolean makes its target over, which keeps its 9 kg") {
    // A bought motor drilled for its mounts still weighs its catalogue mass.
    Override(doc, a, Mass(9000.0));
    const Measure::DocumentMass m = Weigh(doc.GetBodies());
    CHECK(m.bodies.front().massSource == "mass_override");
    CHECK_THAT(m.massG, WithinRel(9000.0, 1e-12));
  }
  SECTION("the re-owning feature's own override wins") {
    Override(doc, a, Density(400.0));
    Override(doc, u, Mass(123.0));
    CHECK_THAT(Weigh(doc.GetBodies()).massG, WithinRel(123.0, 1e-12));
  }
}

TEST_CASE("A Derived copy carries its source body's override",
          "[mass][materials][derived]") {
  Document source;
  const uint64_t id = AddCube(source, "Tyre", {0, 0, 0}, 10.0, "rubber");
  REQUIRE(source.Regenerate());
  Override(source, id, Mass(9000.0));

  Document host;
  auto d = std::make_unique<DerivedFeature>("Tyre copy", 7);
  d->sourceName = "Tyre";
  d->reference = false;
  REQUIRE(derived::TakeSnapshot(*d, source, host).empty());
  REQUIRE(d->snapshot.size() == 1);
  CHECK(d->snapshot.front().massOverride == Mass(9000.0));
  host.AddFeature(std::move(d));
  REQUIRE(host.Regenerate());
  CHECK_THAT(Weigh(host.GetBodies()).massG, WithinRel(9000.0, 1e-12));

  // Through the writer and back, the snapshot and all.
  const nlohmann::json j = DocumentIO::FeatureToJson(*host.GetFeature(0));
  REQUIRE(j.at("snapshot").at("bodies").at(0).contains("mass_override"));
  auto back = DocumentIO::FeatureFromJson(j);
  const auto* copy = dynamic_cast<const DerivedFeature*>(back.get());
  REQUIRE(copy != nullptr);
  CHECK(copy->snapshot.front().massOverride == Mass(9000.0));

  SECTION("its own override wins over the source's") {
    Override(host, host.GetFeature(0)->GetId(), Density(100.0));
    CHECK_THAT(Weigh(host.GetBodies()).massG,
               WithinRel(100.0 * 1000.0 * 1e-6, 1e-9));
  }
}

TEST_CASE("A mass override round-trips, and a bad one is refused naming why",
          "[mass][materials][serialization]") {
  BoxFeature box("Panel", {0, 0, 0}, 10, 10, 1);
  box.SetMassOverride(Density(1450.0));
  nlohmann::json j = DocumentIO::FeatureToJson(box);
  CHECK(j.at("mass_override") == nlohmann::json{{"density_kg_m3", 1450.0}});
  CHECK(DocumentIO::FeatureFromJson(j)->GetMassOverride() == Density(1450.0));
  // None is not written.
  box.SetMassOverride({});
  CHECK_FALSE(DocumentIO::FeatureToJson(box).contains("mass_override"));

  CHECK_THROWS_WITH(box.SetMassOverride(MassOverride{1000.0, 5.0}),
                    ContainsSubstring("not both"));
  CHECK_THROWS_WITH(box.SetMassOverride(Mass(-1.0)),
                    ContainsSubstring("positive"));
  CHECK_THROWS_WITH(
      box.SetMassOverride(Density(std::numeric_limits<double>::quiet_NaN())),
      ContainsSubstring("positive"));
  CHECK(box.GetMassOverride() == MassOverride{}); // a refusal changed nothing

  j["mass_override"] = {{"density", 1000.0}};
  CHECK_THROWS_WITH(DocumentIO::FeatureFromJson(j),
                    ContainsSubstring("density"));
  j["mass_override"] = nlohmann::json::object();
  CHECK_THROWS_WITH(DocumentIO::FeatureFromJson(j),
                    ContainsSubstring("neither"));
}

TEST_CASE("An assembly's centre of mass and total follow an override",
          "[mass][assembly]") {
  // One steel part, and one envelope part weighing 9 kg.
  Document steel;
  AddCube(steel, "Block", {0, 0, 0}, 10.0, "steel");
  REQUIRE(steel.Regenerate());
  Document tyre;
  const uint64_t t = AddCube(tyre, "Tyre", {0, 0, 0}, 10.0, "rubber");
  REQUIRE(tyre.Regenerate());
  const assembly::PartResolver resolve = [&](uint64_t id, uint64_t) {
    return id == 1 ? &steel : &tyre;
  };
  AssemblyDocument asmDoc;
  Occurrence a;
  a.partId = 1;
  a.fixed = true;
  asmDoc.AddOccurrence(a); // centre x 5
  Occurrence b;
  b.partId = 2;
  b.position = {100, 0, 0};
  asmDoc.AddOccurrence(b); // centre x 105

  const double ms = 7850.0 * 1e-3, mr = 1200.0 * 1e-3;
  const assembly::AssemblyMass before =
      assembly::MassProperties(asmDoc, resolve);
  REQUIRE(before.massKnown);
  CHECK_THAT(before.centerOfMass.x,
             WithinRel((ms * 5 + mr * 105) / (ms + mr), 1e-9));
  CHECK(before.overridden.empty());

  Override(tyre, t, Mass(9000.0));
  const assembly::AssemblyMass after =
      assembly::MassProperties(asmDoc, resolve);
  REQUIRE(after.massKnown);
  CHECK_THAT(after.massG, WithinRel(ms + 9000.0, 1e-9));
  CHECK_THAT(after.centerOfMass.x,
             WithinRel((ms * 5 + 9000.0 * 105) / (ms + 9000.0), 1e-9));
  REQUIRE(after.overridden.size() == 1);
  CHECK_THAT(after.overridden.front(), ContainsSubstring("Tyre"));
  REQUIRE(after.occurrences.size() == 2);
  CHECK(after.occurrences[1].overridden == std::vector<std::string>{"Tyre"});
}

TEST_CASE("A study weighs a body by its override's density", "[mass][fem]") {
  Document doc;
  const uint64_t id = AddCube(doc, "Panel", {0, 0, 0}, 10.0, "carbon_fibre");
  REQUIRE(doc.Regenerate());
  fem::Study study;
  const Body& before = doc.GetBodies().front();
  CHECK(fem::StudyMaterialRow(study, before).density ==
        fem::StudyMaterialRow(study, before.material).density);
  Override(doc, id, Mass(2.0)); // 1000 mm^3 at 2 g: 2000 kg/m^3
  const Body& body = doc.GetBodies().front();
  const auto row = fem::StudyMaterialRow(study, body);
  CHECK_THAT(row.density, WithinRel(2000.0, 1e-6));
  // Its stiffness is still the material's.
  CHECK(row.youngGPa == fem::StudyMaterialRow(study, body.material).youngGPa);
}

// A Split shares a body's mass among its pieces by volume
// (docs/inspect/README.md#mass-overrides): two halves of a 9 kg tyre, not
// two 9 kg halves.
TEST_CASE("A Split shares a mass override by volume", "[mass][split]") {
  Document doc;
  const uint64_t a = AddCube(doc, "Tyre", {0, 0, 0}, 10.0, "rubber");
  REQUIRE(doc.Regenerate());
  glm::dvec3 lo, hi;
  doc.GetBodies().front().shape.GetBoundingBox(lo, hi, true);
  auto sp = std::make_unique<SplitFeature>("Split", a);
  sp->knife = SplitKnifeKind::Plane;
  sp->basePlane = PlaneType::XY;
  sp->offset = lo.z + 0.25 * (hi.z - lo.z); // a quarter and three quarters
  doc.AddFeature(std::move(sp));
  Override(doc, a, Mass(9000.0));
  REQUIRE(doc.GetBodies().size() == 2);
  const Measure::DocumentMass m = Weigh(doc.GetBodies());
  REQUIRE(m.massKnown);
  CHECK_THAT(m.massG, WithinRel(9000.0, 1e-9));
  double small = std::min(m.bodies[0].massG, m.bodies[1].massG);
  CHECK_THAT(small, WithinRel(2250.0, 1e-6));
  CHECK(m.bodies[0].massSource == "mass_override");
}
