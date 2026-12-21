// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "cad/CADMaterials.h"
#ifdef HAVE_CAM
#include "core/cam/CamFeeds.h"
#endif
#include "core/tube/Rules.h"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include <string>

using CADMaterials::MaterialLibrary;
using CADMaterials::MaterialProperties;
using CADMaterials::MaterialType;
using CADMaterials::PatternAxis;
using CADMaterials::SurfacePattern;
using Catch::Matchers::ContainsSubstring;

// Which materials carry which procedural figure. Everything not named here is
// Flat — every metal, plastic and ceramic, and MDF, which is a wood product
// but genuinely near-uniform.
static bool IsGrainWood(MaterialType t) {
  return t == MaterialType::WOOD_OAK || t == MaterialType::WOOD_PINE ||
         t == MaterialType::WOOD_WALNUT || t == MaterialType::WOOD_MAPLE ||
         t == MaterialType::WOOD_BEECH;
}
static bool IsPlywood(MaterialType t) {
  return t == MaterialType::PLYWOOD_BIRCH || t == MaterialType::PLYWOOD_PINE;
}
// Woven composites. Carbon is the only one today; fibreglass and Kevlar would
// join it as more parameter sets for the SAME pattern, which is the property
// that keeps the pattern count from tracking the material count.
static bool IsWeave(MaterialType t) { return t == MaterialType::CARBON_FIBRE; }

TEST_CASE("Slug round-trips for every assignable material", "[materials]") {
  // MaterialTypeFromString(Slug(t)) == t for all assignable types: a mismatch
  // means a
  // saved file's material token would resolve to the wrong (or default)
  // material on load.
  for (MaterialType t : MaterialLibrary::AllTypes()) {
    const std::string slug = MaterialLibrary::Slug(t);
    CHECK(!slug.empty());
    CHECK(MaterialLibrary::MaterialTypeFromString(slug) == t);
  }
}

TEST_CASE("Slugs are unique", "[materials]") {
  std::set<std::string> seen;
  for (MaterialType t : MaterialLibrary::AllTypes()) {
    const std::string slug = MaterialLibrary::Slug(t);
    CHECK(seen.insert(slug).second); // false if a duplicate slug was inserted
  }
}

TEST_CASE("Wood serialization tokens are stable", "[materials]") {
  // These slugs live in saved project files; renaming one silently breaks every
  // file that referenced it. Pin them explicitly.
  CHECK(MaterialLibrary::MaterialTypeFromString("wood_oak") ==
        MaterialType::WOOD_OAK);
  CHECK(MaterialLibrary::MaterialTypeFromString("wood_pine") ==
        MaterialType::WOOD_PINE);
  CHECK(MaterialLibrary::MaterialTypeFromString("wood_walnut") ==
        MaterialType::WOOD_WALNUT);
  CHECK(MaterialLibrary::MaterialTypeFromString("wood_maple") ==
        MaterialType::WOOD_MAPLE);
  CHECK(MaterialLibrary::MaterialTypeFromString("wood_beech") ==
        MaterialType::WOOD_BEECH);
  CHECK(MaterialLibrary::MaterialTypeFromString("plywood_birch") ==
        MaterialType::PLYWOOD_BIRCH);
  CHECK(MaterialLibrary::MaterialTypeFromString("plywood_pine") ==
        MaterialType::PLYWOOD_PINE);
  CHECK(MaterialLibrary::MaterialTypeFromString("mdf") == MaterialType::MDF);
}

TEST_CASE("The empty slug means default; an unknown one is refused",
          "[materials]") {
  // Empty is legal and is what set_material material="" writes.
  CHECK(MaterialLibrary::MaterialTypeFromString("") == MaterialType::DEFAULT);
  CHECK(MaterialLibrary::Slug(MaterialType::DEFAULT).empty());

  // Anything else unrecognised is REFUSED, not substituted. Returning DEFAULT
  // here meant an aluminium appearance carrying density 0: a document naming a
  // material this build lacks looked like machined aluminium while honestly
  // reporting no mass, and every material added made one more slug for an
  // older build to swallow.
  CHECK_THROWS(MaterialLibrary::MaterialTypeFromString("not_a_material"));
  // The refusal names what IS accepted (the describe/material_slugs set).
  CHECK(MaterialLibrary::SlugList().find("carbon_fibre") != std::string::npos);

  // ... and the non-throwing form reports it instead, for the draw-time
  // consumers that must not take a frame down.
  MaterialType out = MaterialType::STEEL;
  CHECK_FALSE(
      MaterialLibrary::TryMaterialTypeFromString("not_a_material", out));
  CHECK(MaterialLibrary::GetMaterialOrDefault("not_a_material").density ==
        0.0f);
}

TEST_CASE("New wood materials are enumerated for the UI", "[materials]") {
  const auto& all = MaterialLibrary::AllTypes();
  auto has = [&](MaterialType t) {
    return std::find(all.begin(), all.end(), t) != all.end();
  };
  CHECK(has(MaterialType::WOOD_OAK));
  CHECK(has(MaterialType::WOOD_WALNUT));
  CHECK(has(MaterialType::PLYWOOD_BIRCH));
  CHECK(has(MaterialType::MDF));
}

TEST_CASE("Every material carries exactly the pattern it should",
          "[materials]") {
  // The shader keys the figure off MaterialProperties::pattern; if a metal
  // accidentally carried one it would render grain, and if a wood carried
  // Flat it would render blank. Assert the exact partition, and that a
  // pattern implies usable params.
  for (MaterialType t : MaterialLibrary::AllTypes()) {
    const MaterialProperties& m = MaterialLibrary::GetMaterial(t);
    if (IsGrainWood(t)) {
      CHECK(m.pattern == SurfacePattern::Wood);
    } else if (IsPlywood(t)) {
      CHECK(m.pattern == SurfacePattern::Plywood);
    } else if (IsWeave(t)) {
      CHECK(m.pattern == SurfacePattern::Weave);
    } else {
      CHECK(m.pattern == SurfacePattern::Flat); // MDF, and everything else
    }

    if (m.pattern != SurfacePattern::Flat) {
      // A pattern with no scale would collapse the figure to a constant.
      CHECK(m.patternScale > 0.0f);
      CHECK(m.patternContrast > 0.0f);
      CHECK(m.patternContrast <= 1.0f);
    } else {
      CHECK(m.patternScale == 0.0f);
      CHECK(m.patternContrast == 0.0f);
    }
  }
}

TEST_CASE("Carbon fibre is told from black plastic by more than gloss",
          "[materials]") {
  // The two are within 0.02 of each other on every albedo channel, so before
  // the weave the only thing separating them on screen was roughness — and
  // getting them confused costs a third of an airframe's structural mass.
  const MaterialProperties& cf =
      MaterialLibrary::GetMaterial(MaterialType::CARBON_FIBRE);
  const MaterialProperties& pb =
      MaterialLibrary::GetMaterial(MaterialType::PLASTIC_BLACK);
  CHECK(glm::length(cf.baseColor - pb.baseColor) < 0.05f);
  CHECK(cf.pattern == SurfacePattern::Weave);
  CHECK(pb.pattern == SurfacePattern::Flat);
  CHECK(cf.density > pb.density * 1.4f);
}

TEST_CASE("PETG is a material of its own, heavier than generic plastic",
          "[materials]") {
  // A printed part in PETG weighed as generic plastic reads a fifth light,
  // and FEM wants the filament's own modulus.
  CHECK(MaterialLibrary::MaterialTypeFromString("petg") == MaterialType::PETG);
  CHECK(MaterialLibrary::Slug(MaterialType::PETG) == "petg");
  const MaterialProperties& petg =
      MaterialLibrary::GetMaterial(MaterialType::PETG);
  CHECK(petg.density == 1270.0f);
  CHECK(petg.density >
        MaterialLibrary::GetMaterial(MaterialType::PLASTIC_WHITE).density);
  CHECK(petg.youngGPa > 2.0f);
  CHECK(petg.yieldMPa > 0.0f);
  CHECK(petg.metallic == 0.0f);
}

TEST_CASE("TPU is a material of its own: an elastomer, with no yield",
          "[materials]") {
  // A printed gasket weighed and studied as rubber or plastic reads the
  // wrong stiffness by orders of magnitude: TPU 95A's modulus is 7.8 MPa,
  // three hundred times under PLA's.
  CHECK(MaterialLibrary::MaterialTypeFromString("tpu") == MaterialType::TPU);
  CHECK(MaterialLibrary::Slug(MaterialType::TPU) == "tpu");
  const MaterialProperties& tpu =
      MaterialLibrary::GetMaterial(MaterialType::TPU);
  CHECK(tpu.density == 1220.0f);
  CHECK(tpu.youngGPa > 0.0f);
  CHECK(tpu.youngGPa <
        MaterialLibrary::GetMaterial(MaterialType::PLA).youngGPa / 100.0f);
  // No yield: a study reports its stress without a factor of safety.
  CHECK(tpu.yieldMPa == 0.0f);
  CHECK(tpu.metallic == 0.0f);
}

TEST_CASE("PLA is a material of its own, with its datasheet's numbers",
          "[materials]") {
  CHECK(MaterialLibrary::MaterialTypeFromString("pla") == MaterialType::PLA);
  CHECK(MaterialLibrary::Slug(MaterialType::PLA) == "pla");
  const MaterialProperties& pla =
      MaterialLibrary::GetMaterial(MaterialType::PLA);
  CHECK(pla.density == 1240.0f);
  CHECK(pla.youngGPa > 2.0f);
  CHECK(pla.yieldMPa > 0.0f);
  CHECK(glm::length(
            pla.baseColor -
            MaterialLibrary::GetMaterial(MaterialType::PETG).baseColor) > 0.1f);
}

TEST_CASE("A pattern's axis comes from the part's local extent",
          "[materials]") {
  // The rule the raster and ray-traced paths BOTH call now. They used to keep
  // a copy each, and the copies disagreed about which frame to measure in, so
  // a rotated occurrence's grain ran one way in the viewport and another in a
  // still. Nothing tested either copy.
  const glm::vec3 board(400.0f, 80.0f, 18.0f); // long, wide, thin

  // Solid wood runs along the board's length.
  CHECK(PatternAxis(SurfacePattern::Wood, board) == 0);
  CHECK(PatternAxis(SurfacePattern::Wood, glm::vec3(18, 400, 80)) == 1);
  CHECK(PatternAxis(SurfacePattern::Wood, glm::vec3(80, 18, 400)) == 2);

  // Sheet patterns run across the thickness — the sheet normal.
  CHECK(PatternAxis(SurfacePattern::Plywood, board) == 2);
  CHECK(PatternAxis(SurfacePattern::Weave, board) == 2);
  CHECK(PatternAxis(SurfacePattern::Weave, glm::vec3(2, 300, 300)) == 0);

  // A cube is degenerate but must still be deterministic, not uninitialised.
  CHECK(PatternAxis(SurfacePattern::Wood, glm::vec3(10.0f)) == 0);
  CHECK(PatternAxis(SurfacePattern::Weave, glm::vec3(10.0f)) == 0);
}

TEST_CASE("A brushing's axis comes from the part's local extent",
          "[materials]") {
  using CADMaterials::BrushAxis;
  using CADMaterials::BrushMode;
  const glm::vec3 plate(400.0f, 80.0f, 2.0f), shaft(20.0f, 20.0f, 300.0f),
      disc(5.0f, 200.0f, 200.0f), cube(10.0f);
  // Strokes run the length of a sheet or a bar.
  CHECK(BrushAxis(BrushMode::Linear, plate) == 0);
  CHECK(BrushAxis(BrushMode::Linear, shaft) == 2);
  // Turning runs round a shaft's length and a disc's thickness; a cube's is
  // Z, and a mesh's rounding does not change that.
  CHECK(BrushAxis(BrushMode::Circular, shaft) == 2);
  CHECK(BrushAxis(BrushMode::Circular, disc) == 0);
  CHECK(BrushAxis(BrushMode::Circular, cube) == 2);
  CHECK(BrushAxis(BrushMode::Circular, {10.00001f, 10.0f, 9.99999f}) == 2);

  CHECK(CADMaterials::BrushModeFromString("linear") == BrushMode::Linear);
  CHECK(CADMaterials::BrushModeFromString("circular") == BrushMode::Circular);
  CHECK_THROWS_WITH(CADMaterials::BrushModeFromString("radial"),
                    ContainsSubstring("linear") &&
                        ContainsSubstring("circular"));
}

TEST_CASE("A finish becomes one row for the shaders", "[materials]") {
  CADMaterials::Finish f;
  const glm::vec3 lo(-10.0f, -10.0f, 0.0f), hi(10.0f, 10.0f, 100.0f);
  // Nothing set is row zero, whatever the axis says.
  f.brushAxis = glm::vec3(1, 0, 0);
  CHECK(CADMaterials::RowOf(f, lo, hi).params == glm::vec4(0.0f));
  CHECK(CADMaterials::RowOf(f, lo, hi).axis == glm::vec4(0.0f));

  f.brushAxis.reset();
  f.anisotropy = 0.5f;
  f.brush = CADMaterials::BrushMode::Circular;
  CADMaterials::FinishRow row = CADMaterials::RowOf(f, lo, hi);
  CHECK(row.params == glm::vec4(0.5f, 1.0f, 0.0f, 0.0f));
  CHECK(glm::vec3(row.axis) == glm::vec3(0, 0, 1));
  CHECK(glm::vec3(row.centre) == glm::vec3(0, 0, 50));
  // It fades out well inside the shaft's radius.
  CHECK(row.axis.w > 0.0f);
  CHECK(row.axis.w < 1.0f);
  // An axis given is used, as a direction.
  f.brushAxis = glm::vec3(0, 3, 0);
  CHECK(glm::vec3(CADMaterials::RowOf(f, lo, hi).axis) == glm::vec3(0, 1, 0));
}

TEST_CASE("Two materials have a finish of their own, and no other",
          "[materials]") {
  // Brushing and lacquer are what is done to a part, so a row carries one
  // only where the stock comes that way.
  for (const MaterialType t : MaterialLibrary::AllTypes()) {
    const MaterialProperties& m = MaterialLibrary::GetMaterial(t);
    INFO(MaterialLibrary::Slug(t));
    CHECK((m.finish.anisotropy > 0.0f) == (t == MaterialType::STAINLESS_STEEL));
    CHECK((m.finish.clearcoat > 0.0f) == (t == MaterialType::CARBON_FIBRE));
  }
}

TEST_CASE("Wood materials are physically usable", "[materials]") {
  // Non-metallic, in-gamut base color, and a real density (so mass_properties
  // reports a mass) plus stiffness (so an FEM study runs rather than erroring).
  const MaterialType woods[] = {
      MaterialType::WOOD_OAK,     MaterialType::WOOD_PINE,
      MaterialType::WOOD_WALNUT,  MaterialType::PLYWOOD_BIRCH,
      MaterialType::PLYWOOD_PINE, MaterialType::MDF};
  for (MaterialType t : woods) {
    const MaterialProperties& m = MaterialLibrary::GetMaterial(t);
    CHECK(m.metallic == 0.0f);
    for (int c = 0; c < 3; c++) {
      CHECK(m.baseColor[c] >= 0.0f);
      CHECK(m.baseColor[c] <= 1.0f);
    }
    CHECK(m.density > 0.0f);  // air-dry wood/board density
    CHECK(m.youngGPa > 0.0f); // representative along-grain modulus (isotropic)
    CHECK(m.poisson > 0.0f);
    CHECK(m.poisson < 0.5f); // physically valid Poisson ratio
  }
}

TEST_CASE("Glass and clear polycarbonate, and nothing else, transmit light",
          "[materials]") {
  // The still refracts through a transmissive body and the viewport draws it
  // see-through (docs/rendering/materials.md#glass). A metal that picked up a
  // transmission by accident would vanish from every render, so the
  // partition is exact.
  for (MaterialType t : MaterialLibrary::AllTypes()) {
    const MaterialProperties& m = MaterialLibrary::GetMaterial(t);
    if (t == MaterialType::GLASS || t == MaterialType::POLYCARBONATE) {
      CHECK(m.transmission > 0.0f);
      CHECK(m.ior > 1.0f);
      CHECK(CADMaterials::ViewportAlpha(m) < 1.0f);
    } else {
      CHECK(m.transmission == 0.0f);
      CHECK(CADMaterials::ViewportAlpha(m) == 1.0f);
    }
  }
}

TEST_CASE("A grade is its own row and prints as the grade",
          "[materials][drawing]") {
  // What a drawing orders: the parts list and the title block print the
  // grade, and a generic row its name, which says no grade was chosen.
  CHECK(MaterialLibrary::GradeOf("aluminum_6061_t6") == "6061-T6");
  CHECK(MaterialLibrary::GradeOf("aluminum_6082_t6") == "6082-T6");
  CHECK(MaterialLibrary::GradeOf("steel") == "STEEL");
  CHECK(MaterialLibrary::GradeOf("petg") == "PETG");
  CHECK(MaterialLibrary::GradeOf("").empty());
  // A grade carries its specification's minimum yield, and the two grades
  // share a density and a look.
  const MaterialProperties& g6082 =
      MaterialLibrary::GetMaterial(MaterialType::ALUMINUM_6082_T6);
  const MaterialProperties& g6061 =
      MaterialLibrary::GetMaterial(MaterialType::ALUMINUM_6061_T6);
  CHECK(g6082.yieldMPa == 240.0);
  CHECK(g6082.density == g6061.density);
  CHECK(g6082.baseColor == g6061.baseColor);
  // There is no generic aluminium: its conductivity and yield depend on the
  // alloy, so a document naming one is refused, naming the grades.
  MaterialType t{};
  CHECK_FALSE(MaterialLibrary::TryMaterialTypeFromString("aluminum", t));
  try {
    (void)MaterialLibrary::MaterialTypeFromString("aluminum");
    FAIL("generic aluminum accepted");
  } catch (const std::runtime_error& e) {
    CHECK(std::string(e.what()).find("aluminum_6061_t6") != std::string::npos);
  }
  // A consumer that knows only families (CAM's chiploads) reads it as
  // aluminium; every other slug is its own family.
  CHECK(MaterialLibrary::FamilySlug("aluminum_6061_t6") == "aluminum");
  CHECK(MaterialLibrary::FamilySlug("petg") == "petg");
}

// The building materials (v165): a house's mass and parts list mean
// something only when each has a density, and CAM says by name that no
// router cuts them rather than reading them as no material.
TEST_CASE("Building materials have a density, a look and a cut class",
          "[materials]") {
  using MT = MaterialType;
  const struct {
    MT type;
    const char* slug;
    double lo, hi; // the handbook range the density sits in, kg/m3
    bool stiff;    // carries a modulus for FEM
  } rows[] = {
      {MT::BRICK, "brick", 1800, 1900, true},
      {MT::ROOF_TILE, "roof_tile", 2100, 2400, true},
      {MT::PLASTER, "plaster", 1000, 1300, true},
      {MT::ROOFING_FELT, "roofing_felt", 1050, 1150, false},
      {MT::RENDER, "render", 1800, 2000, true},
      {MT::SOIL, "soil", 1500, 1800, false},
  };
  for (const auto& r : rows) {
    INFO(r.slug);
    CHECK(MaterialLibrary::Slug(r.type) == r.slug);
    CHECK(MaterialLibrary::MaterialTypeFromString(r.slug) == r.type);
    const MaterialProperties& m = MaterialLibrary::GetMaterial(r.type);
    CHECK(m.density >= r.lo);
    CHECK(m.density <= r.hi);
    CHECK(m.metallic == 0.0f);
    CHECK(m.roughness >= 0.7f); // matte, every one
    CHECK(m.pattern == SurfacePattern::Flat);
    CHECK((m.youngGPa > 0.0) == r.stiff);
    CHECK(m.yieldMPa == 0.0); // brittle or not a solid: no factor of safety
#ifdef HAVE_CAM // the feed table is CAM's; -DENABLE_CAM=OFF does not link it
    CHECK(cam::CutClassOf(r.slug) == cam::CutClass::NotCut);
    CHECK_FALSE(cam::BandFor(cam::CutClassOf(r.slug), 6.0).known);
#endif
  }
  // Brick reads red-brown, plaster pale, felt near black.
  const glm::vec3 brick = MaterialLibrary::GetMaterial(MT::BRICK).baseColor;
  CHECK(brick.r > brick.g);
  CHECK(brick.g > brick.b);
  CHECK(MaterialLibrary::GetMaterial(MT::PLASTER).baseColor.g > 0.6f);
  CHECK(MaterialLibrary::GetMaterial(MT::ROOFING_FELT).baseColor.r < 0.05f);
}

TEST_CASE("5052-H32 carries MIL-HDBK-5J's numbers", "[materials]") {
  const MaterialProperties& a =
      MaterialLibrary::GetMaterialOrDefault("aluminum_5052_h32");
  CHECK(MaterialLibrary::GradeOf("aluminum_5052_h32") == "5052-H32");
  CHECK(MaterialLibrary::FamilySlug("aluminum_5052_h32") == "aluminum");
  CHECK(std::abs(a.density - 0.097 * 27679.9) < 0.5);
  CHECK(std::abs(a.yieldMPa - 151.7) < 0.1);
  CHECK(std::abs(a.youngGPa - 69.6) < 0.05);
  CHECK(ElasticDataRefusal(a).empty());
}

TEST_CASE("7075-T6, polycarbonate and FR4 carry their datasheets' numbers",
          "[materials]") {
  const MaterialProperties& a =
      MaterialLibrary::GetMaterial(MaterialType::ALUMINUM_7075_T6);
  CHECK(MaterialLibrary::GradeOf("aluminum_7075_t6") == "7075-T6");
  CHECK(MaterialLibrary::FamilySlug("aluminum_7075_t6") == "aluminum");
  CHECK(a.density == 2800.0);
  CHECK(a.yieldMPa == 460.0);
  CHECK(a.youngGPa == 72.0);
  CHECK(ElasticDataRefusal(a).empty());

  const MaterialProperties& pc =
      MaterialLibrary::GetMaterial(MaterialType::POLYCARBONATE);
  CHECK(pc.density == 1200.0);
  CHECK(std::abs(pc.youngGPa - 2.344) < 1e-3);
  CHECK(std::abs(pc.yieldMPa - 62.05) < 0.01);
  CHECK(pc.transmission > 0.0f);
  CHECK(ElasticDataRefusal(pc).empty());

  // FR4 weighs as itself, and a study of it is refused: no Poisson's ratio
  // is published for the laminate.
  const MaterialProperties& fr4 =
      MaterialLibrary::GetMaterial(MaterialType::FR4);
  CHECK(fr4.density == 1900.0);
  CHECK_FALSE(ElasticDataRefusal(fr4).empty());
  // EPP foam weighs as a 45 g/l foam, and a study of it is refused: a foam
  // crushes, and the row carries no stiffness.
  const MaterialProperties& epp =
      MaterialLibrary::GetMaterial(MaterialType::EPP_FOAM);
  CHECK(epp.density == 45.0);
  CHECK_FALSE(ElasticDataRefusal(epp).empty());
  for (const char* slug :
       {"aluminum_7075_t6", "polycarbonate", "fr4", "epp_foam"}) {
    MaterialType t{};
    CHECK(MaterialLibrary::TryMaterialTypeFromString(slug, t));
    CHECK(MaterialLibrary::Slug(t) == slug);
  }
}

// MatWeb's "AISI 4130 Steel, normalized at 870 C" (ASM data), as cited in
// CADMaterials.cpp; a steel to CAM and the tube table.
TEST_CASE("AISI 4130 normalized is a steel, a tube material, and cited "
          "values",
          "[materials][tube]") {
  const auto& m =
      MaterialLibrary::GetMaterialOrDefault("steel_4130_normalized");
  CHECK(m.density == 7850.0);
  CHECK(m.youngGPa == 205.0);
  CHECK(std::abs(m.poisson - 0.29) < 1e-6);
  CHECK(m.yieldMPa == 435.0);
  CHECK(MaterialLibrary::FamilySlug("steel_4130_normalized") == "steel");
  CHECK(MaterialLibrary::GradeOf("steel_4130_normalized") == "AISI 4130 N");
  std::string why;
  const auto size =
      tube::LookupSize("steel_4130_normalized", "25.4x1.65", &why);
  INFO(why);
  REQUIRE(size.has_value());
}

// Ti-6Al-4V (Grade 5, annealed), as cited in CADMaterials.cpp: not the
// generic `titanium` row, whose density is commercially pure titanium's.
TEST_CASE("Ti-6Al-4V carries its datasheets' numbers", "[materials]") {
  const auto& m = MaterialLibrary::GetMaterialOrDefault("titanium_6al4v");
  CHECK(m.density == 4430.0);
  CHECK(m.youngGPa == 113.8);
  CHECK(std::abs(m.poisson - 0.342) < 1e-9);
  CHECK(m.yieldMPa == 830.0);
  CHECK(m.ultimateMPa == 900.0);
  CHECK(m.conductivityWmK == 6.7);
  CHECK(m.expansionPerK == 8.6e-6);
  CHECK(ElasticDataRefusal(m).empty());
  CHECK(MaterialLibrary::GradeOf("titanium_6al4v") == "Ti-6Al-4V");
  CHECK(MaterialLibrary::FamilySlug("titanium_6al4v") == "titanium");
  CHECK(MaterialLibrary::GetMaterialOrDefault("titanium").density != m.density);
  MaterialType t{};
  REQUIRE(MaterialLibrary::TryMaterialTypeFromString("titanium_6al4v", t));
  CHECK(MaterialLibrary::Slug(t) == "titanium_6al4v");
}

// The generic `titanium` is ONE material, commercially pure Grade 2, as the
// ASM Grade 2 datasheet cited in CADMaterials.cpp gives it: it used to pair
// pure titanium's density with the alloy's 880 MPa yield, which made a
// titanium part both lighter than the alloy and three times stronger than
// the titanium it weighed as.
TEST_CASE("generic titanium is CP Grade 2 throughout", "[materials]") {
  const auto& m = MaterialLibrary::GetMaterialOrDefault("titanium");
  CHECK(m.density == 4510.0);
  CHECK(m.youngGPa == 105.0);
  CHECK(std::abs(m.poisson - 0.37) < 1e-9);
  CHECK(m.yieldMPa == 275.0);
  CHECK(m.ultimateMPa == 344.0);
  CHECK(m.yieldMPa < m.ultimateMPa);
  CHECK(m.conductivityWmK == 16.4);
  CHECK(m.expansionPerK == 8.6e-6);
  CHECK(ElasticDataRefusal(m).empty());
  CHECK(MaterialLibrary::GradeOf("titanium") == "Ti Grade 2");
  // The alloy is the stronger, lighter row; the generic one is not.
  const auto& ti64 = MaterialLibrary::GetMaterialOrDefault("titanium_6al4v");
  CHECK(ti64.yieldMPa > 2.0 * m.yieldMPa);
  CHECK(ti64.density < m.density);
}
