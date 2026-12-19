// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// An Import is what it read, not a file it reads again: a regeneration
// copies the session's read
// (docs/interchange/README.md#a-regeneration-does-not-read-the-file-again), a
// cold read of a big file builds off the frame, a surfaces-only product splits
// into a body per shell, an open body has no mass, and a placement takes an
// axis and an angle or a frame (docs/interchange/README.md#placing-an-import).

#include "TestPaths.h"
#include "cad/CADKernel.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/HeavyBuild.h"
#include "core/ImportPlacement.h"
#include "core/MassProps.h"
#include "core/features/ImportFeature.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Shell.hxx>
#include <gp_Pnt.hxx>

#include <nlohmann/json.hpp>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;

namespace {

namespace fs = std::filesystem;

std::string Fixture(const char* name) {
  return std::string(TestSourceDir()) + "/tests/fixtures/import/" + name;
}

// A private copy of a fixture, so a test may change or delete it.
std::string CopyOf(const char* name, const std::string& as) {
  const fs::path dir = fs::temp_directory_path() / "lobole-import-store-test";
  fs::create_directories(dir);
  const fs::path to = dir / as;
  fs::copy_file(Fixture(name), to, fs::copy_options::overwrite_existing);
  return to.string();
}

BoxFeature* Box(Document& doc) {
  return dynamic_cast<BoxFeature*>(doc.GetFeature(0));
}

} // namespace

TEST_CASE("A regeneration copies the import's read and never reads the file "
          "again",
          "[import]") {
  ImportFeature::ForgetReads();
  const std::string path = CopyOf("box-lobole.step", "regen.step");
  Document doc;
  doc.AddFeature(
      std::make_unique<BoxFeature>("Before", glm::dvec3(50, 0, 0), 1, 1, 1));
  doc.AddFeature(std::make_unique<ImportFeature>("Vendor", path));
  REQUIRE(doc.GetBodies().size() == 2);
  const size_t reads = ImportFeature::FileReads();
  const double volume = doc.GetBodies()[1].shape.Volume();

  // An edit BEFORE the import: its chain moves, it executes again -- from
  // the session's read, not the file. It read the file on every such edit,
  // on the main thread: 181 s for a surfaces-only STEP.
  for (double w : {2.0, 3.0, 4.0}) {
    Box(doc)->width = w;
    REQUIRE(doc.Regenerate());
    REQUIRE(doc.GetBodies().size() == 2);
  }
  CHECK(ImportFeature::FileReads() == reads);
  CHECK_THAT(doc.GetBodies()[1].shape.Volume(), WithinAbs(volume, 1e-6));
  // Each taker has its own copy: no topology is shared with the cache.
  Document other;
  other.AddFeature(std::make_unique<ImportFeature>("Again", path));
  REQUIRE(other.GetBodies().size() == 1);
  CHECK(ImportFeature::FileReads() == reads);
  CHECK_FALSE(
      other.GetBodies()[0].shape.SameGeometryAs(doc.GetBodies()[1].shape));

  // A changed file is read again.
  fs::copy_file(Fixture("box-solidworks.step"), path,
                fs::copy_options::overwrite_existing);
  fs::last_write_time(path, fs::file_time_type::clock::now() +
                                std::chrono::seconds(5));
  Box(doc)->width = 5.0;
  REQUIRE(doc.Regenerate());
  CHECK(ImportFeature::FileReads() == reads + 1);
}

TEST_CASE("A cold read of a big import builds off the frame; a cached one "
          "inline",
          "[import][heavy]") {
  ImportFeature::ForgetReads();
  // A valid STEP padded past a megabyte with a comment: big to the
  // estimate, quick to read.
  const std::string path = CopyOf("box-lobole.step", "big.step");
  {
    std::string text;
    {
      std::ifstream in(path);
      text.assign(std::istreambuf_iterator<char>(in), {});
    }
    const size_t at = text.find("DATA;");
    REQUIRE(at != std::string::npos);
    std::string pad;
    for (int i = 0; i < 20'000; i++)
      pad += "/* " + std::string(72, 'x') + " */\n";
    text.insert(at, pad);
    std::ofstream(path) << text;
  }
  ImportFeature probe("Big", path);
  CHECK(heavy::BuildsOffFrame(probe, {}));

  // A document that builds off the frame stops at it and asks for a build,
  // rather than reading on the calling (main) thread.
  Document doc;
  doc.SetBuildsOffFrame(true);
  doc.AddFeature(std::make_unique<ImportFeature>("Big", path));
  CHECK(doc.GetBodies().empty());
  REQUIRE(doc.PendingBuild() != nullptr);
  CHECK(doc.BuildStateOf(doc.GetFeature(0)->GetId()) ==
        Document::BuildState::Building);

  // Once a read is in the session's cache, a regeneration is a copy.
  Document inline_;
  inline_.AddFeature(std::make_unique<ImportFeature>("Big", path));
  REQUIRE(inline_.GetBodies().size() == 1);
  CHECK_FALSE(heavy::BuildsOffFrame(probe, {}));
}

TEST_CASE("The document's copy builds the import when its file is gone",
          "[import]") {
  ImportFeature::ForgetReads();
  const std::string path = CopyOf("box-lobole.step", "kept.step");
  Document doc;
  auto f = std::make_unique<ImportFeature>("Kept", path);
  ImportFeature* imp = f.get();
  doc.AddFeature(std::move(f));
  REQUIRE(doc.GetBodies().size() == 1);
  const size_t hashWithFile = imp->ContentHash();
  {
    std::ifstream in(path, std::ios::binary);
    std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(in)),
                                     std::istreambuf_iterator<char>());
    imp->stored = ImportFeature::StoredAssetName(hashWithFile, path);
    doc.SetAsset(imp->stored, std::move(bytes));
  }
  CHECK(imp->StoredIsCurrent());
  fs::remove(path);
  ImportFeature::ForgetReads();

  // Hashes as the file did: a bake keyed on it is still the part's.
  ImportFeature probe = *imp;
  CHECK(probe.ContentHash() == hashWithFile);
  {
    Document copy;
    auto again = std::make_unique<ImportFeature>("Kept", path);
    again->stored = imp->stored;
    copy.SetAsset(again->stored, *doc.GetAsset(imp->stored));
    copy.AddFeature(std::move(again));
    REQUIRE(copy.GetBodies().size() == 1);
    CHECK_THAT(copy.GetFeature(0)->GetWarning(),
               ContainsSubstring("built from the copy the document keeps"));
    CHECK_THAT(copy.GetBodies()[0].shape.Volume(),
               WithinAbs(doc.GetBodies()[0].shape.Volume(), 1e-6));
  }
  // Without a copy the failure is the file's, as before.
  Document bare;
  bare.AddFeature(std::make_unique<ImportFeature>("Bare", path));
  CHECK(bare.GetBodies().empty());
  CHECK_FALSE(bare.GetFeature(0)->GetError().empty());
}

// The stored copy is put where a reader can open it under the name the
// document gives it, and reused from there. A file of the same size under
// that name holding other bytes (a damaged copy a reader-fuzz case wrote, a
// made-up hash two documents share) is not this document's copy: it is
// written again. It was reused on its size alone, and a golden read a fuzz
// case's bytes.
TEST_CASE("A stored copy is not read from a stale file of the same size",
          "[import]") {
  ImportFeature::ForgetReads();
  const std::string path = CopyOf("box-lobole.step", "poisoned.step");
  std::vector<unsigned char> bytes;
  {
    std::ifstream in(path, std::ios::binary);
    bytes.assign(std::istreambuf_iterator<char>(in),
                 std::istreambuf_iterator<char>());
  }
  fs::remove(path);
  const std::string name =
      "import-" + std::string("0badc0de0badc0de") + ".step";
  // Its slot already taken by bytes of the same length that are not it.
  const fs::path slot =
      fs::temp_directory_path() / "lobole-import-store" / name;
  fs::create_directories(slot.parent_path());
  {
    std::vector<unsigned char> other(bytes.size(), 'x');
    std::ofstream out(slot, std::ios::binary);
    out.write(reinterpret_cast<const char*>(other.data()),
              static_cast<std::streamsize>(other.size()));
  }
  Document doc;
  auto f = std::make_unique<ImportFeature>("Poisoned", path);
  f->stored = name;
  doc.SetAsset(name, bytes);
  doc.AddFeature(std::move(f));
  REQUIRE(doc.GetBodies().size() == 1);
  CHECK(doc.GetBodies()[0].shape.Volume() > 0.0);
  fs::remove(slot);
}

TEST_CASE("split_shells makes a body of each open shell; an open body has no "
          "mass",
          "[import]") {
  // Two boxes, each with a face taken out of its shell: two open shells in
  // one compound, as a surfaces-only STEP brings them.
  BRep_Builder bb;
  TopoDS_Compound two;
  bb.MakeCompound(two);
  for (double x : {0.0, 30.0}) {
    const TopoDS_Shape box =
        BRepPrimAPI_MakeBox(gp_Pnt(x, 0, 0), 10.0, 10.0, 10.0).Shape();
    TopoDS_Shell open;
    bb.MakeShell(open);
    int k = 0;
    for (TopExp_Explorer ex(box, TopAbs_FACE); ex.More(); ex.Next())
      if (k++ > 0)
        bb.Add(open, ex.Current());
    bb.Add(two, open);
  }
  const fs::path dir = fs::temp_directory_path() / "lobole-import-store-test";
  fs::create_directories(dir);
  const std::string path = (dir / "two-open-shells.brep").string();
  REQUIRE(BRepTools::Write(two, path.c_str()));

  Document whole;
  whole.AddFeature(std::make_unique<ImportFeature>("Damper", path));
  REQUIRE(whole.GetBodies().size() == 1);
  CHECK(whole.GetBodies()[0].name == "Damper"); // the feature's name
  CHECK(whole.GetBodies()[0].shape.OpenPieces() == 2);
  // An open body's volume and centre are refused, not reported.
  std::string why;
  CHECK_FALSE(Measure::MassOfBodies(whole.GetBodies(), &why).has_value());
  CHECK_THAT(why, ContainsSubstring("is open (2 shells"));

  Document split;
  auto f = std::make_unique<ImportFeature>("Damper", path);
  f->splitShells = true;
  split.AddFeature(std::move(f));
  REQUIRE(split.GetBodies().size() == 2);
  CHECK(split.GetBodies()[0].name == "Damper 1");
  CHECK(split.GetBodies()[1].name == "Damper 2");
  for (const Body& b : split.GetBodies())
    CHECK(b.shape.OpenPieces() == 1);
  CHECK_THAT(split.GetFeature(0)->GetWarning(),
             ContainsSubstring("split into 2 bodies"));

  // A closed body weighs as before.
  Document solid;
  solid.AddFeature(
      std::make_unique<ImportFeature>("Solid", Fixture("box-lobole.step")));
  REQUIRE(solid.GetBodies().size() == 1);
  CHECK(Measure::MassOfBodies(solid.GetBodies(), &why).has_value());
}

TEST_CASE("Every shape a STEP places comes in, past 500 of them",
          "[import][interchange]") {
  // The import kept the first 500 placed shapes and said so only in the log:
  // a 4096-shape car came in as 500 bodies with a clean regen
  // (docs/interchange/README.md#how-many-shapes). One small box product
  // placed 512 times, a row apart each.
  CADKernel& k = CADKernel::Instance();
  CADKernel::ImportedModel model;
  CADKernel::ImportedShape cube;
  cube.shape = k.CreateBox(2.0, 2.0, 2.0);
  cube.name = "Cube";
  model.products.push_back(std::move(cube));
  constexpr size_t kPlaced = 512;
  for (size_t i = 0; i < kPlaced; i++) {
    CADKernel::ImportedInstance inst;
    inst.transform[3] = glm::dvec4(4.0 * static_cast<double>(i % 32),
                                   4.0 * static_cast<double>(i / 32), 0.0, 1.0);
    model.instances.push_back(inst);
  }
  const fs::path dir = fs::temp_directory_path() / "lobole-import-store-test";
  fs::create_directories(dir);
  const std::string path = (dir / "512-cubes.step").string();
  REQUIRE(k.SaveSTEPStructured(path, model, "Cubes"));

  ImportFeature::ForgetReads();
  Document doc;
  doc.AddFeature(std::make_unique<ImportFeature>("Cubes", path));
  REQUIRE(doc.GetBodies().size() == kPlaced);
  CHECK(doc.GetFeature(0)->GetError().empty());
  CHECK(doc.GetFeature(0)->GetWarning().empty());
  double volume = 0.0;
  for (const Body& b : doc.GetBodies())
    volume += b.shape.Volume();
  CHECK_THAT(volume, WithinAbs(8.0 * kPlaced, 1e-6));
}

TEST_CASE("A placement turns by an axis and an angle, or onto a frame",
          "[import]") {
  using nlohmann::json;
  importplace::Placement p;
  importplace::ReadPlacement(
      json{{"rotate_axis", {0, 0, 2}}, {"rotate_angle_deg", 90}}, p, "t");
  CHECK_THAT(p.rotateDeg.x, WithinAbs(0.0, 1e-9));
  CHECK_THAT(p.rotateDeg.y, WithinAbs(0.0, 1e-9));
  CHECK_THAT(p.rotateDeg.z, WithinAbs(90.0, 1e-9));

  // The file's X onto world Y, its Z kept: the same quarter turn.
  importplace::Placement q;
  importplace::ReadPlacement(json{{"x_axis", {0, 1, 0}},
                                  {"z_axis", {0, 0, 1}},
                                  {"translate_mm", {1, 2, 3}}},
                             q, "t");
  CHECK(q.rotateDeg == p.rotateDeg);
  CHECK(q.translateMm == glm::dvec3(1, 2, 3));

  // A general one round-trips through the matrix it names.
  importplace::Placement r;
  const glm::dvec3 axis = glm::normalize(glm::dvec3(1, 2, 3));
  importplace::ReadPlacement(
      json{{"rotate_axis", {1, 2, 3}}, {"rotate_angle_deg", 37}}, r, "t");
  const glm::dvec3 turned = r.Rotation() * axis;
  CHECK(glm::length(turned - axis) < 1e-9); // the axis stays put
  const glm::dvec3 across = glm::normalize(glm::cross(axis, {0, 0, 1}));
  CHECK_THAT(std::acos(glm::dot(r.Rotation() * across, across)) * 180.0 /
                 3.14159265358979323846,
             WithinAbs(37.0, 1e-6));

  // Refused: two ways at once, a frame that is not square, no angle.
  importplace::Placement x;
  CHECK_THROWS_WITH(importplace::ReadPlacement(json{{"rotate_deg", {0, 0, 1}},
                                                    {"rotate_axis", {0, 0, 1}},
                                                    {"rotate_angle_deg", 1}},
                                               x, "t"),
                    ContainsSubstring("one way, not several"));
  CHECK_THROWS_WITH(
      importplace::ReadPlacement(
          json{{"x_axis", {1, 0, 0.2}}, {"z_axis", {0, 0, 1}}}, x, "t"),
      ContainsSubstring("perpendicular"));
  CHECK_THROWS_WITH(
      importplace::ReadPlacement(json{{"rotate_axis", {0, 0, 1}}}, x, "t"),
      ContainsSubstring("rotate_angle_deg"));
  CHECK_THROWS_WITH(
      importplace::ReadPlacement(
          json{{"x_axis", {0, 0, 0}}, {"z_axis", {0, 0, 1}}}, x, "t"),
      ContainsSubstring("not [0, 0, 0]"));
}
