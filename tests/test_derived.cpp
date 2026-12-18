// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Derived (docs/modeling/derived.md): a copy of another part's
// bodies inside this part, regenerated from its snapshot and updated on
// request. The properties pinned here are the ones the page's Tests list:
// the snapshot regenerates with the source ABSENT, an update replaces the
// geometry and clears the stale flag (and undoes), the names on the copy are
// the source's under the derived id and a sketch on a derived face survives
// an update, a cycle is refused, and a reference body is absent from mass
// (which is also the BOM's number) and from every Add/Cut.

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "TestIO.h"
#include "cad/CADKernel.h"
#include "core/AssemblySolve.h"
#include "core/Command.h"
#include "core/Configuration.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/MassProps.h"
#include "core/Measure.h"
#include "core/Occurrence.h"
#include "core/features/BooleanFeature.h"
#include "core/features/ConvexHullFeature.h"
#include "core/features/DerivedFeature.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/HoleFeature.h"
#include "core/features/ImportFeature.h"
#include "core/features/PatternFeature.h"
#include "core/features/SketchFeature.h"
#include "core/io/Serialization.h"
#include "core/io/SerializationInternal.h" // 275
#include "core/sketch/SketchProfile.h"

#include <cstdlib>
#include <filesystem>
#include <map>
#include <memory>
#include <nlohmann/json.hpp>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;
namespace fs = std::filesystem;

namespace {

static const SketchPlane kXY(PlaneType::XY);

// The "servo": a 20 x 10 x 5 box with a boss on top — two bodies, so the
// created_by filter has something to choose between.
std::unique_ptr<Document> MakeSource(double width = 20.0) {
  auto doc = std::make_unique<Document>();
  doc->AddFeature(
      std::make_unique<BoxFeature>("Servo", glm::vec3(0.0f), width, 10.0, 5.0));
  doc->AddFeature(
      std::make_unique<CylinderFeature>("Boss", glm::vec3(5.0f, 5.0f, 5.0f),
                                        glm::vec3(0.0f, 0.0f, 1.0f), 2.0, 3.0));
  REQUIRE(doc->Regenerate());
  REQUIRE(doc->GetBodies().size() == 2);
  return doc;
}

uint64_t BoxId(const Document& source) {
  return source.GetFeatures()[0]->GetId();
}

// Adds a Derived of `source` (slot id 7) to `host` and returns its feature id.
uint64_t Derive(Document& host, const Document& source, bool reference = true,
                std::vector<uint64_t> bodies = {}) {
  auto d = std::make_unique<DerivedFeature>("Servo copy", 7);
  d->sourceName = "Servo";
  d->reference = reference;
  d->bodies = std::move(bodies);
  REQUIRE(derived::TakeSnapshot(*d, source, host).empty());
  host.AddFeature(std::move(d));
  return host.GetFeature(host.FeatureCount() - 1)->GetId();
}

double VolumeOf(const Document& doc, uint64_t createdBy) {
  double v = 0.0;
  for (const Body& b : doc.GetBodies())
    if (b.createdBy == createdBy)
      v += b.shape.Volume();
  return v;
}

const Body* BodyNamed(const Document& doc, const std::string& name) {
  for (const Body& b : doc.GetBodies())
    if (b.name == name)
      return &b;
  return nullptr;
}

fs::path TempPath(const std::string& name) {
  const fs::path p = fs::temp_directory_path() / name;
  std::error_code ec;
  fs::remove_all(p, ec);
  return p;
}

} // namespace

TEST_CASE("a derived part regenerates from its snapshot with the source absent",
          "[derived]") {
  Document host;
  uint64_t did = 0;
  {
    auto source = MakeSource();
    did = Derive(host, *source);
    REQUIRE(host.Regenerate());
    // The source document is destroyed here. Nothing below can reach it.
  }
  REQUIRE(host.GetBodies().size() == 2);
  for (const Body& b : host.GetBodies()) {
    CHECK(b.createdBy == did);
    CHECK(b.reference);
  }
  CHECK_THAT(VolumeOf(host, did),
             WithinRel(1000.0 + 3.14159265 * 4.0 * 3.0, 1e-6));
  CHECK(BodyNamed(host, "Servo") != nullptr);
  CHECK(BodyNamed(host, "Boss") != nullptr);

  // Both file forms carry the snapshot: the single file (base64 assets) and
  // the directory (assets/derived-<hash>.brep). Each reloads and regenerates
  // with no source part anywhere.
  for (const char* file : {"derived-roundtrip.json", "derived-roundtrip.lob"}) {
    INFO(file);
    const fs::path path = TempPath(file);
    REQUIRE(testio::Save(host, path.string()));
    auto reloaded = testio::Load(path.string());
    REQUIRE(reloaded);
    REQUIRE(reloaded->GetBodies().size() == 2);
    CHECK_THAT(VolumeOf(*reloaded, did), WithinRel(VolumeOf(host, did), 1e-9));
    CHECK(reloaded->GetBodies()[0].reference);
    const auto* d =
        dynamic_cast<const DerivedFeature*>(reloaded->FindFeatureById(did));
    REQUIRE(d != nullptr);
    CHECK(d->sourcePart == 7);
    CHECK(d->sourceName == "Servo");
    CHECK(d->snapshot.size() == 2);
    CHECK(d->sourceKey != 0);
    std::error_code ec;
    fs::remove_all(path, ec);
  }
}

TEST_CASE("a snapshot body's asset is content-addressed and reused",
          "[derived]") {
  auto source = MakeSource();
  Document host;
  const uint64_t a = Derive(host, *source);
  const uint64_t b = Derive(host, *source);
  REQUIRE(host.Regenerate());
  const auto* da = dynamic_cast<const DerivedFeature*>(host.FindFeatureById(a));
  const auto* db = dynamic_cast<const DerivedFeature*>(host.FindFeatureById(b));
  REQUIRE(da != nullptr);
  REQUIRE(db != nullptr);
  CHECK(da->snapshot[0].asset == db->snapshot[0].asset);
  CHECK(host.GetAssets().size() == 2); // one blob per distinct body
  CHECK(host.GetBodies().size() == 4);
}

TEST_CASE("update after the source changes replaces the geometry, clears the "
          "stale flag, and undoes",
          "[derived]") {
  auto source = MakeSource();

  Document host;
  CommandStack commands;
  const uint64_t did = Derive(host, *source);
  REQUIRE(host.Regenerate());
  const double before = VolumeOf(host, did);

  auto* feature = dynamic_cast<DerivedFeature*>(host.FindFeatureById(did));
  REQUIRE(feature);
  REQUIRE(!derived::IsStale(*feature, *source, host));

  // The source grows. Nothing happens to the copy until asked (the FEM rule).
  auto* box = dynamic_cast<BoxFeature*>(source->GetFeature(0));
  REQUIRE(box);
  box->width = 40.0;
  REQUIRE(source->Regenerate());
  CHECK(derived::IsStale(*feature, *source, host));
  REQUIRE(host.Regenerate());
  CHECK_THAT(VolumeOf(host, did), WithinRel(before, 1e-9));

  // Update = a ModifyFeatureCommand with the retaken snapshot; the previous
  // snapshot's assets stay in the store, which is what makes undo a load.
  size_t index = 0;
  REQUIRE(host.FindFeatureById(did, &index) == feature);
  const nlohmann::json was = DocumentIO::FeatureToJson(*feature);
  DerivedFeature retaken = *feature;
  REQUIRE(derived::TakeSnapshot(retaken, *source, host).empty());
  REQUIRE(commands.Execute(std::make_unique<ModifyFeatureCommand>(
                               index, was, DocumentIO::FeatureToJson(retaken)),
                           host));
  CHECK_THAT(VolumeOf(host, did),
             WithinRel(before + 1000.0, 1e-6)); // 20 more mm of 10 x 5
  feature = dynamic_cast<DerivedFeature*>(host.FindFeatureById(did));
  REQUIRE(feature);
  CHECK(!derived::IsStale(*feature, *source, host));

  commands.Undo(host);
  CHECK_THAT(VolumeOf(host, did), WithinRel(before, 1e-9));
  feature = dynamic_cast<DerivedFeature*>(host.FindFeatureById(did));
  REQUIRE(feature);
  CHECK(derived::IsStale(*feature, *source, host));
  commands.Redo(host);
  CHECK_THAT(VolumeOf(host, did), WithinRel(before + 1000.0, 1e-6));
}

TEST_CASE("the names on the copy are the source's under the derived id, and a "
          "sketch on a derived face survives an update that keeps the face",
          "[derived][toponaming]") {
  auto source = MakeSource();
  const uint64_t boxId = BoxId(*source);
  Document host;
  const uint64_t did = Derive(host, *source, /*reference=*/true, {boxId});

  // Placed 10 mm along +X: the copy is where placement says, and the face
  // indices in its map are still the source's (a transform moves the
  // Location, not the explorer order).
  auto* feature = dynamic_cast<DerivedFeature*>(host.FindFeatureById(did));
  REQUIRE(feature);
  feature->position = glm::vec3(10.0f, 0.0f, 0.0f);
  REQUIRE(host.Regenerate());
  REQUIRE(host.GetBodies().size() == 1);
  const Body& copy = host.GetBodies()[0];
  const std::string prefix =
      std::to_string(did) + "/" + std::to_string(boxId) + "/";
  REQUIRE(!copy.elementMap.names.empty());
  for (const auto& [index, name] : copy.elementMap.names)
    CHECK_THAT(name, Catch::Matchers::StartsWith(prefix));

  // The source box's top face (+Z) under the derived name: find it by
  // geometry on the source, then look the same name up on the copy.
  std::string topName;
  for (const Body& sb : source->GetBodies()) {
    if (sb.createdBy != boxId)
      continue;
    for (const auto& [index, name] : sb.elementMap.names) {
      const auto info = Measure::DescribeFaceAt(sb, index);
      if (info && info->normal.z > 0.99f)
        topName = name;
    }
  }
  REQUIRE(!topName.empty());
  const auto topIndex = copy.elementMap.Resolve(prefix + topName);
  REQUIRE(topIndex.has_value());
  const auto top = Measure::DescribeFaceAt(copy, *topIndex);
  REQUIRE(top);
  CHECK(top->normal.z > 0.99f);
  CHECK_THAT(top->centroid.x, WithinAbs(20.0, 1e-4)); // 10 (box) + 10 placed
  CHECK_THAT(top->centroid.z, WithinAbs(5.0, 1e-4));

  // A sketch on that face, extruded in Add mode: the derived body is a
  // ghost, so the prism becomes this part's FIRST body rather than fusing
  // into the copy (which would make the servo part of the jaw).
  auto sk = std::make_unique<SketchFeature>("On servo", kXY);
  sk->faceRef = ElementRef{did, prefix + topName};
  sk->AddRectangle({-2, -2}, {2, 2});
  host.AddFeature(std::move(sk));
  const uint64_t skId = host.GetFeature(1)->GetId();
  host.AddFeature(
      std::make_unique<ExtrudeFeature>("Foot", skId, 3.0, ExtrudeMode::Add));
  const uint64_t footId = host.GetFeature(2)->GetId();
  REQUIRE(host.Regenerate());
  REQUIRE(host.GetBodies().size() == 2);
  CHECK_THAT(VolumeOf(host, did), WithinRel(1000.0, 1e-9)); // untouched
  CHECK_THAT(VolumeOf(host, footId), WithinRel(48.0, 1e-6));
  CHECK(!BodyNamed(host, "Foot")->reference);
  glm::dvec3 mn, mx;
  BodyNamed(host, "Foot")->shape.GetBoundingBox(mn, mx);
  CHECK_THAT(mn.z, WithinAbs(5.0, 1e-4)); // sits ON the servo's top

  // The source gets taller; the top face keeps its name, so the sketch and
  // the foot follow it after an update.
  auto* box = dynamic_cast<BoxFeature*>(source->GetFeature(0));
  box->depth = 8.0;
  REQUIRE(source->Regenerate());
  feature = dynamic_cast<DerivedFeature*>(host.FindFeatureById(did));
  REQUIRE(derived::TakeSnapshot(*feature, *source, host).empty());
  REQUIRE(host.Regenerate());
  for (const auto& f : host.GetFeatures())
    CHECK(f->GetError().empty());
  BodyNamed(host, "Foot")->shape.GetBoundingBox(mn, mx);
  CHECK_THAT(mn.z, WithinAbs(8.0, 1e-4));
}

TEST_CASE("a cycle over derived edges is refused, naming the chain",
          "[derived]") {
  // Part 1 derives from 2, 2 from 3. Deriving 3 from 1 would close the loop.
  Document p1, p2, p3;
  p3.AddFeature(
      std::make_unique<BoxFeature>("B", glm::vec3(0.0f), 1.0, 1.0, 1.0));
  REQUIRE(p3.Regenerate());
  {
    auto d = std::make_unique<DerivedFeature>("from 3", 3);
    d->reference = false; // a ghost is not derivable further (see below)
    REQUIRE(derived::TakeSnapshot(*d, p3, p2).empty());
    p2.AddFeature(std::move(d));
  }
  {
    auto d = std::make_unique<DerivedFeature>("from 2", 2);
    REQUIRE(derived::TakeSnapshot(*d, p2, p1).empty());
    p1.AddFeature(std::move(d));
  }
  std::map<uint64_t, const Document*> parts{{1, &p1}, {2, &p2}, {3, &p3}};
  const derived::PartResolver resolve = [&](uint64_t id) -> const Document* {
    const auto it = parts.find(id);
    return it == parts.end() ? nullptr : it->second;
  };
  std::string why;
  CHECK(derived::WouldCycle(3, 1, resolve, &why));
  CHECK_THAT(why, ContainsSubstring("1 -> 2 -> 3"));
  CHECK(derived::WouldCycle(2, 2, resolve, &why));
  CHECK_THAT(why, ContainsSubstring("itself"));
  CHECK(!derived::WouldCycle(3, 4, resolve, &why)); // 4 is not loaded
  CHECK(!derived::WouldCycle(1, 3, resolve, &why)); // deeper, same direction
}

TEST_CASE("a bodies filter naming a body the source lacks is refused, "
          "listing what it has",
          "[derived]") {
  auto source = MakeSource();
  Document host;
  auto d = std::make_unique<DerivedFeature>("copy", 7);
  d->bodies = {999};
  const std::string why = derived::TakeSnapshot(*d, *source, host);
  CHECK_THAT(why, ContainsSubstring("no body created by feature 999"));
  CHECK_THAT(why, ContainsSubstring(std::to_string(BoxId(*source))));
  Document empty;
  d->bodies.clear();
  CHECK_THAT(derived::TakeSnapshot(*d, empty, host),
             ContainsSubstring("no bodies"));
}

TEST_CASE("a reference body weighs nothing, is not cut, is not fused into and "
          "cannot be a boolean operand; reference:false makes it matter",
          "[derived]") {
  auto source = MakeSource();
  Document host;
  const uint64_t did = Derive(host, *source);
  // This part's own body, overlapping the copy.
  host.AddFeature(std::make_unique<BoxFeature>(
      "Jaw", glm::vec3(0.0f, 0.0f, -4.0f), 20.0, 10.0, 4.0));
  const uint64_t jawId = host.GetFeature(1)->GetId();
  REQUIRE(host.Regenerate());
  REQUIRE(host.GetBodies().size() == 3);

  const auto mass = Measure::MassOfBodies(host.GetBodies());
  REQUIRE(mass);
  CHECK(mass->bodies.size() == 1);
  CHECK_THAT(mass->volume, WithinRel(800.0, 1e-9)); // the jaw alone

  // A cut through everything: the jaw loses material, the ghost does not.
  auto sk = std::make_unique<SketchFeature>("Slot", kXY);
  sk->AddRectangle({8, 4}, {12, 6});
  host.AddFeature(std::move(sk));
  const uint64_t skId = host.GetFeature(2)->GetId();
  auto cut =
      std::make_unique<ExtrudeFeature>("Cut", skId, 20.0, ExtrudeMode::Cut);
  cut->reversed = true; // down through the jaw
  host.AddFeature(std::move(cut));
  auto through =
      std::make_unique<ExtrudeFeature>("Cut up", skId, 20.0, ExtrudeMode::Cut);
  host.AddFeature(std::move(through)); // up through the ghost: no-op + warning
  REQUIRE(host.Regenerate());
  CHECK_THAT(VolumeOf(host, jawId), WithinRel(800.0 - 4.0 * 2.0 * 4.0, 1e-6));
  CHECK_THAT(VolumeOf(host, did),
             WithinRel(1000.0 + 3.14159265 * 4.0 * 3.0, 1e-6));
  CHECK_THAT(host.GetFeature(4)->GetWarning(),
             ContainsSubstring("removed no material"));

  // A boolean naming the ghost is refused in words that say the fix.
  host.AddFeature(
      std::make_unique<BooleanFeature>("Fuse", jawId, did, BooleanOp::Union));
  CHECK(!host.Regenerate());
  CHECK_THAT(host.GetFeature(5)->GetError(),
             ContainsSubstring("reference: false"));

  // reference:false — the copy is this part's matter now: the fuse works
  // and the mass counts it.
  auto* feature = dynamic_cast<DerivedFeature*>(host.FindFeatureById(did));
  REQUIRE(feature);
  feature->reference = false;
  REQUIRE(host.Regenerate());
  for (const Body& b : host.GetBodies())
    CHECK(!b.reference);
  const auto all = Measure::MassOfBodies(host.GetBodies());
  REQUIRE(all);
  CHECK(all->volume > 1700.0);
}

TEST_CASE("a part's own ghosts are not derived further", "[derived]") {
  auto source = MakeSource();
  Document mid;
  Derive(mid, *source); // a reference copy
  REQUIRE(mid.Regenerate());
  Document host;
  auto d = std::make_unique<DerivedFeature>("copy of a copy", 8);
  CHECK_THAT(derived::TakeSnapshot(*d, mid, host),
             ContainsSubstring("only reference bodies"));
}

TEST_CASE("a derived copy picks source bodies by name", "[derived]") {
  // One Import feature creates every body of a STEP, so a created_by
  // filter cannot pick one of them: the name is the only handle (v85).
  auto source = MakeSource();
  Document host;
  auto d = std::make_unique<DerivedFeature>("Boss only", 7);
  d->sourceName = "Servo";
  d->bodyNames = {"Boss"};
  REQUIRE(derived::TakeSnapshot(*d, *source, host).empty());
  host.AddFeature(std::move(d));
  const uint64_t did = host.GetFeatures()[0]->GetId();
  REQUIRE(host.Regenerate());
  REQUIRE(host.GetBodies().size() == 1);
  CHECK_THAT(VolumeOf(host, did), WithinRel(3.14159265 * 4.0 * 3.0, 1e-4));

  // A name the source does not have is refused, listing what it has.
  DerivedFeature bad("x", 7);
  bad.bodyNames = {"Flange"};
  const std::string why = derived::TakeSnapshot(bad, *source, host);
  CHECK_THAT(why, ContainsSubstring("no body named 'Flange'"));
  CHECK_THAT(why, ContainsSubstring("Boss"));

  // Both filters narrow TOGETHER, and selecting nothing says so.
  DerivedFeature both("y", 7);
  both.bodies = {BoxId(*source)};
  both.bodyNames = {"Boss"};
  CHECK_THAT(derived::TakeSnapshot(both, *source, host),
             ContainsSubstring("narrow TOGETHER"));
}

// How tests/golden/v133-derived-configuration.json was made: the source
// below with a configuration that suppresses its boss, derived IN that
// configuration while the source shows its authored model. Set
// LOBOLE_WRITE_GOLDEN=<path> to write it again.
TEST_CASE("the v133 derived-configuration golden builds from this recipe",
          "[derived][configuration]") {
  auto source = MakeSource();
  Configuration& bare = source->AddConfiguration("Bare");
  bare.suppressedFeatures = {source->GetFeatures()[1]->GetId()};
  const uint64_t bareId = bare.id;
  // What ui::ConfiguredPartDocument hands TakeSnapshot: a copy regenerated
  // under the configuration, the source itself untouched.
  Document configured(*source);
  REQUIRE(configured.SetActiveConfiguration(bareId));
  REQUIRE(configured.GetBodies().size() == 1);
  REQUIRE(source->GetBodies().size() == 2);

  Document host;
  auto d = std::make_unique<DerivedFeature>("Bare servo", 7);
  d->sourceName = "Servo";
  d->sourceConfiguration = bareId;
  d->reference = false;
  REQUIRE(derived::TakeSnapshot(*d, configured, host).empty());
  host.AddFeature(std::move(d));
  REQUIRE(host.Regenerate());
  REQUIRE(host.GetBodies().size() == 1);
  CHECK_THAT(host.GetBodies()[0].shape.Volume(),
             WithinRel(20.0 * 10.0 * 5.0, 1e-6));
  // Stale is judged in the copy's configuration: the configured source has
  // not moved, while its authored model's tip is a different hash.
  const auto* taken = dynamic_cast<const DerivedFeature*>(host.GetFeature(0));
  REQUIRE(taken);
  CHECK(!derived::IsStale(*taken, configured, host));
  CHECK(derived::IsStale(*taken, *source, host));

  const char* out = std::getenv("LOBOLE_WRITE_GOLDEN");
  const fs::path path = out ? fs::path(out) : TempPath("derived-v133.json");
  REQUIRE(testio::Save(host, path.string()));
  auto reloaded = testio::Load(path.string());
  REQUIRE(reloaded);
  CHECK(reloaded->GetBodies().size() == 1);
  const auto* back =
      dynamic_cast<const DerivedFeature*>(reloaded->GetFeature(0));
  REQUIRE(back);
  CHECK(back->sourceConfiguration == bareId);
  if (!out) {
    std::error_code ec;
    fs::remove(path, ec);
  }
}

// How tests/golden/v85-derived-by-name.json was made: the source below,
// with ONE of its two bodies derived BY NAME into a host that draws on the
// copy. Set LOBOLE_WRITE_GOLDEN=<path> to write it again.
TEST_CASE("the v85 derived-by-name golden builds from this recipe",
          "[derived]") {
  auto source = MakeSource();
  Document host;
  auto d = std::make_unique<DerivedFeature>("Boss copy", 7);
  d->sourceName = "Servo";
  d->reference = true;
  d->bodyNames = {"Boss"};
  REQUIRE(derived::TakeSnapshot(*d, *source, host).empty());
  host.AddFeature(std::move(d));
  host.AddFeature(std::make_unique<BoxFeature>("Plate", glm::vec3(0, 0, -4.0f),
                                               20.0, 10.0, 4.0));
  REQUIRE(host.Regenerate());
  REQUIRE(host.GetBodies().size() == 2);
  const char* out = std::getenv("LOBOLE_WRITE_GOLDEN");
  const fs::path path = out ? fs::path(out) : TempPath("derived-v85.json");
  REQUIRE(testio::Save(host, path.string()));
  auto reloaded = testio::Load(path.string());
  REQUIRE(reloaded);
  CHECK(reloaded->GetBodies().size() == 2);
  if (!out) {
    std::error_code ec;
    fs::remove(path, ec);
  }
}

// How tests/golden/v84-derived-servo.json was made: the source part below,
// derived (placed, one body filtered out) into a host with a foot drawn on
// the copy's top face. Set LOBOLE_WRITE_GOLDEN=<path> to write it again;
// unset, this only checks that the document builds and round-trips.
TEST_CASE("the v84 derived golden builds from this recipe", "[derived]") {
  auto source = MakeSource();
  const uint64_t boxId = BoxId(*source);
  Document host;
  const uint64_t did = Derive(host, *source, /*reference=*/true, {boxId});
  auto* feature = dynamic_cast<DerivedFeature*>(host.FindFeatureById(did));
  REQUIRE(feature);
  feature->position = glm::vec3(10.0f, 0.0f, 0.0f);
  const std::string prefix =
      std::to_string(did) + "/" + std::to_string(boxId) + "/";
  auto sk = std::make_unique<SketchFeature>("On servo", kXY);
  std::string topName;
  for (const Body& sb : source->GetBodies())
    if (sb.createdBy == boxId)
      for (const auto& [index, name] : sb.elementMap.names)
        if (const auto info = Measure::DescribeFaceAt(sb, index);
            info && info->normal.z > 0.99f)
          topName = name;
  REQUIRE(!topName.empty());
  sk->faceRef = ElementRef{did, prefix + topName};
  sk->AddRectangle({-2, -2}, {2, 2});
  host.AddFeature(std::move(sk));
  host.AddFeature(std::make_unique<ExtrudeFeature>(
      "Foot", host.GetFeature(1)->GetId(), 3.0, ExtrudeMode::Add));
  REQUIRE(host.Regenerate());
  for (const auto& f : host.GetFeatures()) {
    INFO(f->GetName() << ": " << f->GetError());
    CHECK(f->GetError().empty());
  }
  REQUIRE(host.GetBodies().size() == 2);
  const char* out = std::getenv("LOBOLE_WRITE_GOLDEN");
  const fs::path path = out ? fs::path(out) : TempPath("derived-golden.json");
  REQUIRE(testio::Save(host, path.string()));
  auto reloaded = testio::Load(path.string());
  REQUIRE(reloaded);
  CHECK(reloaded->GetBodies().size() == 2);
  if (!out) {
    std::error_code ec;
    fs::remove(path, ec);
  }
}

// ---- D3: the proofs that a derived body is geometry like any other, with
// no code of its own: external geometry, hole centres, a mate connector.

namespace {
// The name of the source box's +Z face on the copy, and the copy's index.
std::string DerivedTopName(const Document& source, uint64_t boxId,
                           uint64_t did) {
  for (const Body& sb : source.GetBodies())
    if (sb.createdBy == boxId)
      for (const auto& [index, name] : sb.elementMap.names)
        if (const auto info = Measure::DescribeFaceAt(sb, index);
            info && info->normal.z > 0.99f)
          return std::to_string(did) + "/" + std::to_string(boxId) + "/" + name;
  return {};
}
} // namespace

TEST_CASE("external geometry projects a derived face and a derived edge",
          "[derived][external]") {
  auto source = MakeSource();
  const uint64_t boxId = BoxId(*source);
  Document host;
  const uint64_t did = Derive(host, *source, /*reference=*/true, {boxId});
  auto* feature = dynamic_cast<DerivedFeature*>(host.FindFeatureById(did));
  REQUIRE(feature);
  feature->position = glm::vec3(10.0f, 0.0f, 0.0f);
  REQUIRE(host.Regenerate());
  const std::string top = DerivedTopName(*source, boxId, did);
  REQUIRE(!top.empty());
  // An edge of the top face (midpoint at z = 5), so its projection is a
  // line and not the point a vertical edge collapses to.
  const Body& copy = host.GetBodies()[0];
  std::string anEdge;
  for (const auto& [index, name] : copy.elementMap.edgeNames)
    if (const auto info = Measure::DescribeEdgeAt(copy, index);
        info && std::abs(info->midpoint.z - 5.0f) < 1e-3f)
      anEdge = name;
  REQUIRE(!anEdge.empty());

  auto sk = std::make_unique<SketchFeature>("Ref", kXY);
  sk->AddExternalGeometry(ElementRef{did, top}, sketch::ExternalKind::Face);
  sk->AddExternalGeometry(ElementRef{did, anEdge}, sketch::ExternalKind::Edge);
  host.AddFeature(std::move(sk));
  auto* s2 = dynamic_cast<SketchFeature*>(host.GetFeature(1));
  REQUIRE(s2 != nullptr);
  CHECK(s2->GetError().empty());
  REQUIRE(s2->external.size() == 2);
  REQUIRE(s2->external[0].genIds.size() == 4); // the top face's 4 edges
  float minX = 1e9f, maxX = -1e9f;
  for (uint32_t id : s2->external[0].genIds) {
    const size_t idx = s2->IndexOfEntity(id);
    REQUIRE(idx != SIZE_MAX);
    auto* l = std::get_if<sketch::Line>(&s2->entities[idx]);
    REQUIRE(l != nullptr);
    for (glm::vec2 p : {l->a, l->b}) {
      minX = std::min(minX, p.x);
      maxX = std::max(maxX, p.x);
    }
  }
  CHECK_THAT(minX, WithinAbs(10.0f, 1e-3f)); // placed 10 along +X
  CHECK_THAT(maxX, WithinAbs(30.0f, 1e-3f));
  CHECK(s2->external[1].genIds.size() == 1);
}

TEST_CASE("hole centres read off a derived boss drill the part's own body",
          "[derived][hole]") {
  auto source = MakeSource();
  Document host;
  const uint64_t did = Derive(host, *source);
  host.AddFeature(std::make_unique<BoxFeature>("Jaw", glm::vec3(0, 0, -4.0f),
                                               20.0, 10.0, 4.0));
  const uint64_t jawId = host.GetFeature(1)->GetId();
  REQUIRE(host.Regenerate());
  // Where the boss is: its +Z cap on the derived copy.
  glm::vec2 centre(0.0f);
  bool found = false;
  for (const Body& b : host.GetBodies()) {
    if (b.name != "Boss")
      continue;
    for (const auto& [index, name] : b.elementMap.names)
      if (const auto info = Measure::DescribeFaceAt(b, index);
          info && info->normal.z > 0.99f) {
        centre = glm::vec2(info->centroid);
        found = true;
      }
  }
  REQUIRE(found);
  CHECK_THAT(centre.x, WithinAbs(5.0f, 1e-4f));
  CHECK_THAT(centre.y, WithinAbs(5.0f, 1e-4f));
  // A hole from the jaw's top (z = 0) down, at that centre.
  SketchPlane plane(glm::vec3(0, 0, 0), glm::vec3(0, 0, 1), glm::vec3(1, 0, 0));
  auto sk = std::make_unique<SketchFeature>("Centres", plane);
  sk->AddEntity(sketch::Point{centre});
  host.AddFeature(std::move(sk));
  const uint64_t skId = host.GetFeature(2)->GetId();
  host.AddFeature(
      std::make_unique<HoleFeature>("Drill", skId, HoleKind::Simple, 2.0, 4.0));
  REQUIRE(host.Regenerate());
  CHECK(host.GetFeature(3)->GetError().empty());
  CHECK_THAT(VolumeOf(host, jawId),
             WithinRel(800.0 - 3.14159265 * 1.0 * 4.0, 1e-4));
  CHECK_THAT(VolumeOf(host, did), // the ghost is not drilled
             WithinRel(1000.0 + 3.14159265 * 4.0 * 3.0, 1e-6));
}

TEST_CASE("a hole placed on a derived hole edge, no coordinates copied",
          "[derived][hole][external]") {
  // The boss's top cap, projected into the hole sketch as external geometry,
  // is a construction circle; the Hole takes its centre. No number from the
  // ghost crosses into this part by hand.
  auto source = MakeSource();
  Document host;
  const uint64_t did = Derive(host, *source);
  host.AddFeature(std::make_unique<BoxFeature>("Jaw", glm::vec3(0, 0, -4.0f),
                                               20.0, 10.0, 4.0));
  const uint64_t jawId = host.GetFeature(1)->GetId();
  REQUIRE(host.Regenerate());
  std::string cap;
  for (const Body& b : host.GetBodies()) {
    if (b.name != "Boss")
      continue;
    for (const auto& [index, name] : b.elementMap.names)
      if (const auto info = Measure::DescribeFaceAt(b, index);
          info && info->normal.z > 0.99f)
        cap = name;
  }
  REQUIRE(!cap.empty());
  SketchPlane plane(glm::vec3(0, 0, 0), glm::vec3(0, 0, 1), glm::vec3(1, 0, 0));
  auto sk = std::make_unique<SketchFeature>("Centres", plane);
  sk->AddExternalGeometry(ElementRef{did, cap}, sketch::ExternalKind::Face);
  host.AddFeature(std::move(sk));
  const uint64_t skId = host.GetFeature(2)->GetId();
  host.AddFeature(
      std::make_unique<HoleFeature>("Drill", skId, HoleKind::Simple, 2.0, 4.0));
  const bool ok = host.Regenerate();
  INFO("sketch: " << host.GetFeature(2)->GetError()
                  << " hole: " << host.GetFeature(3)->GetError());
  REQUIRE(ok);
  const auto* s2 = dynamic_cast<const SketchFeature*>(host.GetFeature(2));
  REQUIRE(s2 != nullptr);
  REQUIRE(s2->external.size() == 1);
  REQUIRE(s2->external[0].genIds.size() == 1); // the cap's one circle
  CHECK(host.GetFeature(3)->GetError().empty());
  CHECK_THAT(VolumeOf(host, jawId),
             WithinRel(800.0 - 3.14159265 * 1.0 * 4.0, 1e-4));
  CHECK_THAT(VolumeOf(host, did), // the ghost is not drilled
             WithinRel(1000.0 + 3.14159265 * 4.0 * 3.0, 1e-6));
}

TEST_CASE("a moved import file is not a changed source; a changed file is",
          "[derived][import]") {
  // Saving a project adopts staged import files into the project directory
  // and rewrites each Import's path. That is not a change to the part, so
  // it must not read as one (every copy of an imported part went stale
  // after the first save). A different file at the path is.
  const fs::path dir = TempPath("derived-import-hash");
  fs::create_directories(dir);
  Document box;
  box.AddFeature(
      std::make_unique<BoxFeature>("B", glm::vec3(0.0f), 10.0, 10.0, 10.0));
  REQUIRE(box.Regenerate());
  const fs::path a = dir / "a.brep", b = dir / "b.brep", c = dir / "c.brep";
  REQUIRE(CADKernel::Instance().SaveBREP(a.string(), box.GetBodies()[0].shape));
  fs::copy_file(a, b);

  Document source;
  source.AddFeature(std::make_unique<ImportFeature>("servo", a.string()));
  REQUIRE(source.Regenerate());
  REQUIRE(source.GetBodies().size() == 1);
  Document host;
  const uint64_t did = Derive(host, source);
  REQUIRE(host.Regenerate());
  const auto* d = dynamic_cast<const DerivedFeature*>(host.GetFeature(0));
  REQUIRE(d != nullptr);
  CHECK(!derived::IsStale(*d, source, host));

  // The same bytes at another path: the adoption case.
  auto* imp = dynamic_cast<ImportFeature*>(source.GetFeature(0));
  REQUIRE(imp != nullptr);
  imp->path = b.string();
  REQUIRE(source.Regenerate());
  CHECK(!derived::IsStale(*d, source, host));

  // Different bytes: a bigger box at the path is a changed source.
  Document big;
  big.AddFeature(
      std::make_unique<BoxFeature>("B", glm::vec3(0.0f), 20.0, 10.0, 10.0));
  REQUIRE(big.Regenerate());
  REQUIRE(CADKernel::Instance().SaveBREP(c.string(), big.GetBodies()[0].shape));
  imp->path = c.string();
  REQUIRE(source.Regenerate());
  CHECK(derived::IsStale(*d, source, host));
  (void)did;
  std::error_code ec;
  fs::remove_all(dir, ec);
}

TEST_CASE("a mate connector on a derived face resolves in the assembly",
          "[derived][assembly]") {
  auto source = MakeSource();
  const uint64_t boxId = BoxId(*source);
  auto host = std::make_unique<Document>();
  const uint64_t did = Derive(*host, *source, /*reference=*/true, {boxId});
  REQUIRE(host->Regenerate());
  const std::string top = DerivedTopName(*source, boxId, did);
  REQUIRE(!top.empty());

  AssemblyDocument asmDoc;
  Occurrence jaw;
  jaw.name = "jaw";
  jaw.partId = 2;
  jaw.position = glm::vec3(0.0f, 0.0f, 100.0f);
  const uint64_t jawOcc = asmDoc.AddOccurrence(jaw);
  const assembly::PartResolver partById = [&](uint64_t id,
                                              uint64_t) -> const Document* {
    return id == 2 ? host.get() : nullptr;
  };
  const assembly::AssemblyResolver asmById =
      [](uint64_t) -> const AssemblyDocument* { return nullptr; };
  Connector c;
  c.occurrenceId = jawOcc;
  c.anchor.face = ElementRef{did, top};
  std::string why;
  const auto frame =
      assembly::ConnectorLocalFrame(c, asmDoc, partById, &why, asmById);
  INFO(why);
  REQUIRE(frame.has_value());
  // Local to the occurrence: the servo copy's top, at z = 5, facing +Z.
  CHECK_THAT((*frame)[3].z, WithinAbs(5.0f, 1e-3f));
  CHECK_THAT((*frame)[3].x, WithinAbs(10.0f, 1e-3f));
  CHECK_THAT(std::abs((*frame)[2].z), WithinAbs(1.0f, 1e-4f));
}

// A material given to the COPY reaches its bodies. Material is out of the
// chain hash, so the edit is a cache hit and Execute -- where a Derived
// stamps its own -- never ran: a walnut chess piece derived from the piece
// part kept its source's empty material and weighed nothing.
TEST_CASE("a material given to a derived copy reaches its bodies",
          "[derived]") {
  auto source = MakeSource();
  source->GetFeatures()[0]->SetMaterial("steel");
  REQUIRE(source->Regenerate());
  Document host;
  const uint64_t did = Derive(host, *source, /*reference=*/false);
  REQUIRE(host.Regenerate());
  const auto materialOf = [&](const std::string& name) {
    const Body* b = BodyNamed(host, name);
    REQUIRE(b != nullptr);
    return b->material;
  };
  CHECK(materialOf("Servo") == "steel"); // the source's, inherited
  Feature* copy = host.FindFeatureById(did);
  REQUIRE(copy != nullptr);
  copy->SetMaterial("wood_walnut");
  REQUIRE(host.Regenerate());
  CHECK(materialOf("Servo") == "wood_walnut");
  CHECK(materialOf("Boss") == "wood_walnut");
  copy->SetMaterial("");
  REQUIRE(host.Regenerate());
  CHECK(materialOf("Servo") == "steel"); // back to the source's
}

// ---- Sketches across parts and the content key (v193) ---------------------

namespace {

// The source of a sketch link: the servo, plus an outline sketch -- a
// circle and a construction line -- that no body is made from.
std::unique_ptr<Document> MakeSketchSource(double r = 4.0) {
  auto doc = MakeSource();
  auto sk = std::make_unique<SketchFeature>("Outline", kXY);
  sk->AddEntity(sketch::Circle{{3.0, 2.0}, r});
  sketch::Line axis{{-10.0, 0.0}, {10.0, 0.0}};
  axis.construction = true;
  sk->AddEntity(axis);
  doc->AddFeature(std::move(sk));
  REQUIRE(doc->Regenerate());
  return doc;
}

uint64_t OutlineId(const Document& source) {
  return source.GetFeatures().back()->GetId();
}

// A host with a Derived of the outline (slot 7, placed `at`), a sketch on
// it projecting every entity, and that sketch extruded 2 mm.
void BuildOnOutline(Document& host, const Document& source,
                    glm::dvec3 at = glm::dvec3(0.0)) {
  auto d = std::make_unique<DerivedFeature>("Outline copy", 7);
  d->sourceName = "Servo";
  d->sketches = {OutlineId(source)};
  d->position = at;
  REQUIRE(derived::TakeSnapshot(*d, source, host).empty());
  REQUIRE(d->snapshot.empty()); // a sketch named: bodies only by name
  REQUIRE(d->sketchSnapshot.size() == 1);
  host.AddFeature(std::move(d));
  const auto* added = dynamic_cast<const DerivedFeature*>(
      host.GetFeature(host.FeatureCount() - 1));
  const DerivedSketch& copied = added->sketchSnapshot.front();
  auto sk =
      std::make_unique<SketchFeature>("On outline", added->PlacedPlane(copied));
  sk->planeRef = added->GetId();
  sk->planeRefSketch = copied.sourceSketch;
  for (const sketch::Entity& e : copied.entities)
    sk->AddExternalGeometry(
        ElementRef{
            added->GetId(),
            added->SketchEntityName(copied.sourceSketch, sketch::EntityId(e))},
        sketch::ExternalKind::Edge);
  host.AddFeature(std::move(sk));
  const uint64_t skId = host.GetFeature(host.FeatureCount() - 1)->GetId();
  host.AddFeature(
      std::make_unique<ExtrudeFeature>("Pad", skId, 2.0, ExtrudeMode::NewBody));
  REQUIRE(host.Regenerate());
}

} // namespace

TEST_CASE("a copied sketch is projected as it is drawn, and a part built on "
          "it regenerates with the source absent",
          "[derived][sketch]") {
  auto source = MakeSketchSource();
  Document host;
  BuildOnOutline(host, *source, glm::dvec3(0.0, 0.0, 10.0));
  for (const auto& f : host.GetFeatures())
    INFO(f->GetName() << ": " << f->GetError());
  REQUIRE(host.GetBodies().size() == 1);
  CHECK_THAT(host.GetBodies()[0].shape.Volume(),
             WithinRel(M_PI * 16.0 * 2.0, 1e-6));
  // The projected circle is a profile (not construction), the line stays
  // construction, both solver-fixed through `external`; the sketch stands
  // where the copy is placed.
  const auto* on = dynamic_cast<const SketchFeature*>(host.GetFeature(1));
  REQUIRE(on != nullptr);
  CHECK_THAT(on->plane.GetOrigin().z, WithinAbs(10.0, 1e-12));
  int circles = 0, constructionLines = 0;
  for (const sketch::Entity& e : on->entities) {
    if (std::holds_alternative<sketch::Circle>(e) && !sketch::IsConstruction(e))
      circles++;
    if (std::holds_alternative<sketch::Line>(e) && sketch::IsConstruction(e))
      constructionLines++;
  }
  CHECK(circles == 1);
  CHECK(constructionLines == 1);

  // Saved and opened with no source anywhere: a pure function of its file.
  const fs::path path = TempPath("derived-sketch-roundtrip.json");
  REQUIRE(testio::Save(host, path.string()));
  auto reloaded = testio::Load(path.string());
  REQUIRE(reloaded);
  REQUIRE(reloaded->GetBodies().size() == 1);
  CHECK_THAT(reloaded->GetBodies()[0].shape.Volume(),
             WithinRel(M_PI * 16.0 * 2.0, 1e-6));
  const auto* back =
      dynamic_cast<const DerivedFeature*>(reloaded->GetFeature(0));
  REQUIRE(back != nullptr);
  CHECK(back->sketches == std::vector<uint64_t>{OutlineId(*source)});
  CHECK(back->sourceKey ==
        dynamic_cast<const DerivedFeature*>(host.GetFeature(0))->sourceKey);
  CHECK(back->follow);
  std::error_code ec;
  fs::remove(path, ec);
}

TEST_CASE("the freshness key is the copied content, not the source's JSON",
          "[derived][sketch]") {
  auto source = MakeSketchSource();
  Document host;
  BuildOnOutline(host, *source);
  const auto* d = dynamic_cast<const DerivedFeature*>(host.GetFeature(0));
  REQUIRE(d != nullptr);
  REQUIRE(!derived::IsStale(*d, *source, host));

  // The source read back from a file whose sketch carries a key this build
  // writes no more and ignores (`next_entity_id`): the old stamp, a hash of
  // the source's JSON, moved with keys like it; the content did not.
  const size_t outline = source->FeatureCount() - 1;
  nlohmann::json j = DocumentIO::FeatureToJson(*source->GetFeature(outline));
  j["next_entity_id"] = 4242;
  REQUIRE(source->ReplaceFeature(outline, DocumentIO::FeatureFromJson(j)));
  REQUIRE(source->Regenerate());
  CHECK(!derived::IsStale(*d, *source, host));

  // A feature that adds nothing the copy holds moves the tip, not the key.
  const size_t tip = source->TipChainHash();
  source->AddFeature(std::make_unique<SketchFeature>("Doodle", kXY));
  REQUIRE(source->Regenerate());
  CHECK(source->TipChainHash() != tip);
  CHECK(!derived::IsStale(*d, *source, host));

  // An edit to what it copies is a change.
  auto* sk = dynamic_cast<SketchFeature*>(source->GetFeature(outline));
  REQUIRE(sk != nullptr);
  std::get<sketch::Circle>(sk->entities[0]).radius = 4.5;
  REQUIRE(source->Regenerate());
  CHECK(derived::IsStale(*d, *source, host));

  // A file from before v193 records no key: it is computed from the
  // snapshot, and agrees with the one recorded.
  DerivedFeature unrecorded = *d;
  unrecorded.sourceKey = 0;
  CHECK(derived::StoredKey(unrecorded, host) == d->sourceKey);
}

TEST_CASE("a copied sketch names what it cannot find", "[derived][sketch]") {
  auto source = MakeSketchSource();
  Document host;
  DerivedFeature d("Copy", 7);
  d.sketches = {999};
  CHECK_THAT(derived::TakeSnapshot(d, *source, host),
             ContainsSubstring("no sketch with id 999") &&
                 ContainsSubstring("Outline"));
  d.sketches.clear();
  d.sketchNames = {"Gasket"};
  CHECK_THAT(derived::TakeSnapshot(d, *source, host),
             ContainsSubstring("no sketch named 'Gasket'"));
}

TEST_CASE("an entity put onto a plane facing the other way is the same curve",
          "[derived][sketch]") {
  // The copy's plane and a sketch's on it can face opposite ways (a lid
  // drawn on the underside); a counter-clockwise arc then runs clockwise,
  // and must still be the same points in space.
  const SketchPlane up(glm::dvec3(0, 0, 5), glm::dvec3(0, 0, 1),
                       glm::dvec3(1, 0, 0));
  const SketchPlane down(glm::dvec3(2, 1, 5), glm::dvec3(0, 0, -1),
                         glm::dvec3(0, 1, 0));
  sketch::Arc arc{{1.0, 1.0}, 3.0, 0.2, 1.9};
  const auto put = sketch::ProjectEntity(arc, up, down);
  REQUIRE(put.has_value());
  const auto* out = std::get_if<sketch::Arc>(&*put);
  REQUIRE(out != nullptr);
  const auto at = [](const SketchPlane& p, const sketch::Arc& a, double t) {
    return p.PlaneToWorld(a.center +
                          a.radius * glm::dvec2(std::cos(t), std::sin(t)));
  };
  const double mid = 0.5 * (arc.startAngle + arc.endAngle);
  const double outMid = 0.5 * (out->startAngle + out->endAngle);
  CHECK(glm::length(at(up, arc, mid) - at(down, *out, outMid)) < 1e-9);
  // The ends swap: the source's start is where the copy ends.
  CHECK(glm::length(at(up, arc, arc.startAngle) -
                    at(down, *out, out->endAngle)) < 1e-9);
  CHECK(glm::length(at(up, arc, arc.endAngle) -
                    at(down, *out, out->startAngle)) < 1e-9);
}

// How tests/golden/v193-derived-sketch.json was made: the outline sketch of
// the servo copied (follow off), a sketch standing on the copy projecting
// all of it, and that sketch padded. Set LOBOLE_WRITE_GOLDEN=<path> to write
// it again.
TEST_CASE("the v193 derived-sketch golden builds from this recipe",
          "[derived][sketch]") {
  auto source = MakeSketchSource();
  Document host;
  BuildOnOutline(host, *source);
  auto* d = dynamic_cast<DerivedFeature*>(host.GetFeature(0));
  REQUIRE(d != nullptr);
  d->follow = false;
  REQUIRE(host.Regenerate());
  const char* out = std::getenv("LOBOLE_WRITE_GOLDEN");
  const fs::path path =
      out ? fs::path(out) : TempPath("derived-vnext-sketch.json");
  REQUIRE(testio::Save(host, path.string()));
  auto reloaded = testio::Load(path.string());
  REQUIRE(reloaded);
  REQUIRE(reloaded->GetBodies().size() == 1);
  CHECK_THAT(reloaded->GetBodies()[0].shape.Volume(),
             WithinRel(M_PI * 16.0 * 2.0, 1e-6));
  const auto* back =
      dynamic_cast<const DerivedFeature*>(reloaded->GetFeature(0));
  REQUIRE(back != nullptr);
  CHECK(!back->follow);
  if (!out) {
    std::error_code ec;
    fs::remove(path, ec);
  }
}

TEST_CASE("a copied sketch is behind its source when only a spline's knots "
          "changed",
          "[derived][sketch][spline]") {
  // The knots are the curve as much as the poles are: a key that read the
  // poles alone kept a copy of the old curve and called it current.
  auto source = MakeSource();
  auto sk = std::make_unique<SketchFeature>("Curve", kXY);
  sketch::BSpline s{{{0, 0}, {3, 4}, {6, 5}, {9, 1}, {12, 3}}, 3};
  s.knots = {0, 0, 0, 0, 0.4, 2, 2, 2, 2};
  const uint32_t sp = sk->AddEntity(s);
  source->AddFeature(std::move(sk));
  REQUIRE(source->Regenerate());
  Document host;
  auto d = std::make_unique<DerivedFeature>("Curve copy", 7);
  d->sourceName = "Servo";
  d->sketches = {source->GetFeatures().back()->GetId()};
  REQUIRE(derived::TakeSnapshot(*d, *source, host).empty());
  REQUIRE(d->sketchSnapshot.size() == 1);
  REQUIRE(!derived::IsStale(*d, *source, host));
  auto* src = dynamic_cast<SketchFeature*>(source->GetFeatures().back().get());
  std::get<sketch::BSpline>(src->entities[src->IndexOfEntity(sp)]).knots = {
      0, 0, 0, 0, 1.6, 2, 2, 2, 2};
  REQUIRE(source->Regenerate());
  CHECK(derived::IsStale(*d, *source, host));
}

// A face a later cut made (a drilled port) keeps the cut's tag in its NAME
// and lives on the body the cut went into, whose creating feature is what a
// reference's feature_id names (docs/modeling/toponaming.md). A mate that
// names the cut's id instead is told which id the face is on, not "no body
// created by feature N".
TEST_CASE("a mate on a drilled face names the body's feature",
          "[assembly][toponaming]") {
  auto part = std::make_unique<Document>();
  part->AddFeature(std::make_unique<BoxFeature>(
      "Block", glm::vec3(0, 0, -10.0f), 20.0, 20.0, 10.0));
  const uint64_t blockId = part->GetFeature(0)->GetId();
  SketchPlane plane(glm::vec3(0, 0, 0), glm::vec3(0, 0, 1), glm::vec3(1, 0, 0));
  auto sk = std::make_unique<SketchFeature>("Centres", plane);
  sk->AddEntity(sketch::Point{glm::vec2(10.0f, 10.0f)});
  part->AddFeature(std::move(sk));
  const uint64_t skId = part->GetFeature(1)->GetId();
  part->AddFeature(
      std::make_unique<HoleFeature>("Drill", skId, HoleKind::Simple, 4.0, 6.0));
  const uint64_t drillId = part->GetFeature(2)->GetId();
  REQUIRE(part->Regenerate());
  REQUIRE(part->GetBodies().size() == 1);
  const Body& body = part->GetBodies()[0];
  CHECK(body.createdBy == blockId);
  std::string bore;
  for (const auto& [index, name] : body.elementMap.names)
    if (name.rfind(std::to_string(drillId) + "/", 0) == 0 &&
        name.find("bore") != std::string::npos)
      bore = name;
  REQUIRE(!bore.empty());

  AssemblyDocument asmDoc;
  Occurrence occ;
  occ.name = "block";
  occ.partId = 2;
  const uint64_t occId = asmDoc.AddOccurrence(occ);
  const assembly::PartResolver partById = [&](uint64_t id,
                                              uint64_t) -> const Document* {
    return id == 2 ? part.get() : nullptr;
  };
  Connector c;
  c.occurrenceId = occId;
  c.anchor.face = ElementRef{drillId, bore};
  std::string why;
  CHECK_FALSE(assembly::ConnectorLocalFrame(c, asmDoc, partById, &why));
  CHECK_THAT(
      why, ContainsSubstring("{feature_id: " + std::to_string(blockId) + "}"));
  c.anchor.face = ElementRef{blockId, bore};
  why.clear();
  CHECK(assembly::ConnectorLocalFrame(c, asmDoc, partById, &why).has_value());
  INFO(why);
}

TEST_CASE("a reference part stamps all bodies at regen end, preserves internal "
          "booleans and reversal, and weighs nothing",
          "[derived]") {
  // Multi-feature reference part: a Box cut by a hole must still cut cleanly
  // during regeneration before stampReference marks the output reference.
  auto skel = std::make_unique<Document>();
  skel->SetParameter("w", "20");
  auto box = std::make_unique<BoxFeature>("Envelope", glm::vec3(0.0f), 20.0,
                                          20.0, 10.0);
  box->width.expr = "w";
  box->SetMaterial("steel");
  skel->AddFeature(std::move(box));
  auto holeSk = std::make_unique<SketchFeature>("HoleSk", kXY);
  holeSk->AddEntity(sketch::Point{glm::vec2(10.0f, 10.0f)});
  skel->AddFeature(std::move(holeSk));
  const uint64_t holeSkId = skel->GetFeature(1)->GetId();
  skel->AddFeature(std::make_unique<HoleFeature>("Center", holeSkId,
                                                 HoleKind::Simple, 6.0, 10.0));
  skel->AddFeature(
      std::make_unique<FrameFeature>("Mount", FrameKind::Explicit));
  REQUIRE(skel->Regenerate());
  REQUIRE(skel->GetBodies().size() == 1);
  const double fullVolume = skel->GetBodies()[0].shape.Volume();
  CHECK(fullVolume < 4000.0); // hole actually cut through the 20x20x10 block
  CHECK_FALSE(skel->GetBodies()[0].reference);

  // Also keep a Derived ghost inside `skel` to confirm toggling reference off
  // restores the Derived ghost flag rather than wiping it.
  auto donor = MakeSource();
  Derive(*skel, *donor, /*reference=*/true);
  REQUIRE(skel->GetBodies().size() == 3);
  CHECK_FALSE(skel->GetBodies()[0].reference);
  CHECK(skel->GetBodies()[1].reference);

  skel->SetReference(true);
  CHECK(skel->IsReference());
  REQUIRE(skel->GetBodies().size() == 3);
  for (const Body& b : skel->GetBodies())
    CHECK(b.reference);
  const auto zeroMass = Measure::MassOfBodies(skel->GetBodies());
  REQUIRE(zeroMass);
  CHECK(zeroMass->volume == 0.0);
  CHECK(zeroMass->massG == 0.0);

  // Toggling off through CopyWithGeometry (baked tip cache path) must restore
  // natural reference flags: envelope non-reference, Derived bodies still
  // ghost.
  auto copy = Document::CopyWithGeometry(*skel);
  REQUIRE(copy->IsReference());
  copy->SetReference(false);
  CHECK_FALSE(copy->IsReference());
  REQUIRE(copy->GetBodies().size() == 3);
  CHECK_FALSE(copy->GetBodies()[0].reference);
  CHECK(copy->GetBodies()[1].reference);
  CHECK(copy->GetBodies()[2].reference);
  const auto restoredMass = Measure::MassOfBodies(copy->GetBodies());
  REQUIRE(restoredMass);
  CHECK_THAT(restoredMass->volume, WithinRel(fullVolume, 1e-6));

  // Round-trip save/load (.json and .lob), plus 0-body reference part and
  // non-boolean refusal.
  for (const char* file : {"ref-part-rt.json", "ref-part-rt.lob"}) {
    const fs::path path = TempPath(file);
    REQUIRE(testio::Save(*skel, path.string()));
    auto loaded = testio::Load(path.string());
    REQUIRE(loaded);
    CHECK(loaded->IsReference());
    REQUIRE(loaded->GetBodies().size() == 3);
    for (const Body& b : loaded->GetBodies())
      CHECK(b.reference);
    std::error_code ec;
    fs::remove_all(path, ec);
  }
  {
    const fs::path badPath = TempPath("bad-ref-part.json");
    const nlohmann::json bad = {{"format", "designer-document"},
                                {"version", 275},
                                {"reference", "yes"},
                                {"features", nlohmann::json::array()}};
    REQUIRE(DocumentIO::WriteTextAtomic(badPath, bad.dump()));
    const auto res = DocumentIO::Load(badPath.string());
    std::error_code ec;
    fs::remove(badPath, ec);
    CHECK(!res.has_value());
    if (!res)
      CHECK_THAT(res.error(), ContainsSubstring("reference"));
  }

  // Zero-body reference part (Frame-only skeleton) + assembly MassProperties
  // omits both 0-body and solid reference parts cleanly.
  auto zeroBodySkel = std::make_unique<Document>();
  zeroBodySkel->AddFeature(
      std::make_unique<FrameFeature>("OriginFrame", FrameKind::Explicit));
  zeroBodySkel->SetReference(true);
  CHECK(zeroBodySkel->IsReference());
  CHECK(zeroBodySkel->GetBodies().empty());

  auto realBox = std::make_unique<Document>();
  auto rb = std::make_unique<BoxFeature>("Bracket", glm::vec3(0.0f), 10.0, 10.0,
                                         10.0);
  rb->SetMaterial("steel");
  realBox->AddFeature(std::move(rb));
  REQUIRE(realBox->Regenerate());

  AssemblyDocument asmDoc;
  Occurrence occReal;
  occReal.name = "Bracket";
  occReal.partId = 1;
  occReal.fixed = true;
  asmDoc.AddOccurrence(occReal);
  Occurrence occZeroRef;
  occZeroRef.name = "ZeroSkel";
  occZeroRef.partId = 2;
  occZeroRef.fixed = true;
  asmDoc.AddOccurrence(occZeroRef);
  Occurrence occSolidRef;
  occSolidRef.name = "SolidSkel";
  occSolidRef.partId = 3;
  occSolidRef.fixed = true;
  asmDoc.AddOccurrence(occSolidRef);

  const auto resolve = [&](uint64_t id, uint64_t) -> const Document* {
    if (id == 1)
      return realBox.get();
    if (id == 2)
      return zeroBodySkel.get();
    if (id == 3)
      return skel.get();
    return nullptr;
  };
  const assembly::AssemblyMass am = assembly::MassProperties(asmDoc, resolve);
  REQUIRE(am.occurrences.size() == 1);
  CHECK(am.occurrences[0].name == "Bracket");
  CHECK_THAT(am.volume, WithinRel(1000.0, 1e-6));
}

// A reference part's bake holds every body as a ghost -- the part's flag is
// stamped on all of them. Read back, each body's OWN flag must survive it:
// the reopen once rebuilt that flag from Derived features alone, so a
// ConvexHull envelope (v277) and a mirror's reflection of it (v288) came
// back as matter, and turning the part's reference off fused and weighed
// them -- only after a reopen from the bake.
TEST_CASE("a reference part reopened from its bake keeps each body's own "
          "reference flag",
          "[derived][baked]") {
  auto part = std::make_unique<Document>();
  part->AddFeature(
      std::make_unique<BoxFeature>("Box", glm::vec3(2, 0, 0), 2.0, 2.0, 2.0));
  const uint64_t box = part->GetFeature(0)->GetId();
  auto hull = std::make_unique<ConvexHullFeature>("Envelope",
                                                  std::vector<uint64_t>{box});
  hull->reference = true;
  part->AddFeature(std::move(hull));
  const uint64_t env = part->GetFeature(1)->GetId();
  auto mir = std::make_unique<PatternFeature>("Mir", PatternKind::Mirror, env);
  mir->basePlane = PlaneType::YZ;
  part->AddFeature(std::move(mir));
  REQUIRE(part->Regenerate());
  REQUIRE(part->GetBodies().size() == 3);
  const std::vector<bool> natural{false, true, true};
  for (size_t i = 0; i < natural.size(); i++)
    CHECK(part->GetBodies()[i].reference == natural[i]);
  const double boxMm3 = 8.0;

  part->SetReference(true);
  const fs::path path = TempPath("ref-part-natural.lob");
  REQUIRE(testio::Save(*part, path.string()));
  auto loaded = testio::Load(path.string());
  std::error_code ec;
  fs::remove_all(path, ec);
  REQUIRE(loaded);
  REQUIRE(loaded->IsReference());
  // Read from the bake, not rebuilt: what the bug needed.
  CHECK(loaded->LastRegenStats().executed == 0);
  REQUIRE(loaded->GetBodies().size() == 3);
  for (const Body& b : loaded->GetBodies())
    CHECK(b.reference);

  SECTION("turning the part's reference off") { loaded->SetReference(false); }
  SECTION("a copy of it, turned off") {
    loaded = Document::CopyWithGeometry(*loaded);
    loaded->SetReference(false);
  }
  REQUIRE(loaded->GetBodies().size() == 3);
  for (size_t i = 0; i < natural.size(); i++) {
    INFO("body " << i);
    CHECK(loaded->GetBodies()[i].reference == natural[i]);
  }
  const auto mass = Measure::MassOfBodies(loaded->GetBodies());
  REQUIRE(mass);
  CHECK_THAT(mass->volume, WithinRel(boxMm3, 1e-6));
}
