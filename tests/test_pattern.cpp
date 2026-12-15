// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "CostCheck.h"
#include "SameCore.h"
#include "TestIO.h"
#include "core/Document.h"
#include "core/ElementHistory.h"
#include "core/Feature.h"
#include "core/FeatureTrial.h"
#include "core/MassProps.h"
#include "core/features/ConvexHullFeature.h"
#include "core/features/CurveFeature.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/HoleFeature.h"
#include "core/features/PatternFeature.h"
#include "core/features/SketchFeature.h"
#include "core/features/SweepFeature.h"
#include "core/io/Serialization.h"

#include <ctime>
#include <filesystem>

using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;
namespace fs = std::filesystem;

// Total volume across all bodies.
static double TotalVolume(const Document& doc) {
  double v = 0.0;
  for (const auto& b : doc.GetBodies())
    v += b.shape.Volume();
  return v;
}

static uint64_t AddBox(Document& doc, const char* name, glm::vec3 pos,
                       double s) {
  doc.AddFeature(std::make_unique<BoxFeature>(name, pos, s, s, s));
  return doc.GetFeature(doc.FeatureCount() - 1)->GetId();
}

// --- Linear ------------------------------------------------------------------

TEST_CASE("Linear pattern of disjoint instances yields separate bodies",
          "[pattern]") {
  Document doc;
  uint64_t box = AddBox(doc, "A", {0, 0, 0}, 2.0); // [0,2]^3, vol 8
  auto pat = std::make_unique<PatternFeature>("Arr", PatternKind::Linear, box);
  pat->axis.kind = AxisRef::Kind::X;
  pat->count = 3;
  pat->spacing = 5.0; // 5 apart, 2 wide -> disjoint
  doc.AddFeature(std::move(pat));

  REQUIRE(doc.GetBodies().size() == 3); // seed consumed, 3 instances
  CHECK_THAT(TotalVolume(doc), WithinRel(24.0, 1e-4));
}

TEST_CASE("Linear pattern of touching instances fuses into one body",
          "[pattern]") {
  Document doc;
  uint64_t box = AddBox(doc, "A", {0, 0, 0}, 2.0);
  auto pat = std::make_unique<PatternFeature>("Arr", PatternKind::Linear, box);
  pat->axis.kind = AxisRef::Kind::X;
  pat->count = 3;
  pat->spacing = 1.0; // overlap: [0,2],[1,3],[2,4] -> contiguous [0,4]
  doc.AddFeature(std::move(pat));

  REQUIRE(doc.GetBodies().size() == 1);
  CHECK_THAT(doc.GetBodies()[0].shape.Volume(), WithinRel(16.0, 1e-4)); // 4x2x2
}

// --- Circular ----------------------------------------------------------------

TEST_CASE("Circular pattern arrays around an axis", "[pattern]") {
  Document doc;
  uint64_t box = AddBox(doc, "A", {2, -0.5, -0.5}, 1.0); // offset from Z, vol 1
  auto pat =
      std::make_unique<PatternFeature>("Arr", PatternKind::Circular, box);
  pat->axis.kind = AxisRef::Kind::Z; // rotate about global Z through origin
  pat->count = 4;
  pat->angleDeg = 90.0; // 0/90/180/270 -> four disjoint instances
  doc.AddFeature(std::move(pat));

  REQUIRE(doc.GetBodies().size() == 4);
  CHECK_THAT(TotalVolume(doc), WithinRel(4.0, 1e-4));
}

// --- Mirror ------------------------------------------------------------------

TEST_CASE("Mirror across a plane the body is clear of yields two bodies",
          "[pattern]") {
  Document doc;
  uint64_t box = AddBox(doc, "A", {1, 0, 0}, 2.0); // [1,3]^3, clear of x=0
  auto pat = std::make_unique<PatternFeature>("Mir", PatternKind::Mirror, box);
  pat->basePlane = PlaneType::YZ; // the x=0 plane
  doc.AddFeature(std::move(pat));

  REQUIRE(doc.GetBodies().size() == 2); // original + reflection, disjoint
  CHECK_THAT(TotalVolume(doc), WithinRel(16.0, 1e-4));
}

TEST_CASE("Mirror of a body touching the plane merges into one body",
          "[pattern]") {
  Document doc;
  uint64_t box = AddBox(doc, "A", {0, 0, 0}, 2.0); // face on x=0
  auto pat = std::make_unique<PatternFeature>("Mir", PatternKind::Mirror, box);
  pat->basePlane = PlaneType::YZ;
  doc.AddFeature(std::move(pat));

  REQUIRE(doc.GetBodies().size() == 1); // [-2,2]x[0,2]x[0,2]
  CHECK_THAT(doc.GetBodies()[0].shape.Volume(), WithinRel(16.0, 1e-4));
}

// A coil (reference part 30) mirrored about YZ crosses its reflection, and
// the kernel's fuse of the two came back EMPTY: the mirror kept a body of
// volume 0 as the seed's and said nothing (the action matrix's
// reference/30-coil body.mirror). About XZ it kept a third of a turn. A
// mirror's union is checked as an Add's is: it keeps at least the seed, or
// it fails, saying why
// (docs/modeling/README.md#a-boolean-is-checked-before-it-is-kept).
TEST_CASE("Mirror of a coil across its own crossing never loses the coil",
          "[pattern]") {
  const PlaneType plane = GENERATE(PlaneType::YZ, PlaneType::XZ);
  Document doc;
  auto helix = std::make_unique<CurveFeature>("Helix", Curve3DKind::Helix);
  helix->radius = 10.0;
  helix->pitch = 5.0;
  helix->turns = 3.0;
  doc.AddFeature(std::move(helix));
  const uint64_t path = doc.GetFeature(0)->GetId();
  auto sk = std::make_unique<SketchFeature>(
      "Section",
      SketchPlane(glm::vec3(10, 0, 0), glm::vec3(0, 62.83185307179586, 5),
                  glm::vec3(1, 0, 0)));
  sk->AddEntity(sketch::Circle{{0, 0}, 1.0});
  doc.AddFeature(std::move(sk));
  const uint64_t prof = doc.GetFeature(1)->GetId();
  doc.AddFeature(std::make_unique<SweepFeature>("Coil", prof, path));
  const uint64_t coil = doc.GetFeature(2)->GetId();
  REQUIRE(doc.GetBodies().size() == 1);
  const double seed = doc.GetBodies()[0].shape.Volume();
  REQUIRE(seed > 500.0); // pi r^2 L, L = 3 x 63.0

  auto pat = std::make_unique<PatternFeature>("Mir", PatternKind::Mirror, coil);
  pat->basePlane = plane;
  doc.AddFeature(std::move(pat));
  const Feature* mirror = doc.GetFeature(3);
  if (!mirror->GetError().empty()) {
    // Refused: the coil is left as it was.
    REQUIRE(doc.GetBodies().size() == 1);
    CHECK_THAT(doc.GetBodies()[0].shape.Volume(), WithinRel(seed, 1e-9));
    return;
  }
  // Built: the seed and its reflection, at least the coil's matter.
  double total = 0.0;
  for (const Body& b : doc.GetBodies()) {
    CHECK(b.shape.Volume() > 1e-3 * seed);
    total += b.shape.Volume();
  }
  CHECK(total >= seed * (1.0 - 1e-6));
  CHECK(total <= 2.0 * seed * (1.0 + 1e-6));
}

// The same mirror through add_feature's trial (trial::TryOnACopy,
// core/FeatureTrial.h): a Pattern is tried on a copy of the part as a Draft
// or a Shell is, so the mirror the kernel cannot fuse is refused with its
// own error and the coil left as it was -- not committed broken, as the
// action matrix's reference/30-coil body.mirror was. A linear pattern of
// the coil builds on the copy and hands the part its evaluation, so
// committing it builds nothing again.
TEST_CASE("A Pattern is tried on a copy: a mirror that cannot fuse is "
          "refused, a pattern that builds is not built twice",
          "[pattern]") {
  Document doc;
  auto helix = std::make_unique<CurveFeature>("Helix", Curve3DKind::Helix);
  helix->radius = 10.0;
  helix->pitch = 5.0;
  helix->turns = 3.0;
  doc.AddFeature(std::move(helix));
  const uint64_t path = doc.GetFeature(0)->GetId();
  auto sk = std::make_unique<SketchFeature>(
      "Section",
      SketchPlane(glm::vec3(10, 0, 0), glm::vec3(0, 62.83185307179586, 5),
                  glm::vec3(1, 0, 0)));
  sk->AddEntity(sketch::Circle{{0, 0}, 1.0});
  doc.AddFeature(std::move(sk));
  const uint64_t prof = doc.GetFeature(1)->GetId();
  doc.AddFeature(std::make_unique<SweepFeature>("Coil", prof, path));
  const uint64_t coil = doc.GetFeature(2)->GetId();
  REQUIRE(doc.GetBodies().size() == 1);
  const uint64_t revision = doc.Revision();

  PatternFeature mirror("Mir", PatternKind::Mirror, coil);
  mirror.basePlane = PlaneType::YZ;
  REQUIRE(trial::TriedOnACopy(mirror));
  const trial::Outcome no = trial::TryOnACopy(doc, mirror, std::nullopt);
  INFO(no.message);
  REQUIRE(no.kind == trial::Outcome::Kind::Refused);
  CHECK_THAT(no.message,
             Catch::Matchers::StartsWith("Pattern refused: ") &&
                 Catch::Matchers::EndsWith("The document is unchanged"));
  CHECK(doc.FeatureCount() == 3);
  CHECK(doc.Revision() == revision);

  PatternFeature row("Row", PatternKind::Linear, coil);
  row.axis.kind = AxisRef::Kind::X;
  row.count = 2;
  row.spacing = 30.0;
  REQUIRE(trial::TryOnACopy(doc, row, std::nullopt).kind ==
          trial::Outcome::Kind::Built);
  doc.AddFeature(row.Clone());
  CHECK(doc.GetFeature(3)->GetError().empty());
  CHECK(doc.GetBodies().size() == 2);
  CHECK(doc.LastRegenStats().executed == 0); // the pattern too: adopted
}

// --- Expressions -------------------------------------------------------------

TEST_CASE("Expression-driven count and spacing follow parameter edits",
          "[pattern]") {
  Document doc;
  doc.SetParameter("n", "3");
  doc.SetParameter("gap", "5");
  uint64_t box = AddBox(doc, "A", {0, 0, 0}, 2.0);
  auto pat = std::make_unique<PatternFeature>("Arr", PatternKind::Linear, box);
  pat->axis.kind = AxisRef::Kind::X;
  pat->count.expr = "n";
  pat->spacing.expr = "gap";
  doc.AddFeature(std::move(pat));
  REQUIRE(doc.GetBodies().size() == 3);

  doc.SetParameter("n", "5");
  CHECK(doc.GetBodies().size() == 5); // count follows the variable
  CHECK_THAT(TotalVolume(doc), WithinRel(40.0, 1e-4));
}

TEST_CASE("A count that comes out fractional is refused, not rounded",
          "[pattern]") {
  Document doc;
  doc.SetParameter("n", "5");
  uint64_t box = AddBox(doc, "A", {0, 0, 0}, 2.0);
  auto pat = std::make_unique<PatternFeature>("Arr", PatternKind::Linear, box);
  pat->axis.kind = AxisRef::Kind::X;
  pat->count.expr = "n";
  pat->spacing = 5.0;
  PatternFeature* f = pat.get();
  doc.AddFeature(std::move(pat));
  REQUIRE(doc.GetBodies().size() == 5);

  doc.SetParameter("n", "5 / 2"); // 2.5 copies is not a pattern
  CHECK(f->GetError().find("2.5") != std::string::npos);
  // The last good count stands; nothing was rounded to 2 or 3.
  CHECK(f->count == 5);

  doc.SetParameter("n", "0"); // below the seed: refused, not made 1
  CHECK(f->GetError().find("got 0") != std::string::npos);
}

// --- Failure + serialization -------------------------------------------------

TEST_CASE("A pattern with a missing source fails", "[pattern]") {
  Document doc;
  AddBox(doc, "A", {0, 0, 0}, 2.0);
  auto pat = std::make_unique<PatternFeature>("Arr", PatternKind::Linear, 9999);
  pat->axis.kind = AxisRef::Kind::X;
  doc.AddFeature(std::move(pat));
  CHECK_FALSE(doc.Regenerate());
}

TEST_CASE("Pattern round-trips through JSON", "[pattern]") {
  const fs::path path =
      fs::temp_directory_path() / "designer_pattern_test.json";
  {
    Document doc;
    doc.SetParameter("n", "4");
    uint64_t box = AddBox(doc, "A", {0, 0, 0}, 2.0);
    auto pat =
        std::make_unique<PatternFeature>("Arr", PatternKind::Linear, box);
    pat->axis.kind = AxisRef::Kind::X;
    pat->count.expr = "n";
    pat->spacing = 5.0;
    doc.AddFeature(std::move(pat));
    REQUIRE(testio::Save(doc, path.string()));
  }
  const auto loaded = testio::Load(path.string());
  REQUIRE(loaded != nullptr);
  auto* pat = dynamic_cast<PatternFeature*>(loaded->GetFeature(1));
  REQUIRE(pat != nullptr);
  CHECK(pat->kind == PatternKind::Linear);
  CHECK(pat->count.expr == "n");
  CHECK(pat->axis.kind == AxisRef::Kind::X);
  CHECK(loaded->GetBodies().size() == 4);
  fs::remove(path);
}

TEST_CASE("Pattern regeneration is deterministic", "[pattern]") {
  Document doc;
  uint64_t box = AddBox(doc, "A", {0, 0, 0}, 2.0);
  auto pat = std::make_unique<PatternFeature>("Arr", PatternKind::Linear, box);
  pat->axis.kind = AxisRef::Kind::X;
  pat->count = 3;
  pat->spacing = 5.0;
  doc.AddFeature(std::move(pat));
  const double v1 = TotalVolume(doc);
  doc.Regenerate();
  CHECK_THAT(TotalVolume(doc), WithinAbs(v1, 1e-9));
}

TEST_CASE("A pattern with a missing source reports why", "[pattern][error]") {
  Document doc;
  auto pat = std::make_unique<PatternFeature>("Pat", PatternKind::Linear, 9999);
  pat->count = 3;
  doc.AddFeature(std::move(pat));
  CHECK_FALSE(doc.Regenerate());
  const std::string err = doc.GetFeature(0)->GetError();
  CHECK(err.find("source body") != std::string::npos);
}

// --- Pattern of a CUT (R14) --------------------------------------------------

TEST_CASE("Pattern of a cut replicates the cutter", "[pattern]") {
  // A plate with one drilled hole; the pattern repeats the HOLE, not a body.
  // This used to refuse "source body not found", pushing repeated holes into
  // one multi-loop sketch and throwing the pattern's design intent away.
  Document doc;
  doc.AddFeature(
      std::make_unique<BoxFeature>("Plate", glm::vec3(0, 0, 0), 60, 20, 5));
  auto sk =
      std::make_unique<SketchFeature>("HoleSk", SketchPlane(PlaneType::XY));
  sk->AddEntity(sketch::Circle{{10, 10}, 3.0});
  doc.AddFeature(std::move(sk));
  const uint64_t skId = doc.GetFeature(1)->GetId();
  doc.AddFeature(std::make_unique<ExtrudeFeature>("Hole", skId, 5.0,
                                                  ExtrudeMode::Cut, false));
  const uint64_t cutId = doc.GetFeature(2)->GetId();

  auto pat =
      std::make_unique<PatternFeature>("Holes x4", PatternKind::Linear, cutId);
  pat->axis.kind = AxisRef::Kind::X;
  pat->count = 4;
  pat->spacing = 12.0;
  doc.AddFeature(std::move(pat));

  INFO(doc.GetFeature(3)->GetError());
  REQUIRE(doc.GetFeature(3)->GetError().empty());
  REQUIRE(doc.GetBodies().size() == 1);
  const double hole = 3.1415926535897932 * 9.0 * 5.0;
  CHECK_THAT(TotalVolume(doc), WithinRel(6000.0 - 4.0 * hole, 1e-3));

  // Each instance's faces are name-resolvable, suffixed per instance — a
  // fillet or a CAM pick on the third hole has something to hold on to.
  const ElementMap& em = doc.GetBodies()[0].elementMap;
  int suffixed = 0;
  for (const auto& [index, name] : em.names)
    if (name.find('#') != std::string::npos)
      suffixed++;
  CHECK(suffixed >= 3); // the barrel of instances 1..3 (0 is the source cut)
}

TEST_CASE("Pattern of a Hole feature repeats the hole", "[pattern]") {
  // The test above patterns an Extrude CUT; a Hole feature exposed no tool,
  // so patterning one -- a bolt circle -- refused "source body not found".
  Document doc;
  doc.AddFeature(
      std::make_unique<BoxFeature>("Plate", glm::vec3(0, 0, 0), 60, 20, 5));
  auto sk = std::make_unique<SketchFeature>(
      "HoleSk",
      SketchPlane(glm::vec3(0, 0, 5), glm::vec3(0, 0, 1), glm::vec3(1, 0, 0)));
  sk->AddEntity(sketch::Point{{10, 10}});
  doc.AddFeature(std::move(sk));
  const uint64_t skId = doc.GetFeature(1)->GetId();
  auto hole =
      std::make_unique<HoleFeature>("Hole", skId, HoleKind::Simple, 6.0, 5.0);
  hole->through = true;
  doc.AddFeature(std::move(hole));
  const uint64_t holeId = doc.GetFeature(2)->GetId();
  INFO(doc.GetFeature(2)->GetError());
  REQUIRE(doc.GetFeature(2)->GetError().empty());
  const double one = 6000.0 - TotalVolume(doc);
  REQUIRE(one > 100.0);

  auto pat =
      std::make_unique<PatternFeature>("Holes x4", PatternKind::Linear, holeId);
  pat->axis.kind = AxisRef::Kind::X;
  pat->count = 4;
  pat->spacing = 12.0;
  doc.AddFeature(std::move(pat));
  INFO(doc.GetFeature(3)->GetError());
  REQUIRE(doc.GetFeature(3)->GetError().empty());
  CHECK_THAT(TotalVolume(doc), WithinRel(6000.0 - 4.0 * one, 1e-3));
}

TEST_CASE("Pattern of an adding extrude replicates the boss", "[pattern]") {
  // A boss extruded ADD into a plate is fused into the plate's body, so it
  // leaves no body of its own — and patterning it refused "source body not
  // found". A watch's ring of contrate teeth went in as one extrude per
  // tooth because of it. The pattern repeats the boss's TOOL now, fused like
  // the original.
  Document doc;
  doc.AddFeature(
      std::make_unique<BoxFeature>("Plate", glm::vec3(0, 0, 0), 60, 20, 5));
  auto sk =
      std::make_unique<SketchFeature>("BossSk", SketchPlane(PlaneType::XY));
  sk->AddEntity(sketch::Circle{{10, 10}, 2.0});
  doc.AddFeature(std::move(sk));
  const uint64_t skId = doc.GetFeature(1)->GetId();
  doc.AddFeature(std::make_unique<ExtrudeFeature>("Boss", skId, 10.0,
                                                  ExtrudeMode::Add, false));
  const uint64_t bossId = doc.GetFeature(2)->GetId();
  REQUIRE(doc.GetFeature(2)->GetError().empty());

  auto pat = std::make_unique<PatternFeature>("Bosses x4", PatternKind::Linear,
                                              bossId);
  pat->axis.kind = AxisRef::Kind::X;
  pat->count = 4;
  pat->spacing = 12.0;
  doc.AddFeature(std::move(pat));

  INFO(doc.GetFeature(3)->GetError());
  REQUIRE(doc.GetFeature(3)->GetError().empty());
  REQUIRE(doc.GetBodies().size() == 1);
  // Each boss stands 5 mm proud of the 5 mm plate it starts inside.
  const double boss = 3.1415926535897932 * 4.0 * 5.0;
  CHECK_THAT(TotalVolume(doc), WithinRel(6000.0 + 4.0 * boss, 1e-3));
  const ElementMap& em = doc.GetBodies()[0].elementMap;
  int suffixed = 0;
  for (const auto& [index, name] : em.names)
    if (name.find('#') != std::string::npos)
      suffixed++;
  CHECK(suffixed >= 3); // instances 1..3 carry suffixed names
}

TEST_CASE("Pattern of a cut through a MISSING source still says so",
          "[pattern]") {
  Document doc;
  doc.AddFeature(
      std::make_unique<BoxFeature>("Plate", glm::vec3(0, 0, 0), 20, 20, 5));
  auto pat = std::make_unique<PatternFeature>("Ghost", PatternKind::Linear,
                                              uint64_t{999});
  pat->axis.kind = AxisRef::Kind::X;
  pat->count = 2;
  pat->spacing = 5.0;
  doc.AddFeature(std::move(pat));
  CHECK_FALSE(doc.GetFeature(1)->GetError().empty());
}

TEST_CASE("Mirroring a cut mirrors the hole", "[pattern]") {
  // The mirror branch of the cut path — a bracket's two symmetric holes.
  Document doc;
  doc.AddFeature(
      std::make_unique<BoxFeature>("Plate", glm::vec3(-30, 0, 0), 60, 20, 5));
  auto sk =
      std::make_unique<SketchFeature>("HoleSk", SketchPlane(PlaneType::XY));
  sk->AddEntity(sketch::Circle{{20, 10}, 3.0});
  doc.AddFeature(std::move(sk));
  const uint64_t skId = doc.GetFeature(1)->GetId();
  doc.AddFeature(std::make_unique<ExtrudeFeature>("Hole", skId, 5.0,
                                                  ExtrudeMode::Cut, false));
  const uint64_t cutId = doc.GetFeature(2)->GetId();
  auto pat =
      std::make_unique<PatternFeature>("Mirror", PatternKind::Mirror, cutId);
  pat->basePlane = PlaneType::YZ; // x = 0
  doc.AddFeature(std::move(pat));

  INFO(doc.GetFeature(3)->GetError());
  REQUIRE(doc.GetFeature(3)->GetError().empty());
  REQUIRE(doc.GetBodies().size() == 1);
  const double hole = 3.1415926535897932 * 9.0 * 5.0;
  CHECK_THAT(TotalVolume(doc), WithinRel(6000.0 - 2.0 * hole, 1e-3));
}

TEST_CASE("Circular pattern about a custom axis off the origin", "[pattern]") {
  // A unit box beside the axis x = 10, y = 0 (parallel to Z): four copies at
  // 90 degrees land round (10, 0), disjoint, all within 3 mm of it.
  Document doc;
  uint64_t box = AddBox(doc, "A", {12, -0.5, -0.5}, 1.0);
  auto pat =
      std::make_unique<PatternFeature>("Arr", PatternKind::Circular, box);
  pat->axis.kind = AxisRef::Kind::Custom;
  pat->axis.origin = {10.0, 0.0, 0.0};
  pat->axis.direction = {0.0, 0.0, 1.0};
  pat->count = 4;
  pat->angleDeg = 90.0;
  doc.AddFeature(std::move(pat));

  REQUIRE(doc.GetBodies().size() == 4);
  CHECK_THAT(TotalVolume(doc), WithinRel(4.0, 1e-4));
  for (const Body& b : doc.GetBodies()) {
    glm::dvec3 lo, hi;
    b.shape.GetBoundingBox(lo, hi, /*tight=*/true);
    CHECK(std::abs((lo.x + hi.x) / 2 - 10.0) < 3.0);
    CHECK(std::abs((lo.y + hi.y) / 2) < 3.0);
  }
}

// --- A mirror keeps its seeds (docs/modeling/README.md#mirror) --------------

namespace {

double MassOf(const std::vector<Body>& bodies) {
  std::string err;
  const auto m = Measure::MassOfBodies(bodies, &err);
  INFO(err);
  REQUIRE(m.has_value());
  return m->massG;
}

// Every face of `b` carries the mirror's suffix.
bool AllFacesSuffixed(const Body& b) {
  if (b.elementMap.names.empty())
    return false;
  for (const auto& [i, n] : b.elementMap.names)
    if (n.size() < 2 || n.substr(n.size() - 2) != "#m")
      return false;
  return true;
}

} // namespace

TEST_CASE("A mirror of several bodies keeps each seed and names each copy",
          "[pattern]") {
  Document doc;
  const uint64_t a = AddBox(doc, "A", {1, 0, 0}, 2.0);    // vol 8
  const uint64_t b = AddBox(doc, "B", {4, 0, 0}, 1.0);    // vol 1
  const uint64_t c = AddBox(doc, "C", {1, 5, 0}, 3.0);    // vol 27
  const uint64_t keep = AddBox(doc, "D", {1, 9, 0}, 1.0); // not mirrored
  const std::vector<Body> before = doc.GetBodies();
  const auto seedFace = before[0].elementMap.names.begin()->second;

  auto pat = std::make_unique<PatternFeature>("Mir", PatternKind::Mirror, 0);
  pat->basePlane = PlaneType::YZ;
  SECTION("by sources") { pat->sources = {a, b, c}; }
  SECTION("all_bodies, which also takes D") { pat->allBodies = true; }
  const bool all = pat->allBodies;
  doc.AddFeature(std::move(pat));
  REQUIRE(doc.Regenerate());
  const uint64_t mir = doc.GetFeature(doc.FeatureCount() - 1)->GetId();

  const auto& bodies = doc.GetBodies();
  REQUIRE(bodies.size() == (all ? 8u : 7u));
  CHECK_THAT(TotalVolume(doc), WithinRel(all ? 74.0 : 73.0, 1e-6));
  // The seeds are as they were: their feature's, their names.
  for (size_t i = 0; i < before.size(); i++) {
    CHECK(bodies[i].createdBy == before[i].createdBy);
    CHECK(bodies[i].name == before[i].name);
    CHECK(bodies[i].elementMap.names == before[i].elementMap.names);
  }
  // A reference to a seed's face still finds it on the seed's body.
  std::string why;
  CHECK(topo::FindOwningBody(bodies, ElementRef{a, seedFace},
                             topo::ElementKind::Face, "face",
                             &why) == &bodies[0]);
  // Each copy is the Pattern's, named after its seed, its faces "#m".
  for (size_t i = before.size(); i < bodies.size(); i++) {
    const Body& copy = bodies[i];
    CHECK(copy.createdBy == mir);
    const size_t seed = i - before.size();
    CHECK(copy.name == before[seed].name + " #m");
    CHECK(copy.mirrorOf == before[seed].createdBy);
    CHECK(AllFacesSuffixed(copy));
    CHECK_THAT(copy.shape.Volume(),
               WithinRel(before[seed].shape.Volume(), 1e-6));
  }
  (void)keep;
}

// fuzz/11's shape (docs/modeling/README.md#mirror): a seed standing on a
// base as a body of its own, mirrored to stand on the base again. The
// reflection touches the base but not its seed, so the part is three
// bodies: the base, the seed (its own feature's) and the reflection (the
// mirror's). The action matrix once read these as two bodies too many: before
// the mirror kept its seed both cylinders were the mirror's, one
// `created_by` it skips, and the count was three then as well.
TEST_CASE("A reflection touching another body but not its seed stays its own",
          "[pattern]") {
  Document doc;
  const uint64_t base = AddBox(doc, "Base", {-5, 0, 0}, 10.0); // x -5..5
  const uint64_t seed = AddBox(doc, "P1", {2, 3, 10}, 2.0);    // on its top
  auto pat = std::make_unique<PatternFeature>("Mir", PatternKind::Mirror, 0);
  pat->basePlane = PlaneType::YZ;
  pat->sources = {seed};
  doc.AddFeature(std::move(pat));
  REQUIRE(doc.Regenerate());
  const uint64_t mir = doc.GetFeature(doc.FeatureCount() - 1)->GetId();

  const auto& bodies = doc.GetBodies();
  REQUIRE(bodies.size() == 3u);
  CHECK(bodies[0].createdBy == base);
  CHECK(bodies[1].createdBy == seed);
  CHECK(bodies[2].createdBy == mir);
  CHECK(bodies[2].name == "P1 #m");
  CHECK(bodies[2].mirrorOf == seed);
  CHECK_THAT(bodies[0].shape.Volume(), WithinRel(1000.0, 1e-6));
  CHECK_THAT(bodies[1].shape.Volume(), WithinRel(8.0, 1e-6));
  CHECK_THAT(bodies[2].shape.Volume(), WithinRel(8.0, 1e-6));
}

TEST_CASE("A mirror's seed keeps its mass_g and the copy weighs the same",
          "[pattern][mass]") {
  Document doc;
  const uint64_t a = AddBox(doc, "Strap", {1, 0, 0}, 2.0);
  doc.FindFeatureById(a)->SetMaterial("brass");
  doc.FindFeatureById(a)->SetMassOverride(MassOverride{{}, 750.0});
  auto pat = std::make_unique<PatternFeature>("Mir", PatternKind::Mirror, a);
  pat->basePlane = PlaneType::YZ;
  SECTION("the single-source mirror") {}
  SECTION("by sources") {
    pat->sourceId = 0;
    pat->sources = {a};
  }
  doc.AddFeature(std::move(pat));
  REQUIRE(doc.Regenerate());
  REQUIRE(doc.GetBodies().size() == 2);
  CHECK_THAT(MassOf({doc.GetBodies()[0]}), WithinRel(750.0, 1e-9));
  CHECK_THAT(MassOf({doc.GetBodies()[1]}), WithinRel(750.0, 1e-9));
  CHECK(doc.GetBodies()[1].material == "brass");
  // Changed on the seed after the mirror exists (a cache hit): both follow.
  doc.FindFeatureById(a)->SetMassOverride(MassOverride{{}, 400.0});
  doc.FindFeatureById(a)->SetMaterial("steel");
  REQUIRE(doc.Regenerate());
  CHECK_THAT(MassOf(doc.GetBodies()), WithinRel(800.0, 1e-9));
  CHECK(doc.GetBodies()[1].material == "steel");
}

TEST_CASE("A seed fused with its reflection stays the seed's and weighs both "
          "shares",
          "[pattern][mass]") {
  Document doc;
  const uint64_t a = AddBox(doc, "Tab", {0, 0, 0}, 2.0); // a face on x = 0
  doc.FindFeatureById(a)->SetMassOverride(MassOverride{{}, 30.0});
  std::vector<std::string> faces;
  for (const auto& [i, n] : doc.GetBodies()[0].elementMap.names)
    faces.push_back(n);
  auto pat = std::make_unique<PatternFeature>("Mir", PatternKind::Mirror, a);
  pat->basePlane = PlaneType::YZ;
  doc.AddFeature(std::move(pat));
  REQUIRE(doc.Regenerate());
  REQUIRE(doc.GetBodies().size() == 1);
  const Body& fused = doc.GetBodies()[0];
  CHECK(fused.createdBy == a);
  CHECK(fused.name == "Tab");
  CHECK_THAT(fused.shape.Volume(), WithinRel(16.0, 1e-6));
  CHECK_THAT(MassOf(doc.GetBodies()), WithinRel(60.0, 1e-9));
  bool copied = false;
  for (const auto& [i, n] : fused.elementMap.names)
    copied = copied || n.find("#m") != std::string::npos;
  CHECK(copied);
  // The face clear of the plane is untouched and still resolves; the four
  // sides the fusion cut are renamed as any Boolean renames what it
  // modifies (";M<mirror>"), and the face on the plane is gone.
  int resolved = 0;
  for (const std::string& face : faces) {
    std::string why;
    resolved +=
        topo::FindOwningBody(doc.GetBodies(), ElementRef{a, face},
                             topo::ElementKind::Face, "face", &why) != nullptr;
  }
  CHECK(resolved == 1);
  const std::string modified =
      ";M" + std::to_string(doc.GetFeature(1)->GetId());
  int renamed = 0;
  for (const auto& [i, n] : fused.elementMap.names)
    renamed += n.ends_with(modified) && n.find("#m") == std::string::npos;
  CHECK(renamed == 4);
}

// A ghost named as a mirror's source reflects as a ghost. The mirror once
// refused it with "has no body here to mirror" while the body was there (the
// action matrix's golden/v84-derived-servo and v277-convex-hull rows).
TEST_CASE("A mirror of a reference body keeps the seed and reflects a ghost",
          "[pattern]") {
  Document doc;
  // Clear of the plane: the reflection is a body of its own. On it: the
  // reflection touches its seed and fuses into it.
  const bool touching = GENERATE(false, true);
  const uint64_t box = AddBox(doc, "Box", {touching ? 0.f : 2.f, 0, 0}, 2.0);
  auto hull = std::make_unique<ConvexHullFeature>("Envelope",
                                                  std::vector<uint64_t>{box});
  hull->reference = true;
  doc.AddFeature(std::move(hull));
  const uint64_t env = doc.GetFeature(1)->GetId();
  auto pat = std::make_unique<PatternFeature>("Mir", PatternKind::Mirror, env);
  pat->basePlane = PlaneType::YZ;
  doc.AddFeature(std::move(pat));
  REQUIRE(doc.Regenerate());
  const Feature* mir = doc.GetFeature(2);
  INFO(mir->GetError());
  REQUIRE(mir->GetError().empty());

  const auto& bodies = doc.GetBodies();
  REQUIRE(bodies.size() == (touching ? 2u : 3u));
  CHECK_FALSE(bodies[0].reference); // the box is matter, untouched
  CHECK(bodies[1].createdBy == env);
  CHECK(bodies[1].reference);
  if (touching) {
    CHECK_THAT(bodies[1].shape.Volume(), WithinRel(16.0, 1e-6));
  } else {
    CHECK(bodies[2].createdBy == mir->GetId());
    CHECK(bodies[2].mirrorOf == env);
    CHECK(bodies[2].reference);
    CHECK_THAT(bodies[2].shape.Volume(), WithinRel(8.0, 1e-6));
  }
  // Ghosts weigh nothing: the part is the box alone, as before the mirror.
  CHECK_THAT(MassOf(bodies), WithinRel(MassOf({bodies[0]}), 1e-9));
}

TEST_CASE("A mirror of all bodies leaves the ghosts out", "[pattern]") {
  Document doc;
  const uint64_t box = AddBox(doc, "Box", {2, 0, 0}, 2.0);
  auto hull = std::make_unique<ConvexHullFeature>("Envelope",
                                                  std::vector<uint64_t>{box});
  hull->reference = true;
  doc.AddFeature(std::move(hull));
  auto pat = std::make_unique<PatternFeature>("Mir", PatternKind::Mirror, 0);
  pat->basePlane = PlaneType::YZ;
  pat->allBodies = true;
  doc.AddFeature(std::move(pat));
  REQUIRE(doc.Regenerate());
  const auto& bodies = doc.GetBodies();
  REQUIRE(bodies.size() == 3u);
  CHECK(bodies[2].mirrorOf == box);
  CHECK_FALSE(bodies[2].reference);
}

// A linear or circular pattern replaces its seed with new bodies; of a ghost
// they were matter, so repeating an envelope added its volume to the part.
TEST_CASE("A pattern of a reference body is ghosts", "[pattern]") {
  Document doc;
  const uint64_t box = AddBox(doc, "Box", {2, 0, 0}, 2.0);
  auto hull = std::make_unique<ConvexHullFeature>("Envelope",
                                                  std::vector<uint64_t>{box});
  hull->reference = true;
  doc.AddFeature(std::move(hull));
  const uint64_t env = doc.GetFeature(1)->GetId();
  const double alone = MassOf(doc.GetBodies());
  auto pat = std::make_unique<PatternFeature>("Arr", PatternKind::Linear, env);
  pat->axis.kind = AxisRef::Kind::X;
  pat->count = 3;
  pat->spacing = 5.0;
  doc.AddFeature(std::move(pat));
  REQUIRE(doc.Regenerate());
  const auto& bodies = doc.GetBodies();
  REQUIRE(bodies.size() == 4u);
  CHECK_FALSE(bodies[0].reference);
  for (size_t i = 1; i < bodies.size(); i++)
    CHECK(bodies[i].reference);
  CHECK_THAT(MassOf(bodies), WithinRel(alone, 1e-9));
}

TEST_CASE("A mirror's sources round-trip, and a bad set is refused",
          "[pattern][serialization]") {
  Document doc;
  const uint64_t a = AddBox(doc, "A", {1, 0, 0}, 2.0);
  const uint64_t b = AddBox(doc, "B", {4, 0, 0}, 1.0);
  auto pat = std::make_unique<PatternFeature>("Mir", PatternKind::Mirror, 0);
  pat->basePlane = PlaneType::YZ;
  pat->sources = {a, b};
  doc.AddFeature(std::move(pat));
  REQUIRE(doc.Regenerate());
  auto j = DocumentIO::FeatureToJson(*doc.GetFeature(2));
  CHECK(j.at("sources") == nlohmann::json({a, b}));
  auto back = DocumentIO::FeatureFromJson(j);
  const auto* p = dynamic_cast<const PatternFeature*>(back.get());
  REQUIRE(p != nullptr);
  CHECK(p->sources == std::vector<uint64_t>{a, b});

  auto both = j;
  both["all_bodies"] = true;
  CHECK_THROWS_WITH(DocumentIO::FeatureFromJson(both),
                    Catch::Matchers::ContainsSubstring("one of source_id"));
  auto linear = j;
  linear["kind"] = "linear";
  linear["axis"] = {{"kind", "x"}};
  CHECK_THROWS_WITH(DocumentIO::FeatureFromJson(linear),
                    Catch::Matchers::ContainsSubstring("a mirror's"));
  auto empty = j;
  empty["sources"] = nlohmann::json::array();
  CHECK_THROWS(DocumentIO::FeatureFromJson(empty));
}

// A pattern whose copies meet nowhere fuses nothing: each copy is a body as
// it stands, in the order and with the names the fuse one by one gave them
// (docs/performance/README.md#booleans-on-a-growing-body). The fuse added
// each copy FIRST, the first two in their own order, and made the names
// unique across the whole shape, so a pattern of a pattern renamed the row's
// second copy "#1.1" beside the grid's own "#1".
TEST_CASE("A pattern of copies apart keeps the fuse's body order and names",
          "[pattern]") {
  Document doc;
  const uint64_t box = AddBox(doc, "A", {0, 0, 0}, 2.0);
  auto row = std::make_unique<PatternFeature>("Row", PatternKind::Linear, box);
  row->axis.kind = AxisRef::Kind::X;
  row->count = 4;
  row->spacing = 5.0;
  doc.AddFeature(std::move(row));
  const uint64_t rowId = doc.GetFeature(doc.FeatureCount() - 1)->GetId();
  auto grid =
      std::make_unique<PatternFeature>("Grid", PatternKind::Linear, rowId);
  grid->axis.kind = AxisRef::Kind::Y;
  grid->count = 3;
  grid->spacing = 5.0;
  doc.AddFeature(std::move(grid));

  struct Expect {
    double x, y;
    std::string suffix; // every face name ends with it ("" = no '#')
  };
  const std::vector<Expect> want = {
      {5, 10, "#1#2"},  {5, 5, "#1#1"},  {0, 10, "#2"},    {0, 5, "#1"},
      {10, 10, "#2#2"}, {10, 5, "#2#1"}, {15, 10, "#3#2"}, {15, 5, "#3#1"},
      {5, 0, "#1.1"},   {0, 0, ""},      {15, 0, "#3"},    {10, 0, "#2.1"}};
  const auto& bodies = doc.GetBodies();
  REQUIRE(bodies.size() == want.size());
  for (size_t i = 0; i < want.size(); i++) {
    INFO("body " << i + 1 << " " << bodies[i].name);
    CHECK(bodies[i].name == "Grid " + std::to_string(i + 1));
    glm::dvec3 lo, hi;
    bodies[i].shape.GetBoundingBox(lo, hi);
    CHECK_THAT(lo.x, WithinAbs(want[i].x, 1e-6));
    CHECK_THAT(lo.y, WithinAbs(want[i].y, 1e-6));
    REQUIRE(bodies[i].elementMap.names.size() == 6);
    for (const auto& [k, name] : bodies[i].elementMap.names) {
      INFO(name);
      if (want[i].suffix.empty())
        CHECK(name.find('#') == std::string::npos);
      else
        CHECK(name.ends_with(want[i].suffix));
    }
  }
}

// Fused one by one, each union copied, integrated and checked the whole body
// grown so far: n copies apart cost n^2. Four times the copies must cost
// about four times the CPU, never the sixteen a quadratic gives.
TEST_CASE("A pattern of copies apart costs n, not n^2", "[pattern]") {
  const auto cpu = [](int n) {
    Document doc;
    const uint64_t box = AddBox(doc, "A", {0, 0, 0}, 2.0);
    auto pat =
        std::make_unique<PatternFeature>("Arr", PatternKind::Linear, box);
    pat->axis.kind = AxisRef::Kind::X;
    pat->count = n;
    pat->spacing = 5.0;
    const std::clock_t c0 = std::clock();
    doc.AddFeature(std::move(pat));
    const double s = double(std::clock() - c0) / CLOCKS_PER_SEC;
    REQUIRE(doc.GetBodies().size() == static_cast<size_t>(n));
    CHECK_THAT(TotalVolume(doc), WithinRel(8.0 * n, 1e-6));
    return s;
  };
  SameCore hold;
  (void)cpu(8); // warm what is made once
  const double small = cpu(40), large = cpu(160);
  INFO("40 copies " << small << " s CPU, 160 copies " << large << " s");
  CHECK_COST(large < 8.0 * small + 0.05);
}
