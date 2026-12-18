// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Flexible sub-assemblies (v129,
// docs/assemblies/README.md#flexible-sub-assemblies): a placed sub-assembly
// whose own mechanism moves in its parent — driven from the parent by a
// relation into its inner mate, posed per placement, checked leaf by leaf —
// while the sub-assembly's shared document is never written.

#include "TestPaths.h"
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "TestIO.h"
#include "core/AssemblySolve.h"
#include "core/Document.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"
#include "core/features/FrameFeature.h"
#include "core/io/Serialization.h"

#include <glm/gtc/matrix_transform.hpp>

#include <cmath>
#include <filesystem>
#include <memory>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
namespace fs = std::filesystem;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr uint64_t kSubSlot = 100;

Connector Origin(uint64_t occ) {
  Connector c;
  c.occurrenceId = occ;
  c.anchor.origin = true;
  return c;
}

std::unique_ptr<Document> BoxPart(const glm::dvec3& lo,
                                  const glm::dvec3& size) {
  auto doc = std::make_unique<Document>();
  doc->AddFeature(
      std::make_unique<BoxFeature>("Block", lo, size.x, size.y, size.z));
  doc->Regenerate();
  return doc;
}

// The sub-assembly: a HOUSING (fixed) and a CRANK on a revolute at its
// origin — a 28 mm bar along +X — and, optionally, a STOP fixed in the
// housing on the crank's circle at 90 degrees. The parent: a FRAME (fixed),
// a DRIVE on a revolute, and the unit placed at (100, 0, 0), flexible,
// its crank chained 1:1 to the drive.
struct Rig {
  std::unique_ptr<Document> empty, crank, stop, housing, wall;
  AssemblyDocument sub, top;
  uint64_t housingOcc = 0, crankOcc = 0, stopOcc = 0, crankMate = 0;
  uint64_t frameOcc = 0, driveOcc = 0, unitOcc = 0, drive = 0, chain = 0;

  assembly::PartResolver Parts() {
    return [this](uint64_t id, uint64_t configuration) -> const Document* {
      switch (id) {
      case 1:
      case 2:
        return empty.get();
      case 10:
        return housing.get();
      case 11:
        return crank.get();
      case 12:
        return stop.get();
      case 13:
        return wall.get();
      default:
        return nullptr;
      }
    };
  }
  assembly::AssemblyResolver Subs() {
    return [this](uint64_t id) -> const AssemblyDocument* {
      return id == kSubSlot ? &sub : nullptr;
    };
  }
  const Occurrence& Unit() const { return *top.FindById(unitOcc); }
};

uint64_t PlaceUnit(Rig& r, glm::dvec3 at, bool flexible, std::string name) {
  Occurrence u;
  u.name = std::move(name);
  u.partId = kSubSlot;
  u.refKind = OccurrenceRef::Assembly;
  u.fixed = true;
  u.flexible = flexible;
  u.position = at;
  return r.top.AddOccurrence(std::move(u));
}

Rig MakeRig(bool withStop = false, bool withChain = true) {
  Rig r;
  r.empty = std::make_unique<Document>();
  r.crank = BoxPart({2, -2, -2}, {28, 4, 4});
  r.stop = BoxPart({-2, -2, -2}, {4, 4, 4});
  r.housing = BoxPart({-40, -5, -5}, {8, 10, 10});
  r.wall = BoxPart({-2, -2, -2}, {4, 4, 4});

  Occurrence h;
  h.name = "Housing";
  h.partId = 10;
  h.fixed = true;
  r.housingOcc = r.sub.AddOccurrence(std::move(h));
  Occurrence c;
  c.name = "Crank";
  c.partId = 11;
  r.crankOcc = r.sub.AddOccurrence(std::move(c));
  if (withStop) {
    Occurrence s;
    s.name = "Stop";
    s.partId = 12;
    s.fixed = true;
    s.position = glm::dvec3(0.0, 20.0, 0.0); // on the circle at 90 deg
    r.stopOcc = r.sub.AddOccurrence(std::move(s));
  }
  Mate cm;
  cm.type = MateType::Revolute;
  cm.name = "crank";
  cm.a = Origin(r.housingOcc);
  cm.b = Origin(r.crankOcc);
  cm.flipped = false;
  r.crankMate = r.sub.AddMate(cm);

  Occurrence f;
  f.name = "Frame";
  f.partId = 1;
  f.fixed = true;
  r.frameOcc = r.top.AddOccurrence(std::move(f));
  Occurrence d;
  d.name = "Drive";
  d.partId = 2;
  r.driveOcc = r.top.AddOccurrence(std::move(d));
  Mate dm;
  dm.type = MateType::Revolute;
  dm.name = "drive";
  dm.a = Origin(r.frameOcc);
  dm.b = Origin(r.driveOcc);
  dm.flipped = false;
  r.drive = r.top.AddMate(dm);
  r.unitOcc = PlaceUnit(r, {100, 0, 0}, true, "Unit");
  if (withChain) {
    Relation chain;
    chain.kind = RelationKind::Chain;
    chain.name = "drive to crank";
    chain.mateA = r.drive;
    chain.mateB = r.crankMate;
    chain.mateBPath = {r.unitOcc};
    chain.ratio = 1.0;
    r.chain = r.top.AddRelation(chain);
  }
  return r;
}

// Where the crank's tip is, in the world, per the flattened tree.
glm::dvec3 CrankTip(Rig& r, uint64_t unit) {
  auto flat = assembly::Flatten(r.top, r.Parts(), r.Subs());
  REQUIRE(flat.has_value());
  for (const assembly::FlatInstance& inst : *flat)
    if (inst.rootOccurrenceId == unit && inst.partId == 11)
      return glm::dvec3(inst.world * glm::dvec4(30, 0, 0, 1));
  FAIL("no crank leaf under the unit");
  return {};
}

void Drive(Rig& r, double radians) {
  assembly::SetMateDof(*r.top.FindMateById(r.drive), MateDof::Rotation,
                       radians);
  const assembly::SolveReport rep =
      assembly::Solve(r.top, r.Parts(), r.Subs(), {r.drive, MateDof::Rotation});
  CHECK(rep.erroredMates == 0);
}

} // namespace

TEST_CASE("A parent relation turns a flexible unit's inner mate",
          "[assembly][solver]") {
  Rig r = MakeRig();
  // A RIGID placement of the same sub-assembly beside it.
  const uint64_t rigid = PlaceUnit(r, {0, 100, 0}, false, "Rigid unit");
  Drive(r, kPi / 2.0);

  // The crank turned a quarter, about the unit's own axis at (100, 0, 0).
  const glm::dvec3 tip = CrankTip(r, r.unitOcc);
  CHECK_THAT(tip.x, WithinAbs(100.0, 1e-3));
  CHECK_THAT(tip.y, WithinAbs(30.0, 1e-3));
  const InnerMateDof* d = r.Unit().FindInnerMateDof(r.crankMate);
  REQUIRE(d != nullptr);
  CHECK_THAT(d->rotation, WithinAbs(kPi / 2.0, 1e-5));
  REQUIRE(r.Unit().FindInnerPose(r.crankOcc) != nullptr);
  CHECK(r.Unit().FindInnerPose(r.housingOcc) == nullptr); // fixed: folds in
  CHECK(r.top.FindRelationById(r.chain)->error.empty());

  // The rigid placement did not move, and the shared document was not
  // written: its crank mate still stands where it was authored.
  const glm::dvec3 still = CrankTip(r, rigid);
  CHECK_THAT(still.x, WithinAbs(30.0, 1e-3));
  CHECK_THAT(still.y, WithinAbs(100.0, 1e-3));
  CHECK(r.sub.FindMateById(r.crankMate)->rotation == 0.0);
  CHECK(r.sub.FindById(r.crankOcc)->orientation ==
        glm::dquat(1.0, 0.0, 0.0, 0.0));

  // Solving again moves nothing: the poses re-solve to themselves.
  const std::vector<InnerPose> before = r.Unit().innerPoses;
  assembly::Solve(r.top, r.Parts(), r.Subs());
  CHECK_THAT(CrankTip(r, r.unitOcc).y, WithinAbs(30.0, 1e-3));
  REQUIRE(r.Unit().innerPoses.size() == before.size());
}

TEST_CASE("Two flexible placements of one sub-assembly pose independently",
          "[assembly][solver]") {
  Rig r = MakeRig(false, /*withChain=*/false);
  const uint64_t second = PlaceUnit(r, {0, 100, 0}, true, "Second unit");
  const std::vector<uint64_t> p1{r.unitOcc}, p2{second};
  REQUIRE(assembly::SetMateDofAt(r.top, p1, r.crankMate, MateDof::Rotation,
                                 kPi / 6.0, r.Subs()));
  assembly::Solve(r.top, r.Parts(), r.Subs(),
                  {r.crankMate, MateDof::Rotation, p1});
  // The undo snapshot of the parent is all the state there is.
  const AssemblyDocument snapshot = r.top;
  REQUIRE(assembly::SetMateDofAt(r.top, p2, r.crankMate, MateDof::Rotation,
                                 kPi / 3.0, r.Subs()));
  assembly::Solve(r.top, r.Parts(), r.Subs(),
                  {r.crankMate, MateDof::Rotation, p2});

  const glm::dvec3 a = CrankTip(r, r.unitOcc) - glm::dvec3(100, 0, 0);
  const glm::dvec3 b = CrankTip(r, second) - glm::dvec3(0, 100, 0);
  CHECK_THAT(std::atan2(a.y, a.x), WithinAbs(kPi / 6.0, 1e-4)); // no fighting
  CHECK_THAT(std::atan2(b.y, b.x), WithinAbs(kPi / 3.0, 1e-4));
  CHECK_THAT(
      *assembly::MateDofAt(r.top, p2, r.crankMate, MateDof::Rotation, r.Subs()),
      WithinAbs(kPi / 3.0, 1e-5));

  // Undo: the snapshot brings the second unit back to where it stood.
  r.top = snapshot;
  const glm::dvec3 back = CrankTip(r, second) - glm::dvec3(0, 100, 0);
  CHECK_THAT(std::atan2(back.y, back.x), WithinAbs(0.0, 1e-4));
  const glm::dvec3 kept = CrankTip(r, r.unitOcc) - glm::dvec3(100, 0, 0);
  CHECK_THAT(std::atan2(kept.y, kept.x), WithinAbs(kPi / 6.0, 1e-4));
}

TEST_CASE("A flexible unit runs under its own configuration",
          "[assembly][solver][motion]") {
  Rig r = MakeRig(false, /*withChain=*/false);
  Configuration& held = r.sub.AddConfiguration("Held");
  held.mateOverrides.push_back(
      {r.crankMate, ExprAngle::FromRadians(kPi / 4.0), std::nullopt});
  const uint64_t heldId = held.id;
  r.top.FindById(r.unitOcc)->configurationId = heldId;
  assembly::Solve(r.top, r.Parts(), r.Subs());
  const glm::dvec3 a = CrankTip(r, r.unitOcc) - glm::dvec3(100, 0, 0);
  CHECK_THAT(std::atan2(a.y, a.x), WithinAbs(kPi / 4.0, 1e-4));
  // The sub's own active configuration is untouched: the placement chose.
  CHECK(r.sub.ActiveConfiguration() == 0);

  // A study cannot drive what that configuration holds.
  MotionStudy s;
  s.driverMate = r.crankMate;
  s.driverPath = {r.unitOcc};
  s.from = 0.0;
  s.to = kPi;
  s.samples = 5;
  CHECK_THAT(motion::WhyNot(r.top, s, r.Subs()), ContainsSubstring("held"));
  // Under the base it can.
  r.top.FindById(r.unitOcc)->configurationId = 0;
  CHECK(motion::WhyNot(r.top, s, r.Subs()).empty());
}

TEST_CASE("A motion study checks a flexible unit leaf by leaf",
          "[assembly][motion]") {
  Rig r = MakeRig(/*withStop=*/true);
  // A wall in the PARENT on the crank's circle at 180 degrees.
  Occurrence w;
  w.name = "Wall";
  w.partId = 13;
  w.fixed = true;
  w.position = glm::dvec3(80.0, 0.0, 0.0);
  const uint64_t wall = r.top.AddOccurrence(std::move(w));

  MotionStudy s;
  s.name = "turn";
  s.driverMate = r.drive;
  s.from = 0.0;
  s.to = 2.0 * kPi;
  s.samples = 25; // every 15 degrees
  s.clashMode = "exact";
  const motion::Result res = motion::Run(r.top, r.Parts(), r.Subs(), s);
  REQUIRE(res.error.empty());
  CHECK_FALSE(res.clean);

  bool wallHit = false, stopHit = false;
  for (const motion::Sample& sm : res.samples) {
    CHECK(sm.solved);
    // Every sample carries the crank's pose by path and its mate by path.
    bool leaf = false, mate = false;
    for (const auto& l : sm.leaves)
      leaf = leaf || (l.root == r.unitOcc && l.occurrence == r.crankOcc);
    for (const auto& m : sm.mates)
      mate = mate ||
             (m.path == std::vector<uint64_t>{r.unitOcc} &&
              m.mate == r.crankMate && std::abs(m.rotation - sm.value) < 1e-4);
    CHECK(leaf);
    CHECK(mate);
    const double deg = sm.value * 180.0 / kPi;
    for (const motion::Clash& c : sm.clashes) {
      // The inner moving part against a PARENT part.
      if ((c.a == wall || c.b == wall) &&
          (c.aInner == r.crankOcc || c.bInner == r.crankOcc)) {
        wallHit = true;
        CHECK_THAT(deg, WithinAbs(180.0, 20.0));
      }
      // ...and against its OWN housing's stop: both sides are the unit.
      if (c.a == r.unitOcc && c.b == r.unitOcc) {
        CHECK(((c.aInner == r.crankOcc && c.bInner == r.stopOcc) ||
               (c.aInner == r.stopOcc && c.bInner == r.crankOcc)));
        CHECK_FALSE(c.rigid);
        CHECK_THAT(c.aName, ContainsSubstring("Unit/"));
        stopHit = true;
        CHECK_THAT(deg, WithinAbs(90.0, 20.0));
      }
    }
  }
  CHECK(wallHit);
  CHECK(stopHit);
  // The stop and the housing fold into the unit, so they are rigid to each
  // other and to it: checked once, at the first sample.
  CHECK(res.rigidCheckedAt == 0);
  // The document handed in is not left at the last sample.
  CHECK(r.Unit().innerPoses.empty());
}

TEST_CASE("A study can drive a flexible unit's inner mate by path",
          "[assembly][motion]") {
  Rig r = MakeRig(false, /*withChain=*/true);
  MotionStudy s;
  s.driverMate = r.crankMate;
  s.driverPath = {r.unitOcc};
  s.from = 0.0;
  s.to = kPi;
  s.samples = 5;
  s.checkClash = false;
  const motion::Result res = motion::Run(r.top, r.Parts(), r.Subs(), s);
  REQUIRE(res.error.empty());
  // Driving the crank drives the parent's drive back through the chain.
  const motion::Sample& last = res.samples.back();
  bool driveTurned = false;
  for (const auto& m : last.mates)
    if (m.path.empty() && m.mate == r.drive)
      driveTurned = std::abs(m.rotation - kPi) < 1e-4;
  CHECK(driveTurned);
}

TEST_CASE("What cannot be flexible is refused, naming why", "[assembly]") {
  Rig r = MakeRig();
  Occurrence part;
  part.name = "A part";
  part.partId = 11;
  CHECK_THAT(assembly::FlexibleRefusal(part, r.Subs()),
             ContainsSubstring("places a part"));
  CHECK(assembly::FlexibleRefusal(r.Unit(), r.Subs()).empty());

  SECTION("a freewheel inside") {
    Relation fw;
    fw.kind = RelationKind::Freewheel;
    fw.name = "clutch";
    fw.mateA = fw.mateB = r.crankMate;
    r.sub.AddRelation(fw);
    CHECK_THAT(assembly::FlexibleRefusal(r.Unit(), r.Subs()),
               ContainsSubstring("freewheel"));
    // A solve reports it on the placement rather than moving it.
    const assembly::SolveReport rep =
        assembly::Solve(r.top, r.Parts(), r.Subs());
    bool reported = false;
    for (const auto& im : rep.innerMates)
      reported = reported || (im.occurrence == r.unitOcc && im.mate == 0 &&
                              im.error.find("freewheel") != std::string::npos);
    CHECK(reported);
    CHECK(rep.erroredMates > 0);
  }
  SECTION("nothing fixed inside") {
    r.sub.FindById(r.housingOcc)->fixed = false;
    CHECK_THAT(assembly::FlexibleRefusal(r.Unit(), r.Subs()),
               ContainsSubstring("nothing inside it is fixed"));
  }
  SECTION("flexible inside flexible") {
    r.sub.FindById(r.crankOcc)->flexible = true;
    CHECK_THAT(assembly::FlexibleRefusal(r.Unit(), r.Subs()),
               ContainsSubstring("only one"));
  }
  SECTION("a relation into a rigid placement") {
    r.top.FindById(r.unitOcc)->flexible = false;
    assembly::Solve(r.top, r.Parts(), r.Subs());
    CHECK_THAT(r.top.FindRelationById(r.chain)->error,
               ContainsSubstring("not flexible"));
  }
  SECTION("a relation into a mate that is not there") {
    r.top.FindRelationById(r.chain)->mateB = 999;
    assembly::Solve(r.top, r.Parts(), r.Subs());
    CHECK_THAT(r.top.FindRelationById(r.chain)->error,
               ContainsSubstring("not one of"));
  }
}

TEST_CASE("An origin anchor with an inner path is the origin it names",
          "[assembly][solver]") {
  // Found on the way (v129): ConnectorLocalFrame answered the origin case
  // before it walked the path, so it gave the UNIT's origin.
  Rig r = MakeRig(false, false);
  r.top.FindById(r.unitOcc)->flexible = false;
  r.sub.FindById(r.crankOcc)->position = glm::dvec3(5.0, 7.0, 0.0);
  Connector c = Origin(r.unitOcc);
  c.innerPath = {r.crankOcc};
  const auto f =
      assembly::ConnectorLocalFrame(c, r.top, r.Parts(), nullptr, r.Subs());
  REQUIRE(f.has_value());
  CHECK_THAT((*f)[3].x, WithinAbs(5.0, 1e-6));
  CHECK_THAT((*f)[3].y, WithinAbs(7.0, 1e-6));
}

TEST_CASE("The v129 golden: a flexible placement and mates named by path",
          "[assembly][io]") {
  const fs::path golden =
      fs::path(TestSourceDir()) /
      "tests/golden/assembly/v129-flexible-subassembly.json";
  auto g = DocumentIO::LoadAssembly(golden.string());
  REQUIRE(g.has_value());
  const AssemblyDocument& doc = **g;
  const Occurrence* unit = doc.FindById(3);
  REQUIRE(unit != nullptr);
  CHECK(unit->flexible);
  CHECK(unit->configurationId == 9);
  REQUIRE(unit->innerPoses.size() == 1);
  CHECK(unit->innerPoses[0].occurrence == 2);
  REQUIRE(unit->FindInnerMateDof(7) != nullptr);
  CHECK_THAT(unit->FindInnerMateDof(7)->rotation, WithinAbs(0.5, 1e-6));
  const Relation* chain = doc.FindRelationById(5);
  REQUIRE(chain != nullptr);
  CHECK(chain->mateAPath.empty());
  CHECK(chain->mateBPath == std::vector<uint64_t>{3});
  const MotionStudy* s = doc.FindMotionStudyById(6);
  REQUIRE(s != nullptr);
  CHECK(s->driverPath == std::vector<uint64_t>{3});

  // Round trip: the same fields come back.
  const fs::path tmp =
      fs::temp_directory_path() / "designer-v129-roundtrip.json";
  REQUIRE(testio::SaveAssembly(doc, tmp.string()));
  auto back = DocumentIO::LoadAssembly(tmp.string());
  REQUIRE(back.has_value());
  CHECK((*back)->FindById(3)->flexible);
  CHECK((*back)->FindById(3)->innerPoses.size() == 1);
  CHECK((*back)->FindRelationById(5)->mateBPath == std::vector<uint64_t>{3});
  CHECK((*back)->FindMotionStudyById(6)->driverPath ==
        std::vector<uint64_t>{3});
  // A rigid occurrence carries no inner state, and saying otherwise is
  // refused on load rather than half-applied.
  CHECK_FALSE((*back)->FindById(1)->flexible);
  fs::remove(tmp);
}

TEST_CASE("The v130 golden: an explode step inside a flexible placement",
          "[assembly][io]") {
  const fs::path golden = fs::path(TestSourceDir()) /
                          "tests/golden/assembly/v130-explode-inner-part.json";
  auto g = DocumentIO::LoadAssembly(golden.string());
  REQUIRE(g.has_value());
  const AssemblyDocument& doc = **g;
  const ExplodedView* v = doc.FindExplodedViewById(8);
  REQUIRE(v != nullptr);
  REQUIRE(v->steps.size() == 2);
  // The unit's own step names a top-level occurrence, with no path...
  CHECK(v->steps[0].occurrenceId == 3);
  CHECK(v->steps[0].path.empty());
  // ...and the crank's names the sub-assembly's occurrence by path, as a
  // mate inside a flexible placement is named.
  CHECK(v->steps[1].occurrenceId == 2);
  CHECK(v->steps[1].path == std::vector<uint64_t>{3});
  CHECK_THAT(v->steps[1].offset.z, WithinAbs(15.0, 1e-6));

  const fs::path tmp =
      fs::temp_directory_path() / "designer-v130-roundtrip.json";
  REQUIRE(testio::SaveAssembly(doc, tmp.string()));
  auto back = DocumentIO::LoadAssembly(tmp.string());
  REQUIRE(back.has_value());
  const ExplodedView* w = (*back)->FindExplodedViewById(8);
  REQUIRE(w != nullptr);
  REQUIRE(w->steps.size() == 2);
  CHECK(w->steps[0].path.empty());
  CHECK(w->steps[1].path == std::vector<uint64_t>{3});
  fs::remove(tmp);

  // A path more than one level down is refused on load, not half-applied:
  // only one level moves.
  nlohmann::json j = DocumentIO::ExplodedViewToJson(*v);
  j["steps"][1]["path"] = {3, 2};
  CHECK_THROWS_WITH(DocumentIO::ExplodedViewFromJson(j),
                    ContainsSubstring("one flexible placement"));
}

TEST_CASE("Relations over several mates cross into a flexible unit and move "
          "inside one",
          "[assembly][solver][relations]") {
  // v171: a parent's linear_n names the unit's crank by path, and the
  // sub-assembly's own linear_n couples its crank to a second crank — both
  // expanded with the placement, every member remapped.
  Rig r = MakeRig(false, /*withChain=*/false);
  Occurrence c2;
  c2.name = "Second crank";
  c2.partId = 11;
  const uint64_t crank2Occ = r.sub.AddOccurrence(std::move(c2));
  Mate m2;
  m2.type = MateType::Revolute;
  m2.name = "crank 2";
  m2.a = Origin(r.housingOcc);
  m2.b = Origin(crank2Occ);
  m2.flipped = false;
  const uint64_t crank2 = r.sub.AddMate(m2);
  const auto term = [](uint64_t mate, double c, std::vector<uint64_t> path) {
    RelationTerm t;
    t.mate = mate;
    t.coefficient = c;
    t.path = std::move(path);
    return t;
  };
  Relation inner;
  inner.kind = RelationKind::LinearN;
  inner.terms = {term(r.crankMate, 1.0, {}), term(crank2, 1.0, {})};
  r.sub.AddRelation(inner); // crank2 = -crank
  Relation outer;
  outer.kind = RelationKind::LinearN;
  outer.terms = {term(r.drive, 2.0, {}), term(r.crankMate, -1.0, {r.unitOcc})};
  const uint64_t rel = r.top.AddRelation(outer); // crank = 2 * drive
  CHECK_FALSE(r.top.RelationSuppressed(rel));

  Drive(r, 0.25);
  CHECK(r.top.FindRelationById(rel)->error.empty());
  const std::vector<uint64_t> path{r.unitOcc};
  CHECK_THAT(*assembly::MateDofAt(r.top, path, r.crankMate, MateDof::Rotation,
                                  r.Subs()),
             WithinAbs(0.5, 1e-6));
  CHECK_THAT(
      *assembly::MateDofAt(r.top, path, crank2, MateDof::Rotation, r.Subs()),
      WithinAbs(-0.5, 1e-6));

  // A configuration hiding the unit takes the parent's relation out with it.
  Configuration& cfg = r.top.AddConfiguration("No unit");
  cfg.suppressedFeatures = {r.unitOcc};
  REQUIRE(r.top.SetActiveConfiguration(cfg.id));
  CHECK(r.top.RelationSuppressed(rel));
}

// Regression: the car's rear suspension, placed flexible under its base
// configuration, aborted the app in the motion study's first solve (heap
// corruption). Its two configurations each suppress one of two gear
// relations over the same pair of mates (heave, roll); the base keeps both,
// and inside a mate LOOP a relation is a row of the loop solve. The two
// disagree, so a relation row was rank-dependent, and the rank count
// indexed its per-cut-mate table by that row: past its end. The smallest
// such unit: a crank held by two revolutes on one axis (one of them the
// loop's cut) and both relations between them.
TEST_CASE("A flexible unit whose base keeps two disagreeing relations in a "
          "loop runs its study",
          "[assembly][motion][solver]") {
  Rig r = MakeRig(false, /*withChain=*/false);
  Mate second;
  second.type = MateType::Revolute;
  second.name = "crank, again";
  second.a = Origin(r.housingOcc);
  second.b = Origin(r.crankOcc);
  second.flipped = false;
  const uint64_t again = r.sub.AddMate(second);
  std::vector<uint64_t> rels;
  for (const double ratio : {-1.0, 1.0}) {
    Relation g;
    g.kind = RelationKind::Gear;
    g.name = ratio < 0 ? "heave" : "roll";
    g.mateA = r.crankMate;
    g.mateB = again;
    g.ratio = ratio;
    rels.push_back(r.sub.AddRelation(g));
  }
  // Each configuration keeps one; the base, which the placement runs
  // under, keeps both.
  r.sub.AddConfiguration("heave").suppressedRelations.push_back(rels[1]);
  r.sub.AddConfiguration("roll").suppressedRelations.push_back(rels[0]);
  REQUIRE(r.Unit().configurationId == 0);

  MotionStudy s;
  s.driverMate = r.crankMate;
  s.driverPath = {r.unitOcc};
  s.from = -0.09;
  s.to = 0.09;
  s.samples = 9;
  s.checkClash = false;
  const motion::Result res = motion::Run(r.top, r.Parts(), r.Subs(), s);
  REQUIRE(res.error.empty());
  REQUIRE(res.samples.size() == 9);
}

// ---- Errors inside a flexible placement, named
// (docs/assemblies/README.md#errors-inside-a-flexible-placement) ----------

namespace {

constexpr uint64_t kPumpSlot = 300, kOuterSlot = 301;

// A pump the way the engine places one: a fixed housing, a camshaft
// (revolute), a rack (slider) and a valve (slider) a table over the
// camshaft and the rack lifts. Its configurations hold the rack: "Full" on
// the table's grid (0..9 mm), "Overload" past it. The parent turns a drive
// chained 1:1 to the camshaft.
struct PumpRig {
  std::unique_ptr<Document> empty, housing;
  AssemblyDocument pump, outer, top;
  uint64_t cam = 0, rack = 0, valve = 0, lift = 0, full = 0, overload = 0;
  uint64_t housingOcc = 0, drive = 0, unitOcc = 0;

  assembly::PartResolver Parts() {
    return [this](uint64_t id, uint64_t) -> const Document* {
      return id == 10 ? housing.get() : empty.get();
    };
  }
  assembly::AssemblyResolver Subs() {
    return [this](uint64_t id) -> const AssemblyDocument* {
      return id == kPumpSlot ? &pump : id == kOuterSlot ? &outer : nullptr;
    };
  }
  Occurrence& Unit() { return *top.FindById(unitOcc); }
};

PumpRig MakePumpRig() {
  PumpRig r;
  r.empty = std::make_unique<Document>();
  r.housing = BoxPart({-5, -5, -5}, {10, 10, 10});
  Occurrence h;
  h.name = "Housing";
  h.partId = 10;
  h.fixed = true;
  r.housingOcc = r.pump.AddOccurrence(std::move(h));
  const auto moving = [&](const char* name, MateType type) {
    Occurrence o;
    o.name = name;
    o.partId = 11;
    const uint64_t occ = r.pump.AddOccurrence(std::move(o));
    Mate m;
    m.type = type;
    m.name = name;
    m.a = Origin(r.housingOcc);
    m.b = Origin(occ);
    m.flipped = false;
    return r.pump.AddMate(std::move(m));
  };
  r.cam = moving("camshaft", MateType::Revolute);
  r.rack = moving("rack", MateType::Slider);
  r.valve = moving("valve", MateType::Slider);
  Relation t;
  t.kind = RelationKind::Table2D;
  t.name = "lift";
  t.ratio = 1.0;
  RelationTerm x, y, d;
  x.mate = r.cam;
  x.dof = MateDof::Rotation;
  y.mate = r.rack;
  y.dof = MateDof::Offset;
  d.mate = r.valve;
  d.dof = MateDof::Offset;
  t.terms = {x, y, d};
  t.table2d.x = {0.0, 90.0, 180.0, 270.0, 360.0};
  t.table2d.y = {0.0, 9.0};
  for (double gx : t.table2d.x)
    for (double gy : t.table2d.y)
      t.table2d.values.push_back(gx / 90.0 + gy / 3.0);
  r.lift = r.pump.AddRelation(t);
  Configuration& full = r.pump.AddConfiguration("Full");
  full.mateOverrides.push_back({r.rack, std::nullopt, ExprValue(5.0)});
  r.full = full.id;
  Configuration& over = r.pump.AddConfiguration("Overload");
  over.mateOverrides.push_back({r.rack, std::nullopt, ExprValue(12.0)});
  r.overload = over.id;

  Occurrence f;
  f.name = "Frame";
  f.partId = 1;
  f.fixed = true;
  const uint64_t frame = r.top.AddOccurrence(std::move(f));
  Occurrence dr;
  dr.name = "Drive";
  dr.partId = 2;
  const uint64_t driveOcc = r.top.AddOccurrence(std::move(dr));
  Mate dm;
  dm.type = MateType::Revolute;
  dm.name = "drive";
  dm.a = Origin(frame);
  dm.b = Origin(driveOcc);
  dm.flipped = false;
  r.drive = r.top.AddMate(dm);
  Occurrence u;
  u.name = "Pump";
  u.partId = kPumpSlot;
  u.refKind = OccurrenceRef::Assembly;
  u.fixed = true;
  u.flexible = true;
  u.position = {100, 0, 0};
  r.unitOcc = r.top.AddOccurrence(std::move(u));
  Relation chain;
  chain.kind = RelationKind::Chain;
  chain.name = "drive to camshaft";
  chain.mateA = r.drive;
  chain.mateB = r.cam;
  chain.mateBPath = {r.unitOcc};
  chain.ratio = 1.0;
  r.top.AddRelation(chain);
  return r;
}

const assembly::SolveError* Named(const std::vector<assembly::SolveError>& es,
                                  InnerError::Kind kind, uint64_t id,
                                  std::vector<uint64_t> path) {
  for (const assembly::SolveError& e : es)
    if (e.kind == kind && e.id == id && e.path == path)
      return &e;
  return nullptr;
}

// No 17-digit synthetic id (from 2^56) leaks into a text a caller reads.
bool NoSyntheticId(const std::string& s) {
  return s.find("7205759") == std::string::npos;
}

} // namespace

TEST_CASE("A relation in error inside a flexible placement is named by path "
          "and id, and goes when its input is back on the table",
          "[assembly][solver][motion][relations]") {
  PumpRig r = MakePumpRig();
  r.Unit().configurationId = r.overload;
  const assembly::SolveReport rep = assembly::Solve(r.top, r.Parts(), r.Subs());
  CHECK(rep.erroredMates > 0);

  // The report, by the pump's own relation id.
  REQUIRE(rep.innerRelations.size() == 1);
  const auto& ir = rep.innerRelations.front();
  CHECK(ir.occurrence == r.unitOcc);
  CHECK(ir.relation == r.lift);
  CHECK(ir.name == "lift");
  CHECK_THAT(ir.error, ContainsSubstring("outside the table's 0..9"));
  // ...naming the rack by ITS id, not the expanded copy's.
  CHECK_THAT(ir.error,
             ContainsSubstring("(mate " + std::to_string(r.rack) + ")"));
  CHECK(NoSyntheticId(ir.error));

  // The placement keeps it, so every answer reading the document sees it.
  REQUIRE(r.Unit().innerErrors.size() == 1);
  CHECK(r.Unit().innerErrors.front().kind == InnerError::Kind::Relation);
  CHECK(r.Unit().innerErrors.front().id == r.lift);
  const std::vector<assembly::SolveError> errs = assembly::SolveErrorsOf(r.top);
  const assembly::SolveError* e =
      Named(errs, InnerError::Kind::Relation, r.lift, {r.unitOcc});
  REQUIRE(e != nullptr);
  CHECK_THAT(assembly::SolveErrorText(*e),
             ContainsSubstring("relation 'lift' (id " + std::to_string(r.lift) +
                               ") in 'Pump' [path " +
                               std::to_string(r.unitOcc) + "]: input y"));

  // A motion study's unsolved samples name it, and so does its verdict.
  MotionStudy s;
  s.name = "turn";
  s.driverMate = r.drive;
  s.from = 0.0;
  s.to = kPi / 2.0;
  s.samples = 3;
  s.checkClash = false;
  {
    const motion::Result res = motion::Run(r.top, r.Parts(), r.Subs(), s);
    REQUIRE(res.error.empty());
    REQUIRE_FALSE(res.samples.empty());
    for (const motion::Sample& sm : res.samples) {
      CHECK_FALSE(sm.solved);
      CHECK(Named(sm.errors, InnerError::Kind::Relation, r.lift, {r.unitOcc}) !=
            nullptr);
    }
    const motion::Verdict v = motion::Summarize(res, s, false);
    CHECK_THAT(v.text, ContainsSubstring("relation 'lift' (id " +
                                         std::to_string(r.lift) +
                                         ") in "
                                         "'Pump'"));
    CHECK(NoSyntheticId(v.text));
  }

  // The input back on the grid: nothing in error, anywhere.
  r.Unit().configurationId = r.full;
  const assembly::SolveReport ok = assembly::Solve(r.top, r.Parts(), r.Subs());
  CHECK(ok.erroredMates == 0);
  CHECK(ok.innerRelations.empty());
  CHECK(r.Unit().innerErrors.empty());
  CHECK(assembly::SolveErrorsOf(r.top).empty());
  const motion::Result res = motion::Run(r.top, r.Parts(), r.Subs(), s);
  REQUIRE(res.error.empty());
  for (const motion::Sample& sm : res.samples) {
    CHECK(sm.solved);
    CHECK(sm.errors.empty());
  }

  // Rigid again, nothing inside is solved, and nothing is left saying so.
  r.Unit().configurationId = r.overload;
  assembly::Solve(r.top, r.Parts(), r.Subs());
  REQUIRE_FALSE(r.Unit().innerErrors.empty());
  r.Unit().flexible = false;
  assembly::Solve(r.top, r.Parts(), r.Subs());
  CHECK(r.Unit().innerErrors.empty());
}

TEST_CASE("A mate in error inside a flexible placement is named by path and "
          "id",
          "[assembly][solver][motion]") {
  PumpRig r = MakePumpRig();
  r.Unit().configurationId = r.full;
  // The valve's mate on a face of the housing that is not there.
  Mate& vm = *r.pump.FindMateById(r.valve);
  vm.a.anchor.origin = false;
  vm.a.anchor.face = ElementRef{999, "999/gone"};
  const assembly::SolveReport rep = assembly::Solve(r.top, r.Parts(), r.Subs());
  CHECK(rep.erroredMates > 0);
  const std::vector<assembly::SolveError> errs = assembly::SolveErrorsOf(r.top);
  const assembly::SolveError* e =
      Named(errs, InnerError::Kind::Mate, r.valve, {r.unitOcc});
  REQUIRE(e != nullptr);
  CHECK(e->name == "valve");
  CHECK_THAT(e->error, ContainsSubstring("connector A"));
  CHECK(NoSyntheticId(e->error));
  // Only the mate: the pump's own mates are not this document's.
  for (const assembly::SolveError& x : errs)
    CHECK(x.path == std::vector<uint64_t>{r.unitOcc});

  MotionStudy s;
  s.driverMate = r.drive;
  s.from = 0.0;
  s.to = 1.0;
  s.samples = 2;
  s.checkClash = false;
  const motion::Result res = motion::Run(r.top, r.Parts(), r.Subs(), s);
  REQUIRE(res.error.empty());
  REQUIRE_FALSE(res.samples.empty());
  CHECK(Named(res.samples.front().errors, InnerError::Kind::Mate, r.valve,
              {r.unitOcc}) != nullptr);

  // The face back on the origin: gone.
  r.pump.FindMateById(r.valve)->a.anchor.origin = true;
  r.pump.FindMateById(r.valve)->a.anchor.face = {};
  CHECK(assembly::Solve(r.top, r.Parts(), r.Subs()).erroredMates == 0);
  CHECK(assembly::SolveErrorsOf(r.top).empty());
}

TEST_CASE("Two levels deep: the placement that cannot move says so by path, "
          "and the inner assembly's own solve names its placement's errors",
          "[assembly][solver][motion]") {
  PumpRig r = MakePumpRig();
  // OUTER: a fixed base and the pump placed flexibly in it, under the
  // configuration whose rack is off the table.
  Occurrence base;
  base.name = "Base";
  base.partId = 10;
  base.fixed = true;
  r.outer.AddOccurrence(std::move(base));
  Occurrence p;
  p.name = "Inner pump";
  p.partId = kPumpSlot;
  p.refKind = OccurrenceRef::Assembly;
  p.fixed = true;
  p.flexible = true;
  p.configurationId = r.overload;
  const uint64_t innerPump = r.outer.AddOccurrence(std::move(p));
  // The top places OUTER flexibly beside the pump.
  Occurrence o;
  o.name = "Outer";
  o.partId = kOuterSlot;
  o.refKind = OccurrenceRef::Assembly;
  o.fixed = true;
  o.flexible = true;
  const uint64_t outerOcc = r.top.AddOccurrence(std::move(o));

  // Only one level moves: Outer is refused, and the refusal is named by its
  // path as a placement error.
  const assembly::SolveReport rep = assembly::Solve(r.top, r.Parts(), r.Subs());
  CHECK(rep.erroredMates > 0);
  const std::vector<assembly::SolveError> errs = assembly::SolveErrorsOf(r.top);
  const assembly::SolveError* e =
      Named(errs, InnerError::Kind::Placement, 0, {outerOcc});
  REQUIRE(e != nullptr);
  CHECK_THAT(e->error, ContainsSubstring("flexible itself"));
  CHECK_THAT(assembly::SolveErrorText(*e),
             ContainsSubstring("flexible placement 'Outer' could not move"));
  MotionStudy s;
  s.driverMate = r.drive;
  s.from = 0.0;
  s.to = 1.0;
  s.samples = 2;
  s.checkClash = false;
  const motion::Result res = motion::Run(r.top, r.Parts(), r.Subs(), s);
  REQUIRE(res.error.empty());
  REQUIRE_FALSE(res.samples.empty());
  CHECK(Named(res.samples.front().errors, InnerError::Kind::Placement, 0,
              {outerOcc}) != nullptr);

  // Outer solved as its own document: its pump's relation, by path there.
  assembly::Solve(r.outer, r.Parts(), r.Subs());
  CHECK(Named(assembly::SolveErrorsOf(r.outer), InnerError::Kind::Relation,
              r.lift, {innerPump}) != nullptr);
  // Made rigid in Outer, the top moves Outer, and nothing is in error.
  r.outer.FindById(innerPump)->flexible = false;
  assembly::Solve(r.outer, r.Parts(), r.Subs());
  CHECK(assembly::SolveErrorsOf(r.outer).empty());
  CHECK(assembly::Solve(r.top, r.Parts(), r.Subs()).erroredMates == 0);
  CHECK(assembly::SolveErrorsOf(r.top).empty());
}

// ---- The same inputs give the same pose -------------------------------------
// (docs/assemblies/solver.md#the-same-inputs-give-the-same-pose)

TEST_CASE("A flexible steering set back to a rack value stands where that "
          "value put it",
          "[assembly][solver][flexible]") {
  // A steering linkage in a sub-assembly, placed flexible: a rack sliding
  // along Z, a tie rod on a ball at each end, an upright on a kingpin. The
  // rack set to 5, -5 and 5 mm by path, as set_mate {path} does: the third
  // pose is the first. Seeded each time from the last, the tie rod's spin
  // came back wherever the solve's steps had left it.
  const auto part = [](const std::vector<glm::dvec3>& origins) {
    auto doc = std::make_unique<Document>();
    for (size_t i = 0; i < origins.size(); i++) {
      auto fr = std::make_unique<FrameFeature>("f" + std::to_string(i),
                                               FrameKind::Explicit);
      for (int c = 0; c < 3; c++)
        fr->origin[c] = origins[i][c];
      doc->AddFeature(std::move(fr));
    }
    doc->Regenerate();
    return doc;
  };
  const glm::dvec3 kingpin(250, 300, 40), arm(-40, -60, -40), inner(200, 0, 0);
  const glm::dvec3 outer = kingpin + arm;
  std::unique_ptr<Document> parts[] = {
      part({{0, 0, 0}, kingpin}),       // ground
      part({{0, 0, 0}, inner}),         // rack
      part({{0, 0, 0}, outer - inner}), // tie rod
      part({{0, 0, 0}, arm}),           // upright
      std::make_unique<Document>()};
  const assembly::PartResolver resolve = [&](uint64_t id,
                                             uint64_t) -> const Document* {
    return id >= 1 && id <= 5 ? parts[id - 1].get() : nullptr;
  };
  AssemblyDocument sub, top;
  const assembly::AssemblyResolver subs =
      [&](uint64_t id) -> const AssemblyDocument* {
    return id == kSubSlot ? &sub : nullptr;
  };
  uint64_t occ[4];
  const glm::dvec3 at[4] = {{0, 0, 0}, {0, 0, 0}, inner, kingpin};
  for (int i = 0; i < 4; i++) {
    Occurrence o;
    o.name = "link " + std::to_string(i);
    o.partId = static_cast<uint64_t>(i + 1);
    o.position = at[i];
    o.fixed = i == 0;
    occ[i] = sub.AddOccurrence(std::move(o));
  }
  const auto frame = [&](int p, size_t i) {
    return parts[p]->GetFeature(i)->GetId();
  };
  const auto mate = [&](MateType type, int a, size_t fa, int b, size_t fb) {
    Mate m;
    m.type = type;
    m.a.occurrenceId = occ[a];
    m.a.anchor.frameId = frame(a, fa);
    m.b.occurrenceId = occ[b];
    m.b.anchor.frameId = frame(b, fb);
    m.flipped = false;
    return sub.AddMate(m);
  };
  const uint64_t rack = mate(MateType::Slider, 0, 0, 1, 0);
  mate(MateType::Ball, 1, 1, 2, 0);
  mate(MateType::Ball, 2, 1, 3, 1);
  mate(MateType::Revolute, 0, 1, 3, 0);

  Occurrence g;
  g.name = "Frame";
  g.partId = 5;
  g.fixed = true;
  top.AddOccurrence(std::move(g));
  Occurrence u;
  u.name = "Steering";
  u.partId = kSubSlot;
  u.refKind = OccurrenceRef::Assembly;
  u.fixed = true;
  u.flexible = true;
  const uint64_t unit = top.AddOccurrence(std::move(u));

  std::vector<std::vector<InnerPose>> poses;
  for (double v : {5.0, -5.0, 5.0}) {
    REQUIRE(
        assembly::SetMateDofAt(top, {unit}, rack, MateDof::Offset, v, subs));
    const assembly::SolveReport rep =
        assembly::Solve(top, resolve, subs, {rack, MateDof::Offset, {unit}});
    REQUIRE(rep.erroredMates == 0);
    REQUIRE(rep.loopsClosed);
    poses.push_back(top.FindById(unit)->innerPoses);
  }
  REQUIRE(poses[0].size() == poses[2].size());
  double apart = 0.0;
  for (const InnerPose& p : poses[0])
    for (const InnerPose& q : poses[2])
      if (p.occurrence == q.occurrence) {
        const glm::dmat4 a = p.Rigid(), b = q.Rigid();
        for (int c = 0; c < 4; c++)
          for (int r = 0; r < 3; r++)
            apart = std::max(apart, std::abs(a[c][r] - b[c][r]));
      }
  INFO("5 mm, then 5 mm again: apart by " << apart);
  CHECK(apart < 1e-9);
}
