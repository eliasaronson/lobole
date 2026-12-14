// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Clearance over a motion through flexible placements
// (docs/assemblies/README.md#nearest-approach-over-a-motion): the nearest
// pairs over a run, a study holding a second mate, a part a parent mate
// lifts out of a flexible placement, a rider seated on a moving inner part,
// and a motion value read through a path.

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "TestPaths.h"
#include "core/AssemblySolve.h"
#include "core/Document.h"
#include "core/MotionClearance.h"
#include "core/MotionStudy.h"
#include "core/MotionValue.h"
#include "core/Occurrence.h"
#include "core/io/Serialization.h"

#include <glm/gtc/matrix_transform.hpp>

#include <atomic>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>

using Catch::Approx;
using Catch::Matchers::ContainsSubstring;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr uint64_t kCornerSlot = 200;

Connector Origin(uint64_t occ) {
  Connector c;
  c.occurrenceId = occ;
  c.anchor.origin = true;
  return c;
}

Connector OriginIn(uint64_t placement, uint64_t inner) {
  Connector c = Origin(placement);
  c.innerPath = {inner};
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

// A wheel corner: a KNUCKLE (fixed) and a WHEEL on a slider at its origin,
// heaving along Z (a 10 mm cube about its origin), and a CLIP nothing in
// the corner places. The parent: a FRAME (fixed), a RACK on a revolute at
// its origin (a 20 mm bar along +X), a WALL whose underside is at Z 40
// above the corner, and the corner placed FLEXIBLE at (100, 0, 0). `flat`
// builds the same parts with the knuckle and wheel placed in the parent.
struct Corner {
  std::unique_ptr<Document> empty, knuckle, wheel, rack, wall, clip;
  AssemblyDocument sub, top;
  uint64_t knuckleOcc = 0, wheelOcc = 0, clipOcc = 0, heave = 0;
  uint64_t frameOcc = 0, rackOcc = 0, wallOcc = 0, cornerOcc = 0, steer = 0;

  assembly::PartResolver Parts() {
    return [this](uint64_t id, uint64_t) -> const Document* {
      switch (id) {
      case 1:
        return empty.get();
      case 10:
        return knuckle.get();
      case 11:
        return wheel.get();
      case 12:
        return rack.get();
      case 13:
        return wall.get();
      case 14:
        return clip.get();
      default:
        return nullptr;
      }
    };
  }
  assembly::AssemblyResolver Subs() {
    return [this](uint64_t id) -> const AssemblyDocument* {
      return id == kCornerSlot ? &sub : nullptr;
    };
  }
};

uint64_t Place(AssemblyDocument& d, std::string name, uint64_t part, bool fixed,
               glm::dvec3 at = glm::dvec3(0.0)) {
  Occurrence o;
  o.name = std::move(name);
  o.partId = part;
  o.fixed = fixed;
  o.position = at;
  return d.AddOccurrence(std::move(o));
}

uint64_t AddMate(AssemblyDocument& d, MateType type, std::string name,
                 Connector a, Connector b) {
  Mate m;
  m.type = type;
  m.name = std::move(name);
  m.a = std::move(a);
  m.b = std::move(b);
  m.flipped = false;
  return d.AddMate(m);
}

std::unique_ptr<Corner> MakeCorner(bool flat = false) {
  auto c = std::make_unique<Corner>();
  c->empty = std::make_unique<Document>();
  c->knuckle = BoxPart({-15, -15, -30}, {30, 30, 10});
  c->wheel = BoxPart({-5, -5, -5}, {10, 10, 10});
  c->rack = BoxPart({0, -1, -1}, {20, 2, 2});
  c->wall = BoxPart({-10, -10, 0}, {20, 20, 4});
  c->clip = BoxPart({-1, -1, -1}, {2, 2, 2});

  c->frameOcc = Place(c->top, "Frame", 1, true);
  c->rackOcc = Place(c->top, "Rack", 12, false);
  c->steer = AddMate(c->top, MateType::Revolute, "steer", Origin(c->frameOcc),
                     Origin(c->rackOcc));
  c->wallOcc = Place(c->top, "Wall", 13, true, {100, 0, 40});
  AssemblyDocument& in = flat ? c->top : c->sub;
  const glm::dvec3 at = flat ? glm::dvec3(100, 0, 0) : glm::dvec3(0.0);
  c->knuckleOcc = Place(in, "Knuckle", 10, true, at);
  c->wheelOcc = Place(in, "Wheel", 11, false, at);
  c->heave = AddMate(in, MateType::Slider, "heave", Origin(c->knuckleOcc),
                     Origin(c->wheelOcc));
  if (!flat) {
    c->clipOcc = Place(c->sub, "Clip", 14, false);
    Occurrence u;
    u.name = "Corner";
    u.partId = kCornerSlot;
    u.refKind = OccurrenceRef::Assembly;
    u.fixed = true;
    u.flexible = true;
    u.position = {100, 0, 0};
    c->cornerOcc = c->top.AddOccurrence(std::move(u));
  }
  return c;
}

MotionStudy HeaveStudy(const Corner& c, bool flat) {
  MotionStudy s;
  s.id = 900;
  s.name = "heave";
  s.driverMate = c.heave;
  if (!flat)
    s.driverPath = {c.cornerOcc};
  s.driverDof = MateDof::Offset;
  s.from = 0.0;
  s.to = 20.0;
  s.samples = 5;
  s.checkClash = false;
  return s;
}

motion::NearestOut NearestOf(Corner& c, const motion::Result& run,
                             motion::NearestAsk ask) {
  motion::NearestIn in;
  const auto ok = motion::PrepareNearest(c.top, c.Parts(), c.Subs(),
                                         {{900, false, &run}}, ask, false, in);
  REQUIRE(ok.has_value());
  std::atomic<bool> cancel{false};
  std::atomic<double> fraction{0.0};
  return motion::Nearest(in, cancel, fraction);
}

} // namespace

TEST_CASE("The nearest approach over a motion reaches a part inside a "
          "flexible placement, as the flat build does",
          "[motion][assembly]") {
  for (const bool flat : {false, true}) {
    CAPTURE(flat);
    auto c = MakeCorner(flat);
    const MotionStudy s = HeaveStudy(*c, flat);
    const motion::Result run = motion::Run(c->top, c->Parts(), c->Subs(), s);
    REQUIRE(run.error.empty());
    motion::NearestAsk ask;
    ask.withinMm = 50.0;
    ask.exact = true;
    ask.of = {flat ? std::vector<uint64_t>{c->knuckleOcc}
                   : std::vector<uint64_t>{c->cornerOcc}};
    if (flat)
      ask.of.push_back({c->wheelOcc});
    ask.against = {{c->wallOcc}};
    const motion::NearestOut out = NearestOf(*c, run, ask);
    REQUIRE_FALSE(out.pairs.empty());
    const motion::NearestPair& p = out.pairs.front();
    CHECK_FALSE(p.clash);
    // The wheel's top at 5 + 20 under the wall's underside at 40.
    CHECK(p.gapMm == Approx(15.0).margin(1e-3));
    CHECK(p.sample == 4);
    CHECK(p.driver == Approx(20.0));
    // The knuckle never moves relative to the wall: dropped as rigid.
    CHECK(out.pairsRigid >= 1);
  }
}

TEST_CASE("The nearest approach reports an overlap as a clash with its "
          "volume, never a negative gap",
          "[motion][assembly]") {
  auto c = MakeCorner();
  MotionStudy s = HeaveStudy(*c, false);
  s.to = 40.0; // the wheel runs 10 mm into the wall
  const motion::Result run = motion::Run(c->top, c->Parts(), c->Subs(), s);
  REQUIRE(run.error.empty());
  motion::NearestAsk ask;
  ask.withinMm = 10.0;
  ask.exact = true;
  ask.of = {{c->cornerOcc, c->wheelOcc}};
  const motion::NearestOut out = NearestOf(*c, run, ask);
  REQUIRE_FALSE(out.pairs.empty());
  CHECK(out.pairs.front().clash);
  // At heave 40 the cube's top 4 mm pass through the 4 mm wall... its
  // overlap is the wall's 4 mm over the cube's 10 x 10.
  CHECK(out.pairs.front().volumeMm3 == Approx(400.0).margin(1.0));
  SECTION("refused: a chain that resolves to nothing") {
    motion::NearestIn in;
    motion::NearestAsk bad = ask;
    bad.of = {{c->cornerOcc, 987654}};
    const auto r = motion::PrepareNearest(c->top, c->Parts(), c->Subs(),
                                          {{900, false, &run}}, bad, false, in);
    REQUIRE_FALSE(r.has_value());
    CHECK_THAT(r.error(), ContainsSubstring("987654"));
  }
}

TEST_CASE("A study's hold reads as the configuration holding the same mate",
          "[motion][assembly]") {
  auto c = MakeCorner();
  MotionStudy held = HeaveStudy(*c, false);
  held.holds.push_back({c->steer, {}, MateDof::Rotation, kPi / 6.0});
  const motion::Result a = motion::Run(c->top, c->Parts(), c->Subs(), held);
  REQUIRE(a.error.empty());

  Configuration& cfg = c->top.AddConfiguration("at lock");
  MateOverride o;
  o.mate = c->steer;
  o.rotation = ExprAngle::FromRadians(kPi / 6.0);
  cfg.mateOverrides.push_back(o);
  const uint64_t cid = cfg.id;
  MotionStudy under = HeaveStudy(*c, false);
  under.configuration = cid;
  const motion::Result b = motion::Run(c->top, c->Parts(), c->Subs(), under);
  REQUIRE(b.error.empty());

  REQUIRE(a.samples.size() == b.samples.size());
  for (size_t i = 0; i < a.samples.size(); i++) {
    const auto rack = [&](const motion::Sample& sm) {
      for (const auto& [id, w] : sm.worlds)
        if (id == c->rackOcc)
          return glm::dvec3(w * glm::dvec4(20, 0, 0, 1));
      FAIL("no rack");
      return glm::dvec3(0.0);
    };
    const glm::dvec3 ta = rack(a.samples[i]), tb = rack(b.samples[i]);
    CHECK(glm::length(ta - tb) < 1e-6);
    CHECK(std::atan2(ta.y, ta.x) == Approx(kPi / 6.0).margin(1e-6));
  }
  // The document handed in is not changed.
  CHECK(c->top.FindMateById(c->steer)->rotation == Approx(0.0));

  SECTION("what a hold cannot be is refused, naming why") {
    MotionStudy s = HeaveStudy(*c, false);
    const auto why = [&](MotionHold h) {
      s.holds = {h};
      return motion::WhyNotHold(c->top, s, 0, c->Parts(), c->Subs());
    };
    CHECK_THAT(why({c->heave, {c->cornerOcc}, MateDof::Offset, 1.0}),
               ContainsSubstring("driver"));
    CHECK_THAT(why({c->steer, {}, MateDof::Offset, 1.0}),
               ContainsSubstring("no offset"));
    CHECK_THAT(why({987654, {}, MateDof::Rotation, 1.0}),
               ContainsSubstring("mates that move"));
    s.configuration = cid;
    CHECK_THAT(why({c->steer, {}, MateDof::Rotation, 1.0}),
               ContainsSubstring("already holds"));
    s.configuration.reset();
    // A mate both of whose sides are fixed.
    const uint64_t pinned = AddMate(c->top, MateType::Revolute, "pinned",
                                    Origin(c->frameOcc), Origin(c->wallOcc));
    CHECK_THAT(why({pinned, {}, MateDof::Rotation, 1.0}),
               ContainsSubstring("does not move"));
    // ...and the run refuses what WhyNotHold does.
    s.holds = {{c->steer, {}, MateDof::Offset, 1.0}};
    CHECK_THAT(motion::Run(c->top, c->Parts(), c->Subs(), s).error,
               ContainsSubstring("no offset"));
  }
}

TEST_CASE("Holds round-trip in the file", "[motion][assembly]") {
  auto c = MakeCorner();
  MotionStudy s = HeaveStudy(*c, false);
  s.holds.push_back({c->steer, {}, MateDof::Rotation, 0.5});
  s.holds.push_back({c->heave, {c->cornerOcc}, MateDof::Offset, 3.0});
  const nlohmann::json j = DocumentIO::MotionStudyToJson(s);
  REQUIRE(j.contains("holds"));
  const MotionStudy back = DocumentIO::MotionStudyFromJson(j);
  REQUIRE(back.holds.size() == 2);
  CHECK(back.holds[0].mate == c->steer);
  CHECK(back.holds[0].value == Approx(0.5));
  CHECK(back.holds[1].path == std::vector<uint64_t>{c->cornerOcc});
  CHECK(back.holds[1].dof == MateDof::Offset);
  nlohmann::json bad = j;
  bad["holds"][0]["valu"] = 1;
  CHECK_THROWS(DocumentIO::MotionStudyFromJson(bad));
  // No holds: the key is absent, as before.
  CHECK_FALSE(
      DocumentIO::MotionStudyToJson(HeaveStudy(*c, false)).contains("holds"));
}

TEST_CASE("A parent mate lifts a free part out of a flexible placement and "
          "it moves with what it is mated to",
          "[motion][assembly]") {
  auto c = MakeCorner();
  // The clip, free in the corner, fastened from the parent to the rack's
  // origin.
  AddMate(c->top, MateType::Fastened, "clip on rack", Origin(c->rackOcc),
          OriginIn(c->cornerOcc, c->clipOcc));
  const assembly::SolveReport rep =
      assembly::Solve(c->top, c->Parts(), c->Subs());
  CHECK(rep.erroredMates == 0);
  REQUIRE(rep.lifted.size() == 1);
  CHECK(rep.lifted[0] ==
        std::pair<uint64_t, uint64_t>{c->cornerOcc, c->clipOcc});

  MotionStudy s;
  s.id = 901;
  s.driverMate = c->steer;
  s.driverDof = MateDof::Rotation;
  s.from = 0.0;
  s.to = kPi / 2.0;
  s.samples = 3;
  s.checkClash = false;
  const motion::Result run = motion::Run(c->top, c->Parts(), c->Subs(), s);
  REQUIRE(run.error.empty());
  for (const motion::Sample& sm : run.samples) {
    bool found = false;
    for (const auto& l : sm.leaves)
      if (l.root == c->cornerOcc && l.occurrence == c->clipOcc) {
        found = true;
        // At the rack's origin, the world origin, not the corner's.
        CHECK(glm::length(glm::dvec3(l.world[3])) < 1e-6);
        // Turned as the rack is.
        const glm::dvec3 x(l.world[0]);
        CHECK(std::atan2(x.y, x.x) == Approx(sm.value).margin(1e-6));
      }
    CHECK(found);
  }
  SECTION("a placement held by nothing else moves whole, as before") {
    c->top.FindById(c->cornerOcc)->fixed = false;
    const assembly::SolveReport loose =
        assembly::Solve(c->top, c->Parts(), c->Subs());
    CHECK(loose.lifted.empty());
  }
}

TEST_CASE("A motion value reads a point on a moving part inside a flexible "
          "placement by path, as on the flat build",
          "[motion][assembly]") {
  double reading[2][5];
  for (const bool flat : {false, true}) {
    auto c = MakeCorner(flat);
    const MotionStudy s = HeaveStudy(*c, flat);
    const motion::Result run = motion::Run(c->top, c->Parts(), c->Subs(), s);
    REQUIRE(run.error.empty());
    nlohmann::json point = {{"point_mm", {0, 0, 5}}};
    if (flat)
      point["occurrence"] = c->wheelOcc;
    else
      point["path"] = {c->cornerOcc, c->wheelOcc};
    const motionvalue::Spec spec = motionvalue::ParseSpec(
        {{"reading",
          {{"quantity", "position"}, {"a", point}, {"along", {0, 0, 1}}}}},
        false);
    CHECK(motionvalue::WhyNot(c->top, spec).empty());
    const motionvalue::Series v =
        motionvalue::Evaluate(c->top, c->Parts(), c->Subs(), s, run, spec);
    REQUIRE(v.y.size() == 5);
    for (size_t i = 0; i < 5; i++)
      reading[flat][i] = v.y[i];
  }
  for (size_t i = 0; i < 5; i++) {
    CHECK(reading[0][i] == Approx(reading[1][i]).margin(1e-6));
    CHECK(reading[0][i] == Approx(5.0 + 5.0 * double(i)).margin(1e-6));
  }
  SECTION("refused: a path into a part that does not move") {
    auto c = MakeCorner();
    const motionvalue::Spec spec = motionvalue::ParseSpec(
        {{"reading",
          {{"quantity", "position"},
           {"a", {{"path", {c->wallOcc, 1}}, {"point_mm", {0, 0, 0}}}},
           {"along", {0, 0, 1}}}}},
        false);
    CHECK_THAT(motionvalue::WhyNot(c->top, spec),
               ContainsSubstring("flexible"));
  }
}

TEST_CASE("The v289-motion-holds golden reads its study's hold and "
          "round-trips",
          "[motion][golden]") {
  namespace fs = std::filesystem;
  const fs::path dir =
      fs::path(TestSourceDir()) / "tests" / "golden" / "assembly";
  const fs::path golden = dir / "v289-motion-holds.json";
  fs::path expectPath = golden;
  expectPath.replace_extension(".expect.json");
  REQUIRE(fs::exists(expectPath));
  nlohmann::json expect;
  std::ifstream(expectPath) >> expect;
  const auto check = [&](const AssemblyDocument& d) {
    for (const nlohmann::json& e : expect.at("holds")) {
      const MotionStudy* s =
          d.FindMotionStudyById(e.at("study").get<uint64_t>());
      REQUIRE(s != nullptr);
      REQUIRE(s->holds.size() == 1);
      CHECK(s->holds[0].mate == e.at("mate").get<uint64_t>());
      CHECK(DocumentIO::MateDofToString(s->holds[0].dof) ==
            e.at("dof").get<std::string>());
      CHECK(s->holds[0].value == Approx(e.at("value").get<double>()));
    }
  };
  auto loaded = DocumentIO::LoadAssembly(golden.string());
  REQUIRE(loaded.has_value());
  REQUIRE(*loaded != nullptr);
  check(**loaded);
  const fs::path tmp =
      fs::temp_directory_path() / "golden_rt_motion_holds.json";
  REQUIRE(DocumentIO::SaveAssembly(**loaded, tmp.string()).has_value());
  auto back = DocumentIO::LoadAssembly(tmp.string());
  REQUIRE(back.has_value());
  check(**back);
  fs::remove(tmp);
}

TEST_CASE("A rider with no seat on a moving inner part rides that part, "
          "not the placement",
          "[motion][assembly]") {
  auto c = MakeCorner();
  // A tag put down on the wheel's top face, off any hole, attached to the
  // corner from the parent as fit_fastener attaches a piece.
  Occurrence tag;
  tag.name = "Tag";
  tag.partId = 14;
  tag.position = {100, 0, 5};
  tag.attachedTo = c->cornerOcc;
  tag.attachOffset = {0, 0, 5};
  const uint64_t tagOcc = c->top.AddOccurrence(std::move(tag));
  Occurrence* placed = c->top.FindById(tagOcc);
  REQUIRE(placed != nullptr);
  CHECK_FALSE(
      assembly::BindRiderToHole(c->top, *placed, c->Parts(), c->Subs()));
  // No hole, so no seat; but it sits on the wheel, and rides it.
  CHECK_FALSE(placed->attachSeat.IsSet());
  CHECK(placed->attachSeat.innerPath == std::vector<uint64_t>{c->wheelOcc});
  CHECK_THAT(placed->attachWarning, ContainsSubstring("Wheel in Corner"));
  CHECK(placed->attachOffset.z == Approx(5.0).margin(1e-9));

  const MotionStudy s = HeaveStudy(*c, false);
  const motion::Result run = motion::Run(c->top, c->Parts(), c->Subs(), s);
  REQUIRE(run.error.empty());
  REQUIRE(run.samples.size() == 5);
  for (const motion::Sample& smp : run.samples) {
    CAPTURE(smp.value);
    bool found = false;
    for (const auto& [id, w] : smp.worlds)
      if (id == tagOcc) {
        found = true;
        CHECK(w[3].z == Approx(5.0 + smp.value).margin(1e-6));
        CHECK(w[3].x == Approx(100.0).margin(1e-6));
      }
    CHECK(found);
  }

  // The document's own solve, with the wheel's pose moved: the tag follows.
  Occurrence* corner = c->top.FindById(c->cornerOcc);
  InnerMateDof d;
  d.mate = c->heave;
  d.offset = 7.0;
  corner->innerMateDofs.push_back(d);
  (void)assembly::Solve(c->top, c->Parts(), c->Subs());
  CHECK(c->top.FindById(tagOcc)->position.z == Approx(12.0).margin(1e-6));
  CHECK(c->top.FindById(tagOcc)->attachError.empty());

  SECTION("a part it rides that is gone is an error on it, never a "
          "silent stay-put") {
    c->sub.RemoveOccurrence(c->wheelOcc);
    int errored = 0;
    (void)assembly::ApplyAttachments(c->top, c->Parts(), c->Subs(), &errored);
    CHECK(errored == 1);
    CHECK_THAT(c->top.FindById(tagOcc)->attachError,
               ContainsSubstring("Corner"));
  }
}

TEST_CASE("The vNEXT-rider-inner-path golden reads its rider's inner part "
          "and round-trips",
          "[assembly][golden]") {
  namespace fs = std::filesystem;
  const fs::path dir =
      fs::path(TestSourceDir()) / "tests" / "golden" / "assembly";
  const fs::path golden = dir / "vNEXT-rider-inner-path.json";
  fs::path expectPath = golden;
  expectPath.replace_extension(".expect.json");
  REQUIRE(fs::exists(expectPath));
  nlohmann::json expect;
  std::ifstream(expectPath) >> expect;
  const auto check = [&](const AssemblyDocument& d) {
    for (const nlohmann::json& e : expect.at("riders")) {
      const Occurrence* o = d.FindById(e.at("occurrence").get<uint64_t>());
      REQUIRE(o != nullptr);
      CHECK(o->attachedTo == e.at("attached_to").get<uint64_t>());
      CHECK_FALSE(o->attachSeat.IsSet());
      CHECK(o->attachSeat.innerPath ==
            e.at("inner_path").get<std::vector<uint64_t>>());
    }
  };
  auto loaded = DocumentIO::LoadAssembly(golden.string());
  REQUIRE(loaded.has_value());
  REQUIRE(*loaded != nullptr);
  check(**loaded);
  const fs::path tmp =
      fs::temp_directory_path() / "golden_rt_rider_inner_path.json";
  REQUIRE(DocumentIO::SaveAssembly(**loaded, tmp.string()).has_value());
  auto back = DocumentIO::LoadAssembly(tmp.string());
  REQUIRE(back.has_value());
  check(**back);
  fs::remove(tmp);
}
