// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Springs and dampers between occurrences (docs/assemblies/README.md#springs):
// the law, the length and force over a motion study read through the real
// pipeline (parts with Frames, a slider, motion::Run), the refusal at solid
// height, the force as a load in mate reactions, and the saved form.

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "TestPaths.h"
#include "core/AssemblySolve.h"
#include "core/Document.h"
#include "core/MateReactions.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"
#include "core/Spring.h"
#include "core/features/FrameFeature.h"
#include "core/io/Serialization.h"

#include <nlohmann/json.hpp>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <numbers>
#include <string>
#include <vector>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;

namespace {

struct FrameAt {
  std::string name;
  glm::dvec3 at{0.0};
  glm::dvec3 z{0.0, 0.0, 1.0};
};

// Every part drawn in world coordinates and placed at the origin, as the
// mate reactions tests build theirs.
struct Rig {
  std::vector<std::unique_ptr<Document>> parts;
  AssemblyDocument asmDoc;
  std::map<std::string, uint64_t> occ;
  std::map<std::string, std::map<std::string, uint64_t>> frames;
  std::map<std::string, uint64_t> mate;

  assembly::PartResolver Parts() const {
    return [this](uint64_t id, uint64_t) -> const Document* {
      return id >= 1 && id <= parts.size() ? parts[id - 1].get() : nullptr;
    };
  }

  void Body(const std::string& name, const std::vector<FrameAt>& fs,
            bool fixed = false) {
    auto doc = std::make_unique<Document>();
    for (const FrameAt& f : fs) {
      auto fr = std::make_unique<FrameFeature>(f.name, FrameKind::Explicit);
      for (int k = 0; k < 3; k++)
        fr->origin[k] = f.at[k];
      const glm::dvec3 z = glm::normalize(f.z);
      const glm::dvec3 hint =
          std::abs(z.x) < 0.9 ? glm::dvec3(1, 0, 0) : glm::dvec3(0, 1, 0);
      fr->zAxis = z;
      fr->xAxis = glm::normalize(hint - glm::dot(hint, z) * z);
      doc->AddFeature(std::move(fr));
      frames[name][f.name] = doc->GetFeatures().back()->GetId();
    }
    doc->Regenerate();
    parts.push_back(std::move(doc));
    Occurrence o;
    o.name = name;
    o.partId = parts.size();
    o.fixed = fixed;
    occ[name] = asmDoc.AddOccurrence(std::move(o));
  }

  void Join(const std::string& name, MateType type, const std::string& a,
            const std::string& fa, const std::string& b,
            const std::string& fb) {
    Mate m;
    m.name = name;
    m.type = type;
    m.flipped = false;
    m.a.occurrenceId = occ.at(a);
    m.a.anchor.frameId = frames.at(a).at(fa);
    m.b.occurrenceId = occ.at(b);
    m.b.anchor.frameId = frames.at(b).at(fb);
    mate[name] = asmDoc.AddMate(m);
  }

  SpringEnd FrameEnd(const std::string& o, const std::string& f) const {
    SpringEnd e;
    e.at.occurrenceId = occ.at(o);
    e.at.anchor.frameId = frames.at(o).at(f);
    return e;
  }
  SpringEnd PointEnd(const std::string& o, glm::dvec3 p) const {
    SpringEnd e;
    e.at.occurrenceId = occ.at(o);
    e.pointMm = p;
    return e;
  }
};

// A return spring on a slide: free 80 mm, 2 N/mm, 10 coils of 3 mm wire
// (solid at 30 mm). End a is a Frame on the rail at x = -60, end b the
// carriage's origin: 60 mm apart where the slide stands at 0.
Spring ReturnSpring(const Rig& r) {
  Spring s;
  s.name = "Return";
  s.a = r.FrameEnd("rail", "post");
  s.b = r.PointEnd("carriage", {0, 0, 0});
  s.freeLengthMm = 80.0;
  s.rateNPerMm = 2.0;
  s.wireDMm = 3.0;
  s.coilDMm = 20.0;
  s.coils = 10.0;
  return s;
}

void SlideRig(Rig& r) {
  r.Body("rail", {{"way", {0, 0, 0}, {1, 0, 0}}, {"post", {-60, 0, 0}}}, true);
  r.Body("carriage", {{"way", {0, 0, 0}, {1, 0, 0}}});
  r.Join("slide", MateType::Slider, "rail", "way", "carriage", "way");
  const assembly::SolveReport rep = assembly::Solve(r.asmDoc, r.Parts());
  REQUIRE(rep.erroredMates == 0);
}

motion::Result RunSlide(Rig& r, double fromMm, double toMm, int samples) {
  MotionStudy study;
  study.driverMate = r.mate["slide"];
  study.driverDof = MateDof::Offset;
  study.from = fromMm;
  study.to = toMm;
  study.samples = samples;
  study.checkClash = false;
  motion::Result run = motion::Run(r.asmDoc, r.Parts(), nullptr, study);
  REQUIRE(run.error.empty());
  REQUIRE(run.samples.size() == static_cast<size_t>(samples));
  return run;
}

} // namespace

TEST_CASE("A spring's law: a rate with preload, a table, a damper, and the "
          "states at its ends",
          "[assembly][spring]") {
  Spring s;
  s.name = "s";
  s.freeLengthMm = 80.0;
  s.rateNPerMm = 2.0;
  s.preloadN = 5.0;
  s.wireDMm = 3.0;
  s.coilDMm = 20.0;
  s.coils = 10.0;
  s.maxLengthMm = 100.0;
  CHECK(spring::Refusal(s).empty());
  // Positive pushes the ends apart: compressed 20 mm, 5 + 40 N.
  CHECK_THAT(*spring::ForceN(s, 60.0, nullptr), WithinAbs(45.0, 1e-12));
  // Stretched past free, it pulls: 5 - 20 N.
  CHECK_THAT(*spring::ForceN(s, 90.0, nullptr), WithinAbs(-15.0, 1e-12));
  CHECK(spring::SolidLengthMm(s) == 30.0);
  CHECK(spring::StateAt(s, 30.0) == spring::State::Solid);
  CHECK(spring::StateAt(s, 30.1) == spring::State::Ok);
  CHECK(spring::StateAt(s, 100.0) == spring::State::Ok);
  CHECK(spring::StateAt(s, 100.1) == spring::State::OverMax);
  CHECK_THAT(spring::StateWhy(s, 25.0),
             ContainsSubstring("compressed to solid") &&
                 ContainsSubstring("30 mm"));
  CHECK_THAT(spring::StateWhy(s, 101.0), ContainsSubstring("past its maximum"));

  Spring t = s;
  t.rateNPerMm.reset();
  t.preloadN = 0.0;
  t.table = {{40.0, 100.0}, {60.0, 60.0}, {80.0, 0.0}};
  CHECK(spring::Refusal(t).empty());
  CHECK_THAT(*spring::ForceN(t, 50.0, nullptr), WithinAbs(80.0, 1e-12));
  CHECK_THAT(*spring::ForceN(t, 70.0, nullptr), WithinAbs(30.0, 1e-12));
  std::string why;
  CHECK_FALSE(spring::ForceN(t, 90.0, &why));
  CHECK_THAT(why, ContainsSubstring("outside its force table"));

  // Refused definitions, each naming what is wrong.
  Spring both = t;
  both.rateNPerMm = 1.0;
  CHECK_THAT(spring::Refusal(both), ContainsSubstring("one of the two"));
  Spring tablePreload = t;
  tablePreload.preloadN = 3.0;
  CHECK_THAT(spring::Refusal(tablePreload), ContainsSubstring("preload_n"));
  Spring shortFree = s;
  shortFree.freeLengthMm = 25.0;
  CHECK_THAT(spring::Refusal(shortFree), ContainsSubstring("solid length"));
  Spring thick = s;
  thick.wireDMm = 25.0;
  CHECK_THAT(spring::Refusal(thick), ContainsSubstring("coil_d_mm"));
  Spring badMaterial = s;
  badMaterial.material = "unobtainium";
  CHECK_THAT(spring::Refusal(badMaterial),
             ContainsSubstring("unknown material") &&
                 ContainsSubstring("steel"));

  Spring d;
  d.kind = SpringKind::Damper;
  d.name = "d";
  d.dampingNsPerMm = 0.5;
  d.bodyDMm = 16.0;
  d.bodyLengthMm = 50.0;
  d.rodDMm = 6.0;
  CHECK(spring::Refusal(d).empty());
  CHECK(spring::SolidLengthMm(d) == 50.0);
  CHECK(*spring::MaxLengthMm(d) == 100.0);
  CHECK_FALSE(spring::ForceN(d, 70.0, &why));
  CHECK_THAT(why, ContainsSubstring("speed"));
  // Lengthening at 10 mm/s, it pulls back with 5 N.
  CHECK_THAT(spring::DamperForceN(d, 10.0), WithinAbs(-5.0, 1e-12));
  Spring mixed = d;
  mixed.coils = 3.0;
  CHECK_THAT(spring::Refusal(mixed), ContainsSubstring("a spring's"));

  // The rate a steel coil has: G d^4 / (8 D^3 n), 79300 * 81 / (8 * 8000 *
  // 10) N/mm.
  CHECK_THAT(spring::CoilRateNPerMm(3.0, 20.0, 10.0),
             WithinAbs(79300.0 * 81.0 / 640000.0, 1e-9));
}

TEST_CASE("A spring on a slide: its length and force at every sample of a "
          "motion study",
          "[assembly][spring][motion]") {
  Rig r;
  SlideRig(r);
  const Spring s = ReturnSpring(r);
  std::string why;
  const auto ends = spring::ResolveEnds(r.asmDoc, s, r.Parts(), nullptr, &why);
  REQUIRE(ends);
  CHECK(ends->occA == r.occ["rail"]);
  CHECK(ends->occB == r.occ["carriage"]);

  const motion::Result run = RunSlide(r, 0.0, 30.0, 7);
  const spring::OverRun o = spring::Over(s, *ends, r.asmDoc, run);
  REQUIRE(o.rows.size() == 7);
  for (const spring::SampleRow& row : o.rows) {
    INFO("sample " << row.sample << " at " << row.driver << " mm");
    REQUIRE(row.solved);
    // The carriage slides along +X: the spring is 60 mm plus the slide.
    const double want = 60.0 + row.driver;
    CHECK_THAT(row.lengthMm, WithinAbs(want, 1e-6));
    REQUIRE(row.forceN);
    CHECK_THAT(*row.forceN, WithinAbs(2.0 * (80.0 - want), 1e-5));
    CHECK_THAT(row.lengthPerDriver, WithinAbs(1.0, 1e-6));
    CHECK(row.state == spring::State::Ok);
  }
  CHECK(o.refused.empty());
  CHECK_THAT(o.minLengthMm, WithinAbs(60.0, 1e-6));
  CHECK_THAT(o.maxLengthMm, WithinAbs(90.0, 1e-6));
  CHECK_THAT(*o.maxForceN, WithinAbs(40.0, 1e-5));
  CHECK_THAT(*o.minForceN, WithinAbs(-20.0, 1e-5));

  // A damper between the same ends: its force at a driver speed of 4 mm/s
  // is the damping times the stroke speed, against it.
  Spring d;
  d.kind = SpringKind::Damper;
  d.name = "Buffer";
  d.a = s.a;
  d.b = s.b;
  d.dampingNsPerMm = 0.5;
  d.bodyDMm = 16.0;
  d.bodyLengthMm = 50.0;
  d.rodDMm = 6.0;
  const spring::OverRun od = spring::Over(d, *ends, r.asmDoc, run, 4.0);
  for (const spring::SampleRow& row : od.rows) {
    REQUIRE(row.forceN);
    CHECK_THAT(*row.forceN, WithinAbs(-2.0, 1e-6));
  }
  const spring::OverRun noSpeed = spring::Over(d, *ends, r.asmDoc, run);
  CHECK_FALSE(noSpeed.rows.front().forceN);
  CHECK_THAT(noSpeed.rows.front().forceWhy, ContainsSubstring("driver speed"));
}

TEST_CASE("A spring compressed to solid over a motion study is refused at "
          "those samples, and one stretched past its maximum",
          "[assembly][spring][motion]") {
  Rig r;
  SlideRig(r);
  Spring s = ReturnSpring(r);
  s.maxLengthMm = 85.0;
  std::string why;
  const auto ends = spring::ResolveEnds(r.asmDoc, s, r.Parts(), nullptr, &why);
  REQUIRE(ends);
  // From -40 to +40 mm: the spring from 20 to 100 mm, solid at 30 or less
  // (samples at 20 and 30 mm long), past 85 mm at 90 and 100.
  const motion::Result run = RunSlide(r, -40.0, 40.0, 9);
  const spring::OverRun o = spring::Over(s, *ends, r.asmDoc, run);
  CHECK(o.solidAt == std::vector<size_t>{0, 1});
  CHECK(o.overMaxAt == std::vector<size_t>{7, 8});
  CHECK(o.rows[0].state == spring::State::Solid);
  CHECK(o.rows[4].state == spring::State::Ok);
  CHECK_THAT(o.refused, ContainsSubstring("at sample 0") &&
                            ContainsSubstring("compressed to solid") &&
                            ContainsSubstring("'Return'"));
}

TEST_CASE("A spring's force is a load in mate reactions: a held slide holds "
          "exactly what the spring pushes with",
          "[assembly][spring][reactions]") {
  Rig r;
  SlideRig(r);
  r.asmDoc.AddSpring(ReturnSpring(r));
  // Where it stands: 60 mm long, 40 N pushing the carriage along +X. The
  // slide is free along X, so unheld the load is refused, naming it.
  reactions::Request req;
  const auto prepare = [&](const reactions::Request& q) {
    return reactions::Prepare(r.asmDoc, r.Parts(), nullptr, q, nullptr);
  };
  const auto at = [&](const reactions::Prepared& p) {
    return reactions::At(
        p, [&](uint64_t id) { return r.asmDoc.FindById(id)->Rigid(); });
  };
  CHECK_THROWS_WITH(reactions::Solve(at(prepare(req))),
                    ContainsSubstring("mate 'slide'"));
  req.hold.push_back({r.mate["slide"]});
  const reactions::Problem p = at(prepare(req));
  REQUIRE(p.springs.size() == 1);
  CHECK_THAT(p.springs[0].lengthMm, WithinAbs(60.0, 1e-9));
  CHECK_THAT(p.springs[0].forceN, WithinAbs(40.0, 1e-9));
  const reactions::Solution s = reactions::Solve(p);
  REQUIRE(s.joints.size() == 1);
  // The hold pushes back along the connector's Z (world X).
  CHECK_THAT(std::abs(s.joints[0].heldForceN.z), WithinAbs(40.0, 1e-9));

  // Moved to solid, the statics refuse it, naming the spring.
  Spring& sp = r.asmDoc.GetSprings().front();
  sp.coils = 25.0; // solid at 75 mm, longer than it stands
  sp.freeLengthMm = 90.0;
  CHECK_THROWS_WITH(at(prepare(req)),
                    ContainsSubstring("compressed to solid") &&
                        ContainsSubstring("'Return'"));
}

TEST_CASE("Springs read back as written and refuse what they do not know",
          "[assembly][spring][golden]") {
  namespace fs = std::filesystem;
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "v294-springs.json";
  fs::path expectPath = golden;
  expectPath.replace_extension(".expect.json");
  nlohmann::json expect;
  std::ifstream(expectPath) >> expect;
  auto loaded = DocumentIO::LoadAssembly(golden.string());
  REQUIRE(loaded.has_value());
  const std::vector<Spring>& springs = (*loaded)->GetSprings();
  REQUIRE(springs.size() == expect.at("springs").size());
  for (size_t i = 0; i < springs.size(); i++) {
    const nlohmann::json& e = expect.at("springs").at(i);
    const Spring& s = springs[i];
    CHECK(s.id == e.at("id").get<uint64_t>());
    CHECK(s.name == e.at("name").get<std::string>());
    CHECK(spring::KindName(s.kind) == e.at("kind").get<std::string>());
    CHECK(s.a.at.anchor.frameId == e.at("a_frame").get<uint64_t>());
    CHECK(s.b.pointMm.has_value() == e.at("b_point").get<bool>());
    CHECK(spring::SolidLengthMm(s) == e.at("solid_length_mm").get<double>());
    CHECK(*spring::MaxLengthMm(s) == e.at("max_length_mm").get<double>());
    CHECK(s.partId == e.at("part_id").get<uint64_t>());
    CHECK(s.occurrenceId == e.at("occurrence").get<uint64_t>());
    if (e.contains("rate_n_per_mm"))
      CHECK(*s.rateNPerMm == e.at("rate_n_per_mm").get<double>());
    if (e.contains("preload_n"))
      CHECK(s.preloadN == e.at("preload_n").get<double>());
    if (e.contains("damping_n_s_per_mm"))
      CHECK(s.dampingNsPerMm == e.at("damping_n_s_per_mm").get<double>());
    // Written and read again, the same.
    const nlohmann::json written = DocumentIO::SpringToJson(s);
    CHECK(DocumentIO::SpringToJson(DocumentIO::SpringFromJson(written)) ==
          written);
  }
  // A new object takes an id past the loaded ones.
  Spring next = springs.front();
  CHECK((*loaded)->AddSpring(std::move(next)) > 6);

  const auto refusal = [](const char* text) {
    try {
      (void)DocumentIO::SpringFromJson(nlohmann::json::parse(text));
    } catch (const std::exception& e) {
      return std::string(e.what());
    }
    return std::string();
  };
  const std::string base =
      R"("type": "Spring", "id": 1, "name": "s", "part_id": 2,
         "occurrence": 3, "a": {"occurrence": 1, "frame": 4},
         "b": {"occurrence": 2, "point_mm": [0, 0, 0]}, )";
  const std::string coil =
      R"("free_length_mm": 80, "wire_d_mm": 3, "coil_d_mm": 20, "coils": 10)";
  const auto json = [&](const std::string& rest) {
    return "{" + base + rest + "}";
  };
  CHECK(
      refusal(json(R"("kind": "spring", "rate_n_per_mm": 2, )" + coil).c_str())
          .empty());
  CHECK_THAT(
      refusal(json(R"("kind": "coil", "rate_n_per_mm": 2, )" + coil).c_str()),
      ContainsSubstring("kind 'coil'") && ContainsSubstring("spring, damper"));
  CHECK_THAT(refusal(json(R"("kind": "spring", "rate": 2, )" + coil).c_str()),
             ContainsSubstring("unknown spring key 'rate'") &&
                 ContainsSubstring("rate_n_per_mm"));
  CHECK_THAT(refusal(json(R"("kind": "spring", )" + coil).c_str()),
             ContainsSubstring("one of the two"));
  CHECK_THAT(refusal(json(R"("kind": "spring", "rate_n_per_mm": 2,
                      "table": [{"length_mm": 40, "force_n": 5},
                                {"length_mm": 80, "force_n": 0}], )" +
                          coil)
                         .c_str()),
             ContainsSubstring("one of the two"));
  CHECK_THAT(refusal(json(R"("kind": "damper", "damping_n_s_per_mm": 1,
                      "body_d_mm": 10, "body_length_mm": 40, "rod_d_mm": 4,
                      "coils": 3)")
                         .c_str()),
             ContainsSubstring("a spring's"));
  CHECK_THAT(refusal(R"({"type": "Spring", "id": 1, "name": "s",
                         "part_id": 2, "occurrence": 3, "kind": "spring",
                         "a": {"occurrence": 1, "frame": 4,
                               "point_mm": [0, 0, 0]},
                         "b": {"occurrence": 2, "frame": 5},
                         "rate_n_per_mm": 2, "free_length_mm": 80,
                         "wire_d_mm": 3, "coil_d_mm": 20, "coils": 10})"),
             ContainsSubstring("end a"));
}

namespace {

// A lever on a hinge about +Y at the origin, and a torsion spring on it:
// 120 N*mm/rad, free at -15 deg, 8 N*mm of preload, between -30 and 90 deg.
void HingeRig(Rig& r) {
  r.Body("bracket", {{"pivot", {0, 0, 0}, {0, 1, 0}}}, true);
  r.Body("lever", {{"pivot", {0, 0, 0}, {0, 1, 0}}});
  r.Join("hinge", MateType::Revolute, "bracket", "pivot", "lever", "pivot");
  const assembly::SolveReport rep = assembly::Solve(r.asmDoc, r.Parts());
  REQUIRE(rep.erroredMates == 0);
}

Spring TorsionOn(uint64_t mate) {
  Spring s;
  s.kind = SpringKind::Torsion;
  s.name = "Return";
  s.mateId = mate;
  s.rateNmmPerRad = 120.0;
  s.freeAngleDeg = -15.0;
  s.preloadNmm = 8.0;
  s.minAngleDeg = -30.0;
  s.maxAngleDeg = 90.0;
  s.wireDMm = 2.0;
  s.coilDMm = 16.0;
  s.coils = 5.0;
  return s;
}

} // namespace

TEST_CASE("A torsion spring's law: a moment about its mate's axis, its "
          "limits, and what it refuses",
          "[assembly][spring]") {
  Spring s = TorsionOn(7);
  CHECK(spring::Refusal(s).empty());
  CHECK(std::string(spring::KindName(s.kind)) == "torsion");
  CHECK(spring::KindFromName("torsion") == SpringKind::Torsion);
  const double deg = std::numbers::pi / 180.0;
  // preload + rate (free - angle): at 30 deg, 8 + 120 (-45 deg).
  CHECK_THAT(spring::MomentNmm(s, 30.0 * deg),
             WithinAbs(8.0 - 120.0 * 45.0 * deg, 1e-12));
  CHECK_THAT(spring::MomentNmm(s, -15.0 * deg), WithinAbs(8.0, 1e-12));
  CHECK(spring::StateAt(s, 0.0) == spring::State::Ok);
  CHECK(spring::StateAt(s, -30.0 * deg) == spring::State::Ok);
  CHECK(spring::StateAt(s, -31.0 * deg) == spring::State::UnderMin);
  CHECK(spring::StateAt(s, 91.0 * deg) == spring::State::OverMax);
  CHECK_THAT(spring::StateWhy(s, 95.0 * deg),
             ContainsSubstring("wound past its limit") &&
                 ContainsSubstring("95 deg") && ContainsSubstring("90 deg"));
  std::string why;
  CHECK_FALSE(spring::ForceN(s, 0.0, &why));
  CHECK_THAT(why, ContainsSubstring("moment"));

  Spring ends = s;
  ends.a.at.occurrenceId = 1;
  CHECK_THAT(spring::Refusal(ends), ContainsSubstring("not between ends"));
  Spring noMate = s;
  noMate.mateId = 0;
  CHECK_THAT(spring::Refusal(noMate), ContainsSubstring("states `mate`"));
  Spring noRate = s;
  noRate.rateNmmPerRad.reset();
  CHECK_THAT(spring::Refusal(noRate), ContainsSubstring("rate_n_mm_per_rad"));
  Spring linear = s;
  linear.freeLengthMm = 50.0;
  CHECK_THAT(spring::Refusal(linear), ContainsSubstring("free_length_mm"));
  Spring backwards = s;
  backwards.minAngleDeg = 100.0;
  CHECK_THAT(spring::Refusal(backwards), ContainsSubstring("below"));
  // A linear spring stating a torsion spring's field.
  Spring other;
  other.name = "s";
  other.freeLengthMm = 80.0;
  other.rateNPerMm = 2.0;
  other.wireDMm = 3.0;
  other.coilDMm = 20.0;
  other.coils = 10.0;
  other.mateId = 3;
  CHECK_THAT(spring::Refusal(other), ContainsSubstring("kind 'torsion'"));
}

TEST_CASE("A torsion spring on a mate that does not turn is refused, naming "
          "the mate types it takes",
          "[assembly][spring]") {
  Rig r;
  SlideRig(r);
  const Spring s = TorsionOn(r.mate["slide"]);
  CHECK(spring::Refusal(s).empty()); // its mate is not looked at there
  std::string why;
  CHECK_FALSE(spring::ResolveEnds(r.asmDoc, s, r.Parts(), nullptr, &why));
  CHECK_THAT(why, ContainsSubstring("'slide' is a slider") &&
                      ContainsSubstring("revolute or a cylindrical"));
  r.asmDoc.AddSpring(s);
  reactions::Request req;
  req.hold.push_back({r.mate["slide"]});
  CHECK_THROWS_WITH(
      reactions::Prepare(r.asmDoc, r.Parts(), nullptr, req, nullptr),
      ContainsSubstring("revolute or a cylindrical"));
}

TEST_CASE("A torsion spring over a motion study: its angle is the hinge's "
          "and its moment the law's at every sample, past its limit refused",
          "[assembly][spring][motion]") {
  Rig r;
  HingeRig(r);
  const Spring s = TorsionOn(r.mate["hinge"]);
  std::string why;
  const auto ends = spring::ResolveEnds(r.asmDoc, s, r.Parts(), nullptr, &why);
  REQUIRE(ends);
  CHECK(ends->occA == r.occ["bracket"]);
  CHECK(ends->occB == r.occ["lever"]);
  MotionStudy study;
  study.driverMate = r.mate["hinge"];
  study.driverDof = MateDof::Rotation;
  const double deg = std::numbers::pi / 180.0;
  study.from = -20.0 * deg;
  study.to = 100.0 * deg;
  study.samples = 7; // every 20 deg
  study.checkClash = false;
  const motion::Result run = motion::Run(r.asmDoc, r.Parts(), nullptr, study);
  REQUIRE(run.error.empty());
  const spring::OverRun o = spring::Over(s, *ends, r.asmDoc, run);
  REQUIRE(o.rows.size() == 7);
  for (const spring::SampleRow& row : o.rows) {
    INFO("sample " << row.sample);
    REQUIRE(row.solved);
    // Read off the lever's pose: turned about +Y by t, its X goes to
    // (cos t, 0, -sin t).
    const glm::dmat4 w =
        spring::WorldAt(run.samples[row.sample], r.asmDoc, r.occ["lever"]);
    const double t = std::atan2(-w[0].z, w[0].x);
    CHECK_THAT(row.lengthMm, WithinAbs(t, 1e-9));
    CHECK_THAT(row.lengthMm, WithinAbs(row.driver, 1e-9));
    CHECK_THAT(row.lengthPerDriver, WithinAbs(1.0, 1e-9));
    REQUIRE(row.forceN);
    CHECK_THAT(*row.forceN, WithinAbs(8.0 + 120.0 * (-15.0 * deg - t), 1e-6));
  }
  // 100 deg is past its 90 deg maximum.
  CHECK(o.overMaxAt == std::vector<size_t>{6});
  CHECK(o.underMinAt.empty());
  CHECK_THAT(o.refused, ContainsSubstring("at sample 6") &&
                            ContainsSubstring("wound past its limit"));
}

TEST_CASE("A torsion spring reads back as written",
          "[assembly][spring][golden]") {
  namespace fs = std::filesystem;
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "vNEXT-torsion-spring.json";
  fs::path expectPath = golden;
  expectPath.replace_extension(".expect.json");
  nlohmann::json expect;
  std::ifstream(expectPath) >> expect;
  auto loaded = DocumentIO::LoadAssembly(golden.string());
  REQUIRE(loaded.has_value());
  const std::vector<Spring>& springs = (*loaded)->GetSprings();
  REQUIRE(springs.size() == expect.at("springs").size());
  const nlohmann::json& e = expect.at("springs").at(0);
  const Spring& s = springs[0];
  CHECK(s.id == e.at("id").get<uint64_t>());
  CHECK(s.name == e.at("name").get<std::string>());
  CHECK(spring::KindName(s.kind) == e.at("kind").get<std::string>());
  CHECK(s.mateId == e.at("mate").get<uint64_t>());
  CHECK(*s.rateNmmPerRad == e.at("rate_n_mm_per_rad").get<double>());
  CHECK(s.freeAngleDeg == e.at("free_angle_deg").get<double>());
  CHECK(s.preloadNmm == e.at("preload_n_mm").get<double>());
  CHECK(*s.minAngleDeg == e.at("min_angle_deg").get<double>());
  CHECK(*s.maxAngleDeg == e.at("max_angle_deg").get<double>());
  CHECK_THAT(spring::MomentNmm(s, 0.0),
             WithinAbs(e.at("moment_at_0_n_mm").get<double>(), 1e-12));
  CHECK(s.a.at.occurrenceId == 0);
  CHECK(s.partId == e.at("part_id").get<uint64_t>());
  CHECK(s.occurrenceId == e.at("occurrence").get<uint64_t>());
  const nlohmann::json written = DocumentIO::SpringToJson(s);
  CHECK_FALSE(written.contains("a"));
  CHECK(DocumentIO::SpringToJson(DocumentIO::SpringFromJson(written)) ==
        written);

  // Refused: ends on a torsion spring, and one with no mate.
  nlohmann::json withEnds = written;
  withEnds["a"] = {{"occurrence", 1}, {"frame", 4}};
  CHECK_THROWS_WITH(DocumentIO::SpringFromJson(withEnds),
                    ContainsSubstring("not between ends"));
  nlohmann::json noMate = written;
  noMate.erase("mate");
  CHECK_THROWS_WITH(DocumentIO::SpringFromJson(noMate),
                    ContainsSubstring("torsion spring its mate"));
}
