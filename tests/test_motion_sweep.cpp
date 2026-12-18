// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Swept volumes (src/core/MotionSweep.{h,cpp},
// docs/assemblies/README.md#swept-volumes), checked against sweeps whose
// surface is known in closed form: a sphere on a turning arm sweeps a torus
// segment capped by two half-spheres (Pappus for its volume), a block on a
// slider sweeps the block stretched. Every vertex of the envelope must lie
// within the deviation the plan states of the true surface, and the volume
// within that deviation times the area.

#include "core/Document.h"
#include "core/Feature.h"
#include "core/MeasureContainment.h"
#include "core/MeshCollide.h"
#include "core/MeshMeasure.h"
#include "core/MotionStudy.h"
#include "core/MotionSweep.h"
#include "core/MotionValue.h"
#include "core/Occurrence.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/SketchFeature.h"
#include "core/features/SweptVolumeFeature.h"
#include "core/io/Serialization.h"
#include "core/mesh/MeshBoolean.h"
#include "core/mesh/MeshBvh.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <glm/gtc/matrix_transform.hpp>

#include <cmath>
#include <map>
#include <memory>

using Catch::Approx;
using Catch::Matchers::ContainsSubstring;

namespace {

constexpr double kPi = 3.14159265358979323846;

struct World {
  std::map<uint64_t, std::unique_ptr<Document>> parts;
  AssemblyDocument asmDoc;
  assembly::PartResolver Parts() {
    return [this](uint64_t id, uint64_t) -> const Document* {
      const auto it = parts.find(id);
      return it == parts.end() ? nullptr : it->second.get();
    };
  }
  uint64_t Place(const char* name, uint64_t part) {
    Occurrence o;
    o.name = name;
    o.partId = part;
    return asmDoc.AddOccurrence(std::move(o));
  }
};

std::unique_ptr<Document> SpherePart(glm::dvec3 c, double r) {
  auto d = std::make_unique<Document>();
  d->AddFeature(std::make_unique<SphereFeature>("S", c, r));
  d->Regenerate();
  return d;
}

std::unique_ptr<Document> BoxPart(glm::dvec3 at, double w, double h,
                                  double dp) {
  auto d = std::make_unique<Document>();
  d->AddFeature(std::make_unique<BoxFeature>("B", at, w, h, dp));
  d->Regenerate();
  return d;
}

// `n` samples turning `turning` about Z from 0 to `toDeg`; `still` stays.
motion::Result TurnRun(uint64_t turning, uint64_t still, double toDeg, int n) {
  motion::Result r;
  for (int i = 0; i < n; i++) {
    motion::Sample s;
    s.value = glm::radians(toDeg * i / (n - 1));
    s.worlds.emplace_back(
        turning, glm::rotate(glm::dmat4(1.0), s.value, glm::dvec3(0, 0, 1)));
    if (still != 0)
      s.worlds.emplace_back(still, glm::dmat4(1.0));
    r.samples.push_back(s);
  }
  return r;
}

motion::Result SlideRun(uint64_t sliding, double lengthMm, int n) {
  motion::Result r;
  for (int i = 0; i < n; i++) {
    motion::Sample s;
    s.value = lengthMm * i / (n - 1);
    s.worlds.emplace_back(
        sliding,
        glm::translate(glm::dmat4(1.0), glm::dvec3(s.value, 0.0, 0.0)));
    r.samples.push_back(s);
  }
  return r;
}

struct Swept {
  motion::SweepPlan plan;
  mesh::TriMesh envelope;
};

Swept Sweep(World& w, const std::vector<const motion::Result*>& runs,
            const motion::SweepSource& src, double clearance,
            double resolution = 0.0) {
  std::vector<motion::SweptBody> bodies;
  const std::string why =
      motion::Collect(w.asmDoc, w.Parts(), nullptr, runs, src, bodies);
  INFO(why);
  REQUIRE(why.empty());
  Swept s;
  s.plan = motion::PlanSweep(bodies, clearance, resolution);
  INFO(s.plan.refusal);
  REQUIRE(s.plan.refusal.empty());
  motion::SweepStats stats;
  std::string error;
  REQUIRE(motion::SweptField(bodies, s.plan, s.envelope, stats, error));
  REQUIRE(s.envelope.Closed());
  return s;
}

// The distance from `p` to the arc of radius R about Z from 0 to `theta`.
double ToArc(glm::dvec3 p, double R, double theta) {
  double phi = std::atan2(p.y, p.x);
  if (phi < -kPi / 2)
    phi += 2 * kPi; // the far side, past the end
  if (phi >= 0.0 && phi <= theta) {
    const double rho = std::hypot(p.x, p.y);
    return std::hypot(rho - R, p.z);
  }
  const glm::dvec3 a(R, 0, 0), b(R * std::cos(theta), R * std::sin(theta), 0);
  return std::min(glm::length(p - a), glm::length(p - b));
}

// The worst |distance to the true surface| over the envelope's vertices.
template <class F> double WorstOff(const mesh::TriMesh& m, F trueDistance) {
  double worst = 0.0;
  for (const glm::dvec3& p : m.positions)
    worst = std::max(worst, std::abs(trueDistance(p)));
  return worst;
}

double PappusVolume(double R, double r, double theta) {
  return theta * R * kPi * r * r + 4.0 / 3.0 * kPi * r * r * r;
}

double PappusArea(double R, double r, double theta) {
  return theta * R * 2.0 * kPi * r + 4.0 * kPi * r * r;
}

} // namespace

TEST_CASE("a screw between two poses ends at them and turns about its axis",
          "[motion][mesh]") {
  // A turn of 90 degrees about Z through (10, 0, 0) and a slide of 4.
  const glm::dmat4 a = glm::translate(glm::dmat4(1.0), {3, 1, 2});
  const glm::dmat4 about =
      glm::translate(glm::dmat4(1.0), glm::dvec3(10, 0, 4)) *
      glm::rotate(glm::dmat4(1.0), kPi / 2, glm::dvec3(0, 0, 1)) *
      glm::translate(glm::dmat4(1.0), glm::dvec3(-10, 0, 0));
  const glm::dmat4 b = about * a;
  const glm::dmat4 end = motion::ScrewAt(a, b, 1.0 - 1e-12);
  for (int c = 0; c < 4; c++)
    for (int r = 0; r < 4; r++)
      CHECK(end[c][r] == Approx(b[c][r]).margin(1e-9));
  // Halfway: 45 degrees about the axis and half the slide.
  const glm::dmat4 half = motion::ScrewAt(a, b, 0.5);
  const glm::dvec3 p = glm::dvec3(half * glm::dvec4(0, 0, 0, 1));
  const glm::dvec3 start(3, 1, 2);
  const glm::dvec3 off = start - glm::dvec3(10, 0, 0);
  const double c = std::cos(kPi / 4), s = std::sin(kPi / 4);
  const glm::dvec3 want =
      glm::dvec3(10, 0, 2) +
      glm::dvec3(c * off.x - s * off.y, s * off.x + c * off.y, 0) +
      glm::dvec3(0, 0, 2);
  CHECK(glm::length(p - want) < 1e-9);
  // The step count: the farthest corner of a unit box at (3, 1, 2) travels
  // its arc about the axis plus the slide.
  const int n = motion::ScrewStepCount(a, b, {0, 0, 0}, {1, 1, 1}, 1.0);
  const double far = std::hypot(3.0 - 10.0, 2.0);
  CHECK(n == int(std::ceil(far * kPi / 2 + 4.0)));
}

TEST_CASE("a sphere on a turning arm sweeps a torus segment",
          "[motion][mesh]") {
  const double R = 50.0, r = 10.0, theta = kPi / 2;
  World w;
  w.parts[1] = SpherePart({R, 0, 0}, r);
  const uint64_t arm = w.Place("arm", 1);
  const motion::Result run = TurnRun(arm, 0, 90.0, 19);
  motion::SweepSource src;
  src.of = {{arm}};

  SECTION("the swept surface, at the derived resolution and a finer one") {
    for (double res : {0.0, 0.75}) {
      const Swept s = Sweep(w, {&run}, src, 0.0, res);
      INFO("resolution " << s.plan.cellMm << " deviation "
                         << s.plan.deviationMm);
      if (res == 0.0) // a hundredth of the envelope's diagonal
        CHECK(s.plan.derivedCell);
      const double worst = WorstOff(
          s.envelope, [&](glm::dvec3 p) { return ToArc(p, R, theta) - r; });
      // The stated deviation is the bound; on a smooth sweep the surface
      // lands far inside it, within a tenth of a cell.
      CHECK(worst <= s.plan.deviationMm);
      CHECK(worst <= 0.1 * s.plan.cellMm);
      CHECK(std::abs(s.envelope.Volume() - PappusVolume(R, r, theta)) <=
            PappusArea(R, r, theta) * s.plan.deviationMm);
    }
  }
  SECTION("with a clearance: the torus of the grown radius") {
    const double c = 3.0;
    const Swept s = Sweep(w, {&run}, src, c);
    CHECK(WorstOff(s.envelope, [&](glm::dvec3 p) {
            return ToArc(p, R, theta) - (r + c);
          }) <= s.plan.deviationMm);
    CHECK(std::abs(s.envelope.Volume() - PappusVolume(R, r + c, theta)) <=
          PappusArea(R, r + c, theta) * s.plan.deviationMm);
  }
  SECTION("three samples sweep what nineteen do: the screw fills between") {
    const motion::Result sparse = TurnRun(arm, 0, 90.0, 3);
    const Swept s = Sweep(w, {&sparse}, src, 0.0);
    // 45 degrees apart the spheres alone would leave gaps 18 mm wide.
    CHECK(WorstOff(s.envelope, [&](glm::dvec3 p) {
            return ToArc(p, R, theta) - r;
          }) <= 0.1 * s.plan.cellMm);
  }
}

TEST_CASE("a block on a slider sweeps the block stretched", "[motion][mesh]") {
  const double L = 60.0;
  World w;
  w.parts[1] = BoxPart({0, 0, 0}, 20, 10, 8);
  const uint64_t block = w.Place("block", 1);
  glm::dvec3 lo, hi;
  {
    double used = 0.0;
    (void)used;
    const Body& b = w.parts[1]->GetBodies().front();
    BodyBounds(b, lo, hi);
  }
  const glm::dvec3 slo = lo, shi = hi + glm::dvec3(L, 0, 0);
  // The signed distance to the stretched block (an exact box SDF).
  const auto boxDistance = [&](glm::dvec3 p) {
    const glm::dvec3 c = 0.5 * (slo + shi), e = 0.5 * (shi - slo);
    const glm::dvec3 q = glm::abs(p - c) - e;
    return glm::length(glm::max(q, glm::dvec3(0.0))) +
           std::min(std::max(q.x, std::max(q.y, q.z)), 0.0);
  };
  motion::SweepSource src;
  src.of = {{block}};
  const motion::Result nine = SlideRun(block, L, 9);
  const motion::Result three = SlideRun(block, L, 3);
  const Swept a = Sweep(w, {&nine}, src, 0.0);
  const Swept b = Sweep(w, {&three}, src, 0.0);
  for (const Swept* s : {&a, &b}) {
    // The level set rounds the block's edges inside a cell: a vertex stands
    // off the true surface by no more than the deviation.
    CHECK(WorstOff(s->envelope, boxDistance) <= s->plan.deviationMm);
    const glm::dvec3 e = shi - slo;
    const double area = 2 * (e.x * e.y + e.y * e.z + e.z * e.x);
    CHECK(std::abs(s->envelope.Volume() - e.x * e.y * e.z) <=
          area * s->plan.deviationMm);
  }
  // Nine samples and three: the same body, within the deviation.
  CHECK(std::abs(a.envelope.Volume() - b.envelope.Volume()) <=
        2 * (60 + 80 * 8 + 10 * 8) * 10 * a.plan.deviationMm);
}

TEST_CASE("in a moving occurrence's frame the still part sweeps the other "
          "way",
          "[motion][mesh]") {
  // The arm turns 90 degrees; a sphere on the ground at (50, 0, 0) seen from
  // the arm turns -90: the same torus segment, mirrored across X.
  const double R = 50.0, r = 10.0, theta = kPi / 2;
  World w;
  w.parts[1] = SpherePart({R, 0, 0}, r);
  w.parts[2] = BoxPart({-5, -5, -5}, 10, 10, 10);
  const uint64_t ball = w.Place("ball", 1);
  const uint64_t arm = w.Place("arm", 2);
  const motion::Result run = TurnRun(arm, ball, 90.0, 10);
  motion::SweepSource src;
  src.of = {{ball}};
  src.frame = {arm};
  const Swept s = Sweep(w, {&run}, src, 0.0);
  CHECK(WorstOff(s.envelope, [&](glm::dvec3 p) {
          return ToArc({p.x, -p.y, p.z}, R, theta) - r;
        }) <= s.plan.deviationMm);
  // The ball, posed in the arm's frame at every sample, is inside the
  // envelope grown by the deviation.
  auto env = std::make_shared<mesh::TriMesh>(s.envelope);
  const mesh::Bvh tree(env);
  for (const motion::Sample& smp : run.samples) {
    const glm::dmat4 armAt = smp.worlds.front().second;
    const glm::dvec3 centre =
        glm::dvec3(glm::inverse(armAt) * glm::dvec4(R, 0, 0, 1));
    CHECK(std::abs(tree.Winding(centre)) > 0.5);
  }
  SECTION("the frame may not be what it sweeps") {
    std::vector<motion::SweptBody> bodies;
    motion::SweepSource bad;
    bad.of = {{arm}};
    bad.frame = {arm};
    CHECK_THAT(
        motion::Collect(w.asmDoc, w.Parts(), nullptr, {&run}, bad, bodies),
        ContainsSubstring("does not move"));
  }
}

TEST_CASE("a sweep refuses what it cannot honestly build", "[motion][mesh]") {
  World w;
  w.parts[1] = SpherePart({50, 0, 0}, 10);
  const uint64_t arm = w.Place("arm", 1);
  motion::Result run = TurnRun(arm, 0, 90.0, 5);
  motion::SweepSource src;
  src.of = {{arm}};
  std::vector<motion::SweptBody> bodies;
  SECTION("an unsolved sample is not swept") {
    run.samples[2].solved = false;
    CHECK_THAT(
        motion::Collect(w.asmDoc, w.Parts(), nullptr, {&run}, src, bodies),
        ContainsSubstring("sample 2 of run 1 did not solve"));
  }
  SECTION("an occurrence that is not there") {
    src.of = {{arm + 40}};
    CHECK_THAT(
        motion::Collect(w.asmDoc, w.Parts(), nullptr, {&run}, src, bodies),
        ContainsSubstring("does not resolve"));
  }
  SECTION("a grid past the memory bound names the resolution that fits") {
    REQUIRE(motion::Collect(w.asmDoc, w.Parts(), nullptr, {&run}, src, bodies)
                .empty());
    const motion::SweepPlan p = motion::PlanSweep(bodies, 0.0, 0.01);
    CHECK_THAT(p.refusal, ContainsSubstring("past the"));
    CHECK_THAT(p.refusal, ContainsSubstring("fits"));
    // ... and that resolution does fit.
    const size_t at = p.refusal.rfind("resolution_mm ");
    REQUIRE(at != std::string::npos);
    const double fits = std::stod(p.refusal.substr(at + 14));
    CHECK(motion::PlanSweep(bodies, 0.0, fits * 1.01).refusal.empty());
  }
  SECTION("a negative clearance") {
    REQUIRE(motion::Collect(w.asmDoc, w.Parts(), nullptr, {&run}, src, bodies)
                .empty());
    CHECK_THAT(motion::PlanSweep(bodies, -1.0, 0.0).refusal,
               ContainsSubstring("clearance_mm"));
  }
  SECTION("a cancel stops it") {
    REQUIRE(motion::Collect(w.asmDoc, w.Parts(), nullptr, {&run}, src, bodies)
                .empty());
    const motion::SweepPlan p = motion::PlanSweep(bodies, 0.0, 0.0);
    mesh::TriMesh out;
    motion::SweepStats stats;
    std::string error;
    CHECK_FALSE(
        motion::SweptField(bodies, p, out, stats, error, [] { return true; }));
    CHECK(stats.cancelled);
  }
}

TEST_CASE("a sweep's snapshot reads back as written, and refuses damage",
          "[motion][mesh]") {
  World w;
  w.parts[1] = SpherePart({50, 0, 0}, 10);
  const uint64_t arm = w.Place("arm", 1);
  const motion::Result run = TurnRun(arm, 0, 90.0, 4);
  motion::SweepSource src;
  src.of = {{arm}};
  std::vector<motion::SweptBody> bodies;
  REQUIRE(motion::Collect(w.asmDoc, w.Parts(), nullptr, {&run}, src, bodies)
              .empty());
  const std::string bytes = motion::EncodeSwept(bodies);
  std::vector<motion::SweptBody> back;
  std::string why;
  REQUIRE(motion::DecodeSwept(bytes, back, why));
  REQUIRE(back.size() == bodies.size());
  CHECK(back[0].name == bodies[0].name);
  CHECK(back[0].mesh->Hash() == bodies[0].mesh->Hash());
  CHECK(back[0].paths == bodies[0].paths);
  CHECK(motion::EncodeSwept(back) == bytes);
  // Cut short anywhere, or one byte past: refused, never half read.
  for (size_t cut : {size_t(3), size_t(20), bytes.size() / 2, bytes.size() - 1})
    CHECK_FALSE(motion::DecodeSwept(bytes.substr(0, cut), back, why));
  CHECK_FALSE(motion::DecodeSwept(bytes + "x", back, why));
  CHECK(back.empty());
}

TEST_CASE("a SweptVolume builds its envelope from the snapshot it holds",
          "[motion][mesh][modeling]") {
  const double R = 50.0, r = 10.0, theta = kPi / 2;
  World w;
  w.parts[1] = SpherePart({R, 0, 0}, r);
  const uint64_t arm = w.Place("arm", 1);
  const motion::Result run = TurnRun(arm, 0, 90.0, 7);
  motion::SweepSource src;
  src.of = {{arm}};
  std::vector<motion::SweptBody> bodies;
  REQUIRE(motion::Collect(w.asmDoc, w.Parts(), nullptr, {&run}, src, bodies)
              .empty());
  const std::string bytes = motion::EncodeSwept(bodies);

  Document part;
  auto sv = std::make_unique<SweptVolumeFeature>("Envelope");
  sv->assembly = 7;
  sv->studies = {3};
  sv->of = {{arm}};
  sv->hasClearance = true;
  sv->clearanceMm = 2.0;
  sv->sourceKey = SweptVolumeFeature::KeyOf(bytes);
  sv->asset = SweptVolumeFeature::AssetNameFor(sv->sourceKey);
  sv->assemblyName = "Arm";
  part.SetAsset(sv->asset,
                std::vector<unsigned char>(bytes.begin(), bytes.end()));
  // Through the file form, so what is built is what a reopen builds.
  const nlohmann::json j = DocumentIO::FeatureToJson(*sv);
  CHECK(j.at("of") == nlohmann::json::array({arm}));
  part.AddFeature(DocumentIO::FeatureFromJson(j));
  const Feature* f = part.GetFeature(0);
  INFO(f->GetError());
  REQUIRE(f->GetError().empty());
  REQUIRE(part.GetBodies().size() == 1);
  const Body& body = part.GetBodies().front();
  REQUIRE(body.IsMesh());
  CHECK(body.reference); // by default: drawn and measured, never matter
  const auto& rep = static_cast<const SweptVolumeFeature*>(f)->report;
  CHECK(rep.built);
  CHECK(rep.poses >= 7);
  CHECK(std::abs(body.mesh->Volume() - PappusVolume(R, r + 2.0, theta)) <=
        PappusArea(R, r + 2.0, theta) * rep.deviationMm);

  SECTION("a snapshot that is not in the document fails it, naming it") {
    Document bare;
    bare.AddFeature(DocumentIO::FeatureFromJson(j));
    CHECK_THAT(bare.GetFeature(0)->GetError(),
               ContainsSubstring("cannot be read"));
  }
  SECTION("a refused take fails it with the reason") {
    nlohmann::json refused = j;
    refused["snapshot"] = {{"assembly_name", "Arm"},
                           {"refusal", "sample 3 of run 1 did not solve"}};
    Document d;
    d.AddFeature(DocumentIO::FeatureFromJson(refused));
    CHECK_THAT(d.GetFeature(0)->GetError(),
               ContainsSubstring("sample 3 of run 1 did not solve"));
  }
  SECTION("what the file form refuses") {
    nlohmann::json bad = j;
    bad["of"] = nlohmann::json::array();
    CHECK_THROWS_WITH(DocumentIO::FeatureFromJson(bad),
                      ContainsSubstring("`of`"));
    bad = j;
    bad["of"] = {"arm"};
    CHECK_THROWS(DocumentIO::FeatureFromJson(bad));
    bad = j;
    bad["snapshot"]["source_key"] = "0x0000000000000001";
    CHECK_THROWS_WITH(DocumentIO::FeatureFromJson(bad),
                      ContainsSubstring("source_key"));
    bad = j;
    bad["snapshot"]["extra"] = 1;
    CHECK_THROWS(DocumentIO::FeatureFromJson(bad));
  }
}

// A cut limited to bodies holds every other body out of it as a ghost and
// gives it back after. It found what to give back by shape identity, which
// a mesh body does not have (null): holding a mesh body out handed back
// EVERY null-shaped ghost as matter -- here a swept envelope, which then
// weighed and fused like a real body.
TEST_CASE("a scoped cut gives back the bodies it held, and only those",
          "[motion][mesh][modeling][extrude]") {
  World w;
  w.parts[1] = SpherePart({50.0, 0, 0}, 10.0);
  const uint64_t arm = w.Place("arm", 1);
  const motion::Result run = TurnRun(arm, 0, 90.0, 7);
  motion::SweepSource src;
  src.of = {{arm}};
  std::vector<motion::SweptBody> bodies;
  REQUIRE(motion::Collect(w.asmDoc, w.Parts(), nullptr, {&run}, src, bodies)
              .empty());
  const std::string bytes = motion::EncodeSwept(bodies);

  Document part;
  part.AddFeature(
      std::make_unique<BoxFeature>("A", glm::dvec3(-200, 0, 0), 4, 4, 2));
  const uint64_t a = part.GetFeature(0)->GetId();
  for (const bool reference : {false, true}) {
    auto sv =
        std::make_unique<SweptVolumeFeature>(reference ? "Ghost" : "Matter");
    sv->assembly = 7;
    sv->studies = {3};
    sv->of = {{arm}};
    sv->sourceKey = SweptVolumeFeature::KeyOf(bytes);
    sv->asset = SweptVolumeFeature::AssetNameFor(sv->sourceKey);
    sv->assemblyName = "Arm";
    sv->reference = reference;
    part.SetAsset(sv->asset,
                  std::vector<unsigned char>(bytes.begin(), bytes.end()));
    part.AddFeature(std::move(sv));
  }
  auto sk = std::make_unique<SketchFeature>("Slot", SketchPlane{PlaneType::XY});
  sk->AddRectangle({-199, 1.5}, {-197, 2.5});
  part.AddFeature(std::move(sk));
  const uint64_t sid = part.GetFeature(part.FeatureCount() - 1)->GetId();
  auto cut =
      std::make_unique<ExtrudeFeature>("Cut", sid, 5.0, ExtrudeMode::Cut);
  cut->cutBodies = {a};
  part.AddFeature(std::move(cut));
  REQUIRE(part.Regenerate());
  INFO(part.GetFeature(part.FeatureCount() - 1)->GetError());
  REQUIRE(part.GetFeature(part.FeatureCount() - 1)->GetError().empty());

  REQUIRE(part.GetBodies().size() == 3);
  for (const Body& b : part.GetBodies()) {
    INFO(b.name);
    if (b.createdBy == a)
      CHECK_FALSE(b.reference);
    else
      CHECK(b.reference ==
            (part.FindFeatureById(b.createdBy)->GetName() == "Ghost"));
  }
}

TEST_CASE("extent: a turning bar's reach is its closed form at every sample",
          "[motion][requirements]") {
  // A bar 40 long, 2 square, from the axle along +X, turned 0..90 degrees:
  // its reach along +Y is 40 sin a + cos a (the corner at (40, 1)).
  World w;
  w.parts[1] = BoxPart({0, -1, -1}, 40, 2, 2);
  const uint64_t bar = w.Place("bar", 1);
  const motion::Result run = TurnRun(bar, 0, 90.0, 10);
  MotionStudy study;
  study.id = 1;
  study.driverDof = MateDof::Rotation;
  const nlohmann::json reading = {
      {"quantity", "extent"}, {"of", bar}, {"along", {0, 1, 0}}};
  const motionvalue::Spec spec =
      motionvalue::ParseSpec({{"reading", reading}, {"take", "max"}}, true);
  const motionvalue::Series s =
      motionvalue::Evaluate(w.asmDoc, w.Parts(), nullptr, study, run, spec);
  REQUIRE(s.y.size() == 10);
  CHECK(s.yUnit == "mm");
  for (size_t i = 0; i < s.y.size(); i++) {
    const double a = glm::radians(90.0 * double(i) / 9.0);
    CHECK(s.y[i] == Approx(40 * std::sin(a) + std::cos(a)).margin(1e-3));
  }
  CHECK(motionvalue::TakeOf(s, spec).value == Approx(40.0).margin(1e-3));
  SECTION("refused: no `along`, or an unknown key") {
    CHECK_THROWS_WITH(
        motionvalue::ParseSpec(
            {{"reading", {{"quantity", "extent"}, {"of", bar}}}}, false),
        ContainsSubstring("along"));
    CHECK_THROWS_WITH(motionvalue::ParseSpec({{"reading",
                                               {{"quantity", "extent"},
                                                {"of", bar},
                                                {"along", {0, 1, 0}},
                                                {"at", 1}}}},
                                             false),
                      ContainsSubstring("at"));
  }
}

// ---- Reading an envelope (docs/assemblies/README.md#swept-volumes) ---------

namespace {

// A closed, outward box of 12 triangles from `lo` to `hi`: a mesh body.
std::shared_ptr<const mesh::TriMesh> MeshBox(glm::dvec3 lo, glm::dvec3 hi) {
  auto m = std::make_shared<mesh::TriMesh>();
  for (int k = 0; k < 8; k++)
    m->positions.push_back(
        {(k & 1) ? hi.x : lo.x, (k & 2) ? hi.y : lo.y, (k & 4) ? hi.z : lo.z});
  m->triangles = {{0, 2, 1}, {1, 2, 3}, {4, 5, 6}, {5, 7, 6},
                  {0, 1, 4}, {1, 5, 4}, {2, 6, 3}, {3, 6, 7},
                  {0, 4, 2}, {2, 4, 6}, {1, 3, 5}, {3, 7, 5}};
  mesh::BuildAdjacency(*m);
  return m;
}

Body MeshBody(const char* name, glm::dvec3 lo, glm::dvec3 hi) {
  Body b;
  b.name = name;
  b.mesh = MeshBox(lo, hi);
  return b;
}

Body BRepBox(glm::dvec3 lo, glm::dvec3 size) {
  Document d;
  d.AddFeature(std::make_unique<BoxFeature>("B", lo, size.x, size.y, size.z));
  d.Regenerate();
  return d.GetBodies().front();
}

} // namespace

TEST_CASE("a gap to a mesh body is its triangles', and inside reads 0",
          "[motion][mesh]") {
  const Body cube = MeshBody("cube", glm::dvec3(0.0), glm::dvec3(10.0));
  REQUIRE(cube.mesh->Closed());
  const Body block = BRepBox({15, 0, 0}, {5, 10, 10});
  const glm::dmat4 I(1.0);
  // A B-Rep: its tessellation, whose deflection is the tolerance.
  const collide::Gap toBrep = collide::MeshBodyDistance(
      {nullptr, cube.mesh}, I, {&block.shape, nullptr}, I);
  REQUIRE(toBrep.known);
  CHECK(toBrep.distance == Approx(5.0).margin(toBrep.tolerance + 1e-9));
  CHECK(toBrep.tolerance > 0.0);
  // Two meshes: exact, at their placements.
  const glm::dmat4 moved =
      glm::translate(glm::dmat4(1.0), glm::dvec3(12.0, 0.0, 0.0));
  const collide::Gap two = collide::MeshBodyDistance(
      {nullptr, cube.mesh}, I, {nullptr, cube.mesh}, moved);
  REQUIRE(two.known);
  CHECK(two.distance == Approx(2.0).margin(1e-9));
  CHECK(two.tolerance == 0.0);
  // Wholly inside, no triangle meeting: 0, either way round.
  const Body small = BRepBox({4, 4, 4}, {2, 2, 2});
  CHECK(collide::MeshBodyDistance({nullptr, cube.mesh}, I,
                                  {&small.shape, nullptr}, I)
            .distance == 0.0);
  const Body inner = MeshBody("inner", glm::dvec3(4.0), glm::dvec3(6.0));
  const Body big = BRepBox({-5, -5, -5}, {20, 20, 20});
  CHECK(collide::MeshBodyDistance({nullptr, inner.mesh}, I,
                                  {&big.shape, nullptr}, I)
            .distance == 0.0);
}

TEST_CASE("containment in a mesh body reads its triangles", "[motion][mesh]") {
  const std::vector<Body> volume{
      MeshBody("envelope", glm::dvec3(0.0), glm::dvec3(10.0))};
  {
    const auto r =
        Measure::Containment({BRepBox({2, 2, 2}, {4, 4, 4})}, volume);
    REQUIRE(r);
    CHECK(r->mesh);
    CHECK(r->inside);
    CHECK(r->protrusionMm == 0.0);
  }
  {
    // 3 mm out along +X: the reach, and the 3 x 4 x 4 outside.
    const auto r =
        Measure::Containment({BRepBox({9, 2, 2}, {4, 4, 4})}, volume);
    REQUIRE(r);
    CHECK_FALSE(r->inside);
    CHECK(r->protrusionMm == Approx(3.0).margin(r->toleranceMm + 1e-9));
    CHECK(r->outsideVolumeMm3 == Approx(48.0).epsilon(0.01));
  }
  {
    // An open mesh bounds nothing to be inside of: refused, named.
    Body open = MeshBody("open", glm::dvec3(0.0), glm::dvec3(10.0));
    auto m = std::make_shared<mesh::TriMesh>(*open.mesh);
    m->triangles.pop_back();
    mesh::BuildAdjacency(*m);
    open.mesh = m;
    const auto r = Measure::Containment({BRepBox({2, 2, 2}, {4, 4, 4})},
                                        std::vector<Body>{open});
    REQUIRE_FALSE(r);
    CHECK_THAT(r.error(), ContainsSubstring("'open' is an open mesh"));
  }
  // Exact mode names the mesh body it cannot read.
  CHECK_THAT(meshmeasure::ExactRefusal(volume),
             ContainsSubstring("'envelope' is a mesh"));
}

TEST_CASE("a mesh's outline along a view is its shadow's boundary",
          "[motion][mesh][drawing]") {
  // A box turned 45 degrees about Z, seen down Z: a square on its corner,
  // reaching the half-diagonal each way, one loop.
  const auto box = MeshBox(glm::dvec3(-5.0), glm::dvec3(5.0));
  const glm::dmat4 turn =
      glm::rotate(glm::dmat4(1.0), kPi / 4.0, glm::dvec3(0.0, 0.0, 1.0));
  std::vector<glm::dvec2> pts;
  for (const glm::dvec3& p : box->positions) {
    const glm::dvec3 w(turn * glm::dvec4(p, 1.0));
    pts.emplace_back(w.x, w.y);
  }
  const auto loops = mesh::Outline(pts, box->triangles);
  REQUIRE(loops.size() == 1);
  glm::dvec2 lo(1e9), hi(-1e9);
  for (const glm::dvec2& q : loops.front()) {
    lo = glm::min(lo, q);
    hi = glm::max(hi, q);
  }
  const double h = 5.0 * std::sqrt(2.0);
  CHECK(lo.x == Approx(-h).margin(1e-6));
  CHECK(hi.x == Approx(h).margin(1e-6));
  CHECK(lo.y == Approx(-h).margin(1e-6));
  CHECK(hi.y == Approx(h).margin(1e-6));
  // A ring (a box with a box-shaped hole through it, seen down the hole)
  // has its hole as a second loop.
  auto ring = std::make_shared<mesh::TriMesh>();
  const auto addBox = [&](glm::dvec3 a, glm::dvec3 b) {
    const auto m = MeshBox(a, b);
    const auto base = static_cast<uint32_t>(ring->positions.size());
    ring->positions.insert(ring->positions.end(), m->positions.begin(),
                           m->positions.end());
    for (const auto& t : m->triangles)
      ring->triangles.push_back({t[0] + base, t[1] + base, t[2] + base});
  };
  addBox({0, 0, 0}, {10, 2, 1});
  addBox({0, 8, 0}, {10, 10, 1});
  addBox({0, 0, 0}, {2, 10, 1});
  addBox({8, 0, 0}, {10, 10, 1});
  std::vector<glm::dvec2> rp;
  for (const glm::dvec3& p : ring->positions)
    rp.emplace_back(p.x, p.y);
  CHECK(mesh::Outline(rp, ring->triangles).size() == 2);
}
