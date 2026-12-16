// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// What an exact motion study asks a boolean of
// (docs/assemblies/README.md#clash-sweeps-what-a-check-costs): a seat once,
// a pair the meshes prove apart never, and everything else at every sample.
// Each case counts the booleans (motion::Result::exactChecks) and holds every
// sample's clashes to what Measure::ContactBetween says of its poses, so a
// check that was spared is one that would have said the same.

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "core/AssemblySolve.h"
#include "core/Document.h"
#include "core/Measure.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"
#include "core/features/BooleanFeature.h"
#include "core/features/FrameFeature.h"

#include <map>
#include <memory>
#include <set>
#include <utility>

using Catch::Matchers::WithinAbs;

namespace {

constexpr double kPi = 3.14159265358979323846;

// A part built feature by feature, each joined to or cut from what is there.
struct Maker {
  std::unique_ptr<Document> doc = std::make_unique<Document>();
  uint64_t last = 0;
  Maker& Add(std::unique_ptr<Feature> f, BooleanOp op = BooleanOp::Union) {
    doc->AddFeature(std::move(f));
    const uint64_t id = doc->GetFeatures().back()->GetId();
    if (last == 0) {
      last = id;
      return *this;
    }
    doc->AddFeature(std::make_unique<BooleanFeature>("Op", last, id, op));
    last = doc->GetFeatures().back()->GetId();
    return *this;
  }
  std::unique_ptr<Document> Done() {
    REQUIRE(doc->Regenerate());
    REQUIRE(doc->GetBodies().size() == 1);
    return std::move(doc);
  }
};

std::unique_ptr<Feature> Box(glm::dvec3 lo, glm::dvec3 size) {
  return std::make_unique<BoxFeature>("Box", lo, size.x, size.y, size.z);
}
// About Z, from `z` up.
std::unique_ptr<Feature> Rod(double r, double z, double h) {
  return std::make_unique<CylinderFeature>("Rod", glm::dvec3(0, 0, z),
                                           glm::dvec3(0, 0, 1), r, h);
}
std::unique_ptr<Feature> Sphere(double r) {
  return std::make_unique<SphereFeature>("Ball", glm::dvec3(0.0), r);
}

// A Frame at the part's origin whose Z is the part's X: what a mate about or
// along X stands on.
uint64_t AddXFrame(Document& doc) {
  auto f = std::make_unique<FrameFeature>("X", FrameKind::Explicit);
  f->zAxis = {1.0, 0.0, 0.0};
  f->xAxis = {0.0, 1.0, 0.0};
  doc.AddFeature(std::move(f));
  const uint64_t id = doc.GetFeatures().back()->GetId();
  REQUIRE(doc.Regenerate());
  return id;
}

// One part fixed and one moving on one mate at the origin, about or along
// Z, or X (`alongX`).
struct Pair {
  std::map<uint64_t, std::unique_ptr<Document>> parts;
  AssemblyDocument asmDoc;
  MotionStudy study;

  Pair(std::unique_ptr<Document> fixed, std::unique_ptr<Document> moving,
       MateType type, double from, double to, int samples,
       bool alongX = false) {
    parts[1] = std::make_unique<Document>();
    parts[2] = std::move(fixed);
    parts[3] = std::move(moving);
    const uint64_t carrier = Place("Carrier", 1, true);
    Place("Fixed", 2, true);
    const uint64_t mover = Place("Moving", 3, false);
    Mate m;
    m.type = type;
    m.name = "joint";
    m.flipped = false;
    m.a.occurrenceId = carrier;
    m.b.occurrenceId = mover;
    for (auto [c, part] : {std::pair{&m.a, 1}, std::pair{&m.b, 3}})
      if (alongX)
        c->anchor.frameId = AddXFrame(*parts[part]);
      else
        c->anchor.origin = true;
    study.name = "run";
    study.driverMate = asmDoc.AddMate(m);
    study.driverDof =
        type == MateType::Slider ? MateDof::Offset : MateDof::Rotation;
    study.from = from;
    study.to = to;
    study.samples = samples;
    study.clashMode = "exact";
  }
  uint64_t Place(const char* name, uint64_t part, bool fixed) {
    Occurrence o;
    o.name = name;
    o.partId = part;
    o.fixed = fixed;
    return asmDoc.AddOccurrence(std::move(o));
  }
  assembly::PartResolver Parts() {
    return [this](uint64_t id, uint64_t) -> const Document* {
      const auto it = parts.find(id);
      return it == parts.end() ? nullptr : it->second.get();
    };
  }

  // The run, every sample's clash held to the boolean at that sample's own
  // poses. Returns the result; `clashing` gets how many samples clash.
  motion::Result Run(size_t& clashing) {
    motion::Result res = motion::Run(asmDoc, Parts(), nullptr, study);
    INFO(res.error);
    REQUIRE(res.error.empty());
    REQUIRE(res.samples.size() == static_cast<size_t>(study.samples));
    CHECK(res.pairsUnknown == 0);
    REQUIRE(res.exactChecks.has_value());
    clashing = 0;
    for (const motion::Sample& s : res.samples) {
      REQUIRE(s.solved);
      std::map<uint64_t, glm::dmat4> at(s.worlds.begin(), s.worlds.end());
      const auto& occ = asmDoc.GetOccurrences();
      const auto truth = Measure::ContactBetween(
          parts[2]->GetBodies(), at.at(occ[1].id), parts[3]->GetBodies(),
          at.at(occ[2].id), false);
      REQUIRE(truth.has_value());
      REQUIRE(s.clashes.size() == (truth->Clashes() ? 1u : 0u));
      if (s.clashes.empty())
        continue;
      clashing++;
      CHECK(s.clashes[0].volume == truth->volume);
      CHECK(s.clashes[0].centroid == truth->centroid);
      CHECK(s.clashes[0].bboxMin == truth->overlapMin);
      CHECK(s.clashes[0].bboxMax == truth->overlapMax);
    }
    return res;
  }
};

// A plate 20 by 20 by 4 about the origin, bored 2 mm in radius along Z.
std::unique_ptr<Document> BoredPlate(double r = 2.0) {
  return Maker()
      .Add(Box({-10, -10, -2}, {20, 20, 4}))
      .Add(Rod(r, -3, 6), BooleanOp::Subtract)
      .Done();
}

} // namespace

TEST_CASE("A pin turning in its bore is asked once over a motion study",
          "[motion][seats]") {
  size_t clashing = 0;
  Pair p(BoredPlate(), Maker().Add(Rod(2.0, -4, 8)).Done(), MateType::Revolute,
         0.0, 1.5 * kPi, 19);
  const motion::Result res = p.Run(clashing);
  CHECK(res.clean);
  CHECK(clashing == 0);
  CHECK(res.pairsChecked == 19);
  CHECK(*res.exactChecks == 1);
  CHECK(res.pairsRepeated == 18);
}

TEST_CASE("A pin with a flat is no seat: asked at every sample",
          "[motion][seats]") {
  // The flat makes it no solid of revolution, and the plate is none: each
  // pose is a question of its own, and the meshes cross at all of them.
  size_t clashing = 0;
  Pair p(BoredPlate(),
         Maker()
             .Add(Rod(2.0, -4, 8))
             .Add(Box({1.5, -3, -5}, {2, 6, 10}), BooleanOp::Subtract)
             .Done(),
         MateType::Revolute, 0.0, 1.5 * kPi, 19);
  const motion::Result res = p.Run(clashing);
  CHECK(res.clean);
  CHECK(*res.exactChecks == 19);
  CHECK(res.pairsRepeated == 0);
}

TEST_CASE("A pin too big for its bore clashes at every turn, asked each time",
          "[motion][seats]") {
  // The same seat at every sample, and a clash at the first: a clash is
  // never another sample's answer.
  size_t clashing = 0;
  Pair p(BoredPlate(), Maker().Add(Rod(2.1, -4, 8)).Done(), MateType::Revolute,
         0.0, 1.5 * kPi, 7);
  const motion::Result res = p.Run(clashing);
  CHECK(clashing == 7);
  CHECK(*res.exactChecks == 7);
}

TEST_CASE("A seated pin slid until its collar meets the plate clashes there",
          "[motion][seats]") {
  // Seated at every sample, and a solid of revolution; but slid along the
  // bore no pose is another's, and the collar (its underside 6 mm up, the
  // plate's face at 2) enters the plate past 4 mm down.
  size_t clashing = 0;
  Pair p(BoredPlate(),
         Maker().Add(Rod(2.0, -10, 20)).Add(Rod(4.0, 6, 2)).Done(),
         MateType::Slider, 0.0, -6.0, 13);
  const motion::Result res = p.Run(clashing);
  CHECK_FALSE(res.clean);
  CHECK(clashing == 4); // 4.5, 5, 5.5 and 6 mm down
  CHECK(*res.exactChecks == 13);
  REQUIRE(res.samples[12].clashes.size() == 1);
  CHECK_THAT(res.samples[12].clashes[0].volume,
             WithinAbs(kPi * (16.0 - 4.0) * 2.0, 1e-6));
}

namespace {

// A spherical bearing: an inner ring (a ball 6 mm in radius, cut to a 6 mm
// band and bored) in a race bored by the same ball.
std::unique_ptr<Document> Race() {
  return Maker()
      .Add(Rod(10.0, -2, 4))
      .Add(Sphere(6.0), BooleanOp::Subtract)
      .Done();
}
std::unique_ptr<Document> InnerRing() {
  return Maker()
      .Add(Sphere(6.0))
      .Add(Box({-7, -7, -3}, {14, 14, 6}), BooleanOp::Intersect)
      .Add(Rod(3.0, -4, 8), BooleanOp::Subtract)
      .Done();
}

} // namespace

TEST_CASE("A ball tilting in its socket is asked once over a motion study",
          "[motion][seats]") {
  // Tilted about X, across the ring's own axis: no turn of either makes one
  // pose another, and only the ball says it cannot clash.
  size_t clashing = 0;
  Pair p(Race(), InnerRing(), MateType::Revolute, -0.3, 0.3, 13, true);
  const motion::Result res = p.Run(clashing);
  CHECK(res.clean);
  CHECK(*res.exactChecks == 1);
  CHECK(res.pairsRepeated == 12);
}

TEST_CASE("A ball drawn out of its socket clashes where it did",
          "[motion][seats]") {
  // Along X, into the race: seated at the first sample, the socket found
  // there, and every later pose is off its centre.
  size_t clashing = 0;
  Pair p(Race(), InnerRing(), MateType::Slider, 0.0, 1.5, 7, true);
  const motion::Result res = p.Run(clashing);
  CHECK(clashing == 6);
  CHECK(*res.exactChecks == 7);
}

TEST_CASE("A pair whose boxes meet and whose meshes are apart asks no boolean",
          "[motion][seats]") {
  // An arm turning inside a frame: inside the frame's box at every sample,
  // 3 mm clear of it at the nearest. Turned the same arm against a frame
  // with a narrower window, and it meets it -- at the boolean's word.
  const auto frame = [](double half) {
    return Maker()
        .Add(Box({-20, -20, -2}, {40, 40, 4}))
        .Add(Box({-half, -half, -3}, {2 * half, 2 * half, 6}),
             BooleanOp::Subtract)
        .Done();
  };
  const auto arm = [] {
    return Maker().Add(Box({-10, -1, -1}, {20, 2, 2})).Done();
  };
  size_t clashing = 0;
  Pair clear(frame(13.1), arm(), MateType::Revolute, 0.0, 0.5 * kPi, 10);
  const motion::Result res = clear.Run(clashing);
  CHECK(res.clean);
  CHECK(res.pairsChecked == 10);
  CHECK(*res.exactChecks == 0);

  Pair tight(frame(9.0), arm(), MateType::Revolute, 0.25 * kPi, 0.5 * kPi, 10);
  const motion::Result met = tight.Run(clashing);
  CHECK(clashing > 0);
  CHECK(clashing < 10);
  CHECK(*met.exactChecks >= clashing);
  CHECK(*met.exactChecks < 10);
}

TEST_CASE("A part buried in another clashes though no surfaces meet",
          "[motion][seats]") {
  // Their meshes are 5 mm apart, and one solid is inside the other.
  size_t clashing = 0;
  Pair p(Maker().Add(Box({-20, -20, -20}, {40, 40, 40})).Done(),
         Maker().Add(Box({-10, -1, -1}, {20, 2, 2})).Done(), MateType::Revolute,
         0.0, 1.0, 5);
  const motion::Result res = p.Run(clashing);
  CHECK(clashing == 5);
  CHECK(*res.exactChecks == 5);
  REQUIRE(res.samples[0].clashes.size() == 1);
  CHECK_THAT(res.samples[0].clashes[0].volume, WithinAbs(80.0, 1e-6));
}
