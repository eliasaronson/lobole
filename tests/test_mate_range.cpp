// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// A mate's range from where the parts first collide
// (docs/assemblies/README.md#finding-a-mates-range). Each case checks the
// outcome through the real pipeline: the mate set to the value found, the
// assembly solved, and the exact check asked whether the parts touch there
// and clash just past it.

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include "core/AssemblySolve.h"
#include "core/Document.h"
#include "core/MateRange.h"
#include "core/MateRangeSeats.h"
#include "core/Measure.h"
#include "core/Occurrence.h"
#include "core/features/BooleanFeature.h"
#include "core/features/FrameFeature.h"

#include <cmath>
#include <cstdio>
#include <map>
#include <memory>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;

namespace {

constexpr double kPi = 3.14159265358979323846;
double Deg(double rad) { return rad * 180.0 / kPi; }

std::unique_ptr<Document> BoxPart(const glm::dvec3& lo,
                                  const glm::dvec3& size) {
  auto doc = std::make_unique<Document>();
  doc->AddFeature(
      std::make_unique<BoxFeature>("Block", lo, size.x, size.y, size.z));
  doc->Regenerate();
  return doc;
}

Connector Origin(uint64_t occ) {
  Connector c;
  c.occurrenceId = occ;
  c.anchor.origin = true;
  return c;
}

// Parts by slot id, and an assembly placing them.
struct Rig {
  std::map<uint64_t, std::unique_ptr<Document>> parts;
  AssemblyDocument asmDoc;
  uint64_t mate = 0;
  assembly::PartResolver Parts() {
    return [this](uint64_t id, uint64_t) -> const Document* {
      const auto it = parts.find(id);
      return it == parts.end() ? nullptr : it->second.get();
    };
  }
  uint64_t Place(const char* name, uint64_t part, bool fixed,
                 glm::dvec3 at = glm::dvec3(0.0)) {
    Occurrence o;
    o.name = name;
    o.partId = part;
    o.fixed = fixed;
    o.position = at;
    return asmDoc.AddOccurrence(std::move(o));
  }
  uint64_t Join(MateType type, uint64_t a, uint64_t b) {
    Mate m;
    m.type = type;
    m.name = "joint";
    m.a = Origin(a);
    m.b = Origin(b);
    m.flipped = false;
    mate = asmDoc.AddMate(m);
    return mate;
  }
};

// The exact overlap of two occurrences with the mate's `dof` at `value`:
// the mate set on a copy, the copy solved, and the boolean asked.
double OverlapAt(Rig& r, MateDof dof, double value, uint64_t a, uint64_t b) {
  AssemblyDocument d = r.asmDoc;
  Mate* m = d.FindMateById(r.mate);
  m->rotationRange.reset();
  m->offsetRange.reset();
  assembly::SetMateDof(*m, dof, value);
  (void)assembly::Solve(d, r.Parts(), nullptr, {r.mate, dof});
  const Occurrence* oa = d.FindById(a);
  const Occurrence* ob = d.FindById(b);
  const auto sc = Measure::ContactBetween(
      r.parts[oa->partId]->GetBodies(), oa->Rigid(),
      r.parts[ob->partId]->GetBodies(), ob->Rigid(), false);
  REQUIRE(sc.has_value());
  return sc->volume;
}

// The arm of test_motion's rig: a 28 mm bar along +X from 2 mm off the
// axle, 4 by 4, turning on a revolute about Z; a 4 mm stop on the 20 mm
// circle at `stopDeg`.
struct Hinge {
  Rig r;
  uint64_t arm = 0, stop = 0;
};

Hinge MakeHinge(bool withStop, double stopDeg = 90.0) {
  Hinge h;
  h.r.parts[1] = std::make_unique<Document>();
  h.r.parts[2] = BoxPart({2, -2, -2}, {28, 4, 4});
  h.r.parts[3] = BoxPart({-2, -2, -2}, {4, 4, 4});
  const uint64_t carrier = h.r.Place("Carrier", 1, true);
  h.arm = h.r.Place("Arm", 2, false);
  if (withStop) {
    const double a = stopDeg * kPi / 180.0;
    h.stop = h.r.Place("Stop", 3, true,
                       {20.0 * std::cos(a), 20.0 * std::sin(a), 0.0});
  }
  h.r.Join(MateType::Revolute, carrier, h.arm);
  return h;
}

// The hinge's arm on a hub, bored through on the axle, and a pin standing
// in the bore on the carrier: seated by design, the bore's facets cross the
// pin's at every pose, and only the exact check calls it touching. `flat`
// grinds a flat on the pin 0.5 mm deep (a D-pin): no longer a solid of
// revolution, though the bore still seats on the round of it.
struct PinnedHinge {
  Hinge h;
  uint64_t pin = 0;
};

PinnedHinge MakePinnedHinge(bool flat) {
  PinnedHinge p{MakeHinge(true)};
  auto arm = std::make_unique<Document>();
  arm->AddFeature(std::make_unique<BoxFeature>("Hub", glm::dvec3(-6, -6, -2),
                                               12.0, 12.0, 4.0));
  const uint64_t hub = arm->GetFeatures().back()->GetId();
  arm->AddFeature(std::make_unique<BoxFeature>("Bar", glm::dvec3(2, -2, -2),
                                               28.0, 4.0, 4.0));
  const uint64_t bar = arm->GetFeatures().back()->GetId();
  arm->AddFeature(
      std::make_unique<BooleanFeature>("Arm", hub, bar, BooleanOp::Union));
  const uint64_t joined = arm->GetFeatures().back()->GetId();
  arm->AddFeature(std::make_unique<CylinderFeature>(
      "Bore", glm::dvec3(0, 0, -3), glm::dvec3(0, 0, 1), 2.0, 6.0));
  const uint64_t bore = arm->GetFeatures().back()->GetId();
  arm->AddFeature(std::make_unique<BooleanFeature>("Bored", joined, bore,
                                                   BooleanOp::Subtract));
  arm->Regenerate();
  p.h.r.parts[2] = std::move(arm);

  auto pin = std::make_unique<Document>();
  pin->AddFeature(std::make_unique<CylinderFeature>(
      "Pin", glm::dvec3(0, 0, -4), glm::dvec3(0, 0, 1), 2.0, 8.0));
  if (flat) {
    const uint64_t round = pin->GetFeatures().back()->GetId();
    pin->AddFeature(std::make_unique<BoxFeature>(
        "Flat", glm::dvec3(1.5, -3, -5), 2.0, 6.0, 10.0));
    const uint64_t cutter = pin->GetFeatures().back()->GetId();
    pin->AddFeature(std::make_unique<BooleanFeature>("D", round, cutter,
                                                     BooleanOp::Subtract));
  }
  pin->Regenerate();
  p.h.r.parts[4] = std::move(pin);
  p.pin = p.h.r.Place("Pin", 4, true);
  return p;
}

} // namespace

TEST_CASE("A hinge's range ends where its leaf first touches the stop",
          "[assembly][limits][mate_range]") {
  Hinge h = MakeHinge(true);
  const motion::RangeResult res =
      motion::FindRange(h.r.asmDoc, h.r.Parts(), nullptr, {h.r.mate});
  INFO(res.error);
  REQUIRE(res.error.empty());
  std::printf("hinge: up %s, down %s; step %.3f deg, resolution %.5f deg, "
              "%zu solves, %zu screened, %zu mesh, %zu exact, %.3f s\n",
              motion::RangeEndText(res, res.up).c_str(),
              motion::RangeEndText(res, res.down).c_str(), Deg(res.step),
              Deg(res.resolution), res.solves, res.pairsScreened,
              res.meshChecks, res.exactChecks, res.seconds);
  CHECK(res.turns);
  CHECK(res.excluded.empty());
  REQUIRE(res.up.state == motion::RangeEnd::State::Collides);
  REQUIRE(res.down.state == motion::RangeEnd::State::Collides);
  CHECK(((res.up.pair.aName == "Arm" && res.up.pair.bName == "Stop") ||
         (res.up.pair.aName == "Stop" && res.up.pair.bName == "Arm")));

  // Where the stop's near corner (2, 18) meets the arm's face 2 mm off its
  // centre line: 18 cos t - 2 sin t = 2. Turning the other way, the arm
  // comes round to the stop's far side, the mirror of it about Y.
  const double phi = std::atan2(2.0, 18.0);
  const double first = std::acos(2.0 / std::hypot(18.0, 2.0)) - phi;
  CHECK_THAT(res.up.value, WithinAbs(first, 2.0 * res.resolution));
  CHECK_THAT(res.down.value,
             WithinAbs((kPi - first) - 2.0 * kPi, 2.0 * res.resolution));

  // The outcome: at the value found the parts at most touch; a resolution
  // past it they overlap.
  for (const motion::RangeEnd* e : {&res.up, &res.down}) {
    const double sgn = e == &res.up ? 1.0 : -1.0;
    CHECK(OverlapAt(h.r, MateDof::Rotation, e->value, h.arm, h.stop) <= 1e-9);
    CHECK(OverlapAt(h.r, MateDof::Rotation,
                    e->value + 2.0 * sgn * res.resolution, h.arm,
                    h.stop) > 1e-9);
    CHECK(e->value * sgn < e->clashAt * sgn);
  }
  // The step and its resolution are derived from the parts: half the
  // thinnest body (the 4 mm arm and stop) at the arm's far corner.
  CHECK_FALSE(res.stepStated);
  CHECK_THAT(res.thinMm, WithinAbs(4.0, 1e-6));
  CHECK_THAT(res.rateMm, WithinAbs(std::hypot(30.0, 2.0), 0.05));
  CHECK_THAT(res.step, WithinAbs(2.0 / std::hypot(30.0, 2.0), 1e-3));
  // Nothing in the document moved.
  CHECK(h.r.asmDoc.FindMateById(h.r.mate)->rotation.value == 0.0);
}

TEST_CASE("A spring's part does not end a range, in the copies a job "
          "searches",
          "[assembly][limits][mate_range][spring]") {
  // A coil between the arm and the carrier stands where the stop would be
  // met: its part is the spring's to write at every length, so the arm
  // turns through it. The search runs on copies (ui::StartMateRange), so
  // the copy must still know whose output the part is.
  Hinge h = MakeHinge(true);
  h.r.parts[3]->SetSpringOwner({7, 9});
  std::map<uint64_t, std::unique_ptr<Document>> copies;
  for (const auto& [id, doc] : h.r.parts)
    copies[id] = Document::CopyWithGeometry(*doc);
  REQUIRE(copies[3]->SpringOwnerOf().IsSet());
  const assembly::PartResolver parts = [&copies](uint64_t id,
                                                 uint64_t) -> const Document* {
    const auto it = copies.find(id);
    return it == copies.end() ? nullptr : it->second.get();
  };
  const motion::RangeResult res =
      motion::FindRange(h.r.asmDoc, parts, nullptr, {h.r.mate});
  INFO(res.error);
  REQUIRE(res.error.empty());
  CHECK(res.up.state == motion::RangeEnd::State::Free);
  CHECK(res.down.state == motion::RangeEnd::State::Free);
}

TEST_CASE("A slider's range is its travel in the slot",
          "[assembly][limits][mate_range]") {
  Rig r;
  r.parts[1] = std::make_unique<Document>();
  r.parts[2] = BoxPart({-2, -2, -2}, {4, 4, 4});    // the block
  r.parts[3] = BoxPart({-5, -5, 10}, {10, 10, 4});  // the slot's top end
  r.parts[4] = BoxPart({-5, -5, -20}, {10, 10, 4}); // and its bottom
  const uint64_t base = r.Place("Base", 1, true);
  const uint64_t block = r.Place("Block", 2, false);
  const uint64_t top = r.Place("Top", 3, true);
  const uint64_t bottom = r.Place("Bottom", 4, true);
  r.Join(MateType::Slider, base, block);
  const motion::RangeResult res = motion::FindRange(
      r.asmDoc, r.Parts(), nullptr, {r.mate, MateDof::Offset});
  INFO(res.error);
  REQUIRE(res.error.empty());
  std::printf("slider: up %s, down %s\n",
              motion::RangeEndText(res, res.up).c_str(),
              motion::RangeEndText(res, res.down).c_str());
  CHECK_FALSE(res.turns);
  REQUIRE(res.up.state == motion::RangeEnd::State::Collides);
  REQUIRE(res.down.state == motion::RangeEnd::State::Collides);
  // The block's top face (offset + 2) meets the top end at 10; its bottom
  // face (offset - 2) the bottom end at -16.
  CHECK_THAT(res.up.value, WithinAbs(8.0, 2.0 * res.resolution));
  CHECK_THAT(res.down.value, WithinAbs(-14.0, 2.0 * res.resolution));
  CHECK(OverlapAt(r, MateDof::Offset, res.up.value, block, top) <= 1e-9);
  CHECK(OverlapAt(r, MateDof::Offset, res.up.value + 2.0 * res.resolution,
                  block, top) > 1e-9);
  CHECK(OverlapAt(r, MateDof::Offset, res.down.value, block, bottom) <= 1e-9);
  CHECK(OverlapAt(r, MateDof::Offset, res.down.value - 2.0 * res.resolution,
                  block, bottom) > 1e-9);
}

TEST_CASE("An arm with nothing in its way turns freely",
          "[assembly][limits][mate_range]") {
  Hinge h = MakeHinge(false);
  // A second fixed part well clear of the arm's circle.
  h.r.parts[3] = BoxPart({-2, -2, -2}, {4, 4, 4});
  h.r.Place("Far", 3, true, {0.0, 0.0, 50.0});
  const motion::RangeResult res =
      motion::FindRange(h.r.asmDoc, h.r.Parts(), nullptr, {h.r.mate});
  REQUIRE(res.error.empty());
  CHECK(res.up.state == motion::RangeEnd::State::Free);
  CHECK(res.down.state == motion::RangeEnd::State::Free);
  CHECK_THAT(res.up.value, WithinAbs(2.0 * kPi, 1e-9));
  CHECK_THAT(res.down.value, WithinAbs(-2.0 * kPi, 1e-9));
  CHECK_THAT(motion::RangeEndText(res, res.up), ContainsSubstring("free"));
  // Nothing to check exactly: the meshes cleared every pair.
  CHECK(res.exactChecks == 0);
}

TEST_CASE("A pair already clashing where the mate stands is left out",
          "[assembly][limits][mate_range]") {
  Hinge h = MakeHinge(true);
  // A collar sunk into the arm's root where it stands.
  h.r.parts[4] = BoxPart({-2, -2, -2}, {4, 4, 4});
  h.r.Place("Collar", 4, true, {10.0, 0.0, 0.0});
  const motion::RangeResult res =
      motion::FindRange(h.r.asmDoc, h.r.Parts(), nullptr, {h.r.mate});
  REQUIRE(res.error.empty());
  REQUIRE(res.excluded.size() == 1);
  const motion::RangePair& x = res.excluded[0];
  CHECK(((x.aName == "Arm" && x.bName == "Collar") ||
         (x.aName == "Collar" && x.bName == "Arm")));
  CHECK(x.volume > 1.0);
  // ... and the stop is still found where it stands.
  const double phi = std::atan2(2.0, 18.0);
  const double first = std::acos(2.0 / std::hypot(18.0, 2.0)) - phi;
  REQUIRE(res.up.state == motion::RangeEnd::State::Collides);
  CHECK_THAT(res.up.value, WithinAbs(first, 2.0 * res.resolution));
  CHECK(((res.up.pair.aName == "Stop") || (res.up.pair.bName == "Stop")));
}

namespace {

glm::dvec2 Dyad(glm::dvec2 p, double r1, glm::dvec2 q, double r2) {
  const glm::dvec2 d = q - p;
  const double L = glm::length(d);
  const double along = (r1 * r1 - r2 * r2 + L * L) / (2.0 * L);
  const double h = std::sqrt(std::max(0.0, r1 * r1 - along * along));
  const glm::dvec2 u = d / L;
  return p + along * u + h * glm::dvec2(-u.y, u.x);
}

// A four-bar of bars on their own levels (they cannot collide): ground
// O (0, 0) - Q (d, 0), crank O-A, coupler A-B, rocker Q-B, built at crank
// angle `th0`. Returns the crank's revolute.
struct FourBar {
  Rig r;
  uint64_t crank = 0;
};

std::unique_ptr<FourBar> MakeFourBar(double d, double a, double b, double c,
                                     double th0) {
  auto fb = std::make_unique<FourBar>();
  Rig& r = fb->r;
  const glm::dvec2 O(0, 0), Q(d, 0), A(a * std::cos(th0), a * std::sin(th0));
  const glm::dvec2 B = Dyad(A, b, Q, c);
  std::vector<double> angle;
  std::vector<uint64_t> occ;
  const auto link = [&](const char* name, glm::dvec2 p0, glm::dvec2 p1,
                        bool fixed) {
    const double len = glm::length(p1 - p0);
    const double phi = fixed ? 0.0 : std::atan2(p1.y - p0.y, p1.x - p0.x);
    auto doc = std::make_unique<Document>();
    for (int j = 0; j < 2; j++) {
      auto fr = std::make_unique<FrameFeature>("j" + std::to_string(j),
                                               FrameKind::Explicit);
      fr->origin[0] = fixed ? (j == 0 ? p0.x : p1.x) : (j == 0 ? 0.0 : len);
      fr->origin[1] = fixed ? (j == 0 ? p0.y : p1.y) : 0.0;
      doc->AddFeature(std::move(fr));
    }
    const double z = 4.0 * double(occ.size());
    doc->AddFeature(std::make_unique<BoxFeature>(
        "Bar", glm::dvec3(fixed ? p0.x : 0.0, -1.0, z), len, 2.0, 2.0));
    doc->Regenerate();
    const uint64_t slot = r.parts.size() + 1;
    r.parts[slot] = std::move(doc);
    Occurrence o;
    o.name = name;
    o.partId = slot;
    o.fixed = fixed;
    o.position = fixed ? glm::dvec3(0.0) : glm::dvec3(p0, 0.0);
    o.orientation = glm::angleAxis(phi, glm::dvec3(0.0, 0.0, 1.0));
    occ.push_back(r.asmDoc.AddOccurrence(std::move(o)));
    angle.push_back(phi);
  };
  link("ground", O, Q, true);
  link("crank", O, A, false);
  link("coupler", A, B, false);
  link("rocker", Q, B, false);
  const auto join = [&](size_t la, size_t ja, size_t lb, size_t jb) {
    Mate m;
    m.type = MateType::Revolute;
    m.name = "pin " + std::to_string(la) + std::to_string(lb);
    m.rotation = angle[lb] - angle[la];
    m.a.occurrenceId = occ[la];
    m.a.anchor.frameId = r.parts[la + 1]->GetFeature(ja)->GetId();
    m.b.occurrenceId = occ[lb];
    m.b.anchor.frameId = r.parts[lb + 1]->GetFeature(jb)->GetId();
    m.flipped = false;
    return r.asmDoc.AddMate(m);
  };
  fb->crank = join(0, 0, 1, 0);
  join(1, 1, 2, 0);
  join(2, 1, 3, 1);
  join(0, 1, 3, 0);
  r.mate = fb->crank;
  return fb;
}

} // namespace

TEST_CASE("A crank whose loop locks says so, at the angle it locks",
          "[assembly][limits][mate_range]") {
  // Not a Grashof crank: 40 + 100 > 50 + 60. The crank of 60 reaches the
  // coupler and rocker stretched in line (|A - Q| = 90) at
  // cos t = (60^2 + 100^2 - 90^2) / (2 * 60 * 100), and no further.
  auto fb = MakeFourBar(100, 60, 50, 40, kPi / 4.0);
  Rig& r = fb->r;
  REQUIRE(assembly::Solve(r.asmDoc, r.Parts()).loopsClosed);
  const motion::RangeResult res =
      motion::FindRange(r.asmDoc, r.Parts(), nullptr, {fb->crank});
  INFO(res.error);
  REQUIRE(res.error.empty());
  std::printf("four-bar: up %s, down %s\n",
              motion::RangeEndText(res, res.up).c_str(),
              motion::RangeEndText(res, res.down).c_str());
  const double dead = std::acos((3600.0 + 10000.0 - 8100.0) / 12000.0);
  REQUIRE(res.up.state == motion::RangeEnd::State::Locked);
  CHECK_THAT(res.up.value, WithinAbs(dead, 0.01));
  CHECK_THAT(res.up.why, ContainsSubstring("loop"));
  CHECK(res.down.state == motion::RangeEnd::State::Locked);
  CHECK_THAT(res.down.value, WithinAbs(-dead, 0.01));
}

TEST_CASE("A range search refuses what it cannot drive, naming what it can",
          "[assembly][limits][mate_range]") {
  Hinge h = MakeHinge(true);
  CHECK_THAT(motion::WhyNotRange(h.r.asmDoc, 999, std::nullopt, nullptr),
             ContainsSubstring("no mate 999") && ContainsSubstring("joint"));
  CHECK_THAT(
      motion::WhyNotRange(h.r.asmDoc, h.r.mate, MateDof::Offset, nullptr),
      ContainsSubstring("no offset") && ContainsSubstring("slider"));
  Mate* m = h.r.asmDoc.FindMateById(h.r.mate);
  for (const MateType t :
       {MateType::Fastened, MateType::Ball, MateType::Planar}) {
    m->type = t;
    CHECK_THAT(motion::WhyNotRange(h.r.asmDoc, h.r.mate, std::nullopt, nullptr),
               ContainsSubstring("revolute") && ContainsSubstring("slider") &&
                   ContainsSubstring("cylindrical"));
  }
  m->type = MateType::Cylindrical;
  CHECK_THAT(motion::WhyNotRange(h.r.asmDoc, h.r.mate, std::nullopt, nullptr),
             ContainsSubstring("name which"));
  MateDof got = MateDof::Rotation;
  CHECK(
      motion::WhyNotRange(h.r.asmDoc, h.r.mate, MateDof::Offset, nullptr, &got)
          .empty());
  CHECK(got == MateDof::Offset);
  // A refused search runs nothing.
  const motion::RangeResult res = motion::FindRange(
      h.r.asmDoc, h.r.Parts(), nullptr, {999, MateDof::Rotation});
  CHECK_FALSE(res.error.empty());
  CHECK(res.solves == 0);
}

TEST_CASE("A pin turning in its bore is asked exactly once",
          "[assembly][limits][mate_range]") {
  // The pin is a solid of revolution and the arm turns about its axis, so
  // every pose of the pair is the first one turned about the pin: one
  // boolean finds it seated, and that answers every step
  // (docs/assemblies/README.md#a-seat-is-asked-once).
  PinnedHinge p = MakePinnedHinge(false);
  const motion::RangeResult res =
      motion::FindRange(p.h.r.asmDoc, p.h.r.Parts(), nullptr, {p.h.r.mate});
  INFO(res.error);
  REQUIRE(res.error.empty());
  std::printf("pinned hinge: up %s, down %s; %zu solves, %zu mesh, "
              "%zu exact, %zu reused, %.3f s\n",
              motion::RangeEndText(res, res.up).c_str(),
              motion::RangeEndText(res, res.down).c_str(), res.solves,
              res.meshChecks, res.exactChecks, res.exactReused, res.seconds);
  CHECK(res.excluded.empty());
  REQUIRE(res.up.state == motion::RangeEnd::State::Collides);
  REQUIRE(res.down.state == motion::RangeEnd::State::Collides);
  for (const motion::RangeEnd* e : {&res.up, &res.down})
    CHECK(((e->pair.aName == "Arm" && e->pair.bName == "Stop") ||
           (e->pair.aName == "Stop" && e->pair.bName == "Arm")));
  // The same stops as the bare hinge's: the pin changes nothing it meets.
  const double phi = std::atan2(2.0, 18.0);
  const double first = std::acos(2.0 / std::hypot(18.0, 2.0)) - phi;
  CHECK_THAT(res.up.value, WithinAbs(first, 2.0 * res.resolution));
  CHECK_THAT(res.down.value,
             WithinAbs((kPi - first) - 2.0 * kPi, 2.0 * res.resolution));
  for (const motion::RangeEnd* e : {&res.up, &res.down}) {
    const double sgn = e == &res.up ? 1.0 : -1.0;
    CHECK(OverlapAt(p.h.r, MateDof::Rotation, e->value, p.h.arm, p.h.stop) <=
          1e-9);
    CHECK(OverlapAt(p.h.r, MateDof::Rotation,
                    e->value + 2.0 * sgn * res.resolution, p.h.arm,
                    p.h.stop) > 1e-9);
    // ... and the pin is seated, not clashing, where each end stops.
    CHECK(OverlapAt(p.h.r, MateDof::Rotation, e->value, p.h.arm, p.pin) <=
          1e-9);
  }
  // The cost: the meshes put the pin up at every pose, and the booleans
  // asked of it are the bare hinge's plus the one that found it seated.
  Hinge bare = MakeHinge(true);
  const motion::RangeResult plain =
      motion::FindRange(bare.r.asmDoc, bare.r.Parts(), nullptr, {bare.r.mate});
  REQUIRE(plain.error.empty());
  CHECK(res.exactReused >= res.up.steps + res.down.steps);
  CHECK(res.exactChecks <= plain.exactChecks + 2);
}

TEST_CASE("A D-pin in its bore is asked at every pose",
          "[assembly][limits][mate_range]") {
  // The flat makes the pin no solid of revolution, and the arm is none:
  // no turn of either makes one pose another, so the seat is asked
  // exactly wherever the meshes put it up, as before. The search finds
  // the same stops, at the cost of a boolean a step.
  PinnedHinge p = MakePinnedHinge(true);
  const motion::RangeResult res =
      motion::FindRange(p.h.r.asmDoc, p.h.r.Parts(), nullptr, {p.h.r.mate});
  INFO(res.error);
  REQUIRE(res.error.empty());
  REQUIRE(res.up.state == motion::RangeEnd::State::Collides);
  REQUIRE(res.down.state == motion::RangeEnd::State::Collides);
  const double phi = std::atan2(2.0, 18.0);
  const double first = std::acos(2.0 / std::hypot(18.0, 2.0)) - phi;
  CHECK_THAT(res.up.value, WithinAbs(first, 2.0 * res.resolution));
  // Reused only where the pose is one it stood at before: the step back to
  // the last pose found clear, once each way.
  CHECK(res.exactReused <= 2);
  CHECK(res.exactChecks >= res.up.steps + res.down.steps);
}

namespace {

// `a` op `b`, the result's one body.
std::unique_ptr<Document> Combined(std::unique_ptr<Feature> a,
                                   std::unique_ptr<Feature> b, BooleanOp op) {
  auto doc = std::make_unique<Document>();
  doc->AddFeature(std::move(a));
  const uint64_t first = doc->GetFeatures().back()->GetId();
  doc->AddFeature(std::move(b));
  const uint64_t second = doc->GetFeatures().back()->GetId();
  doc->AddFeature(std::make_unique<BooleanFeature>("Op", first, second, op));
  doc->Regenerate();
  return doc;
}

glm::dmat4 Turn(double deg, const glm::dvec3& axis) {
  return glm::mat4_cast(
      glm::angleAxis(deg * kPi / 180.0, glm::normalize(axis)));
}

} // namespace

TEST_CASE("A seat's geometry: solids of revolution, balls and sockets",
          "[assembly][limits][mate_range]") {
  using namespace motion::seats;
  // A pin is a solid of revolution about its axis; a box is none, and a
  // pin with a flat ground on it is none.
  CylinderFeature pinF("Pin", {1, 2, -4}, {0, 0, 1}, 2.0, 8.0);
  Document pin;
  pin.AddFeature(std::make_unique<CylinderFeature>(pinF));
  pin.Regenerate();
  const Revolution r = RevolutionOf(pin.GetBodies().front());
  REQUIRE(r.ok);
  CHECK(glm::length(glm::cross(r.u, glm::dvec3(0, 0, 1))) < 1e-12);
  CHECK(glm::length(glm::cross(r.o - glm::dvec3(1, 2, 0), r.u)) < 1e-9);
  CHECK_FALSE(
      RevolutionOf(BoxPart({0, 0, 0}, {4, 4, 4})->GetBodies().front()).ok);
  const auto dpin =
      Combined(std::make_unique<CylinderFeature>(pinF),
               std::make_unique<BoxFeature>("Flat", glm::dvec3(2.5, -2, -5),
                                            2.0, 8.0, 10.0),
               BooleanOp::Subtract);
  CHECK_FALSE(RevolutionOf(dpin->GetBodies().front()).ok);

  // Turned about its own axis, the pin is the same question; tilted, or
  // slid along it, it is not. Against a box (no symmetry) only the pin's
  // turn is free.
  const Revolution none;
  const glm::dmat4 at = glm::translate(glm::dmat4(1.0), {5, 0, 0});
  const glm::dmat4 spun = at * glm::translate(glm::dmat4(1.0), {1, 2, 0}) *
                          Turn(33.0, {0, 0, 1}) *
                          glm::translate(glm::dmat4(1.0), {-1, -2, 0});
  CHECK(SameUpToTurns(at, spun, none, r));
  CHECK_FALSE(SameUpToTurns(at, at * Turn(1e-3, {1, 0, 0}), none, r));
  CHECK_FALSE(SameUpToTurns(
      at, at * glm::translate(glm::dmat4(1.0), {0, 0, 1e-6}), none, r));
  CHECK_FALSE(SameUpToTurns(at, spun, none, none));
  // The box turned about the pin's axis (the pin as A): the same.
  const glm::dmat4 boxAt = glm::translate(glm::dmat4(1.0), {9, 1, 3});
  const glm::dmat4 about = glm::translate(glm::dmat4(1.0), {1, 2, 0}) *
                           Turn(-71.0, {0, 0, 1}) *
                           glm::translate(glm::dmat4(1.0), {-1, -2, 0});
  CHECK(SameUpToTurns(boxAt, about * boxAt, r, none));
  CHECK_FALSE(SameUpToTurns(boxAt, Turn(-71.0, {0, 0, 1}) * boxAt, r, none));

  // A spherical bearing: the inner ring (a ball 6 in radius cut to a 6 mm
  // band, bored 3) lies within its ball; the outer ring (a disc bored by
  // the same ball) keeps out of it.
  const auto band =
      Combined(std::make_unique<SphereFeature>("Ball", glm::dvec3(0.0), 6.0),
               std::make_unique<BoxFeature>("Band", glm::dvec3(-7, -7, -3),
                                            14.0, 14.0, 6.0),
               BooleanOp::Intersect);
  auto inner = std::make_unique<Document>();
  inner->AddFeature(
      std::make_unique<SphereFeature>("Ball", glm::dvec3(0.0), 6.0));
  const uint64_t ball = inner->GetFeatures().back()->GetId();
  inner->AddFeature(std::make_unique<BoxFeature>("Band", glm::dvec3(-7, -7, -3),
                                                 14.0, 14.0, 6.0));
  const uint64_t slab = inner->GetFeatures().back()->GetId();
  inner->AddFeature(std::make_unique<BooleanFeature>("Ring", ball, slab,
                                                     BooleanOp::Intersect));
  const uint64_t ring = inner->GetFeatures().back()->GetId();
  inner->AddFeature(std::make_unique<CylinderFeature>(
      "Bore", glm::dvec3(0, 0, -4), glm::dvec3(0, 0, 1), 3.0, 8.0));
  const uint64_t bore = inner->GetFeatures().back()->GetId();
  inner->AddFeature(std::make_unique<BooleanFeature>("Bored", ring, bore,
                                                     BooleanOp::Subtract));
  REQUIRE(inner->Regenerate());
  const Ball b = BallOf(inner->GetBodies().front());
  REQUIRE(b.ok);
  CHECK(glm::length(b.c) < 1e-9);
  CHECK_THAT(b.r, WithinAbs(6.0, 1e-9));
  CHECK(BallOf(band->GetBodies().front()).ok);
  // No spherical face, no ball.
  CHECK_FALSE(BallOf(BoxPart({0, 0, 0}, {4, 4, 4})->GetBodies().front()).ok);

  const auto outer = Combined(
      std::make_unique<CylinderFeature>("Disc", glm::dvec3(0, 0, -2),
                                        glm::dvec3(0, 0, 1), 10.0, 4.0),
      std::make_unique<SphereFeature>("Ball", glm::dvec3(0.0), 6.0),
      BooleanOp::Subtract);
  const Body& race = outer->GetBodies().front();
  CHECK(SocketClear(race, b.c, b.r));
  // A ball a tenth too big, or a centre half a millimetre off, is no seat.
  CHECK_FALSE(SocketClear(race, b.c, b.r + 0.1));
  CHECK_FALSE(SocketClear(race, b.c + glm::dvec3(0, 0, 0.5), b.r));
  // ... nor is a centre inside the material, however far from a face.
  const auto block = BoxPart({-20, -20, -20}, {40, 40, 40});
  CHECK_FALSE(SocketClear(block->GetBodies().front(), glm::dvec3(0.0), 6.0));

  // What the exact check says of it, turned and tilted about the centre,
  // and with its centre off the socket's by as much as a seat may be: the
  // ring is seated, never clashing.
  for (const glm::dvec3& axis :
       {glm::dvec3(1, 0, 0), glm::dvec3(0.3, 1, 0.2), glm::dvec3(0, 0, 1)})
    for (const double off : {0.0, kCentreTolerance}) {
      const glm::dmat4 pose =
          glm::translate(glm::dmat4(1.0), off * glm::normalize(glm::dvec3(
                                                    axis.z, axis.x, 1.0))) *
          Turn(25.0, axis);
      const auto c = Measure::ContactBetween(
          inner->GetBodies(), pose, outer->GetBodies(), glm::dmat4(1.0), false);
      REQUIRE(c.has_value());
      CHECK_FALSE(c->Clashes());
    }
}
