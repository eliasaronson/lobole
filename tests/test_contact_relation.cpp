// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// The contact relation (docs/assemblies/relations.md#contact): a follower
// that stands where it first touches its cam, solved from the two bodies'
// shapes. Checked against the closed forms of an eccentric circle — under a
// flat face, under a roller, and under a rocker's roller — at random angles
// BETWEEN the table's nodes; the pressure angle against the textbook's; a
// variable edit followed with one table rebuilt; and each refusal.

#include "TestPaths.h"
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "core/Angles.h"
#include "core/AssemblySolve.h"
#include "core/ContactFollower.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/MateReactions.h"
#include "core/Occurrence.h"
#include "core/features/CurveFeature.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/PipeFeature.h"
#include "core/io/Serialization.h"

#include <glm/gtc/quaternion.hpp>

#include <cmath>
#include <filesystem>
#include <iomanip>
#include <map>
#include <random>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
namespace fs = std::filesystem;
using nlohmann::json;

namespace {

constexpr double kR = 15.0, kE = 4.0; // the eccentric: radius, offset

Connector Origin(uint64_t occ) {
  Connector c;
  c.occurrenceId = occ;
  c.anchor.origin = true;
  return c;
}

Mate MateOf(MateType type, uint64_t a, uint64_t b) {
  Mate m;
  m.type = type;
  m.a = Origin(a);
  m.b = Origin(b);
  m.flipped = false;
  return m;
}

// A cam turning about world Z with a follower carried by a slider along
// world X (the guide's Z) or by a revolute about a pivot.
struct Rig {
  std::map<uint64_t, std::unique_ptr<Document>> parts;
  AssemblyDocument asmDoc;
  uint64_t frame = 0, guide = 0, cam = 0, follower = 0;
  uint64_t axle = 0, slide = 0, rel = 0;
  Document* camPart = nullptr;
  assembly::PartResolver Resolver() {
    return [this](uint64_t id, uint64_t) -> const Document* {
      auto it = parts.find(id);
      return it == parts.end() ? nullptr : it->second.get();
    };
  }
};

enum class Kind { Flat, Roller, Rocker };
constexpr double kRoller = 4.0;
const glm::dvec2 kPivot{25.0, 30.0};
constexpr double kArm = 30.0;

Rig MakeRig(Kind kind, int toward = -1) {
  Rig t;
  t.parts[1] = std::make_unique<Document>(); // the frame: nothing to touch
  auto cam = std::make_unique<Document>();
  cam->AddFeature(std::make_unique<CylinderFeature>(
      "Eccentric", glm::dvec3(kE, 0.0, 0.0), glm::dvec3(0, 0, 1), kR, 6.0));
  t.camPart = cam.get();
  t.parts[2] = std::move(cam);
  auto fol = std::make_unique<Document>();
  if (kind == Kind::Flat) {
    // In the guide's frame: local Z is the slide (world +X), local X is
    // world -Z. The flat face is local z = 0.
    fol->AddFeature(std::make_unique<BoxFeature>(
        "Foot", glm::dvec3(-15.0, -15.0, 0.0), 30.0, 30.0, 10.0));
  } else if (kind == Kind::Roller) {
    fol->AddFeature(std::make_unique<CylinderFeature>(
        "Roller", glm::dvec3(1.0, 0.0, kRoller), glm::dvec3(-1, 0, 0), kRoller,
        8.0));
  } else {
    fol->AddFeature(
        std::make_unique<CylinderFeature>("Roller", glm::dvec3(kArm, 0.0, -1.0),
                                          glm::dvec3(0, 0, 1), kRoller, 8.0));
  }
  t.parts[3] = std::move(fol);

  Occurrence f;
  f.name = "Frame";
  f.partId = 1;
  f.fixed = true;
  t.frame = t.asmDoc.AddOccurrence(std::move(f));
  Occurrence g;
  g.name = "Guide";
  g.partId = 1;
  g.fixed = true;
  if (kind == Kind::Rocker) {
    g.position = glm::dvec3(kPivot, 0.0);
  } else {
    // Z -> world X: a quarter turn about Y.
    g.orientation = glm::angleAxis(M_PI / 2, glm::dvec3(0, 1, 0));
  }
  t.guide = t.asmDoc.AddOccurrence(std::move(g));
  Occurrence c;
  c.name = "Cam";
  c.partId = 2;
  t.cam = t.asmDoc.AddOccurrence(std::move(c));
  Occurrence fo;
  fo.name = "Follower";
  fo.partId = 3;
  t.follower = t.asmDoc.AddOccurrence(std::move(fo));
  t.axle = t.asmDoc.AddMate(MateOf(MateType::Revolute, t.frame, t.cam));
  t.slide = t.asmDoc.AddMate(
      MateOf(kind == Kind::Rocker ? MateType::Revolute : MateType::Slider,
             t.guide, t.follower));
  Relation r;
  r.kind = RelationKind::Contact;
  r.mateA = t.axle;
  r.mateB = t.slide;
  r.dofA = MateDof::Rotation;
  r.dofB = kind == Kind::Rocker ? MateDof::Rotation : MateDof::Offset;
  r.toward = toward;
  t.rel = t.asmDoc.AddRelation(r);
  return t;
}

// A roller on its own pin: the slide carries a pin (a Frame where the
// Roller rig's roller centre is, Z along the cam's axis) and a separate
// roller turns on it (docs/assemblies/relations.md#a-roller-on-its-own-pin).
struct PinRig {
  Rig rig;
  uint64_t roller = 0, pin = 0;
};
PinRig MakePinRig() {
  PinRig p;
  Rig& t = p.rig;
  t.parts[1] = std::make_unique<Document>();
  auto cam = std::make_unique<Document>();
  cam->AddFeature(std::make_unique<CylinderFeature>(
      "Eccentric", glm::dvec3(kE, 0.0, 0.0), glm::dvec3(0, 0, 1), kR, 6.0));
  t.camPart = cam.get();
  t.parts[2] = std::move(cam);
  // The carrier: no body, a pin frame. In the guide's frame local Z is the
  // slide (world +X) and local -X is world +Z.
  auto carrier = std::make_unique<Document>();
  auto pinFrame = std::make_unique<FrameFeature>("Pin");
  pinFrame->origin[2] = kRoller;
  pinFrame->zAxis = glm::dvec3(-1, 0, 0);
  pinFrame->xAxis = glm::dvec3(0, 0, 1);
  carrier->AddFeature(std::move(pinFrame));
  const uint64_t pinFrameId = carrier->GetFeature(0)->GetId();
  t.parts[3] = std::move(carrier);
  auto roller = std::make_unique<Document>();
  roller->AddFeature(std::make_unique<CylinderFeature>(
      "Roller", glm::dvec3(0.0, 0.0, -1.0), glm::dvec3(0, 0, 1), kRoller, 8.0));
  t.parts[4] = std::move(roller);

  Occurrence f;
  f.name = "Frame";
  f.partId = 1;
  f.fixed = true;
  t.frame = t.asmDoc.AddOccurrence(std::move(f));
  Occurrence g;
  g.name = "Guide";
  g.partId = 1;
  g.fixed = true;
  g.orientation = glm::angleAxis(M_PI / 2, glm::dvec3(0, 1, 0));
  t.guide = t.asmDoc.AddOccurrence(std::move(g));
  Occurrence c;
  c.name = "Cam";
  c.partId = 2;
  t.cam = t.asmDoc.AddOccurrence(std::move(c));
  Occurrence fo;
  fo.name = "Carrier";
  fo.partId = 3;
  t.follower = t.asmDoc.AddOccurrence(std::move(fo));
  Occurrence ro;
  ro.name = "Roller";
  ro.partId = 4;
  p.roller = t.asmDoc.AddOccurrence(std::move(ro));
  t.axle = t.asmDoc.AddMate(MateOf(MateType::Revolute, t.frame, t.cam));
  t.slide = t.asmDoc.AddMate(MateOf(MateType::Slider, t.guide, t.follower));
  Mate pin = MateOf(MateType::Revolute, t.follower, p.roller);
  pin.a.anchor.origin = false;
  pin.a.anchor.frameId = pinFrameId;
  p.pin = t.asmDoc.AddMate(pin);
  Relation r;
  r.kind = RelationKind::Contact;
  r.mateA = t.axle;
  r.mateB = t.slide;
  r.dofA = MateDof::Rotation;
  r.dofB = MateDof::Offset;
  r.toward = -1;
  r.rollerMate = p.pin;
  t.rel = t.asmDoc.AddRelation(r);
  return p;
}

// The follower's DOF at cam angle `th` in closed form.
double Exact(Kind kind, double th, int toward = -1) {
  const glm::dvec2 E{kE * std::cos(th), kE * std::sin(th)};
  if (kind == Kind::Flat)
    return E.x + kR;
  const double Rp = kR + kRoller;
  if (kind == Kind::Roller)
    return E.x + std::sqrt(Rp * Rp - E.y * E.y) - kRoller;
  // The rocker: the roller's centre, kArm from the pivot, is Rp from E.
  const glm::dvec2 D = E - kPivot;
  const double d = glm::length(D), beta = std::atan2(D.y, D.x);
  const double c = (kArm * kArm + d * d - Rp * Rp) / (2 * kArm * d);
  const double start = -toward * M_PI; // reference 0, half a turn behind
  double best = 0, bestD = 1e9;
  for (double sgn : {1.0, -1.0}) {
    const double phi = beta + sgn * std::acos(c);
    double dd = std::fmod(toward * (phi - start), 2 * M_PI);
    if (dd < 0)
      dd += 2 * M_PI;
    if (dd < bestD) {
      bestD = dd;
      best = start + toward * dd;
    }
  }
  return best;
}

double Dof(const Rig& t, Kind kind) {
  const Mate* m = t.asmDoc.FindMateById(t.slide);
  return kind == Kind::Rocker ? m->rotation : m->offset;
}

} // namespace

TEST_CASE("contact: the follower matches the eccentric's closed form "
          "between the table's nodes",
          "[assembly][relations][contact]") {
  for (Kind kind : {Kind::Flat, Kind::Roller, Kind::Rocker}) {
    CAPTURE(int(kind));
    Rig t = MakeRig(kind);
    const auto parts = t.Resolver();
    assembly::Solve(t.asmDoc, parts);
    const Relation* r = t.asmDoc.FindRelationById(t.rel);
    REQUIRE(r->error.empty());
    REQUIRE(r->contactModel);
    const auto& m = *r->contactModel;
    const double tol = m.table.tolerance;
    INFO("nodes " << m.table.nodes.size() << " bound " << m.table.bound
                  << " tol " << tol);
    CHECK(m.table.drops.empty());
    CHECK(m.table.bound <= tol);
    std::mt19937 rng(1234 + int(kind));
    std::uniform_real_distribution<double> U(0.0, 2 * M_PI);
    double worst = 0;
    for (int k = 0; k < 1000; k++) {
      const double th = U(rng);
      assembly::SetMateDof(*t.asmDoc.FindMateById(t.axle), MateDof::Rotation,
                           th);
      assembly::PropagateRelations(t.asmDoc, t.axle, parts);
      worst = std::max(worst, std::abs(Dof(t, kind) - Exact(kind, th)));
    }
    INFO("worst " << worst);
    CHECK(worst <= tol);
  }
}

TEST_CASE("contact: the pressure angle is the textbook's",
          "[assembly][relations][contact]") {
  // A radial roller: tan(phi) = s' / (s + Rp), s + Rp the roller centre's
  // distance from the axis along its line, s' = dq/dtheta.
  Rig t = MakeRig(Kind::Roller);
  const auto parts = t.Resolver();
  assembly::Solve(t.asmDoc, parts);
  const auto& m = *t.asmDoc.FindRelationById(t.rel)->contactModel;
  std::mt19937 rng(9);
  std::uniform_real_distribution<double> U(0.0, 2 * M_PI);
  for (int k = 0; k < 200; k++) {
    const double th = U(rng);
    const contact::Touch touch =
        contact::FirstTouch(m.camOutline, m.camSense * th, m.followerOutline,
                            m.path, m.toward, 0.0, m.tolerance);
    REQUIRE(touch.found);
    double slope = 0;
    const double q = contact::TableValue(m.table, th, &slope);
    const double phi =
        std::acos(std::abs(glm::dot(touch.normal, touch.motion)));
    // The closed form: the normal runs through the roller's centre and the
    // eccentric's, so tan(phi) = e sin(t) / S, S = sqrt(Rp^2 - e^2 sin^2 t);
    // and the table's slope is the derivative of that centre's distance.
    const double Rp = kR + kRoller, es = kE * std::sin(th);
    const double S = std::sqrt(Rp * Rp - es * es);
    const double xc = kE * std::cos(th) + S;
    CHECK_THAT(phi, WithinAbs(std::atan(std::abs(es) / S), 1e-5));
    // The table's slope is its cubic's: within a few tenths of a percent
    // (the follower check differentiates exact solves instead).
    CHECK_THAT(slope, WithinAbs(-es * xc / S, 5e-3 * (1 + std::abs(slope))));
    // The roller is convex and so is the eccentric.
    CHECK_THAT(touch.camRadius, WithinAbs(kR, 1e-6));
    CHECK_THAT(touch.followerRadius, WithinAbs(kRoller, 1e-6));
  }
}

TEST_CASE("contact: an edit to the cam moves the follower, one table rebuilt",
          "[assembly][relations][contact]") {
  Rig t = MakeRig(Kind::Flat);
  const auto parts = t.Resolver();
  assembly::SetMateDof(*t.asmDoc.FindMateById(t.axle), MateDof::Rotation, 1.0);
  assembly::Solve(t.asmDoc, parts);
  const double before = Dof(t, Kind::Flat);
  const auto builds = contact::Stats().builds;
  // Solving again builds nothing.
  assembly::Solve(t.asmDoc, parts);
  CHECK(contact::Stats().builds == builds);
  auto* cyl = dynamic_cast<CylinderFeature*>(t.camPart->GetFeature(0));
  cyl->radius = kR + 2.0;
  t.camPart->Regenerate();
  assembly::Solve(t.asmDoc, parts);
  CHECK(contact::Stats().builds == builds + 1);
  const auto& mm = *t.asmDoc.FindRelationById(t.rel)->contactModel;
  INFO(std::setprecision(10)
       << "before " << before << " exact " << Exact(Kind::Flat, 1.0)
       << " after " << Dof(t, Kind::Flat) << " nodes " << mm.table.nodes.size()
       << " bound " << mm.table.bound << " tol " << mm.tolerance << " camPts "
       << mm.camOutline.pts.size());
  CHECK_THAT(Dof(t, Kind::Flat) - before, WithinAbs(2.0, 2 * mm.tolerance));
}

TEST_CASE("contact: a follower a loop's solve leaves a micrometre off "
          "hits the cache",
          "[assembly][relations][contact]") {
  // A follower closed into a mate loop is placed by the loop's solve, which
  // leaves it some 1e-5 mm from where the last solve did, and the frames
  // the key is made of carry rounding: an exact key built the table again
  // at samples of a study, half a minute a time.
  Rig t = MakeRig(Kind::Roller);
  const auto parts = t.Resolver();
  assembly::Solve(t.asmDoc, parts);
  const Relation& r = *t.asmDoc.FindRelationById(t.rel);
  std::string why;
  REQUIRE(contact::ModelFor(t.asmDoc, r, parts, &why));
  const auto builds = contact::Stats().builds;
  // The guide where the solve leaves it: a micrometre and the sign of a
  // zero's rounding off where it was (the exact key printed both).
  Occurrence* guide = t.asmDoc.FindById(t.guide);
  const glm::dvec3 at = guide->position;
  guide->position = at + glm::dvec3(1e-5, -1e-17, 1e-5);
  REQUIRE(contact::ModelFor(t.asmDoc, r, parts, &why));
  CHECK(contact::Stats().builds == builds);
  // A guide moved by a tenth of a millimetre is another contact.
  guide->position = at + glm::dvec3(0.1, 0.0, 0.1);
  REQUIRE(contact::ModelFor(t.asmDoc, r, parts, &why));
  CHECK(contact::Stats().builds == builds + 1);
}

TEST_CASE("contact: refusals say what a contact relation takes",
          "[assembly][relations][contact]") {
  SECTION("a follower sliding aslant the cam's axis") {
    // Neither square to it (a disc or face cam) nor along it (a barrel).
    Rig t = MakeRig(Kind::Flat);
    t.asmDoc.FindById(t.guide)->orientation =
        glm::angleAxis(M_PI / 4, glm::dvec3(0, 1, 0));
    assembly::Solve(t.asmDoc, t.Resolver());
    CHECK_THAT(t.asmDoc.FindRelationById(t.rel)->error,
               ContainsSubstring("along it (a barrel cam)"));
  }
  SECTION("a horizontal slide cannot take its sense from gravity") {
    Rig t = MakeRig(Kind::Flat);
    std::string why;
    CHECK(contact::TowardFromGravity(t.asmDoc,
                                     *t.asmDoc.FindRelationById(t.rel),
                                     t.Resolver(), &why) == 0);
    CHECK_THAT(why, ContainsSubstring("`toward`"));
  }
  SECTION("a vertical slide takes it: the follower falls onto the cam") {
    Rig t = MakeRig(Kind::Flat);
    // The cam's axis along world X, the slide straight up.
    t.asmDoc.FindById(t.frame)->orientation =
        glm::angleAxis(M_PI / 2, glm::dvec3(0, 1, 0));
    t.asmDoc.FindById(t.guide)->orientation = glm::dquat(1, 0, 0, 0);
    std::string why;
    CHECK(contact::TowardFromGravity(t.asmDoc,
                                     *t.asmDoc.FindRelationById(t.rel),
                                     t.Resolver(), &why) == -1);
    INFO(why);
  }
  SECTION("a follower that never touches") {
    Rig t = MakeRig(Kind::Flat);
    t.asmDoc.FindById(t.guide)->position = glm::dvec3(0, 60, 0);
    assembly::Solve(t.asmDoc, t.Resolver());
    CHECK_THAT(t.asmDoc.FindRelationById(t.rel)->error,
               ContainsSubstring("never touches"));
  }
  SECTION("bases that move relative to each other") {
    Rig t = MakeRig(Kind::Flat);
    t.asmDoc.FindById(t.guide)->fixed = false;
    t.asmDoc.AddMate(MateOf(MateType::Revolute, t.frame, t.guide));
    assembly::Solve(t.asmDoc, t.Resolver());
    CHECK_THAT(t.asmDoc.FindRelationById(t.rel)->error,
               ContainsSubstring("must not move relative to each other"));
  }
  SECTION("a follower beside the cam, not across it") {
    Rig t = MakeRig(Kind::Flat);
    t.asmDoc.FindById(t.frame)->position = glm::dvec3(0, 0, 40);
    assembly::Solve(t.asmDoc, t.Resolver());
    CHECK_THAT(t.asmDoc.FindRelationById(t.rel)->error,
               ContainsSubstring("does not overlap the cam along its axis"));
  }
}

TEST_CASE("contact: the relation round-trips and loads from its golden",
          "[assembly][relations][contact][golden]") {
  Rig t = MakeRig(Kind::Roller);
  const json j = DocumentIO::RelationToJson(*t.asmDoc.FindRelationById(t.rel));
  CHECK(j.at("kind") == "contact");
  CHECK(j.at("toward") == "negative");
  CHECK_FALSE(j.contains("cam"));
  const Relation back = DocumentIO::RelationFromJson(j);
  CHECK(back.kind == RelationKind::Contact);
  CHECK(back.toward == -1);
  json bad = j;
  bad["toward"] = "down";
  CHECK_THROWS_WITH(DocumentIO::RelationFromJson(bad),
                    ContainsSubstring("positive or negative"));
  json noToward = j;
  noToward.erase("toward");
  CHECK_THROWS_WITH(DocumentIO::RelationFromJson(noToward),
                    ContainsSubstring("needs `toward`"));

  if (const char* out = std::getenv("LOBOLE_WRITE_GOLDEN"))
    REQUIRE(DocumentIO::SaveAssembly(t.asmDoc, out).has_value());
  const fs::path golden = fs::path(TestSourceDir()) /
                          "tests/golden/assembly/v197-contact-follower.json";
  auto g = DocumentIO::LoadAssembly(golden.string());
  REQUIRE(g.has_value());
  REQUIRE((*g)->RelationCount() == 1);
  const Relation& gr = (*g)->GetRelations()[0];
  CHECK(gr.kind == RelationKind::Contact);
  // ...and it drives: at a quarter turn the roller stands where the closed
  // form puts it, solved from the parts' shapes.
  assembly::SetMateDof(*(*g)->FindMateById(t.axle), MateDof::Rotation,
                       M_PI / 2);
  assembly::Solve(**g, t.Resolver());
  CHECK(gr.error.empty());
  CHECK_THAT((*g)->FindMateById(t.slide)->offset,
             WithinAbs(Exact(Kind::Roller, M_PI / 2), 1e-4));
}

TEST_CASE("contact: a roller on its own pin rolls on the cam without slip",
          "[assembly][relations][contact]") {
  // The eccentric under a roller on a pin. The roller's centre C stands
  // where the Roller rig's does; the normal runs from the eccentric's
  // centre E through C, at beta in the world. On the eccentric (radius kR)
  // the contact travels kR * d(beta - alpha) in the cam's own frame, alpha
  // the cam's turn, so rolling without slip turns the roller by that arc
  // over its radius plus the normal's turn: theta = beta + (beta - alpha) *
  // kR / kRoller. Checked on the roller as the solve placed it, across
  // three turns of the cam and backwards.
  PinRig p = MakePinRig();
  Rig& t = p.rig;
  const auto parts = t.Resolver();
  assembly::Solve(t.asmDoc, parts);
  const Relation* r = t.asmDoc.FindRelationById(t.rel);
  REQUIRE(r->error.empty());
  REQUIRE(r->contactModel);
  REQUIRE(r->contactModel->roll);
  const contact::Roll& roll = *r->contactModel->roll;
  CHECK_THAT(roll.radius, WithinAbs(kRoller, 2 * r->contactModel->tolerance));
  // One turn of the cam rolls its whole perimeter over the roller, and the
  // normal comes back: -2 pi kR / kRoller (the roller counter-turns).
  CHECK_THAT(roll.sense * roll.perTurn,
             WithinAbs(-2 * M_PI * kR / kRoller, 1e-5));
  const auto angleOf = [](const glm::dmat4& m) {
    return std::atan2(m[0][1], m[0][0]);
  };
  const auto unwrap = [](double prev, double now) {
    return prev + std::remainder(now - prev, 2 * M_PI);
  };
  double alpha = 0, beta = 0, theta = 0, alpha0 = 0, beta0 = 0, theta0 = 0;
  double worst = 0, worstFollower = 0;
  const int steps = 3 * 97 + 41; // three turns and more, off the grid
  for (int k = 0; k <= steps; k++) {
    // Forward three turns, then back past the start.
    const double a = k <= 3 * 97 ? 2 * M_PI * k / 97.0
                                 : 6 * M_PI - 2 * M_PI * (k - 3 * 97) / 37.0;
    assembly::SetMateDof(*t.asmDoc.FindMateById(t.axle), MateDof::Rotation, a);
    assembly::PropagateRelations(t.asmDoc, t.axle, parts);
    assembly::Solve(t.asmDoc, parts);
    REQUIRE(t.asmDoc.FindRelationById(t.rel)->error.empty());
    const glm::dmat4 camW = t.asmDoc.FindById(t.cam)->Rigid();
    const glm::dmat4 rolW = t.asmDoc.FindById(p.roller)->Rigid();
    const glm::dvec2 E{(camW * glm::dvec4(kE, 0, 0, 1)).x,
                       (camW * glm::dvec4(kE, 0, 0, 1)).y};
    const glm::dvec2 C{rolW[3][0], rolW[3][1]};
    // The roller turns about world Z on its pin.
    REQUIRE(std::abs(rolW[2][2]) > 1 - 1e-9);
    const double al = angleOf(camW), be = std::atan2(C.y - E.y, C.x - E.x),
                 th = angleOf(rolW);
    if (k == 0) {
      alpha = alpha0 = al;
      beta = beta0 = be;
      theta = theta0 = th;
    } else {
      alpha = unwrap(alpha, al);
      beta = unwrap(beta, be);
      theta = unwrap(theta, th);
    }
    const double want =
        (beta - beta0) + ((beta - alpha) - (beta0 - alpha0)) * kR / kRoller;
    worst = std::max(worst, std::abs((theta - theta0) - want));
    worstFollower = std::max(worstFollower,
                             std::abs(t.asmDoc.FindMateById(t.slide)->offset -
                                      Exact(Kind::Roller, a)));
  }
  // The rim moves by less than the contact tolerance: tolerance / radius.
  const double tol = r->contactModel->tolerance;
  INFO("worst roller angle error " << worst << " rad, follower "
                                   << worstFollower << " mm, tol " << tol);
  CHECK(worst * kRoller <= tol);
  CHECK(worstFollower <= tol);
}

TEST_CASE("contact: a roller is refused where it cannot roll",
          "[assembly][relations][contact]") {
  SECTION("the follower named is the roller: name its pin") {
    PinRig p = MakePinRig();
    Relation& r = *p.rig.asmDoc.FindRelationById(p.rig.rel);
    r.rollerMate = 0;
    r.followerOccurrence = p.roller;
    assembly::Solve(p.rig.asmDoc, p.rig.Resolver());
    CHECK_THAT(r.error, ContainsSubstring("roller: " + std::to_string(p.pin)));
  }
  SECTION("a pin off the cam's axis") {
    PinRig p = MakePinRig();
    auto* frame = dynamic_cast<FrameFeature*>(p.rig.parts[3]->GetFeature(0));
    frame->zAxis = glm::dvec3(0, 1, 0);
    p.rig.parts[3]->Regenerate();
    assembly::Solve(p.rig.asmDoc, p.rig.Resolver());
    CHECK_THAT(p.rig.asmDoc.FindRelationById(p.rig.rel)->error,
               ContainsSubstring("off the cam's axis"));
  }
  SECTION("a roller that is not round about its pin") {
    PinRig p = MakePinRig();
    auto* cyl = dynamic_cast<CylinderFeature*>(p.rig.parts[4]->GetFeature(0));
    cyl->center = glm::dvec3(0.5, 0.0, -1.0);
    p.rig.parts[4]->Regenerate();
    assembly::Solve(p.rig.asmDoc, p.rig.Resolver());
    CHECK_THAT(p.rig.asmDoc.FindRelationById(p.rig.rel)->error,
               ContainsSubstring("not round about its pin"));
  }
  SECTION("a pin not on the follower") {
    PinRig p = MakePinRig();
    Relation& r = *p.rig.asmDoc.FindRelationById(p.rig.rel);
    r.rollerMate = p.rig.axle;
    assembly::Solve(p.rig.asmDoc, p.rig.Resolver());
    CHECK_THAT(r.error, ContainsSubstring("not mate a or b"));
  }
}

TEST_CASE("contact: a roller's pin round-trips and loads from its golden",
          "[assembly][relations][contact][golden]") {
  PinRig p = MakePinRig();
  Relation& r = *p.rig.asmDoc.FindRelationById(p.rig.rel);
  r.rollerPhase = 0.25;
  const json j = DocumentIO::RelationToJson(r);
  CHECK(j.at("roller") == p.pin);
  CHECK(j.at("roller_phase") == 0.25);
  const Relation back = DocumentIO::RelationFromJson(j);
  CHECK(back.rollerMate == p.pin);
  CHECK(back.rollerPhase == 0.25);
  json stray = j;
  stray.erase("roller");
  CHECK_THROWS_WITH(DocumentIO::RelationFromJson(stray),
                    ContainsSubstring("belongs with its `roller`"));

  if (const char* out = std::getenv("LOBOLE_WRITE_ROLLER_GOLDEN"))
    REQUIRE(DocumentIO::SaveAssembly(p.rig.asmDoc, out).has_value());
  const fs::path golden = fs::path(TestSourceDir()) /
                          "tests/golden/assembly/vNEXT-contact-roller.json";
  auto g = DocumentIO::LoadAssembly(golden.string());
  REQUIRE(g.has_value());
  const Relation& gr = (*g)->GetRelations()[0];
  CHECK(gr.rollerMate == p.pin);
  // ...and it rolls: at a quarter turn the roller's pin stands where the
  // rolling law and the stored phase put it.
  assembly::SetMateDof(*(*g)->FindMateById(p.rig.axle), MateDof::Rotation,
                       M_PI / 2);
  assembly::Solve(**g, p.rig.Resolver());
  REQUIRE(gr.error.empty());
  REQUIRE(gr.contactModel);
  CHECK_THAT(
      (*g)->FindMateById(p.pin)->rotation,
      WithinAbs(contact::PinValue(*gr.contactModel, M_PI / 2) + 0.25, 1e-9));
}

// ---- a follower driving a follower -----------------------------------------
// (docs/assemblies/relations.md#a-follower-driving-a-follower)

namespace {

// The rocker rig with a second body on the rocker, a disc kArm2 behind the
// pivot, pushing a flat-faced slider that rides along world +Y.
constexpr double kArm2 = 20.0, kR2 = 8.0;
struct Chain {
  Rig rig;
  uint64_t guide2 = 0, slider2 = 0, slide2 = 0, rel2 = 0;
  glm::dvec2 g2{0.0};
};
Chain MakeRockerChain() {
  Chain c;
  c.rig = MakeRig(Kind::Rocker);
  Rig& t = c.rig;
  Document* rocker = t.parts[3].get();
  rocker->AddFeature(std::make_unique<CylinderFeature>(
      "Disc", glm::dvec3(-kArm2, 0.0, -1.0), glm::dvec3(0, 0, 1), kR2, 8.0));
  rocker->Regenerate();
  const uint64_t roller = rocker->GetFeature(0)->GetId();
  const uint64_t disc = rocker->GetFeature(1)->GetId();
  t.asmDoc.FindRelationById(t.rel)->followerBody = roller;
  auto foot = std::make_unique<Document>();
  foot->AddFeature(std::make_unique<BoxFeature>(
      "Foot", glm::dvec3(-15.0, -15.0, 0.0), 30.0, 30.0, 10.0));
  t.parts[5] = std::move(foot);
  // Z -> world +Y: a quarter turn back about X.
  // Under the disc where it stands at the cam's zero.
  const double phi0 = Exact(Kind::Rocker, 0.0);
  c.g2 = kPivot - kArm2 * glm::dvec2(std::cos(phi0), std::sin(phi0));
  Occurrence g;
  g.name = "Guide2";
  g.partId = 1;
  g.fixed = true;
  g.position = glm::dvec3(c.g2, 0.0);
  g.orientation = glm::angleAxis(-M_PI / 2, glm::dvec3(1, 0, 0));
  c.guide2 = t.asmDoc.AddOccurrence(std::move(g));
  Occurrence s;
  s.name = "Slider2";
  s.partId = 5;
  c.slider2 = t.asmDoc.AddOccurrence(std::move(s));
  c.slide2 = t.asmDoc.AddMate(MateOf(MateType::Slider, c.guide2, c.slider2));
  Relation r;
  r.kind = RelationKind::Contact;
  r.mateA = t.slide; // the rocker's pivot
  r.mateB = c.slide2;
  r.dofA = MateDof::Rotation;
  r.dofB = MateDof::Offset;
  r.camBody = disc;
  r.toward = -1;
  c.rel2 = t.asmDoc.AddRelation(r);
  return c;
}

// The eccentric pushing a roller slider along world X, whose carrier holds a
// disc that a second roller, sliding along world +Y, rides on.
constexpr double kDiscX = 30.0, kDiscY = 40.0, kR3 = 10.0;
struct SlideChain {
  Rig rig;
  uint64_t slide2 = 0, rel2 = 0;
  glm::dvec2 g2{0.0};
};
SlideChain MakeSlideChain() {
  SlideChain c;
  c.rig = MakeRig(Kind::Roller);
  Rig& t = c.rig;
  Document* fol = t.parts[3].get();
  // In the guide's frame: local Z is world +X, local -X world +Z, local Y
  // world Y.
  fol->AddFeature(std::make_unique<CylinderFeature>(
      "Disc", glm::dvec3(1.0, kDiscY, kDiscX), glm::dvec3(-1, 0, 0), kR3, 8.0));
  fol->Regenerate();
  t.asmDoc.FindRelationById(t.rel)->followerBody = fol->GetFeature(0)->GetId();
  const uint64_t disc = fol->GetFeature(1)->GetId();
  auto roller = std::make_unique<Document>();
  // Guide2's local Z is world +Y, local -Y world +Z.
  roller->AddFeature(std::make_unique<CylinderFeature>(
      "Roller2", glm::dvec3(0.0, 1.0, kRoller), glm::dvec3(0, -1, 0), kRoller,
      8.0));
  t.parts[5] = std::move(roller);
  c.g2 = {15.0 + kDiscX + 5.0, kDiscY};
  Occurrence g;
  g.name = "Guide2";
  g.partId = 1;
  g.fixed = true;
  g.position = glm::dvec3(c.g2, 0.0);
  g.orientation = glm::angleAxis(-M_PI / 2, glm::dvec3(1, 0, 0));
  const uint64_t guide2 = t.asmDoc.AddOccurrence(std::move(g));
  Occurrence s;
  s.name = "Slider2";
  s.partId = 5;
  const uint64_t slider2 = t.asmDoc.AddOccurrence(std::move(s));
  c.slide2 = t.asmDoc.AddMate(MateOf(MateType::Slider, guide2, slider2));
  Relation r;
  r.kind = RelationKind::Contact;
  r.mateA = t.slide; // the first follower's slide
  r.mateB = c.slide2;
  r.dofA = MateDof::Offset;
  r.dofB = MateDof::Offset;
  r.camBody = disc;
  r.toward = -1;
  c.rel2 = t.asmDoc.AddRelation(r);
  return c;
}

} // namespace

TEST_CASE("contact: a rocker driven by a cam drives a second follower",
          "[assembly][relations][contact]") {
  Chain c = MakeRockerChain();
  Rig& t = c.rig;
  const auto parts = t.Resolver();
  assembly::Solve(t.asmDoc, parts);
  const Relation* r1 = t.asmDoc.FindRelationById(t.rel);
  const Relation* r2 = t.asmDoc.FindRelationById(c.rel2);
  INFO(r1->error << " | " << r2->error);
  REQUIRE(r1->error.empty());
  REQUIRE(r2->error.empty());
  REQUIRE(r2->contactModel);
  const auto& m2 = *r2->contactModel;
  // The second table covers the rocker's swing, not a turn.
  CHECK_FALSE(m2.table.domain.periodic);
  const double tol1 = r1->contactModel->table.tolerance; // radians
  const double tol2 = m2.table.tolerance;
  std::mt19937 rng(77);
  std::uniform_real_distribution<double> U(0.0, 2 * M_PI);
  double worst = 0.0, lo = 1e9, hi = -1e9;
  for (int k = 0; k < 500; k++) {
    const double th = U(rng);
    assembly::SetMateDof(*t.asmDoc.FindMateById(t.axle), MateDof::Rotation, th);
    assembly::PropagateRelations(t.asmDoc, t.axle, parts);
    // The rocker by its own closed form, the disc behind the pivot, the
    // flat foot on the disc's top.
    const double phi = Exact(Kind::Rocker, th);
    const glm::dvec2 centre =
        kPivot + kArm2 * glm::dvec2(-std::cos(phi), -std::sin(phi));
    const double want = centre.y + kR2 - c.g2.y;
    const double got = t.asmDoc.FindMateById(c.slide2)->offset;
    worst = std::max(worst, std::abs(got - want));
    lo = std::min(lo, got);
    hi = std::max(hi, got);
  }
  INFO("worst " << worst << " tol1 " << tol1 << " tol2 " << tol2 << " travel "
                << lo << ".." << hi);
  CHECK(hi - lo > 1.0); // it does move
  CHECK(worst <= tol2 + kArm2 * tol1);
}

TEST_CASE("contact: a sliding follower pushes a second follower as a cam",
          "[assembly][relations][contact]") {
  SlideChain c = MakeSlideChain();
  Rig& t = c.rig;
  const auto parts = t.Resolver();
  assembly::Solve(t.asmDoc, parts);
  const Relation* r1 = t.asmDoc.FindRelationById(t.rel);
  const Relation* r2 = t.asmDoc.FindRelationById(c.rel2);
  REQUIRE(r1->error.empty());
  REQUIRE(r2->error.empty());
  const auto& m2 = *r2->contactModel;
  CHECK(m2.motion.slide);
  CHECK_FALSE(m2.table.domain.periodic);
  const double tol = r1->contactModel->table.tolerance + m2.table.tolerance;
  std::mt19937 rng(78);
  std::uniform_real_distribution<double> U(0.0, 2 * M_PI);
  double worst = 0.0;
  for (int k = 0; k < 500; k++) {
    const double th = U(rng);
    assembly::SetMateDof(*t.asmDoc.FindMateById(t.axle), MateDof::Rotation, th);
    assembly::PropagateRelations(t.asmDoc, t.axle, parts);
    const double q1 = Exact(Kind::Roller, th);
    const double dx = c.g2.x - (q1 + kDiscX);
    const double Rp = kR3 + kRoller;
    const double want = std::sqrt(Rp * Rp - dx * dx) - kRoller;
    worst = std::max(worst,
                     std::abs(t.asmDoc.FindMateById(c.slide2)->offset - want));
  }
  INFO("worst " << worst << " tol " << tol);
  CHECK(worst <= 2.0 * tol);
}

TEST_CASE("contact: a chain that drives its own cam is refused, named",
          "[assembly][relations][contact]") {
  Chain c = MakeRockerChain();
  Rig& t = c.rig;
  // A rack from the second slider back to the cam's axle closes the loop.
  Relation back;
  back.kind = RelationKind::Rack;
  back.mateA = t.axle;
  back.mateB = c.slide2;
  back.dofA = MateDof::Rotation;
  back.dofB = MateDof::Offset;
  back.ratio = 1.0;
  const uint64_t rack = t.asmDoc.AddRelation(back);
  const auto parts = t.Resolver();
  assembly::Solve(t.asmDoc, parts);
  const Relation* r1 = t.asmDoc.FindRelationById(t.rel);
  INFO(r1->error);
  CHECK_THAT(r1->error, ContainsSubstring("would drive its own cam"));
  CHECK_THAT(r1->error, ContainsSubstring("relation " + std::to_string(c.rel2) +
                                          " (contact)"));
  CHECK_THAT(r1->error,
             ContainsSubstring("relation " + std::to_string(rack) + " (rack)"));
  // Without the rack the chain solves.
  t.asmDoc.RemoveRelation(rack);
  assembly::Solve(t.asmDoc, parts);
  CHECK(t.asmDoc.FindRelationById(t.rel)->error.empty());
  CHECK(t.asmDoc.FindRelationById(c.rel2)->error.empty());
}

TEST_CASE("contact: a sliding cam with no travel to cover is refused",
          "[assembly][relations][contact]") {
  SlideChain c = MakeSlideChain();
  Rig& t = c.rig;
  t.asmDoc.RemoveRelation(t.rel);
  const auto parts = t.Resolver();
  assembly::Solve(t.asmDoc, parts);
  const Relation* r2 = t.asmDoc.FindRelationById(c.rel2);
  CHECK_THAT(r2->error, ContainsSubstring("needs the travel its table covers"));
  // The slider's limits give it one.
  t.asmDoc.FindMateById(t.slide)->offsetRange = MateRange(11.0, 19.0);
  assembly::Solve(t.asmDoc, parts);
  CHECK(t.asmDoc.FindRelationById(c.rel2)->error.empty());
}

// ---- grooves: barrel and face cams -----------------------------------------
// (docs/assemblies/relations.md#grooves-barrel-and-face-cams)

namespace {

// The designed laws, s(theta), theta in radians. The face cam's: a
// cycloidal rise of kH over 120 degrees, a dwell of 60, a cycloidal return
// over 120, a dwell of 60. The barrel's: a harmonic rise and return of kH,
// each over half a turn -- OpenCASCADE's sweep of a tube round a barrel
// along the cycloidal law (dwells or none) cuts a body BRepCheck rejects
// (an invalid face near the low turn-round), so the barrel's groove
// follows the law it can cut.
constexpr double kH = 12.0;
double Law(double th, double* slope = nullptr, bool harmonic = false) {
  th = std::fmod(th, 2 * M_PI);
  if (th < 0)
    th += 2 * M_PI;
  if (harmonic) {
    if (slope)
      *slope = 0.5 * kH * std::sin(th);
    return 0.5 * kH * (1 - std::cos(th));
  }
  const double beta = 2 * M_PI / 3;
  double s = 0, ds = 0;
  if (th < beta) {
    const double x = th / beta;
    s = kH * (x - std::sin(2 * M_PI * x) / (2 * M_PI));
    ds = kH / beta * (1 - std::cos(2 * M_PI * x));
  } else if (th < beta + M_PI / 3) {
    s = kH;
  } else if (th < 2 * beta + M_PI / 3) {
    const double x = (th - beta - M_PI / 3) / beta;
    s = kH * (1 - (x - std::sin(2 * M_PI * x) / (2 * M_PI)));
    ds = -kH / beta * (1 - std::cos(2 * M_PI * x));
  }
  if (slope)
    *slope = ds;
  return s;
}

// A ball of kBall in a groove cut by a tube of kBall + kPlay round a closed
// spline through the law's pitch curve. Barrel: the pitch curve runs round
// a cylinder of kPitchR at height Law - kH/2, the ball on a slider along the
// axis. Face: it runs in a plane kFaceZ up a disc, at radius kRho0 + Law,
// the ball on a slider along world X.
constexpr double kBall = 4.0, kPlay = 0.02;
constexpr double kBarrelR = 24.0, kPitchR = 21.6;
constexpr double kDiscR = 40.0, kDiscT = 10.0, kFaceZ = 7.6, kRho0 = 20.0;

Rig MakeGrooveRig(bool barrel, double play = kPlay) {
  Rig t;
  t.parts[1] = std::make_unique<Document>();
  auto cam = std::make_unique<Document>();
  if (barrel)
    cam->AddFeature(std::make_unique<CylinderFeature>(
        "Barrel", glm::dvec3(0, 0, -30), glm::dvec3(0, 0, 1), kBarrelR, 60.0));
  else
    cam->AddFeature(std::make_unique<CylinderFeature>(
        "Disc", glm::dvec3(0, 0, 0), glm::dvec3(0, 0, 1), kDiscR, kDiscT));
  auto pitch = std::make_unique<CurveFeature>("Pitch", Curve3DKind::FitSpline);
  pitch->closed = true;
  // Starting at 100 degrees: the closed sweep's own seam away from the
  // barrel's (at +X) and from where the ball stands.
  for (int k = 100; k < 460; k++) {
    const double th = 2 * M_PI * k / 360;
    if (barrel)
      pitch->points.push_back({kPitchR * std::cos(th), kPitchR * std::sin(th),
                               Law(th, nullptr, true) - kH / 2});
    else {
      const double rho = kRho0 + Law(th);
      pitch->points.push_back({rho * std::cos(th), rho * std::sin(th), kFaceZ});
    }
  }
  cam->AddFeature(std::move(pitch));
  const uint64_t pitchId = cam->GetFeature(1)->GetId();
  cam->AddFeature(std::make_unique<PipeFeature>(
      "Groove", pitchId, 2 * (kBall + play), 0.0, ExtrudeMode::Cut));
  REQUIRE(cam->Regenerate());
  t.camPart = cam.get();
  t.parts[2] = std::move(cam);
  auto ball = std::make_unique<Document>();
  ball->AddFeature(std::make_unique<SphereFeature>(
      "Ball", barrel ? glm::dvec3(kPitchR, 0, 0) : glm::dvec3(0, 0, 0), kBall));
  t.parts[3] = std::move(ball);

  Occurrence f;
  f.name = "Frame";
  f.partId = 1;
  f.fixed = true;
  t.frame = t.asmDoc.AddOccurrence(std::move(f));
  Occurrence g;
  g.name = "Guide";
  g.partId = 1;
  g.fixed = true;
  if (!barrel) {
    g.position = glm::dvec3(0, 0, kFaceZ);
    g.orientation = glm::angleAxis(M_PI / 2, glm::dvec3(0, 1, 0)); // Z -> X
  }
  t.guide = t.asmDoc.AddOccurrence(std::move(g));
  Occurrence c;
  c.name = "Cam";
  c.partId = 2;
  t.cam = t.asmDoc.AddOccurrence(std::move(c));
  Occurrence fo;
  fo.name = "Ball";
  fo.partId = 3;
  t.follower = t.asmDoc.AddOccurrence(std::move(fo));
  t.axle = t.asmDoc.AddMate(MateOf(MateType::Revolute, t.frame, t.cam));
  t.slide = t.asmDoc.AddMate(MateOf(MateType::Slider, t.guide, t.follower));
  // Standing in the groove at the cam's zero: on the pitch curve.
  assembly::SetMateDof(*t.asmDoc.FindMateById(t.slide), MateDof::Offset,
                       barrel ? Law(0, nullptr, true) - kH / 2
                              : kRho0 + Law(0));
  Relation r;
  r.kind = RelationKind::Contact;
  r.mateA = t.axle;
  r.mateB = t.slide;
  r.dofA = MateDof::Rotation;
  r.dofB = MateDof::Offset;
  r.toward = -1;
  t.rel = t.asmDoc.AddRelation(r);
  return t;
}

// What the cut sees of the play: the tube's and the ball's sections at the
// cut, kBall / ... below the pitch plane or inside the pitch cylinder.
double CutPlay(double depth) {
  const double rt = kBall + kPlay;
  return std::sqrt(rt * rt - depth * depth) -
         std::sqrt(kBall * kBall - depth * depth);
}

} // namespace

TEST_CASE("contact: barrel and face cams follow their groove's law over a "
          "turn",
          "[assembly][relations][contact][slow]") {
  for (bool barrel : {false, true}) {
    CAPTURE(barrel);
    Rig t = MakeGrooveRig(barrel);
    const auto parts = t.Resolver();
    REQUIRE(t.camPart->GetBodies().size() == 1);
    // Standing free between the walls: captive.
    Relation* rel = t.asmDoc.FindRelationById(t.rel);
    std::string why;
    const double b0 = barrel ? Law(0, nullptr, true) - kH / 2 : kRho0 + Law(0);
    const auto captive = contact::Captive(t.asmDoc, *rel, parts, 0.0, b0, &why);
    INFO(why);
    REQUIRE(captive);
    REQUIRE(*captive);
    rel->grooved = true;
    rel->grooveA = 0.0;
    rel->grooveB = b0;
    assembly::Solve(t.asmDoc, parts);
    rel = t.asmDoc.FindRelationById(t.rel);
    INFO(rel->error);
    REQUIRE(rel->error.empty());
    const contact::Model& m = *rel->contactModel;
    CHECK(m.barrel == barrel);
    CHECK(m.grooved);
    // The cut: inside the pitch cylinder (barrel) or under the pitch plane
    // (face), by the same depth in both rigs.
    const double depth = barrel ? kPitchR - m.z : kFaceZ - m.z;
    const double cp = CutPlay(depth);
    INFO("cut at " << m.z << " depth " << depth << " cut play " << cp
                   << " play " << m.playMin << ".." << m.playMax << " tol "
                   << m.table.tolerance << " nodes " << m.table.nodes.size());
    CHECK(m.table.drops.empty());
    // The play the cut sees: twice the offset, at least, across the groove.
    CHECK(m.playMin >= 2 * cp - 1e-3);
    double worstLaw = 0.0, worstRest = 0.0;
    for (int k = 0; k < 720; k++) {
      const double a = 2 * M_PI * k / 720 + 1e-3;
      assembly::SetMateDof(*t.asmDoc.FindMateById(t.axle), MateDof::Rotation,
                           a);
      assembly::PropagateRelations(t.asmDoc, t.axle, parts);
      const double q = t.asmDoc.FindMateById(t.slide)->offset;
      // The ball, fixed at angle 0, meets the cam's pitch curve at -a.
      double ds = 0.0;
      const double s = Law(-a, &ds, barrel);
      // The pitch curve's slope in the cut: along the unrolled cylinder of
      // the cut's radius, or against the radius on the face.
      const double rho = barrel ? m.z : kRho0 + s;
      const double sec = std::sqrt(1.0 + (ds / rho) * (ds / rho));
      const double designed = barrel ? s - kH / 2 : kRho0 + s;
      // Against the designed law: below it by the play the cut sees,
      // along the wall's normal.
      worstLaw = std::max(worstLaw, std::abs(q - designed));
      worstRest = std::max(worstRest, std::abs(q - (designed - cp * sec)));
    }
    INFO("worst against the law " << worstLaw << ", against the rest "
                                  << worstRest);
    // The designed law within the play (the ball rests on one wall).
    CHECK(worstLaw <= cp * 1.2 + m.table.tolerance);
    // ...and resting where the walls put it: the offset of the cut's play
    // along the wall's normal, to twice the contact tolerance (0.23 um;
    // found 0.07 on the face, 0.09 on the barrel).
    CHECK(worstRest <= 2 * m.table.tolerance);
  }
}

TEST_CASE("contact: a groove narrower than its follower is refused where it "
          "pinches",
          "[assembly][relations][contact]") {
  // A face groove 0.01 mm narrower than the ball: whichever wall it rests
  // on, it crosses the other.
  Rig t = MakeGrooveRig(false, -0.005);
  Relation* rel = t.asmDoc.FindRelationById(t.rel);
  const auto parts = t.Resolver();
  std::string why;
  // Standing on the pitch curve it overlaps both walls: not captive.
  const auto captive =
      contact::Captive(t.asmDoc, *rel, parts, 0.0, kRho0 + Law(0), &why);
  REQUIRE(captive);
  CHECK_FALSE(*captive);
  // Made captive anyway (a file that says so): refused, naming the angle.
  rel->grooved = true;
  rel->grooveB = kRho0 + Law(0) + 0.5;
  assembly::Solve(t.asmDoc, parts);
  CHECK_THAT(t.asmDoc.FindRelationById(t.rel)->error,
             ContainsSubstring("the groove pinches the follower at a driver "
                               "angle of"));
}

TEST_CASE("contact: a groove's pose round-trips and loads from its golden",
          "[assembly][relations][contact][golden]") {
  Rig t = MakeGrooveRig(false);
  Relation& r = *t.asmDoc.FindRelationById(t.rel);
  r.grooved = true;
  r.grooveA = 0.0;
  r.grooveB = kRho0 + Law(0);
  const json j = DocumentIO::RelationToJson(r);
  CHECK(j.at("groove").at("b") == kRho0 + Law(0));
  const Relation back = DocumentIO::RelationFromJson(j);
  CHECK(back.grooved);
  CHECK(back.grooveB == r.grooveB);
  json bad = j;
  bad["groove"] = json{{"a", 0.0}};
  CHECK_THROWS_WITH(DocumentIO::RelationFromJson(bad),
                    ContainsSubstring("`groove` is {a, b}"));

  if (const char* out = std::getenv("LOBOLE_WRITE_GROOVE_GOLDEN"))
    REQUIRE(DocumentIO::SaveAssembly(t.asmDoc, out).has_value());
  const fs::path golden = fs::path(TestSourceDir()) /
                          "tests/golden/assembly/vNEXT-contact-groove.json";
  auto g = DocumentIO::LoadAssembly(golden.string());
  REQUIRE(g.has_value());
  const Relation& gr = (*g)->GetRelations()[0];
  CHECK(gr.grooved);
  CHECK(gr.grooveB == r.grooveB);
  // ...and it rides the wall: a quarter turn on, the ball is inside the
  // pitch curve by the play the cut sees, within the slope's share.
  assembly::SetMateDof(*(*g)->FindMateById(t.axle), MateDof::Rotation,
                       M_PI / 2);
  assembly::Solve(**g, t.Resolver());
  REQUIRE(gr.error.empty());
  const double q = (*g)->FindMateById(t.slide)->offset;
  CHECK_THAT(q, WithinAbs(kRho0 + Law(-M_PI / 2), 0.03));
  CHECK(q < kRho0 + Law(-M_PI / 2));
}

TEST_CASE("contact: a reaction case carries load through the cam, and refuses "
          "a follower that lifts off",
          "[assembly][relations][contact][reactions]") {
  // The roller follower on the eccentric, at 50 degrees: pushed onto the cam
  // with 100 N, the cam's axle, held, takes the torque virtual work says:
  // T da = F dq, so T = F dq/da.
  Rig t = MakeRig(Kind::Roller);
  const auto parts = t.Resolver();
  const double th = angles::ToRadians(50.0);
  assembly::SetMateDof(*t.asmDoc.FindMateById(t.axle), MateDof::Rotation, th);
  assembly::Solve(t.asmDoc, parts);
  REQUIRE(t.asmDoc.FindRelationById(t.rel)->error.empty());
  const Rig& ct = t;
  const auto react = [&](double fx) {
    reactions::Request req;
    reactions::LoadSpec l;
    l.occurrence = t.follower;
    l.pointMm = glm::dvec3(ct.asmDoc.FindById(t.follower)->Rigid()[3]);
    l.forceN = {fx, 0.0, 0.0}; // world X is the slide
    req.loads.push_back(l);
    req.hold.push_back({t.axle});
    const reactions::Prepared p =
        reactions::Prepare(ct.asmDoc, parts, nullptr, req, nullptr);
    const reactions::Problem pr = reactions::At(
        p, [&](uint64_t id) { return ct.asmDoc.FindById(id)->Rigid(); });
    return std::pair{pr, reactions::Solve(pr)};
  };
  const auto [pr, s] = react(-100.0); // onto the cam: toward is negative
  size_t axleRow = 0;
  for (size_t k = 0; k < pr.joints.size(); k++)
    if (pr.joints[k].mate == t.axle)
      axleRow = k;
  // dq/da in closed form.
  const double Rp = kR + kRoller, ey = kE * std::sin(th);
  const double slope = -kE * std::sin(th) -
                       ey * kE * std::cos(th) / std::sqrt(Rp * Rp - ey * ey);
  INFO("slope " << slope << " held " << s.joints[axleRow].heldMomentNmm.z);
  CHECK_THAT(std::abs(s.joints[axleRow].heldMomentNmm.z),
             WithinAbs(100.0 * std::abs(slope), 0.5 * std::abs(slope)));
  // Pulled off the cam, it lifts off: refused, naming the relation.
  CHECK_THROWS_WITH(react(100.0), ContainsSubstring("lifts off its cam"));
}
