// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// The rest pose under springs (docs/assemblies/README.md#the-rest-pose),
// through the real pipeline -- parts with Frames and a steel body, mates,
// assembly::Solve, the masses MassProperties weighs -- against what a hand
// solves: a weight on a sprung slide, a lever held up by a spring, and a
// four-bar checked by virtual work over a motion study's own poses and by
// the statics' holding torque at rest. Then each refusal, and the rest
// followed over a study.

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "core/Angles.h"
#include "core/AssemblySolve.h"
#include "core/Conventions.h"
#include "core/Document.h"
#include "core/MateReactions.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"
#include "core/Spring.h"
#include "core/SpringEquilibrium.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/SketchFeature.h"

#include <cmath>
#include <map>
#include <memory>
#include <numbers>
#include <string>
#include <vector>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

struct FrameAt {
  std::string name;
  glm::dvec3 at{0.0};
  glm::dvec3 z{0.0, 0.0, 1.0};
};

// Every part drawn in world coordinates and placed at the origin, so every
// mate joins two Frames that coincide and holds at its zero value.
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
            bool fixed = false, std::unique_ptr<Document> base = nullptr) {
    auto doc = base ? std::move(base) : std::make_unique<Document>();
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

  void SolveOk() {
    const assembly::SolveReport rep = assembly::Solve(asmDoc, Parts());
    REQUIRE(rep.erroredMates == 0);
    REQUIRE(rep.loopsClosed);
  }

  SpringEnd PointEnd(const std::string& o, glm::dvec3 p) const {
    SpringEnd e;
    e.at.occurrenceId = occ.at(o);
    e.pointMm = p;
    return e;
  }

  uint64_t AddSpring(const std::string& name, const std::string& oa,
                     glm::dvec3 pa, const std::string& ob, glm::dvec3 pb,
                     double freeMm, double rate) {
    Spring s;
    s.name = name;
    s.a = PointEnd(oa, pa);
    s.b = PointEnd(ob, pb);
    s.freeLengthMm = freeMm;
    s.rateNPerMm = rate;
    s.wireDMm = 1.0;
    s.coilDMm = 10.0;
    s.coils = 10.0; // solid at 10 mm
    return asmDoc.AddSpring(s);
  }

  equilibrium::Result Settle(const reactions::Request& r,
                             const std::vector<equilibrium::Pin>& pins = {}) {
    const bool needMass = r.gravity || r.accelerationG != glm::dvec3(0.0);
    const assembly::AssemblyMass mass =
        assembly::MassProperties(asmDoc, Parts());
    return equilibrium::Settle(asmDoc, Parts(), nullptr, r,
                               needMass ? &mass : nullptr, pins);
  }

  glm::dmat4 WorldIn(const equilibrium::Result& r,
                     const std::string& name) const {
    for (const auto& [id, w] : r.worlds)
      if (id == occ.at(name))
        return w;
    FAIL("no world for " << name);
    return glm::dmat4(1.0);
  }

  double MassKg(const std::string& name) const {
    const assembly::AssemblyMass am = assembly::MassProperties(asmDoc, Parts());
    for (const assembly::OccurrenceMass& om : am.occurrences)
      if (om.occurrenceId == occ.at(name)) {
        REQUIRE(om.massKnown);
        return om.massG / 1000.0;
      }
    FAIL("no mass for " << name);
    return 0.0;
  }
};

// A steel block 40 x 40 x 30 mm, its corner at the origin.
std::unique_ptr<Document> SteelBlock() {
  static const SketchPlane kXY(PlaneType::XY);
  auto doc = std::make_unique<Document>();
  auto sk = std::make_unique<SketchFeature>("Sketch", kXY);
  sk->AddRectangle({0, 0}, {40, 40});
  doc->AddFeature(std::move(sk));
  const uint64_t sketchId = doc->GetFeature(0)->GetId();
  auto pad = std::make_unique<ExtrudeFeature>("Pad", sketchId, 30.0,
                                              ExtrudeMode::NewBody);
  pad->SetMaterial("steel");
  doc->AddFeature(std::move(pad));
  return doc;
}

reactions::LoadSpec PointLoad(uint64_t occurrence, glm::dvec3 at,
                              glm::dvec3 force) {
  reactions::LoadSpec l;
  l.occurrence = occurrence;
  l.pointMm = at;
  l.forceN = force;
  return l;
}

// A steel block on a vertical slide, a spring under it from a post 100 mm
// below: free 120 mm, 2 N/mm.
void SprungSlide(Rig& r) {
  r.Body("frame", {{"way", {0, 0, 0}}}, true);
  r.Body("block", {{"way", {0, 0, 0}}}, false, SteelBlock());
  r.Join("slide", MateType::Slider, "frame", "way", "block", "way");
  r.SolveOk();
  r.AddSpring("Under", "frame", {0, 0, -100}, "block", {0, 0, 0}, 120.0, 2.0);
}

const equilibrium::Coordinate& CoordOf(const equilibrium::Result& r,
                                       uint64_t mate) {
  for (const equilibrium::Coordinate& c : r.coordinates)
    if (c.mate == mate)
      return c;
  FAIL("no coordinate on mate " << mate);
  return r.coordinates.front();
}

} // namespace

TEST_CASE("A weight on a sprung slide rests where the spring holds m g: "
          "x = m g / k",
          "[assembly][spring][equilibrium]") {
  Rig r;
  SprungSlide(r);
  const double m = r.MassKg("block");
  const double g = glm::length(conv::kGravity);
  reactions::Request req;
  req.gravity = true;
  const equilibrium::Result rest = r.Settle(req);
  REQUIRE(rest.coordinates.size() == 1);
  const equilibrium::Coordinate& c = rest.coordinates.front();
  CHECK(c.mate == r.mate["slide"]);
  CHECK(c.dof == MateDof::Offset);
  // Unloaded the spring would stand at 120 mm, the block 20 mm up; its
  // weight compresses it m g / k from there.
  const double want = 20.0 - m * g / 2.0;
  CHECK_THAT(c.value, WithinAbs(want, 1e-6));
  CHECK_THAT(glm::dvec3(r.WorldIn(rest, "block")[3]).z, WithinAbs(want, 1e-6));
  REQUIRE(rest.springs.size() == 1);
  CHECK_THAT(rest.springs[0].lengthMm, WithinAbs(100.0 + want, 1e-6));
  CHECK_THAT(rest.springs[0].forceN, WithinAbs(m * g, 1e-6));
  CHECK_THAT(c.stiffness, WithinRel(2.0, 1e-4));
  CHECK(rest.residual < 1e-8);

  // Left there, the statics agree: held, the slide holds nothing.
  equilibrium::ApplyRest(r.asmDoc, rest);
  r.SolveOk();
  req.hold.push_back({r.mate["slide"]});
  const assembly::AssemblyMass mass =
      assembly::MassProperties(r.asmDoc, r.Parts());
  const reactions::Prepared prep =
      reactions::Prepare(r.asmDoc, r.Parts(), nullptr, req, &mass);
  const reactions::Problem pr = reactions::At(
      prep, [&](uint64_t id) { return r.asmDoc.FindById(id)->Rigid(); });
  const reactions::Solution s = reactions::Solve(pr);
  CHECK_THAT(s.joints.front().heldForceN.z, WithinAbs(0.0, 1e-6));
}

TEST_CASE("A lever held up by a spring rests where the spring's moment "
          "balances its weight's",
          "[assembly][spring][equilibrium]") {
  // A steel block on a pivot along Y at the origin, its centre (20, 20, 15)
  // off the axis; a spring from a post above the pivot, (0, 20, 100), to the
  // block's far corner (40, 20, 15): free 80 mm, 0.1 N/mm, in tension.
  Rig r;
  r.Body("frame", {{"pivot", {0, 0, 0}, {0, 1, 0}}}, true);
  r.Body("lever", {{"pivot", {0, 0, 0}, {0, 1, 0}}}, false, SteelBlock());
  r.Join("hinge", MateType::Revolute, "frame", "pivot", "lever", "pivot");
  r.SolveOk();
  const double k = 0.1, free = 80.0;
  r.AddSpring("Lift", "frame", {0, 20, 100}, "lever", {40, 20, 15}, free, k);
  reactions::Request req;
  req.gravity = true;
  const equilibrium::Result rest = r.Settle(req);
  REQUIRE(rest.coordinates.size() == 1);

  // The hand: turned by t about +Y, a point (x, z) goes to (x cos t + z sin
  // t, -x sin t + z cos t). The energy m g z_c + k (L - free)^2 / 2 is least
  // where its slope is zero; the slope by hand, the root by bisection.
  const double mg = r.MassKg("lever") * glm::length(conv::kGravity);
  const auto slope = [&](double t) {
    const double c = std::cos(t), s = std::sin(t);
    const double dzc = -20.0 * c - 15.0 * s; // d z_centre / dt
    const glm::dvec2 p(40.0 * c + 15.0 * s, -40.0 * s + 15.0 * c);
    const glm::dvec2 dp(-40.0 * s + 15.0 * c, -40.0 * c - 15.0 * s);
    const glm::dvec2 d = p - glm::dvec2(0.0, 100.0);
    const double len = glm::length(d);
    return mg * dzc + k * (len - free) * glm::dot(d, dp) / len;
  };
  double lo = -1.0, hi = 1.0;
  REQUIRE(slope(lo) < 0.0);
  REQUIRE(slope(hi) > 0.0);
  for (int i = 0; i < 200; i++) {
    const double mid = 0.5 * (lo + hi);
    (slope(mid) < 0.0 ? lo : hi) = mid;
  }
  const double want = 0.5 * (lo + hi);
  // Read off where the lever stands, not off the mate's number.
  const glm::dmat4 w = r.WorldIn(rest, "lever");
  const double got = std::atan2(-w[0].z, w[0].x);
  CHECK_THAT(got, WithinAbs(want, 1e-7));
  CHECK(std::abs(want) > 0.05); // it moved
  REQUIRE(rest.springs.size() == 1);
  const glm::dvec3 tip = glm::dvec3(w * glm::dvec4(40, 20, 15, 1));
  CHECK_THAT(rest.springs[0].lengthMm,
             WithinAbs(glm::length(tip - glm::dvec3(0, 20, 100)), 1e-9));
  CHECK(rest.coordinates.front().stiffness > 0.0);
}

TEST_CASE("A four-bar with a spring and a load rests where they do no "
          "virtual work, and the statics hold its crank with nothing",
          "[assembly][spring][equilibrium]") {
  // Ground pivots O1 (0,0,0) and O2 (100,0,0), all axes along Y; crank O1 to
  // A (-20,0,35), coupler A to B (90,0,55), rocker B to O2. A spring from a
  // post (70,0,160) pulls the coupler's middle (35,0,45) up (free 60 mm,
  // 0.5 N/mm), and 10 N pushes B down.
  Rig r;
  const glm::dvec3 y(0, 1, 0);
  r.Body("ground", {{"o1", {0, 0, 0}, y}, {"o2", {100, 0, 0}, y}}, true);
  r.Body("crank", {{"o1", {0, 0, 0}, y}, {"a", {-20, 0, 35}, y}});
  r.Body("coupler", {{"a", {-20, 0, 35}, y}, {"b", {90, 0, 55}, y}});
  r.Body("rocker", {{"b", {90, 0, 55}, y}, {"o2", {100, 0, 0}, y}});
  r.Join("j1", MateType::Revolute, "ground", "o1", "crank", "o1");
  r.Join("j2", MateType::Revolute, "crank", "a", "coupler", "a");
  r.Join("j3", MateType::Revolute, "coupler", "b", "rocker", "b");
  r.Join("j4", MateType::Revolute, "ground", "o2", "rocker", "o2");
  r.SolveOk();
  const double k = 0.5, free = 60.0;
  const glm::dvec3 post(70, 0, 160), mid(35, 0, 45), b(90, 0, 55);
  const glm::dvec3 push(0, 0, -10);
  r.AddSpring("Pull", "ground", post, "coupler", mid, free, k);
  reactions::Request req;
  req.loads.push_back(PointLoad(r.occ["rocker"], b, push));
  const equilibrium::Result rest = r.Settle(req);
  // One coordinate: the loop leaves one degree of freedom, the crank's.
  REQUIRE(rest.coordinates.size() == 1);
  CHECK(rest.coordinates.front().mate == r.mate["j1"]);
  const double at = rest.coordinates.front().value;
  INFO("residual " << rest.residual << " after " << rest.iterations
                   << " steps, " << rest.solves << " solves; left "
                   << rest.coordinates.front().forceLeft << " N*mm");
  CHECK(std::abs(at) > 0.05);

  // Virtual work through a motion study's own poses: the energy
  // k (L - free)^2 / 2 - F . p_B over the crank turned through the rest is
  // least there and flat.
  equilibrium::ApplyRest(r.asmDoc, rest);
  r.SolveOk();
  MotionStudy study;
  study.driverMate = r.mate["j1"];
  study.driverDof = MateDof::Rotation;
  const double d = 0.002;
  study.from = at - d;
  study.to = at + d;
  study.samples = 3;
  study.checkClash = false;
  const motion::Result run = motion::Run(r.asmDoc, r.Parts(), nullptr, study);
  REQUIRE(run.error.empty());
  std::vector<double> energy, springPart, loadPart;
  for (const motion::Sample& s : run.samples) {
    REQUIRE(s.solved);
    const auto world = [&](const std::string& n) {
      return spring::WorldAt(s, r.asmDoc, r.occ[n]);
    };
    const glm::dvec3 m = glm::dvec3(world("coupler") * glm::dvec4(mid, 1));
    const glm::dvec3 pb = glm::dvec3(world("rocker") * glm::dvec4(b, 1));
    const double len = glm::length(m - post);
    springPart.push_back(0.5 * k * (len - free) * (len - free));
    loadPart.push_back(-glm::dot(push, pb));
    energy.push_back(springPart.back() + loadPart.back());
  }
  // Each part does work as the crank turns; at rest they cancel.
  const double dv = (energy[2] - energy[0]) / (2 * d);
  const double gross = (std::abs(springPart[2] - springPart[0]) +
                        std::abs(loadPart[2] - loadPart[0])) /
                       (2 * d);
  const double curvature = (energy[2] - 2 * energy[1] + energy[0]) / (d * d);
  INFO("dV/dt " << dv << " N*mm/rad against " << gross << ", curvature "
                << curvature);
  CHECK(gross > 10.0);
  CHECK(curvature > 0.0);
  CHECK(std::abs(dv) < 1e-5 * gross);

  // The statics at rest: held, the crank needs no torque -- nothing beside
  // the torques the spring and the load each put on it (`gross`), to the
  // loop solver's closure (1e-5 mm on 50 mm levers).
  req.hold.push_back({r.mate["j1"]});
  const reactions::Prepared prep =
      reactions::Prepare(r.asmDoc, r.Parts(), nullptr, req, nullptr);
  const reactions::Problem pr = reactions::At(
      prep, [&](uint64_t id) { return r.asmDoc.FindById(id)->Rigid(); });
  const reactions::Solution s = reactions::Solve(pr);
  for (size_t j = 0; j < pr.joints.size(); j++)
    if (pr.joints[j].mate == r.mate["j1"])
      CHECK_THAT(s.joints[j].heldMomentNmm.z, WithinAbs(0.0, 1e-5 * gross));
}

TEST_CASE("A lever balanced upright falls to hang below its pivot",
          "[assembly][spring][equilibrium]") {
  Rig r;
  r.Body("frame", {{"pivot", {0, 0, 0}, {0, 1, 0}}}, true);
  r.Body("lever", {{"pivot", {0, 0, 0}, {0, 1, 0}}});
  r.Join("hinge", MateType::Revolute, "frame", "pivot", "lever", "pivot");
  r.SolveOk();
  reactions::Request req;
  req.loads.push_back(PointLoad(r.occ["lever"], {0, 0, 50}, {0, 0, -10}));
  const equilibrium::Result rest = r.Settle(req);
  const glm::dvec3 tip =
      glm::dvec3(r.WorldIn(rest, "lever") * glm::dvec4(0, 0, 50, 1));
  CHECK_THAT(tip.z, WithinAbs(-50.0, 1e-6));
  CHECK_THAT(std::abs(rest.coordinates.front().value),
             WithinAbs(std::numbers::pi, 1e-7));
}

TEST_CASE("Two sprung inputs settle through a table that drives a loaded "
          "third: each where its spring holds the load's virtual work",
          "[assembly][spring][equilibrium][two_inputs]") {
  // Two sprung slides, x (2 N/mm) and y (4 N/mm), and a third, d, that a
  // table_2d sets to 0.5 x + 0.25 y + 0.01 x^2 (quadratic, so the table is
  // exact between its points). 10 N pushes d down. At rest each input's
  // spring balances the load through the table's slope:
  //   2 x = -10 (0.5 + 0.02 x)  ->  x = -5 / 2.2;   4 y = -10 * 0.25.
  Rig r;
  r.Body("frame", {{"wx", {0, 0, 0}}, {"wy", {100, 0, 0}}, {"wd", {200, 0, 0}}},
         true);
  r.Body("x", {{"way", {0, 0, 0}}});
  r.Body("y", {{"way", {100, 0, 0}}});
  r.Body("d", {{"way", {200, 0, 0}}});
  r.Join("x", MateType::Slider, "frame", "wx", "x", "way");
  r.Join("y", MateType::Slider, "frame", "wy", "y", "way");
  r.Join("d", MateType::Slider, "frame", "wd", "d", "way");
  const auto f = [](double x, double y) {
    return 0.5 * x + 0.25 * y + 0.01 * x * x;
  };
  Relation t;
  t.kind = RelationKind::Table2D;
  t.ratio = 1.0;
  for (const char* m : {"x", "y", "d"}) {
    RelationTerm term;
    term.mate = r.mate[m];
    term.dof = MateDof::Offset;
    t.terms.push_back(term);
  }
  for (int i = -4; i <= 4; i++)
    t.table2d.x.push_back(2.5 * i);
  for (int j = -2; j <= 2; j++)
    t.table2d.y.push_back(2.5 * j);
  for (double gx : t.table2d.x)
    for (double gy : t.table2d.y)
      t.table2d.values.push_back(f(gx, gy));
  r.asmDoc.AddRelation(t);
  r.SolveOk();
  r.AddSpring("x spring", "frame", {0, 0, -100}, "x", {0, 0, 0}, 100.0, 2.0);
  r.AddSpring("y spring", "frame", {100, 0, -100}, "y", {100, 0, 0}, 100.0,
              4.0);
  reactions::Request req;
  req.loads.push_back(
      PointLoad(r.occ["d"], {200.0, 0.0, 0.0}, {0.0, 0.0, -10.0}));
  const equilibrium::Result rest = r.Settle(req);
  // The driven slide is set by the table, not a coordinate.
  REQUIRE(rest.coordinates.size() == 2);
  CHECK_THAT(CoordOf(rest, r.mate["x"]).value, WithinAbs(-5.0 / 2.2, 1e-6));
  CHECK_THAT(CoordOf(rest, r.mate["y"]).value, WithinAbs(-0.625, 1e-6));
  CHECK_THAT(glm::dvec3(r.WorldIn(rest, "d")[3]).z,
             WithinAbs(f(-5.0 / 2.2, -0.625), 1e-6));
}

TEST_CASE("The rest pose refuses what has no rest, naming why",
          "[assembly][spring][equilibrium]") {
  reactions::Request weight;
  weight.gravity = true;
  SECTION("nothing free") {
    Rig r;
    SprungSlide(r);
    reactions::Request held = weight;
    held.hold.push_back({r.mate["slide"]});
    CHECK_THROWS_WITH(r.Settle(held),
                      ContainsSubstring("no free degree of freedom"));
    // ...and driven, as a study's driver is.
    CHECK_THROWS_WITH(
        r.Settle(weight, {{r.mate["slide"], MateDof::Offset, 5.0}}),
        ContainsSubstring("no free degree of freedom"));
  }
  SECTION("nothing acting") {
    Rig r;
    r.Body("frame", {{"way", {0, 0, 0}}}, true);
    r.Body("block", {{"way", {0, 0, 0}}});
    r.Join("slide", MateType::Slider, "frame", "way", "block", "way");
    r.SolveOk();
    CHECK_THROWS_WITH(r.Settle({}), ContainsSubstring("nothing acts") &&
                                        ContainsSubstring("mate 'slide'"));
  }
  SECTION("neutral: a weight turning about a vertical axis") {
    Rig r;
    r.Body("frame", {{"pivot", {0, 0, 0}}}, true);
    r.Body("lever", {{"pivot", {0, 0, 0}}}, false, SteelBlock());
    r.Join("hinge", MateType::Revolute, "frame", "pivot", "lever", "pivot");
    r.SolveOk();
    CHECK_THROWS_WITH(r.Settle(weight), ContainsSubstring("neutral") &&
                                            ContainsSubstring("mate 'hinge'"));
  }
  SECTION("unbounded: a load along a slide nothing stops") {
    Rig r;
    r.Body("frame", {{"way", {0, 0, 0}, {1, 0, 0}}}, true);
    r.Body("block", {{"way", {0, 0, 0}, {1, 0, 0}}});
    r.Join("slide", MateType::Slider, "frame", "way", "block", "way");
    r.SolveOk();
    reactions::Request req;
    req.loads.push_back(PointLoad(r.occ["block"], {0, 0, 0}, {5, 0, 0}));
    CHECK_THROWS_WITH(r.Settle(req), ContainsSubstring("unbounded") &&
                                         ContainsSubstring("mate 'slide'"));
  }
  SECTION("a load the springs can't hold: onto a limit") {
    Rig r;
    SprungSlide(r);
    r.asmDoc.FindMateById(r.mate["slide"])->offsetRange = MateRange(0.0, 40.0);
    reactions::Request req;
    req.loads.push_back(PointLoad(r.occ["block"], {0, 0, 0}, {0, 0, -100}));
    CHECK_THROWS_WITH(r.Settle(req), ContainsSubstring("do not hold") &&
                                         ContainsSubstring("onto its limit") &&
                                         ContainsSubstring("mate 'slide'"));
  }
  SECTION("a load the springs can't hold: solid") {
    Rig r;
    SprungSlide(r);
    reactions::Request req;
    // 2 N/mm from 120 mm free: 230 N would take it to 5 mm, past solid.
    req.loads.push_back(PointLoad(r.occ["block"], {0, 0, 0}, {0, 0, -230}));
    CHECK_THROWS_WITH(r.Settle(req), ContainsSubstring("do not hold") &&
                                         ContainsSubstring("solid") &&
                                         ContainsSubstring("'Under'"));
  }
  SECTION("a ball mate") {
    Rig r;
    r.Body("frame", {{"pivot", {0, 0, 0}}}, true);
    r.Body("bob", {{"pivot", {0, 0, 0}}}, false, SteelBlock());
    r.Join("socket", MateType::Ball, "frame", "pivot", "bob", "pivot");
    r.SolveOk();
    CHECK_THROWS_WITH(r.Settle(weight), ContainsSubstring("ball") &&
                                            ContainsSubstring("'socket'"));
  }
  SECTION("a damper takes no part") {
    Rig r;
    SprungSlide(r);
    Spring d;
    d.kind = SpringKind::Damper;
    d.name = "Buffer";
    d.a = r.PointEnd("frame", {0, 0, -100});
    d.b = r.PointEnd("block", {0, 0, 0});
    d.dampingNsPerMm = 0.5;
    d.bodyDMm = 16.0;
    d.bodyLengthMm = 60.0;
    d.rodDMm = 6.0;
    r.asmDoc.AddSpring(d);
    const equilibrium::Result rest = r.Settle(weight);
    CHECK(rest.dampers == 1);
    CHECK(rest.springs.size() == 1);
  }
}

TEST_CASE("Over a motion study the sprung part follows the driver, settling "
          "at every sample",
          "[assembly][spring][equilibrium][motion]") {
  // A carriage driven up a vertical slide; on it, a steel block on its own
  // slide, a spring between them (free 120 mm, 2 N/mm, from 100 mm under
  // the block). At every sample the block rests m g / k below free.
  Rig r;
  r.Body("frame", {{"way", {0, 0, 0}}}, true);
  r.Body("carriage", {{"way", {0, 0, 0}}, {"top", {0, 0, 0}}});
  r.Body("block", {{"way", {0, 0, 0}}}, false, SteelBlock());
  r.Join("lift", MateType::Slider, "frame", "way", "carriage", "way");
  r.Join("ride", MateType::Slider, "carriage", "top", "block", "way");
  r.SolveOk();
  r.AddSpring("Under", "carriage", {0, 0, -100}, "block", {0, 0, 0}, 120.0,
              2.0);
  MotionStudy study;
  study.id = 77;
  study.driverMate = r.mate["lift"];
  study.driverDof = MateDof::Offset;
  study.from = 0.0;
  study.to = 50.0;
  study.samples = 6;
  study.checkClash = false;
  reactions::Request req;
  req.gravity = true;
  const assembly::AssemblyMass mass =
      assembly::MassProperties(r.asmDoc, r.Parts());
  const std::vector<equilibrium::SampleRest> rows =
      equilibrium::SettleOver(r.asmDoc, r.Parts(), nullptr, req, &mass, study);
  REQUIRE(rows.size() == 6);
  const double sag = r.MassKg("block") * glm::length(conv::kGravity) / 2.0;
  for (const equilibrium::SampleRest& row : rows) {
    INFO("sample " << row.sample << ": " << row.refused);
    REQUIRE(row.rest);
    CHECK_THAT(row.driver, WithinAbs(10.0 * row.sample, 1e-9));
    const double z = glm::dvec3(r.WorldIn(*row.rest, "block")[3]).z;
    CHECK_THAT(z, WithinAbs(row.driver + 20.0 - sag, 1e-6));
    CHECK_THAT(CoordOf(*row.rest, r.mate["ride"]).value,
               WithinAbs(20.0 - sag, 1e-6));
    CHECK(row.rest->coordinates.size() == 1);
  }
}

namespace {

// A steel block on a hinge about +Y through (0, 20, 15), the middle of its
// near end: its centre (20, 20, 15) is r = 20 mm out along X, level with
// the axis where it stands. A torsion spring on the hinge.
struct TorsionLever {
  Rig r;
  double mgr = 0.0; // m g r, N*mm
  TorsionLever(double rate, double freeDeg, double preload) {
    r.Body("frame", {{"pivot", {0, 20, 15}, {0, 1, 0}}}, true);
    r.Body("lever", {{"pivot", {0, 20, 15}, {0, 1, 0}}}, false, SteelBlock());
    r.Join("hinge", MateType::Revolute, "frame", "pivot", "lever", "pivot");
    r.SolveOk();
    Spring s;
    s.kind = SpringKind::Torsion;
    s.name = "Return";
    s.mateId = r.mate["hinge"];
    s.rateNmmPerRad = rate;
    s.freeAngleDeg = freeDeg;
    s.preloadNmm = preload;
    s.wireDMm = 2.0;
    s.coilDMm = 16.0;
    s.coils = 5.0;
    r.asmDoc.AddSpring(s);
    mgr = r.MassKg("lever") * glm::length(conv::kGravity) * 20.0;
  }
  // The lever's turn about +Y, read off where it stands: its X goes to
  // (cos t, 0, -sin t).
  double TurnIn(const equilibrium::Result& rest) const {
    const glm::dmat4 w = r.WorldIn(rest, "lever");
    return std::atan2(-w[0].z, w[0].x);
  }
};

// The hand: turned by t (down, about +Y) its centre falls 20 sin t, so its
// weight's moment about the axis is m g r cos t, and the spring's
// preload + k (t0 - t). They balance where k (t - t0) - preload = m g r
// cos t; that side grows with t and this one falls on (0, pi/2), so one
// root, by bisection to the last bit.
double HandRest(double k, double t0, double preload, double mgr) {
  const auto f = [&](double t) {
    return k * (t - t0) - preload - mgr * std::cos(t);
  };
  double lo = -std::numbers::pi / 2, hi = std::numbers::pi / 2;
  REQUIRE(f(lo) < 0.0);
  REQUIRE(f(hi) > 0.0);
  for (int i = 0; i < 200; i++) {
    const double mid = 0.5 * (lo + hi);
    (f(mid) < 0.0 ? lo : hi) = mid;
  }
  return 0.5 * (lo + hi);
}

reactions::Solution StaticsAt(Rig& r, const reactions::Request& req) {
  const assembly::AssemblyMass mass =
      assembly::MassProperties(r.asmDoc, r.Parts());
  const reactions::Prepared prep =
      reactions::Prepare(r.asmDoc, r.Parts(), nullptr, req, &mass);
  const reactions::Problem pr = reactions::At(
      prep, [&](uint64_t id) { return r.asmDoc.FindById(id)->Rigid(); });
  return reactions::Solve(pr);
}

} // namespace

TEST_CASE("A lever on a torsion spring rests where k (t - t0) - preload = "
          "m g r cos t, and the hinge passes the spring's moment there",
          "[assembly][spring][equilibrium]") {
  const double deg = std::numbers::pi / 180.0;
  struct Case {
    double k, t0Deg, preload;
  };
  for (const Case c : {Case{100.0, 0.0, 0.0}, Case{150.0, 10.0, 5.0},
                       Case{400.0, -20.0, -12.0}}) {
    INFO("k " << c.k << " N*mm/rad, free " << c.t0Deg << " deg, preload "
              << c.preload << " N*mm");
    TorsionLever lever(c.k, c.t0Deg, c.preload);
    const double t0 = c.t0Deg * deg;
    const double want = HandRest(c.k, t0, c.preload, lever.mgr);
    reactions::Request req;
    req.gravity = true;
    const equilibrium::Result rest = lever.r.Settle(req);
    REQUIRE(rest.coordinates.size() == 1);
    const double got = lever.TurnIn(rest);
    UNSCOPED_INFO("rest: hand " << want << " rad, pipeline " << got
                                << " rad, mgr " << lever.mgr << " N*mm");
    CHECK_THAT(got, WithinAbs(want, 1e-6));
    CHECK_THAT(rest.coordinates.front().value, WithinAbs(want, 1e-6));
    CHECK(std::abs(got - t0) > 0.05); // it moved
    REQUIRE(rest.springs.size() == 1);
    CHECK(rest.springs[0].torsion);
    CHECK_THAT(rest.springs[0].angleRad, WithinAbs(want, 1e-6));
    // The spring's moment holds the weight's.
    CHECK_THAT(rest.springs[0].momentNmm,
               WithinAbs(-lever.mgr * std::cos(want), 1e-4));
    // d(-Q)/dt = k + m g r sin t.
    CHECK_THAT(rest.coordinates.front().stiffness,
               WithinRel(c.k + lever.mgr * std::sin(want), 1e-4));
    CHECK(rest.residual < 1e-8);

    // Left there, the statics agree: held, the hinge holds nothing, and
    // the spring passes k (t0 - t) + preload across it, which is the
    // weight's moment.
    equilibrium::ApplyRest(lever.r.asmDoc, rest);
    lever.r.SolveOk();
    req.hold.push_back({lever.r.mate["hinge"]});
    const reactions::Solution s = StaticsAt(lever.r, req);
    REQUIRE(s.joints.size() == 1);
    CHECK_THAT(s.joints[0].heldMomentNmm.z, WithinAbs(0.0, 1e-4));
    CHECK_THAT(s.joints[0].springMomentNmm.z,
               WithinAbs(c.preload + c.k * (t0 - want), 1e-6));
    CHECK_THAT(s.joints[0].springMomentNmm.z,
               WithinAbs(-lever.mgr * std::cos(want), 1e-4));
  }
}

TEST_CASE("A lever held against a torsion spring: the hinge holds exactly "
          "k (t - t0)",
          "[assembly][spring][reactions]") {
  const double deg = std::numbers::pi / 180.0;
  TorsionLever lever(250.0, -10.0, 0.0);
  // Turned to 35 deg and held there, with no weight.
  for (Mate& m : lever.r.asmDoc.GetMates())
    assembly::SetMateDof(m, MateDof::Rotation, 35.0 * deg);
  lever.r.SolveOk();
  reactions::Request req;
  req.hold.push_back({lever.r.mate["hinge"]});
  const reactions::Solution s = StaticsAt(lever.r, req);
  REQUIRE(s.joints.size() == 1);
  const double dTheta = (35.0 - -10.0) * deg;
  UNSCOPED_INFO("held " << s.joints[0].heldMomentNmm.z << " N*mm, k dtheta "
                        << 250.0 * dTheta << " N*mm");
  CHECK_THAT(s.joints[0].heldMomentNmm.z, WithinAbs(250.0 * dTheta, 1e-9));
  CHECK_THAT(s.joints[0].springMomentNmm.z, WithinAbs(-250.0 * dTheta, 1e-9));
  // Nothing but the two moments about the axis: no force at the hinge.
  CHECK_THAT(glm::length(s.joints[0].forceN), WithinAbs(0.0, 1e-9));
}

// A torsion spring's limits are where it is wound solid or its legs meet
// (docs/assemblies/README.md#torsion-springs): not a stop the rest may lean
// on. A rest past one is refused, naming the spring and the limit, as a
// linear spring's past solid is -- settling at the limit would have the
// spring carry a stop's reaction it was never sized for.
TEST_CASE("A rest that would wind a torsion spring past its limit is refused, "
          "naming the limit",
          "[assembly][spring][equilibrium]") {
  reactions::Request req;
  req.gravity = true;
  SECTION("past its maximum: the weight winds it up") {
    TorsionLever free(100.0, 0.0, 0.0);
    const double want = HandRest(100.0, 0.0, 0.0, free.mgr);
    REQUIRE(want > 0.1);
    const double maxDeg = 0.5 * angles::ToDegrees(want);
    // Inside its limit the rest stands, as without one.
    {
      TorsionLever wide(100.0, 0.0, 0.0);
      wide.r.asmDoc.GetSprings()[0].maxAngleDeg = 2.0 * angles::ToDegrees(want);
      const equilibrium::Result rest = wide.r.Settle(req);
      CHECK_THAT(wide.TurnIn(rest), WithinAbs(want, 1e-6));
    }
    TorsionLever lever(100.0, 0.0, 0.0);
    lever.r.asmDoc.GetSprings()[0].maxAngleDeg = maxDeg;
    CHECK_THROWS_WITH(lever.r.Settle(req),
                      ContainsSubstring("do not hold") &&
                          ContainsSubstring("'Return'") &&
                          ContainsSubstring("wound past its limit") &&
                          ContainsSubstring("its maximum is"));
    // Refused, nothing moved.
    CHECK_THAT(
        static_cast<double>(
            lever.r.asmDoc.FindMateById(lever.r.mate["hinge"])->rotation),
        WithinAbs(0.0, 1e-12));
  }
  SECTION("under its minimum: the spring winds it back") {
    // Free at -40 deg, stiff: the rest is well below where it stands (0).
    const double t0 = -40.0 * std::numbers::pi / 180.0;
    TorsionLever free(400.0, -40.0, 0.0);
    const double want = HandRest(400.0, t0, 0.0, free.mgr);
    REQUIRE(want < -0.1);
    TorsionLever lever(400.0, -40.0, 0.0);
    lever.r.asmDoc.GetSprings()[0].minAngleDeg = 0.5 * angles::ToDegrees(want);
    CHECK_THROWS_WITH(lever.r.Settle(req),
                      ContainsSubstring("do not hold") &&
                          ContainsSubstring("'Return'") &&
                          ContainsSubstring("wound past its limit") &&
                          ContainsSubstring("its minimum is"));
  }
}
