// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Relations with two inputs (docs/assemblies/relations.md
// #relations-with-two-inputs): a sum, driven = cx x + cy y + phase, and a
// table over two inputs, driven = T(x, y). Every check goes through the real
// solve (PropagateRelations, assembly::Solve, a motion study, the statics,
// the rest pose) and reads the mates and placements it left.

#include "TestPaths.h"
#include "core/Angles.h"
#include "core/AssemblySolve.h"
#include "core/Document.h"
#include "core/MateReactions.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"
#include "core/io/Serialization.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;
namespace fs = std::filesystem;

namespace {

Connector Origin(uint64_t occ) {
  Connector c;
  c.occurrenceId = occ;
  c.anchor.origin = true;
  return c;
}

assembly::PartResolver NoParts() {
  static Document empty;
  return [](uint64_t, uint64_t) -> const Document* { return &empty; };
}

// A fixed carrier and occurrences on it, each on its own mate by origin.
struct Rig {
  AssemblyDocument d;
  uint64_t carrier = 0;
  std::map<uint64_t, uint64_t> occOf; // mate -> its moving occurrence
  Rig() {
    Occurrence c;
    c.name = "Carrier";
    c.partId = 1;
    c.fixed = true;
    carrier = d.AddOccurrence(std::move(c));
  }
  uint64_t Add(const char* name, MateType type) {
    Occurrence o;
    o.name = name;
    o.partId = 2;
    const uint64_t occ = d.AddOccurrence(std::move(o));
    Mate m;
    m.type = type;
    m.name = name;
    m.a = Origin(carrier);
    m.b = Origin(occ);
    m.flipped = false;
    const uint64_t id = d.AddMate(std::move(m));
    occOf[id] = occ;
    return id;
  }
  double Val(uint64_t mate, MateDof dof) {
    return assembly::MateDofValue(*d.FindMateById(mate), dof);
  }
  void Set(uint64_t mate, MateDof dof, double v) {
    assembly::SetMateDof(*d.FindMateById(mate), dof, v);
  }
  assembly::SolveReport Drive(uint64_t mate, MateDof dof, double v) {
    Set(mate, dof, v);
    assembly::PropagateRelations(d, mate);
    return assembly::Solve(d, NoParts(), nullptr, {mate, dof, {}});
  }
  const Relation& Rel(uint64_t id) { return *d.FindRelationById(id); }
};

RelationTerm Term(uint64_t mate, MateDof dof, double c = 1.0) {
  RelationTerm t;
  t.mate = mate;
  t.dof = dof;
  t.coefficient = c;
  return t;
}

Relation Sum(RelationTerm x, RelationTerm y, RelationTerm d, double phase) {
  Relation r;
  r.kind = RelationKind::Sum;
  r.ratio = 1.0;
  d.coefficient = -1.0;
  r.terms = {x, y, d};
  r.phase = -phase;
  return r;
}

// The test function: quadratic in each input and rising along both on the
// grid, so the table reproduces it exactly between its points (x in
// degrees, y and the value in mm).
double F(double xDeg, double yMm) {
  return 3.0 + 0.5 * xDeg + 0.2 * yMm + 0.01 * xDeg * yMm +
         0.003 * xDeg * xDeg + 0.02 * yMm * yMm;
}
const std::vector<double> kGx{0.0, 10.0, 25.0, 40.0, 60.0, 90.0};
const std::vector<double> kGy{0.0, 2.0, 5.0, 9.0};

Relation Table(uint64_t x, uint64_t y, uint64_t d) {
  Relation r;
  r.kind = RelationKind::Table2D;
  r.ratio = 1.0;
  r.terms = {Term(x, MateDof::Rotation), Term(y, MateDof::Offset),
             Term(d, MateDof::Offset)};
  r.table2d.x = kGx;
  r.table2d.y = kGy;
  for (double gx : kGx)
    for (double gy : kGy)
      r.table2d.values.push_back(F(gx, gy));
  return r;
}

// A crank X (revolute), a rack Y (slider) and the valve D (slider) a table
// lifts from both.
struct Valve {
  Rig r;
  uint64_t x = 0, y = 0, d = 0, rel = 0;
  Valve() {
    x = r.Add("Camshaft", MateType::Revolute);
    y = r.Add("Rack", MateType::Slider);
    d = r.Add("Valve", MateType::Slider);
    rel = r.d.AddRelation(Table(x, y, d));
  }
};

} // namespace

TEST_CASE("A sum drives (x + y) / 2 exactly over a grid of both inputs",
          "[assembly][relations][two_inputs]") {
  Rig r;
  const uint64_t x = r.Add("Left axle", MateType::Revolute);
  const uint64_t y = r.Add("Right axle", MateType::Revolute);
  const uint64_t d = r.Add("Carrier", MateType::Revolute);
  const uint64_t rel = r.d.AddRelation(Sum(Term(x, MateDof::Rotation, 0.5),
                                           Term(y, MateDof::Rotation, 0.5),
                                           Term(d, MateDof::Rotation), 0.0));
  for (double xv : {-2.0, -0.7, 0.0, 0.4, 1.9, 6.5})
    for (double yv : {-3.1, -0.2, 0.0, 0.9, 2.5}) {
      // y stands where it was put; x is driven.
      r.Set(y, MateDof::Rotation, yv);
      const assembly::SolveReport rep = r.Drive(x, MateDof::Rotation, xv);
      CHECK(rep.erroredMates == 0);
      CHECK(r.Rel(rel).error.empty());
      CHECK_THAT(r.Val(d, MateDof::Rotation),
                 WithinAbs((xv + yv) / 2.0, 1e-12));
      CHECK_THAT(r.Val(y, MateDof::Rotation), WithinAbs(yv, 1e-15));
      // The placement follows the mate, not only the number.
      const Occurrence* o = r.d.FindById(r.occOf[d]);
      const double turned =
          2.0 * std::atan2(double(o->orientation.z), double(o->orientation.w));
      CHECK_THAT(std::remainder(turned - (xv + yv) / 2.0, 2.0 * M_PI),
                 WithinAbs(0.0, 1e-5));
    }
  // y nothing drives: held where it stands, and said.
  CHECK_THAT(r.Rel(rel).held, ContainsSubstring("y (Right axle) held"));

  // Forward only: the driven mate driven alone moves neither input, and the
  // relation says it is not satisfied.
  const double x0 = r.Val(x, MateDof::Rotation),
               y0 = r.Val(y, MateDof::Rotation);
  r.Drive(d, MateDof::Rotation, 5.0);
  CHECK(r.Val(x, MateDof::Rotation) == x0);
  CHECK(r.Val(y, MateDof::Rotation) == y0);
  CHECK_THAT(r.Rel(rel).error, ContainsSubstring("not satisfied"));
}

TEST_CASE("A sum crosses units: a timing offset by a rack",
          "[assembly][relations][two_inputs]") {
  // The pump camshaft's timing: the cam's turn plus 2 degrees per mm of
  // rack, in the solve's radians per mm.
  Rig r;
  const uint64_t cam = r.Add("Cam", MateType::Revolute);
  const uint64_t rack = r.Add("Rack", MateType::Slider);
  const uint64_t timing = r.Add("Timing", MateType::Revolute);
  const double perMm = angles::ToRadians(2.0);
  r.d.AddRelation(Sum(Term(cam, MateDof::Rotation, 1.0),
                      Term(rack, MateDof::Offset, perMm),
                      Term(timing, MateDof::Rotation), 0.1));
  // The rack held by a configuration, the cam driven.
  Configuration& cfg = r.d.AddConfiguration("Full load");
  cfg.mateOverrides = {{rack, std::nullopt, ExprValue(7.5)}};
  REQUIRE(r.d.SetActiveConfiguration(cfg.id));
  r.Drive(cam, MateDof::Rotation, 1.25);
  CHECK_THAT(r.Val(timing, MateDof::Rotation),
             WithinAbs(1.25 + 7.5 * perMm + 0.1, 1e-12));
}

TEST_CASE("A table over two inputs holds at its grid points and between them",
          "[assembly][relations][two_inputs]") {
  Valve v;
  // Every grid point, and every midpoint between neighbours on both axes.
  std::vector<double> xs, ys;
  for (size_t i = 0; i < kGx.size(); i++) {
    xs.push_back(kGx[i]);
    if (i + 1 < kGx.size())
      xs.push_back(0.5 * (kGx[i] + kGx[i + 1]));
  }
  for (size_t j = 0; j < kGy.size(); j++) {
    ys.push_back(kGy[j]);
    if (j + 1 < kGy.size())
      ys.push_back(0.5 * (kGy[j] + kGy[j + 1]));
  }
  for (double xd : xs)
    for (double ym : ys) {
      v.r.Set(v.y, MateDof::Offset, ym);
      const assembly::SolveReport rep =
          v.r.Drive(v.x, MateDof::Rotation, angles::ToRadians(xd));
      INFO("x " << xd << " deg, y " << ym << " mm");
      CHECK(rep.erroredMates == 0);
      CHECK(v.r.Rel(v.rel).error.empty());
      CHECK_THAT(v.r.Val(v.d, MateDof::Offset), WithinAbs(F(xd, ym), 1e-9));
      // The valve stands there: a slider moves its part along Z.
      CHECK_THAT(v.r.d.FindById(v.r.occOf[v.d])->position.z,
                 WithinAbs(F(xd, ym), 1e-4));
    }
  // Partial derivatives, in the solve's units, against the closed form.
  double dx = 0.0, dy = 0.0;
  Table2DValue(v.r.Rel(v.rel).table2d, true, false, false,
               angles::ToRadians(33.0), 4.0, &dx, &dy);
  CHECK_THAT(
      dx, WithinRel((0.5 + 0.01 * 4.0 + 0.006 * 33.0) * angles::ToDegrees(1.0),
                    1e-8));
  CHECK_THAT(dy, WithinRel(0.2 + 0.01 * 33.0 + 0.04 * 4.0, 1e-12));

  // A valve shut over a dwell and lifting after it: between two zeros the
  // curve stays on its seat (limited tangents), never dipping below it.
  Relation::Table2D dwell;
  dwell.x = {0, 10, 20, 30, 40, 50, 60};
  dwell.y = {0, 5};
  for (double lift : {0.0, 0.0, 0.0, 0.4, 1.5, 1.5, 0.2})
    for (double gy : dwell.y)
      dwell.values.push_back(lift * (1.0 + 0.1 * gy));
  double least = 1.0, most = 0.0;
  for (double xd = 0.0; xd <= 60.0; xd += 0.25) {
    const double val =
        Table2DValue(dwell, true, false, false, angles::ToRadians(xd), 2.5);
    if (xd <= 20.0)
      least = std::min(least, val);
    most = std::max(most, val);
  }
  CHECK(least == 0.0);
  CHECK(most <= 1.5 * 1.25 + 1e-12);

  // Outside the grid the table says nothing: the relation's error, naming
  // the input and the range, and the valve is left where it was.
  const double before = v.r.Val(v.d, MateDof::Offset);
  v.r.Set(v.y, MateDof::Offset, 12.0);
  v.r.Drive(v.x, MateDof::Rotation, angles::ToRadians(30.0));
  CHECK_THAT(v.r.Rel(v.rel).error,
             ContainsSubstring("input y (mate " + std::to_string(v.y) +
                               ") stands at 12 mm, outside the table's 0..9"));
  CHECK(v.r.Val(v.d, MateDof::Offset) == before);
}

TEST_CASE("A periodic input wraps a turn",
          "[assembly][relations][two_inputs]") {
  Valve v;
  Relation& t = *v.r.d.FindRelationById(v.rel);
  // One turn of x in 30-degree steps, a lobe in x and a ramp in y.
  t.table2d.x.clear();
  t.table2d.values.clear();
  for (int k = 0; k < 12; k++)
    t.table2d.x.push_back(30.0 * k);
  for (double gx : t.table2d.x)
    for (double gy : kGy)
      t.table2d.values.push_back(std::sin(angles::ToRadians(gx)) + 0.1 * gy);
  t.table2d.periodicX = true;
  REQUIRE(Table2DError(t.table2d).empty());
  v.r.Set(v.y, MateDof::Offset, 4.0);
  v.r.Drive(v.x, MateDof::Rotation, angles::ToRadians(47.0));
  const double once = v.r.Val(v.d, MateDof::Offset);
  v.r.Drive(v.x, MateDof::Rotation, angles::ToRadians(47.0 + 720.0));
  CHECK_THAT(v.r.Val(v.d, MateDof::Offset), WithinAbs(once, 1e-12));
  v.r.Drive(v.x, MateDof::Rotation, angles::ToRadians(47.0 - 360.0));
  CHECK_THAT(v.r.Val(v.d, MateDof::Offset), WithinAbs(once, 1e-12));
  // Across the seam (345 -> 15 degrees) the value is smooth: a three-point
  // tangent sees the points either side of 0.
  v.r.Drive(v.x, MateDof::Rotation, angles::ToRadians(359.0));
  const double a = v.r.Val(v.d, MateDof::Offset);
  v.r.Drive(v.x, MateDof::Rotation, angles::ToRadians(361.0));
  const double b = v.r.Val(v.d, MateDof::Offset);
  CHECK_THAT(b - a, WithinAbs(2.0 * std::cos(0.0) * M_PI / 180.0, 2e-3));
  CHECK(v.r.Rel(v.rel).error.empty());
}

TEST_CASE("The walk reaches a table's input through its own chain before the "
          "table reads it",
          "[assembly][relations][two_inputs]") {
  // The rack is driven by a governor through a linear relation added AFTER
  // the table, and the valve drives a gauge through a gear added between
  // them. Reached in list order, the gauge's gear would seed the valve from
  // its stale value and the table would read the rack before the governor
  // moved it.
  Valve v;
  const uint64_t gauge = v.r.Add("Gauge", MateType::Slider);
  Relation follow;
  follow.kind = RelationKind::Linear;
  follow.mateA = v.d;
  follow.mateB = gauge;
  follow.dofA = follow.dofB = MateDof::Offset;
  follow.ratio = 2.0;
  const uint64_t gaugeRel = v.r.d.AddRelation(follow);
  const uint64_t governor = v.r.Add("Governor", MateType::Slider);
  Relation rackRel;
  rackRel.kind = RelationKind::Linear;
  rackRel.mateA = governor;
  rackRel.mateB = v.y;
  rackRel.dofA = rackRel.dofB = MateDof::Offset;
  rackRel.ratio = 0.5;
  v.r.d.AddRelation(rackRel);
  v.r.Set(governor, MateDof::Offset, 8.0); // the rack should stand at 4
  v.r.Set(v.y, MateDof::Offset, 0.0);      // ...and stands at 0, stale
  v.r.Set(v.d, MateDof::Offset, -50.0);
  v.r.Drive(v.x, MateDof::Rotation, angles::ToRadians(20.0));
  CHECK_THAT(v.r.Val(v.y, MateDof::Offset), WithinAbs(4.0, 1e-12));
  CHECK_THAT(v.r.Val(v.d, MateDof::Offset), WithinAbs(F(20.0, 4.0), 1e-9));
  CHECK_THAT(v.r.Val(gauge, MateDof::Offset),
             WithinAbs(2.0 * F(20.0, 4.0), 1e-9));
  for (const Relation& rel : v.r.d.GetRelations())
    CHECK(rel.error.empty());
  CHECK(v.r.Rel(v.rel).held.empty()); // the rack was driven, not held
  CHECK(v.r.Rel(gaugeRel).held.empty());

  // An unprompted solve (load, solve_assembly) orders them the same way.
  v.r.Set(v.y, MateDof::Offset, 0.0);
  v.r.Set(governor, MateDof::Offset, 6.0);
  assembly::Solve(v.r.d, NoParts());
  CHECK_THAT(v.r.Val(v.y, MateDof::Offset), WithinAbs(3.0, 1e-12));
  CHECK_THAT(v.r.Val(v.d, MateDof::Offset), WithinAbs(F(20.0, 3.0), 1e-9));
  CHECK_THAT(v.r.Val(gauge, MateDof::Offset),
             WithinAbs(2.0 * F(20.0, 3.0), 1e-9));
}

TEST_CASE("A loop of drives through a two-input relation is refused, naming "
          "it",
          "[assembly][relations][two_inputs]") {
  Valve v;
  // The valve's lift turning the camshaft back through a rack: a loop.
  Relation back;
  back.kind = RelationKind::Rack;
  back.mateA = v.x;
  back.mateB = v.d;
  back.dofA = MateDof::Rotation;
  back.dofB = MateDof::Offset;
  back.ratio = 5.0;
  const uint64_t backId = v.r.d.AddRelation(back);
  const std::string why = assembly::DriveCycle(v.r.d, v.r.Rel(v.rel));
  CHECK_THAT(why, ContainsSubstring("this table_2d would drive its own input"));
  CHECK_THAT(why, ContainsSubstring("relation " + std::to_string(v.rel) +
                                    " (table_2d) moves mate " +
                                    std::to_string(v.d) + "'s offset"));
  CHECK_THAT(why, ContainsSubstring("then relation " + std::to_string(backId) +
                                    " (rack) moves mate " +
                                    std::to_string(v.x) + "'s rotation"));
  CHECK_THAT(why, ContainsSubstring("its input x"));
  // The solve reports it on the relation and applies nothing of it.
  v.r.Drive(v.x, MateDof::Rotation, 0.3);
  CHECK_THAT(v.r.Rel(v.rel).error, ContainsSubstring("loop of drives"));
  // A relation that is not part of the loop is no loop.
  v.r.d.RemoveRelation(backId);
  CHECK(assembly::DriveCycle(v.r.d, v.r.Rel(v.rel)).empty());
}

TEST_CASE("A two-input relation refuses what it cannot be, naming what would "
          "do",
          "[assembly][relations][two_inputs]") {
  Valve v;
  const Relation good = v.r.Rel(v.rel);
  CHECK(assembly::RelationProblem(v.r.d, good).empty());
  const auto problem = [&](auto edit) {
    Relation r = good;
    edit(r);
    return assembly::RelationProblem(v.r.d, r);
  };
  // An unknown input.
  CHECK_THAT(problem([](Relation& r) { r.terms[1].mate = 999; }),
             ContainsSubstring("y: "));
  // An input mate of the wrong kind: a slider has no turn, a fastened mate
  // neither.
  CHECK_THAT(problem([&](Relation& r) { r.terms[0].mate = v.y; }),
             ContainsSubstring("has no rotation for the x"));
  const uint64_t bolted = v.r.Add("Bolted", MateType::Fastened);
  CHECK_THAT(problem([&](Relation& r) { r.terms[1].mate = bolted; }),
             ContainsSubstring("has no slide for the y"));
  // Both inputs the same DOF.
  CHECK_THAT(problem([&](Relation& r) { r.terms[1] = r.terms[0]; }),
             ContainsSubstring("is both the x and the y"));
  // A table of the wrong shape.
  CHECK_THAT(problem([](Relation& r) { r.table2d.values.pop_back(); }),
             ContainsSubstring("23 values where its grids ask for 6 x 4"));
  CHECK_THAT(problem([](Relation& r) { r.table2d.y = {0.0, 2.0, 2.0, 9.0}; }),
             ContainsSubstring("point 3 does not"));
  CHECK_THAT(problem([](Relation& r) { r.table2d.x = {5.0}; }),
             ContainsSubstring("at least two points"));
  // Periodic: one turn, and only on a turning input.
  CHECK_THAT(problem([](Relation& r) {
               r.table2d.periodicX = true;
               r.table2d.x.back() = 360.0;
             }),
             ContainsSubstring("0 <= deg < 360"));
  CHECK_THAT(problem([](Relation& r) { r.table2d.periodicY = true; }),
             ContainsSubstring("that input slides"));
  // A sum's input that counts for nothing.
  const Relation sum =
      Sum(Term(v.x, MateDof::Rotation, 0.0), Term(v.y, MateDof::Offset, 1.0),
          Term(v.d, MateDof::Offset), 0.0);
  CHECK_THAT(assembly::RelationProblem(v.r.d, sum),
             ContainsSubstring("ratio is zero"));
  // An inner mate of a flexible placement is not built for these.
  CHECK_THAT(problem([](Relation& r) { r.terms[0].path = {7}; }),
             ContainsSubstring("not built for it"));
}

TEST_CASE("A table inside a mate loop is a row, and solves to the tree's "
          "answer",
          "[assembly][relations][two_inputs][loops]") {
  Valve tree;
  tree.r.Set(tree.y, MateDof::Offset, 3.0);
  tree.r.Drive(tree.x, MateDof::Rotation, angles::ToRadians(52.0));
  Valve looped;
  // A second guide on the valve closes a loop through the carrier.
  Mate guide;
  guide.type = MateType::Slider;
  guide.a = Origin(looped.r.carrier);
  guide.b = Origin(looped.r.occOf[looped.d]);
  guide.flipped = false;
  looped.r.d.AddMate(guide);
  looped.r.Set(looped.y, MateDof::Offset, 3.0);
  const assembly::SolveReport rep =
      looped.r.Drive(looped.x, MateDof::Rotation, angles::ToRadians(52.0));
  CHECK(rep.loopMates >= 1);
  CHECK(rep.loopsClosed);
  CHECK_THAT(looped.r.Val(looped.d, MateDof::Offset),
             WithinAbs(tree.r.Val(tree.d, MateDof::Offset), 1e-6));
  CHECK_THAT(looped.r.Val(looped.d, MateDof::Offset),
             WithinAbs(F(52.0, 3.0), 1e-6));
  CHECK(looped.r.Rel(looped.rel).error.empty());

  // The row alone: the loop solver closes driven - T(x, y) from a seed off
  // the table.
  assembly::LoopProblem p;
  const auto Slide = [](uint64_t id, uint64_t a, uint64_t b, double seed) {
    assembly::LoopMate m;
    m.id = id;
    m.type = MateType::Slider;
    m.aOcc = a;
    m.bOcc = b;
    m.fa = m.fb = glm::dmat4(1.0);
    m.flipped = false;
    m.offset = seed;
    return m;
  };
  assembly::LoopMate turn = Slide(1, 10, 20, 0.0);
  turn.type = MateType::Revolute;
  turn.rotation = angles::ToRadians(52.0);
  p.mates = {turn, Slide(2, 10, 30, 3.0), Slide(3, 10, 40, 0.0),
             Slide(4, 10, 40, 0.0)};
  p.tree = {{0, 10, 20, false}, {1, 10, 30, false}, {2, 10, 40, false}};
  p.cut = {3};
  p.anchor.emplace_back(10, glm::dmat4(1.0));
  p.pinned = {{0, MateDof::Rotation, angles::ToRadians(52.0)},
              {1, MateDof::Offset, 3.0}};
  assembly::LoopRelation lr;
  lr.terms = {{0, MateDof::Rotation, 1.0},
              {1, MateDof::Offset, 1.0},
              {2, MateDof::Offset, 1.0}};
  const Relation::Table2D table = looped.r.Rel(looped.rel).table2d;
  lr.value2 = [table](double x, double y) {
    return Table2DValue(table, true, false, false, x, y);
  };
  p.relations.push_back(lr);
  const assembly::LoopSolution s = assembly::SolveLoops(p);
  REQUIRE(s.unavailable.empty());
  CHECK(s.converged);
  CHECK(s.dof == 0);
  // Alone, the loop solve stops at its closure tolerance (1e-3 mm); in the
  // assembly above the table then sets the valve exactly.
  CHECK_THAT(s.solved[2].offset, WithinAbs(F(52.0, 3.0), 1e-3));
}

TEST_CASE("A rack held at the table's end inside a loop is on the table, not "
          "past it",
          "[assembly][relations][two_inputs][loops]") {
  // The OM615's injection pump: its rack held at full load, the grid's last
  // point, by a configuration, and the valve's table a row of the engine's
  // loop solve. The hold is a row there too, so the rack came back a few
  // ulps past 15 mm wherever the table's slope along it was not zero, and
  // the relation said its input stood outside the table.
  Valve v;
  Mate guide; // a second guide on the valve closes a loop
  guide.type = MateType::Slider;
  guide.a = Origin(v.r.carrier);
  guide.b = Origin(v.r.occOf[v.d]);
  guide.flipped = false;
  v.r.d.AddMate(guide);
  Configuration& full = v.r.d.AddConfiguration("Full load");
  MateOverride hold;
  hold.mate = v.y;
  hold.offset = kGy.back();
  full.mateOverrides.push_back(hold);
  const uint64_t fullId = full.id;
  REQUIRE(v.r.d.SetActiveConfiguration(fullId));
  for (double xd : {5.0, 17.0, 33.0, 52.0, 75.0}) {
    INFO("x " << xd << " deg");
    const assembly::SolveReport rep =
        v.r.Drive(v.x, MateDof::Rotation, angles::ToRadians(xd));
    CHECK(rep.loopsClosed);
    CHECK(rep.erroredMates == 0);
    CHECK(v.r.Rel(v.rel).error.empty());
    // To the loop's closure, as the relation's own check reads it.
    CHECK_THAT(v.r.Val(v.d, MateDof::Offset),
               WithinAbs(F(xd, kGy.back()), 1e-4));
  }
  // At the ends to the last digits, on the table; a step past, outside.
  const Relation::Table2D& t = v.r.Rel(v.rel).table2d;
  int outside = 0;
  const double atEnd =
      Table2DValue(t, true, false, false, angles::ToRadians(30.0), 9.0 + 1e-11,
                   nullptr, nullptr, &outside);
  CHECK(outside == 0);
  CHECK(atEnd ==
        Table2DValue(t, true, false, false, angles::ToRadians(30.0), 9.0));
  Table2DValue(t, true, false, false, angles::ToRadians(30.0), -1e-11, nullptr,
               nullptr, &outside);
  CHECK(outside == 0);
  Table2DValue(t, true, false, false, angles::ToRadians(30.0), 9.001, nullptr,
               nullptr, &outside);
  CHECK(outside == 2);
}

TEST_CASE("A motion study turns the camshaft and the valve follows the table "
          "at the rack it holds",
          "[assembly][relations][two_inputs][motion]") {
  Valve v;
  assembly::Solve(v.r.d, NoParts());
  MotionStudy study;
  study.name = "camshaft";
  study.driverMate = v.x;
  study.from = 0.0;
  study.to = angles::ToRadians(80.0);
  study.samples = 17;
  study.checkClash = false;
  for (double rack : {0.0, 3.5, 9.0}) {
    study.holds = {{v.y, {}, MateDof::Offset, rack}};
    const motion::Result res = motion::Run(v.r.d, NoParts(), nullptr, study);
    REQUIRE(res.error.empty());
    REQUIRE(res.samples.size() == 17);
    for (const motion::Sample& s : res.samples) {
      CHECK(s.solved);
      bool seen = false;
      for (const motion::Sample::MateValue& mv : s.mates)
        if (mv.mate == v.d) {
          seen = true;
          CHECK_THAT(mv.offset,
                     WithinAbs(F(angles::ToDegrees(s.value), rack), 1e-9));
        }
      CHECK(seen);
    }
  }
}

TEST_CASE("A reaction case carries a load on the valve to both inputs by the "
          "table's partial derivatives",
          "[assembly][relations][two_inputs][reactions]") {
  // 40 N on the valve along its slide. Held, the camshaft takes F dT/dx and
  // the rack F dT/dy -- virtual work, checked against the driven value's
  // differences between neighbouring samples of two motion studies.
  Valve v;
  const double xDeg = 35.0, yMm = 4.0;
  v.r.Set(v.y, MateDof::Offset, yMm);
  v.r.Drive(v.x, MateDof::Rotation, angles::ToRadians(xDeg));
  REQUIRE(v.r.Rel(v.rel).error.empty());
  const double force = 40.0;
  reactions::Request req;
  reactions::LoadSpec l;
  l.occurrence = v.r.occOf[v.d];
  l.pointMm = glm::dvec3(v.r.d.FindById(l.occurrence)->Rigid()[3]);
  l.forceN = {0.0, 0.0, force};
  req.loads.push_back(l);
  req.hold.push_back({v.x});
  req.hold.push_back({v.y});
  const reactions::Prepared prep =
      reactions::Prepare(v.r.d, NoParts(), nullptr, req, nullptr);

  // The driven value's slope from the samples either side.
  const auto slope = [&](uint64_t driver, MateDof dof, double at, double h,
                         uint64_t other, MateDof otherDof, double otherAt,
                         motion::Sample* mid) {
    MotionStudy st;
    st.name = "slope";
    st.driverMate = driver;
    st.driverDof = dof;
    st.from = at - h;
    st.to = at + h;
    st.samples = 3;
    st.checkClash = false;
    st.holds = {{other, {}, otherDof, otherAt}};
    const motion::Result res = motion::Run(v.r.d, NoParts(), nullptr, st);
    REQUIRE(res.error.empty());
    REQUIRE(res.samples.size() == 3);
    const auto dAt = [&](const motion::Sample& s) {
      for (const motion::Sample::MateValue& mv : s.mates)
        if (mv.mate == v.d)
          return mv.offset;
      FAIL("the valve did not move");
      return 0.0;
    };
    *mid = res.samples[1];
    return (dAt(res.samples[2]) - dAt(res.samples[0])) / (2.0 * h);
  };
  motion::Sample sx, sy;
  // F is quadratic in each input, so a central difference is its slope.
  const double dTdx =
      slope(v.x, MateDof::Rotation, angles::ToRadians(xDeg),
            angles::ToRadians(2.0), v.y, MateDof::Offset, yMm, &sx);
  const double dTdy = slope(v.y, MateDof::Offset, yMm, 0.5, v.x,
                            MateDof::Rotation, angles::ToRadians(xDeg), &sy);
  CHECK_THAT(dTdx, WithinRel((0.5 + 0.01 * yMm + 0.006 * xDeg) *
                                 angles::ToDegrees(1.0),
                             1e-9));
  CHECK_THAT(dTdy, WithinRel(0.2 + 0.01 * xDeg + 0.04 * yMm, 1e-9));

  // The case at the middle sample of the camshaft's study.
  std::map<uint64_t, glm::dmat4> worlds(sx.worlds.begin(), sx.worlds.end());
  const reactions::Problem pr = reactions::At(
      prep, [&](uint64_t id) { return worlds.at(id); },
      reactions::SampleMateValues(sx));
  const reactions::Solution s = reactions::Solve(pr);
  const reactions::JointReaction* jx = nullptr;
  const reactions::JointReaction* jy = nullptr;
  for (size_t k = 0; k < pr.joints.size(); k++) {
    if (pr.joints[k].mate == v.x)
      jx = &s.joints[k];
    if (pr.joints[k].mate == v.y)
      jy = &s.joints[k];
  }
  REQUIRE(jx != nullptr);
  REQUIRE(jy != nullptr);
  INFO("held " << jx->heldMomentNmm.z << " N mm, " << jy->heldForceN.z
               << " N; slopes " << dTdx << ", " << dTdy);
  CHECK_THAT(std::abs(jx->heldMomentNmm.z), WithinRel(force * dTdx, 1e-6));
  CHECK_THAT(std::abs(jy->heldForceN.z), WithinRel(force * dTdy, 1e-6));
  // Both hold against the load the same way round: their ratio is the
  // slopes'.
  CHECK_THAT(jx->heldMomentNmm.z / jy->heldForceN.z,
             WithinRel(dTdx / dTdy, 1e-6));
}

TEST_CASE("Two-input relations round-trip, and the v301 golden drives",
          "[assembly][relations][two_inputs][golden]") {
  Valve v;
  v.r.d.FindRelationById(v.rel)->table2d.periodicX = false;
  const uint64_t timing = v.r.Add("Timing", MateType::Revolute);
  const uint64_t sumId =
      v.r.d.AddRelation(Sum(Term(v.x, MateDof::Rotation, 1.0),
                            Term(v.y, MateDof::Offset, angles::ToRadians(2.0)),
                            Term(timing, MateDof::Rotation), 0.1));
  const fs::path tmp = fs::temp_directory_path() / "two_input_rt.json";
  REQUIRE(DocumentIO::SaveAssembly(v.r.d, tmp.string()).has_value());
  auto back = DocumentIO::LoadAssembly(tmp.string());
  REQUIRE(back.has_value());
  const Relation* t = (*back)->FindRelationById(v.rel);
  const Relation* s = (*back)->FindRelationById(sumId);
  REQUIRE(t != nullptr);
  REQUIRE(s != nullptr);
  CHECK(t->kind == RelationKind::Table2D);
  CHECK(t->table2d.x == kGx);
  CHECK(t->table2d.y == kGy);
  CHECK(t->table2d.values == v.r.Rel(v.rel).table2d.values);
  CHECK(s->kind == RelationKind::Sum);
  CHECK(s->terms.size() == 3);
  CHECK_THAT(s->phase, WithinAbs(-0.1, 1e-15));
  fs::remove(tmp);

  // Refused, not repaired: a row of the wrong length, a table on a sum.
  nlohmann::json j = DocumentIO::RelationToJson(v.r.Rel(v.rel));
  j["table_2d"]["values"][2].erase(0);
  CHECK_THROWS_WITH(DocumentIO::RelationFromJson(j),
                    ContainsSubstring("one entry per y point"));
  nlohmann::json js = DocumentIO::RelationToJson(*s);
  js["table_2d"] = j["table_2d"];
  CHECK_THROWS_WITH(DocumentIO::RelationFromJson(js),
                    ContainsSubstring("table_2d is a table_2d relation's"));

  // The golden: the valve on its camshaft and rack, and the timing sum.
  const fs::path dir = fs::path(TestSourceDir()) / "tests/golden/assembly";
  fs::path golden;
  for (const auto& e : fs::directory_iterator(dir))
    if (e.path().filename().string().ends_with("-two-input-relations.json"))
      golden = e.path();
  REQUIRE(!golden.empty());
  fs::path expectPath = golden;
  expectPath.replace_extension(".expect.json");
  nlohmann::json expect;
  std::ifstream(expectPath) >> expect;
  auto g = DocumentIO::LoadAssembly(golden.string());
  REQUIRE(g.has_value());
  assembly::Solve(**g, NoParts());
  std::vector<std::string> kinds;
  for (const Relation& r : (*g)->GetRelations()) {
    CHECK(r.error.empty());
    kinds.push_back(DocumentIO::RelationKindToString(r.kind));
  }
  CHECK(kinds == expect.at("relation_kinds").get<std::vector<std::string>>());
  for (const nlohmann::json& m : expect.at("mates"))
    CHECK_THAT(assembly::MateDofValue(
                   *(*g)->FindMateById(m.at(0).get<uint64_t>()),
                   DocumentIO::MateDofFromString(m.at(1).get<std::string>())),
               WithinAbs(m.at(2).get<double>(), 1e-9));
}
