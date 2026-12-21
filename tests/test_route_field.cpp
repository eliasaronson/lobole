// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// A flexible route keeps clear of what is around it
// (docs/assemblies/routing.md#clearance): the field its solve is measured
// and steered against, the run built clear of a block it bows into blind,
// the run left as it was where it already clears, the failing row where no
// clear run is within reach, and the same answer however often, on however
// many threads, and from leaves in any order.

#include "cad/CADKernel.h"
#include "core/AssemblySolve.h"
#include "core/Document.h"
#include "core/InputHash.h"
#include "core/MeshCollide.h"
#include "core/Occurrence.h"
#include "core/RouteAsked.h"
#include "core/RouteField.h"
#include "core/RouteSolve.h"
#include "core/features/FrameFeature.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <cmath>
#include <memory>
#include <random>
#include <thread>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;

namespace {

void AddFrame(Document& d, const std::string& name, glm::dvec3 o,
              glm::dvec3 z) {
  auto f = std::make_unique<FrameFeature>(name, FrameKind::Explicit);
  for (int i = 0; i < 3; i++)
    f->origin[i] = o[i];
  f->zAxis = glm::normalize(z);
  f->xAxis =
      std::abs(f->zAxis.z) < 0.9 ? glm::dvec3(0, 0, 1) : glm::dvec3(1, 0, 0);
  d.AddFeature(std::move(f));
}

// Two ports on one part and a block on another, each placed at the origin.
struct Scene {
  std::unique_ptr<Document> ports = std::make_unique<Document>();
  std::unique_ptr<Document> block = std::make_unique<Document>();
  AssemblyDocument a;
  uint64_t pOcc = 0, bOcc = 0;
  Route r;
  std::optional<route::Section> sec;

  Scene(glm::dvec3 pa, glm::dvec3 za, glm::dvec3 pb, glm::dvec3 zb) {
    AddFrame(*ports, "a", pa, za);
    AddFrame(*ports, "b", pb, zb);
    ports->Regenerate();
    Occurrence po;
    po.name = "Ports";
    po.partId = 1;
    po.fixed = true;
    pOcc = a.AddOccurrence(po);
    Occurrence bo;
    bo.name = "Block";
    bo.partId = 2;
    bo.fixed = true;
    bOcc = a.AddOccurrence(bo);
    r.id = 9;
    r.name = "Hose";
    r.kind = RouteKind::Hose;
    r.section.odMm = 10.0;
    r.section.wallMm = 2.0;
    r.section.minBendRadiusMm = 30.0;
    RouteNode n1;
    n1.id = 1;
    n1.kind = RouteNodeKind::Stop;
    n1.at.occurrenceId = pOcc;
    n1.at.anchor.frameId = ports->GetFeature(0)->GetId();
    RouteNode n2 = n1;
    n2.id = 2;
    n2.at.anchor.frameId = ports->GetFeature(1)->GetId();
    r.nodes = {n1, n2};
    std::string why;
    sec = route::ResolveSection(r, {}, &why);
  }
  // The block: a box from `lo`, `size` along X, Y, Z.
  void SetBlock(glm::dvec3 lo, glm::dvec3 size) {
    block = std::make_unique<Document>();
    block->AddFeature(
        std::make_unique<BoxFeature>("Block", lo, size.x, size.y, size.z));
    block->Regenerate();
  }
  assembly::PartResolver Parts() {
    return [this](uint64_t id, uint64_t) -> const Document* {
      return id == 1 ? ports.get() : id == 2 ? block.get() : nullptr;
    };
  }
  route::Resolution Res() {
    return route::Resolve(a, r, *sec, Parts(), nullptr);
  }
  std::shared_ptr<const route::Field> Field() {
    const route::Leaves leaves(a, Parts(), nullptr);
    REQUIRE(leaves.Error().empty());
    route::Box all;
    all.Add(glm::dvec3(-1e5));
    all.Add(glm::dvec3(1e5));
    return leaves.Take(route::Reach{{all}});
  }
  std::shared_ptr<const route::Solved> Build(const route::Field* f) {
    std::string why;
    const route::Resolution res = Res();
    REQUIRE(res.error.empty());
    auto s = route::Build(r, *sec, res, &why, f);
    INFO(why);
    REQUIRE(s);
    return s;
  }
};

const route::Check* Row(const route::Solved& s, const std::string& name) {
  for (const route::Check& c : s.checks)
    if (c.name == name)
      return &c;
  return nullptr;
}

uint64_t RunHash(const route::Solved& s) {
  inputhash::Hasher h;
  for (const auto* v : {&s.hermitePoints, &s.hermiteTangents})
    for (const glm::dvec3& p : *v) {
      h.F64(p.x);
      h.F64(p.y);
      h.F64(p.z);
    }
  h.F64(s.lengthMm);
  return h.Digest();
}

double TopY(const route::Solved& s) {
  double y = -1e300;
  for (const glm::dvec3& p : s.samples)
    y = std::max(y, p.y);
  return y;
}

// The arch: two ports 200 apart, both pointing +Y, so the run rises out of
// one and comes down into the other. With 5 % slack it rises higher than
// taut; a block is set over it, its underside between the two, so the run
// taut clears it by more than the clearance and the run slack does not.
struct Arch : Scene {
  double tautTop = 0.0, slackTop = 0.0;
  Arch() : Scene({0, 0, 0}, {0, 1, 0}, {200, 0, 0}, {0, 1, 0}) {
    SetBlock({-1000, 5000, -10}, {10, 10, 10}); // out of the way
    r.slackPct = 0.0;
    tautTop = TopY(*Build(nullptr));
    r.slackPct = 5.0;
    slackTop = TopY(*Build(nullptr));
    r.clearanceMm = 5.0;
    // the tube's surface: the centreline plus 5
    const double under = 5.0 + 5.0 + tautTop + 0.5 * (slackTop - tautTop);
    SetBlock({40, under, -40}, {120, 30, 80});
  }
};

} // namespace

TEST_CASE("Mesh::ClosestTo finds DistanceTo's point, inside and out",
          "[route][collide]") {
  for (const CADShape& shape :
       {CADKernel::Instance().CreateSphere({0, 0, 0}, 20.0),
        CADKernel::Instance().CreateBox(glm::dvec3(-10, -15, -20),
                                        glm::dvec3(10, 15, 20))}) {
    const auto mesh = collide::Mesh::Build(shape);
    REQUIRE(mesh);
    for (const glm::dvec3 p : {glm::dvec3(40, 3, -2), glm::dvec3(2, 1, 3),
                               glm::dvec3(-5, 25, 1), glm::dvec3(0, 0, 0)}) {
      const double d = mesh->DistanceTo(p);
      const collide::Mesh::PointHit c = mesh->ClosestTo(p);
      REQUIRE(c.found);
      CHECK_THAT(c.distance, WithinAbs(d, 1e-9));
      CHECK_THAT(glm::length(c.point - p), WithinAbs(d, 1e-9));
      // below the distance there is nothing nearer
      CHECK_FALSE(mesh->ClosestTo(p, d * 0.99).found);
    }
  }
}

// DistanceTo within a bound answers from a mesh's grid of cells, its tree
// walked with each node's box measured once, and a triangle whose plane
// alone is further than the best skipped; Contains, once the grid is made,
// counts the triangles of the cells its rays pass. None of it may change
// an answer: the least of the same triangles, bit for bit, against
// ClosestTo's plain walk of the tree, and the same inside or out as the
// tree's ray count -- on long slivers (thin tubes turned off the axes: the
// frame's are what the grid is for), a sphere, and a box.
TEST_CASE("DistanceTo within a bound is the plain walk's least, bit for bit",
          "[route][collide]") {
  // a frame of thin tubes, each turned off the axes
  std::vector<CADShape> tubes;
  for (int i = 0; i < 6; i++) {
    CADShape t = CADKernel::Instance().CreateCylinder(
        glm::dvec3(40.0 * i, 0, 0), glm::dvec3(0, 0, 1), 6.0, 600.0);
    t.RotateAbout(glm::dvec3(40.0 * i, 0, 0),
                  glm::normalize(glm::dvec3(1, -1 + 0.3 * i, 0.3)),
                  0.5 + 0.15 * i);
    tubes.push_back(t);
  }
  const std::vector<std::shared_ptr<const collide::Mesh>> meshes = {
      collide::Mesh::Build(CADShape::CompoundOf(tubes), 0.02),
      collide::Mesh::Build(
          CADKernel::Instance().CreateSphere({10, -5, 3}, 40.0), 0.05),
      collide::Mesh::Build(CADKernel::Instance().CreateBox(
          glm::dvec3(-10, -15, -20), glm::dvec3(10, 15, 20)))};
  // the first two are large enough to have a grid
  REQUIRE(meshes[0]->TriangleCount() >= 512);
  REQUIRE(meshes[1]->TriangleCount() >= 512);
  std::mt19937_64 rng(11);
  size_t compared = 0, within = 0, insides = 0;
  for (const auto& mesh : meshes) {
    const glm::dvec3 lo = mesh->Min() - 40.0, hi = mesh->Max() + 40.0;
    std::uniform_real_distribution<double> ux(lo.x, hi.x), uy(lo.y, hi.y),
        uz(lo.z, hi.z);
    std::vector<glm::dvec3> points;
    for (int i = 0; i < 1500; i++)
      points.emplace_back(ux(rng), uy(rng), uz(rng));
    // and points on the mesh's box's middle lines, where rays graze
    for (int i = 0; i <= 40; i++) {
      const glm::dvec3 m = 0.5 * (mesh->Min() + mesh->Max());
      points.push_back(m + (mesh->Max() - mesh->Min()) *
                               glm::dvec3(i / 40.0 - 0.5, 0.0, 0.0));
    }
    // inside or out by the tree, before any bounded query made the grid
    std::vector<char> treeInside;
    for (const glm::dvec3& p : points)
      treeInside.push_back(mesh->Contains(p) ? 1 : 0);
    for (const glm::dvec3& p : points) {
      const collide::Mesh::PointHit plain = mesh->ClosestTo(p);
      REQUIRE(plain.found);
      for (const double below : {0.5, 3.0, 11.0, 25.0, 70.0}) {
        const double d = mesh->DistanceTo(p, below);
        compared++;
        if (plain.distance < below) {
          within++;
          CHECK(d == plain.distance); // the same bits
        } else {
          CHECK(std::isinf(d));
        }
      }
      CHECK(mesh->DistanceTo(p) == plain.distance);
    }
    // and by the grid the queries made
    for (size_t i = 0; i < points.size(); i++) {
      CHECK((mesh->Contains(points[i]) ? 1 : 0) == treeInside[i]);
      insides += treeInside[i];
    }
  }
  // enough of them found something within the bound, or were inside, to
  // mean it
  CHECK(within > compared / 10);
  CHECK(insides > 40);
}

TEST_CASE("A hose that bows into a block with slack is built clear of it",
          "[route]") {
  Arch s;
  REQUIRE(s.slackTop > s.tautTop + 2.0);
  const auto field = s.Field();
  // blind: into the block's clearance, which the field measures
  const auto blind = s.Build(nullptr);
  REQUIRE(Row(*blind, "clearance"));
  CHECK(Row(*blind, "clearance")->status == "unchecked");
  const double horizon = 5.0 + route::kClearanceHorizonMm;
  const route::FieldGap g0 = field->Worst(s.r, *blind, s.Res().nodes, horizon);
  REQUIRE(g0.any);
  CHECK(g0.gapMm < 5.0);
  CHECK(g0.body == "Block");

  const auto kept = s.Build(field.get());
  const route::Check* row = Row(*kept, "clearance");
  REQUIRE(row);
  INFO(row->note);
  CHECK(row->status == "pass");
  // the row is Worst on the run it built: one measure
  const route::FieldGap g = field->Worst(s.r, *kept, s.Res().nodes, horizon);
  REQUIRE(g.any);
  CHECK_THAT(row->value, WithinAbs(g.gapMm, 1e-9));
  CHECK(g.gapMm >= 5.0 - 1e-9);
  // it went round, so it is steered, and the slack is on the steered run
  CHECK_FALSE(kept->steered.empty());
  for (const route::Solved::Steered& st : kept->steered)
    CHECK(st.body == "Block");
  CHECK(kept->lengthMode == "slack");
  CHECK_THAT(kept->lengthMm, WithinAbs(kept->tautMm * 1.05, 1e-6));
  CHECK(Row(*kept, "bend_radius")->status == "pass");
  CHECK(kept->minRadiusMm >= 30.0);
  // the steering points are no nodes: the route's two, one segment
  REQUIRE(kept->nodes.size() == 2);
  REQUIRE(kept->segments.size() == 1);
  CHECK_THAT(kept->segments[0].lengthMm, WithinAbs(kept->lengthMm, 1e-6));
  REQUIRE(kept->nodeS.size() == 2);
  CHECK_THAT(kept->nodeS[1], WithinAbs(kept->lengthMm, 1e-6));
}

TEST_CASE("A hose that clears its neighbours is its blind run, bit for bit",
          "[route]") {
  Arch s;
  s.SetBlock({40, TopY(*s.Build(nullptr)) + 200.0, -40}, {120, 30, 80});
  const auto blind = s.Build(nullptr);
  const auto field = s.Field();
  const auto kept = s.Build(field.get());
  CHECK(RunHash(*kept) == RunHash(*blind));
  CHECK(kept->steered.empty());
  CHECK(Row(*kept, "clearance")->status == "pass");
  // and a route without a clearance neither measures nor reads one
  s.r.clearanceMm.reset();
  const auto none = s.Build(field.get());
  CHECK(Row(*none, "clearance") == nullptr);
  CHECK(none->reads.Empty());
}

TEST_CASE("A hose through a block goes round it, or says it could not",
          "[route]") {
  // Two facing coaxial ports 300 apart along X; a block across the line,
  // nearer its -Y face (10) than its +Y one (20).
  Scene s({0, 0, 0}, {1, 0, 0}, {300, 0, 0}, {-1, 0, 0});
  s.SetBlock({130, -10, -20}, {40, 30, 40});
  s.r.clearanceMm = 4.0;
  const auto field = s.Field();
  const double horizon = 4.0 + route::kClearanceHorizonMm;

  SECTION("taut, it goes round below the block") {
    s.r.slackPct = 0.0;
    const auto kept = s.Build(field.get());
    const route::Check* row = Row(*kept, "clearance");
    INFO(row->note);
    CHECK(row->status == "pass");
    CHECK_FALSE(kept->steered.empty());
    for (const glm::dvec3& p : kept->samples)
      if (p.x > 130 && p.x < 170)
        CHECK(p.y < -10.0 - 5.0 - 4.0 + 1e-6);
    // the taut run that goes round is longer than the straight
    CHECK(kept->lengthMm > 300.0);
    CHECK_THAT(kept->lengthMm, WithinAbs(kept->tautMm, 1e-6));
  }
  SECTION("cut too short to go round, it fails the row and keeps its length") {
    s.r.fixedLengthMm = 300.0;
    const auto blind = s.Build(nullptr);
    const auto kept = s.Build(field.get());
    CHECK_THAT(kept->lengthMm, WithinAbs(300.0, 1e-6));
    const route::Check* row = Row(*kept, "clearance");
    INFO(row->note);
    CHECK(row->status == "fail");
    CHECK_THAT(row->note, ContainsSubstring("passes through 'Block'"));
    CHECK_THAT(row->note, ContainsSubstring("give it a via beyond"));
    CHECK(kept->steered.empty());
    const route::FieldGap gb =
        field->Worst(s.r, *blind, s.Res().nodes, horizon);
    CHECK(row->value >= gb.gapMm - 1e-9);
  }
  SECTION("a wall across the whole reach fails the row, built") {
    s.SetBlock({140, -1000, -1000}, {20, 2000, 2000});
    const auto wall = s.Field();
    s.r.slackPct = 0.0;
    const auto blind = s.Build(nullptr);
    const auto kept = s.Build(wall.get());
    const route::Check* row = Row(*kept, "clearance");
    INFO(row->note);
    CHECK(row->status == "fail");
    CHECK_THAT(row->note, ContainsSubstring("'Block'"));
    CHECK(row->where.has_value());
    const route::FieldGap gb = wall->Worst(s.r, *blind, s.Res().nodes, horizon);
    CHECK(row->value >= gb.gapMm - 1e-9);
  }
}

TEST_CASE("A soft via beside a bar stays clear of it inside its ball",
          "[route]") {
  // A run between coaxial ports through a soft via 60 off the line: blind,
  // the via drops to the bottom of its 40 mm ball, toward the line, where a
  // bar stands.
  Scene s({0, 0, 0}, {1, 0, 0}, {300, 0, 0}, {-1, 0, 0});
  s.SetBlock({140, 20, -40}, {10, 10, 80});
  RouteNode via;
  via.id = 3;
  via.kind = RouteNodeKind::Via;
  via.at.occurrenceId = s.pOcc;
  via.pointMm = {145, 60, 0};
  via.radiusMm = 40.0;
  s.r.nodes.insert(s.r.nodes.begin() + 1, via);
  s.r.clearanceMm = 5.0;
  const auto field = s.Field();
  const auto blind = s.Build(nullptr);
  const double horizon = 5.0 + route::kClearanceHorizonMm;
  REQUIRE(field->Worst(s.r, *blind, s.Res().nodes, horizon).gapMm < 5.0);
  const auto kept = s.Build(field.get());
  const route::Check* row = Row(*kept, "clearance");
  INFO(row->note);
  CHECK(row->status == "pass");
  CHECK(kept->steered.empty()); // placing the via was enough
  for (const route::SolvedNode& n : kept->nodes)
    if (n.id == 3) {
      CHECK(n.soft);
      CHECK(n.offsetMm <= 40.0 + 1e-9);
      CHECK(n.at.y > 30.0);
    }
}

TEST_CASE("A steered run is one answer: every time, on any thread, from "
          "leaves in any order",
          "[route]") {
  Arch s;
  // more bodies about it, so the leaves have an order to lose
  for (int k = 1; k <= 3; k++) {
    Occurrence o;
    o.name = "Block " + std::to_string(k + 1);
    o.partId = 2;
    o.fixed = true;
    o.position = {0.0, 0.0, 150.0 * k};
    s.a.AddOccurrence(o);
  }
  const auto field = s.Field();
  REQUIRE(field->Leaves().size() == 4);
  const uint64_t first = RunHash(*s.Build(field.get()));
  for (int i = 0; i < 50; i++)
    CHECK(RunHash(*s.Build(field.get())) == first);
  // four threads asking one field at once
  const route::Resolution res = s.Res();
  std::vector<uint64_t> got(4 * 6, 0);
  {
    std::vector<std::jthread> workers;
    for (int t = 0; t < 4; t++)
      workers.emplace_back([&, t] {
        for (int i = 0; i < 6; i++) {
          std::string why;
          const auto b = route::Build(s.r, *s.sec, res, &why, field.get());
          got[t * 6 + i] = b ? RunHash(*b) : 0;
        }
      });
  }
  for (const uint64_t h : got)
    CHECK(h == first);
  // the leaves in another order make the same field
  std::vector<route::FieldLeaf> leaves = field->Leaves();
  std::mt19937 rng(7);
  std::shuffle(leaves.begin(), leaves.end(), rng);
  const route::Field shuffled(leaves);
  CHECK(RunHash(*s.Build(&shuffled)) == first);
}

TEST_CASE("A tree's branches steered at once are the run steered one by one",
          "[route]") {
  // Three ports about a breakout via: a T whose two arms each run through a
  // block. The branches are steered on every core and taken in order
  // (docs/assemblies/routing.md#clearance): the answer is the one thread's.
  Scene s({0, 0, 0}, {1, 0, 0}, {400, 0, 0}, {-1, 0, 0});
  AddFrame(*s.ports, "c", {200, -300, 0}, {0, 1, 0});
  s.ports->Regenerate();
  RouteNode c = s.r.nodes[0];
  c.id = 3;
  c.at.anchor.frameId = s.ports->GetFeature(2)->GetId();
  RouteNode t;
  t.id = 4;
  t.kind = RouteNodeKind::Via;
  t.at.occurrenceId = s.pOcc;
  t.pointMm = {200, 0, 0};
  s.r.nodes.push_back(c);
  s.r.nodes.push_back(t);
  s.r.segments = {{1, 4}, {4, 2}, {4, 3}};
  s.r.slackPct = 0.0;
  s.r.clearanceMm = 4.0;
  // one block across the first arm, a second (another placement of it)
  // across the third
  s.SetBlock({90, -10, -20}, {30, 30, 40});
  Occurrence o;
  o.name = "Block 2";
  o.partId = 2;
  o.fixed = true;
  o.position = {95.0, -115.0, 0.0};
  s.a.AddOccurrence(o);
  const auto field = s.Field();
  REQUIRE(field->Leaves().size() == 2);

  const auto hashOf = [](const route::Solved& b) {
    inputhash::Hasher h;
    for (const route::Solved::Branch& br : b.branches)
      for (const glm::dvec3& p : br.samples) {
        h.F64(p.x);
        h.F64(p.y);
        h.F64(p.z);
      }
    for (const route::Solved::Steered& st : b.steered) {
      h.F64(st.at.x);
      h.F64(st.at.y);
      h.F64(st.at.z);
    }
    return h.Digest();
  };
  ::setenv("LOBOLE_SWEEP_THREADS", "1", 1);
  const auto one = s.Build(field.get());
  ::unsetenv("LOBOLE_SWEEP_THREADS");
  const auto many = s.Build(field.get());
  REQUIRE(one->branches.size() == 3);
  CHECK(hashOf(*one) == hashOf(*many));
  CHECK_FALSE(many->steered.empty());
  CHECK(many->steered.size() <= 8); // the route's budget, over its branches
  const route::Check* row = Row(*many, "clearance");
  REQUIRE(row != nullptr);
  INFO(row->note);
  CHECK(row->status == "pass");
}

TEST_CASE("Leaves placed again after a move are the leaves made there",
          "[route]") {
  // What a drag does (docs/assemblies/routing.md#in-the-gui): the bodies
  // flattened once, then placed again from the placements it writes.
  Scene s({0, 0, 0}, {1, 0, 0}, {300, 0, 0}, {-1, 0, 0});
  s.SetBlock({130, -10, -20}, {40, 30, 40});
  route::Leaves moved(s.a, s.Parts(), nullptr);
  route::Reach all;
  route::Box b;
  b.Add(glm::dvec3(-1e4));
  b.Add(glm::dvec3(1e4));
  all.boxes.push_back(b);
  const uint64_t before = moved.Key(all);
  CHECK_FALSE(moved.Repose(s.a)); // nothing moved
  s.a.FindById(s.bOcc)->position = {0.0, 25.0, 5.0};
  s.a.FindById(s.bOcc)->orientation =
      glm::angleAxis(0.3, glm::dvec3(0.0, 0.0, 1.0));
  CHECK(moved.Repose(s.a));
  const route::Leaves fresh(s.a, s.Parts(), nullptr);
  CHECK(moved.Key(all) != before);
  CHECK(moved.Key(all) == fresh.Key(all));
  // and the field taken from it measures what the fresh one does
  s.r.clearanceMm = 4.0;
  const auto blind = s.Build(nullptr);
  const double horizon = 4.0 + route::kClearanceHorizonMm;
  const route::FieldGap a =
      moved.Take(all)->Worst(s.r, *blind, s.Res().nodes, horizon);
  const route::FieldGap c =
      fresh.Take(all)->Worst(s.r, *blind, s.Res().nodes, horizon);
  REQUIRE(a.any);
  CHECK_THAT(a.gapMm, WithinAbs(c.gapMm, 1e-9));
}

TEST_CASE("A clear run that bends too tight is opened, not kept", "[route]") {
  // An S between two offset ports with 5 % slack: blind it is clear of
  // everything and bends on about 43 mm. Under a 55 mm minimum that run
  // was the answer because it was clear; a steering point at its tightest
  // place, free inside the steer reach, opens it past the minimum.
  Scene s({0, 0, 0}, {1, 0, 0}, {200, 80, 0}, {-1, 0, 0});
  s.SetBlock({-1000, 5000, -10}, {10, 10, 10}); // out of the way
  s.r.slackPct = 5.0;
  s.r.section.minBendRadiusMm = 55.0;
  std::string why;
  s.sec = route::ResolveSection(s.r, {}, &why);
  const auto blind = s.Build(nullptr);
  REQUIRE(blind->minRadiusMm < 55.0);
  CHECK(Row(*blind, "bend_radius")->status == "fail");
  s.r.clearanceMm = 5.0;
  const auto field = s.Field();
  const auto kept = s.Build(field.get());
  CHECK(Row(*kept, "clearance")->status == "pass");
  INFO(Row(*kept, "bend_radius")->note);
  CHECK(Row(*kept, "bend_radius")->status == "pass");
  CHECK(kept->minRadiusMm >= 55.0);
  REQUIRE(kept->steered.size() == 1);
  CHECK(kept->steered[0].body.empty()); // opened for its bend, no body
  REQUIRE(kept->nodes.size() == 2);     // still the route's own two nodes
  // one answer, every time
  CHECK(RunHash(*s.Build(field.get())) == RunHash(*kept));
  // and a clear run that is round enough is still its blind run
  s.r.section.minBendRadiusMm = 20.0;
  s.sec = route::ResolveSection(s.r, {}, &why);
  CHECK(RunHash(*s.Build(field.get())) == RunHash(*s.Build(nullptr)));
}

TEST_CASE("A gap to a large flat panel is the gap, not less the body's "
          "deflection",
          "[route]") {
  // The arch under a 2 m panel: its mesh deflection (0.2 % of its
  // diagonal) is near 6 mm, and the run passes 3 mm under it. A plane
  // meshes exactly, so the gap reads 3, not 3 less 6.
  Arch s;
  const double top = TopY(*s.Build(nullptr));
  s.r.slackPct = 0.0;
  const double tautTop = TopY(*s.Build(nullptr));
  const double under = tautTop + 5.0 + 3.0;
  s.SetBlock({-900, under, -1000}, {2000, 20, 2000});
  (void)top;
  s.r.clearanceMm = 2.0;
  const auto field = s.Field();
  REQUIRE(field->Leaves().size() == 1);
  REQUIRE(field->Leaves()[0].mesh->Deflection() > 5.0);

  const auto blind = s.Build(nullptr);
  const auto kept = s.Build(field.get());
  const route::Check* row = Row(*kept, "clearance");
  REQUIRE(row);
  INFO(row->note);
  CHECK(row->status == "pass");
  CHECK_THAT(row->value, WithinAbs(3.0, 0.01));
  CHECK_THAT(row->note, ContainsSubstring("a plane of it"));
  CHECK(kept->steered.empty());
  CHECK(RunHash(*kept) == RunHash(*blind));
}

TEST_CASE("A placement a few ULP off keys the same route and field",
          "[route]") {
  // A flexible placement's inner poses, or a solve from another start,
  // land a few ULP off where the route read its ends and its neighbours:
  // the same input, so nothing builds again
  // (docs/assemblies/routing.md#where-the-solve-runs). A real move does.
  Scene s({0, 0, 0}, {1, 0, 0}, {300, 0, 0}, {-1, 0, 0});
  s.SetBlock({130, -10, -20}, {40, 30, 40});
  for (const uint64_t id : {s.pOcc, s.bOcc}) {
    s.a.FindById(id)->position = {10.0, 20.0, 5.0};
    s.a.FindById(id)->orientation =
        glm::angleAxis(0.25, glm::normalize(glm::dvec3(0.0, 0.3, 1.0)));
  }
  route::Reach all;
  route::Box b;
  b.Add(glm::dvec3(-1e4));
  b.Add(glm::dvec3(1e4));
  all.boxes.push_back(b);
  const uint64_t key = s.Res().key;
  const uint64_t field = route::Leaves(s.a, s.Parts(), nullptr).Key(all);
  const auto nudge = [](double v, int ulps) {
    for (int i = 0; i < ulps; i++)
      v = std::nextafter(v, 1e300);
    return v;
  };
  for (const uint64_t id : {s.pOcc, s.bOcc}) {
    Occurrence* o = s.a.FindById(id);
    o->position = {nudge(10.0, 3), nudge(20.0, 2), nudge(5.0, 4)};
    o->orientation.w = nudge(o->orientation.w, 2);
    o->orientation.z = nudge(o->orientation.z, 3);
  }
  CHECK(s.Res().key == key);
  CHECK(route::Leaves(s.a, s.Parts(), nullptr).Key(all) == field);
  s.a.FindById(s.pOcc)->position.x += 1e-3;
  s.a.FindById(s.bOcc)->position.x += 1e-3;
  CHECK(s.Res().key != key);
  CHECK(route::Leaves(s.a, s.Parts(), nullptr).Key(all) != field);
}

namespace {

// Everything a solve answers, to the bit.
uint64_t WholeHash(const route::Solved& s) {
  inputhash::Hasher h;
  const auto point = [&](const glm::dvec3& p) {
    h.F64(p.x);
    h.F64(p.y);
    h.F64(p.z);
  };
  h.U64(RunHash(s));
  h.F64(s.minRadiusMm);
  for (const glm::dvec3& p : s.samples)
    point(p);
  for (const route::Solved::Steered& t : s.steered) {
    point(t.at);
    point(t.from);
    h.Str(t.body);
  }
  for (const route::Check& c : s.checks) {
    h.Str(c.name);
    h.Str(c.status);
    h.F64(c.value);
    h.F64(c.limit);
    h.Str(c.note);
    if (c.where)
      point(*c.where);
  }
  return h.Digest();
}

} // namespace

TEST_CASE("A run from the store is the run built afresh, and a body away "
          "from all it asked re-solves nothing",
          "[route]") {
  // The arch under its block, bodies about it that move at random, a step
  // or a hair at a time, and another route's run past it: after every move
  // the run BuildStored gives is the one a build gives, to the bit.
  Arch s;
  for (int k = 0; k < 4; k++) {
    Occurrence o;
    o.name = "Block " + std::to_string(k + 2);
    o.partId = 2;
    o.fixed = true;
    o.position = {120.0 * (k - 1), 0.0, (k % 2 ? -1.0 : 1.0) * 120.0};
    s.a.AddOccurrence(o);
  }
  Route other;
  other.id = 3;
  other.name = "Other";
  other.kind = RouteKind::Hose;
  other.clearanceMm = 5.0;
  const auto tubeAt = [&](double z) {
    auto run = std::make_shared<route::Solved>();
    route::Solved::Branch b;
    b.nodes = {1, 2};
    b.diameterMm = 10.0;
    for (int i = 0; i <= 60; i++) {
      b.samples.push_back({-200.0 + 10.0 * i, 30.0, z});
      b.sampleS.push_back(10.0 * i);
    }
    b.nodeS = {0.0, 600.0};
    b.lengthMm = 600.0;
    run->branches.push_back(b);
    return route::MakeTube(other, run);
  };
  route::RunStore store;
  const route::Resolution res = s.Res();
  const auto both = [&](const std::vector<route::Tube>& before) {
    const route::Leaves leaves(s.a, s.Parts(), nullptr);
    const route::Surroundings around{&leaves, &before};
    std::string why;
    const route::StoredBuild got = route::BuildStored(
        s.r, *s.sec, res, &why, &around, nullptr, false, store);
    REQUIRE(got.run);
    const auto fresh = route::BuildAround(
        s.r, *s.sec, res, &why, [&](const route::Reach& reads) {
          return route::WithTubes(leaves.Take(reads),
                                  route::TubeLeaves(s.r, res.nodes,
                                                    route::SizeOf(*s.sec),
                                                    before, reads, nullptr));
        });
    REQUIRE(fresh);
    CHECK(WholeHash(*got.run) == WholeHash(*fresh));
    return got.reused;
  };
  std::vector<route::Tube> before{tubeAt(60.0)};
  CHECK_FALSE(both(before));
  CHECK(both(before));
  // a body in its region, beyond all it asked: nothing solved
  const uint64_t far = s.a.GetOccurrences().back().id;
  s.a.FindById(far)->position.z -= 1.0;
  {
    const uint64_t builds = route::BuildCount();
    CHECK(both(before));
    CHECK(route::BuildCount() == builds + 1); // the fresh one's
  }
  std::mt19937 rng(11);
  std::uniform_real_distribution<double> u(-1.0, 1.0);
  size_t reused = 0, solved = 0;
  double z = 60.0;
  for (int i = 0; i < 250; i++) {
    const double step = i % 3 == 0 ? 40.0 : i % 3 == 1 ? 1.0 : 1e-9;
    if (i % 7 == 6) {
      z = std::clamp(z + step * u(rng), -80.0, 80.0);
      before = {tubeAt(z)};
    } else {
      auto& occs = s.a.GetOccurrences();
      Occurrence& o = *s.a.FindById(
          occs[1 + static_cast<size_t>(i) % (occs.size() - 1)].id);
      o.position += step * glm::dvec3(u(rng), u(rng), u(rng));
      o.position =
          glm::clamp(o.position, glm::dvec3(-200.0), glm::dvec3(200.0));
    }
    (both(before) ? reused : solved)++;
  }
  INFO(reused << " from the store, " << solved << " solved");
  CHECK(reused > 50);
  CHECK(solved > 50);
}
