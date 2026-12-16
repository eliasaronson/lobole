// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Mesh bodies in the contact checks
// (docs/inspect/README.md#mesh-bodies-in-the-contact-checks): a pair with a
// mesh body on a side is read off its triangles, its overlap weighed by
// manifold, and its numbers hold to the tolerance the answer states. Each
// case is checked against what the geometry says by hand: a box sunk a
// known depth, two boxes overlapping a known slab, an open scan seated and
// then pushed in, and a motion study whose arm swings through a mesh body.

#include "core/Document.h"
#include "core/Feature.h"
#include "core/Measure.h"
#include "core/MeshCollide.h"
#include "core/MeshMeasure.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"
#include "core/features/ImportFeature.h"
#include "core/mesh/TriMesh.h"
#include "mesh_organic.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <glm/gtc/matrix_transform.hpp>

#include <cmath>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

using Catch::Approx;
using Catch::Matchers::ContainsSubstring;

namespace {

constexpr double kPi = 3.14159265358979323846;

// A closed, outward box of 12 triangles from `lo` to `hi`.
mesh::TriMesh BoxTriangles(glm::dvec3 lo, glm::dvec3 hi) {
  mesh::TriMesh m;
  for (int k = 0; k < 8; k++)
    m.positions.push_back(
        {(k & 1) ? hi.x : lo.x, (k & 2) ? hi.y : lo.y, (k & 4) ? hi.z : lo.z});
  m.triangles = {{0, 2, 1}, {1, 2, 3}, {4, 5, 6}, {5, 7, 6},
                 {0, 1, 4}, {1, 5, 4}, {2, 6, 3}, {3, 6, 7},
                 {0, 4, 2}, {2, 4, 6}, {1, 3, 5}, {3, 7, 5}};
  mesh::BuildAdjacency(m);
  return m;
}

Body MeshBody(const char* name, mesh::TriMesh m) {
  Body b;
  b.name = name;
  b.mesh = std::make_shared<const mesh::TriMesh>(std::move(m));
  return b;
}

Body MeshBox(const char* name, glm::dvec3 lo, glm::dvec3 hi) {
  return MeshBody(name, BoxTriangles(lo, hi));
}

// The same box without its top (+Z) face: a scan with a hole.
Body OpenBox(const char* name, glm::dvec3 lo, glm::dvec3 hi) {
  mesh::TriMesh m = BoxTriangles(lo, hi);
  m.triangles.erase(m.triangles.begin() + 2, m.triangles.begin() + 4);
  mesh::BuildAdjacency(m);
  REQUIRE_FALSE(m.Closed());
  return MeshBody(name, std::move(m));
}

Body BRepBox(glm::dvec3 lo, glm::dvec3 size) {
  Document d;
  d.AddFeature(std::make_unique<BoxFeature>("B", lo, size.x, size.y, size.z));
  d.Regenerate();
  Body b = d.GetBodies().front();
  b.name = "block";
  return b;
}

Measure::SetContact Contact(const Body& a, const Body& b,
                            const glm::dmat4& xfA = glm::dmat4(1.0),
                            const glm::dmat4& xfB = glm::dmat4(1.0),
                            bool separate = false) {
  const auto c = Measure::ContactBetween({a}, xfA, {b}, xfB, true,
                                         /*wantDepth=*/true, separate);
  REQUIRE(c);
  return *c;
}

} // namespace

TEST_CASE("A closed mesh box sunk into a part: the overlap and its depth, "
          "to the tolerance the answer states",
          "[contact][mesh_body]") {
  const Body block = BRepBox({0, 0, 0}, {20, 20, 20});
  // 10 x 10 in plan, sunk 3 mm through the block's top: a 300 mm3 slab.
  const Body sunk = MeshBox("scan", {5, 5, 17}, {15, 15, 27});
  const Measure::SetContact c = Contact(sunk, block);
  REQUIRE(c.mesh);
  CHECK(c.Clashes());
  CHECK_FALSE(c.openCrossing);
  const double tol = c.meshToleranceMm;
  CHECK(tol > 0.0); // the block's tessellation
  // Off by at most the tolerance across the overlap's surface (320 mm2).
  CHECK(c.volume == Approx(300.0).margin(320.0 * tol + 1e-6));
  REQUIRE(c.depthKnown);
  CHECK(c.depth == Approx(3.0).margin(tol + 1e-6));
  CHECK(std::abs(c.depthDir.z) == Approx(1.0).margin(1e-9));
  REQUIRE(c.sites.size() == 1);
  CHECK(c.centroid.x == Approx(10.0).margin(tol + 1e-6));
  CHECK(c.centroid.z == Approx(18.5).margin(tol + 1e-6));
  CHECK(c.overlapMin.z == Approx(17.0).margin(tol + 1e-6));
  CHECK(c.overlapMax.z == Approx(20.0).margin(tol + 1e-6));

  SECTION("either way round, and turned off the world's axes") {
    const glm::dmat4 turn =
        glm::translate(glm::dmat4(1.0), glm::dvec3(40, -7, 3)) *
        glm::rotate(glm::dmat4(1.0), 0.7, glm::normalize(glm::dvec3(1, 2, 3)));
    const Measure::SetContact t = Contact(block, sunk, turn, turn);
    CHECK(t.volume == Approx(300.0).margin(320.0 * t.meshToleranceMm + 1e-6));
    REQUIRE(t.depthKnown);
    CHECK(t.depth == Approx(3.0).margin(t.meshToleranceMm + 1e-6));
  }

  SECTION("the move that frees it is the depth, straight up") {
    const Measure::SetContact s =
        Contact(sunk, block, glm::dmat4(1.0), glm::dmat4(1.0), true);
    REQUIRE(s.separation);
    CHECK(s.separation->state == Measure::SetContact::Separation::State::Free);
    CHECK(s.separation->distance ==
          Approx(3.0).margin(s.separation->tolerance + tol + 1e-6));
    CHECK(s.separation->direction.z == Approx(1.0).margin(1e-6));
  }

  SECTION("seated on the top face it touches; lifted 2 mm it is 2 mm clear") {
    const Measure::SetContact seated =
        Contact(MeshBox("scan", {5, 5, 20}, {15, 15, 30}), block);
    CHECK_FALSE(seated.Clashes());
    CHECK(seated.volume == 0.0);
    CHECK(seated.distance <= 1e-3);
    const Measure::SetContact lifted =
        Contact(MeshBox("scan", {5, 5, 22}, {15, 15, 32}), block);
    CHECK_FALSE(lifted.Clashes());
    CHECK(lifted.distance == Approx(2.0).margin(lifted.meshToleranceMm + 1e-6));
  }

  SECTION("wholly inside, no triangle meeting: its own volume") {
    const Measure::SetContact in =
        Contact(MeshBox("scan", {4, 4, 4}, {8, 9, 10}), block);
    CHECK(in.Clashes());
    CHECK(in.volume == Approx(4.0 * 5.0 * 6.0).margin(1e-6));
  }

  SECTION("the volume-only check agrees, and so does InterferenceVolume") {
    const auto v = Measure::ContactBetween({sunk}, glm::dmat4(1.0), {block},
                                           glm::dmat4(1.0), false);
    REQUIRE(v);
    CHECK(v->volume == Approx(c.volume).epsilon(1e-9));
    CHECK(v->distance == 0.0); // overlapping: 0, as a B-Rep pair reads
    const auto iv = Measure::InterferenceVolume({sunk}, glm::dmat4(1.0),
                                                {block}, glm::dmat4(1.0));
    REQUIRE(iv);
    CHECK(*iv == Approx(c.volume).epsilon(1e-9));
  }
}

TEST_CASE("Two mesh bodies overlapping: their overlap exactly, piece by piece",
          "[contact][mesh_body]") {
  const Body a = MeshBox("a", {0, 0, 0}, {10, 10, 10});
  const Body b = MeshBox("b", {6, 2, -5}, {16, 8, 5});
  const Measure::SetContact c = Contact(a, b);
  CHECK(c.mesh);
  CHECK(c.meshToleranceMm == 0.0); // two meshes: their triangles are exact
  CHECK(c.Clashes());
  CHECK(c.volume == Approx(4.0 * 6.0 * 5.0).margin(1e-9));
  REQUIRE(c.depthKnown);
  CHECK(c.depth == Approx(4.0).margin(1e-9));

  SECTION("an overlap in two pieces is two sites, each where it is") {
    // `a` as two boxes apart in one mesh body; `b` across both.
    mesh::TriMesh two = BoxTriangles({0, 0, 0}, {4, 10, 10});
    const mesh::TriMesh right = BoxTriangles({6, 0, 0}, {10, 10, 10});
    const auto base = static_cast<uint32_t>(two.positions.size());
    two.positions.insert(two.positions.end(), right.positions.begin(),
                         right.positions.end());
    for (const auto& t : right.triangles)
      two.triangles.push_back({t[0] + base, t[1] + base, t[2] + base});
    mesh::BuildAdjacency(two);
    REQUIRE(two.Closed());
    const Measure::SetContact p = Contact(MeshBody("pair", std::move(two)),
                                          MeshBox("bar", {2, 4, 4}, {8, 6, 6}));
    CHECK(p.volume == Approx(2.0 * 2.0 * 2.0 * 2.0).margin(1e-9));
    REQUIRE(p.sites.size() == 2);
    CHECK(p.siteCount == 2);
    std::vector<double> xs{p.sites[0].centroid.x, p.sites[1].centroid.x};
    std::sort(xs.begin(), xs.end());
    CHECK(xs[0] == Approx(3.0).margin(1e-9));
    CHECK(xs[1] == Approx(7.0).margin(1e-9));
  }

  SECTION("apart: the gap between their triangles") {
    const Measure::SetContact apart =
        Contact(a, MeshBox("b", {13, 0, 0}, {20, 10, 10}));
    CHECK_FALSE(apart.Clashes());
    CHECK(apart.distance == Approx(3.0).margin(1e-9));
  }
}

TEST_CASE("An open scan touching a part: contact, and a crossing without a "
          "volume",
          "[contact][mesh_body]") {
  const Body block = BRepBox({0, 0, 0}, {20, 20, 20});

  SECTION("seated on the part's face, it touches") {
    const Measure::SetContact c =
        Contact(OpenBox("scan", {5, 5, 20}, {15, 15, 30}), block);
    CHECK(c.mesh);
    CHECK_FALSE(c.Clashes());
    CHECK(c.distance <= 1e-3);
    CHECK(c.volumeRefused.empty());
  }

  SECTION("pushed 2 mm in, it crosses: a clash, its depth, and no volume") {
    const Measure::SetContact c =
        Contact(OpenBox("scan", {5, 5, 18}, {15, 15, 28}), block);
    CHECK(c.Clashes());
    CHECK(c.openCrossing);
    CHECK(c.volume == 0.0);
    CHECK_THAT(c.volumeRefused, ContainsSubstring("'scan' is an open mesh") &&
                                    ContainsSubstring("bounds no volume"));
    REQUIRE(c.depthKnown);
    CHECK(c.depth == Approx(2.0).margin(c.meshToleranceMm + 1e-6));
    // Where: the scan's corners inside the block.
    CHECK(c.overlapMin.z == Approx(18.0).margin(1e-6));
    CHECK(c.overlapMax.x == Approx(15.0).margin(1e-6));
    // No separating move is guessed for a crossing with no volume.
    const Measure::SetContact s =
        Contact(OpenBox("scan", {5, 5, 18}, {15, 15, 28}), block,
                glm::dmat4(1.0), glm::dmat4(1.0), true);
    CHECK_FALSE(s.separation);
  }

  SECTION("clear of the part, the gap") {
    const Measure::SetContact c =
        Contact(OpenBox("scan", {25, 5, 0}, {30, 15, 10}), block);
    CHECK_FALSE(c.Clashes());
    CHECK(c.distance == Approx(5.0).margin(c.meshToleranceMm + 1e-6));
  }

  SECTION("the mesh screen says the same") {
    const Body in = OpenBox("scan", {5, 5, 18}, {15, 15, 28});
    const Body on = OpenBox("scan", {5, 5, 20}, {15, 15, 30});
    const glm::dmat4 I(1.0);
    const collide::Result crossing =
        collide::Overlap({nullptr, in.mesh}, I, {&block.shape, nullptr}, I);
    CHECK(crossing.intersects);
    const collide::Result seat =
        collide::Overlap({nullptr, on.mesh}, I, {&block.shape, nullptr}, I);
    CHECK_FALSE(seat.intersects);
    CHECK(seat.touching);
  }
}

namespace {

// An arm on a revolute about Z (a 28 x 4 x 4 bar from x = 2) and a STOP on
// the arm's circle at 90 degrees: a mesh body, imported from an STL as a
// scan would be. Sweeping the arm through a turn must clash with the stop
// there and nowhere else.
struct MeshRig {
  std::unique_ptr<Document> carrier, arm, stop;
  AssemblyDocument asmDoc;
  uint64_t axle = 0;
  assembly::PartResolver Parts() {
    return [this](uint64_t id, uint64_t) -> const Document* {
      return id == 1   ? carrier.get()
             : id == 2 ? arm.get()
             : id == 3 ? stop.get()
                       : nullptr;
    };
  }
};

std::unique_ptr<Document> MeshPart(const Body& body, const std::string& tag) {
  const auto path = fixtures::WriteStl(*body.mesh, tag);
  auto doc = std::make_unique<Document>();
  auto imp = std::make_unique<ImportFeature>("stop", path.string());
  imp->keepOrigin = true;
  imp->representation = mesh::Representation::Mesh;
  doc->AddFeature(std::move(imp));
  doc->Regenerate();
  std::filesystem::remove(path);
  INFO(doc->GetFeature(0)->GetError());
  REQUIRE(doc->GetBodies().size() == 1);
  REQUIRE(doc->GetBodies()[0].IsMesh());
  return doc;
}

MeshRig MakeMeshRig(const Body& stopBody, const std::string& tag) {
  MeshRig r;
  r.carrier = std::make_unique<Document>();
  r.arm = std::make_unique<Document>();
  r.arm->AddFeature(
      std::make_unique<BoxFeature>("Arm", glm::dvec3(2, -2, -2), 28, 4, 4));
  r.arm->Regenerate();
  r.stop = MeshPart(stopBody, tag);
  Occurrence c;
  c.name = "Carrier";
  c.partId = 1;
  c.fixed = true;
  const uint64_t carrier = r.asmDoc.AddOccurrence(std::move(c));
  Occurrence a;
  a.name = "Arm";
  a.partId = 2;
  const uint64_t arm = r.asmDoc.AddOccurrence(std::move(a));
  Occurrence s;
  s.name = "Stop";
  s.partId = 3;
  s.fixed = true;
  s.position = glm::vec3(0.0f, 20.0f, 0.0f);
  r.asmDoc.AddOccurrence(std::move(s));
  Mate m;
  m.type = MateType::Revolute;
  m.name = "axle";
  m.a.occurrenceId = carrier;
  m.a.anchor.origin = true;
  m.b.occurrenceId = arm;
  m.b.anchor.origin = true;
  r.axle = r.asmDoc.AddMate(m);
  return r;
}

MotionStudy FullTurn(uint64_t axle) {
  MotionStudy s;
  s.name = "turn";
  s.driverMate = axle;
  s.driverDof = MateDof::Rotation;
  s.from = 0.0;
  s.to = 2.0 * kPi;
  s.samples = 25; // every 15 degrees
  s.checkClash = true;
  return s;
}

// The samples at which the arm and the stop clash.
std::vector<size_t> Hits(const motion::Result& res) {
  std::vector<size_t> out;
  for (size_t i = 0; i < res.samples.size(); i++)
    for (const motion::Clash& c : res.samples[i].clashes)
      if ((c.aName == "Arm" && c.bName == "Stop") ||
          (c.aName == "Stop" && c.bName == "Arm"))
        out.push_back(i);
  return out;
}

} // namespace

TEST_CASE("A motion study's arm swings through a mesh body and clashes "
          "where it stands",
          "[motion][mesh_body]") {
  // A 4 mm cube about the stop's origin, on the arm's circle at 90 degrees.
  MeshRig r = MakeMeshRig(MeshBox("stop", {-2, -2, -2}, {2, 2, 2}), "stop");
  for (const char* mode : {"exact", "mesh"}) {
    MotionStudy study = FullTurn(r.axle);
    study.clashMode = mode;
    const motion::Result res = motion::Run(r.asmDoc, r.Parts(), nullptr, study);
    INFO(mode << ": " << res.error << "\n" << motion::Table(res, study));
    REQUIRE(res.error.empty());
    const std::vector<size_t> hits = Hits(res);
    REQUIRE_FALSE(hits.empty());
    CHECK(std::find(hits.begin(), hits.end(), 6) != hits.end()); // 90 deg
    for (size_t i : hits)
      CHECK((i >= 4 && i <= 8)); // nothing on the far side of the circle
    CHECK_FALSE(res.clean);
    if (std::string(mode) == "exact") {
      // At 90 degrees the bar runs through the cube: 4 x 4 x 4, wholly.
      const motion::Clash& c = res.samples[6].clashes.front();
      CHECK(c.known);
      CHECK(c.volume == Approx(64.0).margin(64.0 * 0.01));
      CHECK(c.centroid.y == Approx(20.0).margin(0.1));
      CHECK(res.deflectionMm > 0.0); // the bar's tessellation
    }
  }

  SECTION("an open scan for the stop: the same clashes, no volume claimed") {
    MeshRig o =
        MakeMeshRig(OpenBox("stop", {-2, -2, -2}, {2, 2, 2}), "open-stop");
    MotionStudy study = FullTurn(o.axle);
    study.clashMode = "exact";
    const motion::Result res = motion::Run(o.asmDoc, o.Parts(), nullptr, study);
    INFO(res.error << "\n" << motion::Table(res, study));
    const std::vector<size_t> hits = Hits(res);
    REQUIRE_FALSE(hits.empty());
    CHECK(std::find(hits.begin(), hits.end(), 6) != hits.end());
    for (size_t i : hits)
      CHECK((i >= 4 && i <= 8));
    CHECK_FALSE(res.samples[6].clashes.front().known);
  }
}
