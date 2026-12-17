// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/CreateActions.h"
#include <catch2/catch_test_macros.hpp>

#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <optional>

#include "cad/CADKernel.h"
#include "core/Measure.h"
#include "core/MeshCollide.h"

#include <BRep_Tool.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>

#include <glm/gtc/matrix_transform.hpp>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <random>

using Catch::Matchers::WithinAbs;

namespace {

CADShape Box(const glm::vec3& lo, const glm::vec3& hi) {
  return CADKernel::Instance().CreateBox(lo, hi);
}

glm::dmat4 At(double x, double y = 0.0, double z = 0.0) {
  glm::dmat4 m(1.0);
  m[3] = glm::dvec4(x, y, z, 1.0);
  return m;
}

// The exact answer, for agreement checks: a real boolean over one body each.
bool ExactOverlap(const CADShape& a, const glm::mat4& xfA, const CADShape& b,
                  const glm::mat4& xfB) {
  std::vector<Body> ba(1), bb(1);
  ba[0].shape = a;
  bb[0].shape = b;
  const auto v = Measure::InterferenceVolume(ba, xfA, bb, xfB);
  return v.has_value() && *v > 1e-9;
}

} // namespace

TEST_CASE("Mesh collision agrees with the exact boolean", "[collide]") {
  collide::ClearCache();
  const CADShape a = Box({0, 0, 0}, {10, 10, 10});
  const CADShape b = Box({0, 0, 0}, {4, 4, 4});

  SECTION("overlapping") {
    CHECK(collide::Overlap(a, glm::dmat4(1.0), b, At(8)).intersects);
    CHECK(ExactOverlap(a, glm::mat4(1.0), b, glm::mat4(At(8))));
  }
  SECTION("clear by a wide margin") {
    CHECK_FALSE(collide::Overlap(a, glm::dmat4(1.0), b, At(50)).intersects);
    CHECK_FALSE(ExactOverlap(a, glm::mat4(1.0), b, glm::mat4(At(50))));
  }
  SECTION("a body wholly INSIDE another still clashes") {
    // No triangle of either crosses the other's surface, so a
    // surface-intersection test alone reports this pair clear. It is the
    // case that matters most — a bolt buried in a block.
    const CADShape inner = Box({4, 4, 4}, {6, 6, 6});
    CHECK(collide::Overlap(a, glm::dmat4(1.0), inner, glm::dmat4(1.0))
              .intersects);
    CHECK(ExactOverlap(a, glm::mat4(1.0), inner, glm::mat4(1.0)));
    // ...and the containing body is the same answer from the other side.
    CHECK(collide::Overlap(inner, glm::dmat4(1.0), a, glm::dmat4(1.0))
              .intersects);
  }
  SECTION("touching face to face is not a clash") {
    // Exactly coincident faces: the pair is inside the deflection either
    // way, so the only thing pinned is that it does not CRASH and does not
    // report a distance. Whichever way it falls, `contact_report` (exact) is
    // what decides touching from clear.
    const auto r = collide::Overlap(a, glm::dmat4(1.0), b, At(10));
    CHECK(r.deflection > 0.0);
  }
}

TEST_CASE("Mesh collision reports the deflection it decided at", "[collide]") {
  collide::ClearCache();
  const CADShape small = Box({0, 0, 0}, {2, 2, 2});
  const CADShape big = Box({0, 0, 0}, {2000, 2000, 2000});
  const auto rs = collide::Overlap(small, glm::dmat4(1.0), small, At(50));
  const auto rb = collide::Overlap(big, glm::dmat4(1.0), big, At(9000));
  // Derived from each body's own size, so a screw and a dock are meshed to
  // the same RELATIVE fidelity — neither carries a millimetre constant that
  // is wrong for the other.
  CHECK(rs.deflection > 0.0);
  CHECK(rb.deflection > rs.deflection * 100.0);
}

TEST_CASE("The mesh cache keys on placement, not on geometry alone",
          "[collide]") {
  collide::ClearCache();
  const CADShape a = Box({0, 0, 0}, {10, 10, 10});
  // A rigid Transformed() SHARES the underlying shape, so these two have the
  // same GeometryId and sit 40 mm apart. A cache keyed on geometry would
  // hand the second one the first one's mesh and every pair after would be
  // tested against a body somewhere else.
  const CADShape moved =
      a.Transformed(glm::translate(glm::mat4(1.0f), glm::vec3(40, 0, 0)));
  CHECK(a.GeometryId() == moved.GeometryId());
  CHECK(a.PlacementId() != moved.PlacementId());
  CHECK_FALSE(
      collide::Overlap(a, glm::dmat4(1.0), moved, glm::dmat4(1.0)).intersects);
  CHECK(collide::CacheSize() == 2);
  // The same placed shape again is free.
  collide::Overlap(a, glm::dmat4(1.0), moved, glm::dmat4(1.0));
  CHECK(collide::CacheSize() == 2);
}

TEST_CASE("A freed shape's address never brings back its mesh", "[collide]") {
  // The cache is keyed on PlacementId, which mixes the TShape's ADDRESS, and
  // a freed TShape's address is handed to the next one allocated. An entry
  // that kept only the mesh then served it for a different shape: the print
  // check's overlapping pair read the meshes of the pair 0.1 mm apart made
  // just before it, called the surfaces apart and skipped its boolean.
  collide::ClearCache();
  for (int i = 0; i < 200; ++i) {
    const bool apart = i % 2 == 0;
    const float x = apart ? 10.5f : 9.0f;
    const CADShape a = Box({0, 0, 0}, {10, 10, 10});
    const CADShape b = Box({x, 0, 0}, {x + 10, 10, 10});
    const collide::Gap gap =
        collide::Nearest(a, glm::dmat4(1.0), b, glm::dmat4(1.0), 2.0);
    INFO("round " << i << ", the second box at x = " << x);
    REQUIRE(gap.known);
    CHECK((gap.distance > 0.0) == apart);
  }
  // Entries the cache alone keeps alive are dropped as it grows, so holding
  // the shapes does not keep every one ever meshed.
  CHECK(collide::CacheSize() < 400);
}

TEST_CASE("Mesh collision is far cheaper than the exact boolean",
          "[collide][slow]") {
  collide::ClearCache();
  // A shape with enough faces that the boolean has real work to do: a block
  // with a grid of bores through it.
  CADShape plate = Box({0, 0, 0}, {100, 100, 10});
  for (int i = 0; i < 6; i++)
    for (int j = 0; j < 6; j++) {
      const CADShape bore = CADKernel::Instance().CreateCylinder(
          glm::vec3(10.0f + 16.0f * i, 10.0f + 16.0f * j, -1.0f),
          glm::vec3(0, 0, 1), 3.0, 12.0);
      plate = plate.Difference(bore);
    }
  REQUIRE(plate.IsValid());
  const CADShape pin = CADKernel::Instance().CreateCylinder(
      glm::vec3(0, 0, 0), glm::vec3(0, 0, 1), 2.5, 30.0);

  const auto clock = [] { return std::chrono::steady_clock::now(); };
  const auto ms = [](auto a, auto b) {
    return std::chrono::duration<double, std::milli>(b - a).count();
  };

  // 64 poses: what one sample of a motion study costs, in miniature.
  std::vector<glm::dmat4> poses;
  for (int i = 0; i < 64; i++)
    poses.push_back(At(4.0 + 1.5 * i, 50.0, -5.0));

  auto t0 = clock();
  int exactHits = 0;
  for (const glm::dmat4& m : poses)
    if (ExactOverlap(plate, glm::mat4(1.0f), pin, glm::mat4(m)))
      exactHits++;
  const double exactMs = ms(t0, clock());

  collide::ClearCache();
  t0 = clock();
  int meshHits = 0;
  for (const glm::dmat4& m : poses)
    if (collide::Overlap(plate, glm::dmat4(1.0), pin, m).intersects)
      meshHits++;
  const double meshMs = ms(t0, clock());

  INFO("exact " << exactMs << " ms, mesh " << meshMs << " ms, hits "
                << exactHits << " vs " << meshHits);
  CHECK(exactHits > 0);
  // The point of the whole module. Deliberately a loose bound — the ratio
  // measured is far larger, and a gate that pins the exact number would fail
  // on a faster machine for no reason.
  CHECK(meshMs < exactMs * 0.5);
  // And it answers the same question: every pose agrees, or the module is
  // fast and wrong.
  CHECK(meshHits == exactHits);
}

// A pin through a clearance hole: the case a mechanism is made of, and the
// one the slider-crank rig found the module getting wrong — a 0.5 mm radial
// gap read as a clash at a 0.17 mm deflection.
TEST_CASE("A pin in a clearance hole is clear", "[collide]") {
  collide::ClearCache();
  CADKernel& k = CADKernel::Instance();
  // A rod-sized plate (so the deflection is the rig's) with a 9 mm hole.
  CADShape plate = Box({-8, -3, -6}, {78, 3, 6});
  plate = plate.Difference(
      k.CreateCylinder(glm::vec3(0, -5, 0), glm::vec3(0, 1, 0), 4.5, 12.0));
  REQUIRE(plate.IsValid());
  // An 8 mm pin through it, ending flush with the plate's top face.
  const CADShape pin =
      k.CreateCylinder(glm::vec3(0, -22, 0), glm::vec3(0, 1, 0), 4.0, 25.0);

  const bool exact = ExactOverlap(plate, glm::mat4(1.0f), pin, glm::mat4(1.0f));
  const auto mesh =
      collide::Overlap(plate, glm::dmat4(1.0), pin, glm::dmat4(1.0));
  INFO("deflection " << mesh.deflection << " mm against a 0.5 mm gap");
  CHECK_FALSE(exact);
  CHECK_FALSE(mesh.intersects);
}

TEST_CASE("A cap that STRADDLES a shaft is clear, not buried in it",
          "[collide]") {
  collide::ClearCache();
  CADKernel& k = CADKernel::Instance();
  // A camshaft, and a bearing cap sitting over it with a saddle notched out.
  // The cap's bounding box NESTS inside the shaft's — it is short, narrow and
  // well within the shaft's length — and its box CENTRE lands in the notch,
  // which is inside the shaft. Testing that centre said the cap was buried in
  // a shaft it merely sits on: `camshaft x cam cap` in a clean engine, where
  // an exact boolean called the same pose clear
  // (generators/README.md#single-cylinder-and-air-cooled-engines).
  // The shaft carries a LOBE, which is what makes its bounding box wide
  // enough to swallow the cap's — without that the boxes do not nest and the
  // containment path is never reached. That is why this needs a camshaft and
  // not a plain bar.
  CADShape shaft =
      k.CreateCylinder(glm::vec3(0, -90, 0), glm::vec3(0, 1, 0), 13.0, 180.0);
  shaft = shaft.Union(
      k.CreateCylinder(glm::vec3(0, -30, 0), glm::vec3(0, 1, 0), 24.0, 16.0));
  CADShape cap = Box({-20, 45, 0}, {20, 59, 14});
  cap = cap.Difference(
      k.CreateCylinder(glm::vec3(0, 40, 0), glm::vec3(0, 1, 0), 17.0, 25.0));
  REQUIRE(shaft.IsValid());
  REQUIRE(cap.IsValid());

  const bool exact = ExactOverlap(shaft, glm::mat4(1.0f), cap, glm::mat4(1.0f));
  const auto mesh =
      collide::Overlap(shaft, glm::dmat4(1.0), cap, glm::dmat4(1.0));
  INFO("deflection " << mesh.deflection << " mm against a 4 mm saddle gap");
  CHECK_FALSE(exact);
  CHECK_FALSE(mesh.intersects);

  // And the containment path it exercises must still WORK: a pin wholly
  // inside a block is a clash, whatever the boxes do. That is the case the
  // box-centre test was written for, and the fix must not lose it.
  CADShape block = Box({-30, -30, -30}, {30, 30, 30});
  const CADShape buried =
      k.CreateCylinder(glm::vec3(0, -10, 0), glm::vec3(0, 1, 0), 3.0, 20.0);
  const auto swallowed =
      collide::Overlap(block, glm::dmat4(1.0), buried, glm::dmat4(1.0));
  CHECK(swallowed.intersects);
}

TEST_CASE("Mesh distance answers what the exact query answers", "[collide]") {
  // The mesh distance is to the TESSELLATIONS, so it is right to within the
  // deflection and no better — that is the whole contract. What makes it
  // worth having is the second half: which FACES could hold the answer, so
  // an exact query can be asked of two of them instead of all of them.
  collide::ClearCache();
  const CADShape a = Box({0, 0, 0}, {10, 10, 10});
  const CADShape b = Box({0, 0, 0}, {10, 10, 10});

  SECTION("a known gap, on flat faces") {
    const collide::Gap gap =
        collide::Nearest(a, glm::dmat4(1.0), b, At(30), 2.0);
    REQUIRE(gap.known);
    CHECK_THAT(gap.distance, WithinAbs(20.0, 1e-9)); // 30 - 10
    // Planar faces are meshed exactly, so this one is not approximate at
    // all; the tolerance is the deflection only where a surface curves.
    CHECK(gap.deflection > 0.0);
    // Several pairs qualify, not one: the +X face holds the answer and the
    // four faces around it share its edges, whose points are the same 20 mm
    // away. That is the selection doing its job — it must not MISS the pair
    // that holds the answer, and a tie is not a miss. They come back
    // NEAREST FIRST, which is what lets a caller stop early.
    REQUIRE_FALSE(gap.pairs.empty());
    CHECK(gap.pairs.size() < 36); // not the whole 6x6 cross product
    CHECK_THAT(gap.pairs.front().distance, WithinAbs(20.0, 1e-9));
    for (size_t i = 1; i < gap.pairs.size(); i++)
      CHECK(gap.pairs[i].distance >= gap.pairs[i - 1].distance);
  }

  SECTION("diagonal, so the answer is a corner") {
    const collide::Gap gap =
        collide::Nearest(a, glm::dmat4(1.0), b, At(20, 20, 20), 2.0);
    REQUIRE(gap.known);
    CHECK_THAT(gap.distance, WithinAbs(std::sqrt(3.0) * 10.0, 1e-9));
  }

  SECTION("touching reads zero, overlapping reads zero") {
    CHECK_THAT(collide::Nearest(a, glm::dmat4(1.0), b, At(10), 2.0).distance,
               WithinAbs(0.0, 1e-9));
    CHECK_THAT(collide::Nearest(a, glm::dmat4(1.0), b, At(5), 2.0).distance,
               WithinAbs(0.0, 1e-9));
  }

  SECTION("curved: within the deflection of the exact answer, and far faster") {
    // Two cylinders side by side. The closest points are in the middle of
    // curved faces, where a tessellation is inscribed — so the mesh reads
    // slightly FAR, by less than the deflection.
    const CADShape c1 =
        CADKernel::Instance().CreateCylinder({0, 0, 0}, {0, 0, 1}, 5, 20);
    const CADShape c2 =
        CADKernel::Instance().CreateCylinder({0, 0, 0}, {0, 0, 1}, 5, 20);
    const collide::Gap gap =
        collide::Nearest(c1, glm::dmat4(1.0), c2, At(60), 2.0);
    REQUIRE(gap.known);
    const double exact = 50.0; // 60 between axes, 5 of radius each
    INFO("mesh " << gap.distance << " exact " << exact << " deflection "
                 << gap.deflection);
    CHECK(gap.distance >= exact - 1e-9);
    CHECK(gap.distance <= exact + 2.0 * gap.deflection);
    CHECK_FALSE(gap.pairs.empty());
  }

  SECTION("a shape with no triangles says so rather than guessing") {
    const collide::Gap gap =
        collide::Nearest(CADShape(), glm::dmat4(1.0), b, At(30), 2.0);
    CHECK_FALSE(gap.known);
  }
}

// A running gap finer than the derived deflection: a 100 mm ring meshes at
// about 0.2 mm, and print-in-place parts run at 0.1 mm a side. The check has
// to be ASKED for finer triangles, and must then actually cut them -- Build
// once took a fraction that changed only the number it reported.
TEST_CASE("A stated deflection is the one the mesh is cut to", "[collide]") {
  collide::ClearCache();
  CADKernel& k = CADKernel::Instance();
  // A ring with a 60 mm bore, and pins 0.1 mm clear of it and 0.05 mm over.
  CADShape ring =
      k.CreateCylinder(glm::vec3(0, 0, 0), glm::vec3(0, 0, 1), 50.0, 10.0);
  ring = ring.Difference(
      k.CreateCylinder(glm::vec3(0, 0, -1), glm::vec3(0, 0, 1), 30.0, 12.0));
  REQUIRE(ring.IsValid());
  const CADShape clear =
      k.CreateCylinder(glm::vec3(0, 0, -5), glm::vec3(0, 0, 1), 29.9, 20.0);
  const CADShape over =
      k.CreateCylinder(glm::vec3(0, 0, -5), glm::vec3(0, 0, 1), 30.05, 20.0);
  REQUIRE_FALSE(ExactOverlap(ring, glm::mat4(1.0f), clear, glm::mat4(1.0f)));
  REQUIRE(ExactOverlap(ring, glm::mat4(1.0f), over, glm::mat4(1.0f)));

  const auto derived = collide::Mesh::Build(ring);
  const double fine = 0.02; // a fifth of the gap
  const auto ringFine = collide::Mesh::Build(ring, fine);
  REQUIRE_FALSE(ringFine->Empty());
  INFO("derived " << derived->Deflection() << " mm, "
                  << derived->TriangleCount() << " triangles; stated "
                  << ringFine->Deflection() << " mm, "
                  << ringFine->TriangleCount() << " triangles");
  CHECK(derived->Deflection() > 0.1); // coarser than the gap: the problem
  CHECK_THAT(ringFine->Deflection(), WithinAbs(fine, 1e-12));
  CHECK(ringFine->TriangleCount() > derived->TriangleCount());

  const auto clearFine = collide::Mesh::Build(clear, fine);
  const auto overFine = collide::Mesh::Build(over, fine);
  CHECK_FALSE(ringFine->Overlaps(glm::dmat4(1.0), *clearFine, glm::dmat4(1.0)));
  CHECK(ringFine->Overlaps(glm::dmat4(1.0), *overFine, glm::dmat4(1.0)));

  // ...and the fine mesh was cut on a copy: the document's own shape still
  // carries the triangulation the renderer drew, not the fine one.
  const auto again = collide::Mesh::Build(ring);
  CHECK(again->TriangleCount() == derived->TriangleCount());
}

// docs/inspect/README.md#touching-is-not-a-clash. Two faces seated on each
// other have coplanar triangles, and the separating-axis test reports any
// two coplanar triangles that overlap in their plane as meeting: a mesh
// check called every seat a clash, where exact interference (volume 0) calls
// it touching. The clock spaced its wheels an end shake apart to get past
// it. Touching is now its own answer, and an overlap deeper than the
// deflection is still a clash -- flush sides included, where no triangle
// pierces another and only the volume tells the two apart.
TEST_CASE("Two blocks face to face touch; overlapped by two deflections "
          "they clash",
          "[collide]") {
  collide::ClearCache();
  const CADShape a = Box({0, 0, 0}, {10, 10, 10});
  const CADShape b = Box({0, 0, 0}, {10, 10, 10});
  const collide::Result seated =
      collide::Overlap(a, glm::dmat4(1.0), b, At(10));
  const double d = seated.deflection;
  REQUIRE(d > 0.0);
  CHECK(seated.touching);
  CHECK_FALSE(seated.intersects);
  CHECK_FALSE(ExactOverlap(a, glm::mat4(1.0), b, glm::mat4(At(10))));

  // Flush sides, sunk end to end by twice the deflection.
  const collide::Result sunk =
      collide::Overlap(a, glm::dmat4(1.0), b, At(10 - 2 * d));
  CHECK(sunk.intersects);
  CHECK_FALSE(sunk.touching);
  CHECK(ExactOverlap(a, glm::mat4(1.0), b, glm::mat4(At(10 - 2 * d))));

  // Apart by a little more than nothing: clear.
  const collide::Result apart =
      collide::Overlap(a, glm::dmat4(1.0), b, At(10 + 0.5));
  CHECK_FALSE(apart.intersects);
  CHECK_FALSE(apart.touching);
}

TEST_CASE("A small block seated on a big one touches; sunk into it, it "
          "clashes",
          "[collide]") {
  collide::ClearCache();
  const CADShape big = Box({0, 0, 0}, {40, 40, 10});
  const CADShape small = Box({0, 0, 0}, {6, 6, 6});
  const collide::Result seated =
      collide::Overlap(big, glm::dmat4(1.0), small, At(5, 7, 10));
  const double d = seated.deflection;
  CHECK(seated.touching);
  CHECK_FALSE(seated.intersects);
  const collide::Result sunk =
      collide::Overlap(big, glm::dmat4(1.0), small, At(5, 7, 10 - 2 * d));
  CHECK(sunk.intersects);
  CHECK(ExactOverlap(big, glm::mat4(1.0), small,
                     glm::mat4(At(5, 7, 10 - 2 * d))));
  // Seated with a side flush with the big block's side.
  CHECK(collide::Overlap(big, glm::dmat4(1.0), small, At(0, 7, 10)).touching);
  CHECK(collide::Overlap(big, glm::dmat4(1.0), small, At(0, 7, 10 - 2 * d))
            .intersects);
}

// The distance alone, pruned at a bound and seeded with the last pose's
// nearest triangles (a clearance over a motion study's samples,
// docs/inspect/README.md#clearance-over-a-motion-study): the same distance
// as the unpruned walk at every pose, infinity where nothing is under the
// bound.
TEST_CASE("A seeded, bounded distance is the walk's own", "[collide]") {
  collide::ClearCache();
  const CADShape a = CADKernel::Instance().CreateSphere(glm::dvec3(0.0), 10.0);
  const CADShape b = Box({-30, -5, -5}, {-15, 5, 5});
  collide::Mesh::TriSeed seed;
  double smallest = std::numeric_limits<double>::infinity();
  for (int k = 0; k <= 40; ++k) {
    // B swings round A on a circle of 25 mm, rising and falling.
    const double t = 0.15 * k;
    glm::dmat4 xb = glm::rotate(glm::dmat4(1.0), t, glm::dvec3(0, 0, 1));
    xb = glm::translate(glm::dmat4(1.0), glm::dvec3(0, 0, 3.0 * std::sin(t))) *
         xb;
    const collide::Gap plain = collide::Distance(a, glm::dmat4(1.0), b, xb);
    const collide::Gap seeded =
        collide::Distance(a, glm::dmat4(1.0), b, xb,
                          std::numeric_limits<double>::infinity(), &seed);
    REQUIRE(plain.known);
    CHECK_THAT(seeded.distance, WithinAbs(plain.distance, 1e-12));
    // Bounded at the smallest so far: the distance when under it, else
    // nothing.
    const collide::Gap bounded =
        collide::Distance(a, glm::dmat4(1.0), b, xb, smallest);
    if (plain.distance < smallest)
      CHECK_THAT(bounded.distance, WithinAbs(plain.distance, 1e-12));
    else
      CHECK(std::isinf(bounded.distance));
    smallest = std::min(smallest, plain.distance);
    // And the face-pair walk agrees.
    CHECK_THAT(collide::Nearest(a, glm::dmat4(1.0), b, xb, 2.0).distance,
               WithinAbs(plain.distance, 1e-12));
  }
}

// A point against one mesh: its distance (pruned at a bound) and whether it
// is inside, down the tree -- what the cavity check asks of a skin's
// tessellation before it classifies a point exactly
// (docs/inspect/README.md#the-cavity-check-asks-the-mesh-first).
TEST_CASE("A point's distance to a mesh and whether it is inside",
          "[collide]") {
  const CADShape s = CADKernel::Instance().CreateSphere(glm::dvec3(0.0), 10.0);
  const auto m = collide::Mesh::Build(s, 0.01);
  REQUIRE(m);
  const double tol = m->Deflection();
  for (int k = 0; k < 200; ++k) {
    // Points on a spiral from the centre out past the surface.
    const double r = 0.1 * k, t = 0.7 * k, u = 0.37 * k;
    const glm::dvec3 p(r * std::cos(t) * std::cos(u),
                       r * std::sin(t) * std::cos(u), r * std::sin(u));
    if (std::abs(r - 10.0) < 4.0 * tol)
      continue; // within the tessellation's reach of the surface
    INFO("r " << r);
    CHECK(m->Contains(p) == (r < 10.0));
    // A triangle's middle sags past the chord deflection a little.
    CHECK_THAT(m->DistanceTo(p), WithinAbs(std::abs(r - 10.0), 4.0 * tol));
    // Bounded: nothing under a bound below the distance.
    if (0.5 * std::abs(r - 10.0) > 4.0 * tol)
      CHECK(std::isinf(m->DistanceTo(p, 0.5 * std::abs(r - 10.0) - 4.0 * tol)));
  }
}

TEST_CASE("Meshes warmed side by side are the ones warmed one by one",
          "[collide]") {
  // collide::WarmAll
  // (docs/inspect/README.md#a-sweep-meshes-its-bodies-side-by-side): a sweep's
  // bodies meshed on every core before its workers start. A mesher writes its
  // triangulation into the TShape, so shapes that share topology are meshed by
  // one worker in the order given, and every mesh must be the one a one-thread
  // pass builds: two placements of one part (the second re-meshes or reuses
  // what the first left, by its own deflection), a body and a compound holding
  // it, and bodies that share nothing.
  auto& k = CADKernel::Instance();
  const auto build = [&] {
    std::vector<CADShape> shapes;
    const CADShape part =
        k.CreateCylinder(glm::dvec3(0.0), glm::dvec3(0, 0, 1), 6.0, 120.0);
    // Its box, and so its deflection, changes with the turn.
    for (const double deg : {0.0, 45.0, 90.0, 20.0})
      shapes.push_back(part.Transformed(glm::rotate(
          At(40.0 * deg, 0.0, 0.0), glm::radians(deg), glm::dvec3(0, 1, 0))));
    const CADShape ball = k.CreateSphere(glm::dvec3(0, 300, 0), 25.0);
    const CADShape rod = k.CreateCylinder(glm::dvec3(0, 300, 0),
                                          glm::dvec3(1, 0, 0), 3.0, 400.0);
    shapes.push_back(CADShape::CompoundOf({ball, rod})); // shares both
    shapes.push_back(ball);
    shapes.push_back(rod);
    for (int i = 0; i < 12; i++)
      shapes.push_back(k.CreateSphere(glm::dvec3(60.0 * i, -200, 0), 5.0 + i));
    return shapes;
  };
  struct Read {
    size_t triangles;
    double deflection;
    glm::dvec3 lo, hi;
    double toFirst; // the mesh distance to the first shape's mesh
    bool operator==(const Read&) const = default;
  };
  const auto read = [](const std::vector<CADShape>& shapes) {
    std::vector<Read> out;
    const auto first = collide::Cached(shapes[0]);
    for (const CADShape& s : shapes) {
      const auto m = collide::Cached(s);
      out.push_back(
          {m->TriangleCount(), m->Deflection(), m->Min(), m->Max(),
           m->Closest(glm::dmat4(1.0), *first, glm::dmat4(1.0),
                      std::numeric_limits<double>::infinity(), nullptr)
               .distance});
    }
    return out;
  };
  // One by one, in order: what a sweep's warm did.
  collide::ClearCache();
  const std::vector<CADShape> serial = build();
  for (const CADShape& s : serial)
    collide::Warm(s);
  const std::vector<Read> expected = read(serial);
  // Side by side, on every core and on three threads.
  for (const char* threads : {static_cast<const char*>(nullptr), "3"}) {
    collide::ClearCache();
    const std::vector<CADShape> shapes = build();
    std::vector<const CADShape*> ptrs;
    for (const CADShape& s : shapes)
      ptrs.push_back(&s);
    if (threads != nullptr)
      setenv("LOBOLE_SWEEP_THREADS", threads, 1);
    collide::WarmAll(ptrs);
    unsetenv("LOBOLE_SWEEP_THREADS");
    const std::vector<Read> got = read(shapes);
    REQUIRE(got.size() == expected.size());
    for (size_t i = 0; i < got.size(); i++) {
      INFO("shape " << i << ": " << got[i].triangles << " triangles, "
                    << expected[i].triangles << " one by one");
      CHECK(got[i] == expected[i]);
    }
  }
  // A stop asked before each shape: nothing after it is meshed here, and
  // what was left is built by whoever asks, the same mesh.
  collide::ClearCache();
  const std::vector<CADShape> stopped = build();
  std::vector<const CADShape*> ptrs;
  for (const CADShape& s : stopped)
    ptrs.push_back(&s);
  collide::WarmAll(ptrs, [] { return true; });
  CHECK(collide::CacheSize() == 0);
  collide::ClearCache();
}

TEST_CASE("A body meshed on a copy has the mesh it has in place, and is not "
          "touched",
          "[collide][route]") {
  // docs/assemblies/routing.md#over-a-motion: a job's worker meshes copies
  // taken on the main thread. A body often carries a triangulation already
  // (the frame's, or its neighbour's along a shared edge), which a mesher
  // keeps where it is fine enough: a copy without it is another mesh, and a
  // route's clearance on the car moved 0.006 mm with who meshed first.
  auto& k = CADKernel::Instance();
  const auto build = [&](bool carried) {
    const CADShape s =
        k.CreateCylinder(glm::dvec3(0.0), glm::dvec3(0, 0, 1), 6.0, 120.0);
    if (carried)
      (void)s.GenerateMesh(0.005);
    return s;
  };
  for (const bool carried : {false, true}) {
    INFO((carried ? "carrying a finer triangulation" : "never meshed"));
    collide::ClearCache();
    const CADShape inPlace = build(carried);
    const size_t expected = collide::Cached(inPlace)->TriangleCount();
    const CADShape body = build(carried);
    collide::ShapeCopies copies;
    collide::CopyUnmeshed({&body, &body, &inPlace}, copies);
    CHECK(copies.of.size() == 1); // one has its mesh, one is named twice
    CHECK(collide::Find(body) == nullptr);
    collide::WarmOnCopies({&body}, copies);
    const auto got = collide::Find(body);
    REQUIRE(got);
    CHECK(got->TriangleCount() == expected);
    // the body itself was not meshed
    if (!carried)
      for (TopExp_Explorer f(body.GetShape(), TopAbs_FACE); f.More();
           f.Next()) {
        TopLoc_Location at;
        CHECK(BRep_Tool::Triangulation(TopoDS::Face(f.Current()), at).IsNull());
      }
  }
  collide::ClearCache();
}

TEST_CASE("A triangle beyond the other's plane is passed over, and every "
          "distance is the one measuring all of them gives",
          "[collide]") {
  // docs/inspect/README.md#a-triangle-beyond-the-others-plane. A tube's
  // side is strips its whole length, so every strip's box is the tube's and
  // the boxes pass over nothing: a tab beside a diagonal tube had each of
  // its triangles measured against each strip. One wholly beyond the
  // other's plane by more than the best distance in hand cannot beat it,
  // which a few dot products tell -- and the walk's answers (the distance,
  // which faces hold it, every face pair within a cut-off and its distance)
  // must be the ones the full measure gives, to the bit.
  auto& k = CADKernel::Instance();
  const CADShape tube = k.CreateCylinder(
      glm::dvec3(0.0), glm::normalize(glm::dvec3(1, 1, 0.5)), 12.7, 600.0);
  const CADShape tab = Box({150, -60, 20}, {180, -20, 24});
  const CADShape bore =
      k.CreateBox(glm::dvec3(-30, -30, 0), glm::dvec3(30, 30, 20))
          .Difference(k.CreateCylinder(glm::dvec3(0, 0, -1),
                                       glm::dvec3(0, 0, 1), 20.0, 22.0));
  const CADShape shaft =
      k.CreateCylinder(glm::dvec3(0.1, 0, 0), glm::dvec3(0, 0, 1), 19.5, 20.0);
  const CADShape ball = k.CreateSphere(glm::dvec3(0, 0, 80), 30.0);
  struct Case {
    const char* name;
    const CADShape* a;
    const CADShape* b;
    glm::dmat4 xfB;
  };
  const glm::dmat4 I(1.0);
  const glm::dmat4 turned = glm::rotate(At(3.0, -2.0, 1.0), glm::radians(37.0),
                                        glm::normalize(glm::dvec3(1, 2, 3)));
  uint64_t tabWith = 0, tabWithout = 0, ballWith = 0, ballWithout = 0;
  uint64_t tabAnyWith = 0, tabAnyWithout = 0;
  for (const Case& c :
       {Case{"tab beside a diagonal tube", &tab, &tube, I},
        Case{"the same, the tube turned", &tab, &tube, turned},
        Case{"shaft in its bore", &bore, &shaft, I},
        Case{"ball over the bore", &bore, &ball, I},
        Case{"tube through the ball", &ball, &tube, At(0, 0, 60)},
        Case{"two tubes crossing apart", &tube, &tube,
             glm::rotate(At(0, 0, 90), glm::radians(80.0),
                         glm::dvec3(0, 0, 1))}}) {
    INFO(c.name);
    const auto ma = collide::Cached(*c.a);
    const auto mb = collide::Cached(*c.b);
    REQUIRE((ma && mb && !ma->Empty() && !mb->Empty()));
    struct Read {
      collide::Mesh::FacePair closest;
      collide::Mesh::Near near;
      std::vector<collide::Mesh::FacePair> within;
      // AnyWithin (measure's within_mm) at cut-offs either side of the
      // distance: the first pair within, or none, and the pairs it measured
      std::vector<std::optional<collide::Mesh::FacePair>> any;
      uint64_t tests, anyTests;
    };
    const auto read = [&](bool planes) {
      collide::testing::PlaneBound(planes);
      const uint64_t before = collide::testing::TriangleTests();
      Read r;
      r.closest = ma->Closest(I, *mb, c.xfB);
      r.near = ma->Nearest(I, *mb, c.xfB, 2.0 * ma->Deflection());
      r.within = ma->PairsWithin(I, *mb, c.xfB, 5.0);
      r.tests = collide::testing::TriangleTests() - before;
      const double d = ma->Closest(I, *mb, c.xfB).distance;
      for (const double cut :
           {0.0, 0.5 * d, 0.999 * d, 1.001 * d, d + 0.1, 2.0 * d + 1.0})
        r.any.push_back(ma->AnyWithin(I, *mb, c.xfB, cut));
      r.anyTests = collide::testing::TriangleTests() - before - r.tests;
      collide::testing::PlaneBound(true);
      return r;
    };
    const Read full = read(false);
    const Read got = read(true);
    const auto same = [](const collide::Mesh::FacePair& x,
                         const collide::Mesh::FacePair& y) {
      return x.a == y.a && x.b == y.b && x.distance == y.distance;
    };
    CHECK(same(got.closest, full.closest));
    CHECK(got.near.distance == full.near.distance);
    REQUIRE(got.near.pairs.size() == full.near.pairs.size());
    for (size_t i = 0; i < got.near.pairs.size(); i++)
      CHECK(same(got.near.pairs[i], full.near.pairs[i]));
    REQUIRE(got.within.size() == full.within.size());
    for (size_t i = 0; i < got.within.size(); i++)
      CHECK(same(got.within[i], full.within[i]));
    REQUIRE(got.any.size() == full.any.size());
    for (size_t i = 0; i < got.any.size(); i++) {
      REQUIRE(got.any[i].has_value() == full.any[i].has_value());
      if (got.any[i])
        CHECK(same(*got.any[i], *full.any[i]));
    }
    INFO(got.tests << " triangle pairs measured, " << full.tests
                   << " without the planes; AnyWithin " << got.anyTests
                   << " against " << full.anyTests);
    CHECK(got.tests <= full.tests);
    CHECK(got.anyTests <= full.anyTests);
    if (c.a == &tab && c.xfB == I) {
      tabWith = got.tests;
      tabWithout = full.tests;
      tabAnyWith = got.anyTests;
      tabAnyWithout = full.anyTests;
    }
    if (c.a == &ball && c.b == &tube) {
      ballWith = got.tests;
      ballWithout = full.tests;
    }
  }
  // The cost, as work. The strips on the tube's far side are beyond the
  // tab's reach by their own planes; the ones on its flanks are not (their
  // planes pass through the tab), so this is a share and not an order of
  // magnitude: measured 3160 of 4544 pairs for the tab, 30534 of 143712 for
  // the tube through the ball.
  INFO("tab beside the tube: " << tabWith << " against " << tabWithout
                               << "; tube through the ball: " << ballWith
                               << " against " << ballWithout);
  CHECK(tabWith * 5 < tabWithout * 4);
  CHECK(ballWith * 2 < ballWithout);
  // AnyWithin's leaves prune the same way, the first pair within unchanged.
  INFO("AnyWithin, tab beside the tube: " << tabAnyWith << " against "
                                          << tabAnyWithout);
  CHECK(tabAnyWith * 5 < tabAnyWithout * 4);
}

TEST_CASE("The faces near a line are the same with the far triangles passed "
          "over",
          "[collide][sight]") {
  // Seen along the line, a triangle an edge's line holds further off than
  // the radius is not measured; nor is one whose face is listed already.
  auto& k = CADKernel::Instance();
  const CADShape bore =
      k.CreateBox(glm::dvec3(-30, -30, 0), glm::dvec3(30, 30, 20))
          .Difference(k.CreateCylinder(glm::dvec3(0, 0, -1),
                                       glm::dvec3(0, 0, 1), 20.0, 22.0));
  const CADShape tube = k.CreateCylinder(
      glm::dvec3(0.0), glm::normalize(glm::dvec3(1, 1, 0.5)), 12.7, 600.0);
  const CADShape ball = k.CreateSphere(glm::dvec3(0, 0, 10), 25.0);
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> u(-1.0, 1.0);
  for (const CADShape* shape : {&bore, &tube, &ball}) {
    const auto mesh = collide::Cached(*shape);
    REQUIRE((mesh && !mesh->Empty()));
    const glm::dvec3 mid = 0.5 * (mesh->Min() + mesh->Max());
    const glm::dvec3 half = 0.5 * (mesh->Max() - mesh->Min());
    uint64_t with = 0, without = 0;
    size_t near = 0;
    for (int i = 0; i < 4000; i++) {
      glm::dvec3 p = mid + 1.6 * half * glm::dvec3(u(rng), u(rng), u(rng));
      glm::dvec3 q = mid + 1.6 * half * glm::dvec3(u(rng), u(rng), u(rng));
      if (i % 5 == 0) // along an axis: edge on to the planar faces
        q[(i / 5) % 3] = p[(i / 5) % 3];
      if (i % 7 == 0) // square to two axes at once
        q = p + glm::dvec3(0, 0, 90.0 * u(rng));
      const double radius = i % 3 == 0 ? 2.0 : mesh->Deflection();
      const auto read = [&](bool bound, uint64_t& tests) {
        collide::testing::NearBound(bound);
        const uint64_t before = collide::testing::NearTests();
        std::vector<uint32_t> faces;
        (void)mesh->SegmentNearFaces(p, q, radius, faces);
        tests += collide::testing::NearTests() - before;
        collide::testing::NearBound(true);
        return faces;
      };
      const std::vector<uint32_t> full = read(false, without);
      const std::vector<uint32_t> got = read(true, with);
      REQUIRE(got == full); // the faces, and their order
      near += full.empty() ? 0 : 1;
    }
    INFO(with << " measured, " << without << " without the bound, " << near
              << " lines near a face");
    CHECK(near > 200);
    CHECK(with * 2 < without);
  }
}
