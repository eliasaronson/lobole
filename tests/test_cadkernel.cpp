// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "CostCheck.h"
#include "core/features/ImportFeature.h"
#include "ui/CreateActions.h"
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "cad/CADKernel.h"

#include "cad/MeshExport.h"
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRep_Tool.hxx>
#include <Poly_Triangulation.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <algorithm>
#include <ctime>
#include <gp_Ax2.hxx>

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <unistd.h>

using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

TEST_CASE("CreateBox produces a valid solid with correct volume",
          "[kernel][primitives]") {
  CADShape box = CADKernel::Instance().CreateBox(2.0, 3.0, 4.0);
  REQUIRE(box.IsValid());
  CHECK_THAT(box.Volume(), WithinRel(24.0, 1e-6));

  glm::dvec3 min, max;
  box.GetBoundingBox(min, max);
  CHECK_THAT(max.x - min.x, WithinRel(2.0, 1e-4));
  CHECK_THAT(max.y - min.y, WithinRel(3.0, 1e-4));
  CHECK_THAT(max.z - min.z, WithinRel(4.0, 1e-4));
}

TEST_CASE("CreateBox from two corners", "[kernel][primitives]") {
  CADShape box = CADKernel::Instance().CreateBox(glm::dvec3(-1, -1, -1),
                                                 glm::dvec3(1, 1, 1));
  REQUIRE(box.IsValid());
  CHECK_THAT(box.Volume(), WithinRel(8.0, 1e-6));
}

TEST_CASE("CreateBox rejects degenerate dimensions", "[kernel][primitives]") {
  CADShape box = CADKernel::Instance().CreateBox(0.0, 1.0, 1.0);
  CHECK_FALSE(box.IsValid());
}

TEST_CASE("CreateSphere volume", "[kernel][primitives]") {
  const double r = 1.5;
  CADShape sphere = CADKernel::Instance().CreateSphere(glm::dvec3(0), r);
  REQUIRE(sphere.IsValid());
  const double expected = 4.0 / 3.0 * 3.14159265358979 * r * r * r;
  CHECK_THAT(sphere.Volume(), WithinRel(expected, 1e-4));
}

TEST_CASE("CreateCylinder volume", "[kernel][primitives]") {
  const double r = 1.0, h = 2.0;
  CADShape cyl = CADKernel::Instance().CreateCylinder(
      glm::dvec3(0), glm::dvec3(0, 0, 1), r, h);
  REQUIRE(cyl.IsValid());
  const double expected = 3.14159265358979 * r * r * h;
  CHECK_THAT(cyl.Volume(), WithinRel(expected, 1e-4));
}

TEST_CASE("FaceSnapPoints finds a cylinder's circle centre", "[kernel]") {
  // A cylinder about +Z at the origin: its flat cap faces each have one
  // circular edge, centered on the axis (A2.5 connector inference).
  const double r = 1.0, h = 2.0;
  CADShape cyl = CADKernel::Instance().CreateCylinder(
      glm::dvec3(0), glm::dvec3(0, 0, 1), r, h);
  REQUIRE(cyl.IsValid());

  // Find a planar cap face (the flat end), and confirm it reports a circle
  // center on the Z axis.
  bool foundCap = false;
  for (int f = 0; f < 8 && !foundCap; f++) {
    glm::dvec3 c, n, u;
    if (!cyl.FacePlane(f, c, n, u))
      continue; // skip the curved side
    std::vector<CADShape::FaceSnap> snaps;
    cyl.FaceSnapPoints(f, snaps);
    const auto circle = std::find_if(
        snaps.begin(), snaps.end(),
        [](const CADShape::FaceSnap& s) { return s.circleCenter; });
    if (circle == snaps.end())
      continue;
    foundCap = true;
    CHECK_THAT(circle->point.x, WithinAbs(0.0, 1e-6)); // on the axis
    CHECK_THAT(circle->point.y, WithinAbs(0.0, 1e-6));
    // EdgeSnapPoint — the single-edge path the solve still uses — agrees
    // with the batched one, so the two cannot drift.
    glm::dvec3 snap;
    REQUIRE(cyl.EdgeSnapPoint(circle->edgeIndex, snap));
    CHECK_THAT(snap.x, WithinAbs(circle->point.x, 1e-6));
    CHECK_THAT(snap.y, WithinAbs(circle->point.y, 1e-6));
    CHECK_THAT(snap.z, WithinAbs(circle->point.z, 1e-6));
  }
  CHECK(foundCap);
}

TEST_CASE("FaceSnapPoints exposes box-edge midpoint snaps", "[kernel]") {
  CADShape box = CADKernel::Instance().CreateBox(2.0, 2.0, 2.0);
  REQUIRE(box.IsValid());

  bool foundFace = false;
  for (int face = 0; face < 8 && !foundFace; ++face) {
    glm::dvec3 center, normal, uAxis;
    if (!box.FacePlane(face, center, normal, uAxis))
      continue;
    std::vector<CADShape::FaceSnap> snaps;
    box.FaceSnapPoints(face, snaps);
    if (snaps.empty())
      continue;
    foundFace = true;
    CHECK(snaps.size() == 4);
    for (const CADShape::FaceSnap& snap : snaps) {
      CHECK_FALSE(snap.circleCenter); // a box has no round edges
      CHECK(std::isfinite(snap.point.x));
      CHECK(std::isfinite(snap.point.y));
      CHECK(std::isfinite(snap.point.z));
      glm::dvec3 midpoint;
      REQUIRE(box.EdgeSnapPoint(snap.edgeIndex, midpoint));
      CHECK_THAT(midpoint.x, WithinAbs(snap.point.x, 1e-9));
    }
  }
  CHECK(foundFace);
}

TEST_CASE("FaceCorners names a corner by its two edges", "[kernel]") {
  // A corner has no stable name of its own — the ElementMap names faces and
  // edges, not vertices — so it is named by the two edges that meet there,
  // both of which do.
  CADShape box = CADKernel::Instance().CreateBox(2.0, 3.0, 4.0);
  REQUIRE(box.IsValid());

  int facesSeen = 0;
  for (int f = 0; f < 6; f++) {
    std::vector<CADShape::FaceCorner> corners;
    box.FaceCorners(f, corners);
    if (corners.empty())
      continue;
    facesSeen++;
    CHECK(corners.size() == 4); // a quad face has four corners
    for (const CADShape::FaceCorner& c : corners) {
      CHECK(c.edgeA < c.edgeB); // normalised, so the pair is one key
      // The stored pair resolves back to the same point — this is the whole
      // premise: two named edges are enough to find the corner again.
      glm::dvec3 resolved;
      REQUIRE(box.CornerPoint(c.edgeA, c.edgeB, resolved));
      CHECK_THAT(resolved.x, WithinAbs(c.point.x, 1e-9));
      CHECK_THAT(resolved.y, WithinAbs(c.point.y, 1e-9));
      CHECK_THAT(resolved.z, WithinAbs(c.point.z, 1e-9));
      // A box corner is a corner of its bounding box.
      CHECK(((std::abs(c.point.x) < 1e-9 || std::abs(c.point.x - 2.0) < 1e-9)));
      CHECK(((std::abs(c.point.y) < 1e-9 || std::abs(c.point.y - 3.0) < 1e-9)));
    }
  }
  CHECK(facesSeen == 6);

  // Two edges that do not meet name no corner, and a degenerate pair is
  // refused rather than answered.
  glm::dvec3 nowhere;
  CHECK_FALSE(box.CornerPoint(0, 0, nowhere));
  CHECK_FALSE(box.CornerPoint(-1, 3, nowhere));
}

TEST_CASE("FaceCorners refuses an ambiguous edge pair", "[kernel]") {
  // A cylinder's wall is bounded by two circles and a seam counted twice; one
  // of those pairs meets at TWO vertices, so it names two points and
  // therefore neither. Not hypothetical — it is the first curved face anyone
  // hovers, which is why the refusal is day-one and not later hardening.
  CADShape cyl = CADKernel::Instance().CreateCylinder(
      glm::dvec3(0), glm::dvec3(0, 0, 1), 5.0, 10.0);
  REQUIRE(cyl.IsValid());

  bool sawWall = false;
  for (int f = 0; f < 3; f++) {
    glm::dvec3 c, n, u;
    if (cyl.FacePlane(f, c, n, u))
      continue; // a flat cap
    sawWall = true;
    std::vector<CADShape::FaceCorner> corners;
    cyl.FaceCorners(f, corners);
    // Whatever survives must be unambiguous: every reported pair resolves to
    // exactly one point.
    for (const CADShape::FaceCorner& corner : corners) {
      glm::dvec3 resolved;
      CHECK(cyl.CornerPoint(corner.edgeA, corner.edgeB, resolved));
    }
  }
  CHECK(sawWall);

  // A flat cap is bounded by ONE closed circular edge: no two edges meet, so
  // no corner. Its snap point is the circle centre, which it already had.
  for (int f = 0; f < 3; f++) {
    glm::dvec3 c, n, u;
    if (!cyl.FacePlane(f, c, n, u))
      continue;
    std::vector<CADShape::FaceCorner> corners;
    cyl.FaceCorners(f, corners);
    CHECK(corners.empty());
  }
}

TEST_CASE("FaceSnapPoints stays linear on a drilled plate", "[kernel][slow]") {
  // The regression this exists for: FaceSnapPoints replaced three calls that
  // each mapped every edge of the WHOLE BODY — one of them once PER EDGE,
  // from inside the caller's loop over a face's edges. The mate tool resolves
  // this every frame while hovering, so a plate covered in holes cost
  // 10 ms/frame at 144 holes and 88 ms at 400. See
  // docs/assemblies/README.md#snap-points-while-hovering.
  //
  // A box cannot catch it. The cost is the PRODUCT of the face's edge count
  // and the body's, so it needs a face that carries many edges on a body that
  // has many more — which is what a drilled plate is.
  CADShape plate = CADKernel::Instance().CreateBox(400.0, 20.0, 400.0);
  REQUIRE(plate.IsValid());
  constexpr int kPerSide = 12; // 144 holes
  for (int i = 0; i < kPerSide; i++)
    for (int j = 0; j < kPerSide; j++) {
      const CADShape drill = CADKernel::Instance().CreateCylinder(
          glm::dvec3(20.0 + i * 360.0 / kPerSide, -5.0,
                     20.0 + j * 360.0 / kPerSide),
          glm::dvec3(0, 1, 0), 6.0, 30.0);
      plate = plate.Difference(drill);
    }
  REQUIRE(plate.IsValid());

  // The drilled face: the one carrying every hole's rim.
  int worst = -1;
  size_t worstEdges = 0;
  for (int f = 0; f < 500; f++) {
    std::vector<CADShape::FaceSnap> snaps;
    plate.FaceSnapPoints(f, snaps);
    if (snaps.size() > worstEdges) {
      worstEdges = snaps.size();
      worst = f;
    }
  }
  REQUIRE(worst >= 0);
  CHECK(worstEdges > 100); // 4 outline + one rim per hole

  // CPU time, not wall clock: on a machine loaded by other work the wall
  // clock counts their time too, and a full suite beside four builds read
  // 2.02 ms here.
  const std::clock_t t0 = std::clock();
  constexpr int kFrames = 30;
  for (int f = 0; f < kFrames; f++) {
    std::vector<CADShape::FaceSnap> snaps;
    plate.FaceSnapPoints(worst, snaps);
    CHECK(snaps.size() == worstEdges);
  }
  const double msPerFrame =
      1000.0 * double(std::clock() - t0) / CLOCKS_PER_SEC / kFrames;
  INFO("FaceSnapPoints on a " << worstEdges << "-edge face: " << msPerFrame
                              << " ms");
  // Measured at 0.16 ms once the map is built once; 10 ms when it was built
  // per edge. The bound is deliberately far from BOTH — 12x the real cost, a
  // fifth of the broken one — so a slow machine cannot fail it and a return
  // to quadratic cannot pass it.
  CHECK_COST(msPerFrame < 2.0);
}

TEST_CASE("Boolean union of overlapping boxes", "[kernel][booleans]") {
  CADKernel& k = CADKernel::Instance();
  CADShape a = k.CreateBox(glm::dvec3(0, 0, 0), glm::dvec3(2, 2, 2));
  CADShape b = k.CreateBox(glm::dvec3(1, 0, 0), glm::dvec3(3, 2, 2));

  CADShape u = a.Union(b);
  REQUIRE(u.IsValid());
  // Two 8-unit boxes overlapping in a 1x2x2 = 4 unit region
  CHECK_THAT(u.Volume(), WithinRel(12.0, 1e-6));
}

TEST_CASE("Boolean intersection of overlapping boxes", "[kernel][booleans]") {
  CADKernel& k = CADKernel::Instance();
  CADShape a = k.CreateBox(glm::dvec3(0, 0, 0), glm::dvec3(2, 2, 2));
  CADShape b = k.CreateBox(glm::dvec3(1, 0, 0), glm::dvec3(3, 2, 2));

  CADShape i = a.Intersection(b);
  REQUIRE(i.IsValid());
  CHECK_THAT(i.Volume(), WithinRel(4.0, 1e-6));
}

TEST_CASE("Boolean difference of overlapping boxes", "[kernel][booleans]") {
  CADKernel& k = CADKernel::Instance();
  CADShape a = k.CreateBox(glm::dvec3(0, 0, 0), glm::dvec3(2, 2, 2));
  CADShape b = k.CreateBox(glm::dvec3(1, 0, 0), glm::dvec3(3, 2, 2));

  CADShape d = a.Difference(b);
  REQUIRE(d.IsValid());
  CHECK_THAT(d.Volume(), WithinRel(4.0, 1e-6));
}

TEST_CASE("Translate moves the bounding box", "[kernel][transform]") {
  CADShape box =
      CADKernel::Instance().CreateBox(glm::dvec3(0), glm::dvec3(1, 1, 1));
  box.Translate(glm::dvec3(10, 0, 0));

  glm::dvec3 min, max;
  box.GetBoundingBox(min, max);
  CHECK_THAT(min.x, WithinRel(10.0, 1e-3));
  CHECK_THAT(max.x, WithinRel(11.0, 1e-3));
  CHECK_THAT(box.Volume(), WithinRel(1.0, 1e-6));
}

TEST_CASE("an in-place transform forgets the memoized bounding box",
          "[kernel][bbox]") {
  // GetBoundingBox remembers its answer on the shape. The five transforms
  // that replace the shape IN PLACE are the only way that answer can become
  // a lie, so each is asked before and after: a memo that survived one of
  // them would report where the body USED to be, and CAM would cut it there.
  const auto span = [](const CADShape& s) {
    glm::dvec3 lo(0.0), hi(0.0);
    s.GetBoundingBox(lo, hi);
    return std::pair<glm::dvec3, glm::dvec3>(lo, hi);
  };

  SECTION("Translate") {
    CADShape b = CADKernel::Instance().CreateBox(glm::dvec3(0), glm::dvec3(1));
    CHECK_THAT(span(b).first.x, WithinAbs(0.0, 1e-4)); // warms the memo
    b.Translate(glm::dvec3(10, 0, 0));
    CHECK_THAT(span(b).first.x, WithinAbs(10.0, 1e-3));
    CHECK_THAT(span(b).second.x, WithinAbs(11.0, 1e-3));
  }
  SECTION("Rotate") {
    CADShape b = CADKernel::Instance().CreateBox(glm::dvec3(0), glm::dvec3(1));
    CHECK_THAT(span(b).second.x, WithinAbs(1.0, 1e-4));
    b.Rotate(glm::dvec3(0, 0, 1), 3.14159265358979 / 2.0);
    // A quarter turn about +Z puts the x span where the y span was, negated.
    CHECK_THAT(span(b).first.x, WithinAbs(-1.0, 1e-3));
    CHECK_THAT(span(b).second.x, WithinAbs(0.0, 1e-3));
  }
  SECTION("Scale") {
    CADShape b = CADKernel::Instance().CreateBox(glm::dvec3(0), glm::dvec3(1));
    CHECK_THAT(span(b).second.z, WithinAbs(1.0, 1e-4));
    b.Scale(3.0);
    CHECK_THAT(span(b).second.z, WithinAbs(3.0, 1e-3));
  }
  SECTION("RotateAbout") {
    CADShape b = CADKernel::Instance().CreateBox(glm::dvec3(0), glm::dvec3(1));
    CHECK_THAT(span(b).first.y, WithinAbs(0.0, 1e-4));
    b.RotateAbout(glm::dvec3(10, 0, 0), glm::dvec3(0, 0, 1),
                  3.14159265358979 / 2.0);
    // A quarter turn about the pivot at (10,0,0) swings the unit box round
    // to x 9..10, y -10..-9.
    CHECK_THAT(span(b).first.y, WithinAbs(-10.0, 1e-3));
    CHECK_THAT(span(b).second.y, WithinAbs(-9.0, 1e-3));
    CHECK_THAT(span(b).first.x, WithinAbs(9.0, 1e-3));
  }
  SECTION("Mirror") {
    CADShape b = CADKernel::Instance().CreateBox(glm::dvec3(0), glm::dvec3(1));
    CHECK_THAT(span(b).second.x, WithinAbs(1.0, 1e-4));
    b.Mirror(glm::dvec3(0), glm::dvec3(1, 0, 0));
    CHECK_THAT(span(b).first.x, WithinAbs(-1.0, 1e-3));
    CHECK_THAT(span(b).second.x, WithinAbs(0.0, 1e-3));
  }
}

TEST_CASE("the two bounding-box flavours keep their own memo",
          "[kernel][bbox]") {
  // Conservative and tight are separate answers with separate slots. Asking
  // one must not hand back the other's box — on a swept or B-spline surface
  // they differ by tens of percent, which is exactly where it would matter.
  CADShape s = CADKernel::Instance().CreateSphere(glm::dvec3(0, 0, 0), 5.0);
  CADShape fresh = CADKernel::Instance().CreateSphere(glm::dvec3(0, 0, 0), 5.0);

  glm::dvec3 tLo(0.0), tHi(0.0), cLo(0.0), cHi(0.0);
  s.GetBoundingBox(cLo, cHi, /*tight=*/false); // conservative first
  s.GetBoundingBox(tLo, tHi, /*tight=*/true);
  glm::dvec3 fLo(0.0), fHi(0.0);
  fresh.GetBoundingBox(fLo, fHi, /*tight=*/true); // tight first, cold shape
  CHECK_THAT(tLo.x, WithinAbs(fLo.x, 1e-9));
  CHECK_THAT(tHi.z, WithinAbs(fHi.z, 1e-9));

  // Tight is never larger than conservative, and both bound the sphere.
  CHECK(tLo.x >= cLo.x - 1e-6);
  CHECK(tHi.x <= cHi.x + 1e-6);
  CHECK_THAT(tHi.x, WithinAbs(5.0, 1e-3));

  // A second ask is the memo, and it agrees with the first to the bit.
  glm::dvec3 again(0.0), againHi(0.0);
  s.GetBoundingBox(again, againHi, /*tight=*/true);
  CHECK(again == tLo);
  CHECK(againHi == tHi);
}

TEST_CASE("the tight box of a cut sphere is the body's", "[kernel][bbox]") {
  // A box cut by a sphere whose axis lies across Z (a Revolve's, about a
  // sketch line), the cut patterned five times about Z: the measured box
  // stood 4.5 mm off the body (tests/fuzz/cases/wrong_way-373.jsonl),
  // because AddOptimal bounds each spherical face over its UV rectangle,
  // more of the sphere than the cut kept. The truth is a fine tessellation's
  // nodes, every one on the body.
  CADShape cut = CADKernel::Instance().CreateBox(glm::dvec3(-10, -20, 0),
                                                 glm::dvec3(10, 20, 30));
  const CADShape sphere(
      BRepPrimAPI_MakeSphere(gp_Ax2(gp_Pnt(10, 10, 10), gp_Dir(0, 1, 0)), 10.0)
          .Shape());
  for (int i = 0; i < 5; i++)
    cut = cut.Difference(sphere.Transformed(glm::rotate(
        glm::dmat4(1.0), glm::radians(72.0 * i), glm::dvec3(0, 0, 1))));
  REQUIRE(cut.IsValid());

  TopoDS_Shape copy = cut.GetShape();
  BRepMesh_IncrementalMesh mesh(copy, 0.002, false, 0.05);
  glm::dvec3 mLo(1e300), mHi(-1e300);
  // OpenCASCADE 7.6 (Ubuntu 24.04's) cannot mesh the largest spherical face
  // at any deflection, and leaves it bare. Every face lies inside the box's
  // planes, which all mesh and carry the extremes, so the nodes left are
  // still the truth: a box standing off the body is caught as before.
  int meshed = 0;
  for (TopExp_Explorer f(copy, TopAbs_FACE); f.More(); f.Next()) {
    TopLoc_Location loc;
    const auto tri = BRep_Tool::Triangulation(TopoDS::Face(f.Current()), loc);
    if (tri.IsNull())
      continue;
    meshed++;
    for (int i = 1; i <= tri->NbNodes(); ++i) {
      const gp_Pnt p = tri->Node(i).Transformed(loc.Transformation());
      mLo = glm::min(mLo, glm::dvec3(p.X(), p.Y(), p.Z()));
      mHi = glm::max(mHi, glm::dvec3(p.X(), p.Y(), p.Z()));
    }
  }
  REQUIRE(meshed > 0);
  glm::dvec3 lo(0.0), hi(0.0);
  cut.GetBoundingBox(lo, hi, /*tight=*/true);
  for (int a = 0; a < 3; a++) {
    CHECK_THAT(lo[a], WithinAbs(mLo[a], 0.01));
    CHECK_THAT(hi[a], WithinAbs(mHi[a], 0.01));
  }
}

TEST_CASE("a quarter-turned copy carries the tight box, and it is exact",
          "[kernel][bbox]") {
  // CAM frames every body of a job through quarter turns (laid on a face,
  // flipped, a placement turned), and each framed copy recomputed its tight
  // box from the surfaces -- seconds on a turned blank. A copy moved by such a
  // turn now carries the box, permuted; it must equal what a cold copy
  // computes, for turns that swap axes, flip them and translate.
  const auto make = [] {
    return CADKernel::Instance().CreateCylinder(glm::dvec3(3, -2, 7),
                                                glm::dvec3(1, 0, 0), 4.0, 25.0);
  };
  CADShape warm = make();
  glm::dvec3 lo(0.0), hi(0.0);
  warm.GetBoundingBox(lo, hi, /*tight=*/true);
  const glm::dmat4 moves[] = {
      glm::rotate(glm::dmat4(1.0), glm::radians(90.0), glm::dvec3(1, 0, 0)),
      glm::rotate(glm::dmat4(1.0), glm::radians(180.0), glm::dvec3(1, 0, 0)),
      glm::translate(glm::dmat4(1.0), glm::dvec3(40, -5, 2)) *
          glm::rotate(glm::dmat4(1.0), glm::radians(-90.0),
                      glm::dvec3(0, 0, 1)),
      glm::rotate(glm::dmat4(1.0), glm::radians(90.0), glm::dvec3(0, 1, 0)),
      // not a quarter turn: nothing carried, and still right
      glm::rotate(glm::dmat4(1.0), glm::radians(45.0), glm::dvec3(1, 0, 0)),
  };
  for (const glm::dmat4& m : moves) {
    glm::dvec3 cLo(0.0), cHi(0.0), fLo(0.0), fHi(0.0);
    warm.Transformed(m).GetBoundingBox(cLo, cHi, /*tight=*/true);
    make().Transformed(m).GetBoundingBox(fLo, fHi, /*tight=*/true);
    for (int a = 0; a < 3; a++) {
      CHECK_THAT(cLo[a], WithinAbs(fLo[a], 1e-3));
      CHECK_THAT(cHi[a], WithinAbs(fHi[a], 1e-3));
    }
  }
}

TEST_CASE("a shape framed again reads the exact box another framing paid for",
          "[kernel][bbox]") {
  // A job tab frames its parts afresh on every visit: a new CADShape, the
  // same TShape, the same location. At an angle no quarter turn reaches, the
  // memo on the object was cold every time; the box is now remembered by
  // identity and location too (docs/cam/gui.md#job-tab-frame-cost).
  CADShape::ForgetSharedTightBoxes();
  const CADShape source = CADKernel::Instance().CreateCylinder(
      glm::dvec3(3, -2, 7), glm::dvec3(1, 0, 0), 4.0, 25.0);
  const glm::dmat4 at30 =
      glm::rotate(glm::dmat4(1.0), glm::radians(30.0), glm::dvec3(1, 0, 0));
  const CADShape first = source.Transformed(at30);
  REQUIRE_FALSE(first.HasTightBox());
  glm::dvec3 lo(0.0), hi(0.0);
  first.GetBoundingBox(lo, hi, /*tight=*/true);
  CHECK(CADShape::SharedTightBoxCount() == 1);

  // Framed again: cold on the object, answered from the shared memo, to the
  // bit.
  const CADShape again = source.Transformed(at30);
  REQUIRE_FALSE(again.HasTightBox());
  glm::dvec3 aLo(0.0), aHi(0.0);
  again.GetBoundingBox(aLo, aHi, /*tight=*/true);
  CHECK(aLo == lo);
  CHECK(aHi == hi);
  CHECK(CADShape::SharedTightBoxCount() == 1);

  // Another angle is another entry, and another answer.
  const CADShape at40 = source.Transformed(
      glm::rotate(glm::dmat4(1.0), glm::radians(40.0), glm::dvec3(1, 0, 0)));
  glm::dvec3 bLo(0.0), bHi(0.0);
  at40.GetBoundingBox(bLo, bHi, /*tight=*/true);
  CHECK(CADShape::SharedTightBoxCount() == 2);
  CHECK(bHi.z != hi.z);

  // A worker's answer, from a detached copy placed where the framing is, is
  // the framing's own box -- and remembered under the framing's identity it
  // serves the next framing.
  CADShape::ForgetSharedTightBoxes();
  const CADShape copy = source.DetachedUnlocated().LocatedLike(first);
  REQUIRE(copy.IsValid());
  CHECK(copy.GeometryId() != first.GeometryId());
  glm::dvec3 cLo(0.0), cHi(0.0);
  copy.ExactBoxUnmemoized(cLo, cHi);
  CHECK(CADShape::SharedTightBoxCount() == 0); // unmemoized: nothing kept
  for (int a = 0; a < 3; a++) {
    CHECK_THAT(cLo[a], WithinAbs(lo[a], 1e-4));
    CHECK_THAT(cHi[a], WithinAbs(hi[a], 1e-4));
  }
  CADShape::RememberTightBox(first, cLo, cHi);
  const CADShape third = source.Transformed(at30);
  glm::dvec3 tLo(0.0), tHi(0.0);
  third.GetBoundingBox(tLo, tHi, /*tight=*/true);
  CHECK(tLo == cLo);
  CHECK(tHi == cHi);
  CADShape::ForgetSharedTightBoxes();
}

TEST_CASE("a cut bounds only the curved faces it made, to the same bits",
          "[kernel][bbox]") {
  // A boolean keeps the faces it does not cut, TShape and all, so the
  // curved faces' own boxes are remembered by identity: a hole in a part
  // of a few hundred B-spline and torus faces used to bound every one of
  // them again
  // (docs/modeling/README.md#bounding-boxes-are-memoized-on-the-shape).
  CADShape::ForgetSharedTightBoxes();
  const CADShape torus(
      BRepPrimAPI_MakeTorus(gp_Ax2(gp_Pnt(60, 0, 0), gp_Dir(0.3, 0, 1)), 20.0,
                            5.0)
          .Shape());
  const CADShape block =
      CADKernel::Instance().CreateBox(glm::dvec3(0), glm::dvec3(10, 10, 10));
  const CADShape part = block.Union(torus);
  REQUIRE(part.IsValid());
  glm::dvec3 lo(0.0), hi(0.0);
  part.GetBoundingBox(lo, hi, /*tight=*/true);
  const size_t faces = CADShape::SharedFaceBoxCount();
  CHECK(faces == 1); // the torus; the block's planes are bounded by edges

  // A hole through the block: the torus face is the argument's own, read
  // from the memo, and the hole's cylinder is bounded by its edges.
  const CADShape drilled = part.Difference(CADKernel::Instance().CreateCylinder(
      glm::dvec3(5, 5, -1), glm::dvec3(0, 0, 1), 2.0, 12.0));
  REQUIRE(drilled.IsValid());
  glm::dvec3 dLo(0.0), dHi(0.0);
  drilled.GetBoundingBox(dLo, dHi, /*tight=*/true);
  CHECK(CADShape::SharedFaceBoxCount() == faces);

  // The same bits as a cold ask, which reads no memo.
  glm::dvec3 cLo(0.0), cHi(0.0);
  drilled.ExactBoxUnmemoized(cLo, cHi);
  CHECK(dLo == cLo);
  CHECK(dHi == cHi);
  CHECK(CADShape::SharedFaceBoxCount() == faces); // unmemoized: nothing kept
  CADShape::ForgetSharedTightBoxes();
  CHECK(CADShape::SharedFaceBoxCount() == 0);
}

TEST_CASE("GenerateMesh honours a stated deflection", "[kernel][mesh]") {
  // The deflection argument used to be decoration: the size-scaling rule
  // (0.2% of the bounding diagonal) overwrote it whenever the shape had a
  // bounding box, which is always. So `GenerateMesh(0.05)` on a 200 mm part
  // meshed at 0.4 mm, and the CAM verifier compared machined stock against a
  // "designed" surface coarser than the 0.25 mm grid measuring it
  // (docs/cam/simulation.md#one-engine).
  //
  // A cylinder, because only a curved face has a chord tolerance to observe.
  const auto cylinder = [] {
    return CADKernel::Instance().CreateCylinder(
        glm::dvec3(0.0), glm::dvec3(0.0, 0.0, 1.0), 50.0, 200.0);
  };

  // A FRESH shape per measurement. Meshing writes the triangulation into the
  // shape, so asking one shape twice measures OCC's cache, not the argument.
  const size_t derived = cylinder().GenerateMesh().indices.size() / 3;
  const size_t fine = cylinder().GenerateMesh(0.01).indices.size() / 3;
  const size_t finer = cylinder().GenerateMesh(0.001).indices.size() / 3;
  REQUIRE(derived > 0);

  // Asked for finer, got finer: the scaling rule here would give
  // diag * 0.002 ~ 0.49 mm, so 0.01 mm is far tighter and must show up.
  CHECK(fine > derived);
  // ...and it keeps scaling, rather than snapping to one "fine" setting. A
  // one-sided check against `derived` alone would pass on a clamp that
  // refined once and then ignored the argument.
  CHECK(finer > fine);
  // Saying nothing still gets the size-scaled default, not zero and not a
  // literal -- the behaviour every existing caller relies on.
  CHECK(cylinder().GenerateMesh(0.0).indices.size() / 3 == derived);

  // COARSER than the derived value is deliberately NOT asserted, and the
  // reason is the other half of the tessellation rule rather than a gap in
  // this test: the angular deflection (0.2 rad) floors every circle at ~32
  // segments, and on r=50 the chord term only becomes the binding constraint
  // below 0.25 mm. Above that, asking for 0.5 mm and 5 mm gives the same mesh
  // -- which is the behaviour that stopped small cylinders rendering as
  // n-gons, and is why the two deflections either side of `fine` above are
  // both chosen inside the chord-bound regime.
  CHECK(cylinder().GenerateMesh(5.0).indices.size() / 3 == derived);
}

TEST_CASE("a detached mesh leaves the shape's own tessellation alone",
          "[kernel][mesh]") {
  // The triangulation rides on the SHARED TShape, so it is visible through
  // every copy of a shape -- including the copies the document and the
  // renderer are holding. A verifier meshing a Body at its own fine tolerance
  // therefore re-meshed the whole document behind the renderer's back: a
  // cylinder answering 248 triangles answers 888 forever after any copy of it
  // is meshed at 0.01 mm. Same hazard as the bounding box that disagreed with
  // itself once the shape had been meshed.
  CADShape shape = CADKernel::Instance().CreateCylinder(
      glm::dvec3(0.0), glm::dvec3(0.0, 0.0, 1.0), 50.0, 200.0);
  REQUIRE(shape.IsValid());

  CADShape sharer = shape; // what a Body hands around
  const size_t before = sharer.GenerateMesh().indices.size() / 3;
  REQUIRE(before > 0);

  // The fine mesh is real...
  const size_t fine = shape.GenerateMeshDetached(0.01).indices.size() / 3;
  CHECK(fine > before);

  // ...and cost the sharer nothing.
  CHECK(sharer.GenerateMesh().indices.size() / 3 == before);
  CHECK(shape.GenerateMesh().indices.size() / 3 == before);

  // The undetached call is what would have moved it, and still does -- this
  // is the behaviour GenerateMeshDetached exists to avoid, pinned so that a
  // change to it is a decision rather than a surprise.
  CHECK(shape.GenerateMesh(0.01).indices.size() / 3 == fine);
  CHECK(sharer.GenerateMesh().indices.size() / 3 == fine);
}

TEST_CASE("GenerateMesh produces triangles for a box", "[kernel][mesh]") {
  CADShape box = CADKernel::Instance().CreateBox(1.0, 1.0, 1.0);
  CADShape::Mesh mesh = box.GenerateMesh();

  REQUIRE_FALSE(mesh.vertices.empty());
  REQUIRE_FALSE(mesh.indices.empty());
  CHECK(mesh.indices.size() % 3 == 0);
  // A tessellated box is exactly 2 triangles per face
  CHECK(mesh.indices.size() / 3 == 12);
  for (uint32_t idx : mesh.indices) {
    REQUIRE(idx < mesh.vertices.size());
  }
}

TEST_CASE("STEP save/load roundtrip preserves volume", "[kernel][io]") {
  namespace fs = std::filesystem;
  CADKernel& k = CADKernel::Instance();

  std::vector<CADShape> out;
  out.push_back(k.CreateBox(2.0, 3.0, 4.0));

  fs::path path =
      std::filesystem::temp_directory_path() / "designer_test_roundtrip.step";
  REQUIRE(k.SaveSTEP(path.string(), out));

  std::vector<CADShape> in;
  REQUIRE(k.LoadSTEP(path.string(), in));
  REQUIRE(in.size() == 1);
  CHECK_THAT(in[0].Volume(), WithinRel(24.0, 1e-6));

  fs::remove(path);
}

TEST_CASE("STL save/load roundtrip yields a SOLID with the box volume",
          "[kernel][io]") {
  namespace fs = std::filesystem;
  CADKernel& k = CADKernel::Instance();

  CADShape box = k.CreateBox(2.0, 3.0, 4.0);
  fs::path path =
      std::filesystem::temp_directory_path() / "designer_test_roundtrip.stl";
  REQUIRE(k.SaveSTL(path.string(), box, 0.1, 0.5));

  // A watertight mesh must come back as a closed solid (LoadSTL promotes the
  // sewn shell), so volume/mass work on it — a planar box tessellates
  // exactly, so the volume is exact too.
  CADShape in;
  REQUIRE(k.LoadSTL(path.string(), in));
  REQUIRE(in.IsValid());
  CHECK_THAT(in.Volume(), WithinRel(24.0, 1e-6));
  // The volume reads right off loose faces too (it is a surface integral):
  // the reader handed back a compound of unjoined triangles, on which a
  // boolean or a Delete Face failed. One SOLID is the claim.
  CHECK(in.SolidCount() == 1);
  CHECK(in.GetShape().ShapeType() == TopAbs_SOLID);
  // ... and a boolean takes it.
  const CADShape cut = in.Difference(k.CreateBox(1.0, 1.0, 10.0));
  CHECK(cut.SolidCount() == 1);
  CHECK_THAT(cut.Volume(), WithinRel(20.0, 1e-6));

  fs::remove(path);
}

TEST_CASE("An open STL mesh stays a surface, not a solid", "[kernel][io]") {
  namespace fs = std::filesystem;
  CADKernel& k = CADKernel::Instance();
  const fs::path path =
      fs::temp_directory_path() /
      ("designer_open_mesh_" + std::to_string(::getpid()) + ".stl");
  { // one triangle: nothing closes it
    std::ofstream out(path);
    out << "solid t\n facet normal 0 0 1\n  outer loop\n"
           "   vertex 0 0 0\n   vertex 1 0 0\n   vertex 0 1 0\n"
           "  endloop\n endfacet\nendsolid t\n";
  }
  CADShape in;
  REQUIRE(k.LoadSTL(path.string(), in));
  CHECK(in.SolidCount() == 0);
  CHECK(in.FaceCount() == 1);
  fs::remove(path);
}

TEST_CASE("Mass properties of a box match the analytic values",
          "[kernel][massprops]") {
  using Catch::Matchers::WithinAbs;
  const double a = 2.0, b = 3.0, c = 4.0;
  CADShape box =
      CADKernel::Instance().CreateBox(glm::dvec3(0, 0, 0), glm::dvec3(a, b, c));
  CADShape::MassProps mp;
  REQUIRE(box.ComputeMassProps(mp));
  CHECK_THAT(mp.volume, WithinRel(a * b * c, 1e-9));
  CHECK_THAT(mp.surfaceArea, WithinRel(2 * (a * b + b * c + c * a), 1e-9));
  CHECK_THAT(mp.centerOfMass.x, WithinAbs(a / 2, 1e-9));
  CHECK_THAT(mp.centerOfMass.y, WithinAbs(b / 2, 1e-9));
  CHECK_THAT(mp.centerOfMass.z, WithinAbs(c / 2, 1e-9));
  // Unit density: I_xx = m/12 (b^2 + c^2) about the CoM, and no products of
  // inertia for an axis-aligned box.
  const double m = a * b * c;
  CHECK_THAT(mp.inertia[0][0], WithinRel(m / 12 * (b * b + c * c), 1e-9));
  CHECK_THAT(mp.inertia[1][1], WithinRel(m / 12 * (a * a + c * c), 1e-9));
  CHECK_THAT(mp.inertia[2][2], WithinRel(m / 12 * (a * a + b * b), 1e-9));
  CHECK_THAT(mp.inertia[0][1], WithinAbs(0.0, 1e-9));
  CHECK_THAT(mp.inertia[0][2], WithinAbs(0.0, 1e-9));
}

TEST_CASE("Mass properties of a cylinder match the analytic values",
          "[kernel][massprops]") {
  using Catch::Matchers::WithinAbs;
  const double r = 1.5, h = 4.0;
  CADShape cyl = CADKernel::Instance().CreateCylinder(
      glm::dvec3(0), glm::dvec3(0, 0, 1), r, h);
  CADShape::MassProps mp;
  REQUIRE(cyl.ComputeMassProps(mp));
  const double v = M_PI * r * r * h;
  CHECK_THAT(mp.volume, WithinRel(v, 1e-6));
  CHECK_THAT(mp.surfaceArea, WithinRel(2 * M_PI * r * (r + h), 1e-6));
  CHECK_THAT(mp.centerOfMass.z, WithinAbs(h / 2, 1e-6));
  // About the CoM: I_zz = m r^2 / 2, I_xx = I_yy = m (3r^2 + h^2) / 12.
  CHECK_THAT(mp.inertia[2][2], WithinRel(v * r * r / 2, 1e-6));
  CHECK_THAT(mp.inertia[0][0], WithinRel(v * (3 * r * r + h * h) / 12, 1e-6));
  CHECK_THAT(mp.inertia[1][1], WithinRel(v * (3 * r * r + h * h) / 12, 1e-6));
}

TEST_CASE("Mass properties of an invalid shape fail cleanly",
          "[kernel][massprops]") {
  CADShape::MassProps mp;
  CHECK_FALSE(CADShape().ComputeMassProps(mp));
}

// ---------------------------------------------------------------------------
// Structured STEP import (I1): names, colors, and the flattened instance tree
// read through XCAF. The fixture is authored with XCAF + STEPCAFControl so the
// test needs no binary files: an assembly "Rig" holding a red "Widget" box
// twice (second instance rotated 90° about Z then moved to x=10) and an
// unnamed-color "Pin" cylinder at y=10.
// ---------------------------------------------------------------------------

#include <BRep_Builder.hxx>
#include <Quantity_Color.hxx>
#include <STEPCAFControl_Writer.hxx>
#include <TDF_Label.hxx>
#include <TDataStd_Name.hxx>
#include <TDocStd_Document.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS_Compound.hxx>
#include <XCAFApp_Application.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <gp_Ax1.hxx>
#include <gp_Trsf.hxx>

#include "core/Document.h"
#include "core/Feature.h"

namespace {
std::filesystem::path WriteRigStep() {
  CADKernel& k = CADKernel::Instance();
  CADShape box = k.CreateBox(2.0, 2.0, 2.0);
  CADShape cyl =
      k.CreateCylinder(glm::dvec3(0, 0, 0), glm::dvec3(0, 0, 1), 0.5, 3.0);

  Handle(TDocStd_Document) doc;
  XCAFApp_Application::GetApplication()->NewDocument("BinXCAF", doc);
  Handle(XCAFDoc_ShapeTool) st = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
  Handle(XCAFDoc_ColorTool) ct = XCAFDoc_DocumentTool::ColorTool(doc->Main());

  gp_Trsf rot;
  rot.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 1.5707963267949);
  gp_Trsf toX10;
  toX10.SetTranslation(gp_Vec(10, 0, 0));
  gp_Trsf toY10;
  toY10.SetTranslation(gp_Vec(0, 10, 0));

  TopoDS_Compound comp;
  BRep_Builder builder;
  builder.MakeCompound(comp);
  builder.Add(comp, box.GetShape());
  builder.Add(comp, box.GetShape().Moved(TopLoc_Location(toX10 * rot)));
  builder.Add(comp, cyl.GetShape().Moved(TopLoc_Location(toY10)));
  TDF_Label asmLabel = st->AddShape(comp, Standard_True);
  TDataStd_Name::Set(asmLabel, "Rig");

  TDF_Label boxLabel, cylLabel;
  REQUIRE(st->FindShape(box.GetShape(), boxLabel));
  REQUIRE(st->FindShape(cyl.GetShape(), cylLabel));
  TDataStd_Name::Set(boxLabel, "Widget");
  ct->SetColor(boxLabel, Quantity_Color(0.9, 0.1, 0.1, Quantity_TOC_RGB),
               XCAFDoc_ColorSurf);
  TDataStd_Name::Set(cylLabel, "Pin");

  std::filesystem::path path =
      // Per-process: catch_discover_tests runs each TEST_CASE in its own
      // process and ctest runs those in parallel, so a fixed filename is two
      // tests writing and reading one file at once (an intermittent import
      // failure that only appears under -j).
      std::filesystem::temp_directory_path() /
      ("designer_test_rig_" + std::to_string(::getpid()) + ".step");
  STEPCAFControl_Writer writer;
  REQUIRE(writer.Transfer(doc, STEPControl_AsIs));
  REQUIRE(writer.Write(path.string().c_str()) == IFSelect_RetDone);
  return path;
}
} // namespace

// Every import and export used to open an XCAF document and never close it.
// TDocStd_Application holds each one for the life of the process — with its
// shapes and (after a mesh export) their triangulations — so the memory grew
// with every file operation. LeakSanitizer cannot see it: the documents are
// still REACHABLE from the application singleton. NbDocuments() can.
TEST_CASE("Import and export leave no XCAF document open", "[kernel][import]") {
  const auto path = WriteRigStep();
  const Standard_Integer before =
      XCAFApp_Application::GetApplication()->NbDocuments();

  CADKernel::ImportedModel model;
  REQUIRE(CADKernel::Instance().LoadSTEPStructured(path.string(), model));

  const auto out = std::filesystem::temp_directory_path() /
                   ("designer_xcaf_" + std::to_string(::getpid()) + ".step");
  REQUIRE(CADKernel::Instance().SaveSTEPStructured(out.string(), model, "Rig"));

  std::vector<MeshExport::Item> items;
  for (const auto& product : model.products)
    items.push_back({product.shape, product.name, glm::dmat4(1.0)});
  const auto glb = std::filesystem::temp_directory_path() /
                   ("designer_xcaf_" + std::to_string(::getpid()) + ".glb");
  REQUIRE(MeshExport::SaveVisual(glb.string(), items, 0.1));

  CHECK(XCAFApp_Application::GetApplication()->NbDocuments() == before);
  std::filesystem::remove(out);
  std::filesystem::remove(glb);
  std::filesystem::remove(path);
}

TEST_CASE("Structured STEP import reads names, colors, and instances",
          "[kernel][import]") {
  const auto path = WriteRigStep();

  CADKernel::ImportedModel model;
  REQUIRE(CADKernel::Instance().LoadSTEPStructured(path.string(), model));
  REQUIRE(model.products.size() == 2);
  REQUIRE(model.instances.size() == 3);

  const auto widget =
      std::find_if(model.products.begin(), model.products.end(),
                   [](const auto& p) { return p.name == "Widget"; });
  const auto pin = std::find_if(model.products.begin(), model.products.end(),
                                [](const auto& p) { return p.name == "Pin"; });
  REQUIRE(widget != model.products.end());
  REQUIRE(pin != model.products.end());
  CHECK_THAT(widget->shape.Volume(), WithinRel(8.0, 1e-4));
  CHECK(widget->hasColor);
  CHECK_THAT(widget->color.r, WithinAbs(0.9, 0.05));
  CHECK_THAT(widget->color.g, WithinAbs(0.1, 0.05));

  // Two Widget instances: one at identity, one rotated 90° about Z at
  // x=10 (rotation maps +X to +Y — read the transform's first column).
  const size_t widgetIdx = (size_t)(widget - model.products.begin());
  std::vector<glm::dmat4> widgetXf;
  glm::dmat4 pinXf(0.0);
  for (const auto& inst : model.instances) {
    if (inst.product == widgetIdx)
      widgetXf.push_back(inst.transform);
    else
      pinXf = inst.transform;
  }
  REQUIRE(widgetXf.size() == 2);
  if (glm::length(glm::dvec3(widgetXf[0][3])) >
      glm::length(glm::dvec3(widgetXf[1][3])))
    std::swap(widgetXf[0], widgetXf[1]);
  CHECK_THAT(glm::length(glm::dvec3(widgetXf[0][3])), WithinAbs(0.0, 1e-4));
  CHECK_THAT(widgetXf[1][3].x, WithinAbs(10.0, 1e-4));
  CHECK_THAT(widgetXf[1][0].y, WithinAbs(1.0, 1e-4)); // +X -> +Y
  CHECK_THAT(pinXf[3].y, WithinAbs(10.0, 1e-4));

  std::filesystem::remove(path);
}

// The invariant that would have caught the OCC 7.6 failure without needing a
// second OpenCASCADE to find it for us.
//
// glm placements are FLOAT. `(float)cos(pi/4)` squared twice gives
// 0.99999997, so gp_Trsf::SetValues — which infers a uniform scale from the
// 3x3 block — read every rotation we produced as a transform scaled by
// 1 - 1.1e-8. TopoDS_Shape::Moved() refuses to move a shape by a scaled
// location; 7.9.3 tolerates that deviation and 7.6.3 does not, so the same
// code worked here and threw on Ubuntu ("Moving with scaling transformation
// is forbidden"). Measured on both, with identical input.
//
// A placement is rigid by construction, so assert it arrives that way rather
// than relying on any kernel's tolerance.
TEST_CASE("A rigid placement reaches the kernel unscaled",
          "[cadkernel][transform]") {
  const CADShape box = CADKernel::Instance().CreateBox(10.0, 10.0, 10.0);
  REQUIRE(box.IsValid());

  const auto scaleOf = [](const CADShape& s) {
    return s.GetShape().Location().Transformation().ScaleFactor();
  };

  SECTION("rotations at every angle, however the quaternion was built") {
    for (int deg = 0; deg <= 360; deg += 15) {
      const double rad = glm::radians(static_cast<double>(deg));
      // The app's own angle-axis path...
      const glm::dmat4 viaAxis = glm::mat4_cast(
          glm::angleAxis(rad, glm::normalize(glm::dvec3(0.3, 1.0, -0.2))));
      // ...and a quaternion a script posted by hand, which is where the
      // float error is worst.
      const glm::dmat4 viaHand = glm::mat4_cast(
          glm::dquat(std::cos(rad * 0.5), 0.0, std::sin(rad * 0.5), 0.0));
      for (const glm::dmat4& m : {viaAxis, viaHand}) {
        const CADShape moved = box.Transformed(
            glm::translate(glm::dmat4(1.0), glm::dvec3(3, -4, 5)) * m);
        INFO("angle " << deg << " deg, scale " << scaleOf(moved));
        REQUIRE(moved.IsValid());
        CHECK(scaleOf(moved) == 1.0);
        // And it really moved: a scaled location that OCC refused used to
        // leave the shape at the origin.
        CHECK_THAT(moved.Volume(), WithinRel(box.Volume(), 1e-9));
      }
    }
  }

  SECTION("a mirror still goes through the general path") {
    // Determinant -1: not a rotation, and OCC represents it fine. The rigid
    // shortcut must not swallow it (a mirrored part would come back
    // unmirrored, which no test would notice until a drawing looked wrong).
    glm::dmat4 mirror(1.0);
    mirror[0][0] = -1.0;
    const CADShape flipped = box.Transformed(mirror);
    REQUIRE(flipped.IsValid());
    // Same size, opposite handedness. Note what is NOT asserted: the SIGN of
    // the volume. OCC 7.9.3 reports -1000 for a mirrored solid and 7.6.3
    // reports +1000, so requiring one of them would be pinning an incidental
    // difference rather than the property we care about — which is that the
    // transform arrived as a mirror instead of being flattened into a
    // rotation by the rigid shortcut above.
    CHECK_THAT(std::abs(flipped.Volume()), WithinRel(box.Volume(), 1e-9));
    // Ask WHERE THE GEOMETRY IS, not how OCC chose to record the transform.
    // A location's determinant, gp_Trsf::IsNegative() and the sign of the
    // volume all answer differently across 7.6.3/7.9.3 and across
    // implementations (a location versus baked-in vertices) — three
    // incidentals I asserted in turn before landing on the one that is the
    // actual property: the box spanned x 0..10 and must now span -10..0.
    glm::dvec3 lo(0.0), hi(0.0);
    flipped.GetBoundingBox(lo, hi); // void: fills lo/hi
    INFO("bbox x " << lo.x << " .. " << hi.x);
    CHECK_THAT(lo.x, WithinAbs(-10.0, 1e-6));
    CHECK_THAT(hi.x, WithinAbs(0.0, 1e-6));
    CHECK_THAT(hi.y, WithinAbs(10.0, 1e-6)); // untouched axes stay put
  }
}

// An STL has no unit field, so the import is told what it was drawn in
// (docs/interchange/README.md#importing-into-a-part). Storage stays mm: the
// shape is scaled as read.
TEST_CASE("An STL import is read in the unit it was drawn in",
          "[feature][import]") {
  namespace fs = std::filesystem;
  CADKernel& k = CADKernel::Instance();
  const std::string pid = std::to_string(::getpid());
  // Upper case on purpose: ".STL" is how many tools write it, and the
  // extension check was case-sensitive.
  const fs::path stl =
      fs::temp_directory_path() / ("designer_units_" + pid + ".STL");
  REQUIRE(k.SaveSTL(stl.string(), k.CreateBox(2.0, 3.0, 4.0), 0.1, 0.5));
  const auto import = [](const fs::path& path, units::Length unit) {
    auto doc = std::make_unique<Document>();
    auto imp = std::make_unique<ImportFeature>("part", path.string());
    imp->lengthUnit = unit;
    doc->AddFeature(std::move(imp));
    return doc;
  };
  const auto span = [](const Document& doc) {
    glm::dvec3 lo, hi;
    doc.GetBodies()[0].shape.GetBoundingBox(lo, hi);
    return hi - lo;
  };

  SECTION("read as inches, every side is 25.4x") {
    const auto doc = import(stl, units::Length::Inch);
    REQUIRE(doc->GetBodies().size() == 1);
    const glm::dvec3 s = span(*doc);
    CHECK_THAT(s.x, WithinAbs(2.0 * 25.4, 1e-3));
    CHECK_THAT(s.y, WithinAbs(3.0 * 25.4, 1e-3));
    CHECK_THAT(s.z, WithinAbs(4.0 * 25.4, 1e-3));
    CHECK_THAT(doc->GetBodies()[0].shape.Volume(),
               WithinRel(24.0 * 25.4 * 25.4 * 25.4, 1e-6));
    CHECK(doc->GetFeatures()[0]->GetWarning().empty());
  }

  SECTION("a mesh drawn in metres, read as mm, warns and names the fix") {
    // A 20 x 30 x 40 mm part, exported by a tool that thinks in metres.
    const fs::path m =
        fs::temp_directory_path() / ("designer_units_m_" + pid + ".stl");
    REQUIRE(k.SaveSTL(m.string(), k.CreateBox(0.02, 0.03, 0.04), 0.001, 0.5));
    const auto wrong = import(m, units::Length::Millimetre);
    const std::string w = wrong->GetFeatures()[0]->GetWarning();
    INFO(w);
    CHECK(w.find("metres") != std::string::npos);
    CHECK(w.find("units") != std::string::npos);
    const auto right = import(m, units::Length::Metre);
    REQUIRE(right->GetBodies().size() == 1);
    CHECK_THAT(span(*right).z, WithinAbs(40.0, 1e-3));
    CHECK(right->GetFeatures()[0]->GetWarning().empty());
    fs::remove(m);
  }

  SECTION("a STEP declares its own unit, and refuses one") {
    const auto doc = import(WriteRigStep(), units::Length::Inch);
    CHECK(doc->GetBodies().empty());
    const std::string e = doc->GetFeatures()[0]->GetError();
    INFO(e);
    CHECK(e.find("declares its own unit") != std::string::npos);
  }
  fs::remove(stl);
}

TEST_CASE("ImportFeature carries names and colors onto bodies",
          "[feature][import]") {
  const auto path = WriteRigStep();

  Document doc;
  doc.AddFeature(std::make_unique<ImportFeature>("rig", path.string()));
  const auto& bodies = doc.GetBodies();
  REQUIRE(bodies.size() == 3);

  int widgets = 0, pins = 0;
  for (const auto& b : bodies) {
    if (b.name == "Widget") {
      widgets++;
      CHECK(b.hasDisplayColor);
      CHECK_THAT(b.displayColor.r, WithinAbs(0.9, 0.05));
    } else if (b.name == "Pin") {
      pins++;
      CHECK_FALSE(b.hasDisplayColor);
    }
  }
  CHECK(widgets == 2);
  CHECK(pins == 1);

  // Instances keep their relative placement, centered as one unit. The box
  // is corner-at-origin, so the 90°-rotation puts instance B's center at
  // (-1,1,1)+x10 = (9,1,1) vs A's (1,1,1): centers 8 apart.
  glm::dvec3 minA, maxA, minB, maxB;
  const Body* w[2] = {nullptr, nullptr};
  for (const auto& b : bodies)
    if (b.name == "Widget")
      (w[0] ? w[1] : w[0]) = &b;
  REQUIRE(w[1] != nullptr);
  w[0]->shape.GetBoundingBox(minA, maxA);
  w[1]->shape.GetBoundingBox(minB, maxB);
  const glm::dvec3 cA = (minA + maxA) * 0.5, cB = (minB + maxB) * 0.5;
  CHECK_THAT(glm::length(cB - cA), WithinAbs(8.0, 0.01));

  std::filesystem::remove(path);
}

// ---------------------------------------------------------------------------
// Assembly import plan (I2): SaveSTEPStructured → BuildAssemblyImportPlan
// round-trip. Parts come out centered with the offset moved into the
// occurrence, so materialized occurrences land exactly where the file put
// them.
// ---------------------------------------------------------------------------

#include "core/io/ImportAssembly.h"

TEST_CASE("Assembly import plan extracts centered parts + placed occurrences",
          "[kernel][import][assembly]") {
  CADKernel& k = CADKernel::Instance();

  // Author with the write half: a red "Widget" box (corner at origin, so
  // centering is non-trivial) twice — identity and rotated-90°-at-x10 —
  // plus a "Pin" cylinder at y=10.
  CADKernel::ImportedModel model;
  model.products.push_back(
      {k.CreateBox(2.0, 2.0, 2.0), "Widget", true, glm::dvec3(0.9, 0.1, 0.1)});
  model.products.push_back(
      {k.CreateCylinder(glm::dvec3(0), glm::dvec3(0, 0, 1), 0.5, 3.0), "Pin",
       false, glm::dvec3(0.0)});
  const glm::dmat4 xfB =
      glm::translate(glm::dmat4(1.0), glm::dvec3(10, 0, 0)) *
      glm::rotate(glm::dmat4(1.0), glm::radians(90.0), glm::dvec3(0, 0, 1));
  model.instances.push_back({0, glm::dmat4(1.0), "W1"});
  model.instances.push_back({0, xfB, "W2"});
  model.instances.push_back(
      {1, glm::translate(glm::dmat4(1.0), glm::dvec3(0, 10, 0)), "P1"});

  const auto stepPath =
      std::filesystem::temp_directory_path() / "designer_test_asm.step";
  REQUIRE(k.SaveSTEPStructured(stepPath.string(), model, "Rig"));

  const auto destDir =
      std::filesystem::temp_directory_path() / "designer_test_asm_out";
  std::filesystem::remove_all(destDir);
  const auto plan =
      interchange::BuildAssemblyImportPlan(stepPath.string(), destDir.string());
  REQUIRE(plan.error.empty());
  REQUIRE(plan.parts.size() == 2);
  REQUIRE(plan.occurrences.size() == 3);

  // Parts: named, colored, geometry centered at the part origin.
  const auto widget =
      std::find_if(plan.parts.begin(), plan.parts.end(),
                   [](const auto& p) { return p.name == "Widget"; });
  REQUIRE(widget != plan.parts.end());
  REQUIRE(widget->bodies.size() == 1);
  CHECK(widget->bodies[0].hasColor);
  CHECK_THAT(widget->bodies[0].color.r, WithinAbs(0.9, 0.05));
  CADShape widgetShape;
  REQUIRE(k.LoadBREP(widget->bodies[0].brepPath, widgetShape));
  glm::dvec3 min, max;
  widgetShape.GetBoundingBox(min, max);
  CHECK_THAT(glm::length((min + max) * 0.5), WithinAbs(0.0, 1e-4));
  CHECK_THAT(widgetShape.Volume(), WithinRel(8.0, 1e-4));

  // Occurrences: centered part + placement composes back to the file's
  // world positions. Box corner at origin → center (1,1,1); W2 is that
  // center pushed through xfB.
  const size_t wi = (size_t)(widget - plan.parts.begin());
  std::vector<const interchange::PlannedOccurrence*> ws;
  const interchange::PlannedOccurrence* pin = nullptr;
  for (const auto& o : plan.occurrences)
    (o.part == wi ? (void)ws.push_back(&o) : (void)(pin = &o));
  REQUIRE(ws.size() == 2);
  REQUIRE(pin != nullptr);
  if (glm::length(ws[0]->position) > glm::length(ws[1]->position))
    std::swap(ws[0], ws[1]);
  CHECK_THAT(glm::length(ws[0]->position - glm::dvec3(1, 1, 1)),
             WithinAbs(0.0, 1e-3));
  const glm::dvec3 expectB = glm::dvec3(xfB * glm::dvec4(1, 1, 1, 1));
  CHECK_THAT(glm::length(ws[1]->position - expectB), WithinAbs(0.0, 1e-3));
  // W2's orientation is the 90°-about-Z rotation.
  const glm::dvec3 xAxis = ws[1]->orientation * glm::dvec3(1, 0, 0);
  CHECK_THAT(xAxis.y, WithinAbs(1.0, 1e-3));
  // Pin: cylinder is axis-centered in XY, z spans [0,3] → center (0,0,1.5).
  CHECK_THAT(glm::length(pin->position - glm::dvec3(0, 10, 1.5)),
             WithinAbs(0.0, 1e-3));

  // The preloaded-model overload must plan IDENTICALLY to the path one. It
  // exists so ImportCADFile can hand on the model it already parsed to decide
  // part-vs-assembly instead of dropping it: the XCAF read is ~12 s on a
  // 48 MB / 299-product file against ~0.9 s for all of the extraction here,
  // so re-reading was most of the import. Same plan, one parse.
  CADKernel::ImportedModel reloaded;
  REQUIRE(k.LoadSTEPStructured(stepPath.string(), reloaded));
  const auto destDir2 =
      std::filesystem::temp_directory_path() / "designer_test_asm_out2";
  std::filesystem::remove_all(destDir2);
  const auto plan2 = interchange::BuildAssemblyImportPlan(
      reloaded, stepPath.string(), destDir2.string());
  REQUIRE(plan2.error.empty());
  REQUIRE(plan2.parts.size() == plan.parts.size());
  REQUIRE(plan2.occurrences.size() == plan.occurrences.size());
  for (size_t i = 0; i < plan.parts.size(); i++) {
    CHECK(plan2.parts[i].name == plan.parts[i].name);
    CHECK(plan2.parts[i].bodies[0].hasColor ==
          plan.parts[i].bodies[0].hasColor);
    CHECK_THAT(glm::length(plan2.parts[i].bodies[0].color -
                           plan.parts[i].bodies[0].color),
               WithinAbs(0.0, 1e-5));
  }
  for (size_t i = 0; i < plan.occurrences.size(); i++) {
    CHECK(plan2.occurrences[i].part == plan.occurrences[i].part);
    CHECK(plan2.occurrences[i].name == plan.occurrences[i].name);
    CHECK_THAT(glm::length(plan2.occurrences[i].position -
                           plan.occurrences[i].position),
               WithinAbs(0.0, 1e-4));
  }

  std::filesystem::remove(stepPath);
  std::filesystem::remove_all(destDir);
  std::filesystem::remove_all(destDir2);
}

#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <gp_Ax1.hxx>

// FacePlane's normal points OUT of the solid on every planar face, including
// a revolve's end faces, whose plane is often LEFT-handed: its axis is then
// the opposite of the surface normal, and taking the axis flipped the face.
// Laying a turned chess piece's underside up clamped it underside DOWN, and
// every depth derived on it came from the wrong end.
TEST_CASE("FacePlane's normal points out of the solid on a revolve's ends",
          "[cadkernel]") {
  BRepBuilderAPI_MakePolygon poly;
  poly.Add(gp_Pnt(0, 0, 0));
  poly.Add(gp_Pnt(0, 0, 10));
  poly.Add(gp_Pnt(30, 0, 10));
  poly.Add(gp_Pnt(30, 0, 0));
  poly.Close();
  const TopoDS_Face profile = BRepBuilderAPI_MakeFace(poly.Wire()).Face();
  BRepPrimAPI_MakeRevol revol(profile,
                              gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0)));
  REQUIRE(revol.IsDone());
  const CADShape bar(revol.Shape());
  int planar = 0;
  for (int f = 0; f < 16; f++) {
    glm::dvec3 c, n, u;
    if (!bar.FacePlane(f, c, n, u))
      continue;
    planar++;
    // A step along the normal from the face's centre is outside the solid.
    const glm::dvec3 out = c + n * 0.5;
    BRepClass3d_SolidClassifier probe(bar.GetShape(),
                                      gp_Pnt(out.x, out.y, out.z), 1e-6);
    INFO("face " << f << " normal " << n.x << "," << n.y << "," << n.z);
    CHECK(probe.State() == TopAbs_OUT);
  }
  CHECK(planar == 2);
}

// ---------------------------------------------------------------------------
// Import formats (docs/interchange/README.md#up-axis, #iges, #obj): which
// axis is up, IGES and OBJ. The fixtures are tests/fixtures/import/, made by
// its make_fixtures.py and make_iges.cpp.
// ---------------------------------------------------------------------------

#include "TestPaths.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/Measure.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/SketchFeature.h"
#include "core/io/ImportCheck.h"
#include "core/io/ImportUpAxis.h"

#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRep_Builder.hxx>
#include <GProp_GProps.hxx>
#include <IGESCAFControl_Writer.hxx>
#include <IGESControl_Controller.hxx>
#include <IGESControl_Writer.hxx>
#include <Quantity_Color.hxx>
#include <TDataStd_Name.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <XCAFApp_Application.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>

namespace {

std::string ImportFixture(const char* name) {
  return std::string(TestSourceDir()) + "/tests/fixtures/import/" + name;
}

// One Import of `path` in a fresh part, regenerated.
std::unique_ptr<Document>
ImportOne(const std::string& path,
          interchange::UpAxis up = interchange::UpAxis::Auto,
          double turnDeg = 0.0, bool keepOrigin = false) {
  auto doc = std::make_unique<Document>();
  auto f = std::make_unique<ImportFeature>("imp", path);
  f->upAxis = up;
  f->turnDeg = turnDeg;
  f->keepOrigin = keepOrigin;
  doc->AddFeature(std::move(f));
  return doc;
}

glm::dvec3 Extent(const Document& doc) {
  glm::dvec3 lo(1e300), hi(-1e300);
  for (const Body& b : doc.GetBodies()) {
    glm::dvec3 mn, mx;
    b.shape.GetBoundingBox(mn, mx);
    lo = glm::min(lo, mn);
    hi = glm::max(hi, mx);
  }
  return hi - lo;
}

const ImportFeature& TheImport(const Document& doc) {
  return *dynamic_cast<const ImportFeature*>(doc.GetFeature(0));
}

} // namespace

TEST_CASE("auto reads which axis is up from the file's header, and says why",
          "[kernel][import]") {
  using interchange::UpAxis;
  CADKernel& k = CADKernel::Instance();
  struct Row {
    const char* file;
    UpAxis applied;
    const char* inBecause;
  };
  // Each row with a real writer's header: SolidWorks 2024's and Autodesk's
  // are copied from real files (make_fixtures.py), ours is what
  // SaveSTEPModel writes.
  for (const Row& r : {
           Row{"box-solidworks.step", UpAxis::PosY,
               "FILE_NAME originating_system 'SolidWorks 2024': "
               "SolidWorks writes Y up"},
           Row{"box-autodesk.step", UpAxis::None,
               "not a writer known to write Y up"},
           Row{"box-lobole.step", UpAxis::None, "writes Z up"},
       }) {
    INFO(r.file);
    CADKernel::ImportedModel m;
    REQUIRE(k.LoadSTEPStructured(ImportFixture(r.file), m));
    CHECK(m.origin.format == "STEP");
    const interchange::UpDecision d =
        interchange::DecideUpAxis(UpAxis::Auto, m.origin);
    INFO(d.because);
    CHECK(d.applied == r.applied);
    CHECK(d.because.find(r.inBecause) != std::string::npos);
  }
  // IGES: the global section's native system ID feeds the same table.
  CADKernel::ImportedModel ig;
  REQUIRE(k.LoadIGESStructured(ImportFixture("box-solidworks.igs"), ig));
  CHECK(interchange::DecideUpAxis(UpAxis::Auto, ig.origin).applied ==
        UpAxis::PosY);
  CADKernel::ImportedModel plain;
  REQUIRE(k.LoadIGESStructured(ImportFixture("box-solid.igs"), plain));
  CHECK(interchange::DecideUpAxis(UpAxis::Auto, plain.origin).applied ==
        UpAxis::None);
  // No header at all: none, and it says that is why.
  for (const char* fmt : {"STL", "BREP", "OBJ"}) {
    CADKernel::FileHeader h;
    h.format = fmt;
    const auto d = interchange::DecideUpAxis(UpAxis::Auto, h);
    CHECK(d.applied == UpAxis::None);
    CHECK(d.because.find("no header") != std::string::npos);
  }
  // Asked for, applied as asked whatever the header says.
  CADKernel::ImportedModel sw;
  REQUIRE(k.LoadSTEPStructured(ImportFixture("box-solidworks.step"), sw));
  CHECK(interchange::DecideUpAxis(UpAxis::None, sw.origin).applied ==
        UpAxis::None);
  CHECK(interchange::DecideUpAxis(UpAxis::NegX, sw.origin).applied ==
        UpAxis::NegX);
  // An unknown name is refused, never read as a default.
  UpAxis u = UpAxis::Auto;
  CHECK_FALSE(interchange::UpAxisFromString("y", u));
  CHECK_FALSE(interchange::UpAxisFromString("+Y", u));
  CHECK(interchange::UpAxisFromString("-z", u));
  CHECK(u == UpAxis::NegZ);
}

TEST_CASE("each up axis stands the 30 mm along Z, and SolidWorks' front on -Y",
          "[kernel][import]") {
  using interchange::UpAxis;
  CADKernel& k = CADKernel::Instance();
  // A box 10 x 20 x 30 with the 30 along the axis the file calls up, and
  // the file written by us (auto = none), the axis asked for explicitly.
  struct Row {
    UpAxis up;
    glm::dvec3 size;
  };
  for (const Row& r :
       {Row{UpAxis::PosX, {30, 10, 20}}, Row{UpAxis::NegX, {30, 10, 20}},
        Row{UpAxis::PosY, {10, 30, 20}}, Row{UpAxis::NegY, {10, 30, 20}},
        Row{UpAxis::NegZ, {10, 20, 30}}}) {
    INFO(interchange::ToString(r.up));
    CADKernel::ImportedModel m;
    m.products.push_back(
        {k.CreateBox(glm::dvec3(0.0), r.size), "Box", false, glm::vec3(0)});
    m.instances.push_back({0, glm::dmat4(1.0), "Box"});
    const auto path =
        std::filesystem::temp_directory_path() /
        ("lobole_up_" + std::string(interchange::ToString(r.up)) + ".step");
    REQUIRE(k.SaveSTEPStructured(path.string(), m));
    const auto doc = ImportOne(path.string(), r.up);
    REQUIRE(doc->GetBodies().size() == 1);
    CHECK_THAT(Extent(*doc).z, WithinAbs(30.0, 1e-6));
    CHECK(TheImport(*doc).UpApplied().applied == r.up);
    // The table's turn exactly: the up axis lands on +Z.
    const glm::dmat4 R = interchange::UpAxisRotation(r.up, 0.0);
    glm::dvec3 upVec(0.0);
    switch (r.up) {
    case UpAxis::PosX:
      upVec = {1, 0, 0};
      break;
    case UpAxis::NegX:
      upVec = {-1, 0, 0};
      break;
    case UpAxis::PosY:
      upVec = {0, 1, 0};
      break;
    case UpAxis::NegY:
      upVec = {0, -1, 0};
      break;
    default:
      upVec = {0, 0, -1};
      break;
    }
    CHECK(glm::dvec3(R * glm::dvec4(upVec, 0.0)) == glm::dvec3(0, 0, 1));
    std::filesystem::remove(path);
  }

  // The SolidWorks fixture: x 0..10, y 0..30 (up), z 0..20 (its front).
  // auto stands it up, and with the file's coordinates kept the front half
  // of the box is on OUR front, -Y.
  const auto sw = ImportOne(ImportFixture("box-solidworks.step"), UpAxis::Auto,
                            0.0, /*keepOrigin=*/true);
  REQUIRE(sw->GetBodies().size() == 1);
  glm::dvec3 mn, mx;
  sw->GetBodies()[0].shape.GetBoundingBox(mn, mx);
  CHECK_THAT(mn.z, WithinAbs(0.0, 1e-6));
  CHECK_THAT(mx.z, WithinAbs(30.0, 1e-6));
  CHECK_THAT(mn.y, WithinAbs(-20.0, 1e-6));
  CHECK_THAT(mx.y, WithinAbs(0.0, 1e-6));
  CHECK_THAT(mn.x, WithinAbs(0.0, 1e-6));
  CHECK_THAT(mx.x, WithinAbs(10.0, 1e-6));

  // turn_deg turns about world Z after the axis.
  const auto turned =
      ImportOne(ImportFixture("box-solidworks.step"), UpAxis::Auto, 90.0);
  CHECK_THAT(Extent(*turned).x, WithinAbs(20.0, 1e-6));
  CHECK_THAT(Extent(*turned).y, WithinAbs(10.0, 1e-6));
  CHECK_THAT(Extent(*turned).z, WithinAbs(30.0, 1e-6));
  // none leaves the file as it is.
  const auto none =
      ImportOne(ImportFixture("box-solidworks.step"), UpAxis::None);
  CHECK_THAT(Extent(*none).y, WithinAbs(30.0, 1e-6));
}

TEST_CASE("a sketch on an imported face follows an up-axis change",
          "[kernel][import]") {
  using interchange::UpAxis;
  Document doc;
  doc.AddFeature(std::make_unique<ImportFeature>(
      "sw", ImportFixture("box-solidworks.step")));
  REQUIRE(doc.GetBodies().size() == 1);
  // Stood up (+y): the top face is the file's +Y face.
  const Body& body = doc.GetBodies()[0];
  std::string top;
  for (const auto& [index, name] : body.elementMap.names) {
    const auto info = Measure::DescribeFaceAt(body, index);
    if (info && info->normal.z > 0.99)
      top = name;
  }
  REQUIRE(!top.empty());
  const uint64_t importId = doc.GetFeature(0)->GetId();
  auto sk =
      std::make_unique<SketchFeature>("On top", SketchPlane(PlaneType::XY));
  sk->faceRef = ElementRef{importId, top};
  sk->AddRectangle({-2, -2}, {2, 2});
  doc.AddFeature(std::move(sk));
  const uint64_t skId = doc.GetFeature(1)->GetId();
  doc.AddFeature(std::make_unique<ExtrudeFeature>("Boss", skId, 3.0,
                                                  ExtrudeMode::NewBody));
  REQUIRE(doc.Regenerate());
  REQUIRE(doc.GetBodies().size() == 2);
  glm::dvec3 mn, mx;
  doc.GetBodies()[1].shape.GetBoundingBox(mn, mx);
  CHECK_THAT(mn.z, WithinAbs(15.0, 1e-4)); // on the top of a centred 30

  // Laid back down: the same face is now the file's +Y side, and the boss
  // follows it there — the turn is a placement, the face keeps its name.
  dynamic_cast<ImportFeature*>(doc.GetFeature(0))->upAxis = UpAxis::None;
  REQUIRE(doc.Regenerate());
  for (const auto& f : doc.GetFeatures())
    CHECK(f->GetError().empty());
  REQUIRE(doc.GetBodies().size() == 2);
  doc.GetBodies()[1].shape.GetBoundingBox(mn, mx);
  CHECK_THAT(mn.y, WithinAbs(15.0, 1e-4));
  CHECK_THAT(mx.y - mn.y, WithinAbs(3.0, 1e-4));
}

TEST_CASE("an assembly import turns every placement as R·P·R⁻¹",
          "[kernel][import][assembly]") {
  using interchange::UpAxis;
  CADKernel& k = CADKernel::Instance();
  CADKernel::ImportedModel model;
  model.products.push_back({k.CreateBox(glm::dvec3(0.0), glm::dvec3(2, 4, 6)),
                            "Block", false, glm::vec3(0)});
  const glm::dmat4 P =
      glm::translate(glm::dmat4(1.0), glm::dvec3(10, 5, -3)) *
      glm::rotate(glm::dmat4(1.0), glm::radians(30.0), glm::dvec3(0, 0, 1));
  model.instances.push_back({0, glm::dmat4(1.0), "A"});
  model.instances.push_back({0, P, "B"});
  const auto dir =
      std::filesystem::temp_directory_path() / "lobole_up_asm_plan";
  std::filesystem::remove_all(dir);
  const auto plan = interchange::BuildAssemblyImportPlan(
      model, "rig.step", dir.string(), nullptr, UpAxis::PosY, 15.0);
  REQUIRE(plan.error.empty());
  CHECK(plan.up.applied == UpAxis::PosY);
  REQUIRE(plan.parts.size() == 1);
  // The part tab turns itself (a .brep has no header) and keeps the
  // .brep's origin, which the placement assumes.
  CHECK(plan.parts[0].upAxis == UpAxis::PosY);
  CHECK(plan.parts[0].turnDeg == 15.0);
  CHECK(plan.parts[0].keepOrigin);
  REQUIRE(plan.occurrences.size() == 2);
  const glm::dmat4 R = interchange::UpAxisRotation(UpAxis::PosY, 15.0);
  const glm::dvec3 c(1, 2, 3); // the block's centre in the file
  // Each part-tab point x (= R·(file point − c)) lands at R·P·(file point).
  CADShape part;
  REQUIRE(k.LoadBREP(plan.parts[0].bodies[0].brepPath, part));
  for (size_t i = 0; i < 2; i++) {
    const glm::dmat4 Pi = model.instances[i].transform;
    const auto& o = plan.occurrences[i];
    const glm::dmat4 O = glm::translate(glm::dmat4(1.0), o.position) *
                         glm::mat4_cast(o.orientation);
    for (const glm::dvec3 fileP :
         {glm::dvec3(0, 0, 0), glm::dvec3(2, 4, 6), glm::dvec3(2, 0, 6)}) {
      const glm::dvec3 inTab = glm::dvec3(R * glm::dvec4(fileP - c, 1.0));
      const glm::dvec3 world = glm::dvec3(O * glm::dvec4(inTab, 1.0));
      const glm::dvec3 want = glm::dvec3(R * Pi * glm::dvec4(fileP, 1.0));
      CHECK_THAT(glm::length(world - want), WithinAbs(0.0, 1e-9));
    }
  }
  std::filesystem::remove_all(dir);
}

// A part of several bodies is ONE STEP product whose solids carry the
// bodies' names; the reader takes it back body for body: a body a boolean
// left as a compound of one solid keeps its name, a body of two solids is
// one body, and a one-body part of two solids is not split at all.
TEST_CASE("a several-body part reads back body for body",
          "[kernel][import][step]") {
  CADKernel& k = CADKernel::Instance();
  const auto box = [&](double x) {
    return k.CreateBox(glm::dvec3(x, 0, 0), glm::dvec3(x + 2, 2, 2));
  };
  CADKernel::StepExportModel model;
  model.parts.push_back(
      {"Bracket",
       {{CADShape::CompoundOf({box(0)}), "Plate", glm::vec3(0.8f, 0.1f, 0.1f)},
        {CADShape::CompoundOf({box(10), box(20)}), "Pins", std::nullopt},
        {box(30), "Boss", std::nullopt}}});
  model.parts.push_back(
      {"Two", {{CADShape::CompoundOf({box(0), box(5)}), "Two", std::nullopt}}});
  CADKernel::StepAssembly rig{"Rig", {}};
  for (int i = 0; i < 2; i++)
    rig.components.push_back(
        {false, 0, glm::translate(glm::dmat4(1.0), glm::dvec3(0, 10.0 * i, 0)),
         "B" + std::to_string(i + 1)});
  rig.components.push_back(
      {false, 1, glm::translate(glm::dmat4(1.0), glm::dvec3(0, 50, 0)), "T"});
  model.assemblies.push_back(rig);
  model.rootIsAssembly = true;
  const auto path =
      (std::filesystem::temp_directory_path() / "lobole_bodies.step").string();
  REQUIRE(k.SaveSTEPModel(path, model));

  CADKernel::ImportedModel back;
  REQUIRE(k.LoadSTEPStructured(path, back));
  REQUIRE(back.products.size() == 4); // three bodies of one part, and Two
  CHECK(back.Placements() == 3);
  CHECK(back.instances.size() == 2 * 3 + 1);
  std::map<std::string, const CADKernel::ImportedShape*> byName;
  for (const auto& p : back.products)
    byName[p.name] = &p;
  REQUIRE(byName.count("Plate"));
  REQUIRE(byName.count("Pins"));
  REQUIRE(byName.count("Boss"));
  REQUIRE(byName.count("Two"));
  CHECK(byName["Plate"]->partName == "Bracket");
  CHECK(byName["Plate"]->part == byName["Pins"]->part);
  CHECK(byName["Plate"]->hasColor);
  CHECK_THAT(byName["Plate"]->color.r, WithinAbs(0.8, 0.01));
  CHECK(byName["Pins"]->shape.SolidCount() == 2);
  CHECK(byName["Two"]->part == SIZE_MAX);
  CHECK(byName["Two"]->shape.SolidCount() == 2);

  // The flat reader: one shape a placed body.
  std::vector<CADShape> leaves;
  REQUIRE(k.LoadSTEP(path, leaves));
  CHECK(leaves.size() == 2 * 3 + 1);
  std::filesystem::remove(path);
}

// A placement that reflects is the part's other hand: a mirrored occurrence
// of the SAME part (its own BOM row), placed by the rigid rest. quat_cast of
// a reflecting matrix was a wrong turn, without a word.
TEST_CASE("an assembly import places a reflecting instance as the other hand",
          "[kernel][import][assembly]") {
  CADKernel& k = CADKernel::Instance();
  CADKernel::ImportedModel model;
  // An L: not symmetric about any plane through its centre.
  model.products.push_back(
      {k.CreateBox(glm::dvec3(0.0), glm::dvec3(10, 2, 2))
           .Union(k.CreateBox(glm::dvec3(0.0), glm::dvec3(2, 6, 2))),
       "Lug", false, glm::vec3(0)});
  const glm::dmat4 M =
      glm::translate(glm::dmat4(1.0), glm::dvec3(40, 5, 0)) *
      glm::rotate(glm::dmat4(1.0), glm::radians(30.0), glm::dvec3(0, 0, 1)) *
      glm::scale(glm::dmat4(1.0), glm::dvec3(-1, 1, 1));
  model.instances.push_back({0, glm::dmat4(1.0), "Right"});
  model.instances.push_back({0, M, "Left"});
  const auto dir =
      std::filesystem::temp_directory_path() / "lobole_mirror_plan";
  std::filesystem::remove_all(dir);
  const auto plan = interchange::BuildAssemblyImportPlan(
      model, "pair.step", dir.string(), nullptr, interchange::UpAxis::None);
  REQUIRE(plan.error.empty());
  REQUIRE(plan.parts.size() == 1);
  REQUIRE(plan.occurrences.size() == 2);
  CHECK_FALSE(plan.occurrences[0].mirror);
  REQUIRE(plan.occurrences[1].mirror);
  // The part tab's point x is the file's x - c; a mirrored occurrence shows
  // it reflected about the part's XZ plane, then placed.
  glm::dvec3 lo, hi;
  model.products[0].shape.GetBoundingBox(lo, hi);
  const glm::dvec3 c = (lo + hi) * 0.5;
  const auto& o = plan.occurrences[1];
  const glm::dmat4 O = glm::translate(glm::dmat4(1.0), o.position) *
                       glm::mat4_cast(o.orientation) *
                       glm::scale(glm::dmat4(1.0), glm::dvec3(1, -1, 1));
  for (const glm::dvec3 fileP :
       {glm::dvec3(0, 0, 0), glm::dvec3(10, 2, 2), glm::dvec3(2, 6, 0)}) {
    const glm::dvec3 world = glm::dvec3(O * glm::dvec4(fileP - c, 1.0));
    const glm::dvec3 want = glm::dvec3(M * glm::dvec4(fileP, 1.0));
    CHECK_THAT(glm::length(world - want), WithinAbs(0.0, 1e-9));
  }
  std::filesystem::remove_all(dir);
}

TEST_CASE("IGES reads names and colours as STEP does, and sews surfaces",
          "[kernel][import]") {
  CADKernel& k = CADKernel::Instance();
  // One XCAF document, written both ways: a named, coloured box.
  Handle(TDocStd_Document) doc;
  XCAFApp_Application::GetApplication()->NewDocument("BinXCAF", doc);
  Handle(XCAFDoc_ShapeTool) shapes =
      XCAFDoc_DocumentTool::ShapeTool(doc->Main());
  Handle(XCAFDoc_ColorTool) colors =
      XCAFDoc_DocumentTool::ColorTool(doc->Main());
  const TDF_Label label =
      shapes->AddShape(BRepPrimAPI_MakeBox(4.0, 5.0, 6.0).Shape(), false);
  TDataStd_Name::Set(label, "Widget");
  colors->SetColor(label, Quantity_Color(0.9, 0.1, 0.1, Quantity_TOC_RGB),
                   XCAFDoc_ColorSurf);
  const auto igs = std::filesystem::temp_directory_path() / "lobole_named.igs";
  {
    IGESControl_Controller::Init();
    IGESCAFControl_Writer writer;
    REQUIRE(writer.Transfer(doc));
    REQUIRE(writer.Write(igs.string().c_str()));
  }
  XCAFApp_Application::GetApplication()->Close(doc);
  CADKernel::ImportedModel fromIges;
  REQUIRE(k.LoadIGESStructured(igs.string(), fromIges));
  REQUIRE(fromIges.products.size() == 1);
  CHECK(fromIges.products[0].name == "Widget");
  REQUIRE(fromIges.products[0].hasColor);
  CHECK_THAT(fromIges.products[0].color.r, WithinAbs(0.9, 0.02));
  CHECK_THAT(fromIges.products[0].color.g, WithinAbs(0.1, 0.02));
  CHECK_THAT(fromIges.products[0].shape.Volume(), WithinRel(120.0, 1e-6));
  std::filesystem::remove(igs);

  // Trimmed surfaces (entity 144), the way IGES usually arrives: sewn at
  // the file's resolution into a solid.
  CADKernel::ImportedModel surfaces;
  REQUIRE(k.LoadIGESStructured(ImportFixture("box-surfaces.igs"), surfaces));
  REQUIRE(surfaces.products.size() == 1);
  CHECK(surfaces.products[0].shape.SolidCount() == 1);
  CHECK_THAT(surfaces.products[0].shape.Volume(), WithinRel(6000.0, 1e-6));
  CHECK(surfaces.notes.empty()); // closed at its own resolution: nothing to say
  CADKernel::ImportedModel solid;
  REQUIRE(k.LoadIGESStructured(ImportFixture("box-solid.igs"), solid));
  CHECK_THAT(solid.products[0].shape.Volume(), WithinRel(6000.0, 1e-6));

  // An open surface stays a shell, and says so; a lone face has no volume
  // and is skipped, named, rather than dropped without a word.
  const auto open = std::filesystem::temp_directory_path() / "lobole_open.igs";
  {
    const TopoDS_Shape box = BRepPrimAPI_MakeBox(10.0, 10.0, 10.0).Shape();
    BRepBuilderAPI_Sewing five;
    int n = 0;
    for (TopExp_Explorer ex(box, TopAbs_FACE); ex.More(); ex.Next())
      if (n++ < 5)
        five.Add(ex.Current());
    five.Perform();
    IGESControl_Controller::Init();
    IGESControl_Writer writer("MM", 0);
    writer.AddShape(five.SewedShape());
    writer.ComputeModel();
    REQUIRE(writer.Write(open.string().c_str()));
  }
  CADKernel::ImportedModel shell;
  REQUIRE(k.LoadIGESStructured(open.string(), shell));
  REQUIRE(shell.notes.size() == 1);
  CHECK(shell.notes[0].find("open shell") != std::string::npos);
  const auto doc2 = ImportOne(open.string());
  CHECK(doc2->GetFeature(0)->GetWarning().find("open shell") !=
        std::string::npos);
  std::filesystem::remove(open);
  const auto lone = std::filesystem::temp_directory_path() / "lobole_face.igs";
  {
    IGESControl_Controller::Init();
    IGESControl_Writer writer("MM", 0);
    writer.AddShape(
        TopExp_Explorer(BRepPrimAPI_MakeBox(5.0, 5.0, 5.0).Shape(), TopAbs_FACE)
            .Current());
    writer.ComputeModel();
    REQUIRE(writer.Write(lone.string().c_str()));
  }
  const auto doc3 = ImportOne(lone.string());
  CHECK(doc3->GetBodies().empty());
  const std::string why = doc3->GetFeature(0)->GetError();
  INFO(why);
  CHECK(why.find("skipped 1 of 1") != std::string::npos);
  CHECK(why.find("a surface, not a solid") != std::string::npos);
  std::filesystem::remove(lone);

  // Each face an entity of its own, unnamed: six products in XCAF, one
  // quilt sewn shut into the box (MergeLooseSurfaces), not six open faces.
  const auto six = std::filesystem::temp_directory_path() / "lobole_six.igs";
  {
    IGESControl_Controller::Init();
    IGESControl_Writer writer("MM", 0);
    for (TopExp_Explorer ex(BRepPrimAPI_MakeBox(10.0, 20.0, 30.0).Shape(),
                            TopAbs_FACE);
         ex.More(); ex.Next())
      writer.AddShape(ex.Current());
    writer.ComputeModel();
    REQUIRE(writer.Write(six.string().c_str()));
  }
  CADKernel::ImportedModel faces;
  REQUIRE(k.LoadIGESStructured(six.string(), faces));
  REQUIRE(faces.instances.size() == 1);
  const CADShape& box = faces.products[faces.instances[0].product].shape;
  CHECK(box.SolidCount() == 1);
  CHECK_THAT(box.Volume(), WithinRel(6000.0, 1e-6));
  std::filesystem::remove(six);
}

// A box of six trimmed planes whose edge stops 0.01 mm short of its corner
// in both faces that use it (solidcraft#3845): past the file's resolution
// and past 1/10000 of the 37 mm box, so it came in as an open shell. Sewn
// wider in steps up to 1/1000 of its size, it closes at 1/5000 and the note
// says so; a gap wider than that stays open, and the note names how far it
// was tried (docs/interchange/README.md#iges).
TEST_CASE("an IGES box whose faces miss by a small gap is sewn shut, and "
          "says at what",
          "[kernel][import][iges]") {
  CADKernel& k = CADKernel::Instance();
  CADKernel::ImportedModel gap;
  REQUIRE(
      k.LoadIGESStructured(std::string(TestSourceDir()) +
                               "/tests/kernel_cases/solidcraft/import/"
                               "3845-iges-trim-pieces-miss-by-a-gap/input.igs",
                           gap));
  REQUIRE(gap.instances.size() == 1);
  const CADShape& box = gap.products[gap.instances[0].product].shape;
  CHECK(box.SolidCount() == 1);
  CHECK_THAT(box.Volume(), WithinRel(6000.0, 1e-4));
  REQUIRE(gap.notes.size() == 1);
  INFO(gap.notes[0]);
  CHECK(gap.notes[0].find("sewn into 1 solid") != std::string::npos);
  CHECK(gap.notes[0].find("1/5000 of its size") != std::string::npos);

  // The top face lifted 1 mm: 1/37 of the box, not a gap sewing closes.
  const auto lifted =
      std::filesystem::temp_directory_path() / "lobole_lifted.igs";
  {
    IGESControl_Controller::Init();
    IGESControl_Writer writer("MM", 0);
    gp_Trsf up;
    up.SetTranslation(gp_Vec(0, 0, 1.0));
    for (TopExp_Explorer ex(BRepPrimAPI_MakeBox(10.0, 20.0, 30.0).Shape(),
                            TopAbs_FACE);
         ex.More(); ex.Next()) {
      GProp_GProps props;
      BRepGProp::SurfaceProperties(ex.Current(), props);
      const bool top = std::abs(props.CentreOfMass().Z() - 30.0) < 1e-9;
      writer.AddShape(top ? ex.Current().Moved(TopLoc_Location(up))
                          : ex.Current());
    }
    writer.ComputeModel();
    REQUIRE(writer.Write(lifted.string().c_str()));
  }
  CADKernel::ImportedModel open;
  REQUIRE(k.LoadIGESStructured(lifted.string(), open));
  REQUIRE(open.notes.size() == 1);
  INFO(open.notes[0]);
  CHECK(open.notes[0].find("open shell") != std::string::npos);
  CHECK(open.notes[0].find("1/1000 of its size") != std::string::npos);
  std::filesystem::remove(lifted);
}

TEST_CASE("an imported solid that is open or inside out comes in, named",
          "[kernel][import]") {
  // The box with one face taken out of its shell by hand
  // (make_fixtures.py's open_box): it still comes in, since the geometry
  // is what the user wanted, and the warning names it and why.
  const auto open = ImportOne(ImportFixture("box-open.step"));
  REQUIRE(open->GetBodies().size() == 1);
  const std::string said = open->GetFeature(0)->GetWarning();
  INFO(said);
  CHECK(said.find("came in open: 4 free edges") != std::string::npos);
  // The same box whole says nothing.
  const auto whole = ImportOne(ImportFixture("box-lobole.step"));
  REQUIRE(whole->GetBodies().size() == 1);
  CHECK(whole->GetFeature(0)->GetWarning().find("came in") ==
        std::string::npos);

  // Inside out: a solid whose shell faces in measures a negative volume.
  const CADShape box(BRepPrimAPI_MakeBox(2.0, 3.0, 4.0).Shape());
  CHECK(interchange::CheckImportedSolid(box).empty());
  const CADShape inverted(
      BRepPrimAPI_MakeBox(2.0, 3.0, 4.0).Shape().Reversed());
  CHECK(interchange::CheckImportedSolid(inverted).find("inside out") !=
        std::string::npos);
  // Past the face budget it is named as not checked, not passed.
  TopoDS_Compound many;
  BRep_Builder bb;
  bb.MakeCompound(many);
  for (size_t i = 0; i * 6 <= interchange::kImportCheckFaceLimit; i++)
    bb.Add(many,
           BRepPrimAPI_MakeBox(gp_Pnt(3.0 * double(i), 0.0, 0.0), 1.0, 1.0, 1.0)
               .Shape());
  CHECK(interchange::CheckImportedSolid(CADShape(many), 1.0)
            .find("was not checked") != std::string::npos);
}

TEST_CASE("an IGES import refuses `units`, which the file declares",
          "[kernel][import]") {
  auto doc = std::make_unique<Document>();
  auto f =
      std::make_unique<ImportFeature>("igs", ImportFixture("box-solid.igs"));
  f->lengthUnit = units::Length::Inch;
  doc->AddFeature(std::move(f));
  CHECK(doc->GetBodies().empty());
  CHECK(doc->GetFeature(0)->GetError().find("IGES, which declares its own") !=
        std::string::npos);
  // And an extension no reader takes is refused, naming the ones that are.
  const auto bad = ImportOne(ImportFixture("plate-ezdxf.dxf"));
  CHECK(bad->GetFeature(0)->GetError().find("accepted: .step/.stp") !=
        std::string::npos);
}

TEST_CASE(
    "an OBJ imports as named, coloured solids in the unit it was drawn in",
    "[kernel][import]") {
  const auto doc = ImportOne(ImportFixture("two-cubes.obj"));
  REQUIRE(doc->GetBodies().size() == 2);
  std::map<std::string, const Body*> byName;
  for (const Body& b : doc->GetBodies())
    byName[b.name] = &b;
  REQUIRE(byName.contains("Red"));
  REQUIRE(byName.contains("Blue"));
  CHECK_THAT(byName["Red"]->shape.Volume(), WithinRel(1000.0, 1e-6));
  CHECK_THAT(byName["Blue"]->shape.Volume(), WithinRel(216.0, 1e-6));
  REQUIRE(byName["Red"]->hasDisplayColor);
  CHECK(byName["Red"]->displayColor.r > byName["Red"]->displayColor.b);
  REQUIRE(byName["Blue"]->hasDisplayColor);
  CHECK(byName["Blue"]->displayColor.b > byName["Blue"]->displayColor.r);
  // `auto` is none for an OBJ, and the reason names the usual Y up.
  CHECK(TheImport(*doc).UpApplied().because.find("usually Y up") !=
        std::string::npos);
  // Drawn in cm: ten times a side.
  auto cm = std::make_unique<Document>();
  auto f =
      std::make_unique<ImportFeature>("cm", ImportFixture("two-cubes.obj"));
  f->lengthUnit = units::Length::Centimetre;
  cm->AddFeature(std::move(f));
  REQUIRE(cm->GetBodies().size() == 2);
  double total = 0.0;
  for (const Body& b : cm->GetBodies())
    total += b.shape.Volume();
  CHECK_THAT(total, WithinRel(1216.0 * 1000.0, 1e-6));
}

TEST_CASE("our own glTF and PLY read back where they were written",
          "[kernel][import]") {
  // export_visual's writer (MeshExport::SaveVisual) and the import's
  // readers agree: a glTF written in metres and Y up comes back in mm and
  // Z up, a PLY as it was written, each at its placement and closed
  // (docs/interchange/README.md#ply-and-gltf).
  CADKernel& k = CADKernel::Instance();
  MeshExport::Item item;
  item.shape = k.CreateBox(10.0, 20.0, 30.0);
  item.name = "Box";
  item.transform = glm::translate(glm::mat4(1.0f), {5.0f, 6.0f, 7.0f});
  glm::dvec3 lo0, hi0;
  item.shape.GetBoundingBox(lo0, hi0, true);
  lo0 += glm::dvec3(5, 6, 7);
  hi0 += glm::dvec3(5, 6, 7);
  for (const char* ext : {".glb", ".ply"}) {
    INFO(ext);
    const auto path = std::filesystem::temp_directory_path() /
                      ("lobole_own_visual_" + std::to_string(::getpid()) + ext);
    std::string error;
    if (!MeshExport::SaveVisual(path.string(), {item}, 0.1, &error)) {
      // OpenCASCADE 7.6 (Ubuntu 24.04) has no PLY writer, and says so.
      CHECK(std::string(ext) == ".ply");
      CHECK(error.find("OpenCASCADE 7.7") != std::string::npos);
      continue;
    }
    Document doc;
    auto f = std::make_unique<ImportFeature>("own", path.string());
    f->keepOrigin = true;
    f->representation = mesh::Representation::Mesh;
    doc.AddFeature(std::move(f));
    INFO(doc.GetFeature(0)->GetError());
    REQUIRE(doc.GetBodies().size() == 1);
    const Body& b = doc.GetBodies()[0];
    REQUIRE(b.IsMesh());
    CHECK(b.mesh->Closed());
    CHECK_THAT(b.mesh->Volume(), WithinRel(6000.0, 1e-5));
    glm::dvec3 lo, hi;
    b.mesh->Bounds(lo, hi);
    for (int i = 0; i < 3; i++) {
      CHECK_THAT(lo[i], WithinAbs(lo0[i], 1e-4));
      CHECK_THAT(hi[i], WithinAbs(hi0[i], 1e-4));
    }
    std::filesystem::remove(path);
  }
}

TEST_CASE("our own STEP names Loböle as its writer", "[kernel][import]") {
  CADKernel& k = CADKernel::Instance();
  CADKernel::ImportedModel m;
  m.products.push_back({k.CreateBox(1.0, 1.0, 1.0), "B", false, glm::vec3(0)});
  m.instances.push_back({0, glm::dmat4(1.0), "B"});
  const auto path = std::filesystem::temp_directory_path() / "lobole_own.step";
  REQUIRE(k.SaveSTEPStructured(path.string(), m));
  CADKernel::ImportedModel back;
  REQUIRE(k.LoadSTEPStructured(path.string(), back));
  REQUIRE(!back.origin.fields.empty());
  CHECK(back.origin.fields[0].first == "FILE_NAME originating_system");
  CHECK(back.origin.fields[0].second.rfind("Lob\xc3\xb6le ", 0) == 0);
  const auto d =
      interchange::DecideUpAxis(interchange::UpAxis::Auto, back.origin);
  CHECK(d.applied == interchange::UpAxis::None);
  CHECK(d.because.find("Lob\xc3\xb6le writes Z up") != std::string::npos);
  std::filesystem::remove(path);
}

#include "TestIO.h"

#include <fstream>
#include <nlohmann/json.hpp>

TEST_CASE("an Import saved before up_axis existed reloads unmoved",
          "[kernel][import][io]") {
  const int now = DocumentIO::DocumentFormatVersion();
  const auto write = [&](int version) {
    const nlohmann::json j = {
        {"format", "designer-document"},
        {"version", version},
        {"features",
         {{{"type", "Import"},
           {"name", "Bought part"},
           {"id", 1},
           {"path", ImportFixture("box-solidworks.step")}}}}};
    const auto path = std::filesystem::temp_directory_path() /
                      ("lobole_up_v" + std::to_string(version) + ".json");
    std::ofstream(path) << j.dump();
    return path;
  };
  // Saved before the field (it arrived in v190): `none`, exactly where it
  // was (30 along Y). Not `now - 1`, which is v190 itself once a later
  // format change lands.
  const auto old = write(189);
  const auto before = testio::Load(old.string());
  REQUIRE(before != nullptr);
  CHECK(TheImport(*before).upAxis == interchange::UpAxis::None);
  CHECK_THAT(Extent(*before).y, WithinAbs(30.0, 1e-6));
  // The same feature written now without the field is `auto`, and stands.
  const auto fresh = write(now);
  const auto after = testio::Load(fresh.string());
  REQUIRE(after != nullptr);
  CHECK(TheImport(*after).upAxis == interchange::UpAxis::Auto);
  CHECK_THAT(Extent(*after).z, WithinAbs(30.0, 1e-6));
  std::filesystem::remove(old);
  std::filesystem::remove(fresh);
}

// CADShape::UnionOf: the one-shape union an STL export takes of a
// part's bodies. A print plate is a hundred pieces that touch nothing, and
// fused one Union at a time it re-processed the growing whole for every
// piece: 42 s of plate 4's export, now 0.7 s
// (docs/tolerances/README.md#exporting-a-printed-part).
TEST_CASE("UnionOf fuses only what may touch, in body order, once",
          "[kernel][boolean]") {
  auto& k = CADKernel::Instance();
  constexpr int kPieces = 120;
  std::vector<CADShape> parts;
  for (int i = 0; i < kPieces; ++i) {
    const glm::dvec3 at(3.0 * (i % 12), 3.0 * (i / 12), 0.0);
    parts.push_back(k.CreateBox(at, at + glm::dvec3(1.0 + 0.01 * i)));
  }
  // The last one overlaps the second: those two are one.
  parts.push_back(
      k.CreateBox(glm::dvec3(3.5, 0.0, 0.0), glm::dvec3(4.5, 1.0, 1.0)));

  const std::clock_t t0 = std::clock();
  const CADShape u = CADShape::UnionOf(parts);
  const double cpu = double(std::clock() - t0) / CLOCKS_PER_SEC;
  REQUIRE(u.IsValid());

  const std::vector<CADShape> solids = u.SplitSolids();
  REQUIRE(solids.size() == kPieces); // one more body, fused with another
  double expected = 0.0;
  for (int i = 0; i < kPieces; ++i)
    expected += std::pow(1.0 + 0.01 * i, 3);
  expected += 1.0 - 0.51; // the last cube, less its 0.51 inside the second
  CHECK_THAT(u.Volume(), WithinRel(expected, 1e-6));
  // In body order: each solid is the piece it came from, the fused pair
  // where its first part was.
  for (int i = 0; i < kPieces; ++i) {
    const double alone = std::pow(1.0 + 0.01 * i, 3);
    const double want = i == 1 ? alone + 1.0 - 0.51 : alone;
    INFO("solid " << i);
    CHECK_THAT(solids[static_cast<size_t>(i)].Volume(), WithinRel(want, 1e-6));
  }
  // The same bodies give the same shape: the same solids in the same order.
  const std::vector<CADShape> again = CADShape::UnionOf(parts).SplitSolids();
  REQUIRE(again.size() == solids.size());
  for (size_t i = 0; i < again.size(); ++i)
    CHECK(again[i].Volume() == solids[i].Volume());

  // COST (CPU time; docs/ui/testing.md#tests-that-time-things): one fuse of
  // the overlapping pair. The chain of Unions it replaced is quadratic: 0.26
  // s of CPU on 49 of these boxes, 1.9 s on these 121; this, 0.005 s. The
  // bound is far from both, for an E-core and the sanitizers.
  INFO("UnionOf of " << parts.size() << " boxes: " << cpu << " s of CPU");
  CHECK_COST(cpu < 0.5);

  // One part is itself, and an invalid one means no union, as Union does.
  CHECK(CADShape::UnionOf({parts[0]}).GetShape().IsSame(parts[0].GetShape()));
  CHECK_FALSE(CADShape::UnionOf({parts[0], CADShape()}).IsValid());
  CHECK_FALSE(CADShape::UnionOf({}).IsValid());
}

TEST_CASE("tight boxes warmed on every core are the ones one thread finds",
          "[kernel][bbox]") {
  // CADShape::WarmTightBoxes, the camera fit's warm on opening a big
  // assembly (docs/assemblies/README.md#opening-a-big-assembly): the boxes
  // are bounded on workers and stored here, and must be the very boxes the
  // one-thread path computes -- including for two located copies of one
  // TShape, which one worker bounds.
  CADShape::ForgetSharedTightBoxes();
  auto& k = CADKernel::Instance();
  std::vector<CADShape> shapes;
  for (int i = 0; i < 12; i++) {
    shapes.push_back(k.CreateSphere(glm::dvec3(i, 2.0 * i, -i), 1.0 + i));
    shapes.push_back(k.CreateCone(glm::dvec3(-i, 0, 3), glm::dvec3(0, 1, 1),
                                  2.0 + i, 0.5, 4.0 + i));
  }
  const CADShape source =
      k.CreateCylinder(glm::dvec3(3, -2, 7), glm::dvec3(1, 0, 0), 4.0, 25.0);
  for (const double deg : {17.0, 17.0, 63.0})
    shapes.push_back(source.Transformed(
        glm::rotate(glm::dmat4(1.0), glm::radians(deg), glm::dvec3(1, 1, 0))));
  // The single-thread answers, from copies taken while every memo is cold.
  std::vector<std::pair<glm::dvec3, glm::dvec3>> expected;
  for (const CADShape& s : shapes) {
    const CADShape fresh = s.DetachedUnlocated().LocatedLike(s);
    glm::dvec3 lo, hi;
    fresh.GetBoundingBox(lo, hi, /*tight=*/true);
    expected.emplace_back(lo, hi);
  }
  CADShape::ForgetSharedTightBoxes();
  std::vector<const CADShape*> ptrs;
  for (const CADShape& s : shapes) {
    REQUIRE_FALSE(s.HasTightBox());
    ptrs.push_back(&s);
  }
  CADShape::WarmTightBoxes(ptrs);
  for (size_t i = 0; i < shapes.size(); i++) {
    INFO("shape " << i);
    REQUIRE(shapes[i].HasTightBox());
    glm::dvec3 lo, hi;
    shapes[i].GetBoundingBox(lo, hi, /*tight=*/true);
    CHECK(glm::length(lo - expected[i].first) < 1e-9);
    CHECK(glm::length(hi - expected[i].second) < 1e-9);
  }
  // Every one is remembered by identity too, as GetBoundingBox remembers
  // them: the 24 unlocated and two placements, the repeated 17 degrees one
  // entry.
  CHECK(CADShape::SharedTightBoxCount() == 26);
}

TEST_CASE("a body's curved faces bounded side by side give the one-thread "
          "box",
          "[kernel][bbox]") {
  // docs/modeling/README.md#bounding-boxes-are-memoized-on-the-shape: the
  // curved faces a cold tight box has to search (a torus here, as a bent
  // tube's elbows or a spring's coils are) are bounded on parallel::For
  // workers and their boxes joined. A union is a minimum and a maximum per
  // coordinate, so the box must be the one-thread one to the bit, for the
  // body as built and turned into a frame nothing has asked about
  // (mass_properties' own-axes box).
  TopoDS_Compound rings;
  BRep_Builder builder;
  builder.MakeCompound(rings);
  for (int i = 0; i < 9; i++)
    builder.Add(rings, BRepPrimAPI_MakeTorus(
                           gp_Ax2(gp_Pnt(3.0 * i, -2.0 * i, 1.5 * i),
                                  gp_Dir(1.0, 0.3 * i, 0.1 * i - 0.4)),
                           10.0 + 2.0 * i, 1.0 + 0.3 * i)
                           .Shape());
  const CADShape body{TopoDS_Shape(rings)};
  const CADShape turned = body.Transformed(glm::rotate(
      glm::dmat4(1.0), glm::radians(33.0), glm::dvec3(1.0, 1.0, 0.2)));
  const auto box = [](const CADShape& s, const char* threads) {
    CADShape::ForgetSharedTightBoxes(); // the faces' memo and the located one
    if (threads != nullptr)
      setenv("LOBOLE_SWEEP_THREADS", threads, 1);
    const CADShape fresh = s.DetachedUnlocated().LocatedLike(s);
    glm::dvec3 lo, hi;
    fresh.GetBoundingBox(lo, hi, /*tight=*/true);
    unsetenv("LOBOLE_SWEEP_THREADS");
    return std::pair{lo, hi};
  };
  for (const CADShape* s : {&body, &turned}) {
    const auto one = box(*s, "1");
    const auto all = box(*s, nullptr);
    const auto four = box(*s, "4");
    CHECK(all.first == one.first);
    CHECK(all.second == one.second);
    CHECK(four.first == one.first);
    CHECK(four.second == one.second);
    // ...and it is a box of the body: every torus reaches past its centre.
    CHECK(one.second.x - one.first.x > 20.0);
  }
  CADShape::ForgetSharedTightBoxes();
}

// A regeneration that hits its cache hands back the cache's copy of each
// body: a CADShape that never saw the box the live copy paid for. The box is
// remembered by the TShape, so the copy reads it
// (docs/modeling/README.md#bounding-boxes-are-memoized-on-the-shape): a
// batch of set_material and set_appearance on seven swept pipes measured
// every body's box again for every call, 4.3 s a batch.
TEST_CASE("a copy made before the box was paid for reads it",
          "[kernel][bbox]") {
  CADShape::ForgetSharedTightBoxes();
  const CADShape live = CADKernel::Instance().CreateCone(
      glm::dvec3(1, 2, 3), glm::dvec3(0, 1, 1), 6.0, 2.0, 15.0);
  const CADShape cached = live; // the regen cache's copy, taken first
  glm::dvec3 lo, hi;
  live.GetBoundingBox(lo, hi, /*tight=*/true);
  REQUIRE_FALSE(cached.HasTightBox());
  const CADShape handedBack = cached; // the next cache hit
  glm::dvec3 lo2, hi2;
  const auto t0 = std::clock();
  handedBack.GetBoundingBox(lo2, hi2, /*tight=*/true);
  CHECK(lo2 == lo);
  CHECK(hi2 == hi);
  CHECK(CADShape::SharedTightBoxCount() == 1);
  INFO("the second ask: " << double(std::clock() - t0) / CLOCKS_PER_SEC
                          << " s of CPU");
  NOT_A_COST_CHECK("the second ask's CPU is reported; what proves it was "
                   "not measured again is the shared memo's count");
  CADShape::ForgetSharedTightBoxes();
}

TEST_CASE("a face frame is remembered by the body's identity, to the bit",
          "[kernel][face_frame]") {
  // A mate connector on a face asks for its frame -- the face centroid, an
  // area integral -- on every solve.
  const CADShape cyl = CADKernel::Instance().CreateCylinder(
      glm::dvec3(3, -2, 7), glm::dvec3(1, 0.2, 0), 4.0, 25.0);
  const int faces = cyl.FaceCount();
  REQUIRE(faces == 3);
  struct Frame {
    bool plane = false, axis = false;
    glm::dvec3 p[3], a[3];
  };
  const auto read = [&](const CADShape& s) {
    std::vector<Frame> out(static_cast<size_t>(faces));
    for (int f = 0; f < faces; f++) {
      Frame& r = out[static_cast<size_t>(f)];
      r.plane = s.FacePlane(f, r.p[0], r.p[1], r.p[2]);
      r.axis = s.FaceAxis(f, r.a[0], r.a[1], r.a[2]);
    }
    return out;
  };
  const auto same = [](const std::vector<Frame>& x,
                       const std::vector<Frame>& y) {
    for (size_t f = 0; f < x.size(); f++) {
      if (x[f].plane != y[f].plane || x[f].axis != y[f].axis)
        return false;
      for (int k = 0; k < 3; k++)
        if ((x[f].plane && x[f].p[k] != y[f].p[k]) ||
            (x[f].axis && x[f].a[k] != y[f].a[k]))
          return false;
    }
    return true;
  };
  std::vector<Frame> cold(static_cast<size_t>(faces));
  for (int f = 0; f < faces; f++) {
    Frame& r = cold[static_cast<size_t>(f)];
    r.plane = cyl.FacePlaneComputed(f, r.p[0], r.p[1], r.p[2]);
    r.axis = cyl.FaceAxisComputed(f, r.a[0], r.a[1], r.a[2]);
  }
  const size_t before = CADShape::FaceFramesComputedOnThisThread();
  const std::vector<Frame> first = read(cyl);
  CHECK(CADShape::FaceFramesComputedOnThisThread() - before ==
        static_cast<size_t>(2 * faces));
  CHECK(same(cold, first));
  // Another CADShape holding the same TShape at the same place: no frame is
  // computed again, and the answer is the same bits.
  const CADShape copy = cyl;
  const size_t mid = CADShape::FaceFramesComputedOnThisThread();
  CHECK(same(read(copy), cold));
  CHECK(CADShape::FaceFramesComputedOnThisThread() == mid);
  // Placed elsewhere it is another key, and another answer.
  const CADShape moved =
      cyl.Transformed(glm::translate(glm::dmat4(1.0), glm::dvec3(0, 0, 5)));
  const std::vector<Frame> there = read(moved);
  CHECK(CADShape::FaceFramesComputedOnThisThread() - mid ==
        static_cast<size_t>(2 * faces));
  CHECK_FALSE(same(there, cold));
}

// --- what a B-spline is read as (TryCircleEdge, FacePlaneComputed) ----------
// A lofted panel's flat side is a B-spline surface and its hole's rim a
// B-spline circle, so both are read by what they ARE, not by their type. The
// other half of that: a spline that is NOT a circle or NOT flat is refused,
// or every measure and query would take an ellipse for a hole and a curved
// skin for a seat.
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <GeomAPI_PointsToBSplineSurface.hxx>
#include <GeomConvert.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_Circle.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <TColgp_Array2OfPnt.hxx>
#include <functional>
#include <gp_Circ.hxx>
#include <gp_Elips.hxx>

namespace {
TopoDS_Edge SplineEdge(const Handle(Geom_Curve) & c, double t0, double t1) {
  Handle(Geom_TrimmedCurve) tc = new Geom_TrimmedCurve(c, t0, t1);
  Handle(Geom_BSplineCurve) bs = GeomConvert::CurveToBSplineCurve(tc);
  return BRepBuilderAPI_MakeEdge(bs).Edge();
}

// A B-spline patch through a grid over 60 x 40 mm, z = bulge(x, y).
TopoDS_Face SplineFace(const std::function<double(double, double)>& bulge) {
  TColgp_Array2OfPnt grid(1, 7, 1, 5);
  for (int i = 1; i <= 7; i++)
    for (int j = 1; j <= 5; j++) {
      const double x = (i - 1) * 10.0, y = (j - 1) * 10.0;
      grid.SetValue(i, j, gp_Pnt(x, y, 5.0 + bulge(x, y)));
    }
  Handle(Geom_BSplineSurface) s = GeomAPI_PointsToBSplineSurface(grid);
  return BRepBuilderAPI_MakeFace(s, 1e-7).Face();
}
} // namespace

TEST_CASE("TryCircleEdge reads a B-spline circle and refuses a spline that "
          "is not one",
          "[cad][measure]") {
  const gp_Ax2 ax(gp_Pnt(3, -2, 7), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0));
  gp_Circ circ;
  double span = 0.0;
  // A circle as a spline, whole and as a 3/4 arc: read, with its radius and
  // what it covers.
  Handle(Geom_Circle) c = new Geom_Circle(ax, 4.0);
  REQUIRE(TryCircleEdge(SplineEdge(c, 0.0, 2.0 * M_PI), circ, &span));
  CHECK_THAT(circ.Radius(), WithinAbs(4.0, 1e-5));
  CHECK_THAT(circ.Location().Distance(gp_Pnt(3, -2, 7)), WithinAbs(0, 1e-5));
  CHECK_THAT(span, WithinAbs(2.0 * M_PI, 1e-3));
  REQUIRE(TryCircleEdge(SplineEdge(c, 0.0, 1.5 * M_PI), circ, &span));
  CHECK_THAT(span, WithinAbs(1.5 * M_PI, 1e-3));

  // An ellipse as a spline, whole and in part: three of its points always
  // lie on SOME circle, and the rest are off it.
  Handle(Geom_Ellipse) e = new Geom_Ellipse(gp_Elips(ax, 6.0, 4.0));
  CHECK_FALSE(TryCircleEdge(SplineEdge(e, 0.0, 2.0 * M_PI), circ));
  CHECK_FALSE(TryCircleEdge(SplineEdge(e, 0.3, 2.0), circ));
  // Nearly round, 0.05 mm out over a 5 mm radius: still not a circle.
  Handle(Geom_Ellipse) near = new Geom_Ellipse(gp_Elips(ax, 5.05, 5.0));
  CHECK_FALSE(TryCircleEdge(SplineEdge(near, 0.0, 2.0 * M_PI), circ));
  // A spline wave through points of no circle, and a straight spline.
  TColgp_Array1OfPnt wave(1, 5);
  for (int i = 1; i <= 5; i++)
    wave.SetValue(i, gp_Pnt(i * 10.0, (i % 2) * 4.0, 0.0));
  Handle(Geom_BSplineCurve) w = GeomAPI_PointsToBSpline(wave);
  CHECK_FALSE(TryCircleEdge(BRepBuilderAPI_MakeEdge(w).Edge(), circ));
  TColgp_Array1OfPnt line(1, 3);
  for (int i = 1; i <= 3; i++)
    line.SetValue(i, gp_Pnt(i * 10.0, 0.0, 0.0));
  Handle(Geom_BSplineCurve) l = GeomAPI_PointsToBSpline(line);
  CHECK_FALSE(TryCircleEdge(BRepBuilderAPI_MakeEdge(l).Edge(), circ));
}

TEST_CASE("FacePlaneComputed takes a flat B-spline face and refuses a curved "
          "one",
          "[cad][measure]") {
  glm::dvec3 c, n, u;
  // Flat: a plane, whatever its surface type says.
  const CADShape flat(SplineFace([](double, double) { return 0.0; }));
  REQUIRE(flat.FaceCount() == 1);
  REQUIRE(flat.FacePlaneComputed(0, c, n, u));
  CHECK_THAT(std::abs(n.z), WithinAbs(1.0, 1e-9));
  CHECK_THAT(c.z, WithinAbs(5.0, 1e-6));
  // Curved: a skin bowed 3 mm, and one bowed 0.05 mm over 60 -- a
  // lofted panel's that is not quite flat -- are not planes.
  const CADShape bowed(SplineFace(
      [](double x, double) { return 3.0 * std::sin(M_PI * x / 60.0); }));
  CHECK_FALSE(bowed.FacePlaneComputed(0, c, n, u));
  const CADShape slight(SplineFace([](double x, double y) {
    return 0.05 * std::sin(M_PI * x / 60.0) * std::sin(M_PI * y / 40.0);
  }));
  CHECK_FALSE(slight.FacePlaneComputed(0, c, n, u));
}

// A mirrored sphere's face that spans its whole period and runs along its
// seam line past the seam's end (`--metamorphic` seed 163, the half ring
// with a Ø10 sphere on its top face mirrored across YZ): written as it was,
// the reader put the edge on the seam line on the wrong side and read the
// face back as 39 mm² of its 275, the body 524 mm³ short. Such a face is
// written as two halves (docs/interchange/README.md#step-round-trip).
TEST_CASE("a face along its seam line comes back whole through STEP",
          "[kernel][step][export]") {
  CADKernel& k = CADKernel::Instance();
  CADShape body;
  REQUIRE(k.LoadBREP(std::string(TestSourceDir()) +
                         "/tests/fixtures/occ/step-mirrored-sphere-seam.brep",
                     body));
  const double volume = body.Volume();
  REQUIRE_THAT(volume, WithinAbs(5671.19, 0.01));
  CADKernel::StepExportModel model;
  model.parts.push_back({"Ring", {{body, "Ring", std::nullopt}}});
  const auto path =
      (std::filesystem::temp_directory_path() / "lobole_seam_line.step")
          .string();
  size_t split = 0;
  REQUIRE(k.SaveSTEPModel(path, model, nullptr, &split));
  // Both spheres' faces run along their seam lines (the mirrored one at
  // u = 2π, the other at 0): each is written as two halves, and said.
  CHECK(split == 2);
  std::vector<CADShape> back;
  REQUIRE(k.LoadSTEP(path, back));
  REQUIRE(back.size() == 1);
  CHECK_THAT(back[0].Volume(), WithinRel(volume, 1e-6));
  int backFaces = 0;
  for (TopExp_Explorer ex(back[0].GetShape(), TopAbs_FACE); ex.More();
       ex.Next())
    backFaces++;
  CHECK(backFaces == 8 + 2);
  CHECK(interchange::CheckImportedSolid(back[0]).empty());
  // The document's body is not touched by the split: it keeps its faces.
  int faces = 0;
  for (TopExp_Explorer ex(body.GetShape(), TopAbs_FACE); ex.More(); ex.Next())
    faces++;
  CHECK(faces == 8);
  std::filesystem::remove(path);
}
