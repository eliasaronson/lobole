// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "CostCheck.h"
#include "cad/CADKernel.h"
#include "core/Document.h"
#include "core/ElementHistory.h"
#include "core/Feature.h"
#include "core/Measure.h"
#include "core/MeshCollide.h"
#include "core/MeshMeasure.h"
#include "core/features/BooleanFeature.h"
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepGProp.hxx>
#include <BRepOffsetAPI_MakePipe.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRep_Builder.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <cmath>
#include <ctime>
#include <limits>
#include <vector>

using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {
// A box owns faces "<id>/faceN"; return them sorted so tests are stable.
std::vector<std::string> FaceNames(const Body& body) {
  std::vector<std::string> out;
  for (const auto& [idx, name] : body.elementMap.names)
    out.push_back(name);
  std::sort(out.begin(), out.end());
  return out;
}
std::vector<std::string> EdgeNames(const Body& body) {
  std::vector<std::string> out;
  for (const auto& [idx, name] : body.elementMap.edgeNames)
    out.push_back(name);
  std::sort(out.begin(), out.end());
  return out;
}
} // namespace

TEST_CASE("An element's position is not quantised to float", "[measure]") {
  // FaceInfo/EdgeInfo carried positions as glm::vec3 while the kernel
  // computes them in double, so an answer to "where is this face" was
  // quantised on the way out for no reason. 164.8 is not representable in
  // binary, which is what makes it tell the two apart: as float it reads
  // 164.800003.
  //
  // A body built on a SKETCH is still placed in float32 (SketchPlane holds
  // its origin as glm::vec3), so this test uses a primitive deliberately —
  // it pins the measurement path, which is the part that had no excuse.
  Document doc;
  doc.AddFeature(
      std::make_unique<BoxFeature>("B", glm::dvec3(0.0), 164.8, 164.8, 164.8));
  const uint64_t id = doc.GetFeature(0)->GetId();
  doc.Regenerate();
  REQUIRE(doc.GetBodies().size() == 1);
  const Body& body = doc.GetBodies()[0];

  bool sawFace = false, sawEdge = false;
  for (const auto& [idx, name] : body.elementMap.names) {
    const auto f = Measure::DescribeFaceAt(body, idx);
    if (!f || f->kind != "plane")
      continue;
    for (int axis = 0; axis < 3; axis++) {
      // Each face sits at 0 or 164.8 along its own normal.
      if (std::abs(f->normal[axis]) < 0.5)
        continue;
      const double at = f->centroid[axis];
      if (std::abs(at) < 1e-12)
        continue;
      CHECK_THAT(at, WithinAbs(164.8, 1e-12));
      sawFace = true;
    }
  }
  for (const auto& [idx, name] : body.elementMap.edgeNames) {
    const auto e = Measure::DescribeEdgeAt(body, idx);
    if (!e || e->kind != "line")
      continue;
    for (int axis = 0; axis < 3; axis++) {
      const double at = e->midpoint[axis];
      // An edge midpoint is at 0, 82.4 (mid-span) or 164.8.
      if (std::abs(at) < 1e-12 || std::abs(at - 82.4) < 1e-12)
        continue;
      CHECK_THAT(at, WithinAbs(164.8, 1e-12));
      sawEdge = true;
    }
  }
  CHECK(sawFace); // a check that examined nothing is not a check
  CHECK(sawEdge);
}

// A cavity is checked whole, not by BRepCheck's one sample point per shell,
// whose verdict followed the order of the faces: a Draft that tilted a
// shelled cavity's wall through the outer wall was kept in some processes
// and refused in others (tests/fuzz/cases/rebuild-139.jsonl). The sample
// point here (on the cavity's first edge) is inside the body, so BRepCheck
// alone passes the escaping cavity.
TEST_CASE("A cavity that reaches outside the body is invalid", "[measure]") {
  const auto withCavity = [](gp_Pnt corner, double size) {
    BRep_Builder b;
    TopoDS_Solid solid;
    b.MakeSolid(solid);
    b.Add(solid, BRepPrimAPI_MakeBox(10.0, 10.0, 10.0).Shell());
    b.Add(solid,
          BRepPrimAPI_MakeBox(corner, size, size, size).Shell().Reversed());
    return CADShape(solid);
  };
  const CADShape sealed = withCavity(gp_Pnt(2, 2, 2), 6.0);
  CHECK(Measure::InvalidReasons(sealed).empty());
  CHECK_THAT(sealed.Volume(), Catch::Matchers::WithinRel(1000.0 - 216.0, 1e-9));

  const CADShape escaping = withCavity(gp_Pnt(2, 2, 2), 9.0);
  REQUIRE(BRepCheck_Analyzer(escaping.GetShape()).IsValid()); // the gap
  CHECK(Measure::InvalidReasons(escaping).find(
            "a cavity reaches outside the body") != std::string::npos);
  // Points far from the skin are answered by its mesh
  // (docs/inspect/README.md#the-cavity-check-asks-the-mesh-first): a small
  // cavity deep inside is sealed, one wholly outside the skin escapes.
  CHECK(Measure::InvalidReasons(withCavity(gp_Pnt(4, 4, 4), 2.0)).empty());
  CHECK(Measure::InvalidReasons(withCavity(gp_Pnt(20, 20, 20), 3.0))
            .find("a cavity reaches outside the body") != std::string::npos);
}

TEST_CASE("Measure a box's face areas and edge lengths", "[measure]") {
  Document doc;
  doc.AddFeature(
      std::make_unique<BoxFeature>("B", glm::dvec3(0), 2.0, 3.0, 4.0));
  const uint64_t id = doc.GetFeature(0)->GetId();
  const Body& body = doc.GetBodies()[0];

  // Every face resolves and reports one of the three distinct areas.
  std::vector<double> areas;
  for (const std::string& name : FaceNames(body)) {
    auto e = Measure::Describe(doc.GetBodies(), ElementRef{id, name});
    REQUIRE(e.has_value());
    CHECK(e->kind == "face");
    areas.push_back(e->area);
  }
  std::sort(areas.begin(), areas.end());
  REQUIRE(areas.size() == 6);
  CHECK_THAT(areas[0], WithinRel(6.0, 1e-9));  // 2x3
  CHECK_THAT(areas[2], WithinRel(8.0, 1e-9));  // 2x4
  CHECK_THAT(areas[5], WithinRel(12.0, 1e-9)); // 3x4

  // Edge lengths are the box's side lengths {2,3,4}.
  std::vector<double> lengths;
  for (const std::string& name : EdgeNames(body)) {
    auto e = Measure::Describe(doc.GetBodies(), ElementRef{id, name});
    REQUIRE(e.has_value());
    CHECK(e->kind == "edge");
    lengths.push_back(e->length);
  }
  REQUIRE(lengths.size() == 12);
  double lo = *std::min_element(lengths.begin(), lengths.end());
  double hi = *std::max_element(lengths.begin(), lengths.end());
  CHECK_THAT(lo, WithinRel(2.0, 1e-9));
  CHECK_THAT(hi, WithinRel(4.0, 1e-9));
}

TEST_CASE("Describe reports a cylindrical face's radius", "[measure]") {
  // The gap this closes: Describe (resolve by stable NAME — what the GUI tool
  // and the `measure` RPC both use) classified circular EDGES only, so
  // clicking a bore reported 4712 mm² of surface area and no diameter, while
  // DescribeFaceAt — resolve by INDEX, used by query_geometry — had the
  // radius all along. One classifier now serves both.
  Document doc;
  doc.AddFeature(std::make_unique<CylinderFeature>(
      "C", glm::dvec3(0), glm::dvec3(0, 0, 1), /*radius=*/2.0, /*height=*/5.0));
  const uint64_t id = doc.GetFeature(0)->GetId();
  const Body& body = doc.GetBodies()[0];

  bool sawWall = false, sawCap = false;
  for (const std::string& name : FaceNames(body)) {
    const auto e = Measure::Describe(doc.GetBodies(), ElementRef{id, name});
    REQUIRE(e.has_value());
    CHECK(e->kind == "face");
    if (e->shape == "cylinder") {
      sawWall = true;
      REQUIRE(e->hasRadius);
      CHECK_THAT(e->radius, WithinRel(2.0, 1e-9));
      REQUIRE(e->hasAxis);
      // The axis is the cylinder's, up to an arbitrary sign.
      CHECK_THAT(std::abs(glm::dot(e->axis, glm::dvec3(0, 0, 1))),
                 WithinRel(1.0, 1e-4));
    } else if (e->shape == "plane") {
      sawCap = true;
      CHECK_FALSE(e->hasRadius); // a flat cap is not round in the CAD sense
    }
  }
  CHECK(sawWall);
  CHECK(sawCap);

  // Edges keep what they always reported, now through the shared classifier.
  bool sawCircle = false;
  for (const std::string& name : EdgeNames(body)) {
    const auto e = Measure::Describe(doc.GetBodies(), ElementRef{id, name});
    REQUIRE(e.has_value());
    if (e->shape == "circle") {
      sawCircle = true;
      REQUIRE(e->hasRadius);
      CHECK_THAT(e->radius, WithinRel(2.0, 1e-9));
    }
  }
  CHECK(sawCircle);
}

namespace {
// The named face whose outward normal points along `axis`, for the angle
// tests below — a box's faces are only identifiable by where they point.
std::string FaceFacing(const Document& doc, const glm::dvec3& axis) {
  const Body& body = doc.GetBodies()[0];
  for (const auto& [idx, name] : body.elementMap.names)
    if (const auto f = Measure::DescribeFaceAt(body, idx))
      if (glm::dot(f->normal, glm::dvec3(axis)) > 0.99)
        return name;
  return {};
}
// The named straight edge running along `axis` (either sign).
std::string EdgeAlong(const Document& doc, uint64_t id,
                      const glm::dvec3& axis) {
  const Body& body = doc.GetBodies()[0];
  for (const auto& [idx, name] : body.elementMap.edgeNames) {
    const auto e = Measure::DescribeEdgeAt(body, idx);
    if (!e || e->kind != "line")
      continue;
    // Direction from the ref itself, so this helper cannot disagree with
    // what DirectionOf will see.
    const auto d = Measure::DirectionOf(doc.GetBodies(), ElementRef{id, name});
    if (d &&
        std::abs(glm::dot(glm::normalize(d->dir), glm::dvec3(axis))) > 0.99)
      return name;
  }
  return {};
}
} // namespace

TEST_CASE("Angle between a box's faces and edges", "[measure]") {
  // The measurement the tool could not take. The screenshot that started
  // this: two edges meeting at a corner report distance 0.000 mm, which is
  // true and useless — the question was the 90 degrees between them.
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("B", glm::dvec3(0), 2, 3, 4));
  const uint64_t id = doc.GetFeature(0)->GetId();
  const auto ref = [&](const std::string& n) { return ElementRef{id, n}; };

  const std::string px = FaceFacing(doc, {1, 0, 0});
  const std::string nx = FaceFacing(doc, {-1, 0, 0});
  const std::string py = FaceFacing(doc, {0, 1, 0});
  REQUIRE_FALSE(px.empty());
  REQUIRE_FALSE(nx.empty());
  REQUIRE_FALSE(py.empty());

  // Two ADJACENT faces: 90 degrees, and flagged perpendicular.
  {
    const auto a = Measure::Angle(doc.GetBodies(), ref(px), ref(py));
    REQUIRE(a.has_value());
    CHECK_THAT(a->degrees, WithinAbs(90.0, 1e-6));
    CHECK(a->perpendicular);
    CHECK_FALSE(a->parallel);
    CHECK(a->basis == "between the face normals");
  }
  // Two OPPOSITE faces: 180 degrees, because a planar face's outward normal
  // is oriented and this is what a draftsman means by the angle between two
  // faces. Parallel is still true — the planes are parallel; it is the
  // ANGLE that is degenerate, which is what that flag is for.
  {
    const auto a = Measure::Angle(doc.GetBodies(), ref(px), ref(nx));
    REQUIRE(a.has_value());
    CHECK_THAT(a->degrees, WithinAbs(180.0, 1e-6));
    CHECK_THAT(a->acute, WithinAbs(0.0, 1e-6));
    CHECK(a->parallel);
  }
  // A face against itself: 0 degrees, parallel.
  {
    const auto a = Measure::Angle(doc.GetBodies(), ref(px), ref(px));
    REQUIRE(a.has_value());
    CHECK_THAT(a->degrees, WithinAbs(0.0, 1e-6));
    CHECK(a->parallel);
  }
  // Two perpendicular EDGES: 90 degrees. A line's direction sign is
  // whichever way OCC parameterised it, so the result is unsigned and the
  // basis says so — otherwise the same pair could read 90 or 270 depending
  // on which corner of the box the edge was built from.
  {
    const std::string ex = EdgeAlong(doc, id, {1, 0, 0});
    const std::string ez = EdgeAlong(doc, id, {0, 0, 1});
    REQUIRE_FALSE(ex.empty());
    REQUIRE_FALSE(ez.empty());
    const auto a = Measure::Angle(doc.GetBodies(), ref(ex), ref(ez));
    REQUIRE(a.has_value());
    CHECK_THAT(a->degrees, WithinAbs(90.0, 1e-6));
    CHECK(a->perpendicular);
    CHECK(a->basis.find("unsigned") != std::string::npos);

    // Two PARALLEL edges never report 180: unsigned folds to [0, 90].
    const auto par = Measure::Angle(doc.GetBodies(), ref(ex), ref(ex));
    REQUIRE(par.has_value());
    CHECK_THAT(par->degrees, WithinAbs(0.0, 1e-6));
    CHECK(par->parallel);
  }
}

TEST_CASE("DirectionOf refuses elements that define no direction",
          "[measure]") {
  // A sphere has no axis. Handing back a plausible one is exactly how a
  // measurement comes back confidently wrong, so this is a refusal.
  Document doc;
  doc.AddFeature(std::make_unique<SphereFeature>("S", glm::dvec3(0), 3.0));
  const uint64_t id = doc.GetFeature(0)->GetId();
  const Body& body = doc.GetBodies()[0];
  int refused = 0, total = 0;
  for (const auto& [idx, name] : body.elementMap.names) {
    (void)idx;
    total++;
    if (!Measure::DirectionOf(doc.GetBodies(), ElementRef{id, name}))
      refused++;
  }
  CHECK(total > 0);
  CHECK(refused == total);
  // ...and an angle against one is nullopt, not zero.
  const std::string first = body.elementMap.names.begin()->second;
  CHECK_FALSE(Measure::Angle(doc.GetBodies(), ElementRef{id, first},
                             ElementRef{id, first})
                  .has_value());
  // A ref that no longer resolves is refused too.
  CHECK_FALSE(Measure::DirectionOf(doc.GetBodies(), ElementRef{id, "gone"})
                  .has_value());
}

TEST_CASE("Angle across placed occurrences", "[measure]") {
  // The assembly overload: a face's direction is rotated by the occurrence
  // transform before the angle, and translation cannot change one.
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("B", glm::dvec3(0), 2, 2, 2));
  const uint64_t id = doc.GetFeature(0)->GetId();
  const std::string px = FaceFacing(doc, {1, 0, 0});
  REQUIRE_FALSE(px.empty());
  const ElementRef r{id, px};

  const glm::dmat4 far = glm::translate(glm::dmat4(1.0), glm::dvec3(500, 0, 0));
  const auto moved = Measure::Angle(doc.GetBodies(), r, glm::dmat4(1.0),
                                    doc.GetBodies(), r, far);
  REQUIRE(moved.has_value());
  CHECK_THAT(moved->degrees, WithinAbs(0.0, 1e-6)); // still facing the same way

  const glm::dmat4 spun =
      glm::rotate(glm::dmat4(1.0), glm::radians(30.0), glm::dvec3(0, 1, 0));
  const auto turned = Measure::Angle(doc.GetBodies(), r, glm::dmat4(1.0),
                                     doc.GetBodies(), r, spun);
  REQUIRE(turned.has_value());
  CHECK_THAT(turned->degrees, WithinAbs(30.0, 1e-4));
}

TEST_CASE("Measure distance between two boxes' faces", "[measure]") {
  Document doc;
  doc.AddFeature(
      std::make_unique<BoxFeature>("A", glm::dvec3(0), 1.0, 1.0, 1.0));
  doc.AddFeature(
      std::make_unique<BoxFeature>("B", glm::dvec3(5, 0, 0), 1.0, 1.0, 1.0));
  const uint64_t idA = doc.GetFeature(0)->GetId();
  const uint64_t idB = doc.GetFeature(1)->GetId();

  // A spans x[0,1], B spans x[5,6] -> nearest faces are 4 apart. Any
  // face-face pair is at least that far; find the minimum over all pairs.
  double best = 1e30;
  for (const std::string& na : FaceNames(doc.GetBodies()[0]))
    for (const std::string& nb : FaceNames(doc.GetBodies()[1])) {
      auto d = Measure::Distance(doc.GetBodies(), ElementRef{idA, na},
                                 ElementRef{idB, nb});
      REQUIRE(d.has_value());
      best = std::min(best, *d);
    }
  CHECK_THAT(best, WithinAbs(4.0, 1e-6));
}

TEST_CASE("Transformed distance measures occurrences in world space",
          "[measure][assembly]") {
  // One part, a unit box at the origin — measured as two "occurrences", the
  // second translated (10,0,0): the facing named faces are 9 apart in world.
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("B", glm::dvec3(0), 1, 1, 1));
  const uint64_t id = doc.GetFeature(0)->GetId();
  const auto& bodies = doc.GetBodies();

  const glm::dmat4 xfA(1.0);
  const glm::dmat4 xfB = glm::translate(glm::dmat4(1.0), glm::dvec3(10, 0, 0));
  double best = 1e30;
  glm::dvec3 bestA{0}, bestB{0};
  for (const std::string& na : FaceNames(bodies[0]))
    for (const std::string& nb : FaceNames(bodies[0])) {
      auto d = Measure::DistanceDetailed(bodies, ElementRef{id, na}, xfA,
                                         bodies, ElementRef{id, nb}, xfB);
      REQUIRE(d.has_value());
      if (d->distance < best) {
        best = d->distance;
        bestA = d->pointA;
        bestB = d->pointB;
      }
    }
  CHECK_THAT(best, WithinAbs(9.0, 1e-6));
  // Closest points land on the facing sides, in WORLD coordinates.
  CHECK_THAT(bestA.x, WithinAbs(1.0, 1e-6));
  CHECK_THAT(bestB.x, WithinAbs(10.0, 1e-6));

  // A rotated occurrence: spin the second box 90° about Z, then place at
  // x=10. Local (x,y) -> world (10-y, x), so it occupies x[9,10] and the
  // nearest gap to box A (x[0,1]) is 8 — catches transform-order mistakes.
  const glm::dmat4 xfR =
      glm::translate(glm::dmat4(1.0), glm::dvec3(10, 0, 0)) *
      glm::rotate(glm::dmat4(1.0), glm::radians(90.0), glm::dvec3(0, 0, 1));
  best = 1e30;
  for (const std::string& na : FaceNames(bodies[0]))
    for (const std::string& nb : FaceNames(bodies[0])) {
      auto d = Measure::DistanceDetailed(bodies, ElementRef{id, na}, xfA,
                                         bodies, ElementRef{id, nb}, xfR);
      REQUIRE(d.has_value());
      best = std::min(best, d->distance);
    }
  CHECK_THAT(best, WithinAbs(8.0, 1e-6));
}

TEST_CASE("Distance kinds: minimum, maximum, centres", "[measure]") {
  // Minimum is one of three questions. Maximum is the clearance question —
  // "will it still fit at the WORST point" — which a minimum-only tool
  // answers plausibly and wrongly; centres is hole spacing, and the only one
  // of the three that is stable as the shapes around it change.
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("A", glm::dvec3(0), 2, 2, 2));
  doc.AddFeature(
      std::make_unique<BoxFeature>("B", glm::dvec3(10, 0, 0), 2, 2, 2));
  const uint64_t idA = doc.GetFeature(0)->GetId();
  const uint64_t idB = doc.GetFeature(1)->GetId();

  // The two facing faces: A's +X at x=2, B's -X at x=10.
  std::string aPlusX, bMinusX;
  for (const auto& [idx, name] : doc.GetBodies()[0].elementMap.names)
    if (const auto f = Measure::DescribeFaceAt(doc.GetBodies()[0], idx))
      if (f->normal.x > 0.99)
        aPlusX = name;
  for (const auto& [idx, name] : doc.GetBodies()[1].elementMap.names)
    if (const auto f = Measure::DescribeFaceAt(doc.GetBodies()[1], idx))
      if (f->normal.x < -0.99)
        bMinusX = name;
  REQUIRE_FALSE(aPlusX.empty());
  REQUIRE_FALSE(bMinusX.empty());
  const ElementRef ra{idA, aPlusX}, rb{idB, bMinusX};
  const glm::dmat4 I(1.0);

  const auto mn =
      Measure::DistanceOfKind(doc.GetBodies(), ra, I, doc.GetBodies(), rb, I,
                              Measure::DistanceKind::Minimum);
  REQUIRE(mn.has_value());
  CHECK_THAT(mn->distance, WithinAbs(8.0, 1e-6)); // 10 - 2, face to face

  // Centres: both face centroids are at y=z=1, so the gap is the same 8 —
  // but now anchored at the centres rather than wherever the extrema landed.
  const auto ce =
      Measure::DistanceOfKind(doc.GetBodies(), ra, I, doc.GetBodies(), rb, I,
                              Measure::DistanceKind::Centres);
  REQUIRE(ce.has_value());
  CHECK_THAT(ce->distance, WithinAbs(8.0, 1e-6));
  CHECK_THAT(ce->pointA.x, WithinAbs(2.0, 1e-4));
  CHECK_THAT(ce->pointA.y, WithinAbs(1.0, 1e-4));
  CHECK_THAT(ce->pointB.x, WithinAbs(10.0, 1e-4));

  // Maximum: corner to opposite corner of the two 2x2 faces — 8 across plus
  // 2 and 2 along the face diagonals => sqrt(64 + 4 + 4).
  const auto mx =
      Measure::DistanceOfKind(doc.GetBodies(), ra, I, doc.GetBodies(), rb, I,
                              Measure::DistanceKind::Maximum);
  REQUIRE(mx.has_value());
  CHECK_THAT(mx->distance, WithinAbs(std::sqrt(72.0), 1e-6));
  CHECK(mx->distance > mn->distance);
}

TEST_CASE("CornerOf resolves a corner from its two named edges", "[measure]") {
  // The point that has no name of its own. Two named edges have one, and so
  // therefore does the vertex they share — which is what makes a corner
  // measurement survive a regen like every other measurement here.
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("B", glm::dvec3(0), 2, 3, 4));
  const uint64_t id = doc.GetFeature(0)->GetId();
  const Body& body = doc.GetBodies()[0];

  // Any face's corners, through the kernel, then back through Measure.
  std::vector<CADShape::FaceCorner> corners;
  body.shape.FaceCorners(0, corners);
  REQUIRE(corners.size() == 4);
  int checked = 0;
  for (const CADShape::FaceCorner& c : corners) {
    const std::string* a = body.elementMap.EdgeNameOf(c.edgeA);
    const std::string* b = body.elementMap.EdgeNameOf(c.edgeB);
    REQUIRE((a && b));
    const auto p = Measure::CornerOf(doc.GetBodies(), ElementRef{id, *a},
                                     ElementRef{id, *b});
    REQUIRE(p.has_value());
    CHECK_THAT(p->x, WithinAbs(c.point.x, 1e-6));
    CHECK_THAT(p->y, WithinAbs(c.point.y, 1e-6));
    CHECK_THAT(p->z, WithinAbs(c.point.z, 1e-6));
    checked++;
  }
  CHECK(checked == 4);

  // Two edges that never meet name no corner — refused, not approximated.
  const auto names = EdgeNames(body);
  bool sawRefusal = false;
  for (const std::string& n1 : names)
    for (const std::string& n2 : names)
      if (n1 != n2 && !Measure::CornerOf(doc.GetBodies(), ElementRef{id, n1},
                                         ElementRef{id, n2}))
        sawRefusal = true;
  CHECK(sawRefusal); // a box has plenty of non-adjacent edge pairs
  // A dangling name is refused too.
  CHECK_FALSE(Measure::CornerOf(doc.GetBodies(), ElementRef{id, names[0]},
                                ElementRef{id, "gone"})
                  .has_value());
}

TEST_CASE("Corner to corner is the diagonal", "[measure]") {
  // The measurement point picking was wanted FOR: this corner to that one.
  // Max distance between two faces gives the furthest pair, not the pair you
  // pointed at; a corner names exactly one point.
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("B", glm::dvec3(0), 3, 4, 12));
  const uint64_t id = doc.GetFeature(0)->GetId();
  const Body& body = doc.GetBodies()[0];

  // Gather every distinct corner of the solid, through the face corners.
  std::vector<glm::dvec3> pts;
  for (int f = 0; f < 6; f++) {
    std::vector<CADShape::FaceCorner> corners;
    body.shape.FaceCorners(f, corners);
    for (const CADShape::FaceCorner& c : corners) {
      const std::string* a = body.elementMap.EdgeNameOf(c.edgeA);
      const std::string* b = body.elementMap.EdgeNameOf(c.edgeB);
      if (!a || !b)
        continue;
      const auto p = Measure::CornerOf(doc.GetBodies(), ElementRef{id, *a},
                                       ElementRef{id, *b});
      REQUIRE(p.has_value());
      bool seen = false;
      for (const glm::dvec3& q : pts)
        if (glm::distance(q, *p) < 1e-6)
          seen = true;
      if (!seen)
        pts.push_back(*p);
    }
  }
  CHECK(pts.size() == 8); // a box has eight, each found from three faces

  // The furthest pair is the body diagonal, exactly.
  double far = 0.0;
  for (const glm::dvec3& a : pts)
    for (const glm::dvec3& b : pts)
      far = std::max(far, static_cast<double>(glm::distance(a, b)));
  CHECK_THAT(far, WithinAbs(std::sqrt(9.0 + 16.0 + 144.0), 1e-4));
}

TEST_CASE("Centre to centre uses the CENTRE of a round element", "[measure]") {
  // Hole spacing, and the reason it needs its own function. AnchorOf gives a
  // representative point ON the element, which for a circle is on the RIM.
  // Two holes of the same radius then cancel their offsets and answer
  // correctly by luck; two holes of DIFFERENT radii report a plausible wrong
  // number — measured on a 200x100 plate, 102.6 mm where the spacing is
  // 104.4.
  Document doc;
  doc.AddFeature(std::make_unique<CylinderFeature>(
      "A", glm::dvec3(0, 0, 0), glm::dvec3(0, 0, 1), /*radius=*/5.0,
      /*height=*/10.0));
  doc.AddFeature(std::make_unique<CylinderFeature>(
      "B", glm::dvec3(100, 30, 0), glm::dvec3(0, 0, 1), /*radius=*/12.0,
      /*height=*/10.0));
  const uint64_t idA = doc.GetFeature(0)->GetId();
  const uint64_t idB = doc.GetFeature(1)->GetId();

  // The circular rim edge of each.
  const auto rimOf = [&](size_t bodyIndex, uint64_t id) {
    const Body& body = doc.GetBodies()[bodyIndex];
    for (const auto& [idx, name] : body.elementMap.edgeNames) {
      const auto e = Measure::DescribeEdgeAt(body, idx);
      if (e && e->kind == "circle")
        return ElementRef{id, name};
    }
    return ElementRef{id, ""};
  };
  const ElementRef ra = rimOf(0, idA), rb = rimOf(1, idB);
  REQUIRE_FALSE(ra.name.empty());
  REQUIRE_FALSE(rb.name.empty());

  // The rim points are NOT the centres — that is the whole trap.
  const auto anchorA = Measure::AnchorOf(doc.GetBodies(), ra);
  const auto centreA = Measure::CentreOf(doc.GetBodies(), ra);
  REQUIRE(anchorA.has_value());
  REQUIRE(centreA.has_value());
  CHECK(glm::distance(*anchorA, *centreA) > 4.9); // a radius apart
  CHECK_THAT(centreA->x, WithinAbs(0.0, 1e-4));
  CHECK_THAT(centreA->y, WithinAbs(0.0, 1e-4));

  const glm::dmat4 I(1.0);
  const auto d =
      Measure::DistanceOfKind(doc.GetBodies(), ra, I, doc.GetBodies(), rb, I,
                              Measure::DistanceKind::Centres);
  REQUIRE(d.has_value());
  CHECK_THAT(d->distance, WithinAbs(std::hypot(100.0, 30.0), 1e-4));

  // A cylindrical FACE centres on its axis, level with the face — where a
  // drawing would put the centre mark.
  std::string wallA;
  for (const auto& [idx, name] : doc.GetBodies()[0].elementMap.names)
    if (const auto f = Measure::DescribeFaceAt(doc.GetBodies()[0], idx))
      if (f->kind == "cylinder")
        wallA = name;
  REQUIRE_FALSE(wallA.empty());
  const auto wc = Measure::CentreOf(doc.GetBodies(), ElementRef{idA, wallA});
  REQUIRE(wc.has_value());
  CHECK_THAT(wc->x, WithinAbs(0.0, 1e-4));
  CHECK_THAT(wc->y, WithinAbs(0.0, 1e-4));
}

TEST_CASE("Distance kinds refuse an unknown name", "[measure]") {
  // Never defaulted to minimum: a substituted minimum is plausible and wrong
  // exactly where the caller asked for something else.
  Measure::DistanceKind k = Measure::DistanceKind::Maximum;
  CHECK(Measure::DistanceKindFromString("minimum", k));
  CHECK(k == Measure::DistanceKind::Minimum);
  CHECK(Measure::DistanceKindFromString("centers", k)); // both spellings
  CHECK(k == Measure::DistanceKind::Centres);
  CHECK(Measure::DistanceKindFromString("centres", k));
  CHECK(k == Measure::DistanceKind::Centres);
  const Measure::DistanceKind before = k;
  CHECK_FALSE(Measure::DistanceKindFromString("nearest", k));
  CHECK(k == before); // a refusal leaves the output alone
  CHECK(Measure::DistanceKindNames().size() == 3);
}

TEST_CASE("Whole bodies are measurable, and a clash reports as one",
          "[measure]") {
  // "How far apart are these two parts" is the most natural question in an
  // assembly. ContactBetween has answered it since I4 for the interference
  // report; the measure tool's armed kinds were Face|Edge and nothing else,
  // so the pick was simply refused.
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("A", glm::dvec3(0), 2, 2, 2));
  doc.AddFeature(
      std::make_unique<BoxFeature>("B", glm::dvec3(10, 0, 0), 2, 2, 2));
  const uint64_t idA = doc.GetFeature(0)->GetId();
  const uint64_t idB = doc.GetFeature(1)->GetId();
  const glm::dmat4 I(1.0);

  Measure::Target a{&doc.GetBodies(), I, ElementRef{idA, ""}};
  Measure::Target b{&doc.GetBodies(), I, ElementRef{idB, ""}};
  CHECK(a.Whole());

  const auto gap =
      Measure::DistanceBetween(a, b, Measure::DistanceKind::Minimum);
  REQUIRE(gap.has_value());
  CHECK_THAT(gap->distance, WithinAbs(8.0, 1e-6)); // 10 - 2

  // Centres of two 2-cubes 10 apart: 10 between the centres of mass.
  const auto ctr =
      Measure::DistanceBetween(a, b, Measure::DistanceKind::Centres);
  REQUIRE(ctr.has_value());
  CHECK_THAT(ctr->distance, WithinAbs(10.0, 1e-6));

  // A whole body reports what a part actually has.
  const auto d = Measure::DescribeTarget(a);
  REQUIRE(d.has_value());
  CHECK_THAT(d->volume, WithinAbs(8.0, 1e-6));
  CHECK_THAT(d->surfaceArea, WithinAbs(24.0, 1e-6));
  CHECK_THAT(d->size.x, WithinAbs(2.0, 1e-4));
  CHECK(d->solids == 1);

  // Clear, not overlapping.
  const auto clear = Measure::OverlapBetween(a, b);
  REQUIRE(clear.has_value());
  CHECK_THAT(clear->volume, WithinAbs(0.0, 1e-9));

  // A MIXED pair — this face to that whole part — is one question, not a
  // case anyone has to remember to write.
  std::string aPlusX;
  for (const auto& [idx, name] : doc.GetBodies()[0].elementMap.names)
    if (const auto f = Measure::DescribeFaceAt(doc.GetBodies()[0], idx))
      if (f->normal.x > 0.99)
        aPlusX = name;
  REQUIRE_FALSE(aPlusX.empty());
  Measure::Target face{&doc.GetBodies(), I, ElementRef{idA, aPlusX}};
  const auto mixed =
      Measure::DistanceBetween(face, b, Measure::DistanceKind::Minimum);
  REQUIRE(mixed.has_value());
  CHECK_THAT(mixed->distance, WithinAbs(8.0, 1e-6));
  // ...but a face has no volume to overlap with, so that is refused.
  CHECK_FALSE(Measure::OverlapBetween(face, b).has_value());
}

// A whole occurrence's distance walks its bodies closest box first and stops
// where a box is past the best distance found; the answer must still be the
// nested walk's: the smallest distance, a tie to the earlier body pair.
// Mesh mode asks each body pair for its distance alone, pruned at the best
// so far; the answer (distance, tolerance, deflection) must be the one the
// full walk over every body pair's nearest triangles gives, a tie to the
// earlier pair.
TEST_CASE("A many-body mesh distance answers as the full walk",
          "[measure][collide]") {
  Document near;
  near.AddFeature(std::make_unique<BoxFeature>("A", glm::dvec3(0), 2, 2, 2));
  Document many;
  many.AddFeature(
      std::make_unique<BoxFeature>("far", glm::dvec3(200, 0, 0), 40, 4, 4));
  many.AddFeature(
      std::make_unique<BoxFeature>("left", glm::dvec3(-5, 0, 0), 2, 2, 2));
  many.AddFeature(
      std::make_unique<BoxFeature>("right", glm::dvec3(5, 0, 0), 9, 9, 9));
  many.AddFeature(
      std::make_unique<BoxFeature>("below", glm::dvec3(0, 0, -7), 2, 2, 2));
  const glm::dmat4 I(1.0);
  const Measure::Target a{&near.GetBodies(), I,
                          ElementRef{near.GetFeature(0)->GetId(), ""}};
  const Measure::Target whole{&many.GetBodies(), I, ElementRef{0, ""}};
  const collide::Gap got = Measure::MeshGap(a, whole);
  REQUIRE(got.known);

  collide::Gap want;
  for (const Body& x : near.GetBodies())
    for (const Body& y : many.GetBodies()) {
      const collide::Gap g = collide::Nearest(x.shape, I, y.shape, I, 2.0);
      if (g.known && (!want.known || g.distance < want.distance)) {
        want = g;
        want.known = true;
      }
    }
  CHECK(got.distance == want.distance);
  CHECK(got.tolerance == want.tolerance);
  CHECK(got.deflection == want.deflection);
  CHECK_THAT(got.distance, WithinAbs(3.0, 0.05));
}

TEST_CASE("A many-body distance answers as the walk over every body pair",
          "[measure]") {
  Document near;
  near.AddFeature(std::make_unique<BoxFeature>("A", glm::dvec3(0), 2, 2, 2));
  Document many;
  // Far ones first in body order, then two at the same 3 mm either side of
  // A: a tie, which goes to the earlier one.
  many.AddFeature(
      std::make_unique<BoxFeature>("far 1", glm::dvec3(200, 0, 0), 4, 4, 4));
  many.AddFeature(
      std::make_unique<BoxFeature>("far 2", glm::dvec3(0, 150, 0), 4, 4, 4));
  many.AddFeature(
      std::make_unique<BoxFeature>("left", glm::dvec3(-5, 0, 0), 2, 2, 2));
  many.AddFeature(
      std::make_unique<BoxFeature>("right", glm::dvec3(5, 0, 0), 2, 2, 2));
  many.AddFeature(
      std::make_unique<BoxFeature>("far 3", glm::dvec3(0, 0, -90), 4, 4, 4));
  REQUIRE(many.GetBodies().size() == 5);
  const glm::dmat4 I(1.0);
  const Measure::Target a{&near.GetBodies(), I,
                          ElementRef{near.GetFeature(0)->GetId(), ""}};
  const Measure::Target whole{&many.GetBodies(), I, ElementRef{0, ""}};
  const auto got =
      Measure::DistanceBetween(a, whole, Measure::DistanceKind::Minimum);
  REQUIRE(got.has_value());

  // The walk it replaced: every body, in order, the first strict minimum.
  std::optional<Measure::DistanceResult> want;
  for (const Body& b : many.GetBodies()) {
    const Measure::Target one{&many.GetBodies(), I,
                              ElementRef{b.createdBy, ""}};
    const auto d =
        Measure::DistanceBetween(a, one, Measure::DistanceKind::Minimum);
    REQUIRE(d.has_value());
    if (!want || d->distance < want->distance)
      want = d;
  }
  CHECK(got->distance == want->distance);
  CHECK(got->pointA == want->pointA);
  CHECK(got->pointB == want->pointB);
  CHECK_THAT(got->distance, WithinAbs(3.0, 1e-9));
  CHECK(got->pointB.x < 0.0); // "left", the earlier of the two at 3 mm
}

TEST_CASE("Two overlapping bodies report the overlap, not distance 0",
          "[measure]") {
  // The extrema solver says "0" about any two interpenetrating solids, which
  // is true and the least useful available fact. A clash should report as a
  // clash.
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("A", glm::dvec3(0), 4, 4, 4));
  doc.AddFeature(
      std::make_unique<BoxFeature>("B", glm::dvec3(2, 0, 0), 4, 4, 4));
  const glm::dmat4 I(1.0);
  Measure::Target a{&doc.GetBodies(), I,
                    ElementRef{doc.GetFeature(0)->GetId(), ""}};
  Measure::Target b{&doc.GetBodies(), I,
                    ElementRef{doc.GetFeature(1)->GetId(), ""}};

  const auto gap =
      Measure::DistanceBetween(a, b, Measure::DistanceKind::Minimum);
  REQUIRE(gap.has_value());
  CHECK_THAT(gap->distance, WithinAbs(0.0, 1e-6)); // true, and useless alone

  const auto over = Measure::OverlapBetween(a, b);
  REQUIRE(over.has_value());
  CHECK_THAT(over->volume, WithinAbs(2.0 * 4.0 * 4.0, 1e-3)); // the 2mm slab
}

namespace {
// An n-gon prism about (cx, cy), circumradius r, height h: n flat side
// faces, so a pair of them has hundreds of face pairs at nearly one distance.
TopoDS_Shape Prism(int n, double r, double h, double cx = 0.0,
                   double cy = 0.0) {
  BRepBuilderAPI_MakePolygon poly;
  for (int i = 0; i < n; ++i) {
    const double t = 2.0 * M_PI * i / n;
    poly.Add(gp_Pnt(cx + r * std::cos(t), cy + r * std::sin(t), 0.0));
  }
  poly.Close();
  const TopoDS_Face face = BRepBuilderAPI_MakeFace(poly.Wire());
  return BRepPrimAPI_MakePrism(face, gp_Vec(0, 0, h)).Shape();
}
Body BodyOf(const TopoDS_Shape& s, uint64_t id) {
  Body b;
  b.name = "body " + std::to_string(id);
  b.shape = CADShape(s);
  b.createdBy = id;
  return b;
}
double WholeShapeDistance(const TopoDS_Shape& a, const TopoDS_Shape& b) {
  BRepExtrema_DistShapeShape d(a, b);
  REQUIRE(d.IsDone());
  return d.Value();
}
} // namespace

TEST_CASE("Exact distance over many equally close faces matches the whole "
          "shapes'",
          "[measure]") {
  // The mesh-guided refinement (ExactDistance) used to hand anything with
  // more than 64 candidate face pairs to BRepExtrema whole; it now asks
  // them all, in parallel, re-meshing finer when the list is long. Whatever
  // it does, the answer must be BRepExtrema's own.
  //
  // A 96-gon shaft in a 96-gon bore: every flat faces its twin across the
  // same gap, the concentric case no tessellation narrows. Off centre, the
  // minimum is one pair among hundreds of near-equals.
  const TopoDS_Shape bore =
      BRepAlgoAPI_Cut(
          BRepPrimAPI_MakeBox(gp_Pnt(-30, -30, 0), 60, 60, 20).Shape(),
          Prism(96, 20.0, 20.0))
          .Shape();
  for (const double off : {0.0, 0.37}) {
    const TopoDS_Shape shaft = Prism(96, 19.5, 20.0, off, 0.0);
    std::vector<Body> a{BodyOf(bore, 1)}, b{BodyOf(shaft, 2)};
    const glm::dmat4 I(1.0);
    Measure::Target ta{&a, I, ElementRef{1, ""}};
    Measure::Target tb{&b, I, ElementRef{2, ""}};
    const auto d =
        Measure::DistanceBetween(ta, tb, Measure::DistanceKind::Minimum);
    REQUIRE(d.has_value());
    CHECK_THAT(d->distance, WithinAbs(WholeShapeDistance(bore, shaft), 1e-9));
    // The points it reports are that far apart: the dimension is drawn
    // where the answer is.
    CHECK_THAT(glm::distance(d->pointA, d->pointB),
               WithinAbs(d->distance, 1e-9));
    // And twice is the same answer to the bit: which worker found it
    // first does not choose it.
    const auto again =
        Measure::DistanceBetween(ta, tb, Measure::DistanceKind::Minimum);
    REQUIRE(again.has_value());
    CHECK(again->distance == d->distance);
    CHECK(again->pointA == d->pointA);

    // Apart, and neither inside the other: no boolean needed to say so.
    const auto clear = Measure::ClearanceBetween(a, I, b, I);
    REQUIRE(clear.has_value());
    CHECK(clear->distance == d->distance);
    CHECK(clear->volume == 0.0);
  }
}

TEST_CASE("A touching pair whose meshes cross reads the same every time",
          "[measure]") {
  // A shaft seated in its bore, faces on faces: the meshes cross and many
  // face pairs are 0 to the kernel's confusion, each its own rounding of
  // it. The refinement stopped as soon as any worker found one, so which
  // were refined -- and the distance and points, 0 or 1e-14 -- were
  // whichever got there first: a contact requirement read differently from
  // one check to the next. It now stops between fixed blocks of the list.
  const TopoDS_Shape bore =
      BRepAlgoAPI_Cut(
          BRepPrimAPI_MakeBox(gp_Pnt(-30, -30, 0), 60, 60, 20).Shape(),
          Prism(96, 20.0, 20.0))
          .Shape();
  const TopoDS_Shape shaft = Prism(96, 20.0, 20.0, 0.0, 0.0);
  std::vector<Body> a{BodyOf(bore, 1)}, b{BodyOf(shaft, 2)};
  const glm::dmat4 I(1.0);
  Measure::Target ta{&a, I, ElementRef{1, ""}};
  Measure::Target tb{&b, I, ElementRef{2, ""}};
  const auto first =
      Measure::DistanceBetween(ta, tb, Measure::DistanceKind::Minimum);
  REQUIRE(first.has_value());
  CHECK(first->distance <= 1e-6);
  for (int run = 0; run < 6; ++run) {
    const auto again =
        Measure::DistanceBetween(ta, tb, Measure::DistanceKind::Minimum);
    REQUIRE(again.has_value());
    CHECK(again->distance == first->distance);
    CHECK(again->pointA == first->pointA);
    CHECK(again->pointB == first->pointB);
  }
  // One thread asks the same pairs.
  setenv("LOBOLE_SWEEP_THREADS", "1", 1);
  const auto serial =
      Measure::DistanceBetween(ta, tb, Measure::DistanceKind::Minimum);
  unsetenv("LOBOLE_SWEEP_THREADS");
  REQUIRE(serial.has_value());
  CHECK(serial->distance == first->distance);
  CHECK(serial->pointA == first->pointA);
}

TEST_CASE("Refining many face pairs on every core costs about what one core "
          "does",
          "[measure]") {
  // A cost check (docs/ui/testing.md#tests-that-time-things): the CPU the
  // parallel refinement spends against the same call on one thread, in one
  // run. Every worker used to read the SAME faces, and the reference counts
  // of their locations bounced between cores: 674 planar pairs cost 20 CPU s
  // on 22 threads against 1.2 on one, for no less wall time
  // (docs/inspect/README.md#exact-refinement-on-private-copies). On private
  // copies and at most kRefineWorkers threads it is about 2.5 times.
  const TopoDS_Shape bore =
      BRepAlgoAPI_Cut(
          BRepPrimAPI_MakeBox(gp_Pnt(-30, -30, 0), 60, 60, 20).Shape(),
          Prism(96, 20.0, 20.0))
          .Shape();
  const TopoDS_Shape shaft = Prism(96, 19.5, 20.0);
  std::vector<Body> a{BodyOf(bore, 1)}, b{BodyOf(shaft, 2)};
  const glm::dmat4 I(1.0);
  Measure::Target ta{&a, I, ElementRef{1, ""}};
  Measure::Target tb{&b, I, ElementRef{2, ""}};
  const auto cpu = [&](const char* threads) {
    if (threads != nullptr)
      setenv("LOBOLE_SWEEP_THREADS", threads, 1);
    const std::clock_t t0 = std::clock();
    const auto d =
        Measure::DistanceBetween(ta, tb, Measure::DistanceKind::Minimum);
    const double s = double(std::clock() - t0) / CLOCKS_PER_SEC;
    unsetenv("LOBOLE_SWEEP_THREADS");
    REQUIRE(d.has_value());
    return std::pair{s, *d};
  };
  cpu(nullptr); // the meshes, built once and cached
  const auto [one, serial] = cpu("1");
  const auto [all, parallel] = cpu(nullptr);
  INFO("one thread " << one << " CPU s, every thread " << all);
  CHECK(parallel.distance == serial.distance);
  CHECK(parallel.pointA == serial.pointA);
  CHECK_COST(all < 6.0 * one);
}

TEST_CASE("Two bodies in contact stop refining at the first exact zero, and "
          "answer what refining every pair does",
          "[measure]") {
  // docs/inspect/README.md#an-exact-zero-ends-the-refinement. A 96-sided
  // post standing on another: the end faces coincide and every side face of
  // one meets the other's along an edge, so the meshes cross and hundreds of
  // face pairs sit within the slack, most of them at exactly 0. A block of
  // 32 was refined to its end though its first pair had answered; a distance
  // is never negative, so nothing after an exact zero can change the answer
  // and only an earlier pair can tie for its points.
  const TopoDS_Shape lower = Prism(96, 20.0, 20.0);
  gp_Trsf up;
  up.SetTranslation(gp_Vec(0, 0, 20.0));
  const TopoDS_Shape upper = BRepBuilderAPI_Transform(lower, up, true).Shape();
  // ...a plate lying on a block, flat on flat, and a tab lying on a tube,
  // touching along a line: there the kernel answers 4e-16, not 0, nothing
  // stops early, and the answer must still be the one refining all gives.
  const TopoDS_Shape block = BRepPrimAPI_MakeBox(40, 40, 20).Shape();
  const TopoDS_Shape plate =
      BRepPrimAPI_MakeBox(gp_Pnt(5, -5, 20), 20, 30, 4).Shape();
  const TopoDS_Shape tube =
      BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(-40, 0, 0), gp_Dir(1, 0, 0)), 12.7,
                               80.0)
          .Shape();
  const TopoDS_Shape tab =
      BRepPrimAPI_MakeBox(gp_Pnt(-10, -15, 12.7), 20, 30, 4).Shape();
  struct Case {
    const char* name;
    TopoDS_Shape a, b;
    bool exactZero;
  };
  const glm::dmat4 I(1.0);
  for (const Case& c : {Case{"stacked posts", lower, upper, true},
                        Case{"plate on block", plate, block, true},
                        Case{"tab on tube", tab, tube, false}}) {
    INFO(c.name);
    std::vector<Body> a{BodyOf(c.a, 1)}, b{BodyOf(c.b, 2)};
    Measure::Target ta{&a, I, ElementRef{1, ""}};
    Measure::Target tb{&b, I, ElementRef{2, ""}};
    const auto ask = [&](bool stop, const char* threads) {
      Measure::testing::Shortcuts(stop);
      if (threads != nullptr)
        setenv("LOBOLE_SWEEP_THREADS", threads, 1);
      const uint64_t before = Measure::testing::RefinedFacePairs();
      const auto d =
          Measure::DistanceBetween(ta, tb, Measure::DistanceKind::Minimum);
      const auto contact = Measure::ContactBetween(a, I, b, I);
      const uint64_t asked = Measure::testing::RefinedFacePairs() - before;
      unsetenv("LOBOLE_SWEEP_THREADS");
      Measure::testing::Shortcuts(true);
      REQUIRE(d.has_value());
      REQUIRE(contact.has_value());
      return std::tuple{*d, *contact, asked};
    };
    const auto [every, everyContact, everyAsked] = ask(false, "1");
    const auto [one, oneContact, oneAsked] = ask(true, "1");
    const auto [all, allContact, allAsked] = ask(true, nullptr);
    INFO("refined " << everyAsked << " pairs to the end, " << oneAsked
                    << " stopping at zero on one thread, " << allAsked
                    << " on every thread");
    // The premise: they touch, the flat contacts at exactly 0.
    REQUIRE(every.distance <= 1e-12);
    REQUIRE((every.distance == 0.0) == c.exactZero);
    // The same answer to the bit, on one thread and on all of them.
    for (const auto* d : {&one, &all}) {
      CHECK(d->distance == every.distance);
      CHECK(d->pointA == every.pointA);
      CHECK(d->pointB == every.pointB);
    }
    CHECK(oneContact.distance == everyContact.distance);
    CHECK(allContact.distance == everyContact.distance);
    CHECK(oneContact.volume == everyContact.volume);
    // The cost, as work: one thread asks no pair after the list's first
    // zero, in each of the two calls.
    if (c.exactZero)
      CHECK(oneAsked < everyAsked);
    else
      CHECK(oneAsked == everyAsked);
    CHECK(allAsked <= everyAsked);
  }
  // The posts' list is hundreds of pairs long and its first pairs answer 0.
  {
    std::vector<Body> a{BodyOf(lower, 1)}, b{BodyOf(upper, 2)};
    Measure::Target ta{&a, I, ElementRef{1, ""}};
    Measure::Target tb{&b, I, ElementRef{2, ""}};
    setenv("LOBOLE_SWEEP_THREADS", "1", 1);
    const uint64_t before = Measure::testing::RefinedFacePairs();
    const auto d =
        Measure::DistanceBetween(ta, tb, Measure::DistanceKind::Minimum);
    const uint64_t asked = Measure::testing::RefinedFacePairs() - before;
    unsetenv("LOBOLE_SWEEP_THREADS");
    REQUIRE(d.has_value());
    CHECK(asked <= 4); // it was a block of 32
  }
}

TEST_CASE("A body pair the meshes put past the best is not asked exactly, "
          "and the answer is the one asking every pair gives",
          "[measure]") {
  // docs/inspect/README.md#the-meshes-floor-passes-over-a-body-pair. An
  // angle bracket with twelve tubes in its hollow: every tube's box lies
  // inside the bracket's, so the boxes pass over none, and each was measured
  // exactly though only the nearest can hold the minimum -- the frame
  // against a seat that touches one tube. Two tubes stand at the same
  // 0.25 mm, late in body order and not in it: the tie goes to the earlier.
  const TopoDS_Shape bracket =
      BRepAlgoAPI_Fuse(BRepPrimAPI_MakeBox(200, 200, 4).Shape(),
                       BRepPrimAPI_MakeBox(4, 200, 200).Shape())
          .Shape();
  std::vector<Body> a{BodyOf(bracket, 1)}, b;
  const auto tube = [](double x, double z) {
    return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, 20, z), gp_Dir(0, 1, 0)),
                                    5.0, 160.0)
        .Shape();
  };
  for (int i = 0; i < 12; i++) {
    if (i == 9)
      b.push_back(BodyOf(tube(30.0, 9.25), 100 + i)); // 0.25 over the foot
    else if (i == 4)
      b.push_back(BodyOf(tube(9.25, 60.0), 100 + i)); // 0.25 off the wall
    else
      b.push_back(BodyOf(tube(45.0 + 12.0 * i, 40.0 + 11.0 * i), 100 + i));
  }
  const glm::dmat4 I(1.0);
  const Measure::Target ta{&a, I, ElementRef{0, ""}};
  const Measure::Target tb{&b, I, ElementRef{0, ""}};
  const auto ask = [&](bool shortcuts) {
    Measure::testing::Shortcuts(shortcuts);
    const uint64_t d0 = Measure::testing::ExactBodyPairs();
    const auto d =
        Measure::DistanceBetween(ta, tb, Measure::DistanceKind::Minimum);
    const uint64_t d1 = Measure::testing::ExactBodyPairs();
    const auto contact = Measure::ContactBetween(a, I, b, I);
    const auto clearance = Measure::ClearanceBetween(a, I, b, I);
    const uint64_t d2 = Measure::testing::ExactBodyPairs();
    Measure::testing::Shortcuts(true);
    REQUIRE(d.has_value());
    REQUIRE(contact.has_value());
    REQUIRE(clearance.has_value());
    return std::tuple{*d, *contact, *clearance, d1 - d0, d2 - d1};
  };
  const auto [every, everyContact, everyClear, everyAsked, everyAsked2] =
      ask(false);
  const auto [got, gotContact, gotClear, asked, asked2] = ask(true);
  INFO("measure asked " << asked << " body pairs exactly (" << everyAsked
                        << " without the floor); the contact and the "
                           "clearance "
                        << asked2 << " (" << everyAsked2 << ")");
  CHECK_THAT(every.distance, WithinAbs(0.25, 1e-9));
  CHECK(got.distance == every.distance);
  CHECK(got.pointA == every.pointA);
  CHECK(got.pointB == every.pointB);
  // The tie went to body 4, the tube off the wall: its point is at x 9.25-5.
  CHECK_THAT(got.pointB.x, WithinAbs(4.25, 1e-6));
  CHECK(gotContact.distance == everyContact.distance);
  CHECK(gotContact.volume == everyContact.volume);
  CHECK(gotClear.distance == everyClear.distance);
  // The work: every pair before, the two that tie now (and for the contact
  // and the clearance, at most the first asked and those two each).
  CHECK(everyAsked == 12);
  CHECK(asked == 2);
  CHECK(everyAsked2 == 24);
  CHECK(asked2 <= 6);
}

TEST_CASE("A shaft whose mesh crosses its bore's is measured, not called "
          "touching",
          "[measure]") {
  // A bore's chords stand proud of it by up to the deflection, so a shaft
  // a hundredth of a millimetre inside crosses the bore's MESH while the
  // solids are apart. The exact distance used to stop there and answer 0,
  // with no points: a planet pushed into its ring read as touching early.
  const TopoDS_Shape bore =
      BRepAlgoAPI_Cut(
          BRepPrimAPI_MakeBox(gp_Pnt(-30, -30, 0), 60, 60, 20).Shape(),
          BRepPrimAPI_MakeCylinder(20.0, 20.0).Shape())
          .Shape();
  // 0.01 of radial clearance, 0.004 off centre: 0.006 at the near side.
  // The shaft's seam is turned off the bore's, so its mesh vertices fall
  // between the bore's and meet its chords rather than lining up with them.
  const TopoDS_Shape shaft =
      BRepPrimAPI_MakeCylinder(
          gp_Ax2(gp_Pnt(0.004, 0, 0), gp_Dir(0, 0, 1),
                 gp_Dir(std::cos(1.234), std::sin(1.234), 0)),
          19.99, 20.0)
          .Shape();
  std::vector<Body> a{BodyOf(bore, 1)}, b{BodyOf(shaft, 2)};
  const glm::dmat4 I(1.0);
  // The premise: the tessellations do cross.
  const collide::Gap mesh = collide::Nearest(a[0].shape, I, b[0].shape, I, 2.0);
  REQUIRE(mesh.known);
  REQUIRE(mesh.distance <= 0.0);

  Measure::Target ta{&a, I, ElementRef{1, ""}};
  Measure::Target tb{&b, I, ElementRef{2, ""}};
  const auto d =
      Measure::DistanceBetween(ta, tb, Measure::DistanceKind::Minimum);
  REQUIRE(d.has_value());
  CHECK_THAT(d->distance, WithinAbs(0.006, 1e-6));
  CHECK_THAT(d->distance, WithinAbs(WholeShapeDistance(bore, shaft), 1e-9));
  CHECK_THAT(glm::distance(d->pointA, d->pointB), WithinAbs(d->distance, 1e-9));
  // The interference report's distance pass goes the same way.
  const auto contact = Measure::ContactBetween(a, I, b, I);
  REQUIRE(contact.has_value());
  CHECK(contact->volume == 0.0);
  CHECK_THAT(contact->distance, WithinAbs(0.006, 1e-6));
}

TEST_CASE("ClearanceBetween answers only when it proves there is no overlap",
          "[measure]") {
  const glm::dmat4 I(1.0);
  const TopoDS_Shape big = BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 0), 10, 10, 10);
  const TopoDS_Shape inside = BRepPrimAPI_MakeBox(gp_Pnt(4, 4, 4), 2, 2, 2);
  const TopoDS_Shape apart = BRepPrimAPI_MakeBox(gp_Pnt(13, 0, 0), 2, 2, 2);
  const TopoDS_Shape crossing = BRepPrimAPI_MakeBox(gp_Pnt(9, 4, 4), 2, 2, 2);
  std::vector<Body> a{BodyOf(big, 1)};

  // 3 mm apart: answered, and as ContactBetween answers it.
  std::vector<Body> b{BodyOf(apart, 2)};
  const auto clear = Measure::ClearanceBetween(a, I, b, I);
  REQUIRE(clear.has_value());
  CHECK_THAT(clear->distance, WithinAbs(3.0, 1e-9));
  const auto contact = Measure::ContactBetween(a, I, b, I);
  REQUIRE(contact.has_value());
  CHECK(contact->distance == clear->distance);

  // Buried: the SURFACES are 4 mm apart, and that is not clearance. A
  // distance alone would call it clear; the classification says it is not.
  std::vector<Body> c{BodyOf(inside, 3)};
  CHECK_FALSE(Measure::ClearanceBetween(a, I, c, I).has_value());
  CHECK_FALSE(Measure::ClearanceBetween(c, I, a, I).has_value());
  const auto buried = Measure::ContactBetween(a, I, c, I);
  REQUIRE(buried.has_value());
  CHECK_THAT(buried->volume, WithinAbs(8.0, 1e-6));

  // Crossing: distance 0 proves nothing, so it declines.
  std::vector<Body> e{BodyOf(crossing, 4)};
  CHECK_FALSE(Measure::ClearanceBetween(a, I, e, I).has_value());

  // measure's shortcut, OverlapBetween given the distance it measured,
  // still finds the buried one.
  Measure::Target ta{&a, I, ElementRef{1, ""}};
  Measure::Target tc{&c, I, ElementRef{3, ""}};
  const auto over = Measure::OverlapBetween(ta, tc, 4.0);
  REQUIRE(over.has_value());
  CHECK_THAT(over->volume, WithinAbs(8.0, 1e-6));
  Measure::Target tb{&b, I, ElementRef{2, ""}};
  const auto none = Measure::OverlapBetween(ta, tb, 3.0);
  REQUIRE(none.has_value());
  CHECK(none->volume == 0.0);
}

TEST_CASE("TotalOf sums a set, and refuses a mixed one", "[measure]") {
  // "3 elements selected - keep two for a distance" was a refusal with no
  // reason and no alternative. Three edges have a total length; three faces
  // have a total area; an area plus a length is not a quantity at all.
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("B", glm::dvec3(0), 2, 3, 4));
  const uint64_t id = doc.GetFeature(0)->GetId();
  const Body& body = doc.GetBodies()[0];

  std::vector<ElementRef> edges;
  for (const std::string& n : EdgeNames(body))
    edges.push_back(ElementRef{id, n});
  const auto le = Measure::TotalOf(doc.GetBodies(), edges);
  REQUIRE(le.has_value());
  CHECK(le->kind == "edge");
  CHECK(le->count == 12);
  // A 2x3x4 box: four edges of each length.
  CHECK_THAT(le->total, WithinAbs(4.0 * (2.0 + 3.0 + 4.0), 1e-6));

  std::vector<ElementRef> faces;
  for (const std::string& n : FaceNames(body))
    faces.push_back(ElementRef{id, n});
  const auto ar = Measure::TotalOf(doc.GetBodies(), faces);
  REQUIRE(ar.has_value());
  CHECK(ar->kind == "face");
  CHECK(ar->count == 6);
  CHECK_THAT(ar->total, WithinAbs(2.0 * (6.0 + 8.0 + 12.0), 1e-6));

  std::vector<ElementRef> mixed{faces[0], edges[0]};
  CHECK_FALSE(Measure::TotalOf(doc.GetBodies(), mixed).has_value());
  CHECK_FALSE(Measure::TotalOf(doc.GetBodies(), {}).has_value());
}

TEST_CASE("Element bounds of a box's faces", "[measure]") {
  Document doc;
  doc.AddFeature(
      std::make_unique<BoxFeature>("B", glm::dvec3(0), 2.0, 3.0, 4.0));
  const uint64_t id = doc.GetFeature(0)->GetId();
  const Body& body = doc.GetBodies()[0];
  glm::dvec3 bmin, bmax;
  body.shape.GetBoundingBox(bmin, bmax);

  glm::dvec3 unionMin(std::numeric_limits<double>::max());
  glm::dvec3 unionMax(-std::numeric_limits<double>::max());
  for (const std::string& name : FaceNames(body)) {
    auto b = Measure::ElementBounds(doc.GetBodies(), ElementRef{id, name});
    REQUIRE(b.has_value());
    // A box face is axis-aligned: exactly one degenerate axis.
    int flat = 0;
    for (int a = 0; a < 3; a++)
      if (std::abs(b->max[a] - b->min[a]) < 1e-6)
        flat++;
    CHECK(flat == 1);
    unionMin = glm::min(unionMin, b->min);
    unionMax = glm::max(unionMax, b->max);
  }
  // The six faces together span exactly the body's own bounding box.
  for (int a = 0; a < 3; a++) {
    CHECK_THAT(unionMin[a], WithinAbs(bmin[a], 1e-3));
    CHECK_THAT(unionMax[a], WithinAbs(bmax[a], 1e-3));
  }
  CHECK_FALSE(Measure::ElementBounds(doc.GetBodies(), ElementRef{id, "nope"})
                  .has_value());
}

TEST_CASE("Measure of a dangling ref returns nullopt", "[measure]") {
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("B", glm::dvec3(0), 1, 1, 1));
  const uint64_t id = doc.GetFeature(0)->GetId();
  CHECK_FALSE(
      Measure::Describe(doc.GetBodies(), ElementRef{id, "nope"}).has_value());
  CHECK_FALSE(
      Measure::Describe(doc.GetBodies(), ElementRef{999, "x"}).has_value());
}

TEST_CASE("Cross-section area of a box", "[measure][section]") {
  using Catch::Matchers::WithinRel;
  Document doc;
  // Box 2x3x4 spanning [0,2]x[0,3]x[0,4].
  doc.AddFeature(std::make_unique<BoxFeature>("B", glm::dvec3(0), 2, 3, 4));
  // A horizontal (XY-normal) cut at z=2 slices a 2x3 rectangle = area 6.
  auto a = Measure::CrossSectionArea(doc.GetBodies(), glm::dvec3(0, 0, 2),
                                     glm::dvec3(0, 0, 1));
  REQUIRE(a.has_value());
  CHECK_THAT(*a, WithinRel(6.0, 1e-6));
  // A vertical (YZ-normal) cut at x=1 slices a 3x4 rectangle = area 12.
  auto b = Measure::CrossSectionArea(doc.GetBodies(), glm::dvec3(1, 0, 0),
                                     glm::dvec3(1, 0, 0));
  REQUIRE(b.has_value());
  CHECK_THAT(*b, WithinRel(12.0, 1e-6));
  // A plane that misses the body -> zero area.
  auto miss = Measure::CrossSectionArea(doc.GetBodies(), glm::dvec3(0, 0, 99),
                                        glm::dvec3(0, 0, 1));
  REQUIRE(miss.has_value());
  CHECK_THAT(*miss, Catch::Matchers::WithinAbs(0.0, 1e-6));
}

// The area a section ENCLOSES (docs/inspect/README.md#enclosed-area): four
// separate wall bodies -- the way a building is modelled -- ring a floor the
// material area cannot report.
TEST_CASE("SectionEnclosedArea: four wall bodies enclose the floor",
          "[measure][section]") {
  const auto walls = [](Document& doc, double eastY1) {
    doc.AddFeature(
        std::make_unique<BoxFeature>("S", glm::dvec3(0, 0, 0), 100, 10, 50));
    doc.AddFeature(
        std::make_unique<BoxFeature>("N", glm::dvec3(0, 90, 0), 100, 10, 50));
    // West runs the full depth, overlapping both: corners that overlap are
    // one ring, as corners that only meet are.
    doc.AddFeature(
        std::make_unique<BoxFeature>("W", glm::dvec3(0, 0, 0), 10, 100, 50));
    doc.AddFeature(std::make_unique<BoxFeature>("E", glm::dvec3(90, 10, 0), 10,
                                                eastY1 - 10, 50));
  };
  Document closed;
  walls(closed, 90);
  REQUIRE(closed.GetBodies().size() == 4);
  const auto floor = Measure::SectionEnclosedArea(
      closed.GetBodies(), glm::dvec3(0, 0, 25), glm::dvec3(0, 0, 1));
  REQUIRE(floor.has_value());
  CHECK_THAT(*floor, WithinRel(80.0 * 80.0, 1e-9));
  // The material is the walls, overlap counted per body, and not the floor.
  const auto material = Measure::CrossSectionArea(
      closed.GetBodies(), glm::dvec3(0, 0, 25), glm::dvec3(0, 0, 1));
  REQUIRE(material.has_value());
  CHECK_THAT(*material, WithinRel(1000.0 + 1000.0 + 1000.0 + 800.0, 1e-9));
  // A gap in the ring encloses nothing: the honest answer when the walls do
  // not close.
  Document open;
  walls(open, 85);
  const auto none = Measure::SectionEnclosedArea(
      open.GetBodies(), glm::dvec3(0, 0, 25), glm::dvec3(0, 0, 1));
  REQUIRE(none.has_value());
  CHECK_THAT(*none, Catch::Matchers::WithinAbs(0.0, 1e-9));
  // Above the walls the plane cuts nothing, and encloses nothing.
  const auto above = Measure::SectionEnclosedArea(
      closed.GetBodies(), glm::dvec3(0, 0, 80), glm::dvec3(0, 0, 1));
  REQUIRE(above.has_value());
  CHECK_THAT(*above, Catch::Matchers::WithinAbs(0.0, 1e-9));
}

TEST_CASE("SectionEnclosedArea: a plate encloses its bore",
          "[measure][section]") {
  const TopoDS_Shape plate =
      BRepPrimAPI_MakeBox(gp_Pnt(-20, -20, 0), 40, 40, 5).Shape();
  const TopoDS_Shape pin =
      BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -1), gp_Dir(0, 0, 1)), 5.0,
                               7.0)
          .Shape();
  BRepAlgoAPI_Cut cut(plate, pin);
  REQUIRE(cut.IsDone());
  std::vector<Body> bodies(1);
  bodies[0].name = "Plate";
  bodies[0].shape = CADShape(cut.Shape());
  const auto bore = Measure::SectionEnclosedArea(bodies, glm::dvec3(0, 0, 2.5),
                                                 glm::dvec3(0, 0, 1));
  REQUIRE(bore.has_value());
  CHECK_THAT(*bore, WithinRel(25.0 * std::acos(-1.0), 1e-6)); // 78.54 mm2
  // Tilted, the same plate still encloses an ellipse of the bore's area over
  // the cosine.
  const double t = 0.2;
  const auto tilted = Measure::SectionEnclosedArea(
      bodies, glm::dvec3(0, 0, 2.5), glm::dvec3(std::sin(t), 0, std::cos(t)));
  REQUIRE(tilted.has_value());
  CHECK_THAT(*tilted, WithinRel(25.0 * std::acos(-1.0) / std::cos(t), 1e-3));
}

TEST_CASE("DescribeFaceAt/DescribeEdgeAt classify a box", "[measure]") {
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("B", glm::dvec3(0), 2, 3, 4));
  const Body& body = doc.GetBodies()[0];

  // Box center = mean of the face centroids (robust to the corner-origin
  // convention). Used below to check each normal points OUTWARD.
  glm::dvec3 center(0.0);
  int nFaces = 0;
  for (const auto& [idx, name] : body.elementMap.names) {
    (void)name;
    if (const auto f = Measure::DescribeFaceAt(body, idx)) {
      center += f->centroid;
      nFaces++;
    }
  }
  center /= static_cast<double>(nFaces);

  // Every named face is a plane with one of the box's three areas, and reports
  // an outward unit normal aligned to one of the box's six axis directions.
  int outwardNormals = 0;
  for (const auto& [idx, name] : body.elementMap.names) {
    (void)name;
    const auto f = Measure::DescribeFaceAt(body, idx);
    REQUIRE(f.has_value());
    CHECK(f->kind == "plane");
    CHECK((std::abs(f->area - 6.0) < 1e-6 || std::abs(f->area - 8.0) < 1e-6 ||
           std::abs(f->area - 12.0) < 1e-6));
    CHECK_THAT(glm::length(f->normal), WithinRel(1.0, 1e-4));
    if (glm::dot(f->normal, f->centroid - glm::dvec3(center)) > 1e-4)
      outwardNormals++;
  }
  CHECK(outwardNormals == 6); // all six faces point outward
  // Every named edge is a straight line of length 2, 3, or 4 — no radius.
  for (const auto& [idx, name] : body.elementMap.edgeNames) {
    (void)name;
    const auto e = Measure::DescribeEdgeAt(body, idx);
    REQUIRE(e.has_value());
    CHECK(e->kind == "line");
    CHECK_FALSE(e->hasRadius);
    CHECK((std::abs(e->length - 2.0) < 1e-6 ||
           std::abs(e->length - 3.0) < 1e-6 ||
           std::abs(e->length - 4.0) < 1e-6));
  }
  // Out-of-range indices report nullopt, not garbage.
  CHECK_FALSE(Measure::DescribeFaceAt(body, 99).has_value());
  CHECK_FALSE(Measure::DescribeEdgeAt(body, 99).has_value());
}

TEST_CASE("DescribeFaceAt/DescribeEdgeAt classify a cylinder", "[measure]") {
  Document doc;
  doc.AddFeature(std::make_unique<CylinderFeature>(
      "C", glm::dvec3(0), glm::dvec3(0, 0, 1), /*radius=*/2.0, /*height=*/5.0));
  const Body& body = doc.GetBodies()[0];

  int planes = 0, cylinders = 0, circles = 0;
  for (const auto& [idx, name] : body.elementMap.names) {
    (void)name;
    const auto f = Measure::DescribeFaceAt(body, idx);
    REQUIRE(f.has_value());
    CHECK_THAT(glm::length(f->normal), WithinRel(1.0, 1e-4));
    if (f->kind == "plane") {
      planes++;
      CHECK_THAT(f->area, WithinRel(4.0 * M_PI, 1e-6)); // pi r^2, r=2
      // The caps face along the cylinder axis (+/-Z).
      CHECK_THAT(std::abs(f->normal.z), WithinRel(1.0, 1e-4));
    } else if (f->kind == "cylinder") {
      cylinders++;
      CHECK_THAT(f->area, WithinRel(2.0 * M_PI * 2.0 * 5.0, 1e-6));
      // The barrel normal is radial: perpendicular to the axis (its centroid
      // sits ON the axis, so only perpendicularity is well-defined here).
      CHECK(std::abs(f->normal.z) < 1e-4);
    }
  }
  CHECK(planes == 2);    // the two caps
  CHECK(cylinders == 1); // the barrel
  for (const auto& [idx, name] : body.elementMap.edgeNames) {
    (void)name;
    const auto e = Measure::DescribeEdgeAt(body, idx);
    REQUIRE(e.has_value());
    if (e->kind == "circle") {
      circles++;
      REQUIRE(e->hasRadius);
      CHECK_THAT(e->radius, WithinRel(2.0, 1e-6));
      CHECK_THAT(e->length, WithinRel(4.0 * M_PI, 1e-6)); // 2 pi r
    }
  }
  CHECK(circles >= 2); // both rims classify as full circles
}

TEST_CASE("InterferenceVolume over transformed body sets",
          "[measure][assembly]") {
  // One unit-box part measured as two placements: overlapping by half a box
  // -> volume 0.5; fully apart -> 0.
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("B", glm::dvec3(0), 1, 1, 1));
  const auto& bodies = doc.GetBodies();

  const glm::dmat4 xfA(1.0);
  const glm::dmat4 half =
      glm::translate(glm::dmat4(1.0), glm::dvec3(0.5, 0.0, 0.0));
  auto v = Measure::InterferenceVolume(bodies, xfA, bodies, half);
  REQUIRE(v.has_value());
  CHECK_THAT(*v, WithinRel(0.5, 1e-6));

  const glm::dmat4 apart =
      glm::translate(glm::dmat4(1.0), glm::dvec3(5.0, 0.0, 0.0));
  v = Measure::InterferenceVolume(bodies, xfA, bodies, apart);
  REQUIRE(v.has_value());
  CHECK_THAT(*v, WithinAbs(0.0, 1e-9));

  // Rotation matters: a box spun 45 deg about Z at x=1.2 clips the corner of
  // the unit box; unrotated at the same spot it wouldn't.
  const glm::dmat4 spun =
      glm::translate(glm::dmat4(1.0), glm::dvec3(1.2, 0.5, 0.0)) *
      glm::rotate(glm::dmat4(1.0), glm::radians(45.0), glm::dvec3(0, 0, 1));
  v = Measure::InterferenceVolume(bodies, xfA, bodies, spun);
  REQUIRE(v.has_value());
  CHECK(*v > 1e-6);
  v = Measure::InterferenceVolume(
      bodies, xfA, bodies,
      glm::translate(glm::dmat4(1.0), glm::dvec3(1.2, 0.5, 0.0)));
  REQUIRE(v.has_value());
  CHECK_THAT(*v, WithinAbs(0.0, 1e-9));
}

// The dock's bathing ladder rested on its end joist and read as a CLASH of
// 0.1337740952176187 mm3 — a sliver, not an overlap: backing the part out by
// 0.0001 mm left the volume BIT-IDENTICAL (a real overlap shrinks
// continuously) and 0.001 mm took it to exactly zero. Fixed by giving the
// contact booleans a micron of fuzz (Measure::kContactFuzz), verified
// causally: scratch/build_dock.py fails its own "must touch" gate with the
// fuzz at 0 and passes every gate with it on.
//
// HONEST LIMIT: this case does NOT reproduce that sliver. Neither a planar
// pair, nor a cylinder tangent to a plane, nor either of those under a
// rotation written to 8 decimals, produces one — they all come out clean
// from an exact boolean. Whatever combination the ladder hits was not
// reduced. What this case pins is the INVARIANT the fix must keep: tangency
// reads as touching, a real bite still reads as a clash, and clear stays
// clear. The standing regression net for the sliver itself is the dock
// script, which is run by hand.
TEST_CASE("ContactBetween: a tangent cylinder is touching, not clashing",
          "[measure][assembly]") {
  Document doc;
  doc.AddFeature(
      std::make_unique<BoxFeature>("Joist", glm::dvec3(0), 100.0, 10.0, 100.0));
  Document rod;
  rod.AddFeature(std::make_unique<CylinderFeature>(
      "Rail", glm::dvec3(0.0, 0.0, 0.0), glm::dvec3(0, 0, 1), 16.0, 80.0));

  // ...and the placement is ROTATED by a quaternion written to 8 decimals,
  // as a hand-authored build script writes 90 degrees. That is the missing
  // ingredient: an exactly-coincident pair comes out of the boolean clean,
  // but a rotation carrying 1e-9 of error makes the faces microscopically
  // non-coincident, and THAT is what leaves a sliver.
  const glm::dmat4 spin =
      glm::mat4_cast(glm::dquat(0.70710678, 0.0, 0.70710678, 0.0));

  // Sitting exactly ON the joist's top face: tangent along a line.
  const double top = 10.0;
  auto c = Measure::ContactBetween(
      doc.GetBodies(), glm::dmat4(1.0), rod.GetBodies(),
      glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, top + 16.0, 0.0)) * spin);
  REQUIRE(c.has_value());
  CHECK_THAT(c->volume, WithinAbs(0.0, 1e-9)); // touching, NOT a clash
  CHECK_THAT(c->distance, WithinAbs(0.0, 1e-3));

  // A real interference is still reported: sink it 0.5 mm into the joist.
  c = Measure::ContactBetween(
      doc.GetBodies(), glm::dmat4(1.0), rod.GetBodies(),
      glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, top + 15.5, 0.0)) * spin);
  REQUIRE(c.has_value());
  CHECK(c->volume > 1.0); // a 0.5 mm bite out of an 80 mm bar is cubic mm

  // And clear stays clear.
  c = Measure::ContactBetween(
      doc.GetBodies(), glm::dmat4(1.0), rod.GetBodies(),
      glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, top + 18.0, 0.0)) * spin);
  REQUIRE(c.has_value());
  CHECK_THAT(c->volume, WithinAbs(0.0, 1e-9));
  CHECK_THAT(c->distance, WithinRel(2.0, 1e-3));
}

TEST_CASE("ContactBetween separates clash, touching and clear",
          "[measure][assembly]") {
  // One unit-box part in three relative placements: overlapping (volume,
  // distance 0), face-tangent (no volume, distance 0), and 5 apart (clear).
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("B", glm::dvec3(0), 1, 1, 1));
  const auto& bodies = doc.GetBodies();
  const glm::dmat4 xfA(1.0);

  auto c = Measure::ContactBetween(
      bodies, xfA, bodies,
      glm::translate(glm::dmat4(1.0), glm::dvec3(0.5, 0.0, 0.0)));
  REQUIRE(c.has_value());
  CHECK_THAT(c->volume, WithinRel(0.5, 1e-6));
  CHECK_THAT(c->distance, WithinAbs(0.0, 1e-9));

  c = Measure::ContactBetween(
      bodies, xfA, bodies,
      glm::translate(glm::dmat4(1.0), glm::dvec3(1.0, 0.0, 0.0)));
  REQUIRE(c.has_value());
  CHECK_THAT(c->volume, WithinAbs(0.0, 1e-9));
  CHECK_THAT(c->distance, WithinAbs(0.0, 1e-6));

  c = Measure::ContactBetween(
      bodies, xfA, bodies,
      glm::translate(glm::dmat4(1.0), glm::dvec3(6.0, 0.0, 0.0)));
  REQUIRE(c.has_value());
  CHECK_THAT(c->volume, WithinAbs(0.0, 1e-9));
  CHECK_THAT(c->distance, WithinRel(5.0, 1e-6));

  // Diagonal offset: the exact distance is corner-to-corner, shorter than
  // any single-axis reading — catches a box-distance-only shortcut.
  c = Measure::ContactBetween(
      bodies, xfA, bodies,
      glm::translate(glm::dmat4(1.0), glm::dvec3(4.0, 4.0, 0.0)));
  REQUIRE(c.has_value());
  CHECK_THAT(c->distance, WithinRel(3.0 * std::sqrt(2.0), 1e-6));

  // WorldBounds places the box for the report's prefilter.
  glm::dvec3 mn, mx;
  REQUIRE(Measure::WorldBounds(
      bodies, glm::translate(glm::dmat4(1.0), glm::dvec3(2.0, 0.0, 0.0)), mn,
      mx));
  CHECK_THAT(mn.x, WithinAbs(2.0, 1e-4));
  CHECK_THAT(mx.x, WithinAbs(3.0, 1e-4));
}

TEST_CASE("AnalyzeWatertight reports closed solids and open faces",
          "[measure]") {
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("B", glm::dvec3(0), 1, 1, 1));
  const auto r = Measure::AnalyzeWatertight(doc.GetBodies()[0].shape);
  CHECK(r.watertight);
  CHECK(r.shells == 1);
  CHECK(r.freeEdges == 0);

  // A cylinder's seam edge must not count as free.
  Document doc2;
  doc2.AddFeature(std::make_unique<CylinderFeature>(
      "C", glm::dvec3(0), glm::dvec3(0, 0, 1), 1.0, 2.0));
  const auto rc = Measure::AnalyzeWatertight(doc2.GetBodies()[0].shape);
  CHECK(rc.watertight);
  CHECK(rc.freeEdges == 0);

  // A null shape is not watertight (and doesn't crash).
  const auto rn = Measure::AnalyzeWatertight(CADShape{});
  CHECK_FALSE(rn.watertight);
  CHECK(rn.shells == 0);
}

TEST_CASE("A tangent fuse's line inside a face is not a free edge, and an "
          "open solid fails check_geometry",
          "[measure]") {
  // A rod (d6 along Z) fused flush with a foot (d4 along X) whose end faces
  // sit at the rod's +-3, tangent to its round: the fuse draws the line of
  // tangency INSIDE each end face (an INTERNAL edge), which the free-edge
  // scan counted as used by one face, so check_print's shells called the
  // solid open while check_geometry verified it.
  const TopoDS_Shape foot =
      BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(-3, 0, 0), gp_Dir(1, 0, 0)), 2.0,
                               6.0)
          .Shape();
  const TopoDS_Shape rod =
      BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 3.0,
                               20.0)
          .Shape();
  const CADShape fused(BRepAlgoAPI_Fuse(foot, rod).Shape());
  const auto w = Measure::AnalyzeWatertight(fused);
  CHECK(w.freeEdges == 0);
  CHECK(w.watertight);
  const auto g = Measure::CheckGeometry(fused);
  CHECK(g.valid);
  CHECK(g.freeEdges == 0);

  // A solid missing a face is open: BRepCheck passes it, check_geometry
  // does not, and both checks count the same edges.
  const TopoDS_Shape box = BRepPrimAPI_MakeBox(1, 1, 1).Shape();
  BRep_Builder bb;
  TopoDS_Shell shell;
  bb.MakeShell(shell);
  int n = 0;
  for (TopExp_Explorer f(box, TopAbs_FACE); f.More(); f.Next())
    if (n++ > 0)
      bb.Add(shell, f.Current());
  TopoDS_Solid open;
  bb.MakeSolid(open);
  bb.Add(open, shell);
  const auto og = Measure::CheckGeometry(CADShape(open));
  CHECK_FALSE(og.valid);
  CHECK(og.freeEdges == 4);
  CHECK(Measure::AnalyzeWatertight(CADShape(open)).freeEdges == 4);
}

TEST_CASE("Section caps fill the cut face (C4)", "[measure][section]") {
  using Catch::Matchers::WithinRel;
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("B", glm::dvec3(0), 2, 3, 4));
  // The cap shape for a YZ cut at x=1 is the 3x4 section rectangle: a valid
  // planar face whose surface area matches CrossSectionArea (12).
  auto caps = Measure::SectionCaps(doc.GetBodies(), glm::dvec3(1, 0, 0),
                                   glm::dvec3(1, 0, 0));
  REQUIRE(caps.size() == 1);
  REQUIRE(caps[0].IsValid());
  CADShape::MassProps mp;
  REQUIRE(caps[0].ComputeMassProps(mp));
  CHECK_THAT(mp.surfaceArea, WithinRel(12.0, 1e-6));
  // The cap tessellates to a non-empty mesh (what the renderer fills with).
  CHECK_FALSE(caps[0].GenerateMesh().vertices.empty());
  // A plane missing the body yields an empty/invalid cap, not a crash.
  auto missCaps = Measure::SectionCaps(doc.GetBodies(), glm::dvec3(0, 0, 99),
                                       glm::dvec3(0, 0, 1));
  REQUIRE(missCaps.size() == 1);
  CHECK_FALSE(missCaps[0].IsValid());
}

// Two sections at once INTERSECT, so each one's cap must be cut back to the
// other's kept side. Without that the fill juts out past the neighbouring cut
// and hangs in space — the "floating lid".
TEST_CASE("A cap is trimmed by the other section", "[measure][section]") {
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("B", glm::dvec3(0), 10, 10, 10));

  // Cut A: z = 5, keeping z <= 5. Its cap is the full 10x10 square...
  auto full = Measure::SectionCaps(doc.GetBodies(), glm::dvec3(0, 0, 5),
                                   glm::dvec3(0, 0, 1));
  REQUIRE(full.size() == 1);
  REQUIRE(full[0].IsValid());
  CADShape::MassProps mp;
  REQUIRE(full[0].ComputeMassProps(mp));
  CHECK_THAT(mp.surfaceArea, WithinRel(100.0, 1e-6));

  // ...until cut B (x = 5, keeping x <= 5) takes half of it away.
  const std::vector<glm::dvec4> trim{glm::dvec4(1, 0, 0, 5)};
  auto trimmed = Measure::SectionCaps(doc.GetBodies(), glm::dvec3(0, 0, 5),
                                      glm::dvec3(0, 0, 1), trim);
  REQUIRE(trimmed.size() == 1);
  REQUIRE(trimmed[0].IsValid());
  REQUIRE(trimmed[0].ComputeMassProps(mp));
  CHECK_THAT(mp.surfaceArea, WithinRel(50.0, 1e-6));
  glm::dvec3 lo, hi;
  trimmed[0].GetBoundingBox(lo, hi);
  CHECK_THAT(hi.x, WithinAbs(5.0, 1e-6));  // stops at the other cut
  CHECK_THAT(hi.y, WithinAbs(10.0, 1e-6)); // untouched across

  // A trim plane that removes the cap entirely leaves no cap, not a sliver.
  auto gone =
      Measure::SectionCaps(doc.GetBodies(), glm::dvec3(0, 0, 5),
                           glm::dvec3(0, 0, 1), {glm::dvec4(1, 0, 0, -1)});
  REQUIRE(gone.size() == 1);
  CHECK_FALSE(gone[0].IsValid());
}

// Every section test above cuts a body sitting on the origin, and that is
// exactly why this went unnoticed: the cutter face was SIZED from the bodies'
// bounding box but CENTERED on the plane's origin, so a model built away from
// the origin fell outside it. The area came back 0 and the section view drew
// no caps — a hollow-looking cut, on real projects (which are rarely modeled
// at 0,0,0) and on every assembly occurrence placed away from it.
TEST_CASE("Sections work on a body far from the origin", "[measure][section]") {
  Document doc;
  doc.AddFeature(
      std::make_unique<BoxFeature>("B", glm::dvec3(1000, -500, 250), 2, 3, 4));

  // Cut along Z, halfway up: a 2x3 rectangle, wherever the box is.
  const glm::dvec3 n(0, 0, 1);
  const glm::dvec3 origin(0, 0, 252); // ONLY the normal component matters
  auto area = Measure::CrossSectionArea(doc.GetBodies(), origin, n);
  REQUIRE(area);
  CHECK_THAT(*area, WithinRel(6.0, 1e-6));

  auto caps = Measure::SectionCaps(doc.GetBodies(), origin, n);
  REQUIRE(caps.size() == 1);
  REQUIRE(caps[0].IsValid());
  CADShape::MassProps mp;
  REQUIRE(caps[0].ComputeMassProps(mp));
  CHECK_THAT(mp.surfaceArea, WithinRel(6.0, 1e-6));

  // ...and the cap is where the body is, not out at the origin.
  glm::dvec3 lo, hi;
  caps[0].GetBoundingBox(lo, hi);
  CHECK_THAT(lo.x, WithinAbs(1000.0, 1e-6));
  CHECK_THAT(hi.y, WithinAbs(-497.0, 1e-6));
}

TEST_CASE("A section says how many ISLANDS the cut crosses",
          "[measure][section]") {
  using Catch::Matchers::WithinRel;
  // generators/README.md#single-cylinder-and-air-cooled-engines. The total area
  // cannot say whether the material is where you think it is: two boxes side by
  // side and one box of the same total area section identically. The regions
  // can.
  Document doc;
  doc.AddFeature(
      std::make_unique<BoxFeature>("A", glm::dvec3(0, 0, 0), 2, 3, 4));
  auto one = Measure::CrossSectionRegions(doc.GetBodies(), glm::dvec3(0, 0, 2),
                                          glm::dvec3(0, 0, 1));
  REQUIRE(one.has_value());
  REQUIRE(one->size() == 1);
  CHECK_THAT((*one)[0].area, WithinRel(6.0, 1e-6));

  // A second box, clear of the first: same plane, two islands now.
  doc.AddFeature(
      std::make_unique<BoxFeature>("B", glm::dvec3(10, 0, 0), 1, 3, 4));
  auto two = Measure::CrossSectionRegions(doc.GetBodies(), glm::dvec3(0, 0, 2),
                                          glm::dvec3(0, 0, 1));
  REQUIRE(two.has_value());
  REQUIRE(two->size() == 2);
  // Biggest first, so the part comes before the bit that may not belong.
  CHECK_THAT((*two)[0].area, WithinRel(6.0, 1e-6));
  CHECK_THAT((*two)[1].area, WithinRel(3.0, 1e-6));
  // And each says WHERE it is, which is how you tell which island is which.
  CHECK_THAT((*two)[1].centroid.x, WithinRel(10.5, 1e-5));
  // The total is unchanged and still agrees with the sum.
  auto area = Measure::CrossSectionArea(doc.GetBodies(), glm::dvec3(0, 0, 2),
                                        glm::dvec3(0, 0, 1));
  REQUIRE(area.has_value());
  CHECK_THAT(*area, WithinRel((*two)[0].area + (*two)[1].area, 1e-9));

  // Regions are PER BODY, and two overlapping bodies are two of them. That
  // is the honest answer rather than a shortcoming: the document holds them
  // as two solids, and joining solids is what a Boolean (an extrude's `add`)
  // is for. A caller asking "is this feature joined to the rest" is asking
  // about a part that has been through that already.
  Document touching;
  touching.AddFeature(
      std::make_unique<BoxFeature>("A", glm::dvec3(0, 0, 0), 2, 3, 4));
  touching.AddFeature(
      std::make_unique<BoxFeature>("B", glm::dvec3(1.5, 0, 0), 2, 3, 4));
  auto overlap = Measure::CrossSectionRegions(
      touching.GetBodies(), glm::dvec3(0, 0, 2), glm::dvec3(0, 0, 1));
  REQUIRE(overlap.has_value());
  CHECK(overlap->size() == 2);

  // Once they ARE one body, the same geometry is one island — which is the
  // case that makes the check mean anything: a boss merged into a wall must
  // not read as separate.
  Document fused;
  fused.AddFeature(
      std::make_unique<BoxFeature>("A", glm::dvec3(0, 0, 0), 2, 3, 4));
  fused.AddFeature(
      std::make_unique<BoxFeature>("B", glm::dvec3(1.5, 0, 0), 2, 3, 4));
  fused.AddFeature(std::make_unique<BooleanFeature>(
      "Join", fused.GetFeature(0)->GetId(), fused.GetFeature(1)->GetId(),
      BooleanOp::Union));
  REQUIRE(fused.GetBodies().size() == 1);
  auto joined = Measure::CrossSectionRegions(
      fused.GetBodies(), glm::dvec3(0, 0, 2), glm::dvec3(0, 0, 1));
  REQUIRE(joined.has_value());
  CHECK(joined->size() == 1);
}

TEST_CASE("A section can report the OUTLINE of what it cuts",
          "[measure][section]") {
  // An area and a centroid say a brace is 34,466 mm2 somewhere near the
  // middle. Recovering the SHAPE of a part you did not draw — which is most
  // of what porting a design in consists of — needs the boundary, and
  // without it one was measured off screenshots and then abandoned.
  Document doc;
  doc.AddFeature(
      std::make_unique<BoxFeature>("plate", glm::dvec3(0, 0, 0), 20, 10, 4));

  // Off by default: it walks every edge of the cut.
  auto plain = Measure::CrossSectionRegions(
      doc.GetBodies(), glm::dvec3(0, 0, 2), glm::dvec3(0, 0, 1));
  REQUIRE(plain.has_value());
  REQUIRE(plain->size() == 1);
  CHECK((*plain)[0].loops.empty());

  auto cut = Measure::CrossSectionRegions(doc.GetBodies(), glm::dvec3(0, 0, 2),
                                          glm::dvec3(0, 0, 1), true);
  REQUIRE(cut.has_value());
  REQUIRE(cut->size() == 1);
  const Measure::SectionRegion& r = (*cut)[0];
  REQUIRE(r.loops.size() == 1);
  CHECK(r.loops[0].outer); // the one loop a solid rectangle has IS the outline
  REQUIRE(r.loops[0].segments.size() == 4);

  double minX = 1e9, maxX = -1e9, minY = 1e9, maxY = -1e9;
  for (const Measure::SectionSegment& seg : r.loops[0].segments) {
    CHECK(seg.kind == "line"); // a box's cut has no arcs in it
    for (const glm::dvec3& pt : {seg.from, seg.to}) {
      minX = std::min(minX, double(pt.x));
      maxX = std::max(maxX, double(pt.x));
      minY = std::min(minY, double(pt.y));
      maxY = std::max(maxY, double(pt.y));
    }
    CHECK_THAT(seg.from.z, WithinAbs(2.0, 1e-4)); // on the cutting plane
  }
  CHECK_THAT(maxX - minX, WithinRel(20.0, 1e-6));
  CHECK_THAT(maxY - minY, WithinRel(10.0, 1e-6));

  // A hole makes a second loop, and only the outline is the outer one — the
  // distinction a caller needs to tell an outline from what is missing out
  // of it. `BRepTools::OuterWire` does NOT survive the boolean that makes a
  // cut face (nothing it returns is IsSame with any wire the explorer
  // walks), so this is the largest bounding box instead.
  Document holed;
  holed.AddFeature(
      std::make_unique<BoxFeature>("plate", glm::dvec3(0, 0, 0), 20, 10, 4));
  holed.AddFeature(std::make_unique<CylinderFeature>(
      "bore", glm::dvec3(10, 5, -1), glm::dvec3(0, 0, 1), /*radius=*/2.0,
      /*height=*/6.0));
  holed.AddFeature(std::make_unique<BooleanFeature>(
      "drill", holed.GetFeature(0)->GetId(), holed.GetFeature(1)->GetId(),
      BooleanOp::Subtract));
  REQUIRE(holed.GetBodies().size() == 1);
  auto ring = Measure::CrossSectionRegions(
      holed.GetBodies(), glm::dvec3(0, 0, 2), glm::dvec3(0, 0, 1), true);
  REQUIRE(ring.has_value());
  REQUIRE(ring->size() == 1);
  REQUIRE((*ring)[0].loops.size() == 2);
  int outer = 0, arcs = 0;
  for (const Measure::SectionLoop& loop : (*ring)[0].loops) {
    if (loop.outer)
      outer++;
    for (const Measure::SectionSegment& seg : loop.segments)
      if (seg.kind == "arc") {
        arcs++;
        CHECK_THAT(seg.radius, WithinRel(2.0, 1e-6)); // the bore, by radius
      }
  }
  CHECK(outer == 1);
  CHECK(arcs >= 1);
}

TEST_CASE("Comparing two sets without the overlap measures everything else",
          "[measure][compare]") {
  // The overlap metrics cost three OCC booleans, and on a part carrying
  // toroidal fillets that is SECONDS — 13.2 s for one brace of the smart
  // speaker against 0.03 s for a tube with none. A caller reading
  // volume_ratio was paying for four metrics it never read
  // (docs/inspect/README.md#comparing-against-a-reference).
  CADShape a = CADKernel::Instance().CreateBox(40.0, 30.0, 20.0);
  CADShape b = CADKernel::Instance().CreateBox(40.0, 30.0, 22.0);
  REQUIRE(a.IsValid());
  REQUIRE(b.IsValid());
  std::vector<Body> setA(1), setB(1);
  setA[0].shape = a;
  setB[0].shape = b;

  const auto full = Measure::CompareBodySets(setA, glm::dmat4(1.0), setB,
                                             glm::dmat4(1.0), nullptr, nullptr,
                                             /*overlap=*/true);
  const auto cheap =
      Measure::CompareBodySets(setA, glm::dmat4(1.0), setB, glm::dmat4(1.0),
                               nullptr, nullptr, /*overlap=*/false);
  REQUIRE(full.has_value());
  REQUIRE(cheap.has_value());

  // Everything measured off the two shapes agrees between the modes.
  CHECK(cheap->hasOverlap == false);
  CHECK(full->hasOverlap == true);
  CHECK_THAT(cheap->volumeA, WithinRel(full->volumeA, 1e-9));
  CHECK_THAT(cheap->volumeB, WithinRel(full->volumeB, 1e-9));
  CHECK_THAT(cheap->surfaceA, WithinRel(full->surfaceA, 1e-9));
  CHECK(cheap->facesA == full->facesA);
  CHECK(cheap->edgesB == full->edgesB);
  CHECK_THAT(cheap->comB.z, WithinAbs(full->comB.z, 1e-9));

  // The overlap really was computed in one and not the other — and the cheap
  // one says so rather than leaving a zero that reads as "no overlap at all".
  CHECK(full->common > 0.0);
  CHECK(cheap->common == 0.0);
  CHECK(cheap->hasOverlap == false);
}

namespace {
// The planar face of `shape` whose centre of mass is at height z.
TopoDS_Face PlanarFaceAtZ(const TopoDS_Shape& shape, double z) {
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
    const TopoDS_Face f = TopoDS::Face(ex.Current());
    if (BRepAdaptor_Surface(f).GetType() != GeomAbs_Plane)
      continue;
    GProp_GProps props;
    BRepGProp::SurfaceProperties(f, props);
    if (std::abs(props.CentreOfMass().Z() - z) < 1e-9)
      return f;
  }
  return {};
}

bool OnFace(const TopoDS_Face& face, const glm::dvec3& p) {
  BRepClass_FaceClassifier c(face, gp_Pnt(p.x, p.y, p.z), 1e-7);
  return c.State() == TopAbs_IN;
}

double PolygonDistance(const std::vector<glm::dvec2>& poly, glm::dvec2 p) {
  double best = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < poly.size(); i++) {
    const glm::dvec2 a = poly[i], b = poly[(i + 1) % poly.size()];
    const double t =
        std::clamp(glm::dot(p - a, b - a) / glm::dot(b - a, b - a), 0.0, 1.0);
    best = std::min(best, glm::length(p - (a + t * (b - a))));
  }
  return best;
}
} // namespace

TEST_CASE("A face's inside point is on the face, and its inset is its "
          "distance to the boundary",
          "[measure][list_elements]") {
  // An annulus: its centroid is the centre of its hole, off the face.
  SECTION("annulus") {
    const TopoDS_Shape outer = BRepPrimAPI_MakeCylinder(10.0, 2.0).Shape();
    const TopoDS_Shape inner = BRepPrimAPI_MakeCylinder(4.0, 2.0).Shape();
    const TopoDS_Shape ring = BRepAlgoAPI_Cut(outer, inner).Shape();
    const TopoDS_Face top = PlanarFaceAtZ(ring, 2.0);
    REQUIRE_FALSE(top.IsNull());
    const auto in = Measure::FaceInsetOf(top);
    REQUIRE(in.has_value());
    REQUIRE(in->hasInset);
    CHECK(OnFace(top, in->point));
    CHECK_THAT(in->point.z, WithinAbs(2.0, 1e-9));
    const double r = std::hypot(in->point.x, in->point.y);
    // Its true distance to the boundary, the two circles.
    CHECK_THAT(in->inset, WithinAbs(std::min(10.0 - r, r - 4.0), 1e-6));
    // ...and near the best there is, the mid-radius (3 mm).
    CHECK(in->inset > 2.9);
  }
  // An L: its centroid lies in the notch's corner region, which is off it.
  SECTION("L") {
    const std::vector<glm::dvec2> poly{{0, 0}, {20, 0}, {20, 6},
                                       {6, 6}, {6, 20}, {0, 20}};
    BRepBuilderAPI_MakePolygon mp;
    for (const glm::dvec2& q : poly)
      mp.Add(gp_Pnt(q.x, q.y, 0.0));
    mp.Close();
    const TopoDS_Face face = BRepBuilderAPI_MakeFace(mp.Wire(), true).Face();
    const auto in = Measure::FaceInsetOf(face);
    REQUIRE(in.has_value());
    REQUIRE(in->hasInset);
    CHECK(OnFace(face, in->point));
    CHECK_THAT(
        in->inset,
        WithinAbs(PolygonDistance(poly, {in->point.x, in->point.y}), 1e-6));
    CHECK(in->inset > 2.9); // the arms are 6 wide: 3 is the most there is
  }
}

namespace {
// Each edge of `shape` with its two faces, and whether EdgeIsSmooth says so.
struct EdgeVerdict {
  bool smooth;
  bool bothPlanar;
};
std::vector<EdgeVerdict> Verdicts(const TopoDS_Shape& shape) {
  TopTools_IndexedDataMapOfShapeListOfShape parents;
  TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, parents);
  std::vector<EdgeVerdict> out;
  for (int i = 1; i <= parents.Extent(); i++) {
    std::vector<TopoDS_Face> faces;
    for (const TopoDS_Shape& f : parents(i))
      if (std::none_of(faces.begin(), faces.end(),
                       [&](const TopoDS_Face& g) { return g.IsSame(f); }))
        faces.push_back(TopoDS::Face(f));
    if (faces.size() != 2)
      continue;
    const bool planar =
        BRepAdaptor_Surface(faces[0]).GetType() == GeomAbs_Plane &&
        BRepAdaptor_Surface(faces[1]).GetType() == GeomAbs_Plane;
    out.push_back({Measure::EdgeIsSmooth(TopoDS::Edge(parents.FindKey(i)),
                                         faces[0], faces[1]),
                   planar});
  }
  return out;
}
} // namespace

TEST_CASE("An edge is smooth where its faces meet tangentially",
          "[measure][list_elements]") {
  const TopoDS_Shape box = BRepPrimAPI_MakeBox(10.0, 10.0, 10.0).Shape();
  SECTION("a box rounded on every edge: every edge is a blend's, smooth") {
    BRepFilletAPI_MakeFillet fillet(box);
    TopTools_IndexedMapOfShape edges;
    TopExp::MapShapes(box, TopAbs_EDGE, edges);
    for (int i = 1; i <= edges.Extent(); i++)
      fillet.Add(1.0, TopoDS::Edge(edges(i)));
    const TopoDS_Shape rounded = fillet.Shape();
    const auto v = Verdicts(rounded);
    REQUIRE(v.size() > 12);
    for (const EdgeVerdict& e : v)
      CHECK(e.smooth);
  }
  SECTION("a box rounded on its four upright edges") {
    BRepFilletAPI_MakeFillet fillet(box);
    TopTools_IndexedMapOfShape edges;
    TopExp::MapShapes(box, TopAbs_EDGE, edges);
    int added = 0;
    for (int i = 1; i <= edges.Extent(); i++) {
      BRepAdaptor_Curve c(TopoDS::Edge(edges(i)));
      const gp_Pnt a = c.Value(c.FirstParameter()),
                   b = c.Value(c.LastParameter());
      if (std::abs(a.Z() - b.Z()) > 1.0) {
        fillet.Add(1.0, TopoDS::Edge(edges(i)));
        added++;
      }
    }
    REQUIRE(added == 4);
    const auto v = Verdicts(fillet.Shape());
    int smooth = 0, planarPairs = 0;
    for (const EdgeVerdict& e : v) {
      if (e.bothPlanar) {
        planarPairs++;
        CHECK_FALSE(e.smooth); // a plane meets a plane at a corner
      }
      smooth += e.smooth ? 1 : 0;
    }
    CHECK(planarPairs == 8); // the straight runs round the top and bottom
    // The eight lines where a blend meets a wall; the arcs where it meets
    // the top or the bottom are square, not tangent.
    CHECK(smooth == 8);
  }
}

// A multi-body import names its bodies' faces `<id>/b<k>/face<i>`, every body
// with the same createdBy. ResolveShape stopped at the FIRST body of that
// creator, so no face of the second body could be measured (the SO-101
// assembly STEP: "measure: element did not resolve" on every face but b1's).
TEST_CASE("A face on an import's second body resolves", "[measure]") {
  CADKernel& k = CADKernel::Instance();
  std::vector<Body> bodies(2);
  bodies[0].createdBy = bodies[1].createdBy = 7;
  bodies[0].shape = k.CreateBox(1.0, 1.0, 1.0);
  bodies[1].shape = k.CreateBox(2.0, 3.0, 4.0);
  topo::NamePrimitiveElements(bodies[0].shape, "7/b1", bodies[0].elementMap);
  topo::NamePrimitiveElements(bodies[1].shape, "7/b2", bodies[1].elementMap);
  const auto first = Measure::Describe(bodies, {7, "7/b1/face0"});
  const auto second = Measure::Describe(bodies, {7, "7/b2/face0"});
  REQUIRE(first.has_value());
  REQUIRE(second.has_value());
  // The 2x3x4 box's faces are 6, 8 or 12 mm^2 -- never the unit box's 1.
  CHECK(second->area > 5.0);
  CHECK(!Measure::Describe(bodies, {7, "7/b3/face0"}).has_value());
}

// A point on a B-Rep body says whether it was inside the material
// (docs/inspect/README.md#mesh-bodies): a point buried 4 mm in a block is a
// depth, not "4 mm clear".
TEST_CASE("A point snapped onto a solid says it was inside", "[measure]") {
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("Upright", glm::dvec3(0.0), 20.0,
                                              20.0, 20.0));
  doc.Regenerate();
  REQUIRE(doc.GetBodies().size() == 1);
  glm::dvec3 lo, hi;
  doc.GetBodies()[0].shape.GetBoundingBox(lo, hi, true);
  std::string why;
  const glm::dvec3 inside = lo + glm::dvec3(4.0, 10.0, 10.0);
  const auto in = meshmeasure::SnapPoint(doc.GetBodies(), 0, inside, why);
  REQUIRE(in);
  CHECK(in->inside);
  CHECK_THAT(in->moved, WithinAbs(4.0, 1e-6));
  const glm::dvec3 outside = lo + glm::dvec3(-4.0, 10.0, 10.0);
  const auto out = meshmeasure::SnapPoint(doc.GetBodies(), 0, outside, why);
  REQUIRE(out);
  CHECK_FALSE(out->inside);
  CHECK_THAT(out->moved, WithinAbs(4.0, 1e-6));
  const auto on = meshmeasure::SnapPoint(doc.GetBodies(), 0, lo, why);
  REQUIRE(on);
  CHECK_FALSE(on->inside);
}

TEST_CASE("A clash in two pieces apart names each piece where it is",
          "[measure]") {
  // A U (two posts on a base) and a bar through both posts' tops: two
  // overlaps 100 apart. The centroid of both sits between them, in the
  // air; each site is inside its own.
  const TopoDS_Shape u =
      BRepAlgoAPI_Fuse(
          BRepAlgoAPI_Fuse(
              BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 0), 110, 10, 10).Shape(),
              BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 0), 10, 10, 50).Shape())
              .Shape(),
          BRepPrimAPI_MakeBox(gp_Pnt(100, 0, 0), 10, 10, 50).Shape())
          .Shape();
  // the bar crosses the left post by 4 x 10 x 4 and the right by 4 x 10 x 2
  const TopoDS_Shape bar =
      BRepAlgoAPI_Fuse(BRepPrimAPI_MakeBox(gp_Pnt(6, 0, 46), 4, 10, 10).Shape(),
                       BRepPrimAPI_MakeBox(gp_Pnt(6, 0, 52), 98, 10, 4).Shape())
          .Shape();
  const TopoDS_Shape bar2 =
      BRepAlgoAPI_Fuse(
          bar, BRepPrimAPI_MakeBox(gp_Pnt(100, 0, 48), 4, 10, 8).Shape())
          .Shape();
  std::vector<Body> a{BodyOf(u, 1)}, b{BodyOf(bar2, 2)};
  const glm::dmat4 I(1.0);
  const auto c = Measure::ContactBetween(a, I, b, I, false);
  REQUIRE(c.has_value());
  REQUIRE(c->overlaps);
  REQUIRE(c->siteCount == 2);
  REQUIRE(c->sites.size() == 2);
  CHECK(c->sites[0].volume >= c->sites[1].volume);
  CHECK_THAT(c->sites[0].volume + c->sites[1].volume,
             WithinRel(c->volume, 1e-6));
  // the overall centroid is between the posts, in neither
  CHECK(c->centroid.x > 20.0);
  CHECK(c->centroid.x < 90.0);
  // each site's centroid lies in a post
  for (const auto& s : c->sites) {
    const bool left = s.centroid.x >= 0.0 && s.centroid.x <= 10.0;
    const bool right = s.centroid.x >= 100.0 && s.centroid.x <= 110.0;
    CHECK((left || right));
    // (a box grown by the shapes' tolerance)
    CHECK(s.lo.x >= -1e-2);
    CHECK(s.hi.z <= 50.0 + 1e-2);
  }
}

// docs/inspect/README.md#how-deep-a-clash-goes
TEST_CASE("A clash's depth is the overlap's thinnest width", "[measure]") {
  const glm::dmat4 I(1.0);
  SECTION("two blocks sunk face to face, turned off the world's axes") {
    // b's -X face is 3 mm inside a's +X face, and offset in Y and Z so the
    // overlap is a 3 x 15 x 12 slab: 3 mm along X is what separates them.
    // Both turned 30 degrees about Z and 20 about Y, so X is no world axis
    // and the direction has to come from the slab's own faces.
    const TopoDS_Shape a =
        BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 0), 20, 20, 20).Shape();
    const TopoDS_Shape b =
        BRepPrimAPI_MakeBox(gp_Pnt(17, 5, 8), 20, 20, 20).Shape();
    const glm::dmat4 turn =
        glm::rotate(glm::rotate(I, glm::radians(30.0), glm::dvec3(0, 0, 1)),
                    glm::radians(20.0), glm::dvec3(0, 1, 0));
    std::vector<Body> ba{BodyOf(a, 1)}, bb{BodyOf(b, 2)};
    const auto c = Measure::ContactBetween(ba, turn, bb, turn, false, true);
    REQUIRE(c.has_value());
    REQUIRE(c->overlaps);
    CHECK_THAT(c->volume, WithinRel(3.0 * 15.0 * 12.0, 1e-6));
    REQUIRE(c->depthKnown);
    CHECK_THAT(c->depth, WithinAbs(3.0, 1e-6));
    const glm::dvec3 x = glm::dvec3(turn * glm::dvec4(1, 0, 0, 0));
    CHECK_THAT(std::abs(glm::dot(c->depthDir, x)), WithinAbs(1.0, 1e-9));
    REQUIRE(c->sites.size() == 1);
    CHECK_THAT(c->sites[0].depth, WithinAbs(3.0, 1e-6));
    // Not asked, not weighed: what a motion study's check calls.
    const auto plain = Measure::ContactBetween(ba, turn, bb, turn, false);
    REQUIRE(plain.has_value());
    CHECK_FALSE(plain->depthKnown);
    CHECK(plain->sites[0].depth == 0.0);
  }
  SECTION("an edge of a block turned 45 degrees, pressed 2 mm into a face") {
    // The overlap is a prism on a right triangle: 2 deep along X, 4 wide
    // in Y, its legs 2.83 apart from the far corner. Pushing b back 2 mm
    // along X frees it, and nothing thinner is there.
    const TopoDS_Shape a =
        BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 0), 20, 20, 20).Shape();
    const TopoDS_Shape cube =
        BRepPrimAPI_MakeBox(gp_Pnt(-5, -5, 0), 10, 10, 20).Shape();
    // the cube's edge at (5, 5) turned onto +X: it sits at x = 5 * sqrt 2
    const glm::dmat4 xb =
        glm::translate(I, glm::dvec3(18.0 + 5.0 * std::sqrt(2.0), 10.0, 0.0)) *
        glm::rotate(I, glm::radians(135.0), glm::dvec3(0, 0, 1));
    std::vector<Body> ba{BodyOf(a, 1)}, bb{BodyOf(cube, 2)};
    const auto c = Measure::ContactBetween(ba, I, bb, xb, false, true);
    REQUIRE(c.has_value());
    REQUIRE(c->overlaps);
    CHECK_THAT(c->volume, WithinRel(0.5 * 4.0 * 2.0 * 20.0, 1e-6));
    REQUIRE(c->depthKnown);
    CHECK_THAT(c->depth, WithinAbs(2.0, 1e-6));
    CHECK_THAT(std::abs(c->depthDir.x), WithinAbs(1.0, 1e-9));
  }
  SECTION("a pin through a plate reads the plate, not the way out") {
    // A pin 10 across through a plate 4 thick: the overlap is a disc 4
    // thick, and that is its depth -- what would have to be cut away. No
    // shift of 4 frees a pin through a plate; the depth says how deep the
    // material meets, not how far to move (depth_basis).
    const TopoDS_Shape plate =
        BRepPrimAPI_MakeBox(gp_Pnt(-15, -15, 0), 30, 30, 4).Shape();
    const TopoDS_Shape pin =
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -20), gp::DZ()), 5, 40)
            .Shape();
    std::vector<Body> ba{BodyOf(plate, 1)}, bb{BodyOf(pin, 2)};
    const auto c = Measure::ContactBetween(ba, I, bb, I, false, true);
    REQUIRE(c.has_value());
    REQUIRE(c->depthKnown);
    CHECK_THAT(c->depth, WithinAbs(4.0, 1e-6));
    CHECK_THAT(std::abs(c->depthDir.z), WithinAbs(1.0, 1e-9));
    // and a round piece on its own reads its diameter across
    const auto w = Measure::ThinnestWidth(
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 0), gp::DZ()), 5, 40)
            .Shape());
    REQUIRE(w.has_value());
    CHECK_THAT(w->width, WithinAbs(10.0, 1e-6));
  }
}

// docs/inspect/README.md#how-far-it-has-to-move: the answer applied. A's
// move frees the pair, and 0.95 of it does not.
namespace {
void CheckSeparationFrees(const std::vector<Body>& a, const glm::dmat4& xa,
                          const std::vector<Body>& b, const glm::dmat4& xb,
                          const Measure::SetContact::Separation& s) {
  REQUIRE(s.state == Measure::SetContact::Separation::State::Free);
  const auto at = [&](double f) {
    const glm::dmat4 moved =
        glm::translate(glm::dmat4(1.0), f * s.distance * s.direction) * xa;
    const auto c = Measure::ContactBetween(a, moved, b, xb, false);
    REQUIRE(c.has_value());
    return c->volume;
  };
  CHECK(at(1.0) <= 1e-9);
  CHECK(at(0.95) > 1e-6);
}
} // namespace

TEST_CASE("A clash's separating translation is the move that frees it",
          "[measure]") {
  using State = Measure::SetContact::Separation::State;
  const glm::dmat4 I(1.0);
  SECTION("two blocks sunk face to face: the width, and exact") {
    const TopoDS_Shape a =
        BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 0), 20, 20, 20).Shape();
    const TopoDS_Shape b =
        BRepPrimAPI_MakeBox(gp_Pnt(17, 5, 8), 20, 20, 20).Shape();
    const glm::dmat4 turn =
        glm::rotate(glm::rotate(I, glm::radians(30.0), glm::dvec3(0, 0, 1)),
                    glm::radians(20.0), glm::dvec3(0, 1, 0));
    std::vector<Body> ba{BodyOf(a, 1)}, bb{BodyOf(b, 2)};
    const auto c =
        Measure::ContactBetween(ba, turn, bb, turn, false, true, true);
    REQUIRE(c.has_value());
    REQUIRE(c->separation.has_value());
    const auto& s = *c->separation;
    CHECK_THAT(s.distance, WithinAbs(c->depth, 0.01));
    CHECK_THAT(s.distance, WithinAbs(3.0, 0.01));
    // a moves back out along -X (the turned X)
    const glm::dvec3 x = glm::dvec3(turn * glm::dvec4(1, 0, 0, 0));
    CHECK(glm::dot(s.direction, x) < -0.999);
    CHECK(s.exact);
    CHECK_THAT(s.lower, WithinAbs(3.0, 1e-3));
    CheckSeparationFrees(ba, turn, bb, turn, s);
    // Not asked, not computed.
    CHECK_FALSE(
        Measure::ContactBetween(ba, turn, bb, turn, false, true)->separation);
  }
  // A pin 8 across, 40 long, through a plate 5 thick: out along its axis
  // (its foot 10 under the plate, so 15 up), or sideways off the plate's
  // edge, whichever is less. The overlap's width is the plate's 5, which
  // frees nothing.
  const TopoDS_Shape plate =
      BRepPrimAPI_MakeBox(gp_Pnt(-50, -50, 0), 100, 100, 5).Shape();
  const TopoDS_Shape pin =
      BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -10), gp::DZ()), 4, 40)
          .Shape();
  std::vector<Body> bPlate{BodyOf(plate, 1)}, bPin{BodyOf(pin, 2)};
  SECTION("a pin through the middle of a plate comes out along its axis") {
    const auto c =
        Measure::ContactBetween(bPin, I, bPlate, I, false, true, true);
    REQUIRE(c.has_value());
    CHECK_THAT(c->depth, WithinAbs(5.0, 1e-6));
    REQUIRE(c->separation.has_value());
    const auto& s = *c->separation;
    CHECK_THAT(s.distance, WithinAbs(15.0, 0.02));
    CHECK(s.direction.z > 0.999);
    CHECK_FALSE(s.exact); // 15 is found, not proven least
    CHECK(s.lower <= 15.0);
    CHECK(s.lower >= 5.0 - 1e-3);
    CheckSeparationFrees(bPin, I, bPlate, I, s);
  }
  SECTION("a pin near the plate's edge comes out sideways") {
    // its axis 45 from the middle: 9 to the edge (50 - 41)
    const glm::dmat4 at = glm::translate(I, glm::dvec3(45, 0, 0));
    const auto c =
        Measure::ContactBetween(bPin, at, bPlate, I, false, true, true);
    REQUIRE(c.has_value());
    REQUIRE(c->separation.has_value());
    const auto& s = *c->separation;
    CHECK_THAT(s.distance, WithinAbs(9.0, 0.02));
    CHECK(s.direction.x > 0.999);
    CheckSeparationFrees(bPin, at, bPlate, I, s);
  }
  SECTION("a shaft into a closed body comes out the way it went in") {
    // A damper body: a closed tube 40 across, its bore 20 across, 10-thick
    // ends; the shaft (8 across) runs through the top end into the bore,
    // its foot 15 under the top. Sideways it would leave the end at 24,
    // but its foot drives into the tube's wall on the way: only the pull
    // out frees it.
    const TopoDS_Shape outer =
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 0), gp::DZ()), 20, 100)
            .Shape();
    const TopoDS_Shape bore =
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 10), gp::DZ()), 10, 80)
            .Shape();
    const TopoDS_Shape body = BRepAlgoAPI_Cut(outer, bore).Shape();
    const TopoDS_Shape shaft =
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 85), gp::DZ()), 4, 100)
            .Shape();
    std::vector<Body> bBody{BodyOf(body, 1)}, bShaft{BodyOf(shaft, 2)};
    const auto c =
        Measure::ContactBetween(bShaft, I, bBody, I, false, true, true);
    REQUIRE(c.has_value());
    CHECK_THAT(c->depth, WithinAbs(8.0, 1e-6)); // the diameter, not the way out
    REQUIRE(c->separation.has_value());
    const auto& s = *c->separation;
    CHECK_THAT(s.distance, WithinAbs(15.0, 0.02));
    CHECK(s.direction.z > 0.999);
    CheckSeparationFrees(bShaft, I, bBody, I, s);
  }
  SECTION("a block pressed into every wall of a closed cavity is captive") {
    // A box 60 on a side with a cavity 40 on a side, and a block 44 on a
    // side in it: 2 into each wall. Every straight move drives it deeper
    // into the wall ahead before it could come out through it.
    const TopoDS_Shape box =
        BRepAlgoAPI_Cut(
            BRepPrimAPI_MakeBox(gp_Pnt(-30, -30, -30), 60, 60, 60).Shape(),
            BRepPrimAPI_MakeBox(gp_Pnt(-20, -20, -20), 40, 40, 40).Shape())
            .Shape();
    const TopoDS_Shape block =
        BRepPrimAPI_MakeBox(gp_Pnt(-22, -22, -22), 44, 44, 44).Shape();
    std::vector<Body> bBox{BodyOf(box, 1)}, bBlock{BodyOf(block, 2)};
    const auto c =
        Measure::ContactBetween(bBlock, I, bBox, I, false, true, true);
    REQUIRE(c.has_value());
    REQUIRE(c->separation.has_value());
    CHECK(c->separation->state == State::Captive);
    CHECK(c->separation->directions >= 6);
  }
}

TEST_CASE("check_geometry reports loose tolerances, failing validity",
          "[measure]") {
  const CADShape clean(BRepPrimAPI_MakeBox(10.0, 10.0, 10.0).Shape());
  const Measure::GeometryChecks watch{.tolerances = true};
  const auto cleanRep = Measure::CheckGeometry(clean, watch);
  CHECK(cleanRep.valid);
  CHECK(cleanRep.maxToleranceMm <= 1e-5);
  CHECK(cleanRep.loose.empty());

  // Set one vertex's tolerance past the opposite face/edge (10 mm away):
  // reported in `loose`, and the body is not valid.
  BRepBuilderAPI_Copy copy(clean.GetShape(), true, false);
  TopoDS_Shape looseShape = copy.Shape();
  BRep_Builder bb;
  bool updated = false;
  for (TopExp_Explorer ex(looseShape, TopAbs_VERTEX); ex.More(); ex.Next()) {
    const TopoDS_Vertex& v = TopoDS::Vertex(ex.Current());
    const gp_Pnt p = BRep_Tool::Pnt(v);
    if (p.Distance(gp_Pnt(0, 0, 0)) < 1e-6) {
      bb.UpdateVertex(v, 10.5);
      updated = true;
      break;
    }
  }
  REQUIRE(updated);
  const auto looseRep = Measure::CheckGeometry(CADShape(looseShape), watch);
  CHECK_FALSE(looseRep.valid);
  CHECK_THAT(looseRep.maxToleranceMm, WithinAbs(10.5, 1e-6));
  REQUIRE(looseRep.loose.size() == 1);
  CHECK(looseRep.loose[0].kind == "vertex");
  CHECK_THAT(looseRep.loose[0].toleranceMm, WithinAbs(10.5, 1e-6));
  REQUIRE(looseRep.loose[0].vertexMm.has_value());
  CHECK(looseRep.loose[0].reason.find("which it does not bound") !=
        std::string::npos);
  CHECK_THAT(looseRep.loose[0].reachMm, WithinAbs(10.0, 1e-9));

  // What a regeneration asks: validity only, no tolerance watch.
  const auto plainRep = Measure::CheckGeometry(CADShape(looseShape));
  CHECK(plainRep.valid);
  CHECK(plainRep.loose.empty());
  CHECK(plainRep.maxToleranceMm == 0.0);
}

// The tolerance watch rules a pair out by boxes round pieces of each curve
// and surface (a B-spline cut to the piece and boxed by its poles) before it
// asks the exact distance; a box that did not hold its piece would drop a
// loose entry. A B-spline tube with a 1 mm wall: its outer top rim, loose
// by just over the wall, reaches the inner wall; by just under, nothing.
TEST_CASE("the tolerance watch finds a loose edge across a B-spline wall, "
          "and no further",
          "[measure]") {
  const TopoDS_Shape tube =
      BRepAlgoAPI_Cut(BRepPrimAPI_MakeCylinder(5.0, 10.0).Shape(),
                      BRepPrimAPI_MakeCylinder(4.0, 10.0).Shape())
          .Shape();
  const auto looseBy = [&](double tol) {
    BRepBuilderAPI_NurbsConvert nurbs(tube, true);
    const TopoDS_Shape s = nurbs.Shape();
    BRep_Builder bb;
    bool set = false;
    for (TopExp_Explorer ex(s, TopAbs_EDGE); ex.More() && !set; ex.Next()) {
      const TopoDS_Edge& e = TopoDS::Edge(ex.Current());
      Bnd_Box box;
      BRepBndLib::Add(e, box, false);
      double x0, y0, z0, x1, y1, z1;
      box.Get(x0, y0, z0, x1, y1, z1);
      if (z0 > 9.9 && x1 - x0 > 9.9) { // the outer rim at the top
        bb.UpdateEdge(e, tol);
        for (TopExp_Explorer v(e, TopAbs_VERTEX); v.More(); v.Next())
          bb.UpdateVertex(TopoDS::Vertex(v.Current()), tol);
        set = true;
      }
    }
    REQUIRE(set);
    const Measure::GeometryChecks watch{.tolerances = true};
    return Measure::CheckGeometry(CADShape(s), watch).loose;
  };
  CHECK_FALSE(looseBy(1.05).empty());
  CHECK(looseBy(0.95).empty());
}

TEST_CASE("A single solid whose shell crosses itself fails deep "
          "check_geometry while passing the plain check",
          "[measure]") {
  // ONE solid, ONE shell, as a sweep builds it: a 5 mm round bar swept
  // along a path that turns 90 degrees at a sharp corner. On the inside of
  // the bend the two legs' walls run through each other; every face and
  // edge is well formed and every edge shared by two faces, so BRepCheck
  // passes it, and only the self-interference test sees the walls cross.
  BRepBuilderAPI_MakePolygon path(gp_Pnt(0, 0, 0), gp_Pnt(0, 0, 20),
                                  gp_Pnt(20, 0, 20));
  const TopoDS_Edge rim = BRepBuilderAPI_MakeEdge(
      gp_Circ(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 5.0));
  const TopoDS_Face section =
      BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(rim).Wire());
  const TopoDS_Shape solid =
      BRepOffsetAPI_MakePipe(path.Wire(), section).Shape();
  int solids = 0, shells = 0;
  for (TopExp_Explorer e(solid, TopAbs_SOLID); e.More(); e.Next())
    solids++;
  for (TopExp_Explorer e(solid, TopAbs_SHELL); e.More(); e.Next())
    shells++;
  REQUIRE(solids == 1);
  REQUIRE(shells == 1);

  const CADShape crossingShape(solid);
  const auto plain = Measure::CheckGeometry(crossingShape);
  CAPTURE(plain.reasons);
  CHECK(plain.valid);
  CHECK_FALSE(plain.deep.has_value());

  const auto deep = Measure::CheckGeometry(crossingShape, {.deep = true});
  CAPTURE(deep.reasons);
  CHECK_FALSE(deep.valid);
  REQUIRE(deep.deep.has_value());
  CHECK(deep.deep->checked);
  CHECK(std::find(deep.deep->reasons.begin(), deep.deep->reasons.end(),
                  "self-intersecting shape") != deep.deep->reasons.end());

  // A budget the analyzer outruns -- above zero, so the check starts and
  // its deadline ends it -- says it did not check, and why.
  const auto overBudget = Measure::CheckGeometry(
      crossingShape, {.deep = true, .deepBudgetS = 1e-9});
  REQUIRE(overBudget.deep.has_value());
  CHECK_FALSE(overBudget.deep->checked);
  REQUIRE_FALSE(overBudget.deep->reasons.empty());
  CHECK(overBudget.deep->reasons[0].find("budget") != std::string::npos);

  const CADShape clean(BRepPrimAPI_MakeBox(10.0, 10.0, 10.0).Shape());
  const auto cleanDeep = Measure::CheckGeometry(clean, {.deep = true});
  CHECK(cleanDeep.valid);
  REQUIRE(cleanDeep.deep.has_value());
  CHECK(cleanDeep.deep->checked);
  CHECK(cleanDeep.deep->reasons.empty());
}

TEST_CASE("EdgeToleranceAt and MinCurvatureRadiusAt measure edge tolerance "
          "and face curvature",
          "[measure]") {
  Body boxBody;
  boxBody.shape = CADShape(BRepPrimAPI_MakeBox(10.0, 10.0, 10.0).Shape());
  const auto tol = Measure::EdgeToleranceAt(boxBody, 0);
  REQUIRE(tol.has_value());
  CHECK(*tol > 0.0);
  CHECK(*tol < 1e-4);
  CHECK_FALSE(Measure::MinCurvatureRadiusAt(boxBody, 0).has_value());

  Body cylBody;
  cylBody.shape = CADShape(BRepPrimAPI_MakeCylinder(5.0, 10.0).Shape());
  bool foundCyl = false;
  int fIdx = 0;
  for (TopExp_Explorer f(cylBody.shape.GetShape(), TopAbs_FACE); f.More();
       f.Next(), fIdx++) {
    const auto fi = Measure::DescribeFaceAt(cylBody, fIdx);
    REQUIRE(fi.has_value());
    const auto r = Measure::MinCurvatureRadiusAt(cylBody, fIdx);
    if (fi->kind == "cylinder") {
      REQUIRE(r.has_value());
      CHECK_THAT(*r, WithinRel(5.0, 1e-6));
      foundCyl = true;
    } else {
      CHECK_FALSE(r.has_value());
    }
  }
  CHECK(foundCyl);
}

namespace {

// The signed least radius of each curved face of `shape`, in explorer order.
std::vector<double> SignedRadii(const TopoDS_Shape& shape) {
  Body body;
  body.shape = CADShape(shape);
  std::vector<double> out;
  int i = 0;
  for (TopExp_Explorer f(shape, TopAbs_FACE); f.More(); f.Next(), i++)
    if (const auto r = Measure::SignedMinCurvatureRadiusAt(body, i))
      out.push_back(*r);
  return out;
}

} // namespace

TEST_CASE("SignedMinCurvatureRadiusAt tells a bulge from a hollow on "
          "cylinders, spheres, tori and B-splines",
          "[measure]") {
  // Bulging out of the solid: positive.
  const auto shaft = SignedRadii(BRepPrimAPI_MakeCylinder(5.0, 10.0).Shape());
  REQUIRE(shaft.size() == 1);
  CHECK_THAT(shaft[0], WithinRel(5.0, 1e-6));
  const auto ball = SignedRadii(BRepPrimAPI_MakeSphere(7.0).Shape());
  REQUIRE(ball.size() == 1);
  CHECK_THAT(ball[0], WithinRel(7.0, 1e-6));
  // A torus's tightest turn is its tube's, out of the solid everywhere.
  const auto ring = SignedRadii(BRepPrimAPI_MakeTorus(20.0, 5.0).Shape());
  REQUIRE(ring.size() == 1);
  CHECK_THAT(ring[0], WithinRel(5.0, 1e-6));

  // Hollowed into the solid: negative.
  const TopoDS_Shape block =
      BRepPrimAPI_MakeBox(gp_Pnt(-10, -10, 0), 20.0, 20.0, 10.0).Shape();
  const TopoDS_Shape bore =
      BRepAlgoAPI_Cut(block, BRepPrimAPI_MakeCylinder(3.0, 10.0).Shape())
          .Shape();
  const auto hole = SignedRadii(bore);
  REQUIRE(hole.size() == 1);
  CHECK_THAT(hole[0], WithinRel(-3.0, 1e-6));
  const TopoDS_Shape cup =
      BRepAlgoAPI_Cut(block,
                      BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, 10), 6.0).Shape())
          .Shape();
  const auto dish = SignedRadii(cup);
  REQUIRE(dish.size() == 1);
  CHECK_THAT(dish[0], WithinRel(-6.0, 1e-6));

  // The same faces as B-spline surfaces: sampled, not read off the type.
  const auto nurbs = [](const TopoDS_Shape& s) {
    return SignedRadii(BRepBuilderAPI_NurbsConvert(s, true).Shape());
  };
  const auto shaftBs = nurbs(BRepPrimAPI_MakeCylinder(5.0, 10.0).Shape());
  REQUIRE_FALSE(shaftBs.empty());
  for (const double r : shaftBs)
    CHECK_THAT(r, WithinRel(5.0, 1e-4));
  const auto holeBs = nurbs(bore);
  REQUIRE_FALSE(holeBs.empty());
  for (const double r : holeBs)
    CHECK_THAT(r, WithinRel(-3.0, 1e-4));
  const auto ringBs = nurbs(BRepPrimAPI_MakeTorus(20.0, 5.0).Shape());
  REQUIRE_FALSE(ringBs.empty());
  for (const double r : ringBs)
    CHECK_THAT(r, WithinRel(5.0, 1e-4));
}
namespace {
// A 10 x 10 x `thick` plate with its corner vertex at the origin given a
// tolerance of `tol`: the face `thick` above it is one it does not bound.
TopoDS_Shape PlateWithLooseCorner(double thick, double tol) {
  BRepBuilderAPI_Copy copy(BRepPrimAPI_MakeBox(10.0, 10.0, thick).Shape(), true,
                           false);
  TopoDS_Shape s = copy.Shape();
  BRep_Builder bb;
  for (TopExp_Explorer ex(s, TopAbs_VERTEX); ex.More(); ex.Next()) {
    const TopoDS_Vertex& v = TopoDS::Vertex(ex.Current());
    if (BRep_Tool::Pnt(v).Distance(gp_Pnt(0, 0, 0)) < 1e-9)
      bb.UpdateVertex(v, tol);
  }
  return s;
}
} // namespace

// Every loose entry fails `valid` (docs/inspect/README.md#geometry-checks):
// in the corpus record, every body with one failed the deep check too. A
// tolerance that reaches nothing it does not bound, however wide, does not.
TEST_CASE("a loose entry fails validity at any width; a wide tolerance that "
          "reaches nothing does not",
          "[measure]") {
  const Measure::GeometryChecks watch{.tolerances = true};
  // The plate is 0.05 mm thick: its corner reaches the face above at any
  // tolerance past 0.05 mm, and reach_mm says how far that face is.
  const auto onThin = [&](double tol) {
    return Measure::CheckGeometry(CADShape(PlateWithLooseCorner(0.05, tol)),
                                  watch);
  };
  for (const double tol : {0.0501, 0.1, 1.0}) {
    INFO(tol);
    const auto r = onThin(tol);
    REQUIRE(r.loose.size() == 1);
    CHECK_THAT(r.loose[0].reachMm, WithinAbs(0.05, 1e-9));
    CHECK_FALSE(r.valid);
    REQUIRE(r.reasons.size() == 1);
    CHECK(r.reasons[0].find("reaches a face it does not bound") !=
          std::string::npos);
  }
  // Just short of the face: no entry, valid.
  const auto under = onThin(0.0499);
  CHECK(under.loose.empty());
  CHECK(under.valid);

  // 0.05 mm on a 1 mm plate reaches nothing: no entry, valid.
  const auto clear =
      Measure::CheckGeometry(CADShape(PlateWithLooseCorner(1.0, 0.05)), watch);
  CHECK(clear.loose.empty());
  CHECK(clear.valid);
  CHECK_THAT(clear.maxToleranceMm, WithinAbs(0.05, 1e-12));

  // The check a regeneration runs (no tolerance watch) still passes it.
  CHECK(
      Measure::CheckGeometry(CADShape(PlateWithLooseCorner(0.05, 1.0))).valid);
}

TEST_CASE("the tolerance watch's floor sits just over a STEP writer's 1e-5 mm",
          "[measure]") {
  const Measure::GeometryChecks watch{.tolerances = true};
  // A plate thinner than the tolerances, so either one reaches the face
  // above: only the floor decides.
  const auto loose = [&](double tol) {
    return Measure::CheckGeometry(CADShape(PlateWithLooseCorner(1e-6, tol)),
                                  watch)
        .loose;
  };
  CHECK(loose(1.0000001e-5).empty());
  CHECK(loose(Measure::kLooseWatchFloorMm).empty());
  CHECK(loose(Measure::kLooseWatchFloorMm * 1.01).size() == 1);
}

namespace {
// A 10 x 10 x 5 box whose corner vertex at the origin is moved `gap` out
// along -X, away from the curves that end there, with a tolerance just
// over it to close the gap: a real gap, reaching no face it does not bound.
CADShape BoxWithGap(double gap) {
  BRepBuilderAPI_Copy copy(BRepPrimAPI_MakeBox(10.0, 10.0, 5.0).Shape(), true,
                           false);
  TopoDS_Shape s = copy.Shape();
  BRep_Builder bb;
  for (TopExp_Explorer ex(s, TopAbs_VERTEX); ex.More(); ex.Next()) {
    const TopoDS_Vertex& v = TopoDS::Vertex(ex.Current());
    if (BRep_Tool::Pnt(v).Distance(gp_Pnt(0, 0, 0)) < 1e-9)
      bb.UpdateVertex(v, gp_Pnt(-gap, 0, 0), gap * 1.001);
  }
  return CADShape(s);
}
} // namespace

TEST_CASE("a regeneration warns when a feature leaves a real gap past "
          "kGrowthWarnMm and kGrowthWarnFactor times its inputs' tolerance",
          "[measure]") {
  using Measure::kGrowthWarnMm;
  const CADShape clean(BRepPrimAPI_MakeBox(10.0, 10.0, 5.0).Shape());
  CHECK_THAT(Measure::RealGapMm(BoxWithGap(0.3)), WithinAbs(0.3, 1e-6));
  CHECK(Measure::RealGapMm(clean) < 1e-6);
  // From a clean input (Confusion): the gap's width decides.
  const std::string warned =
      Measure::ToleranceGrowth({clean}, {BoxWithGap(kGrowthWarnMm * 1.01)});
  CHECK(warned.find("close a gap of 0.101 mm") != std::string::npos);
  CHECK(Measure::ToleranceGrowth({clean}, {BoxWithGap(kGrowthWarnMm * 0.99)})
            .empty());
  // From a looser input the factor decides: 0.101 mm is 112 times 9e-4 mm
  // and 92 times 1.1e-3 mm.
  CHECK_FALSE(Measure::ToleranceGrowth({BoxWithGap(9e-4)},
                                       {BoxWithGap(kGrowthWarnMm * 1.01)})
                  .empty());
  CHECK(Measure::ToleranceGrowth({BoxWithGap(1.1e-3)},
                                 {BoxWithGap(kGrowthWarnMm * 1.01)})
            .empty());
  // A tolerance stamped wide over no gap at all: nothing to warn of.
  CHECK(Measure::ToleranceGrowth({clean},
                                 {CADShape(PlateWithLooseCorner(5.0, 1.0))})
            .empty());
  // Nothing consumed (an import, a new body from a sketch): no inputs to
  // have grown from.
  CHECK(Measure::ToleranceGrowth({}, {BoxWithGap(1.0)}).empty());
  // A body the feature did not touch is not its result.
  const CADShape gapped = BoxWithGap(1.0);
  CHECK(Measure::ToleranceGrowth({gapped, clean}, {gapped, BoxWithGap(1e-4)})
            .empty());
}
