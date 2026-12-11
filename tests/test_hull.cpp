// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "cad/CADKernel.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/MeasureContainment.h"
#include "core/features/ConvexHullFeature.h"
#include "core/features/DerivedFeature.h"
#include "core/features/FilletFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/ImportFeature.h"
#include "core/features/SketchFeature.h"
#include "core/mesh/Hull.h"
#include "ui/SketchInteraction.h"

#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepTools.hxx>
#include <TopoDS_Shape.hxx>
#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <set>
#include <string>
#include <vector>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;

namespace {

template <class F> F* Add(Document& doc, std::unique_ptr<F> f) {
  doc.AddFeature(std::move(f));
  return static_cast<F*>(doc.GetFeature(doc.FeatureCount() - 1));
}

const Body* FindHullBody(const Document& doc, uint64_t hullFeatureId) {
  for (const Body& b : doc.GetBodies()) {
    if (b.createdBy == hullFeatureId)
      return &b;
  }
  return nullptr;
}

struct TempBrep {
  std::filesystem::path path;
  TempBrep(const std::string& tag, const TopoDS_Shape& shape)
      : path(std::filesystem::temp_directory_path() /
             ("lobole_test_hull_" + tag + ".brep")) {
    REQUIRE(BRepTools::Write(shape, path.string().c_str()));
  }
  ~TempBrep() {
    std::error_code ec;
    std::filesystem::remove(path, ec);
  }
};

} // namespace

TEST_CASE("hull::Compute3D merges coplanar triangles on a cube with interior "
          "points",
          "[hull]") {
  std::vector<glm::dvec3> pts = {
      {0, 0, 0},
      {10, 0, 0},
      {0, 10, 0},
      {10, 10, 0},
      {0, 0, 10},
      {10, 0, 10},
      {0, 10, 10},
      {10, 10, 10},
      // Coplanar face midpoints and strictly interior points:
      {5, 5, 0},
      {5, 5, 10},
      {5, 0, 5},
      {5, 5, 5},
      {2, 3, 4},
      {7, 8, 9},
      {0, 0, 0}, // duplicate corner
  };
  const auto res = hull::Compute3D(pts);
  REQUIRE(res.has_value());
  CHECK(res->faces.size() == 6);
  CHECK(res->vertices.size() == 8);
  for (const hull::Face& f : res->faces) {
    CHECK(f.loop.size() == 4);
    CHECK(std::abs(glm::length(f.normal) - 1.0) < 1e-12);
  }
}

TEST_CASE("hull::Compute3D refuses degenerate point sets", "[hull]") {
  CHECK_FALSE(hull::Compute3D({}).has_value());
  CHECK_FALSE(hull::Compute3D({{0, 0, 0}, {1, 0, 0}, {0, 1, 0}}).has_value());
  // Coincident:
  CHECK_FALSE(hull::Compute3D({{1, 2, 3}, {1, 2, 3}, {1, 2, 3}, {1, 2, 3}})
                  .has_value());
  // Collinear:
  CHECK_FALSE(hull::Compute3D({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {5, 0, 0}})
                  .has_value());
  // Coplanar:
  CHECK_FALSE(hull::Compute3D(
                  {{0, 0, 5}, {10, 0, 5}, {10, 10, 5}, {0, 10, 5}, {5, 5, 5}})
                  .has_value());
}

TEST_CASE("ConvexHull builds exact cube volume, face names, and refuses "
          "degenerate sources",
          "[hull]") {
  Document doc;
  // Box 1: [0, 5] x [0, 10] x [0, 10], Box 2: [15, 20] x [0, 10] x [0, 10].
  auto* b1 = Add(doc, std::make_unique<BoxFeature>("Left", glm::dvec3{0, 0, 0},
                                                   5, 10, 10));
  auto* b2 = Add(doc, std::make_unique<BoxFeature>(
                          "Right", glm::dvec3{15, 0, 0}, 5, 10, 10));
  auto* hull = Add(
      doc, std::make_unique<ConvexHullFeature>(
               "Envelope", std::vector<uint64_t>{b1->GetId(), b2->GetId()}));
  doc.Regenerate();

  REQUIRE(hull->GetError().empty());
  const Body* hb = FindHullBody(doc, hull->GetId());
  REQUIRE(hb != nullptr);
  CHECK_FALSE(hb->reference);
  CHECK(hb->hullPlanes.size() == 6);
  CHECK(hb->shape.IsValid());
  CHECK_THAT(hb->shape.Volume(), WithinAbs(2000.0, 1e-4));

  // Verify face element names <id>/h<k>:
  std::set<std::string> faceNames;
  for (const auto& [idx, n] : hb->elementMap.names) {
    (void)idx;
    faceNames.insert(n);
  }
  CHECK(faceNames.size() == 6);
  const std::string prefix = std::to_string(hull->GetId()) + "/h";
  for (const std::string& n : faceNames)
    CHECK(n.starts_with(prefix));

  // Reference body flag:
  hull->reference = true;
  doc.Regenerate();
  hb = FindHullBody(doc, hull->GetId());
  REQUIRE(hb != nullptr);
  CHECK(hb->reference);

  // Degenerate sketch only (coplanar points): refused naming source
  // contribution
  Document degen;
  auto* sk =
      Add(degen,
          std::make_unique<SketchFeature>("Flat", SketchPlane{PlaneType::XY}));
  sk->AddEntity(sketch::Point{glm::dvec2{0, 0}});
  sk->AddEntity(sketch::Point{glm::dvec2{10, 0}});
  sk->AddEntity(sketch::Point{glm::dvec2{10, 10}});
  sk->AddEntity(sketch::Point{glm::dvec2{0, 10}});
  auto* badHull =
      Add(degen, std::make_unique<ConvexHullFeature>(
                     "BadHull", std::vector<uint64_t>{sk->GetId()}));
  degen.Regenerate();
  CHECK_FALSE(badHull->GetError().empty());
  CHECK_THAT(badHull->GetError(), ContainsSubstring("Flat"));
  CHECK_THAT(badHull->GetError(), ContainsSubstring("4 points"));
  CHECK(FindHullBody(degen, badHull->GetId()) == nullptr);
}

TEST_CASE("ConvexHull mixes sketch points, Frame origins, Derived and "
          "reference bodies",
          "[hull]") {
  // Source part for a Derived body:
  Document src;
  Add(src,
      std::make_unique<BoxFeature>("SrcBox", glm::dvec3{0, 0, 0}, 10, 10, 10));
  src.Regenerate();

  Document doc;
  auto* refBox = Add(doc, std::make_unique<BoxFeature>(
                              "RefBox", glm::dvec3{0, 0, 0}, 10, 10, 10));
  // Frame origin at (0, 0, 20) pulls the apex up to z = 20.
  auto frame = std::make_unique<FrameFeature>("Apex", FrameKind::Explicit);
  frame->origin[0] = 0.0;
  frame->origin[1] = 0.0;
  frame->origin[2] = 20.0;
  auto* apexFrame = Add(doc, std::move(frame));

  // Sketch on Z = 0 with a point at (20, 0) extending X to 20.
  auto* sk = Add(
      doc, std::make_unique<SketchFeature>("Sk", SketchPlane{PlaneType::XY}));
  sk->AddEntity(sketch::Point{glm::dvec2{20, 0}});

  // Derived body snapshot placed in `doc` at (0, 20, 0):
  auto drv = std::make_unique<DerivedFeature>("Copied", 1);
  drv->position = {0, 20, 0};
  REQUIRE(derived::TakeSnapshot(*drv, src, doc).empty());
  auto* drvPtr = Add(doc, std::move(drv));

  auto* hull =
      Add(doc, std::make_unique<ConvexHullFeature>(
                   "MixHull",
                   std::vector<uint64_t>{refBox->GetId(), apexFrame->GetId(),
                                         sk->GetId(), drvPtr->GetId()}));
  doc.Regenerate();
  REQUIRE(hull->GetError().empty());
  const Body* hb = FindHullBody(doc, hull->GetId());
  REQUIRE(hb != nullptr);
  CHECK(hb->shape.IsValid());

  // Make sure every source corner is contained in the hull within tolerance.
  for (const glm::dvec3& p : {
           glm::dvec3{0, 0, 20},
           glm::dvec3{20, 0, 0},
           glm::dvec3{10, 30, 10},
           glm::dvec3{0, 0, 0},
       }) {
    double maxSigned = -1e9;
    for (const auto& hp : hb->hullPlanes) {
      maxSigned = std::max(maxSigned, glm::dot(hp.normal, p) - hp.offset);
    }
    CHECK(maxSigned <= 1e-6);
  }
}

TEST_CASE("ConvexHull of a sphere stays inside true sphere by <= deflection",
          "[hull]") {
  const double radius = 25.0;
  const double defl = 0.25;

  TempBrep tmp("sphere",
               BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, 0), radius).Shape());
  Document doc;
  auto imp = std::make_unique<ImportFeature>("Sphere", tmp.path.string());
  imp->keepOrigin = true;
  auto* sphereFeat = Add(doc, std::move(imp));
  const uint64_t sphereId = sphereFeat->GetId();

  auto hullFeat = std::make_unique<ConvexHullFeature>(
      "SphereHull", std::vector<uint64_t>{sphereId});
  hullFeat->hasDeflection = true;
  hullFeat->deflectionMm = ExprValue(defl);
  auto* hullPtr = Add(doc, std::move(hullFeat));
  doc.Regenerate();

  REQUIRE(hullPtr->GetError().empty());
  const Body* hb = FindHullBody(doc, hullPtr->GetId());
  REQUIRE(hb != nullptr);
  CHECK(hb->shape.IsValid());

  // Every face plane lies at distance [radius - defl - eps, radius + eps]
  // from the origin.
  double minPlaneOffset = 1e9;
  double maxPlaneOffset = -1e9;
  for (const auto& hp : hb->hullPlanes) {
    minPlaneOffset = std::min(minPlaneOffset, hp.offset);
    maxPlaneOffset = std::max(maxPlaneOffset, hp.offset);
  }
  CHECK(maxPlaneOffset <= radius + 1e-5);
  CHECK(minPlaneOffset >= radius - defl - 0.05);

  const double vol = hb->shape.Volume();
  const double sphereVol = (4.0 / 3.0) * M_PI * radius * radius * radius;
  CHECK(vol < sphereVol);
  CHECK(vol > sphereVol * 0.90);
}

TEST_CASE("Measure::Containment fast path against ConvexHull matches exact "
          "excess and placed hulls",
          "[hull][measure]") {
  Document doc;
  auto* b1 = Add(
      doc, std::make_unique<BoxFeature>("B1", glm::dvec3{0, 0, 0}, 10, 10, 10));
  auto* b2 = Add(doc, std::make_unique<BoxFeature>("B2", glm::dvec3{20, 0, 0},
                                                   10, 10, 10));
  auto* hull =
      Add(doc, std::make_unique<ConvexHullFeature>(
                   "Env", std::vector<uint64_t>{b1->GetId(), b2->GetId()}));
  doc.Regenerate();

  const Body* hb = FindHullBody(doc, hull->GetId());
  REQUIRE(hb != nullptr);

  Document probeDoc;
  auto* probeInside = Add(
      probeDoc,
      std::make_unique<BoxFeature>("ProbeIn", glm::dvec3{12, 2, 2}, 4, 6, 6));
  probeDoc.Regenerate();
  const Body* bInside = FindHullBody(probeDoc, probeInside->GetId());
  REQUIRE(bInside != nullptr);

  const auto rIn = Measure::Containment({*bInside}, {*hb});
  REQUIRE(rIn.has_value());
  CHECK(rIn->inside);
  CHECK_THAT(rIn->protrusionMm, WithinAbs(0.0, 1e-6));

  // Box shifted +1.0 mm past x = 30 face of the hull:
  Document outDoc;
  auto* probeOut =
      Add(outDoc, std::make_unique<BoxFeature>("ProbeOut", glm::dvec3{21, 0, 0},
                                               10, 10, 10));
  outDoc.Regenerate();
  const Body* bOut = FindHullBody(outDoc, probeOut->GetId());
  REQUIRE(bOut != nullptr);

  const auto rOut = Measure::Containment({*bOut}, {*hb});
  REQUIRE(rOut.has_value());
  CHECK_FALSE(rOut->inside);
  CHECK_THAT(rOut->protrusionMm, WithinAbs(1.0, 1e-5));

  // PlacedBody transform moves the hull +5 mm along +X, so `bOut` (x in
  // [21, 31]) is now completely inside the hull (x in [5, 35])!
  const Body placedHull =
      PlacedBody(*hb, glm::translate(glm::dmat4(1.0), glm::dvec3{5, 0, 0}));
  const auto rPlaced = Measure::Containment({*bOut}, {placedHull});
  REQUIRE(rPlaced.has_value());
  CHECK(rPlaced->inside);
  CHECK_THAT(rPlaced->protrusionMm, WithinAbs(0.0, 1e-6));
}

TEST_CASE("ConvexHull builds valid solids across kernel shape classes",
          "[hull]") {
  const std::vector<std::pair<std::string, TopoDS_Shape>> shapes = {
      {"cylinder", BRepPrimAPI_MakeCylinder(12.0, 30.0).Shape()},
      {"cone", BRepPrimAPI_MakeCone(15.0, 5.0, 25.0).Shape()},
      {"torus", BRepPrimAPI_MakeTorus(20.0, 5.0).Shape()},
  };
  for (const auto& [name, s] : shapes) {
    DYNAMIC_SECTION("shape: " << name) {
      TempBrep tmp(name, s);
      Document doc;
      auto impF = std::make_unique<ImportFeature>(name, tmp.path.string());
      impF->keepOrigin = true;
      auto* imp = Add(doc, std::move(impF));
      auto* hull =
          Add(doc, std::make_unique<ConvexHullFeature>(
                       name + "_hull", std::vector<uint64_t>{imp->GetId()}));
      doc.Regenerate();
      REQUIRE(hull->GetError().empty());
      const Body* hb = FindHullBody(doc, hull->GetId());
      REQUIRE(hb != nullptr);
      CHECK(hb->shape.IsValid());
      CHECK(hb->shape.Volume() > 100.0);
    }
  }

  // Filleted box (the fillet modifies Box's body, keeping Box's createdBy id):
  Document doc;
  auto* box = Add(doc, std::make_unique<BoxFeature>("Box", glm::dvec3{0, 0, 0},
                                                    20, 20, 20));
  doc.Regenerate();
  const Body* boxBody = FindHullBody(doc, box->GetId());
  REQUIRE(boxBody != nullptr);
  std::vector<ElementRef> edgeRefs;
  for (const auto& [idx, n] : boxBody->elementMap.edgeNames) {
    (void)idx;
    edgeRefs.push_back(ElementRef{box->GetId(), n});
    if (edgeRefs.size() == 1)
      break;
  }
  REQUIRE(edgeRefs.size() == 1);
  Add(doc, std::make_unique<FilletFeature>("Fillet", edgeRefs, 2.0));
  auto* hull = Add(doc, std::make_unique<ConvexHullFeature>(
                            "FilletHull", std::vector<uint64_t>{box->GetId()}));
  doc.Regenerate();
  REQUIRE(hull->GetError().empty());
  const Body* hb = FindHullBody(doc, hull->GetId());
  REQUIRE(hb != nullptr);
  CHECK(hb->shape.IsValid());
  CHECK(hb->shape.Volume() > boxBody->shape.Volume() - 1000.0);
}

TEST_CASE("hull::Compute2D and AddSketchHull close a 2D polygon cleanly",
          "[hull][sketch]") {
  const auto bad2d = hull::Compute2D({{0, 0}, {5, 0}, {10, 0}});
  CHECK_FALSE(bad2d.has_value());

  const auto poly = hull::Compute2D(
      {{0, 0}, {10, 0}, {10, 10}, {0, 10}, {5, 5}, {3, 4}, {10, 0}});
  REQUIRE(poly.has_value());
  CHECK(poly->size() == 4);

  SketchFeature sk("HullSk", SketchPlane{PlaneType::XY});
  const auto lines = ui::AddSketchHull(
      sk, {{0, 0}, {10, 0}, {10, 10}, {0, 10}, {5, 5}}, {}, false);
  REQUIRE(lines.has_value());
  CHECK(lines->size() == 4);
  CHECK(sk.entities.size() == 4);
  // 4 coincident constraints closing the 4-edge loop:
  size_t coincCount = 0;
  for (const auto& c : sk.constraints) {
    if (c.kind == sketch::ConstraintKind::Coincident)
      ++coincCount;
  }
  CHECK(coincCount == 4);

  // Entity-selection mode using existing sketch points:
  SketchFeature sk2("HullEntities", SketchPlane{PlaneType::XY});
  std::vector<uint32_t> pts;
  for (const glm::dvec2& p : {glm::dvec2{0, 0}, glm::dvec2{20, 0},
                              glm::dvec2{10, 15}, glm::dvec2{10, 5}}) {
    pts.push_back(sk2.AddEntity(sketch::Point{p}));
  }
  const auto lines2 = ui::AddSketchHull(sk2, {}, pts, true);
  REQUIRE(lines2.has_value());
  CHECK(lines2->size() == 3);
  for (uint32_t lid : *lines2) {
    const size_t idx = sk2.IndexOfEntity(lid);
    REQUIRE(idx != SIZE_MAX);
    CHECK(sketch::IsConstruction(sk2.entities[idx]));
  }
}
