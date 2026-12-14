// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "cad/CADKernel.h"
#include "core/AssemblySolve.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/MeasureContainment.h"
#include "core/Occurrence.h"
#include "core/features/ConvexHullFeature.h"
#include "core/features/DerivedFeature.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/FilletFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/ImportFeature.h"
#include "core/features/SketchFeature.h"
#include "core/features/ThreadFeature.h"
#include "core/mesh/Hull.h"
#include "core/sketch/SketchProfile.h"
#include "ui/SketchInteraction.h"

#include <BRepAdaptor_Surface.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepTools.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Shape.hxx>
#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <map>
#include <set>
#include <string>
#include <tuple>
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

// The face order is a strict weak ordering: faces whose normals differ by
// less than the old sort's tolerance, chained (0, 0.6e-9, 1.2e-9 apart in
// x), are never "equal" to both neighbours while one is less than the other
// -- which std::sort is undefined on, and which named faces by the order
// the points came in.
TEST_CASE("hull::FaceOrderLess is a strict weak ordering", "[hull]") {
  std::vector<hull::Face> faces;
  for (int k = 0; k < 6; k++) {
    hull::Face f;
    const double y = std::cos(0.3 * k);
    f.normal = glm::normalize(glm::dvec3(0.6e-9 * k, y, std::sin(0.3 * k)));
    f.offset = 10.0;
    faces.push_back(f);
  }
  const auto equiv = [](const hull::Face& a, const hull::Face& b) {
    return !hull::FaceOrderLess(a, b) && !hull::FaceOrderLess(b, a);
  };
  for (const hull::Face& a : faces) {
    CHECK_FALSE(hull::FaceOrderLess(a, a));
    for (const hull::Face& b : faces)
      for (const hull::Face& c : faces) {
        if (hull::FaceOrderLess(a, b) && hull::FaceOrderLess(b, c))
          CHECK(hull::FaceOrderLess(a, c));
        if (equiv(a, b) && equiv(b, c))
          CHECK(equiv(a, c));
      }
  }
}

// Every edge of the hull is two faces' edge, once each way, and no face's
// boundary turns back on itself: the faces are built on shared edges and
// sewn into one closed shell. Columns of points a hair either side of a
// cylinder's rulings -- the nodes along a modelled thread's crest -- broke
// both: a hull vertex 1e-7 mm off a long edge was dropped from the face it
// is straight in and kept by the faces it is a corner of (a T-junction),
// and a sliver triangle's noisy normal folded a merged face's loop (OCC's
// "self-intersecting wire"). Either way the thread's ConvexHull was
// refused as an invalid solid.
TEST_CASE("hull::Compute3D closes its faces over columns of points a hair "
          "off a cylinder's rulings",
          "[hull]") {
  for (const double hair : {1e-9, 1e-8, 1e-7, 1e-6, 1e-5}) {
    DYNAMIC_SECTION("pushed out by up to " << 19 * hair << " mm") {
      std::vector<glm::dvec3> pts;
      for (int k = 0; k < 36; k++) {
        const double th = 2.0 * M_PI * k / 36.0;
        for (int j = 0; j <= 20; j++) {
          const double r = 5.0 + hair * ((k * 7 + j * 13) % 20);
          pts.emplace_back(r * std::cos(th), r * std::sin(th), 1.5 * j);
        }
      }
      const auto res = hull::Compute3D(pts);
      REQUIRE(res.has_value());
      std::map<std::pair<uint32_t, uint32_t>, int> uses;
      size_t folds = 0;
      for (const hull::Face& f : res->faces) {
        const size_t n = f.loop.size();
        for (size_t i = 0; i < n; i++) {
          uses[{f.loop[i], f.loop[(i + 1) % n]}]++;
          const glm::dvec3 u =
              res->vertices[f.loop[(i + 1) % n]] - res->vertices[f.loop[i]];
          const glm::dvec3 v = res->vertices[f.loop[(i + 2) % n]] -
                               res->vertices[f.loop[(i + 1) % n]];
          if (glm::dot(u, v) < 0.0 &&
              glm::length(glm::cross(u, v)) < 1e-6 * glm::length(u))
            folds++;
        }
      }
      size_t unpaired = 0;
      for (const auto& [e, n] : uses)
        if (n != 1 || !uses.contains({e.second, e.first}))
          unpaired++;
      CHECK(unpaired == 0);
      CHECK(folds == 0);
      // Closed: V - E + F = 2.
      CHECK(res->vertices.size() + res->faces.size() == uses.size() / 2 + 2);
      // Every point is inside, to the tolerance the hull was taken at.
      const double diag = std::sqrt(10.0 * 10.0 * 2 + 30.0 * 30.0);
      double out = 0.0;
      for (const glm::dvec3& p : pts)
        for (const hull::Face& f : res->faces)
          out = std::max(out, glm::dot(f.normal, p) - f.offset);
      CHECK(out <= 2.0 * res->tolerance * diag + 1e-9);
    }
  }
}

// The same, end to end: a modelled thread's ConvexHull is a valid solid
// inside the d10 stock and holding its crests (the kernel cases' hull
// recipes 20 and 21 work the bounds out).
TEST_CASE("ConvexHull of a modelled thread is a valid solid", "[hull][slow]") {
  for (const auto& [designation, pitch, right] :
       {std::tuple{"M10", 1.5, true}, std::tuple{"M10x1", 1.0, true},
        std::tuple{"M10", 1.5, false}}) {
    DYNAMIC_SECTION(designation << (right ? " right" : " left") << "-hand") {
      Document doc;
      auto sk = std::make_unique<SketchFeature>(
          "Rod", SketchPlane(glm::vec3(0, 0, 0), glm::vec3(0, 0, 1),
                             glm::vec3(1, 0, 0)));
      sk->AddEntity(sketch::Circle{{0, 0}, 5.0});
      auto* skf = Add(doc, std::move(sk));
      auto* rod =
          Add(doc, std::make_unique<ExtrudeFeature>("Rod", skf->GetId(), 30.0,
                                                    ExtrudeMode::NewBody));
      doc.Regenerate();
      const Body* body = FindHullBody(doc, rod->GetId());
      REQUIRE(body != nullptr);
      std::string face;
      int i = 0;
      for (TopExp_Explorer ex(body->shape.GetShape(), TopAbs_FACE); ex.More();
           ex.Next(), i++)
        if (BRepAdaptor_Surface(TopoDS::Face(ex.Current())).GetType() ==
            GeomAbs_Cylinder)
          face = body->elementMap.names.at(i);
      REQUIRE(!face.empty());
      auto th = std::make_unique<ThreadFeature>(
          "Thread", ElementRef{rod->GetId(), face}, designation, pitch);
      th->modeled = true;
      th->rightHanded = right;
      auto* thread = Add(doc, std::move(th));
      auto* hull = Add(doc, std::make_unique<ConvexHullFeature>(
                                "Hull", std::vector<uint64_t>{rod->GetId()}));
      doc.Regenerate();
      INFO(thread->GetError());
      REQUIRE(thread->GetError().empty());
      INFO(hull->GetError());
      REQUIRE(hull->GetError().empty());
      const Body* hb = FindHullBody(doc, hull->GetId());
      REQUIRE(hb != nullptr);
      CHECK(hb->shape.IsValid());
      // Inside the stock; at least the crest cylinder's polygon between
      // the end turns (recipe 20's lower bound, P = 1.5, loosely).
      CHECK(hb->shape.Volume() <= M_PI * 25.0 * 30.0 + 1e-6);
      CHECK(hb->shape.Volume() >= M_PI * 4.99 * 4.99 * 27.0);
    }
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

// An envelope is a reference part's hull (the RPE of a car's frame): it
// weighs and clashes nothing, so an occurrence of it places no matter, yet a
// containment is measured against it. Its hull is the volume, not the
// reference copies it was taken over.
TEST_CASE("A reference part's hull is the volume a containment reads",
          "[hull][measure]") {
  Document env;
  auto* b1 = Add(
      env, std::make_unique<BoxFeature>("B1", glm::dvec3{0, 0, 0}, 10, 10, 10));
  auto* b2 = Add(env, std::make_unique<BoxFeature>("B2", glm::dvec3{20, 0, 0},
                                                   10, 10, 10));
  Add(env, std::make_unique<ConvexHullFeature>(
               "Env", std::vector<uint64_t>{b1->GetId(), b2->GetId()}));
  env.SetReference(true);
  env.Regenerate();
  Document probe;
  Add(probe,
      std::make_unique<BoxFeature>("Probe", glm::dvec3{12, 2, 2}, 4, 6, 6));
  probe.Regenerate();

  AssemblyDocument top;
  Occurrence oe;
  oe.name = "Envelope";
  oe.partId = 1;
  oe.position = {5, 0, 0};
  const uint64_t envId = top.AddOccurrence(oe);
  Occurrence op;
  op.name = "Probe";
  op.partId = 2;
  const uint64_t probeId = top.AddOccurrence(op);
  const assembly::PartResolver parts = [&](uint64_t id,
                                           uint64_t) -> const Document* {
    return id == 1 ? &env : id == 2 ? &probe : nullptr;
  };
  const assembly::AssemblyResolver asms = [](uint64_t) {
    return static_cast<const AssemblyDocument*>(nullptr);
  };
  // as matter, the envelope is nothing; as a volume, its hull alone
  CHECK(assembly::OccurrenceChainBodies(top, parts, asms, {envId}).empty());
  const std::vector<Body> vol =
      assembly::OccurrenceChainBodies(top, parts, asms, {envId}, true);
  REQUIRE(vol.size() == 1);
  CHECK_FALSE(vol[0].reference);
  CHECK_FALSE(vol[0].hullPlanes.empty());
  const std::vector<Body> a =
      assembly::OccurrenceChainBodies(top, parts, asms, {probeId});
  REQUIRE(a.size() == 1);
  // the probe (x 12-16) inside the hull placed at x 5-35
  const auto in = Measure::Containment(a, vol);
  REQUIRE(in.has_value());
  CHECK(in->inside);
  // the hull moved to x 13-43: the probe reaches 1 mm out of it
  top.FindById(envId)->position = {13, 0, 0};
  const auto out = Measure::Containment(
      a, assembly::OccurrenceChainBodies(top, parts, asms, {envId}, true));
  REQUIRE(out.has_value());
  CHECK_FALSE(out->inside);
  CHECK_THAT(out->protrusionMm, WithinAbs(1.0, 1e-5));
}

// Off a hull's corner a plane's excess is not the distance: a box poking
// 1 mm out along each axis sticks sqrt(3) mm out, and the part outside has
// a volume. And a curved part's extremes fall between any fixed samples.
TEST_CASE("Measure::Containment against a ConvexHull reads a corner's "
          "distance, the volume outside, and a curved part exactly",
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

  // [21, 31] x [1, 11] x [1, 11] against the hull [0, 30] x [0, 10] x [0, 10].
  Document cornerDoc;
  auto* corner = Add(
      cornerDoc,
      std::make_unique<BoxFeature>("Corner", glm::dvec3{21, 1, 1}, 10, 10, 10));
  cornerDoc.Regenerate();
  const Body* bc = FindHullBody(cornerDoc, corner->GetId());
  REQUIRE(bc != nullptr);
  const auto rc = Measure::Containment({*bc}, {*hb});
  REQUIRE(rc.has_value());
  CHECK_FALSE(rc->inside);
  CHECK_THAT(rc->protrusionMm, WithinAbs(std::sqrt(3.0), 1e-4));
  CHECK_THAT(rc->outsideVolumeMm3, WithinAbs(1000.0 - 729.0, 1e-3));

  // A cylinder of radius 5 along Z whose side passes y = 10 by 0.05 mm
  // where no edge or face sample of a fixed count lies.
  Document cylDoc;
  auto* cyl = Add(
      cylDoc, std::make_unique<CylinderFeature>("Cyl", glm::dvec3{15, 5.05, 2},
                                                glm::dvec3{0, 0, 1}, 5.0, 6.0));
  cylDoc.Regenerate();
  const Body* bcyl = FindHullBody(cylDoc, cyl->GetId());
  REQUIRE(bcyl != nullptr);
  const auto rcyl = Measure::Containment({*bcyl}, {*hb});
  REQUIRE(rcyl.has_value());
  CHECK_FALSE(rcyl->inside);
  CHECK_THAT(rcyl->protrusionMm, WithinAbs(0.05, 2e-3));
  CHECK(rcyl->outsideVolumeMm3 > 0.0);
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
  // Regenerate rebuilds the body list, so the pointer taken before it
  // dangles: read the filleted body afresh (the crash this once was).
  const Body* filleted = FindHullBody(doc, box->GetId());
  REQUIRE(filleted != nullptr);
  CHECK(hb->shape.Volume() > filleted->shape.Volume() - 1000.0);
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

// The hull of a sketch's curves holds the curves, not only the points they
// are picked by (a circle's centre): two holes' hull holds both holes.
TEST_CASE("AddSketchHull holds every curve of the entities it is given",
          "[hull][sketch]") {
  SketchFeature sk("HullCurves", SketchPlane{PlaneType::XY});
  std::vector<uint32_t> ids;
  ids.push_back(sk.AddEntity(sketch::Circle{{0, 0}, 5.0}));
  ids.push_back(sk.AddEntity(sketch::Circle{{30, 0}, 3.0}));
  ids.push_back(sk.AddEntity(sketch::Arc{{15, 10}, 4.0, 0.2, 2.9}));
  ids.push_back(sk.AddEntity(sketch::Ellipse{{15, -12}, 6.0, 2.0, 0.4}));
  ids.push_back(sk.AddEntity(
      sketch::BSpline{{{-8, 12}, {-12, 20}, {0, 26}, {6, 18}}, 3}));
  const std::vector<sketch::Entity> curves = sk.entities;

  const auto lines = ui::AddSketchHull(sk, {}, ids, true);
  REQUIRE(lines.has_value());
  std::vector<glm::dvec2> poly;
  for (uint32_t lid : *lines) {
    const size_t idx = sk.IndexOfEntity(lid);
    REQUIRE(idx != SIZE_MAX);
    poly.push_back(std::get<sketch::Line>(sk.entities[idx]).a);
  }
  REQUIRE(poly.size() >= 3);
  double area2 = 0.0;
  for (size_t i = 0; i < poly.size(); i++) {
    const glm::dvec2 a = poly[i], b = poly[(i + 1) % poly.size()];
    area2 += a.x * b.y - a.y * b.x;
  }
  const double orient = area2 > 0.0 ? 1.0 : -1.0;

  // Dense points ON every curve, each inside (or on) the hull.
  std::vector<glm::dvec2> allOn;
  for (const sketch::Entity& e : curves) {
    std::vector<glm::dvec2> on;
    if (const auto* c = std::get_if<sketch::Circle>(&e)) {
      for (int k = 0; k < 3600; k++) {
        const double t = 2.0 * M_PI * k / 3600.0;
        on.push_back(c->center +
                     c->radius * glm::dvec2(std::cos(t), std::sin(t)));
      }
    } else {
      on = sketch::TessellateEntity(e);
    }
    double worst = -1e300;
    for (const glm::dvec2& pt : on)
      for (size_t i = 0; i < poly.size(); i++) {
        const glm::dvec2 a = poly[i], b = poly[(i + 1) % poly.size()];
        const glm::dvec2 ab = b - a, ap = pt - a;
        const double outside =
            -orient * (ab.x * ap.y - ab.y * ap.x) / glm::length(ab);
        worst = std::max(worst, outside);
      }
    CHECK(worst <= 1e-9);
    allOn.insert(allOn.end(), on.begin(), on.end());
  }
  // And tight: within a percent of the area of the curves' own hull.
  const auto onHull = hull::Compute2D(allOn);
  REQUIRE(onHull.has_value());
  double onArea2 = 0.0;
  for (size_t i = 0; i < onHull->size(); i++) {
    const glm::dvec2 a = (*onHull)[i], b = (*onHull)[(i + 1) % onHull->size()];
    onArea2 += a.x * b.y - a.y * b.x;
  }
  CHECK(std::abs(area2) <= 1.01 * std::abs(onArea2));
}
