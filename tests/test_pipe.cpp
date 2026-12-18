// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "core/Document.h"
#include "core/ElementHistory.h"
#include "core/Feature.h"
#include "core/Measure.h"
#include "core/features/CurveFeature.h"
#include "core/features/PipeFeature.h"
#include "core/features/SketchFeature.h"
#include "core/features/SweepFeature.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>

#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <string>
#include <vector>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinRel;

namespace {
uint64_t AddStraightPath(Document& doc, double len) {
  // A vertical line on XZ (normal +Y), from origin up +Z by len.
  auto sk = std::make_unique<SketchFeature>(
      "Path",
      SketchPlane(glm::vec3(0), glm::vec3(0, 1, 0), glm::vec3(1, 0, 0)));
  sk->AddEntity(sketch::Line{{0, 0}, {0, static_cast<float>(len)}});
  doc.AddFeature(std::move(sk));
  return doc.GetFeature(doc.FeatureCount() - 1)->GetId();
}
} // namespace

TEST_CASE("Solid pipe along a straight path is a cylinder", "[pipe]") {
  Document doc;
  const uint64_t path = AddStraightPath(doc, 10.0);
  // Outer diameter 2 (r=1), solid.
  doc.AddFeature(std::make_unique<PipeFeature>("Rod", path, 2.0));
  REQUIRE(doc.Regenerate());
  REQUIRE(doc.GetBodies().size() == 1);
  CHECK_THAT(doc.GetBodies()[0].shape.Volume(),
             WithinRel(M_PI * 1.0 * 1.0 * 10.0, 1e-2));
}

TEST_CASE("Hollow pipe volume is the annulus times length", "[pipe]") {
  Document doc;
  const uint64_t path = AddStraightPath(doc, 10.0);
  // Outer d=2 (r=1), wall 0.25 → inner r=0.75.
  doc.AddFeature(std::make_unique<PipeFeature>("Tube", path, 2.0, 0.25));
  REQUIRE(doc.Regenerate());
  REQUIRE(doc.GetBodies().size() == 1);
  const double annulus = M_PI * (1.0 * 1.0 - 0.75 * 0.75);
  CHECK_THAT(doc.GetBodies()[0].shape.Volume(),
             WithinRel(annulus * 10.0, 2e-2));
}

TEST_CASE("Pipe accepts an arc at engine-scale fractional coordinates",
          "[pipe][sweep]") {
  Document doc;
  auto sk = std::make_unique<SketchFeature>(
      "Elbow", SketchPlane(glm::vec3(0, -135.5f, 0), glm::vec3(0, -1, 0),
                           glm::vec3(1, 0, 0)));
  const double radius = 194.9, start = 1.23, end = 2.75;
  sk->AddEntity(sketch::Arc{{88.0f, 83.5f}, radius, start, end});
  doc.AddFeature(std::move(sk));
  const uint64_t path = doc.GetFeature(doc.FeatureCount() - 1)->GetId();
  doc.AddFeature(std::make_unique<PipeFeature>("Runner", path, 44.0));
  REQUIRE(doc.Regenerate());
  REQUIRE(doc.GetBodies().size() == 1);
  CHECK_THAT(doc.GetBodies()[0].shape.Volume(),
             WithinRel(M_PI * 22.0 * 22.0 * radius * (end - start), 1e-5));
}

TEST_CASE("Pipe follows a line-arc-line path whose joints are irrational",
          "[pipe][sweep]") {
  // A handlebar: straight, bent, straight. The lines meet the arcs at points
  // no float32 holds exactly — here 2.7e-6 out — and the chain walk accepts
  // that (kChainTol is 1e-4) while MakeWire merges at OCC's confusion
  // (1e-7) and refuses the edge. The path then came back "must be an open
  // sketch chain", which it is. Shared joint vertices, as a closed loop has
  // always had.
  Document doc;
  auto sk = std::make_unique<SketchFeature>(
      "Bar",
      SketchPlane(glm::vec3(0), glm::vec3(0, -1, 0), glm::vec3(1, 0, 0)));
  const double r = 55.0, theta = 0.6779; // the bend, in radians
  const double cx = 60.0;                // where the straight run ends
  const float tu = static_cast<float>(cx + r * std::sin(theta));
  const float tv = static_cast<float>(r * (1.0 - std::cos(theta)));
  sk->AddEntity(sketch::Line{{-100.0f, 0.0f}, {static_cast<float>(cx), 0.0f}});
  sk->AddEntity(sketch::Arc{{static_cast<float>(cx), static_cast<float>(r)},
                            r,
                            -M_PI / 2.0,
                            -M_PI / 2.0 + theta});
  // Tangent to the arc where it leaves, as a bent tube's straight is.
  sk->AddEntity(
      sketch::Line{{tu, tv},
                   {tu + static_cast<float>(120.0 * std::cos(theta)),
                    tv + static_cast<float>(120.0 * std::sin(theta))}});
  doc.AddFeature(std::move(sk));
  const uint64_t path = doc.GetFeature(doc.FeatureCount() - 1)->GetId();
  doc.AddFeature(std::make_unique<PipeFeature>("Handlebar", path, 22.2, 1.6));
  REQUIRE(doc.Regenerate());
  REQUIRE(doc.GetFeature(doc.FeatureCount() - 1)->GetError().empty());
  REQUIRE(doc.GetBodies().size() == 1);
  // One body, and long enough to be the whole path rather than one segment.
  glm::dvec3 lo, hi;
  doc.GetBodies()[0].shape.GetBoundingBox(lo, hi);
  CHECK(hi.x - lo.x > 240.0f);
}

TEST_CASE("Pipe runs along a 3D helix (curves-3d P2)", "[pipe][curve3d]") {
  Document doc;
  auto cv = std::make_unique<CurveFeature>("Helix", Curve3DKind::Helix);
  cv->radius = 3.0;
  cv->pitch = 1.5;
  cv->turns = 4.0;
  doc.AddFeature(std::move(cv));
  const uint64_t path = doc.GetFeature(doc.FeatureCount() - 1)->GetId();
  doc.AddFeature(std::make_unique<PipeFeature>("Spring", path, 0.6, 0.15));
  REQUIRE(doc.Regenerate());
  REQUIRE(doc.GetBodies().size() == 1);
  CHECK(doc.GetBodies()[0].shape.Volume() > 0.0);
}

TEST_CASE("Pipe rejects a wall thicker than the radius", "[pipe]") {
  Document doc;
  const uint64_t path = AddStraightPath(doc, 5.0);
  doc.AddFeature(std::make_unique<PipeFeature>("Bad", path, 2.0, 1.5));
  CHECK_FALSE(doc.Regenerate());
  CHECK(!doc.GetFeature(doc.FeatureCount() - 1)->GetError().empty());
}

namespace {
// A pipe of `od` along a 1.5-turn, R11 helix of `pitch`.
std::unique_ptr<Document> Coil(double pitch, double od) {
  auto doc = std::make_unique<Document>();
  auto cv = std::make_unique<CurveFeature>("Helix", Curve3DKind::Helix);
  cv->radius = 11.0;
  cv->pitch = pitch;
  cv->turns = 1.5;
  doc->AddFeature(std::move(cv));
  const uint64_t path = doc->GetFeature(doc->FeatureCount() - 1)->GetId();
  doc->AddFeature(std::make_unique<PipeFeature>("Coil", path, od));
  return doc;
}
} // namespace

// The turns of a helix stand its pitch apart, so a tube wider than the
// pitch runs through the turn before it. The sweep built that solid and
// BRepCheck passed it; only check_geometry's deep check saw it cross itself.
// Refused, with the pitch and the diameter; a pitch over the diameter
// builds the tube, of the section's area times the helix's length.
TEST_CASE("A pipe along a helix tighter than the tube is refused", "[pipe]") {
  {
    auto doc = Coil(3.0, 5.0);
    CHECK_FALSE(doc->Regenerate());
    const std::string why =
        doc->GetFeature(doc->FeatureCount() - 1)->GetError();
    CHECK_THAT(why, ContainsSubstring("runs through itself"));
    CHECK_THAT(why, ContainsSubstring("its pitch, 3 mm"));
    CHECK_THAT(why, ContainsSubstring("5 mm outer diameter"));
    CHECK(doc->GetBodies().empty());
  }
  for (const double pitch : {5.2, 6.0}) {
    auto doc = Coil(pitch, 5.0);
    REQUIRE(doc->Regenerate());
    REQUIRE(doc->GetBodies().size() == 1);
    const double length = 1.5 * std::hypot(2.0 * M_PI * 11.0, pitch);
    CHECK_THAT(doc->GetBodies()[0].shape.Volume(),
               WithinRel(M_PI * 2.5 * 2.5 * length, 1e-4));
  }
}

namespace {
// What the tube's faces and edges are, index by index: the kind of surface,
// its area, centroid and way round; each edge's length and midpoint; and the
// names the part gives them.
struct TubeLayout {
  std::vector<std::string> faces, edges;
  std::map<int, std::string> faceNames, edgeNames;
  double volume = 0.0;
};
TubeLayout Layout(const CADShape& shape) {
  TubeLayout out;
  const auto put = [](double v) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%.9g", std::abs(v) < 1e-9 ? 0.0 : v);
    return std::string(buf);
  };
  const auto at = [&](const gp_Pnt& p) {
    return put(p.X()) + "," + put(p.Y()) + "," + put(p.Z());
  };
  TopTools_IndexedMapOfShape faces, edges;
  TopExp::MapShapes(shape.GetShape(), TopAbs_FACE, faces);
  TopExp::MapShapes(shape.GetShape(), TopAbs_EDGE, edges);
  for (int i = 1; i <= faces.Extent(); i++) {
    GProp_GProps g;
    BRepGProp::SurfaceProperties(faces(i), g);
    BRepAdaptor_Surface s(TopoDS::Face(faces(i)));
    out.faces.push_back(std::to_string(static_cast<int>(s.GetType())) + " " +
                        put(g.Mass()) + " " + at(g.CentreOfMass()) + " " +
                        std::to_string(faces(i).Orientation()));
  }
  for (int i = 1; i <= edges.Extent(); i++) {
    GProp_GProps g;
    BRepGProp::LinearProperties(edges(i), g);
    out.edges.push_back(put(g.Mass()) + " " + at(g.CentreOfMass()));
  }
  ElementMap map;
  topo::NamePrimitiveElements(shape, "7", map);
  out.faceNames = {map.names.begin(), map.names.end()};
  out.edgeNames = {map.edgeNames.begin(), map.edgeNames.end()};
  out.volume = shape.Volume();
  return out;
}
} // namespace

// A hollow pipe was its outer sweep less a sweep of its bore, a boolean
// that cost a route's part half its regeneration. It is now the two
// sweeps' faces put together, and must be the solid the boolean gave: the
// same faces and edges in the same order -- every face index and every name
// a joint, a clip or a measurement holds -- and the same volume.
TEST_CASE("A hollow pipe is the boolean's tube without the boolean",
          "[pipe][sweep]") {
  std::vector<std::unique_ptr<CurveFeature>> paths;
  auto hose = std::make_unique<CurveFeature>("Hose", Curve3DKind::Hermite);
  hose->points = {{0, 0, 0}, {100, 20, 0}, {180, 80, 40}, {200, 200, 60}};
  hose->tangents = {{100, 0, 0},   {100, 50, 0},  {100, 50, 0},
                    {30, 100, 20}, {30, 100, 20}, {0, 100, 0}};
  paths.push_back(std::move(hose));
  auto shortHose =
      std::make_unique<CurveFeature>("Short", Curve3DKind::Hermite);
  shortHose->points = {{0, 0, 0}, {100, 20, 0}};
  shortHose->tangents = {{100, 0, 0}, {100, 50, 0}};
  paths.push_back(std::move(shortHose));
  auto bent = std::make_unique<CurveFeature>("Bent", Curve3DKind::BentPath);
  bent->points = {{-200, 0, 0}, {-200, 0, 90}, {200, 0, 90}, {200, 0, 0}};
  bent->radius = 45.0;
  paths.push_back(std::move(bent));
  auto straight =
      std::make_unique<CurveFeature>("Straight", Curve3DKind::BentPath);
  straight->points = {{0, 0, 0}, {10, 30, 300}};
  straight->radius = 45.0;
  paths.push_back(std::move(straight));
  auto coil = std::make_unique<CurveFeature>("Coil", Curve3DKind::Helix);
  coil->radius = 40.0;
  coil->pitch = 30.0;
  coil->turns = 2.5;
  paths.push_back(std::move(coil));

  for (auto& path : paths) {
    const std::string name = path->GetName();
    INFO(name);
    const uint64_t booleans = PipeBoreBooleans();
    Document doc;
    doc.AddFeature(std::move(path));
    const uint64_t pathId = doc.GetFeature(0)->GetId();
    doc.AddFeature(std::make_unique<PipeFeature>("Tube", pathId, 12.0, 1.0));
    REQUIRE(doc.Regenerate());
    CHECK(PipeBoreBooleans() == booleans);
    REQUIRE(doc.GetBodies().size() == 1);
    const CADShape& tube = doc.GetBodies()[0].shape;
    CHECK(Measure::CheckGeometry(tube).valid);

    // The boolean the pipe was, by hand.
    const TopoDS_Shape& edges =
        dynamic_cast<const CurveFeature*>(doc.GetFeature(0))
            ->EdgeShape()
            .GetShape();
    const TopoDS_Wire spine =
        edges.ShapeType() == TopAbs_WIRE
            ? TopoDS::Wire(edges)
            : BRepBuilderAPI_MakeWire(TopoDS::Edge(edges)).Wire();
    TopExp_Explorer first(spine, TopAbs_EDGE);
    BRepAdaptor_Curve c(TopoDS::Edge(first.Current()));
    gp_Pnt p;
    gp_Vec t;
    c.D1(c.FirstParameter(), p, t);
    const auto circle = [&](double r) {
      return BRepBuilderAPI_MakeWire(
                 BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(p, gp_Dir(t)), r))
                     .Edge())
          .Wire();
    };
    const CADShape outer =
        SweepProfileAlongSpine(circle(6.0), spine, SweepFrame::CorrectedFrenet);
    const CADShape inner =
        SweepProfileAlongSpine(circle(5.0), spine, SweepFrame::CorrectedFrenet);
    const CADShape cut = outer.Difference(inner);
    REQUIRE(cut.IsValid());

    const TubeLayout want = Layout(cut), got = Layout(tube);
    CHECK(got.faces == want.faces);
    CHECK(got.edges == want.edges);
    CHECK(got.faceNames == want.faceNames);
    CHECK(got.edgeNames == want.edgeNames);
    // to the bit on all but the helix, whose volume integrates a few ULP
    // apart over the same faces
    CHECK_THAT(got.volume, WithinRel(want.volume, 1e-13));
    CHECK(tube.GetShape().ShapeType() == cut.GetShape().ShapeType());
  }
}
