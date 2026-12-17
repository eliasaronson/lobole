// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "TestIO.h"
#include "TestPaths.h"
#include "core/Document.h"
#include "core/ElementHistory.h"
#include "core/HeavyBuild.h"
#include "core/Measure.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/FilletFeature.h"
#include "core/features/ImportFeature.h"
#include "core/features/RevolveFeature.h"
#include "core/features/SketchFeature.h"
#include "core/io/Serialization.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeHalfSpace.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <ShapeAnalysis_ShapeTolerance.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <format>
#include <functional>
#include <limits>
#include <numbers>
#include <optional>
#include <string>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;
namespace fs = std::filesystem;

static const SketchPlane kXY(PlaneType::XY);

namespace {

// A 4x4 rectangle sketch + a NewBody extrude of height 3.
void BuildRectPrism(Document& doc, uint64_t& extrudeId) {
  auto sk = std::make_unique<SketchFeature>("Sketch", kXY);
  sk->AddRectangle({0, 0}, {4, 4});
  doc.AddFeature(std::move(sk));
  const uint64_t sketchId = doc.GetFeature(0)->GetId();
  doc.AddFeature(std::make_unique<ExtrudeFeature>("Pad", sketchId, 3.0,
                                                  ExtrudeMode::NewBody));
  extrudeId = doc.GetFeature(1)->GetId();
}

// Picks an edge of the first body by geometry (every polyline point satisfies
// `pred`) and returns its stable ElementRef — the pick->store path a user
// click takes. Fails the test if no such named edge exists.
ElementRef PickEdge(const Document& doc,
                    const std::function<bool(const glm::vec3&)>& pred) {
  const Body& body = doc.GetBodies().at(0);
  const auto polylines = body.shape.GenerateEdgePolylines();
  for (size_t e = 0; e < polylines.size(); e++) {
    const auto& poly = polylines[e];
    if (poly.size() < 2) {
      continue;
    }
    bool all = true;
    for (const auto& p : poly) {
      if (!pred(p)) {
        all = false;
        break;
      }
    }
    if (!all) {
      continue;
    }
    const std::string* name = body.elementMap.EdgeNameOf(static_cast<int>(e));
    REQUIRE(name != nullptr);
    return ElementRef{body.createdBy, *name};
  }
  FAIL("no edge matches the predicate");
  return {};
}

double BodyVolume(const Document& doc) {
  return doc.GetBodies().at(0).shape.Volume();
}

// A top edge of the prism: both endpoints at z == height.
std::function<bool(const glm::vec3&)> AtZ(float z) {
  return [z](const glm::vec3& p) { return std::abs(p.z - z) < 1e-3f; };
}

// A vertical edge at sketch corner (x, y): every polyline point shares that
// (x, y), only z varies.
std::function<bool(const glm::vec3&)> AtCorner(float x, float y) {
  return [x, y](const glm::vec3& p) {
    return std::abs(p.x - x) < 1e-3f && std::abs(p.y - y) < 1e-3f;
  };
}

// A concave "envelope" pentagon (a notch at the top) + a tall NewBody extrude.
// Its top-corner vertices are each shared by a vertical edge AND the two
// top/side edges meeting there — the ambiguity the blend-edge remap must break.
void BuildPentagonPrism(Document& doc, uint64_t& extrudeId) {
  auto sk = std::make_unique<SketchFeature>("Sketch", kXY);
  sk->AddEntity(sketch::Line{{-1.2344f, 0.0f}, {1.4691f, 0.0f}});
  sk->AddEntity(sketch::Line{{1.4691f, 0.0f}, {1.4691f, 2.1220f}});
  sk->AddEntity(sketch::Line{{1.4691f, 2.1220f}, {0.0f, 1.4385f}});
  sk->AddEntity(sketch::Line{{0.0f, 1.4385f}, {-1.2344f, 2.1220f}});
  sk->AddEntity(sketch::Line{{-1.2344f, 2.1220f}, {-1.2344f, 0.0f}});
  doc.AddFeature(std::move(sk));
  const uint64_t sketchId = doc.GetFeature(0)->GetId();
  doc.AddFeature(std::make_unique<ExtrudeFeature>("Pad", sketchId, 3.425,
                                                  ExtrudeMode::NewBody));
  extrudeId = doc.GetFeature(1)->GetId();
}

// True when `ref`'s edge on `body` is vertical (spans z, constant x/y).
bool RefIsVertical(const Body& body, const ElementRef& ref) {
  const auto idx = body.elementMap.ResolveEdge(ref.name);
  if (!idx.has_value())
    return false;
  const auto polys = body.shape.GenerateEdgePolylines();
  const auto& poly = polys.at(static_cast<size_t>(*idx));
  return poly.size() >= 2 && std::abs(poly.front().z - poly.back().z) > 1e-3f &&
         std::abs(poly.front().x - poly.back().x) < 1e-3f &&
         std::abs(poly.front().y - poly.back().y) < 1e-3f;
}

// How many of `body`'s edges pass within `tol` of `probe` — the number of
// candidates ResolveEdgeOnBody's geometric fallback can't distinguish between.
int EdgesNear(const Body& body, const glm::vec3& probe, float tol = 1e-3f) {
  const auto distToPoly = [](const glm::vec3& p,
                             const std::vector<glm::vec3>& poly) {
    float d = std::numeric_limits<float>::max();
    for (size_t i = 0; i + 1 < poly.size(); i++) {
      const glm::vec3 a = poly[i];
      const glm::vec3 ab = poly[i + 1] - a;
      const float len2 = glm::dot(ab, ab);
      const float t = len2 > 0.0f
                          ? glm::clamp(glm::dot(p - a, ab) / len2, 0.0f, 1.0f)
                          : 0.0f;
      d = std::min(d, glm::length(p - (a + ab * t)));
    }
    return d;
  };
  int n = 0;
  for (const auto& poly : body.shape.GenerateEdgePolylines())
    if (poly.size() >= 2 && distToPoly(probe, poly) < tol)
      n++;
  return n;
}

} // namespace

TEST_CASE("Fillet rounds a referenced edge and names the blend face",
          "[fillet]") {
  Document doc;
  uint64_t ext = 0;
  BuildRectPrism(doc, ext);
  const double before = BodyVolume(doc);
  const ElementRef edge = PickEdge(doc, AtZ(3.0f));
  CHECK(edge.featureId == ext);

  doc.AddFeature(
      std::make_unique<FilletFeature>("Fillet", std::vector{edge}, 0.5));
  const uint64_t filletId = doc.GetFeature(2)->GetId();
  REQUIRE(doc.Regenerate());
  REQUIRE(doc.GetBodies().size() == 1);

  // A fillet removes (1 - pi/4) r^2 * length of material along the edge.
  const double removed = (1.0 - M_PI / 4.0) * 0.5 * 0.5 * 4.0;
  CHECK_THAT(BodyVolume(doc), WithinRel(before - removed, 1e-3));

  // The blend face is named from its spine edge; the spine edge itself is
  // consumed, so its name no longer resolves.
  const ElementMap& map = doc.GetBodies()[0].elementMap;
  CHECK(map.Resolve(edge.name + ";G" + std::to_string(filletId)).has_value());
  CHECK_FALSE(map.ResolveEdge(edge.name).has_value());
  // The body still belongs to the extrude (fillet modifies in place).
  CHECK(doc.GetBodies()[0].createdBy == ext);
}

TEST_CASE("A second edge picked after the first blend regen still fillets",
          "[fillet]") {
  // The GUI multi-pick flow: pick edge, preview regenerates (body is now
  // filleted), pick the NEXT edge against that regenerated body. The second
  // ref must resolve against the fillet's pre-blend input on the next regen.
  Document doc;
  uint64_t ext = 0;
  BuildRectPrism(doc, ext);
  const double before = BodyVolume(doc);

  const ElementRef first = PickEdge(doc, AtZ(3.0f));
  doc.AddFeature(
      std::make_unique<FilletFeature>("Fillet", std::vector{first}, 0.3));
  auto* fil = dynamic_cast<FilletFeature*>(doc.GetFeature(2));
  REQUIRE(fil != nullptr);
  REQUIRE(doc.Regenerate());

  // Second pick reads name + createdBy from the regenerated (blended) body,
  // exactly like the viewport click does — its toponame embeds the blend's
  // own tag, so it must be remapped onto the blend's input body before it is
  // stored (topo::ResolveEdgeOnBody, the fix for the multi-pick bug).
  const ElementRef picked = PickEdge(doc, AtZ(0.0f));
  CHECK(picked.featureId == first.featureId); // same-body guard must pass
  const Body& displayed = doc.GetBodies().at(0);
  const auto polys = displayed.shape.GenerateEdgePolylines();
  const auto idx = displayed.elementMap.ResolveEdge(picked.name);
  REQUIRE(idx.has_value());
  const auto& poly = polys.at(static_cast<size_t>(*idx));
  const std::vector<Body>* before2 = doc.CachedBodiesAfter(1); // pre-blend
  REQUIRE(before2 != nullptr);
  const auto second = topo::ResolveEdgeOnBody(before2->at(0), picked.name,
                                              topo::PolylineArcMidpoint(poly));
  REQUIRE(second.has_value());
  fil->edges.push_back(*second);
  REQUIRE(doc.Regenerate());
  CHECK(fil->GetError().empty());

  const double removed = (1.0 - M_PI / 4.0) * 0.3 * 0.3 * 4.0 * 2.0;
  CHECK_THAT(BodyVolume(doc), WithinRel(before - removed, 1e-2));
}

TEST_CASE("A vertical second edge remaps to the vertical edge, not a neighbour",
          "[fillet]") {
  // Regression: chamfer one vertical edge, then pick a DIFFERENT vertical edge
  // on the regenerated body. Its displayed toponame doesn't resolve on the
  // pre-blend input, so ResolveEdgeOnBody falls back to geometry. Probing with
  // poly[size/2] (an ENDPOINT for a straight edge) lands on a shared corner and
  // snaps to the horizontal edge meeting there — the "second pick selects the
  // bottom/top horizontal edge instead" bug. The arc-length midpoint lies in
  // the edge interior and resolves to the vertical edge.
  Document doc;
  uint64_t ext = 0;
  BuildPentagonPrism(doc, ext);

  const ElementRef first = PickEdge(doc, AtCorner(-1.2344f, 0.0f));
  doc.AddFeature(std::make_unique<FilletFeature>("Chamfer", std::vector{first},
                                                 0.5, EdgeBlendOp::Chamfer));
  auto* fil = dynamic_cast<FilletFeature*>(doc.GetFeature(2));
  REQUIRE(fil != nullptr);
  REQUIRE(doc.Regenerate());

  // Second pick: the peak-left vertical edge, whose top vertex is shared with
  // that face's top horizontal edge.
  const ElementRef picked = PickEdge(doc, AtCorner(-1.2344f, 2.1220f));
  const Body& displayed = doc.GetBodies().at(0);
  CHECK(RefIsVertical(displayed, picked)); // the highlight the user sees
  const auto polys = displayed.shape.GenerateEdgePolylines();
  const auto idx = displayed.elementMap.ResolveEdge(picked.name);
  REQUIRE(idx.has_value());
  const auto& poly = polys.at(static_cast<size_t>(*idx));

  const std::vector<Body>* input = doc.CachedBodiesAfter(1); // pre-blend
  REQUIRE(input != nullptr);

  // The old probe poly[size/2] is an endpoint: it sits on a shared corner, so
  // several input edges are equidistant and the fallback's winner is a tie-
  // break accident (this is the regression). The arc-length midpoint is on
  // exactly one edge, so the resolve is unambiguous.
  CHECK(EdgesNear(input->at(0), poly[poly.size() / 2]) >= 2);
  CHECK(EdgesNear(input->at(0), topo::PolylineArcMidpoint(poly)) == 1);

  // The shipped probe resolves to the vertical edge.
  const auto midpointHit = topo::ResolveEdgeOnBody(
      input->at(0), picked.name, topo::PolylineArcMidpoint(poly));
  REQUIRE(midpointHit.has_value());
  CHECK(RefIsVertical(input->at(0), *midpointHit));

  // ...and chamfering it succeeds (two vertical chamfers, no dangling ref).
  fil->edges.push_back(*midpointHit);
  REQUIRE(doc.Regenerate());
  CHECK(fil->GetError().empty());
}

TEST_CASE("Chamfer bevels a referenced edge", "[fillet]") {
  Document doc;
  uint64_t ext = 0;
  BuildRectPrism(doc, ext);
  const double before = BodyVolume(doc);
  const ElementRef edge = PickEdge(doc, AtZ(3.0f));

  doc.AddFeature(std::make_unique<FilletFeature>("Chamfer", std::vector{edge},
                                                 0.5, EdgeBlendOp::Chamfer));
  const uint64_t chamferId = doc.GetFeature(2)->GetId();
  REQUIRE(doc.Regenerate());

  // A 45-degree chamfer removes r^2/2 * length.
  CHECK_THAT(BodyVolume(doc), WithinRel(before - 0.5 * 0.5 * 0.5 * 4.0, 1e-3));
  const ElementMap& map = doc.GetBodies()[0].elementMap;
  CHECK(map.Resolve(edge.name + ";G" + std::to_string(chamferId)).has_value());
}

// docs/modeling/kernel-cases.md (solidcraft/ladder/08-chamfers/004 and
// fillets/every-box-corner-three-edges-chamfer-2): chamfers that meet three
// at a corner are mitred, each bevel its own plane. OpenCASCADE closes such
// a corner with a plane through the bevels' ends, a triangle more and
// material the bevels leave. At a corner of the box [0,a]x[0,b]x[0,c] the
// three bevels of distance d remove d^2/2 (a + b + c), less each pair's
// overlap d^3/3, plus the three's d^3/4 (by inclusion and exclusion).
TEST_CASE("Three chamfers meeting at a corner are mitred", "[fillet]") {
  const auto pick = [](const Document& doc, auto pred) {
    std::vector<ElementRef> out;
    const Body& body = doc.GetBodies().at(0);
    const auto polylines = body.shape.GenerateEdgePolylines();
    for (size_t e = 0; e < polylines.size(); e++) {
      bool all = polylines[e].size() >= 2;
      for (const auto& p : polylines[e])
        all = all && pred(p);
      if (all)
        out.push_back(
            {body.createdBy, *body.elementMap.EdgeNameOf(static_cast<int>(e))});
    }
    return out;
  };
  const auto faces = [](const Document& doc) {
    return doc.GetBodies().at(0).elementMap.names.size();
  };
  const auto near = [](float a, float b) { return std::abs(a - b) < 1e-3f; };
  SECTION("one corner of a 60 x 40 x 20 block, in either order") {
    for (const bool reversed : {false, true}) {
      Document doc;
      doc.AddFeature(
          std::make_unique<BoxFeature>("Stock", glm::vec3(0), 60, 40, 20));
      std::vector<ElementRef> edges = pick(doc, [&](const glm::vec3& p) {
        const int at = near(p.x, 60) + near(p.y, 40) + near(p.z, 20);
        return at >= 2;
      });
      REQUIRE(edges.size() == 3);
      if (reversed)
        std::reverse(edges.begin(), edges.end());
      doc.AddFeature(std::make_unique<FilletFeature>("Bevel", edges, 3.0,
                                                     EdgeBlendOp::Chamfer));
      INFO(doc.GetFeature(1)->GetError());
      REQUIRE(doc.GetFeature(1)->GetError().empty());
      const double d = 3.0;
      const double removed = d * d / 2 * 120 - d * d * d + d * d * d / 4;
      CHECK_THAT(BodyVolume(doc), WithinRel(48000.0 - removed, 1e-9));
      CHECK(faces(doc) == 9); // six and the three bevels: no corner patch
    }
  }
  SECTION("every edge of a 25 mm cube") {
    Document doc;
    doc.AddFeature(
        std::make_unique<BoxFeature>("Cube", glm::vec3(0), 25, 25, 25));
    const std::vector<ElementRef> edges =
        pick(doc, [](const glm::vec3&) { return true; });
    REQUIRE(edges.size() == 12);
    doc.AddFeature(std::make_unique<FilletFeature>("Bevel", edges, 2.5,
                                                   EdgeBlendOp::Chamfer));
    INFO(doc.GetFeature(1)->GetError());
    REQUIRE(doc.GetFeature(1)->GetError().empty());
    // Per corner as above with a = b = c = h, the half side: 8 h^3 - 12 h
    // d^2 + 6 d^3 over the eight octants.
    const double h = 12.5, d = 2.5;
    CHECK_THAT(BodyVolume(doc),
               WithinRel(8 * h * h * h - 12 * h * d * d + 6 * d * d * d, 1e-9));
    CHECK(faces(doc) == 18);
  }
  SECTION("every edge of a 40 x 30 x 12.5 box, in an order that was refused") {
    Document doc;
    doc.AddFeature(
        std::make_unique<BoxFeature>("Plate", glm::vec3(0), 40, 30, 12.5));
    // solidcraft/fillets/3655: each edge by a point on it, in its order.
    const std::vector<glm::vec3> at = {
        {40, 15, 12.5}, {20, 0, 0}, {0, 30, 6},    {0, 15, 12.5},
        {40, 30, 6},    {0, 0, 6},  {40, 15, 0},   {40, 0, 6},
        {20, 30, 12.5}, {0, 15, 0}, {20, 0, 12.5}, {20, 30, 0}};
    std::vector<ElementRef> edges;
    for (const glm::vec3& q : at) {
      const auto one = pick(doc, [&](const glm::vec3& p) {
        int same = 0;
        for (int i = 0; i < 3; i++)
          same += near(p[i], q[i]);
        return same >= 2;
      });
      REQUIRE(one.size() == 1);
      edges.push_back(one[0]);
    }
    doc.AddFeature(std::make_unique<FilletFeature>("Bevel", edges, 2.5,
                                                   EdgeBlendOp::Chamfer));
    INFO(doc.GetFeature(1)->GetError());
    REQUIRE(doc.GetFeature(1)->GetError().empty());
    CHECK_THAT(BodyVolume(doc), WithinRel(14062.5, 1e-9));
    CHECK(faces(doc) == 18);
  }
}

namespace {
// A block blended by FilletFeature on its own, each edge named by a point at
// its middle, built in the order given.
struct Blended {
  CADShape shape;
  std::string error;
};
Blended BlendAt(const TopoDS_Shape& solid, const std::vector<gp_Pnt>& middles,
                double size, EdgeBlendOp op) {
  Body body;
  body.name = "Body";
  body.shape = CADShape(solid);
  body.createdBy = 1;
  topo::NamePrimitiveElements(body.shape, "1", body.elementMap);
  TopTools_IndexedMapOfShape all;
  TopExp::MapShapes(solid, TopAbs_EDGE, all);
  std::vector<ElementRef> edges;
  for (const gp_Pnt& p : middles)
    for (int i = 1; i <= all.Extent(); i++) {
      const BRepAdaptor_Curve c(TopoDS::Edge(all(i)));
      if (c.Value(0.5 * (c.FirstParameter() + c.LastParameter())).Distance(p) <
          1e-6)
        edges.push_back({1, *body.elementMap.EdgeNameOf(i - 1)});
    }
  REQUIRE(edges.size() == middles.size());
  FilletFeature blend("Blend", edges, size, op);
  std::vector<Body> bodies{body};
  const std::vector<std::unique_ptr<Feature>> none;
  RegenContext ctx{bodies, none, 0};
  blend.Execute(ctx);
  return {bodies[0].shape, blend.GetError()};
}

int CurvedFaces(const CADShape& shape) {
  int n = 0;
  for (TopExp_Explorer f(shape.GetShape(), TopAbs_FACE); f.More(); f.Next())
    n += BRepAdaptor_Surface(TopoDS::Face(f.Current())).GetType() !=
         GeomAbs_Plane;
  return n;
}

// Turned and moved as no axis of the part is kept.
gp_Trsf Elsewhere() {
  gp_Trsf turn, move;
  turn.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(1, 2, 3)), 0.65);
  move.SetTranslation(gp_Vec(1000, -700, 300));
  return move * turn;
}
} // namespace

// docs/modeling/README.md#a-chamfer-where-a-convex-and-a-concave-edge-meet.
// OpenCASCADE closed such a corner with a freeform patch that changed with
// the order of the picks (tests/fuzz/cases/order-7.jsonl). Each bevel is its
// own plane: the two edges alike are cut first, at their full length, and the
// odd one's bevel ends on theirs. With the odd edge c long and s = +1 where
// it is concave, -1 where convex:
//   an edge a long and the odd one: s (-d^2 a/2 + d^2 (c - d)/2 - d^3/6)
//   both alike, a and b, and the odd one:
//     s (-d^2 (a + b)/2 - d^3/3 + d^2 (c - d)/2 - d^3/12)
// the odd bevel's prism over its triangle, cut by the plane z = d + v (and by
// z = d + u where that is lower).
TEST_CASE("Chamfers of a convex and a concave edge keep to their planes",
          "[fillet]") {
  struct Corner {
    const char* what;
    TopoDS_Shape solid;
    std::vector<gp_Pnt> middles; // alike a, alike b, the odd one c
    double a, b, c, sign;
  };
  const TopoDS_Shape block =
      BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 0), gp_Pnt(30, 20, 10)).Shape();
  const TopoDS_Shape pocket =
      BRepPrimAPI_MakeBox(gp_Pnt(5, 5, 5), gp_Pnt(25, 15, 20)).Shape();
  const TopoDS_Shape plate =
      BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 0), gp_Pnt(30, 20, 5)).Shape();
  const TopoDS_Shape boss =
      BRepPrimAPI_MakeBox(gp_Pnt(8, 4, 5), gp_Pnt(20, 12, 10)).Shape();
  const std::vector<Corner> corners = {
      {"a pocket's rim",
       BRepAlgoAPI_Cut(block, pocket).Shape(),
       {gp_Pnt(15, 5, 10), gp_Pnt(5, 10, 10), gp_Pnt(5, 5, 7.5)},
       20,
       10,
       5,
       1.0},
      {"a boss's foot",
       BRepAlgoAPI_Fuse(plate, boss).Shape(),
       {gp_Pnt(14, 12, 5), gp_Pnt(20, 8, 5), gp_Pnt(20, 12, 7.5)},
       12,
       8,
       5,
       -1.0},
  };
  const auto volume = [](const TopoDS_Shape& s) {
    return CADShape(s).Volume();
  };
  for (const Corner& k : corners)
    for (const bool moved : {false, true})
      for (const double d : {0.5, 1.0, 2.0}) {
        TopoDS_Shape solid = k.solid;
        std::vector<gp_Pnt> at = k.middles;
        if (moved) {
          solid = BRepBuilderAPI_Transform(solid, Elsewhere(), true).Shape();
          for (gp_Pnt& p : at)
            p.Transform(Elsewhere());
        }
        const double before = volume(solid);
        const double odd = d * d * (k.c - d) / 2;
        const double d3 = d * d * d;
        const double pairA = k.sign * (-d * d * k.a / 2 + odd - d3 / 6);
        const double pairB = k.sign * (-d * d * k.b / 2 + odd - d3 / 6);
        const double three =
            k.sign * (-d * d * (k.a + k.b) / 2 - d3 / 3 + odd - d3 / 12);
        const std::vector<std::pair<std::vector<int>, double>> picks = {
            {{0, 2}, pairA},    {{2, 0}, pairA},    {{1, 2}, pairB},
            {{2, 1}, pairB},    {{0, 1, 2}, three}, {{0, 2, 1}, three},
            {{1, 0, 2}, three}, {{1, 2, 0}, three}, {{2, 0, 1}, three},
            {{2, 1, 0}, three},
        };
        for (const auto& [order, change] : picks) {
          std::vector<gp_Pnt> picked;
          std::string named;
          for (int i : order) {
            picked.push_back(at[i]);
            named += std::to_string(i);
          }
          INFO(k.what << (moved ? ", moved" : "") << ", d " << d << ", edges "
                      << named);
          const Blended out = BlendAt(solid, picked, d, EdgeBlendOp::Chamfer);
          INFO(out.error);
          REQUIRE(out.error.empty());
          CHECK_THAT(out.shape.Volume() - before, WithinAbs(change, 1e-6));
          CHECK(CurvedFaces(out.shape) == 0);
          CHECK(Measure::LooseGap(out.shape).empty());
        }
      }
}

// tests/fuzz/cases/order-7.jsonl: the rim on a shell's open floor, the wall
// edge at its end and an edge of its ceiling, 1 mm. Listed one way the result
// reached 0.296 mm below the floor; both ways it was 0.70 mm3 from the planes'.
TEST_CASE("A chamfer on an open shell's rim stays inside the shell",
          "[fillet]") {
  const TopoDS_Shape shell =
      BRepAlgoAPI_Cut(
          BRepPrimAPI_MakeBox(gp_Pnt(-28.75, -15, 0), gp_Pnt(28.75, 15, 7.5))
              .Shape(),
          BRepPrimAPI_MakeBox(gp_Pnt(-27.35, -13.6, -1),
                              gp_Pnt(27.35, 13.6, 6.1))
              .Shape())
          .Shape();
  const double before = 57.5 * 30 * 7.5 - 54.7 * 27.2 * 6.1;
  std::vector<gp_Pnt> at = {gp_Pnt(0, -13.6, 0), gp_Pnt(27.35, -13.6, 3.05),
                            gp_Pnt(0, 13.6, 6.1)};
  // The rim takes 54.7/2, the ceiling gives as much, and the wall edge's
  // bevel ends on the rim's: (6.1 - 1)/2 - 1/6.
  const double change = 5.1 / 2 - 1.0 / 6;
  for (int turn = 0; turn < 2; turn++) {
    const Blended out = BlendAt(shell, at, 1.0, EdgeBlendOp::Chamfer);
    INFO(out.error);
    REQUIRE(out.error.empty());
    CHECK_THAT(out.shape.Volume(), WithinAbs(before + change, 1e-6));
    glm::dvec3 lo, hi;
    out.shape.GetBoundingBox(lo, hi, /*tight=*/true);
    CHECK_THAT(lo.z, WithinAbs(0.0, 1e-6));
    CHECK_THAT(hi.z, WithinAbs(7.5, 1e-6));
    std::reverse(at.begin(), at.end());
  }
}

// The same corners rounded: the rolling ball's patch is the builder's own and
// does not follow the order the edges are added in.
TEST_CASE("Fillets of a convex and a concave edge ignore the order of picks",
          "[fillet]") {
  const TopoDS_Shape solid =
      BRepAlgoAPI_Cut(
          BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 0), gp_Pnt(30, 20, 10)).Shape(),
          BRepPrimAPI_MakeBox(gp_Pnt(5, 5, 5), gp_Pnt(25, 15, 20)).Shape())
          .Shape();
  const std::vector<gp_Pnt> at = {gp_Pnt(15, 5, 10), gp_Pnt(5, 10, 10),
                                  gp_Pnt(5, 5, 7.5)};
  for (const std::vector<int>& picks :
       {std::vector<int>{0, 2}, {1, 2}, {0, 1, 2}}) {
    std::vector<int> order = picks;
    std::optional<double> first;
    do {
      std::vector<gp_Pnt> picked;
      for (int i : order)
        picked.push_back(at[i]);
      const Blended out = BlendAt(solid, picked, 1.0, EdgeBlendOp::Fillet);
      INFO(out.error);
      REQUIRE(out.error.empty());
      if (!first)
        first = out.shape.Volume();
      CHECK_THAT(out.shape.Volume(), WithinAbs(*first, 1e-6));
    } while (std::next_permutation(order.begin(), order.end()));
  }
}

TEST_CASE("Fillet follows an upstream height edit (the payoff)", "[fillet]") {
  Document doc;
  uint64_t ext = 0;
  BuildRectPrism(doc, ext);
  const ElementRef edge = PickEdge(doc, AtZ(3.0f));
  doc.AddFeature(
      std::make_unique<FilletFeature>("Fillet", std::vector{edge}, 0.5));
  const uint64_t filletId = doc.GetFeature(2)->GetId();
  REQUIRE(doc.Regenerate());

  // Raise the pad: the same top edge (its name is height-independent) gets
  // filleted at the new height.
  auto* pad = dynamic_cast<ExtrudeFeature*>(doc.FindFeatureById(ext));
  REQUIRE(pad != nullptr);
  pad->distance = 5.0;
  REQUIRE(doc.Regenerate());

  const double removed = (1.0 - M_PI / 4.0) * 0.5 * 0.5 * 4.0;
  CHECK_THAT(BodyVolume(doc), WithinRel(4.0 * 4.0 * 5.0 - removed, 1e-3));
  CHECK(doc.GetBodies()[0]
            .elementMap.Resolve(edge.name + ";G" + std::to_string(filletId))
            .has_value());
  // The blend sits at the new top.
  glm::dvec3 mn, mx;
  doc.GetBodies()[0].shape.GetBoundingBox(mn, mx);
  CHECK_THAT(mx.z, WithinAbs(5.0f, 1e-3f));
}

TEST_CASE("A dangling edge ref errors the fillet with reattach info",
          "[fillet]") {
  Document doc;
  uint64_t ext = 0;
  BuildRectPrism(doc, ext);
  // A hole through the pad; fillet its top rim.
  auto* sk = dynamic_cast<SketchFeature*>(doc.GetFeature(0));
  const uint32_t hole = sk->AddEntity(sketch::Circle{{2, 2}, 1.0});
  REQUIRE(doc.Regenerate());
  const ElementRef rim = PickEdge(doc, [](const glm::vec3& p) {
    return std::abs(p.z - 3.0f) < 1e-3f &&
           std::abs(glm::length(glm::vec2(p.x, p.y) - glm::vec2(2, 2)) - 1.0f) <
               1e-3f;
  });
  doc.AddFeature(
      std::make_unique<FilletFeature>("Fillet", std::vector{rim}, 0.2));
  auto* fillet = dynamic_cast<FilletFeature*>(doc.GetFeature(2));
  REQUIRE(doc.Regenerate());

  // Delete the hole: the rim's generating entity is gone; the fillet's ref
  // dangles and regeneration stops with a specific error, never a silent
  // renumber onto some other edge.
  sk->DeleteEntity(hole);
  CHECK_FALSE(doc.Regenerate());
  CHECK(fillet->GetError().find(rim.name) != std::string::npos);
}

TEST_CASE("An impossible radius fails with an error, not a crash", "[fillet]") {
  Document doc;
  uint64_t ext = 0;
  BuildRectPrism(doc, ext);
  const ElementRef edge = PickEdge(doc, AtZ(3.0f));
  doc.AddFeature(
      std::make_unique<FilletFeature>("Fillet", std::vector{edge}, 50.0));
  auto* fillet = dynamic_cast<FilletFeature*>(doc.GetFeature(2));
  CHECK_FALSE(doc.Regenerate());
  CHECK_FALSE(fillet->GetError().empty());
}

TEST_CASE("A failed fillet says WHERE, not just how many", "[fillet]") {
  // The count alone is honest and unactionable. Asked which three contours
  // of eight had failed, a caller could only reason about the model and
  // guess; both times it came up in the smart-speaker port the answer was
  // worth having (four d5.5 holes asked for an R8 rim, then three studs
  // standing across the rims being rounded). OCC knows which contours
  // failed and which edges lie on them.
  Document doc;
  uint64_t ext = 0;
  BuildRectPrism(doc, ext);
  const ElementRef edge = PickEdge(doc, AtZ(3.0f));
  doc.AddFeature(
      std::make_unique<FilletFeature>("Fillet", std::vector{edge}, 50.0));
  auto* fillet = dynamic_cast<FilletFeature*>(doc.GetFeature(2));
  CHECK_FALSE(doc.Regenerate());
  const std::string err = fillet->GetError();
  REQUIRE_FALSE(err.empty());
  // A coordinate, so the offending edge can be found in the model.
  CHECK(err.find("near ") != std::string::npos);
  CHECK(err.find('(') != std::string::npos);
  CHECK(err.find(',') != std::string::npos);
}

TEST_CASE("Fillet radius can be driven by a document parameter", "[fillet]") {
  Document doc;
  uint64_t ext = 0;
  BuildRectPrism(doc, ext);
  REQUIRE(doc.SetParameter("r", "0.5"));
  const ElementRef edge = PickEdge(doc, AtZ(3.0f));
  auto fil = std::make_unique<FilletFeature>("Fillet", std::vector{edge}, 0.1);
  fil->radius.expr = "r";
  doc.AddFeature(std::move(fil));
  REQUIRE(doc.Regenerate());

  const double removed = (1.0 - M_PI / 4.0) * 0.5 * 0.5 * 4.0;
  CHECK_THAT(BodyVolume(doc), WithinRel(4.0 * 4.0 * 3.0 - removed, 1e-3));

  REQUIRE(doc.SetParameter("r", "1.0"));
  REQUIRE(doc.Regenerate());
  const double removed2 = (1.0 - M_PI / 4.0) * 1.0 * 1.0 * 4.0;
  CHECK_THAT(BodyVolume(doc), WithinRel(4.0 * 4.0 * 3.0 - removed2, 1e-3));
}

// docs/modeling/README.md#a-chamfer-across-a-shallow-corner: a chamfer
// along the top of a regular n-gon prism (corners on a circle of radius r)
// is the prism with every edge's bevel plane cut off: a prism of height
// h - d under a frustum whose apothem shrinks from a to a - d, n * tan(pi/n)
// * (a^3 - (a - d)^3) / 3. The same solid is built here a second way, the
// prism intersected with each bevel's half-space. From 63 sides the corners
// turn by less than the 0.1 rad OpenCASCADE's blend builder reads as
// tangent, and it put every corner d * tan(pi / n) along the edge from
// where the planes meet: at 64 sides the body was 0.49 % heavy, heavier
// than the prism it was cut from, with 0.1 mm tolerances to cover it.
TEST_CASE("A chamfer round a many-cornered outline meets at its corners",
          "[fillet][chamfer]") {
  const double r = 30.0, h = 10.0, d = 1.0;
  for (const int n : {16, 32, 64, 128}) {
    INFO(n << " corners");
    std::vector<glm::dvec2> pts;
    for (int i = 0; i < n; i++) {
      const double t = 2.0 * std::numbers::pi * i / n;
      pts.push_back({r * std::cos(t), r * std::sin(t)});
    }
    Document doc;
    auto sk = std::make_unique<SketchFeature>("Polygon", kXY);
    for (int i = 0; i < n; i++)
      sk->AddEntity(sketch::Line{pts[i], pts[(i + 1) % n]});
    doc.AddFeature(std::move(sk));
    doc.AddFeature(std::make_unique<ExtrudeFeature>(
        "Prism", doc.GetFeature(0)->GetId(), h, ExtrudeMode::NewBody));
    REQUIRE(doc.Regenerate());
    const double prism = BodyVolume(doc);
    std::vector<ElementRef> top;
    {
      const Body& body = doc.GetBodies().at(0);
      const auto polylines = body.shape.GenerateEdgePolylines();
      for (size_t e = 0; e < polylines.size(); e++) {
        bool all = polylines[e].size() >= 2;
        for (const auto& p : polylines[e])
          all = all && std::abs(p.z - h) < 1e-3;
        if (all)
          top.push_back({body.createdBy,
                         *body.elementMap.EdgeNameOf(static_cast<int>(e))});
      }
    }
    REQUIRE(top.size() == static_cast<size_t>(n));
    doc.AddFeature(
        std::make_unique<FilletFeature>("Bevel", top, d, EdgeBlendOp::Chamfer));
    REQUIRE(doc.Regenerate());
    INFO(doc.GetFeature(2)->GetError());
    REQUIRE(doc.GetFeature(2)->GetError().empty());
    const CADShape& built = doc.GetBodies().at(0).shape;

    // The closed form.
    const double a = r * std::cos(std::numbers::pi / n);
    const double t = std::tan(std::numbers::pi / n);
    const double closed =
        n * a * a * t * (h - d) + n * t * (a * a * a - std::pow(a - d, 3)) / 3;
    // The prism cut by every bevel's half-space.
    BRepBuilderAPI_MakePolygon outline;
    for (const glm::dvec2& p : pts)
      outline.Add(gp_Pnt(p.x, p.y, 0));
    outline.Close();
    TopoDS_Shape cut =
        BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(outline.Wire()).Face(),
                              gp_Vec(0, 0, h))
            .Shape();
    for (int i = 0; i < n; i++) {
      const double th = 2.0 * std::numbers::pi * (i + 0.5) / n;
      const gp_Dir out(std::cos(th), std::sin(th), 1.0);
      const gp_Pnt on((a - d) * std::cos(th), (a - d) * std::sin(th), h);
      const TopoDS_Face plane =
          BRepBuilderAPI_MakeFace(gp_Pln(on, out), -2 * r, 2 * r, -2 * r, 2 * r)
              .Face();
      const gp_Pnt inside(on.X() - out.X(), on.Y() - out.Y(), on.Z() - out.Z());
      cut = BRepAlgoAPI_Common(cut,
                               BRepPrimAPI_MakeHalfSpace(plane, inside).Solid())
                .Shape();
    }
    const double byPlanes = CADShape(cut).Volume();
    REQUIRE_THAT(byPlanes, WithinRel(closed, 1e-12));

    // Per corner, as the known-bug entry asked it measured.
    CHECK_THAT((prism - built.Volume()) / n,
               WithinRel((prism - closed) / n, 1e-9));
    CHECK_THAT(built.Volume(), WithinRel(closed, 1e-12));
    CHECK(Measure::InvalidReasons(built).empty());
    CHECK(Measure::MaxToleranceMm(built) < 1e-3);
    // n sides, n bevels, top and bottom: a bevel a corner, no corner patch.
    CHECK(doc.GetBodies().at(0).elementMap.names.size() ==
          static_cast<size_t>(2 * n + 2));
  }
}

TEST_CASE("Fillet and chamfer round-trip through JSON (v17)", "[fillet]") {
  const fs::path path = fs::temp_directory_path() / "designer_fillet_test.json";
  double volume = 0.0;
  std::string edgeName;
  {
    Document doc;
    uint64_t ext = 0;
    BuildRectPrism(doc, ext);
    const ElementRef edge = PickEdge(doc, AtZ(3.0f));
    edgeName = edge.name;
    auto fil =
        std::make_unique<FilletFeature>("Fillet", std::vector{edge}, 0.5);
    fil->radius.expr = "0.25 + 0.25";
    doc.AddFeature(std::move(fil));
    doc.AddFeature(std::make_unique<FilletFeature>(
        "Chamfer", std::vector{PickEdge(doc, AtZ(0.0f))}, 0.3,
        EdgeBlendOp::Chamfer));
    REQUIRE(doc.Regenerate());
    volume = BodyVolume(doc);
    REQUIRE(testio::Save(doc, path.string()));
  }
  const auto loaded = testio::Load(path.string());
  REQUIRE(loaded != nullptr);
  auto* fil = dynamic_cast<FilletFeature*>(loaded->GetFeature(2));
  REQUIRE(fil != nullptr);
  CHECK(fil->op == EdgeBlendOp::Fillet);
  CHECK(fil->radius.expr == "0.25 + 0.25");
  REQUIRE(fil->edges.size() == 1);
  CHECK(fil->edges[0].name == edgeName);
  auto* cha = dynamic_cast<FilletFeature*>(loaded->GetFeature(3));
  REQUIRE(cha != nullptr);
  CHECK(cha->op == EdgeBlendOp::Chamfer);
  REQUIRE(loaded->Regenerate());
  CHECK_THAT(loaded->GetBodies().at(0).shape.Volume(), WithinRel(volume, 1e-6));
  fs::remove(path);
}

TEST_CASE("A filleted spline head fused to a turned base names every edge",
          "[fillet][toponaming]") {
  // The chess knight: a closed-spline side outline extruded symmetric and
  // ADDED to a revolved base, then its two side outlines rounded. Every edge
  // must come out named — an unnamed one is invisible to drawings
  // (list_drawing_geometry skips it) and cannot be dimensioned or picked.
  // Much of it hangs off the fallback passes: the closed spline's side face
  // is L-named from the caps' U edges, and the fillet's outline edges are U
  // edges of that face and of the blends.
  Document doc;
  auto base = std::make_unique<SketchFeature>("Base", kXY);
  base->AddRectangle({0, 0}, {19.4f, 14});
  doc.AddFeature(std::move(base));
  auto rev = std::make_unique<RevolveFeature>(
      "Turned", doc.GetFeature(0)->GetId(), 360.0, ExtrudeMode::NewBody);
  rev->axis.kind = AxisRef::Kind::X;
  doc.AddFeature(std::move(rev));

  auto head = std::make_unique<SketchFeature>("Head", kXY);
  sketch::BSpline outline;
  // The knight's side outline (generators/chess/build_piece.py KNIGHT_HEAD),
  // closed by repeating the first pole.
  const std::vector<glm::dvec2> poles = {
      {17, -9},       {26, -10.5f},  {35, -10},   {45, -7.5f}, {51, -5.5f},
      {54.4f, -4.5f}, {54.8f, 2.5f}, {52, 3.2f},  {49, 4},     {44, 9},
      {39, 13.5f},    {35, 14.8f},   {31.5f, 13}, {31, 9},     {33, 5},
      {29, 3},        {23, 5},       {17, 7.5f},  {17, -9}};
  outline.poles = poles;
  head->AddEntity(outline);
  doc.AddFeature(std::move(head));
  auto pad = std::make_unique<ExtrudeFeature>(
      "Head pad", doc.GetFeature(2)->GetId(), 11.0, ExtrudeMode::Add);
  pad->endMode = ExtrudeEnd::Symmetric;
  doc.AddFeature(std::move(pad));
  REQUIRE(doc.Regenerate());
  REQUIRE(doc.GetBodies().size() == 1);

  // The two side outlines: curved edges lying in z = +-5.5, each of two
  // edges (a lone closed spline is built split at its middle parameter).
  std::vector<ElementRef> outlines;
  {
    const Body& body = doc.GetBodies().at(0);
    const auto polys = body.shape.GenerateEdgePolylines();
    for (size_t e = 0; e < polys.size(); e++) {
      const auto& poly = polys[e];
      if (poly.size() < 8 || std::abs(std::abs(poly.front().z) - 5.5f) > 1e-3f)
        continue;
      bool flat = true;
      for (const auto& p : poly)
        flat = flat && std::abs(p.z - poly.front().z) < 1e-3f;
      const std::string* name = body.elementMap.EdgeNameOf(int(e));
      if (flat && name)
        outlines.push_back({body.createdBy, *name});
    }
  }
  REQUIRE(outlines.size() == 4);
  doc.AddFeature(std::make_unique<FilletFeature>("Round", outlines, 1.5));
  REQUIRE(doc.Regenerate());
  const auto* fil = doc.GetFeature(4);
  REQUIRE(fil->GetError().empty());

  const auto names = [](const Document& d) {
    const Body& body = d.GetBodies().at(0);
    const auto polys = body.shape.GenerateEdgePolylines();
    std::vector<std::string> out;
    for (size_t e = 0; e < polys.size(); e++) {
      const std::string* n = body.elementMap.EdgeNameOf(int(e));
      INFO("edge " << e << " from (" << polys[e].front().x << ", "
                   << polys[e].front().y << ", " << polys[e].front().z
                   << ") to (" << polys[e].back().x << ", " << polys[e].back().y
                   << ", " << polys[e].back().z << ")");
      CHECK(n != nullptr);
      out.push_back(n ? *n : "");
    }
    // Names are unique: two edges answering to one name would make a pick
    // resolve to whichever came first.
    std::vector<std::string> sorted = out;
    std::sort(sorted.begin(), sorted.end());
    CHECK(std::adjacent_find(sorted.begin(), sorted.end()) == sorted.end());
    return out;
  };
  const auto first = names(doc);
  // Stable: a from-scratch regeneration names the same edges the same way.
  const Document again(doc);
  CHECK(names(again) == first);
}

namespace {

// A block x 0..6, z from its bottom to 8, y 0..-12: the bottom flat to
// x = 0.8 and rising at `creaseDeg` from there, so its side edge at y = 0 is
// two pieces meeting at a crease of that angle (kernel case
// solidcore/fillets/15437, without the drafted side).
void CreasedBlock(Document& doc, double creaseDeg) {
  const double rise = 5.2 * std::tan(creaseDeg * std::numbers::pi / 180.0);
  auto sk = std::make_unique<SketchFeature>(
      "Section", SketchPlane({0, 0, 0}, {0, -1, 0}, {1, 0, 0}));
  const std::array<glm::dvec2, 5> p = {
      glm::dvec2{0, 0}, {0.8, 0}, {6, rise}, {6, 8}, {0, 8}};
  for (size_t i = 0; i < p.size(); i++)
    sk->AddEntity(sketch::Line{p[i], p[(i + 1) % p.size()]});
  doc.AddFeature(std::move(sk));
  doc.AddFeature(std::make_unique<ExtrudeFeature>(
      "Block", doc.GetFeature(0)->GetId(), 12.0, ExtrudeMode::NewBody));
  REQUIRE(doc.Regenerate());
}

// The side edge's two pieces at y = 0: the long one past the crease, and the
// short one before it.
bool OnSide(const glm::vec3& q) { return std::abs(q.y) < 1e-3f && q.z < 0.6f; }
ElementRef LongPiece(const Document& doc) {
  return PickEdge(
      doc, [](const glm::vec3& q) { return OnSide(q) && q.x > 0.8f - 1e-3f; });
}
ElementRef ShortPiece(const Document& doc) {
  return PickEdge(
      doc, [](const glm::vec3& q) { return OnSide(q) && q.x < 0.8f + 1e-3f; });
}

} // namespace

TEST_CASE("A round that runs on past a crease nobody picked says so",
          "[fillet]") {
  // docs/modeling/README.md#a-blend-that-runs-on-past-a-crease-says-so: the
  // blend builder's tangent walk crosses a crease of up to 5.7 degrees and
  // rounds the edge past it, which nobody picked, and cannot be stopped
  // there. Under the builder's own angular tolerance (0.57 degrees) the two
  // pieces are one smooth run; past it, up to where the builder stops on
  // its own, the round builds as the builder walks it and the feature warns,
  // naming the crease and the edge; past that it ends at the crease.
  const auto round = [](double deg, bool both) {
    Document doc;
    CreasedBlock(doc, deg);
    const double before = doc.GetBodies().at(0).shape.Volume();
    std::vector<ElementRef> edges = {LongPiece(doc)};
    if (both)
      edges.push_back(ShortPiece(doc));
    doc.AddFeature(std::make_unique<FilletFeature>("Round", edges, 0.4));
    const bool built = doc.Regenerate();
    const auto* f = doc.GetFeature(doc.FeatureCount() - 1);
    struct Out {
      bool built;
      std::string error, warning;
      double removed;
      int shortEdges;
    };
    // The short piece, sharp, is still an edge of the body.
    int sharp = 0;
    for (const auto& poly :
         doc.GetBodies().at(0).shape.GenerateEdgePolylines()) {
      bool all = poly.size() >= 2;
      for (const auto& q : poly)
        all = all && std::abs(q.y) < 1e-3f && std::abs(q.z) < 1e-3f &&
              q.x < 0.8f + 1e-3f;
      sharp += all ? 1 : 0;
    }
    return Out{built, f->GetError(), f->GetWarning(),
               before - doc.GetBodies().at(0).shape.Volume(), sharp};
  };
  // The round's spandrel (1 - pi/4) r^2 along the long piece's 5.2 mm
  // (and its run past the end at the crease aside): what one piece removes.
  const double one = (1.0 - std::numbers::pi / 4.0) * 0.16 * 5.2;

  SECTION("0.5 degrees: one smooth run, both pieces rounded, no warning") {
    const auto out = round(0.5, false);
    INFO(out.error << "; removed " << out.removed << " mm3, one piece's "
                   << one);
    REQUIRE(out.built);
    CHECK(out.warning.empty());
    CHECK(out.shortEdges == 0);
    CHECK(out.removed > one * 1.1);
  }
  for (const double deg : {1.0, 3.0}) {
    DYNAMIC_SECTION(deg << " degrees: built past the crease, and said") {
      const auto out = round(deg, false);
      INFO(out.error);
      REQUIRE(out.built);
      CHECK(out.error.empty());
      // The short piece rounded too: more than the long piece's spandrel.
      CHECK(out.shortEdges == 0);
      CHECK(out.removed > one);
      CHECK(out.warning.find("runs on across a crease of " +
                             std::format("{:.3g}", deg) +
                             " degrees at (0.800, "
                             "0.000, 0.000) to edge '") != std::string::npos);
      CHECK(out.warning.find("which is not picked") != std::string::npos);
      // Both picked: both rounded, as asked, and nothing to say.
      const auto both = round(deg, true);
      INFO(both.error);
      CHECK(both.built);
      CHECK(both.warning.empty());
      CHECK(both.shortEdges == 0);
    }
  }
  SECTION("6 degrees: the builder's walk stops there") {
    // Past 0.1 rad the walk does not cross: the long piece is the contour,
    // built as picked, and its end at the crease is the builder's (it eats
    // into the short piece's corner, short of rounding it).
    const auto out = round(6.0, false);
    INFO(out.error << "; removed " << out.removed << " mm3, one piece's "
                   << one);
    REQUIRE(out.built);
    CHECK(out.warning.empty());
    CHECK(out.removed > one);
    CHECK(out.removed < one * 6.0 / 5.2);
  }
}

// A fillet is heavy where its edges meet free-form faces: the builder
// intersects the blend with them at every corner, about a fifth of a second
// each, and a wrench outline of splines held the window for several seconds
// per radius typed. Such a fillet builds off the frame; a box's edges stay
// on it (docs/ui/long-operations.md#heavy-features).
TEST_CASE("A fillet beside spline faces is costed heavy, a box's is not",
          "[fillet][heavy]") {
  const auto allEdges = [](const Document& doc) {
    const Body& b = doc.GetBodies()[0];
    std::vector<ElementRef> refs;
    for (const auto& [index, name] : b.elementMap.edgeNames)
      refs.push_back({b.createdBy, name});
    return refs;
  };

  Document box;
  uint64_t pad = 0;
  BuildRectPrism(box, pad);
  REQUIRE(box.GetBodies().size() == 1);
  const FilletFeature boxFillet("F", allEdges(box), 0.3);
  CHECK(boxFillet.MayBuildOffFrame());
  CHECK(boxFillet.BuildCostS(box.GetBodies(), nullptr) < heavy::kOffFrameS);

  // A slot closed by a spline at each end, extruded.
  Document slot;
  auto sk = std::make_unique<SketchFeature>("Sketch", kXY);
  sk->AddEntity(sketch::Line{{0, 0}, {20, 0}});
  sk->AddEntity(sketch::BSpline{{{20, 0}, {24, 1}, {24, 5}, {20, 6}}});
  sk->AddEntity(sketch::Line{{20, 6}, {0, 6}});
  sk->AddEntity(sketch::BSpline{{{0, 6}, {-4, 5}, {-4, 1}, {0, 0}}});
  slot.AddFeature(std::move(sk));
  slot.AddFeature(std::make_unique<ExtrudeFeature>(
      "Pad", slot.GetFeature(0)->GetId(), 3.0, ExtrudeMode::NewBody));
  REQUIRE(slot.GetBodies().size() == 1);
  const FilletFeature slotFillet("F", allEdges(slot), 0.3);
  CHECK(slotFillet.BuildCostS(slot.GetBodies(), nullptr) >= heavy::kOffFrameS);

  // Edges that are gone cost nothing: the feature fails on the frame,
  // naming them.
  const FilletFeature gone("F", {{pad, "no-such-edge"}}, 0.3);
  CHECK(gone.BuildCostS(box.GetBodies(), nullptr) == 0.0);
}

namespace {
// The body's tolerance, vertices, edges and faces: what check_geometry
// reports as max_tolerance_mm.
double MaxTolerance(const CADShape& s) {
  return ShapeAnalysis_ShapeTolerance().Tolerance(s.GetShape(), 1);
}
} // namespace

// The hinge box's knuckle (generators/hinge_box): a round of its end rim,
// R1.02. The rim's arc runs on, tangentially, into the straight edge of the
// 45-degree flat the knuckle is tangent to, but no body records that the
// knuckle and the flat meet tangentially, and the builder ended the round at
// that vertex instead of running on: 10.08 mm3 removed, a vertex tolerance of
// 1.08 mm, and a solid that crossed itself there. With the continuity
// recorded on the builder's copy the round runs on along the flat's edge,
// as a round of a tangent chain does.
TEST_CASE("A round of a knuckle's rim runs on along the flat it is tangent to",
          "[fillet]") {
  TopoDS_Shape shape;
  BRep_Builder builder;
  REQUIRE(BRepTools::Read(shape,
                          (fs::path(TestSourceDir()) /
                           "tests/fixtures/occ/fillet-knuckle-tangent-run.brep")
                              .string()
                              .c_str(),
                          builder));
  Body body;
  body.createdBy = 1;
  body.shape = CADShape(shape);
  topo::NamePrimitiveElements(body.shape, "1", body.elementMap);
  const double r = 1.02;
  ElementMap map;
  std::string error;
  const CADShape out =
      topo::EdgeBlendNamed(body.shape, body.elementMap, {91},
                           EdgeBlendOp::Fillet, r, 9, map, &error);
  REQUIRE(out.IsValid());
  CHECK(Measure::InvalidReasons(out).empty());
  CHECK(Measure::LooseGap(out).empty());
  CHECK(MaxTolerance(out) < 1e-3);
  // By hand: the corner of a 90-degree edge, r^2 (1 - pi/4), swept round the
  // knuckle's 225-degree, R10.2 rim at its centroid's radius (Pappus; the
  // centroid sits r (10 - 3 pi) / (12 - 3 pi) in from the corner), and along
  // the 4.225 mm of the flat's edge the round runs on to.
  const double section = r * r * (1.0 - std::numbers::pi / 4.0);
  const double inset =
      r * (10.0 - 3.0 * std::numbers::pi) / (12.0 - 3.0 * std::numbers::pi);
  const double arc = 40.0553 / 10.2; // the rim's angle
  const double removed = section * ((10.2 - inset) * arc + 4.22498);
  CHECK_THAT(body.shape.Volume() - out.Volume(), WithinRel(removed, 0.02));
}

namespace {
// A 3.5 mm plate from tests/fixtures/occ, named, and the edges of the
// opening through it on its top face: every edge at z = 3.5 not on the
// plate's outline (its vertex bounds).
std::pair<Body, std::vector<int>> PlateWithOpening(const char* fixture) {
  TopoDS_Shape shape;
  BRep_Builder builder;
  REQUIRE(BRepTools::Read(
      shape,
      (fs::path(TestSourceDir()) / "tests/fixtures/occ" / fixture)
          .string()
          .c_str(),
      builder));
  Body body;
  body.createdBy = 1;
  body.shape = CADShape(shape);
  topo::NamePrimitiveElements(body.shape, "1", body.elementMap);
  TopTools_IndexedMapOfShape vertices, edges;
  TopExp::MapShapes(shape, TopAbs_VERTEX, vertices);
  TopExp::MapShapes(shape, TopAbs_EDGE, edges);
  double lo[2] = {1e30, 1e30}, hi[2] = {-1e30, -1e30};
  for (int i = 1; i <= vertices.Extent(); i++) {
    const gp_Pnt p = BRep_Tool::Pnt(TopoDS::Vertex(vertices(i)));
    for (int k = 0; k < 2; k++) {
      lo[k] = std::min(lo[k], p.Coord(k + 1));
      hi[k] = std::max(hi[k], p.Coord(k + 1));
    }
  }
  const auto onOutline = [&](const gp_Pnt& p) {
    for (int k = 0; k < 2; k++)
      if (std::abs(p.Coord(k + 1) - lo[k]) < 1e-6 ||
          std::abs(p.Coord(k + 1) - hi[k]) < 1e-6)
        return true;
    return false;
  };
  std::vector<int> opening;
  for (int i = 1; i <= edges.Extent(); i++) {
    TopoDS_Vertex a, b;
    TopExp::Vertices(TopoDS::Edge(edges(i)), a, b);
    const gp_Pnt pa = BRep_Tool::Pnt(a), pb = BRep_Tool::Pnt(b);
    if (std::abs(pa.Z() - 3.5) < 1e-6 && std::abs(pb.Z() - 3.5) < 1e-6 &&
        !(onOutline(pa) && onOutline(pb)))
      opening.push_back(i - 1);
  }
  return {std::move(body), std::move(opening)};
}
} // namespace

// The FS car's front side panel (generators/fs_ev): an opening cut as the
// convex hull of the discs round a part passing through it, whose sides
// came down to 4 um where two discs' points nearly met, its top edges
// rounded R3.2 in a 3.5 mm plate. The builder reports success and BRepCheck
// passes it, but where a side is far shorter than the round the builder
// closes the corner with a vertex whose 0.32 mm tolerance reaches the
// plate's other face: a solid that crosses itself, as the self-interference
// check says, and refused for it
// (docs/modeling/README.md#a-blend-that-leaves-a-gap-is-refused). The same
// opening with each side shorter than the round merged into its neighbours
// (the generator's hull) rounds clean.
TEST_CASE("A round of an opening with sides far shorter than it is refused",
          "[fillet]") {
  const Measure::GeometryChecks deep{.tolerances = true, .deep = true};
  {
    auto [body, opening] = PlateWithOpening("fillet-hole-short-sides.brep");
    REQUIRE(opening.size() == 38);
    ElementMap map;
    std::string error;
    const CADShape out =
        topo::EdgeBlendNamed(body.shape, body.elementMap, opening,
                             EdgeBlendOp::Fillet, 3.2, 9, map, &error);
    REQUIRE(out.IsValid());
    CHECK(Measure::InvalidReasons(out).empty()); // BRepCheck passes it
    CHECK_THAT(Measure::LooseGap(out),
               ContainsSubstring("reaches a face it does not bound"));
    const Measure::GeometryReport r = Measure::CheckGeometry(out, deep);
    REQUIRE(r.deep);
    CHECK(r.deep->checked);
    CHECK_THAT(r.deep->reasons.empty() ? std::string() : r.deep->reasons[0],
               ContainsSubstring("self-intersecting"));
    CHECK(r.maxToleranceMm > 0.3);
    // The panel round the car once kept: the tolerance watch fails it on
    // its own, deep check or not
    // (docs/inspect/README.md#geometry-checks).
    REQUIRE_FALSE(r.loose.empty());
    CHECK_FALSE(r.valid);
    CHECK_FALSE(Measure::CheckGeometry(out, {.tolerances = true}).valid);
  }
  {
    auto [body, opening] = PlateWithOpening("fillet-hole-sides-merged.brep");
    REQUIRE(opening.size() == 22);
    ElementMap map;
    std::string error;
    const CADShape out =
        topo::EdgeBlendNamed(body.shape, body.elementMap, opening,
                             EdgeBlendOp::Fillet, 3.2, 9, map, &error);
    REQUIRE(out.IsValid());
    CHECK(Measure::InvalidReasons(out).empty());
    CHECK(Measure::LooseGap(out).empty());
    const Measure::GeometryReport r = Measure::CheckGeometry(out, deep);
    REQUIRE(r.deep);
    CHECK(r.deep->checked);
    CHECK(r.deep->reasons.empty());
    CHECK(r.loose.empty());
    CHECK(r.valid);
  }
}

// The same round as a feature: the refusal says why the size that fits is
// so small -- where the vertex is, the face its tolerance reaches, and the
// sides shorter than the round that make it.
TEST_CASE("A round refused for a loose vertex names it and the short sides",
          "[fillet]") {
  auto doc = std::make_unique<Document>();
  auto imp = std::make_unique<ImportFeature>(
      "Plate", (fs::path(TestSourceDir()) /
                "tests/fixtures/occ/fillet-hole-short-sides.brep")
                   .string());
  imp->keepOrigin = true;
  doc->AddFeature(std::move(imp));
  REQUIRE(doc->Regenerate());
  const uint64_t plate = doc->GetFeature(0)->GetId();
  const Body& body = doc->GetBodies().at(0);
  const auto [fixture, opening] =
      PlateWithOpening("fillet-hole-short-sides.brep");
  REQUIRE(opening.size() == 38);
  std::vector<ElementRef> refs;
  for (const int e : opening) {
    const std::string* name = body.elementMap.EdgeNameOf(e);
    REQUIRE(name != nullptr);
    refs.push_back({plate, *name});
  }
  doc->AddFeature(
      std::make_unique<FilletFeature>("Round", refs, 3.2, EdgeBlendOp::Fillet));
  CHECK_FALSE(doc->Regenerate());
  const std::string why = doc->GetFeature(1)->GetError();
  INFO(why);
  CHECK_THAT(why, ContainsSubstring("the largest radius that fits is"));
  // Where, how far, and the face it reaches.
  CHECK_THAT(why, ContainsSubstring("at 3.2 mm"));
  CHECK_THAT(why, ContainsSubstring("tolerance of 0.3"));
  CHECK_THAT(why, ContainsSubstring("reaches face '1/"));
  CHECK_THAT(why, ContainsSubstring("(0.00412 mm)"));
  // The sides that cause it, and what to do about them.
  CHECK_THAT(why, ContainsSubstring("shorter than the radius"));
  CHECK_THAT(why, ContainsSubstring("merge each into its neighbours"));
}

// golden/v238-snap-hook: the hook's flank edge ends at its root round, on
// the seam where the flank meets that round tangentially. The builder cannot
// end a round there: at every size it closed the end with a vertex whose
// tolerance (1.77 mm at R0.61) reached faces it does not bound, a solid
// that crossed itself, which BRepCheck passed and the part went on with.
// So is the hem-inset golden's relief edge, ending on a bend's tangent line
// (84.7 mm at R0.04; its chamfer BRepCheck fails). Each is refused, naming
// the seam.
TEST_CASE("A round that ends on a tangent seam is refused and names it",
          "[fillet]") {
  struct Case {
    const char* golden;
    const char* edge;
    double radius;
    const char* seam;
  };
  for (const Case& c :
       {Case{"v238-snap-hook.json", "3/flank_front;U3", 0.606881,
             "'3/root_fillet_front' and '3/flank_front' meet tangentially"},
        Case{"v116-hem-inset.json", "3/f1/face4;U3;M3", 0.039887,
             "meet tangentially"}}) {
    for (const EdgeBlendOp op : {EdgeBlendOp::Fillet, EdgeBlendOp::Chamfer}) {
      // The hem's chamfer was refused already: BRepCheck fails it.
      if (op == EdgeBlendOp::Chamfer && c.radius < 0.1)
        continue;
      INFO(c.golden << " "
                    << (op == EdgeBlendOp::Chamfer ? "chamfer" : "fillet"));
      auto doc = testio::Load(std::string(TestSourceDir()) + "/tests/golden/" +
                              c.golden);
      REQUIRE(doc != nullptr);
      REQUIRE(doc->Regenerate());
      const double before = doc->GetBodies().at(0).shape.Volume();
      doc->AddFeature(std::make_unique<FilletFeature>(
          "Round", std::vector<ElementRef>{{2, c.edge}}, c.radius, op));
      CHECK_FALSE(doc->Regenerate());
      const std::string why =
          doc->GetFeature(doc->FeatureCount() - 1)->GetError();
      CHECK_THAT(why, ContainsSubstring(c.seam));
      CHECK_THAT(why, ContainsSubstring("crosses itself"));
      const Body& b = doc->GetBodies().at(0);
      CHECK(b.shape.Volume() == before);
      CHECK(MaxTolerance(b.shape) < 1e-6);
    }
  }
}

// golden/v44-sweep-guide: a chamfer on the sweep's edge leaves a periodic
// B-spline face whose UV bounds cross its seam. The tolerance watch's piece
// boxes cut a B-spline to a face's bounds, and a cut past a B-spline's ends
// read outside its knots (SIGSEGV in Geom_BSplineSurface::segment); such a
// face is now left whole, for the exact distance.
TEST_CASE("The tolerance watch survives a periodic B-spline face across its "
          "seam",
          "[fillet][measure]") {
  auto doc = testio::Load(std::string(TestSourceDir()) +
                          "/tests/golden/v44-sweep-guide.json");
  REQUIRE(doc != nullptr);
  REQUIRE(doc->Regenerate());
  doc->AddFeature(std::make_unique<FilletFeature>(
      "Chamfer", std::vector<ElementRef>{{4, "4/face2;U0"}}, 0.05,
      EdgeBlendOp::Chamfer));
  doc->Regenerate();
  for (const Body& b : doc->GetBodies()) {
    const Measure::GeometryChecks watch{.tolerances = true};
    const Measure::GeometryReport r = Measure::CheckGeometry(b.shape, watch);
    CHECK(r.valid);
  }
}
