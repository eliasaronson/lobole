// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "core/Document.h"
#include "core/Feature.h"
#include "core/SheetMetal.h"
#include "core/drawing/DrawingDimension.h"
#include "core/features/BaseFlangeFeature.h"
#include "core/features/EdgeFlangeFeature.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/FlatPatternFeature.h"
#include "core/features/NormalCutFeature.h"
#include "core/features/RefoldFeature.h"
#include "core/features/SketchFeature.h"
#include "core/features/UnfoldFeature.h"
#include "core/io/ExportDxf.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <Bnd_Box.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <numbers>
#include <sstream>
#include <vector>

using Catch::Matchers::WithinRel;

// NormalCut (docs/sheetmetal/README.md#features): a cut square to the metal
// wherever it lands.
namespace {

constexpr double kT = 1.5;
constexpr double kR = 2.25;
const double kPi = std::numbers::pi;

uint64_t Blank(Document& doc) {
  sheet::SheetMetalRules r;
  r.material = "aluminum_6061_t6";
  r.gauge = "1.5mm";
  r.thickness = kT;
  r.bendRadius = 1.5 * kT; // stated: the table's own is 1.92 t
  doc.SetSheetMetal(r);
  auto sk = std::make_unique<SketchFeature>(
      "Blank",
      SketchPlane(glm::vec3(0, 0, 0), glm::vec3(0, 0, 1), glm::vec3(1, 0, 0)));
  sk->AddEntity(sketch::Line{{0, 0}, {100, 0}, 1});
  sk->AddEntity(sketch::Line{{100, 0}, {100, 60}, 2});
  sk->AddEntity(sketch::Line{{100, 60}, {0, 60}, 3});
  sk->AddEntity(sketch::Line{{0, 60}, {0, 0}, 4});
  doc.AddFeature(std::move(sk));
  doc.AddFeature(std::make_unique<BaseFlangeFeature>(
      "Base", doc.GetFeature(doc.FeatureCount() - 1)->GetId()));
  return doc.GetFeature(doc.FeatureCount() - 1)->GetId();
}

// A 20 mm wall bent up from the top edge along y = 0.
void Wall(Document& doc, uint64_t base) {
  TopTools_IndexedMapOfShape edges;
  const Body& body = doc.GetBodies()[0];
  TopExp::MapShapes(body.shape.GetShape(), TopAbs_EDGE, edges);
  std::string name;
  for (int i = 1; i <= edges.Extent() && name.empty(); ++i) {
    BRepAdaptor_Curve c(TopoDS::Edge(edges(i)));
    const gp_Pnt a = c.Value(c.FirstParameter());
    const gp_Pnt b = c.Value(c.LastParameter());
    if (c.GetType() == GeomAbs_Line && std::abs(a.Y()) < 1e-6 &&
        std::abs(b.Y()) < 1e-6 && std::abs(a.Z() - kT) < 1e-6 &&
        std::abs(b.Z() - kT) < 1e-6)
      if (const std::string* n = body.elementMap.EdgeNameOf(i - 1))
        name = *n;
  }
  REQUIRE_FALSE(name.empty());
  auto f = std::make_unique<EdgeFlangeFeature>(
      "Wall", std::vector<ElementRef>{ElementRef{base, name}}, 20.0, 90.0);
  f->position = FlangePosition::BendOutside;
  doc.AddFeature(std::move(f));
  REQUIRE(doc.GetFeature(doc.FeatureCount() - 1)->GetError().empty());
}

// The same, bent up from the far edge along y = 60.
void FarWall(Document& doc, uint64_t base) {
  TopTools_IndexedMapOfShape edges;
  const Body& body = doc.GetBodies()[0];
  TopExp::MapShapes(body.shape.GetShape(), TopAbs_EDGE, edges);
  std::string name;
  for (int i = 1; i <= edges.Extent() && name.empty(); ++i) {
    BRepAdaptor_Curve c(TopoDS::Edge(edges(i)));
    const gp_Pnt a = c.Value(c.FirstParameter());
    const gp_Pnt b = c.Value(c.LastParameter());
    if (c.GetType() == GeomAbs_Line && std::abs(a.Y() - 60.0) < 1e-6 &&
        std::abs(b.Y() - 60.0) < 1e-6 && std::abs(a.Z() - kT) < 1e-6 &&
        std::abs(b.Z() - kT) < 1e-6)
      if (const std::string* n = body.elementMap.EdgeNameOf(i - 1))
        name = *n;
  }
  REQUIRE_FALSE(name.empty());
  auto f = std::make_unique<EdgeFlangeFeature>(
      "Far wall", std::vector<ElementRef>{ElementRef{base, name}}, 20.0, 90.0);
  f->position = FlangePosition::BendOutside;
  doc.AddFeature(std::move(f));
  REQUIRE(doc.GetFeature(doc.FeatureCount() - 1)->GetError().empty());
}

// A circle sketched on a plane through `origin` facing `normal`.
uint64_t Circle(Document& doc, const glm::vec3& origin, const glm::vec3& normal,
                const glm::vec3& u, glm::vec2 at, double r) {
  auto sk =
      std::make_unique<SketchFeature>("Hole", SketchPlane(origin, normal, u));
  sk->AddEntity(sketch::Circle{at, r, 7});
  doc.AddFeature(std::move(sk));
  return doc.GetFeature(doc.FeatureCount() - 1)->GetId();
}

const Feature& Last(Document& doc) {
  return *doc.GetFeature(doc.FeatureCount() - 1);
}

bool Inside(const Document& doc, const gp_Pnt& p) {
  BRepClass3d_SolidClassifier c(doc.GetBodies()[0].shape.GetShape(), p, 1e-6);
  return c.State() == TopAbs_IN;
}

bool Sound(const Document& doc) {
  return BRepCheck_Analyzer(doc.GetBodies()[0].shape.GetShape()).IsValid() &&
         doc.GetBodies()[0].shape.SolidCount() == 1;
}

} // namespace

TEST_CASE("a normal cut through a panel is a plain hole",
          "[sheetmetal][normalcut]") {
  Document doc;
  Blank(doc);
  const double before = doc.GetBodies()[0].shape.Volume();
  const uint64_t sk =
      Circle(doc, {0, 0, 5}, {0, 0, 1}, {1, 0, 0}, {50, 30}, 3.0);
  doc.AddFeature(std::make_unique<NormalCutFeature>("Cut", sk));
  INFO(Last(doc).GetError());
  REQUIRE(Last(doc).GetError().empty());
  CHECK(Sound(doc));
  // EXACTLY a hole: the profile goes onto the panel as drawn, so the circle
  // stays a circle. It used to be laid down as a sampled polygon — a 380-
  // sided pit that was within a tenth of a percent by volume and wrong in
  // every other way: 383 faces instead of 7, a DXF full of chords, and a
  // cylinder no downstream feature could recognise.
  CHECK_THAT(before - doc.GetBodies()[0].shape.Volume(),
             WithinRel(kPi * 9.0 * kT, 1e-9));
  const TopoDS_Shape& shape = doc.GetBodies()[0].shape.GetShape();
  int faces = 0;
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next())
    ++faces;
  CHECK(faces == 7); // the blank's six, and the bore
  int circles = 0;
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(shape, TopAbs_EDGE, edges);
  for (int i = 1; i <= edges.Extent(); ++i) {
    BRepAdaptor_Curve c(TopoDS::Edge(edges(i)));
    if (c.GetType() == GeomAbs_Circle)
      ++circles;
  }
  CHECK(circles == 2); // the bore's rims, top and bottom
}

TEST_CASE("every hole of a sketch is cut as one body, not one at a time",
          "[sheetmetal][normalcut]") {
  // Twelve holes in ONE sketch against the same twelve one feature at a
  // time: the same body, to the last face. What changed underneath is that
  // the first pays for the ray tree — and for the unfold, where some outline
  // needs it — once instead of twelve times, which took a grill's firebox
  // from 26 s to 3
  // (docs/sheetmetal/README.md#normalcut-shares-its-ray-tree-and-unfolds-only-when-it-must).
  const auto grid = [](int i, int j) {
    return glm::vec2{20.0f + 20.0f * static_cast<float>(i),
                     15.0f + 15.0f * static_cast<float>(j)};
  };
  const auto faceCount = [](const Document& doc) {
    int n = 0;
    for (TopExp_Explorer ex(doc.GetBodies()[0].shape.GetShape(), TopAbs_FACE);
         ex.More(); ex.Next())
      ++n;
    return n;
  };

  Document together;
  const uint64_t base = Blank(together);
  Wall(together, base);
  auto sk = std::make_unique<SketchFeature>(
      "Holes",
      SketchPlane(glm::vec3(0, 0, 5), glm::vec3(0, 0, 1), glm::vec3(1, 0, 0)));
  uint32_t entity = 1;
  for (int i = 0; i < 4; i++)
    for (int j = 0; j < 3; j++)
      sk->AddEntity(sketch::Circle{grid(i, j), 2.0, entity++});
  together.AddFeature(std::move(sk));
  together.AddFeature(std::make_unique<NormalCutFeature>(
      "Holes", together.GetFeature(together.FeatureCount() - 1)->GetId()));
  INFO(Last(together).GetError());
  REQUIRE(Last(together).GetError().empty());
  CHECK(Sound(together));

  Document apart;
  const uint64_t base2 = Blank(apart);
  Wall(apart, base2);
  for (int i = 0; i < 4; i++)
    for (int j = 0; j < 3; j++) {
      const uint64_t one =
          Circle(apart, {0, 0, 5}, {0, 0, 1}, {1, 0, 0}, grid(i, j), 2.0);
      apart.AddFeature(std::make_unique<NormalCutFeature>("Hole", one));
      INFO(Last(apart).GetError());
      REQUIRE(Last(apart).GetError().empty());
    }

  CHECK_THAT(together.GetBodies()[0].shape.Volume(),
             WithinRel(apart.GetBodies()[0].shape.Volume(), 1e-9));
  CHECK(faceCount(together) == faceCount(apart));
  // And they are BORES: twelve cylinders, not twelve sampled pits.
  int bores = 0;
  for (TopExp_Explorer ex(together.GetBodies()[0].shape.GetShape(),
                          TopAbs_FACE);
       ex.More(); ex.Next()) {
    BRepAdaptor_Surface surf(TopoDS::Face(ex.Current()));
    if (surf.GetType() == GeomAbs_Cylinder &&
        std::abs(surf.Cylinder().Radius() - 2.0) < 1e-9)
      ++bores;
  }
  CHECK(bores == 12);
}

TEST_CASE("a normal cut lands on the sheet its sketch looks at",
          "[sheetmetal][normalcut]") {
  // Two walls, and a plane between them that LOOKS at the far one. The cut
  // used to land on whichever wall was nearer the plane, either side of it,
  // so a port sketched inside a firebox facing its front wall came out in
  // the back wall — 1.5 mm nearer — with nothing said about it.
  Document doc;
  const uint64_t base = Blank(doc);
  Wall(doc, base);
  FarWall(doc, base);
  const double before = doc.GetBodies()[0].shape.Volume();
  // At y = 40 the far wall (y = 60) is 20 away and the near one (y = 0) is
  // 40 — and the sketch faces the near one.
  const uint64_t sk =
      Circle(doc, {0, 40, 0}, {0, -1, 0}, {1, 0, 0}, {50, 10}, 3.0);
  doc.AddFeature(std::make_unique<NormalCutFeature>("Cut", sk));
  INFO(Last(doc).GetError());
  REQUIRE(Last(doc).GetError().empty());
  CHECK(Sound(doc));
  CHECK_THAT(before - doc.GetBodies()[0].shape.Volume(),
             WithinRel(kPi * 9.0 * kT, 1e-9));
  CHECK_FALSE(Inside(doc, gp_Pnt(50, -kT / 2, 10))); // cut here
  // ... and the far wall, whichever side of y = 60 it bent to, is untouched.
  Bnd_Box box;
  BRepBndLib::Add(doc.GetBodies()[0].shape.GetShape(), box);
  double lo[3], hi[3];
  box.Get(lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]);
  CHECK(Inside(doc, gp_Pnt(50, hi[1] - kT / 2, 10)));
}

TEST_CASE("a normal cut makes every hole its sketch holds",
          "[sheetmetal][normalcut]") {
  // Three circles for three burner ports. Only the first was cut — silently,
  // so the part looked finished and two burners passed through solid steel,
  // which nothing but a clash sweep would ever have noticed.
  Document doc;
  Blank(doc);
  const double before = doc.GetBodies()[0].shape.Volume();
  auto sk = std::make_unique<SketchFeature>(
      "Ports",
      SketchPlane(glm::vec3(0, 0, 5), glm::vec3(0, 0, 1), glm::vec3(1, 0, 0)));
  sk->AddEntity(sketch::Circle{{25, 30}, 4.0, 1});
  sk->AddEntity(sketch::Circle{{50, 30}, 4.0, 2});
  sk->AddEntity(sketch::Circle{{75, 30}, 4.0, 3});
  doc.AddFeature(std::move(sk));
  const uint64_t ports = doc.GetFeature(doc.FeatureCount() - 1)->GetId();
  doc.AddFeature(std::make_unique<NormalCutFeature>("Ports", ports));
  INFO(Last(doc).GetError());
  REQUIRE(Last(doc).GetError().empty());
  CHECK(Sound(doc));
  CHECK_THAT(before - doc.GetBodies()[0].shape.Volume(),
             WithinRel(3.0 * kPi * 16.0 * kT, 1e-9));
}

TEST_CASE("a normal cut through a bend is square to the metal",
          "[sheetmetal][normalcut]") {
  // Looking straight down on the bend, a 0.6 mm hole whose middle sits over
  // the inside of the bend at y = -1.5 — clear of the wall's footprint, which
  // starts at y = -2.25 and would otherwise be what the outline lands on.
  // Square to the metal, the hole is as wide along the bend at the OUTSIDE of
  // it as at the inside, on the same radial line; cut straight down, it is not.
  const double phi = std::asin(1.5 / kR);
  const gp_Dir radial(0.0, -std::sin(phi), -std::cos(phi));
  const gp_Pnt axis(50.45, 0.0, kT + kR);
  const gp_Pnt outside = axis.Translated(gp_Vec(radial) * (kR + kT - 0.05));
  const gp_Pnt insideFace = axis.Translated(gp_Vec(radial) * (kR + 0.05));

  SECTION("normal") {
    Document doc;
    const uint64_t base = Blank(doc);
    Wall(doc, base);
    REQUIRE(Inside(doc, outside));
    const uint64_t sk =
        Circle(doc, {0, 0, 30}, {0, 0, -1}, {1, 0, 0}, {50, 1.5}, 0.6);
    doc.AddFeature(std::make_unique<NormalCutFeature>("Cut", sk));
    INFO(Last(doc).GetError());
    REQUIRE(Last(doc).GetError().empty());
    CHECK(Sound(doc));
    CHECK_FALSE(Inside(doc, insideFace));
    CHECK_FALSE(Inside(doc, outside));
    // And the part still knows its bend, and still lays flat.
    REQUIRE(doc.GetBodies()[0].bends.size() == 1);
    CHECK_FALSE(doc.GetBodies()[0].bends[0].flat);
    doc.AddFeature(std::make_unique<FlatPatternFeature>("Flat", base));
    INFO(Last(doc).GetError());
    CHECK(Last(doc).GetError().empty());
  }
  SECTION("straight down, for contrast") {
    Document doc;
    const uint64_t base = Blank(doc);
    Wall(doc, base);
    const uint64_t sk =
        Circle(doc, {0, 0, 30}, {0, 0, -1}, {1, 0, 0}, {50, 1.5}, 0.6);
    auto cut =
        std::make_unique<ExtrudeFeature>("Cut", sk, 10.0, ExtrudeMode::Cut);
    cut->endMode = ExtrudeEnd::ThroughAll;
    doc.AddFeature(std::move(cut));
    REQUIRE(Last(doc).GetError().empty());
    CHECK_FALSE(Inside(doc, insideFace));
    CHECK(Inside(doc, outside)); // slanted: the outside of the bend is left
  }
}

TEST_CASE("a normal cut refuses what it cannot make",
          "[sheetmetal][normalcut]") {
  SECTION("an outline that lands on nothing") {
    Document doc;
    Blank(doc);
    const uint64_t sk =
        Circle(doc, {0, 0, 5}, {0, 0, 1}, {1, 0, 0}, {500, 500}, 3.0);
    doc.AddFeature(std::make_unique<NormalCutFeature>("Cut", sk));
    CHECK(Last(doc).GetError().find("does not land") != std::string::npos);
  }
  SECTION("an outline that lands on two parts of the sheet") {
    // Wide enough that, from above, part of it sees the top of the wall.
    Document doc;
    const uint64_t base = Blank(doc);
    Wall(doc, base);
    const uint64_t sk =
        Circle(doc, {0, 0, 30}, {0, 0, -1}, {1, 0, 0}, {50, 1.5}, 1.0);
    doc.AddFeature(std::make_unique<NormalCutFeature>("Cut", sk));
    CHECK(Last(doc).GetError().find("more than one part") != std::string::npos);
  }
  SECTION("a body lying flat") {
    Document doc;
    const uint64_t base = Blank(doc);
    Wall(doc, base);
    doc.AddFeature(std::make_unique<UnfoldFeature>("Unfold", base));
    REQUIRE(Last(doc).GetError().empty());
    const uint64_t sk =
        Circle(doc, {0, 0, 5}, {0, 0, 1}, {1, 0, 0}, {50, 30}, 3.0);
    doc.AddFeature(std::make_unique<NormalCutFeature>("Cut", sk));
    CHECK(Last(doc).GetError().find("refold them first") != std::string::npos);
  }
}

namespace {

// A closed polygon sketched on `plane` through the world points `corners`,
// each taken onto the plane along its normal.
uint64_t Polygon(Document& doc, const SketchPlane& plane,
                 const std::vector<glm::dvec3>& corners) {
  auto sk = std::make_unique<SketchFeature>("Notch", plane);
  uint32_t id = 1;
  for (size_t i = 0; i < corners.size(); ++i) {
    const glm::dvec2 a = plane.WorldToPlane(corners[i]);
    const glm::dvec2 b = plane.WorldToPlane(corners[(i + 1) % corners.size()]);
    sk->AddEntity(sketch::Line{a, b, id++});
  }
  doc.AddFeature(std::move(sk));
  return doc.GetFeature(doc.FeatureCount() - 1)->GetId();
}

// What a flat body writes on a DXF's bend layers, counted.
size_t BendLinesInDxf(const Body& flat, const std::string& name) {
  const std::filesystem::path path =
      std::filesystem::temp_directory_path() / name;
  REQUIRE(
      dxf::WriteFlatPattern({flat.shape, flat.bends}, path.string()).empty());
  std::stringstream text;
  text << std::ifstream(path).rdbuf();
  size_t n = 0;
  for (const std::string needle :
       {"LINE\n8\nBEND_UP\n", "LINE\n8\nBEND_DOWN\n"})
    for (size_t at = text.str().find(needle); at != std::string::npos;
         at = text.str().find(needle, at + 1))
      ++n;
  std::filesystem::remove(path);
  return n;
}

} // namespace

TEST_CASE("a cut corner a hair from a bend line flattens or is refused",
          "[sheetmetal][normalcut]") {
  // The wall bends up off y = 0, so the panel's tangent line runs along
  // y = 0 and the bend lies at y < 0. A cut whose corner stops 0.001 mm short
  // of that line leaves a sliver of panel the unfolder's tangent-plane split
  // has to keep with the panel, a micron wide.
  const double hair = 1e-3;
  const glm::dvec3 top(0, 0, 1);

  SECTION("a corner on the panel side") {
    Document doc;
    const uint64_t base = Blank(doc);
    Wall(doc, base);
    const double before = doc.GetBodies()[0].shape.Volume();
    // One corner near the line, the edge beside it leaning away.
    const std::vector<glm::dvec3> quad{
        {40, hair, 0}, {60, 3, 0}, {60, 10, 0}, {40, 10, 0}};
    const uint64_t sk =
        Polygon(doc, SketchPlane(glm::dvec3(0, 0, 5), top, {1, 0, 0}), quad);
    doc.AddFeature(std::make_unique<NormalCutFeature>("Cut", sk));
    INFO(Last(doc).GetError());
    REQUIRE(Last(doc).GetError().empty());
    CHECK(Sound(doc));
    const double area = 20.0 * (10.0 - hair) - 0.5 * 20.0 * (3.0 - hair);
    CHECK_THAT(before - doc.GetBodies()[0].shape.Volume(),
               WithinRel(area * kT, 1e-6));
    const double folded = doc.GetBodies()[0].shape.Volume();

    doc.AddFeature(std::make_unique<FlatPatternFeature>("Flat", base));
    const std::string& why = Last(doc).GetError();
    INFO(why);
    if (why.empty()) {
      CHECK(Sound(doc));
      // Flattening keeps the metal: the bend's sector becomes a strip of
      // the same neutral length, which differs from it by the K offset.
      const BendRegion& b = doc.GetBodies()[0].bends[0];
      const double sector =
          0.5 * b.angle * ((kR + kT) * (kR + kT) - kR * kR) * b.width;
      const double strip = b.allowance * kT * b.width;
      CHECK_THAT(doc.GetBodies()[0].shape.Volume(),
                 WithinRel(folded - sector + strip, 1e-6));
    } else {
      CHECK(why.find("corner") != std::string::npos);
      CHECK(why.find("flattening failed") == std::string::npos);
    }
  }
  SECTION("the same cut, unfolded and refolded") {
    Document doc;
    const uint64_t base = Blank(doc);
    Wall(doc, base);
    const std::vector<glm::dvec3> quad{
        {40, hair, 0}, {60, 3, 0}, {60, 10, 0}, {40, 10, 0}};
    const uint64_t sk =
        Polygon(doc, SketchPlane(glm::dvec3(0, 0, 5), top, {1, 0, 0}), quad);
    doc.AddFeature(std::make_unique<NormalCutFeature>("Cut", sk));
    REQUIRE(Last(doc).GetError().empty());
    const double folded = doc.GetBodies()[0].shape.Volume();
    doc.AddFeature(std::make_unique<UnfoldFeature>("Unfold", base));
    const uint64_t unfold = Last(doc).GetId();
    const std::string unfoldWhy = Last(doc).GetError();
    INFO(unfoldWhy);
    if (unfoldWhy.empty()) {
      doc.AddFeature(std::make_unique<RefoldFeature>("Refold", unfold));
      INFO(Last(doc).GetError());
      REQUIRE(Last(doc).GetError().empty());
      CHECK(Sound(doc));
      CHECK_THAT(doc.GetBodies()[0].shape.Volume(), WithinRel(folded, 1e-6));
    } else {
      CHECK(unfoldWhy.find("corner") != std::string::npos);
      CHECK(unfoldWhy.find("flattening failed") == std::string::npos);
    }
  }
  SECTION("a cut across the whole bend is still one bend") {
    // Looked at along the bend's bisector, from inside its curve, the
    // outline lands on the panel, on the bend across its whole sweep, and on
    // the wall: a notch right through the bend, its panel-side corner a hair
    // short of the tangent line.
    Document doc;
    const uint64_t base = Blank(doc);
    Wall(doc, base);
    const double a = std::sqrt(0.5);
    const glm::dvec3 axis(50, 0, kT + kR);
    const glm::dvec3 look(0, -a, -a); // toward the bend's middle
    const SketchPlane plane(axis - look * 10.0, look, {1, 0, 0});
    // Panel-side corners on the panel, a hair and 3 mm from the line; the
    // others carried well past the bend onto the wall.
    const glm::dvec3 nearCorner(45, hair, kT);
    const glm::dvec3 farCorner(55, 3, kT);
    const glm::dvec3 onWall(0, -kR, kT + kR + 6);
    const std::vector<glm::dvec3> quad{nearCorner,
                                       farCorner,
                                       {55, onWall.y, onWall.z},
                                       {45, onWall.y, onWall.z}};
    const uint64_t sk = Polygon(doc, plane, quad);
    const double before = doc.GetBodies()[0].shape.Volume();
    doc.AddFeature(std::make_unique<NormalCutFeature>("Notch", sk));
    INFO(Last(doc).GetError());
    REQUIRE(Last(doc).GetError().empty());
    CHECK(Sound(doc));
    CHECK(doc.GetBodies()[0].shape.Volume() < before);
    // Right through the bend: its middle, at the notch, is gone, and beside
    // the notch it is still there.
    const glm::dvec3 mid = axis + look * (kR + kT / 2.0);
    CHECK_FALSE(Inside(doc, gp_Pnt(50, mid.y, mid.z)));
    CHECK(Inside(doc, gp_Pnt(30, mid.y, mid.z)));
    REQUIRE(doc.GetBodies()[0].bends.size() == 1);

    doc.AddFeature(std::make_unique<FlatPatternFeature>("Flat", base));
    const std::string& why = Last(doc).GetError();
    INFO(why);
    if (why.empty()) {
      CHECK(Sound(doc));
      const Body& flat = doc.GetBodies()[0];
      CHECK(flat.bends.size() == 1);
      CHECK(BendLinesInDxf(flat, "designer_notched_bend.dxf") == 1);
      CHECK_FALSE(drawing::BendTableText(doc, "", {0, 0, -1}).empty());
    } else {
      CHECK(why.find("corner") != std::string::npos);
      CHECK(why.find("flattening failed") == std::string::npos);
    }
  }
}
