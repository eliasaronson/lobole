// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// A section through surfaces that bound no material says so, and never
// answers an area of 0 (docs/inspect/README.md#a-section-of-open-surfaces).

#include "TestPaths.h"
#include "core/Document.h"
#include "core/Measure.h"
#include "core/MeasureExtents.h"
#include "core/PartMeasures.h"
#include "core/features/ImportFeature.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <STEPControl_Writer.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Shell.hxx>

#include <filesystem>
#include <memory>
#include <numbers>
#include <string>
#include <vector>

namespace fs = std::filesystem;
using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;
using nlohmann::json;

namespace {

constexpr double kPi = std::numbers::pi;

TopoDS_Shape Box(double x, double size, double z = 0.0, double h = 30.0) {
  return BRepPrimAPI_MakeBox(gp_Pnt(x - size / 2, -size / 2, z), size, size, h)
      .Shape();
}

TopoDS_Shape Rod(double r) { return BRepPrimAPI_MakeCylinder(r, 30.0).Shape(); }

// The solid's faces as a shell of its own: the first `drop` of them missing.
TopoDS_Shape Surfaces(const TopoDS_Shape& solid, int drop) {
  BRep_Builder b;
  TopoDS_Shell shell;
  b.MakeShell(shell);
  int k = 0;
  for (TopExp_Explorer ex(solid, TopAbs_FACE); ex.More(); ex.Next())
    if (k++ >= drop)
      b.Add(shell, ex.Current());
  shell.Closed(drop == 0);
  return shell;
}

TopoDS_Shape Together(const std::vector<TopoDS_Shape>& parts) {
  BRep_Builder b;
  TopoDS_Compound c;
  b.MakeCompound(c);
  for (const TopoDS_Shape& s : parts)
    b.Add(c, s);
  return c;
}

// Written and read back as a vendor's part is: one product, so one body. A
// compound as a .brep, for the STEP writer makes an assembly of it.
void Import(Document& doc, const std::string& name, const TopoDS_Shape& shape) {
  const fs::path dir = fs::temp_directory_path() / "lobole-section-open-test";
  fs::create_directories(dir);
  const bool compound = shape.ShapeType() == TopAbs_COMPOUND;
  const std::string path =
      (dir / (name + (compound ? ".brep" : ".step"))).string();
  if (compound) {
    REQUIRE(BRepTools::Write(shape, path.c_str()));
  } else {
    STEPControl_Writer w;
    REQUIRE(w.Transfer(shape, STEPControl_AsIs) == IFSelect_RetDone);
    REQUIRE(w.Write(path.c_str()) == IFSelect_RetDone);
  }
  const size_t before = doc.GetBodies().size();
  doc.AddFeature(std::make_unique<ImportFeature>(name, path));
  REQUIRE(doc.GetBodies().size() == before + 1);
}

partmeasure::Section At(const Document& doc, double z, bool enclosed = false) {
  return partmeasure::SectionOf(doc.GetBodies(), {0, 0, z}, {0, 0, 1},
                                enclosed);
}

json Measured(const std::string& of) {
  return {{"of", of}, {"base_plane", "xy"}, {"offset", 10.0}};
}

} // namespace

TEST_CASE("A section of open surfaces has no area, not an area of 0",
          "[measure][import]") {
  Document doc;
  Import(doc, "Damper", Surfaces(Box(0, 20), 1));
  REQUIRE(doc.GetBodies()[0].shape.OpenPieces() > 0);

  const partmeasure::Section s = At(doc, 10.0);
  CHECK_FALSE(s.area.has_value());
  CHECK(s.openBodies == std::vector<std::string>{"Damper"});
  CHECK_THAT(s.openNote, ContainsSubstring("'Damper' is open") &&
                             ContainsSubstring("this cut has no area"));
  // It still has a size: the extents are of its curves.
  const auto e =
      Measure::SectionExtentsOf(doc.GetBodies(), {0, 0, 10}, {0, 0, 1}, {});
  REQUIRE(e);
  CHECK_THAT(e->length, WithinAbs(20.0, 1e-6));

  // What it rings is as unknown.
  const partmeasure::Section ring = At(doc, 10.0, true);
  CHECK_FALSE(ring.enclosed.has_value());
  CHECK_THAT(ring.enclosedNote, ContainsSubstring("not measured"));

  // A requirement on it is refused with the body's name: an at_most bound
  // would pass on 0.
  for (const char* of : {"material", "enclosed"})
    CHECK_THROWS_WITH(partmeasure::SectionAreaMeasure(doc, Measured(of)),
                      ContainsSubstring("'Damper' is open"));

  // A plane that misses it cuts nothing, which is an area of 0.
  const partmeasure::Section miss = At(doc, 99.0);
  REQUIRE(miss.area);
  CHECK(*miss.area == 0.0);
  CHECK(miss.openBodies.empty());
}

TEST_CASE("Beside an open body, the solids' area is theirs and says so",
          "[measure][import]") {
  Document doc;
  Import(doc, "Damper", Surfaces(Box(0, 20), 1));
  Import(doc, "Block", Box(100, 10));
  const partmeasure::Section s = At(doc, 10.0);
  REQUIRE(s.area);
  CHECK_THAT(*s.area, WithinRel(100.0, 1e-9));
  CHECK(s.openBodies == std::vector<std::string>{"Damper"});
  CHECK_THAT(s.openNote, ContainsSubstring("the other bodies' alone"));
  // The sum without it is not the part's area, so no requirement reads it;
  // naming the block alone measures it.
  json m = Measured("material");
  CHECK_THROWS_WITH(partmeasure::SectionAreaMeasure(doc, m),
                    ContainsSubstring("'Damper' is open"));
  m["bodies"] = {"Block"};
  CHECK_THAT(partmeasure::SectionAreaMeasure(doc, m).value,
             WithinRel(100.0, 1e-9));

  // Open surfaces and a solid in ONE body: the body is open.
  Document mixed;
  Import(mixed, "Both",
         Together({Surfaces(Box(0, 20), 1), Box(100, 10, 0, 5)}));
  CHECK(At(mixed, 3.0).openBodies == std::vector<std::string>{"Both"});
  // Its solid's 100 mm² is not its area, and not an area to answer.
  CHECK_FALSE(At(mixed, 3.0).area.has_value());
}

TEST_CASE("Watertight surfaces are measured as the material they bound",
          "[measure][import]") {
  Document doc;
  Import(doc, "Rod", Surfaces(Rod(8.0), 0));
  const partmeasure::Section s = At(doc, 10.0);
  INFO(s.openNote);
  REQUIRE(s.area);
  CHECK_THAT(*s.area, WithinRel(kPi * 64.0, 1e-6));
  CHECK(s.openBodies.empty());
  const auto regions = Measure::CrossSectionRegions(doc.GetBodies(), {0, 0, 10},
                                                    {0, 0, 1}, false);
  REQUIRE(regions);
  REQUIRE(regions->size() == 1);
  CHECK_THAT(regions->front().area, WithinRel(kPi * 64.0, 1e-6));
  CHECK_THAT(partmeasure::SectionAreaMeasure(doc, Measured("material")).value,
             WithinRel(kPi * 64.0, 1e-6));

  // Two side by side add up; one inside the other is a cavity or a second
  // part, which the surfaces do not say, so it is not guessed.
  Document two;
  Import(two, "Pair",
         Together({Surfaces(Box(0, 20), 0), Surfaces(Box(50, 10), 0)}));
  REQUIRE(At(two, 10.0).area);
  CHECK_THAT(*At(two, 10.0).area, WithinRel(500.0, 1e-9));
  Document nested;
  Import(nested, "Shells",
         Together({Surfaces(Box(0, 20), 0), Surfaces(Box(0, 10, 5, 20), 0)}));
  CHECK_FALSE(At(nested, 10.0).area.has_value());
  CHECK(At(nested, 10.0).openBodies == std::vector<std::string>{"Shells"});
}
