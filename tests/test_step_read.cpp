// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// What the STEP reader makes of files other systems wrote
// (docs/interchange/README.md#what-the-reader-does-to-a-step). Each file is
// written here, so none of these needs the corpus fetched.

#include "cad/CADKernel.h"
#include "cad/StepRead.h"
#include "cad/XcafDocument.h"
#include "core/Document.h"
#include "core/features/ImportFeature.h"
#include "core/io/ImportAssembly.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrim_Cylinder.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Geom_Line.hxx>
#include <Interface_Static.hxx>
#include <STEPCAFControl_Writer.hxx>
#include <STEPControl_Writer.hxx>
#include <TDataStd_Name.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>

#include <gp_Ax2.hxx>
#include <gp_Lin.hxx>
#include <gp_Pln.hxx>

#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <string>
#include <vector>

using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

std::string TempFile(const std::string& name) {
  return (std::filesystem::temp_directory_path() / ("lobole_read_" + name))
      .string();
}

// A process-wide STEP parameter for one scope.
class StaticValue {
public:
  StaticValue(const char* name, int value)
      : m_name(name), m_was(Interface_Static::IVal(name)) {
    Interface_Static::SetIVal(name, value);
  }
  ~StaticValue() { Interface_Static::SetIVal(m_name, m_was); }

private:
  const char* m_name;
  int m_was;
};

// The largest parameter any straight edge of `shape` runs to.
double FarthestLine(const TopoDS_Shape& shape) {
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(shape, TopAbs_EDGE, edges);
  double far = 0.0;
  for (int i = 1; i <= edges.Extent(); i++) {
    double a = 0.0, b = 0.0;
    const Handle(Geom_Curve) c = BRep_Tool::Curve(TopoDS::Edge(edges(i)), a, b);
    if (!Handle(Geom_Line)::DownCast(c).IsNull())
      far = std::max({far, std::abs(a), std::abs(b)});
  }
  return far;
}

} // namespace

// nist_stc_07's cones: each generator a LINE from a point 2500 km away,
// given to the file's digits, so it misses its faces by a little over the
// confusion distance. The body was valid where the reader put it and came
// out "unorientable" wherever it was placed, an identity placement included.
TEST_CASE("a STEP edge on a line from far away is valid wherever the body is "
          "placed",
          "[kernel][import]") {
  constexpr double kFar = 2.5e6;
  TopoDS_Shape wedge =
      BRepPrimAPI_MakeCone(6.0, 4.0, 3.0, 0.25 * 3.14159265358979).Shape();
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(wedge, TopAbs_EDGE, edges);
  BRep_Builder builder;
  int lines = 0;
  for (int i = 1; i <= edges.Extent(); i++) {
    const TopoDS_Edge e = TopoDS::Edge(edges(i));
    double a = 0.0, b = 0.0;
    const auto line = Handle(Geom_Line)::DownCast(BRep_Tool::Curve(e, a, b));
    if (line.IsNull())
      continue;
    const gp_Dir along = line->Lin().Direction();
    const gp_Dir aside = gp_Ax2(gp_Pnt(), along).XDirection();
    const gp_Pnt from =
        line->Value(-kFar).Translated(gp_Vec(aside) * (1.2e-7 + 2e-8 * lines));
    builder.UpdateEdge(e, new Geom_Line(from, along), TopLoc_Location(), 1e-6);
    builder.Range(e, a + kFar, b + kFar, /*Only3d=*/Standard_True);
    lines++;
  }
  REQUIRE(lines >= 6);
  const std::string path = TempFile("far_line.step");
  {
    // The curves alone, as the file has them.
    STEPControl_Writer init; // makes the parameter exist
    const StaticValue pcurves("write.surfacecurve.mode", 0);
    REQUIRE(CADKernel::Instance().SaveSTEP(path, {CADShape(wedge)}));
  }

  CADKernel::ImportedModel model;
  REQUIRE(CADKernel::Instance().LoadSTEPStructured(path, model));
  std::filesystem::remove(path);
  REQUIRE(model.products.size() == 1);
  const CADShape& read = model.products[0].shape;
  CHECK(FarthestLine(read.GetShape()) < 100.0);
  CHECK_THAT(read.Volume(), WithinRel(CADShape(wedge).Volume(), 1e-7));
  int invalid = 0;
  for (int k = 0; k < 24; k++) {
    const glm::dmat4 pose = glm::rotate(
        glm::translate(glm::dmat4(1.0), glm::dvec3(3.0 * k, -k, 0.5 * k)),
        glm::radians(15.0 * k), glm::normalize(glm::dvec3(1.0, 0.3 * k, 2.0)));
    if (!BRepCheck_Analyzer(read.Transformed(pose).GetShape()).IsValid())
      invalid++;
  }
  CHECK(invalid == 0);
}

namespace {

// One Import of `path` in a fresh part, regenerated.
std::unique_ptr<Document> ImportOne(const std::string& path,
                                    bool splitShells = false) {
  auto doc = std::make_unique<Document>();
  auto f = std::make_unique<ImportFeature>("imp", path);
  f->keepOrigin = true;
  f->splitShells = splitShells;
  doc->AddFeature(std::move(f));
  return doc;
}

// A half round, open: the divergence theorem gives it a volume it does not
// have, where a flat sheet's comes out at none.
TopoDS_Shape HalfRound() {
  return BRepPrimAPI_MakeCylinder(4.0, 12.0, 3.14159265358979)
      .Cylinder()
      .LateralFace();
}

// A flat square 20 mm across at `z`.
TopoDS_Shape Sheet(double z) {
  return BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(0, 0, z), gp_Dir(0, 0, 1)), 5.0,
                                 25.0, 5.0, 25.0)
      .Shape();
}

struct Named {
  std::string name;
  TopoDS_Shape shape;
};

// `shapes` as products of their own: beside each other, or the components of
// one assembly.
void WriteProducts(const std::vector<Named>& shapes, bool assembly,
                   const std::string& path) {
  XcafDocument doc;
  Handle(XCAFDoc_ShapeTool) tool = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
  const TDF_Label top = assembly ? tool->NewShape() : TDF_Label();
  if (assembly)
    TDataStd_Name::Set(top, "Top");
  for (const Named& n : shapes) {
    const TDF_Label label = tool->AddShape(n.shape, Standard_False);
    TDataStd_Name::Set(label, n.name.c_str());
    if (assembly)
      TDataStd_Name::Set(tool->AddComponent(top, label, TopLoc_Location()),
                         n.name.c_str());
  }
  tool->UpdateAssemblies();
  STEPCAFControl_Writer writer;
  REQUIRE(writer.Transfer(doc.Get(), STEPControl_AsIs));
  REQUIRE(writer.Write(path.c_str()) == IFSelect_RetDone);
}

} // namespace

// nist_ftc_09 and nist_ftc_10: the solid, and beside it the surfaces it was
// made from. They came in as an open body wherever the divergence theorem
// gave them a volume, and mass_properties refused the part.
TEST_CASE("a STEP's surfaces beside its solid are left out by what they are, "
          "and named",
          "[kernel][import]") {
  const TopoDS_Shape box = BRepPrimAPI_MakeBox(10.0, 20.0, 30.0).Shape();
  const std::string path = TempFile("loose.step");
  WriteProducts({{"Block", box},
                 {"Datum round", HalfRound()},
                 {"Flat plane", Sheet(0.0)}},
                /*assembly=*/false, path);

  const auto doc = ImportOne(path);
  const Feature& imp = *doc->GetFeature(0);
  INFO(imp.GetError() << imp.GetWarning());
  REQUIRE(doc->GetBodies().size() == 1);
  CHECK_THAT(doc->GetBodies()[0].shape.Volume(), WithinRel(6000.0, 1e-9));
  CHECK(imp.GetWarning().find("skipped 2 of 3") != std::string::npos);
  CHECK(imp.GetWarning().find("\"Datum round\" (a surface, not a solid)") !=
        std::string::npos);
  // Asked for, they come.
  CHECK(ImportOne(path, /*splitShells=*/true)->GetBodies().size() == 3);

  // As an assembly: one part, and the same words. One placement, so an
  // import that chooses for itself makes a part of it.
  CADKernel::ImportedModel model;
  REQUIRE(CADKernel::Instance().LoadSTEPStructured(path, model));
  CHECK(model.Placements() == 1);
  const std::string dir = TempFile("loose_plan");
  const auto plan = interchange::BuildAssemblyImportPlan(
      model, path, dir, nullptr, interchange::UpAxis::None);
  CHECK(plan.error.empty());
  CHECK(plan.parts.size() == 1);
  CHECK(plan.occurrences.size() == 1);
  CHECK(plan.leftOut.find("skipped 2 of 3") != std::string::npos);
  CHECK(plan.leftOut.find("\"Flat plane\"") != std::string::npos);
  std::filesystem::remove_all(dir);
  std::filesystem::remove(path);
}

TEST_CASE("a STEP of nothing but surfaces comes in, and a surface an assembly "
          "places is a part",
          "[kernel][import]") {
  const std::string path = TempFile("sheets.step");
  // One that measures a volume and one that measures none alike.
  for (const TopoDS_Shape& skin : {Sheet(0.0), HalfRound()}) {
    WriteProducts({{"Skin", skin}}, /*assembly=*/false, path);
    const auto doc = ImportOne(path);
    INFO(doc->GetFeature(0)->GetError());
    REQUIRE(doc->GetBodies().size() == 1);
    CHECK(doc->GetFeature(0)->GetWarning().find("came in open") !=
          std::string::npos);
  }
  // A damper that is only skins, in a car of solids: its own component.
  WriteProducts({{"Block", BRepPrimAPI_MakeBox(10.0, 20.0, 30.0).Shape()},
                 {"Damper", Sheet(7.0)}},
                /*assembly=*/true, path);
  CHECK(ImportOne(path)->GetBodies().size() == 2);
  CADKernel::ImportedModel model;
  REQUIRE(CADKernel::Instance().LoadSTEPStructured(path, model));
  CHECK(model.Placements() == 2);
  // Points and curves are no part anywhere.
  WriteProducts(
      {{"Block", BRepPrimAPI_MakeBox(10.0, 20.0, 30.0).Shape()},
       {"Axis",
        BRepBuilderAPI_MakeEdge(gp_Pnt(0, 0, 0), gp_Pnt(0, 0, 50)).Shape()}},
      /*assembly=*/true, path);
  const auto wired = ImportOne(path);
  CHECK(wired->GetBodies().size() == 1);
  CHECK(wired->GetFeature(0)->GetWarning().find("points and curves only") !=
        std::string::npos);
  std::filesystem::remove(path);
}
