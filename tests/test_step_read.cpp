// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// What the STEP reader makes of files other systems wrote
// (docs/interchange/README.md#what-the-reader-does-to-a-step). Each file is
// written here, so none of these needs the corpus fetched.

#include "cad/CADKernel.h"
#include "cad/StepRead.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <BRepCheck_Analyzer.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Geom_Line.hxx>
#include <Interface_Static.hxx>
#include <STEPControl_Writer.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>

#include <gp_Ax2.hxx>
#include <gp_Lin.hxx>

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
