// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "cad/MeshShape.h"

#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Poly_Triangulation.hxx>
#include <Standard_Version.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shell.hxx>
#include <gp_Trsf.hxx>

#include <utility>

namespace cad {

CADShape TriangulationShape(const std::vector<glm::dvec3>& positions,
                            const std::vector<std::array<uint32_t, 3>>& tris) {
  if (positions.empty() || tris.empty())
    return CADShape();
  Handle(Poly_Triangulation) tri =
      new Poly_Triangulation(int(positions.size()), int(tris.size()), false);
  for (size_t v = 0; v < positions.size(); v++)
    tri->SetNode(int(v) + 1,
                 gp_Pnt(positions[v].x, positions[v].y, positions[v].z));
  for (size_t t = 0; t < tris.size(); t++)
    tri->SetTriangle(int(t) + 1,
                     Poly_Triangle(int(tris[t][0]) + 1, int(tris[t][1]) + 1,
                                   int(tris[t][2]) + 1));
  BRep_Builder b;
  TopoDS_Face face;
  b.MakeFace(face, tri);
  // In a shell: a lone triangulated face is dropped by the STEP writer even
  // in AP242 (tests/test_mesh_writers.cpp).
  TopoDS_Shell shell;
  b.MakeShell(shell);
  b.Add(shell, face);
  return CADShape(shell);
}

CADShape TriangulationShape(const mesh::TriMesh& m) {
  return TriangulationShape(m.positions, m.triangles);
}

bool IsTriangulationShape(const CADShape& shape) {
  if (!shape.IsValid())
    return false;
  bool any = false;
  for (TopExp_Explorer ex(shape.GetShape(), TopAbs_FACE); ex.More();
       ex.Next()) {
    const TopoDS_Face& f = TopoDS::Face(ex.Current());
    TopLoc_Location loc;
    if (!BRep_Tool::Surface(f).IsNull() ||
        BRep_Tool::Triangulation(f, loc).IsNull())
      return false;
    any = true;
  }
  return any;
}

mesh::TriMesh TriMeshOf(const TopoDS_Shape& shape) {
  std::vector<glm::dvec3> soup;
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
    const TopoDS_Face& f = TopoDS::Face(ex.Current());
    TopLoc_Location loc;
    const Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(f, loc);
    if (tri.IsNull())
      continue;
    const gp_Trsf place = loc.Transformation();
    // A mirroring placement turns the triangles over as a reversed face does.
    const bool turned =
        (f.Orientation() == TopAbs_REVERSED) != place.IsNegative();
    const auto at = [&](int node) {
      const gp_Pnt p = tri->Node(node).Transformed(place);
      return glm::dvec3(p.X(), p.Y(), p.Z());
    };
    for (int t = 1; t <= tri->NbTriangles(); t++) {
      int a = 0, b = 0, c = 0;
      tri->Triangle(t).Get(a, b, c);
      if (turned)
        std::swap(b, c);
      soup.insert(soup.end(), {at(a), at(b), at(c)});
    }
  }
  mesh::TriMesh m = mesh::FromSoup(soup, mesh::Float32Quantum(soup));
  if (m.Closed() && m.Volume() < 0.0) {
    for (auto& t : m.triangles)
      std::swap(t[1], t[2]);
    mesh::BuildAdjacency(m);
  }
  return m;
}

bool StepWritesTessellation() { return OCC_VERSION_HEX >= 0x070700; }

} // namespace cad
