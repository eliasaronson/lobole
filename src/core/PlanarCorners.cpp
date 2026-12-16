// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Moves the corners of an all-planar neighbourhood onto the point its
// planes meet in (PlanarCorners.h).
#include "core/PlanarCorners.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepTools_Modification.hxx>
#include <BRepTools_Modifier.hxx>
#include <BRep_Tool.hxx>
#include <ElCLib.hxx>
#include <ElSLib.hxx>
#include <Geom2d_Line.hxx>
#include <Geom_Line.hxx>
#include <NCollection_DataMap.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>
#include <gp_Lin.hxx>
#include <gp_Pln.hxx>
#include <math_Gauss.hxx>
#include <math_Matrix.hxx>
#include <math_Vector.hxx>

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

namespace topo {

namespace {

std::optional<gp_Pln> PlaneOf(const TopoDS_Shape& face) {
  const BRepAdaptor_Surface s(TopoDS::Face(face), false);
  if (s.GetType() != GeomAbs_Plane)
    return std::nullopt;
  return s.Plane();
}

// The point nearest every plane in the least-squares sense, or none where
// they do not fix one (fewer than three independent normals) or do not
// meet in it (some plane further than the kernel's tolerance).
std::optional<gp_Pnt> MeetingPoint(const std::vector<gp_Pln>& planes) {
  if (planes.size() < 3)
    return std::nullopt;
  math_Matrix a(1, 3, 1, 3, 0.0);
  math_Vector b(1, 3, 0.0);
  for (const gp_Pln& p : planes) {
    const gp_XYZ n = p.Axis().Direction().XYZ();
    const double d = p.Location().XYZ().Dot(n);
    for (int r = 1; r <= 3; r++) {
      for (int c = 1; c <= 3; c++)
        a(r, c) += n.Coord(r) * n.Coord(c);
      b(r) += n.Coord(r) * d;
    }
  }
  math_Gauss solve(a, 1e-12);
  if (!solve.IsDone())
    return std::nullopt;
  math_Vector x(1, 3);
  solve.Solve(b, x);
  const gp_Pnt at(x(1), x(2), x(3));
  for (const gp_Pln& p : planes)
    if (p.Distance(at) > Precision::Confusion())
      return std::nullopt;
  return at;
}

// The line two planes meet in, running the way `edge` runs, through the
// point of it nearest the edge's middle; none where the planes are
// parallel.
std::optional<gp_Lin> MeetingLine(const gp_Pln& p1, const gp_Pln& p2,
                                  const TopoDS_Edge& edge) {
  const gp_XYZ n1 = p1.Axis().Direction().XYZ();
  const gp_XYZ n2 = p2.Axis().Direction().XYZ();
  gp_XYZ dir = n1.Crossed(n2);
  if (dir.Modulus() < 1e-9)
    return std::nullopt;
  const BRepAdaptor_Curve c(edge);
  gp_Pnt mid;
  gp_Vec tangent;
  c.D1(0.5 * (c.FirstParameter() + c.LastParameter()), mid, tangent);
  if (dir.Dot(tangent.XYZ()) < 0.0)
    dir.Reverse();
  dir.Normalize();
  math_Matrix a(1, 3, 1, 3);
  math_Vector b(1, 3);
  const gp_XYZ rows[3] = {n1, n2, dir};
  for (int r = 1; r <= 3; r++)
    for (int k = 1; k <= 3; k++)
      a(r, k) = rows[r - 1].Coord(k);
  b(1) = p1.Location().XYZ().Dot(n1);
  b(2) = p2.Location().XYZ().Dot(n2);
  b(3) = mid.XYZ().Dot(dir);
  math_Gauss solve(a, 1e-12);
  if (!solve.IsDone())
    return std::nullopt;
  math_Vector x(1, 3);
  solve.Solve(b, x);
  return gp_Lin(gp_Pnt(x(1), x(2), x(3)), gp_Dir(dir));
}

using PointMap =
    NCollection_DataMap<TopoDS_Shape, gp_Pnt, TopTools_ShapeMapHasher>;
using LineMap =
    NCollection_DataMap<TopoDS_Shape, gp_Lin, TopTools_ShapeMapHasher>;

// The corners and edges to move, as BRepTools_Modifier asks for them.
// Surfaces stay as they are: the planes are what is right.
class ToPlanes : public BRepTools_Modification {
public:
  ToPlanes(PointMap points, LineMap lines)
      : m_points(std::move(points)), m_lines(std::move(lines)) {}

  Standard_Boolean NewSurface(const TopoDS_Face&, Handle(Geom_Surface) &,
                              TopLoc_Location&, Standard_Real&,
                              Standard_Boolean&, Standard_Boolean&) override {
    return Standard_False;
  }
  Standard_Boolean NewCurve(const TopoDS_Edge& e, Handle(Geom_Curve) & c,
                            TopLoc_Location& l, Standard_Real& tol) override {
    const gp_Lin* line = m_lines.Seek(e);
    if (line == nullptr)
      return Standard_False;
    c = new Geom_Line(*line);
    l = TopLoc_Location();
    tol = Precision::Confusion();
    return Standard_True;
  }
  Standard_Boolean NewPoint(const TopoDS_Vertex& v, gp_Pnt& p,
                            Standard_Real& tol) override {
    const gp_Pnt* at = m_points.Seek(v);
    if (at == nullptr)
      return Standard_False;
    p = *at;
    tol = Precision::Confusion();
    return Standard_True;
  }
  Standard_Boolean NewCurve2d(const TopoDS_Edge& e, const TopoDS_Face& f,
                              const TopoDS_Edge&, const TopoDS_Face&,
                              Handle(Geom2d_Curve) & c,
                              Standard_Real& tol) override {
    const gp_Lin* line = m_lines.Seek(e);
    const std::optional<gp_Pln> plane = PlaneOf(f);
    if (line == nullptr || !plane)
      return Standard_False;
    // A plane's parameters are lengths along its two unit axes, so the
    // line's own parameter carries over.
    double u = 0.0, v = 0.0;
    ElSLib::Parameters(*plane, line->Location(), u, v);
    const gp_Dir& d = line->Direction();
    c = new Geom2d_Line(gp_Pnt2d(u, v),
                        gp_Dir2d(d.Dot(plane->XAxis().Direction()),
                                 d.Dot(plane->YAxis().Direction())));
    tol = Precision::Confusion();
    return Standard_True;
  }
  Standard_Boolean NewParameter(const TopoDS_Vertex& v, const TopoDS_Edge& e,
                                Standard_Real& p, Standard_Real& tol) override {
    const gp_Lin* line = m_lines.Seek(e);
    if (line == nullptr)
      return Standard_False;
    const gp_Pnt* moved = m_points.Seek(v);
    p = ElCLib::Parameter(*line, moved ? *moved : BRep_Tool::Pnt(v));
    tol = moved ? Precision::Confusion() : BRep_Tool::Tolerance(v);
    return Standard_True;
  }
  GeomAbs_Shape Continuity(const TopoDS_Edge& e, const TopoDS_Face& f1,
                           const TopoDS_Face& f2, const TopoDS_Edge&,
                           const TopoDS_Face&, const TopoDS_Face&) override {
    return BRep_Tool::Continuity(e, f1, f2);
  }

private:
  PointMap m_points;
  LineMap m_lines;
};

} // namespace

TopoDS_Shape TruePlanarCorners(const TopoDS_Shape& shape) {
  if (shape.IsNull())
    return shape;
  try {
    // Everything here is in the shape's own frame, as the modifier asks for
    // it; a plane's parameters carry over into a located face's own only
    // where the location keeps lengths.
    for (const TopAbs_ShapeEnum kind : {TopAbs_FACE, TopAbs_EDGE})
      for (TopExp_Explorer ex(shape, kind); ex.More(); ex.Next()) {
        const double scale =
            ex.Current().Location().Transformation().ScaleFactor();
        if (std::abs(std::abs(scale) - 1.0) > 1e-12)
          return shape;
      }
    TopTools_IndexedDataMapOfShapeListOfShape vertexFaces, edgeFaces,
        vertexEdges;
    TopExp::MapShapesAndUniqueAncestors(shape, TopAbs_VERTEX, TopAbs_FACE,
                                        vertexFaces);
    TopExp::MapShapesAndUniqueAncestors(shape, TopAbs_EDGE, TopAbs_FACE,
                                        edgeFaces);
    TopExp::MapShapesAndUniqueAncestors(shape, TopAbs_VERTEX, TopAbs_EDGE,
                                        vertexEdges);
    // The line two planes meet in, for an edge between two that are not
    // parallel.
    const auto lineOf = [&](const TopoDS_Shape& e) -> std::optional<gp_Lin> {
      const TopoDS_Edge edge = TopoDS::Edge(e);
      const int at = edgeFaces.FindIndex(edge);
      if (at == 0 || edgeFaces(at).Extent() != 2 ||
          BRep_Tool::Degenerated(edge))
        return std::nullopt;
      TopoDS_Vertex a, b;
      TopExp::Vertices(edge, a, b);
      if (a.IsNull() || b.IsNull() || a.IsSame(b))
        return std::nullopt;
      const auto p1 = PlaneOf(edgeFaces(at).First());
      const auto p2 = PlaneOf(edgeFaces(at).Last());
      if (!p1 || !p2)
        return std::nullopt;
      return MeetingLine(*p1, *p2, edge);
    };
    // The point a vertex's faces meet in, where they are all planes and do.
    const auto pointOf = [&](const TopoDS_Shape& v) -> std::optional<gp_Pnt> {
      std::vector<gp_Pln> planes;
      for (const TopoDS_Shape& f : vertexFaces.FindFromKey(v)) {
        const auto p = PlaneOf(f);
        if (!p)
          return std::nullopt;
        planes.push_back(*p);
      }
      return MeetingPoint(planes);
    };
    // A vertex onto `at` and every edge at it onto its line; false, and
    // nothing bound, where an edge has no line.
    PointMap points;
    LineMap lines;
    const auto bind = [&](const TopoDS_Shape& v, const gp_Pnt& at) {
      LineMap mine;
      for (const TopoDS_Shape& e : vertexEdges.FindFromKey(v)) {
        if (lines.IsBound(e))
          continue;
        const std::optional<gp_Lin> line = lineOf(e);
        if (!line)
          return false;
        mine.Bind(e, *line);
      }
      for (LineMap::Iterator it(mine); it.More(); it.Next())
        lines.Bind(it.Key(), it.Value());
      points.Bind(v, at);
      return true;
    };
    // Every vertex whose faces are all planes and that is off the point
    // they meet in, onto it.
    for (int i = 1; i <= vertexFaces.Extent(); i++) {
      const TopoDS_Shape& v = vertexFaces.FindKey(i);
      bool allPlanes = true;
      for (const TopoDS_Shape& f : vertexFaces(i))
        allPlanes = allPlanes && PlaneOf(f).has_value();
      if (!allPlanes)
        continue;
      const std::optional<gp_Pnt> at = pointOf(v);
      if (at && BRep_Tool::Pnt(TopoDS::Vertex(v)).Distance(*at) <=
                    Precision::Confusion())
        continue;
      // One whose planes fix no point, or do not meet in it, or with an
      // edge between parallel planes, stays as the builder left it, and
      // what checks the result judges it.
      if (at)
        bind(v, *at);
    }
    if (points.IsEmpty())
      return shape;
    // The far ends of the edges moved, where they can be: in place, with
    // the tolerance they took to cover the corner they end at given back.
    std::vector<TopoDS_Shape> ends;
    for (LineMap::Iterator it(lines); it.More(); it.Next())
      for (TopExp_Explorer ex(it.Key(), TopAbs_VERTEX); ex.More(); ex.Next())
        if (!points.IsBound(ex.Current()))
          ends.push_back(ex.Current());
    for (const TopoDS_Shape& v : ends)
      if (!points.IsBound(v))
        if (const std::optional<gp_Pnt> at = pointOf(v))
          bind(v, *at);
    Handle(ToPlanes) toPlanes =
        new ToPlanes(std::move(points), std::move(lines));
    BRepTools_Modifier modifier(shape, toPlanes);
    if (!modifier.IsDone())
      return shape;
    const TopoDS_Shape moved = modifier.ModifiedShape(shape);
    if (moved.IsNull() || !BRepCheck_Analyzer(moved).IsValid())
      return shape;
    return moved;
  } catch (const Standard_Failure&) {
    return shape;
  }
}

} // namespace topo
