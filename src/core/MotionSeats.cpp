// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/MotionSeats.h"

#include "core/CollisionCache.h"
#include "core/Feature.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRep_Tool.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace motion::seats {

namespace {

glm::dvec3 Vec(const gp_XYZ& p) { return {p.X(), p.Y(), p.Z()}; }

// The furthest a whole circle comes from `c`: its centre `p` off `c` by
// `dn` along its normal and `dt` across it, the far point is `dt + radius`
// across.
double CircleFar(const gp_Circ& circle, const glm::dvec3& c) {
  const glm::dvec3 d = Vec(circle.Location().XYZ()) - c;
  const glm::dvec3 n = Vec(circle.Axis().Direction().XYZ());
  const double dn = glm::dot(d, n);
  const double dt = glm::length(d - dn * n);
  const double across = dt + circle.Radius();
  return std::sqrt(dn * dn + across * across);
}

} // namespace

Revolution RevolutionOf(const Body& body) {
  Revolution none;
  if (body.IsMesh() || !body.snapNoses.empty() || !body.shape.IsValid())
    return none;
  // Coaxial to the kernel's confusion distance, parallel to a nanoradian.
  constexpr double kLength = 1e-7, kAngle = 1e-9;
  try {
    const TopoDS_Shape& shape = body.shape.GetShape();
    std::vector<gp_Ax1> axes;
    std::vector<gp_Dir> normals;
    std::vector<gp_Pnt> centres;
    for (TopExp_Explorer fx(shape, TopAbs_FACE); fx.More(); fx.Next()) {
      const BRepAdaptor_Surface s(TopoDS::Face(fx.Current()), false);
      switch (s.GetType()) {
      case GeomAbs_Plane:
        normals.push_back(s.Plane().Axis().Direction());
        break;
      case GeomAbs_Cylinder:
        axes.push_back(s.Cylinder().Axis());
        break;
      case GeomAbs_Cone:
        axes.push_back(s.Cone().Axis());
        break;
      case GeomAbs_Torus:
        axes.push_back(s.Torus().Axis());
        break;
      case GeomAbs_SurfaceOfRevolution:
        axes.push_back(s.AxeOfRevolution());
        break;
      case GeomAbs_Sphere:
        centres.push_back(s.Sphere().Location());
        break;
      default:
        return none;
      }
    }
    if (axes.empty())
      return none; // a ball or a plate: no one axis to name
    const glm::dvec3 o = Vec(axes.front().Location().XYZ());
    const glm::dvec3 u = Vec(axes.front().Direction().XYZ());
    const auto onAxis = [&](const glm::dvec3& p) {
      return glm::length(glm::cross(p - o, u)) <= kLength;
    };
    const auto along = [&](const glm::dvec3& d) {
      return glm::length(glm::cross(d, u)) <= kAngle;
    };
    for (const gp_Ax1& a : axes)
      if (!along(Vec(a.Direction().XYZ())) || !onAxis(Vec(a.Location().XYZ())))
        return none;
    for (const gp_Dir& n : normals)
      if (!along(Vec(n.XYZ())))
        return none;
    for (const gp_Pnt& c : centres)
      if (!onAxis(Vec(c.XYZ())))
        return none;
    for (TopExp_Explorer fx(shape, TopAbs_FACE); fx.More(); fx.Next()) {
      const TopoDS_Face& face = TopoDS::Face(fx.Current());
      for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
        const TopoDS_Edge& edge = TopoDS::Edge(ex.Current());
        if (BRep_Tool::Degenerated(edge) || BRep_Tool::IsClosed(edge, face))
          continue;
        const BRepAdaptor_Curve c(edge);
        if (c.GetType() != GeomAbs_Circle)
          return none;
        const gp_Circ circle = c.Circle();
        if (!along(Vec(circle.Axis().Direction().XYZ())) ||
            !onAxis(Vec(circle.Location().XYZ())))
          return none;
      }
    }
    return {true, o, u};
  } catch (const Standard_Failure&) {
    return none;
  }
}

bool SameUpToTurns(const glm::dmat4& kept, const glm::dmat4& now,
                   const Revolution& a, const Revolution& b) {
  constexpr double kTol = collide::ExactContactCache::kRelativeTolerance;
  std::array<glm::dvec3, 3> marks{};
  size_t n = 0;
  if (b.ok) {
    marks[n++] = b.o;
    marks[n++] = b.o + b.u;
  } else {
    marks[n++] = glm::dvec3(0.0);
    marks[n++] = glm::dvec3(1.0, 0.0, 0.0);
    marks[n++] = glm::dvec3(0.0, 1.0, 0.0);
  }
  std::array<glm::dvec3, 3> p{}, q{};
  for (size_t i = 0; i < n; i++) {
    p[i] = glm::dvec3(kept * glm::dvec4(marks[i], 1.0));
    q[i] = glm::dvec3(now * glm::dvec4(marks[i], 1.0));
  }
  if (a.ok) {
    // The turn about A's axis that takes the mark furthest from it from
    // where it was to where it is.
    const auto radial = [&](const glm::dvec3& x) {
      const glm::dvec3 d = x - a.o;
      return d - glm::dot(d, a.u) * a.u;
    };
    size_t widest = 0;
    for (size_t i = 1; i < n; i++)
      if (glm::length(radial(q[i])) > glm::length(radial(q[widest])))
        widest = i;
    const glm::dvec3 rp = radial(p[widest]), rq = radial(q[widest]);
    if (glm::length(rq) > kTol && glm::length(rp) > kTol) {
      const double th =
          std::atan2(glm::dot(a.u, glm::cross(rp, rq)), glm::dot(rp, rq));
      const double c = std::cos(th), s = std::sin(th);
      for (size_t i = 0; i < n; i++) {
        const glm::dvec3 d = p[i] - a.o;
        // Rodrigues: d turned by th about the unit axis.
        p[i] = a.o + d * c + glm::cross(a.u, d) * s +
               a.u * glm::dot(a.u, d) * (1.0 - c);
      }
    }
  }
  for (size_t i = 0; i < n; i++)
    if (!(glm::length(p[i] - q[i]) <= kTol))
      return false;
  return true;
}

Ball BallOf(const Body& body) {
  Ball none;
  if (body.IsMesh() || !body.shape.IsValid())
    return none;
  try {
    const TopoDS_Shape& shape = body.shape.GetShape();
    // The centre: the biggest spherical face's.
    double biggest = 0.0;
    glm::dvec3 c(0.0);
    for (TopExp_Explorer fx(shape, TopAbs_FACE); fx.More(); fx.Next()) {
      const BRepAdaptor_Surface s(TopoDS::Face(fx.Current()), false);
      if (s.GetType() == GeomAbs_Sphere && s.Sphere().Radius() > biggest) {
        biggest = s.Sphere().Radius();
        c = Vec(s.Sphere().Location().XYZ());
      }
    }
    if (!(biggest > 0.0))
      return none;
    double reach = 0.0;
    // A spherical face is within its own centre's distance plus its radius
    // (its radius, about this centre); a plane, cylinder or cone face is
    // within the hull of its edges and vertices, which are asked below.
    for (TopExp_Explorer fx(shape, TopAbs_FACE); fx.More(); fx.Next()) {
      const BRepAdaptor_Surface s(TopoDS::Face(fx.Current()), false);
      switch (s.GetType()) {
      case GeomAbs_Sphere:
        reach =
            std::max(reach, glm::length(Vec(s.Sphere().Location().XYZ()) - c) +
                                s.Sphere().Radius());
        break;
      case GeomAbs_Plane:
      case GeomAbs_Cylinder:
      case GeomAbs_Cone:
        break;
      default:
        return none;
      }
    }
    TopTools_IndexedMapOfShape edges, vertices;
    TopExp::MapShapes(shape, TopAbs_EDGE, edges);
    TopExp::MapShapes(shape, TopAbs_VERTEX, vertices);
    for (int k = 1; k <= edges.Extent(); k++) {
      const TopoDS_Edge& edge = TopoDS::Edge(edges(k));
      if (BRep_Tool::Degenerated(edge))
        continue;
      const BRepAdaptor_Curve curve(edge);
      switch (curve.GetType()) {
      case GeomAbs_Circle:
        reach = std::max(reach, CircleFar(curve.Circle(), c));
        break;
      case GeomAbs_Line:
        break; // its ends are vertices
      default:
        return none;
      }
    }
    for (int k = 1; k <= vertices.Extent(); k++)
      reach = std::max(
          reach,
          glm::length(Vec(BRep_Tool::Pnt(TopoDS::Vertex(vertices(k))).XYZ()) -
                      c));
    return {true, c, reach};
  } catch (const Standard_Failure&) {
    return none;
  }
}

bool SocketClear(const Body& body, const glm::dvec3& c, double r) {
  if (body.IsMesh() || !body.shape.IsValid() || !(r > 0.0))
    return false;
  try {
    const TopoDS_Shape& shape = body.shape.GetShape();
    const gp_Pnt at(c.x, c.y, c.z);
    BRepExtrema_DistShapeShape dist(BRepBuilderAPI_MakeVertex(at).Vertex(),
                                    shape, Extrema_ExtFlag_MIN);
    if (!dist.IsDone() || dist.NbSolution() == 0 ||
        !(dist.Value() >= r - Precision::Confusion()))
      return false;
    // Outside every solid of it: a centre inside one has the whole ball in
    // its material.
    int solids = 0;
    for (TopExp_Explorer sx(shape, TopAbs_SOLID); sx.More(); sx.Next()) {
      solids++;
      BRepClass3d_SolidClassifier inside(sx.Current(), at,
                                         Precision::Confusion());
      if (inside.State() != TopAbs_OUT)
        return false;
    }
    return solids > 0;
  } catch (const Standard_Failure&) {
    return false;
  }
}

bool Holds(const Socket& s, const glm::dmat4& rel) {
  if (s.ball < 0)
    return false;
  const glm::dmat4 into = s.ball == 1 ? rel : glm::inverse(rel);
  return glm::length(glm::dvec3(into * glm::dvec4(s.centre, 1.0)) - s.at) <=
         kCentreTolerance;
}

const Revolution& Seats::RevolutionFor(const Body& b) {
  const auto it = m_revolutions.find(&b);
  if (it != m_revolutions.end())
    return it->second;
  return m_revolutions.emplace(&b, RevolutionOf(b)).first->second;
}

const Ball& Seats::BallFor(const Body& b) {
  const auto it = m_balls.find(&b);
  if (it != m_balls.end())
    return it->second;
  return m_balls.emplace(&b, BallOf(b)).first->second;
}

bool Seats::Same(const Body& a, const Body& b, const glm::dmat4& kept,
                 const glm::dmat4& now) {
  return SameUpToTurns(kept, now, RevolutionFor(a), RevolutionFor(b));
}

bool Seats::Turns(const Body& a, const Body& b) {
  return RevolutionFor(a).ok || RevolutionFor(b).ok;
}

Socket Seats::SocketAt(const Body& a, const Body& b, const glm::dmat4& rel) {
  if (const Ball& ball = BallFor(b); ball.ok) {
    const glm::dvec3 at(rel * glm::dvec4(ball.c, 1.0));
    if (SocketClear(a, at, ball.r))
      return {1, ball.c, at};
  }
  if (const Ball& ball = BallFor(a); ball.ok) {
    const glm::dvec3 at(glm::inverse(rel) * glm::dvec4(ball.c, 1.0));
    if (SocketClear(b, at, ball.r))
      return {0, ball.c, at};
  }
  return {};
}

} // namespace motion::seats
