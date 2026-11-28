// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/sketch/SketchSilhouette.h"

#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRep_Tool.hxx>
#include <ElSLib.hxx>
#include <Geom_Circle.hxx>
#include <Geom_Curve.hxx>
#include <Geom_Surface.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TopLoc_Location.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Sphere.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <cmath>
#include <functional>
#include <optional>
#include <utility>

namespace sketch {
namespace {

constexpr double kTwoPi = 2.0 * M_PI;
// Seen along the axis, or square to it, to this much (a cosine).
constexpr double kAligned = 1e-6;

// A curve lying on the face's surface, and where on the surface each of its
// points is.
struct OnSurface {
  Handle(Geom_Curve) curve;
  double first = 0.0, last = 0.0;
  bool closed = false; // `last` is `first` again
  std::function<gp_Pnt2d(double)> uv;
};

// `x` moved by whole turns into [from, from + 2 pi).
double Wrapped(double x, double from) {
  x = std::fmod(x - from, kTwoPi);
  return from + (x < 0.0 ? x + kTwoPi : x);
}

// The pieces of `c` that lie INSIDE the face, as edges. On the boundary is
// not inside: a curve running along an edge of the face adds nothing to it.
void Trim(const TopoDS_Face& face, const OnSurface& c,
          std::vector<TopoDS_Edge>& out) {
  const auto inside = [&](double t) {
    BRepClass_FaceClassifier where(face, c.uv(t), 1e-7);
    return where.State() == TopAbs_IN;
  };
  constexpr int kSamples = 128;
  const double step = (c.last - c.first) / kSamples;
  if (!(step > 0.0))
    return;
  // Where the curve goes in or out between two samples.
  const auto crossing = [&](double in, double notIn) {
    for (int i = 0; i < 40; i++) {
      const double mid = 0.5 * (in + notIn);
      (inside(mid) ? in : notIn) = mid;
    }
    return in;
  };
  std::vector<std::pair<double, double>> runs;
  bool was = false;
  double start = 0.0;
  for (int i = 0; i <= kSamples; i++) {
    const double t = c.first + i * step;
    const bool is = inside(t);
    if (is && !was)
      start = i == 0 ? t : crossing(t, t - step);
    if (!is && was)
      runs.emplace_back(start, crossing(t - step, t));
    was = is;
  }
  if (was)
    runs.emplace_back(start, c.last);
  if (runs.empty())
    return;
  // A curve that only CROSSES an edge of the face -- the seam of a full
  // turn -- is out for a point, not for a stretch: close those gaps.
  constexpr double kGap = 1e-5;
  std::vector<std::pair<double, double>> joined;
  for (const auto& r : runs) {
    if (!joined.empty() && r.first - joined.back().second < kGap)
      joined.back().second = r.second;
    else
      joined.push_back(r);
  }
  if (joined.front().first - c.first < kGap)
    joined.front().first = c.first;
  if (c.last - joined.back().second < kGap)
    joined.back().second = c.last;
  if (c.closed && joined.size() > 1 && joined.front().first == c.first &&
      joined.back().second == c.last) {
    // One piece through the point the parameter starts and ends at.
    joined.back().second = c.last + (joined.front().second - c.first);
    joined.erase(joined.begin());
  }
  for (const auto& [a, b] : joined) {
    if (b - a < kGap)
      continue;
    try {
      BRepBuilderAPI_MakeEdge edge(c.curve, a, b);
      if (edge.IsDone())
        out.push_back(edge.Edge());
    } catch (const Standard_Failure&) {
    }
  }
}

} // namespace

std::vector<TopoDS_Edge> FaceSilhouette(const TopoDS_Face& face,
                                        const gp_Dir& view) {
  std::vector<TopoDS_Edge> out;
  try {
    const BRepAdaptor_Surface s(face);
    const GeomAbs_SurfaceType type = s.GetType();
    std::optional<gp_Ax1> axis;
    if (type == GeomAbs_Cylinder)
      axis = s.Cylinder().Axis();
    else if (type == GeomAbs_Cone)
      axis = s.Cone().Axis();
    else if (type == GeomAbs_Torus)
      axis = s.Torus().Axis();
    else if (type == GeomAbs_SurfaceOfRevolution)
      axis = s.AxeOfRevolution();
    else if (type != GeomAbs_Sphere)
      return out;
    const double u0 = s.FirstUParameter(), u1 = s.LastUParameter();
    const double v0 = s.FirstVParameter(), v1 = s.LastVParameter();
    if (Precision::IsInfinite(u0) || Precision::IsInfinite(u1) ||
        Precision::IsInfinite(v0) || Precision::IsInfinite(v1))
      return out;
    // The surface where the body has it, for its own curves.
    TopLoc_Location loc;
    Handle(Geom_Surface) surface = BRep_Tool::Surface(face, loc);
    if (surface.IsNull())
      return out;
    if (!loc.IsIdentity())
      surface = Handle(Geom_Surface)::DownCast(
          surface->Transformed(loc.Transformation()));
    const gp_Vec toward(view);

    if (type == GeomAbs_Sphere) {
      // From anywhere, the great circle square to the view.
      const gp_Sphere sphere = s.Sphere();
      OnSurface c;
      c.curve = new Geom_Circle(
          gp_Circ(gp_Ax2(sphere.Location(), view), sphere.Radius()));
      c.first = 0.0;
      c.last = kTwoPi;
      c.closed = true;
      const Handle(Geom_Curve) circle = c.curve;
      c.uv = [circle, sphere, u0](double t) {
        double u = 0.0, v = 0.0;
        ElSLib::Parameters(sphere, circle->Value(t), u, v);
        return gp_Pnt2d(Wrapped(u, u0), v);
      };
      Trim(face, c, out);
      return out;
    }

    const double along = std::abs(gp_Vec(axis->Direction()).Dot(toward));
    // How far the surface faces the viewer at (u, v): zero on the outline.
    const auto facing = [&](double u, double v) {
      gp_Pnt p;
      gp_Vec du, dv;
      s.D1(u, v, p, du, dv);
      gp_Vec n = du.Crossed(dv);
      const double len = n.Magnitude();
      return len > 1e-12 ? n.Dot(toward) / len : 0.0;
    };
    if (type == GeomAbs_Cylinder || type == GeomAbs_Cone || along < kAligned) {
      // The normal keeps its angle to the view all the way along a straight
      // side, and on a surface seen square to its axis all the way along the
      // profile: the outline is the profile at the turns where it is zero.
      // Read at the height where the surface faces sideways the most, since
      // where it faces along the axis (the top of a torus) every turn reads
      // zero.
      constexpr int kTurns = 720;
      double at = 0.5 * (v0 + v1), most = 0.0;
      for (const double f : {0.5, 0.31, 0.73, 0.13, 0.89}) {
        const double v = v0 + f * (v1 - v0);
        double amplitude = 0.0;
        for (int i = 0; i < kTurns; i += 15)
          amplitude = std::max(amplitude,
                               std::abs(facing(u0 + i * kTwoPi / kTurns, v)));
        if (amplitude > most) {
          most = amplitude;
          at = v;
        }
      }
      if (most < 1e-9)
        return out; // seen end on: the whole face is its own outline
      for (int i = 0; i < kTurns; i++) {
        double a = u0 + i * kTwoPi / kTurns, b = u0 + (i + 1) * kTwoPi / kTurns;
        double fa = facing(a, at), fb = facing(b, at);
        if (fa == 0.0)
          fb = fa; // a turn exactly on a sample: taken once, here
        else if (fb == 0.0 || (fa > 0.0) == (fb > 0.0))
          continue;
        else
          for (int k = 0; k < 60; k++) {
            const double m = 0.5 * (a + b), fm = facing(m, at);
            if ((fm > 0.0) == (fa > 0.0))
              a = m, fa = fm;
            else
              b = m, fb = fm;
          }
        const double u = fa == fb ? a : 0.5 * (a + b);
        OnSurface c;
        c.curve = surface->UIso(u);
        if (c.curve.IsNull())
          continue;
        c.first = v0;
        c.last = v1;
        c.closed = type == GeomAbs_Torus && std::abs(v1 - v0 - kTwoPi) < 1e-9;
        c.uv = [u](double t) { return gp_Pnt2d(u, t); };
        Trim(face, c, out);
      }
      return out;
    }
    if (type == GeomAbs_Torus && along > 1.0 - kAligned) {
      // Along the axis: the outer and the inner circle.
      for (const double v : {0.0, M_PI}) {
        OnSurface c;
        const double onFace = Wrapped(v, v0);
        c.curve = surface->VIso(onFace);
        if (c.curve.IsNull())
          continue;
        c.first = u0;
        c.last = u1;
        c.closed = std::abs(u1 - u0 - kTwoPi) < 1e-9;
        c.uv = [onFace](double t) { return gp_Pnt2d(t, onFace); };
        Trim(face, c, out);
      }
    }
  } catch (const Standard_Failure&) {
    out.clear();
  }
  return out;
}

} // namespace sketch
