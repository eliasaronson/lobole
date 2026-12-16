// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// The separating translation of a clash: how far, and which way, one part
// has to move to come free of the other
// (docs/inspect/README.md#how-far-it-has-to-move).

#include "core/Measure.h"

#include "cad/Integrate.h"
#include "core/Angles.h"
#include "core/MeshMeasure.h"
#include "core/mesh/TriMesh.h"

#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <Bnd_Box.hxx>
#include <Bnd_OBB.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <gp_Ax3.hxx>
#include <gp_Trsf.hxx>

#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace Measure {

namespace {

// What overlaps at all, as the clash reports read it (ContactState).
constexpr double kApartVolume = 1e-9;
// Rungs of one direction's ladder, at most.
constexpr int kMaxRungs = 24;
// Axes tried, at most (each both ways).
constexpr size_t kMaxAxes = 24;
// Two axes within a degree are one.
const double kSameAxis = std::cos(angles::ToRadians(1.0));

// `shape`'s exact extent along unit `d`, [lo, hi], off the geometry (no
// triangulation read or written): turned so `d` is Z, as ThinnestWidth does.
bool ExtentAlong(const TopoDS_Shape& shape, const glm::dvec3& d, double& lo,
                 double& hi) {
  gp_Trsf t;
  t.SetTransformation(gp_Ax3(gp::Origin(), gp_Dir(d.x, d.y, d.z)));
  Bnd_Box box;
  BRepBndLib::AddOptimal(shape.Moved(TopLoc_Location(t)), box,
                         /*useTriangulation=*/false,
                         /*useShapeTolerance=*/false);
  if (box.IsVoid())
    return false;
  double x0, y0, x1, y1;
  box.Get(x0, y0, lo, x1, y1, hi);
  return true;
}

// The corners of a set's oriented box, for its extent along any direction:
// an over-estimate, which is what an upper bound wants.
std::vector<glm::dvec3> Corners(const OrientedBox& box) {
  std::vector<glm::dvec3> out;
  if (!box.box)
    return out;
  gp_Pnt p[8];
  box.box->GetVertex(p);
  for (const gp_Pnt& q : p)
    out.push_back({q.X(), q.Y(), q.Z()});
  return out;
}

void Project(const std::vector<glm::dvec3>& pts, const glm::dvec3& d,
             double& lo, double& hi) {
  lo = std::numeric_limits<double>::infinity();
  hi = -lo;
  for (const glm::dvec3& p : pts) {
    lo = std::min(lo, glm::dot(p, d));
    hi = std::max(hi, glm::dot(p, d));
  }
}

// Twice the radius of a ball inside `piece`: the ball about its centroid,
// when the centroid is inside, reaching to the nearest face. Every move
// that frees the pair is at least that ball's diameter, since the diameter
// along the move is a chord of the overlap (both ends in both parts).
double BallDiameter(const TopoDS_Shape& piece, const gp_Pnt& centre) {
  BRepClass3d_SolidClassifier inside(piece, centre, Precision::Confusion());
  if (inside.State() != TopAbs_IN)
    return 0.0;
  const TopoDS_Shape v = BRepBuilderAPI_MakeVertex(centre).Shape();
  double nearest = std::numeric_limits<double>::infinity();
  // Against its shells, not the solid: from inside a solid the distance
  // to the solid is 0.
  for (TopExp_Explorer sx(piece, TopAbs_SHELL); sx.More(); sx.Next()) {
    BRepExtrema_DistShapeShape dist(v, sx.Current());
    if (dist.IsDone())
      nearest = std::min(nearest, dist.Value());
  }
  return std::isfinite(nearest) ? 2.0 * nearest : 0.0;
}

} // namespace

SetContact::Separation SeparatingTranslation(
    const std::vector<Body>& bodiesA, const glm::dmat4& xfA,
    const std::vector<Body>& bodiesB, const glm::dmat4& xfB,
    const std::vector<TopoDS_Shape>& pieces, double volume, size_t maxChecks,
    const std::vector<std::shared_ptr<const mesh::TriMesh>>& meshPieces) {
  using State = SetContact::Separation::State;
  SetContact::Separation out;
  try {
    // --- the axes to try, and the lower bound --------------------------
    std::vector<glm::dvec3> axes;
    const auto add = [&axes](glm::dvec3 d) {
      const double n = glm::length(d);
      if (!(n > 1e-12) || axes.size() >= kMaxAxes)
        return;
      d /= n;
      for (const glm::dvec3& e : axes)
        if (std::abs(glm::dot(e, d)) > kSameAxis)
          return;
      axes.push_back(d);
    };
    cad::IntegrateOptions volumeOnly;
    volumeOnly.area = false;
    // The largest pieces first: they say most about the way out.
    std::vector<std::pair<double, const TopoDS_Shape*>> bySize;
    for (const TopoDS_Shape& p : pieces)
      bySize.push_back({cad::VolumeOf(p), &p});
    std::stable_sort(
        bySize.begin(), bySize.end(),
        [](const auto& a, const auto& b) { return a.first > b.first; });
    if (bySize.size() > 4)
      bySize.resize(4);
    for (const auto& [v, piece] : bySize) {
      if (const auto w = ThinnestWidth(*piece))
        add(w->direction);
      const cad::Integral m = cad::Integrate(*piece, volumeOnly);
      if (m.volume > 0.0) {
        double moments[3];
        glm::dvec3 pa[3];
        cad::PrincipalAxes(m, moments, pa);
        for (const glm::dvec3& a : pa)
          add(a);
        out.lower =
            std::max(out.lower, BallDiameter(*piece, gp_Pnt(m.centerOfMass.x,
                                                            m.centerOfMass.y,
                                                            m.centerOfMass.z)));
      }
      // A round face's axis: a pin's, a shaft's.
      for (TopExp_Explorer fx(*piece, TopAbs_FACE); fx.More(); fx.Next()) {
        const BRepAdaptor_Surface s(TopoDS::Face(fx.Current()), false);
        gp_Dir a;
        if (s.GetType() == GeomAbs_Cylinder)
          a = s.Cylinder().Axis().Direction();
        else if (s.GetType() == GeomAbs_Cone)
          a = s.Cone().Axis().Direction();
        else
          continue;
        add({a.X(), a.Y(), a.Z()});
      }
    }
    // A mesh pair's pieces
    // (docs/inspect/README.md#mesh-bodies-in-the-contact-checks): each one's
    // thinnest width, the largest four.
    std::vector<std::shared_ptr<const mesh::TriMesh>> meshBySize = meshPieces;
    std::stable_sort(
        meshBySize.begin(), meshBySize.end(),
        [](const auto& a, const auto& b) { return a->Volume() > b->Volume(); });
    if (meshBySize.size() > 4)
      meshBySize.resize(4);
    for (const auto& piece : meshBySize)
      if (const auto w = meshmeasure::ThinnestWidth(*piece))
        add(w->direction);
    const OrientedBox boxA = OrientedBoxOf(bodiesA, xfA);
    const OrientedBox boxB = OrientedBoxOf(bodiesB, xfB);
    for (const OrientedBox* b : {&boxA, &boxB})
      if (b->box)
        for (const gp_XYZ& d :
             {b->box->XDirection(), b->box->YDirection(), b->box->ZDirection()})
          add({d.X(), d.Y(), d.Z()});
    add({1, 0, 0});
    add({0, 1, 0});
    add({0, 0, 1});
    const std::vector<glm::dvec3> cornersA = Corners(boxA);
    const std::vector<glm::dvec3> cornersB = Corners(boxB);
    if (cornersA.empty() || cornersB.empty())
      return out;

    // --- each direction, with the shift that surely frees it -----------
    struct Dir {
      glm::dvec3 d;
      double upper; // A wholly past B along d
      double width; // the overlap's extent along d
    };
    std::vector<Dir> dirs;
    for (const glm::dvec3& axis : axes)
      for (const double sign : {1.0, -1.0}) {
        const glm::dvec3 d = sign * axis;
        double loA, hiA, loB, hiB;
        Project(cornersA, d, loA, hiA);
        Project(cornersB, d, loB, hiB);
        Dir x{d, std::max(0.0, hiB - loA), 0.0};
        double wlo = std::numeric_limits<double>::infinity(), whi = -wlo;
        for (const auto& [v, piece] : bySize) {
          double lo, hi;
          if (ExtentAlong(*piece, d, lo, hi)) {
            wlo = std::min(wlo, lo);
            whi = std::max(whi, hi);
          }
        }
        for (const auto& piece : meshBySize) {
          double lo, hi;
          Project(piece->positions, d, lo, hi);
          wlo = std::min(wlo, lo);
          whi = std::max(whi, hi);
        }
        x.width = whi > wlo ? whi - wlo : x.upper;
        dirs.push_back(x);
      }
    out.directions = dirs.size();
    std::stable_sort(dirs.begin(), dirs.end(), [](const Dir& a, const Dir& b) {
      return a.upper < b.upper;
    });

    // The overlap with A moved by `t` along `d`; negative when the check
    // failed.
    bool failed = false;
    const auto overlapAt = [&](const glm::dvec3& d, double t) -> double {
      ++out.checks;
      const glm::dmat4 moved = glm::translate(glm::dmat4(1.0), t * d) * xfA;
      const auto c = ContactBetween(bodiesA, moved, bodiesB, xfB,
                                    /*wantDistance=*/false);
      // An open mesh crossing has no volume to follow.
      if (!c || c->openCrossing) {
        failed = true;
        return -1.0;
      }
      return c->volume;
    };
    const auto apart = [](double v) { return v >= 0.0 && v <= kApartVolume; };
    const auto tolerance = [](double t) { return std::max(1e-3, 1e-3 * t); };
    // Growth past what a boolean's volume wobbles by.
    const double grows = std::max(1e-6, 1e-4 * volume);

    double best = std::numeric_limits<double>::infinity();
    glm::dvec3 bestDir(0.0);
    double bestTol = 0.0;
    bool anyFree = false;
    for (const Dir& x : dirs) {
      if (out.checks >= maxChecks)
        break;
      // Nothing shorter than the ball inside the overlap frees it.
      if (std::isfinite(best) && best - out.lower <= bestTol + 1e-6)
        break;
      double cap = x.upper * (1.0 + 1e-6) + 1e-6;
      if (std::isfinite(best)) {
        // Still overlapping just short of the best: this way is no shorter.
        const double probe = best - bestTol;
        if (probe <= 0.0)
          break;
        const double v = overlapAt(x.d, probe);
        if (!apart(v))
          continue;
        cap = std::min(cap, probe);
      }
      // The ladder: from an eighth of the overlap's extent, doubling, but
      // never a step longer than the extent, up to the cap.
      double lo = 0.0, prev = volume;
      double hi = -1.0;
      bool blocked = false;
      double step = std::max(x.width / 8.0, 1e-3);
      double t = 0.0;
      for (int rung = 0; rung < kMaxRungs && out.checks < maxChecks; ++rung) {
        t = std::min(cap, t + step);
        if (rung == kMaxRungs - 1)
          t = cap; // the last rung is the one that surely frees it
        const double v = overlapAt(x.d, t);
        if (v < 0.0) {
          blocked = true;
          break;
        }
        if (apart(v)) {
          hi = t;
          break;
        }
        if (v > prev + grows) {
          blocked = true; // it drives in deeper this way
          break;
        }
        prev = v;
        lo = t;
        if (t >= cap)
          break;
        step = std::min(2.0 * step,
                        std::max(x.width, (cap - t) / (kMaxRungs - rung - 1)));
      }
      if (blocked || hi < 0.0)
        continue;
      // Bisected between the last rung that overlaps and the first apart.
      while (hi - lo > tolerance(hi) && out.checks < maxChecks) {
        const double mid = 0.5 * (lo + hi);
        if (apart(overlapAt(x.d, mid)))
          hi = mid;
        else
          lo = mid;
      }
      anyFree = true;
      if (hi < best) {
        best = hi;
        bestDir = x.d;
        bestTol = hi - lo;
      }
    }
    if (anyFree) {
      out.state = State::Free;
      out.distance = best;
      out.direction = bestDir;
      out.tolerance = bestTol;
      out.exact = best - out.lower <= bestTol + 1e-6;
    } else if (!failed && out.checks < maxChecks) {
      out.state = State::Captive;
    }
  } catch (const Standard_Failure&) {
    out.state = State::Unknown;
  } catch (const std::exception&) {
    out.state = State::Unknown;
  }
  return out;
}

} // namespace Measure
