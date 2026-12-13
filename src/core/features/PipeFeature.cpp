// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/features/PipeFeature.h"

#include "common/Logger.h"
#include "core/Angles.h"
#include "core/BodyMode.h"
#include "core/ElementHistory.h"
#include "core/features/CurveFeature.h"
#include "core/features/SweepFeature.h" // ResolveSweepPathWire, SweepProfileAlongSpine

#include <BRepAdaptor_Curve.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepLProp_CLProps.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Tool.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <GCPnts_UniformAbscissa.hxx>
#include <Standard_Failure.hxx>
#include <gp_Circ.hxx>

#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Wire.hxx>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace {

// A circular wire of `radius` centered at the spine's start point and lying in
// the plane normal to the spine there — the section a pipe sweeps. Null wire if
// the spine has no edge or a degenerate start tangent.
TopoDS_Wire StartSectionCircle(const TopoDS_Wire& spine, double radius) {
  TopExp_Explorer exp(spine, TopAbs_EDGE);
  if (!exp.More())
    return TopoDS_Wire();
  BRepAdaptor_Curve curve(TopoDS::Edge(exp.Current()));
  gp_Pnt p;
  gp_Vec tangent;
  curve.D1(curve.FirstParameter(), p, tangent);
  if (tangent.Magnitude() < 1e-9)
    return TopoDS_Wire();
  gp_Ax2 axis(p, gp_Dir(tangent));
  BRepBuilderAPI_MakeEdge edge(gp_Circ(axis, radius));
  if (!edge.IsDone())
    return TopoDS_Wire();
  BRepBuilderAPI_MakeWire wire(edge.Edge());
  return wire.IsDone() ? wire.Wire() : TopoDS_Wire();
}

std::string At(const gp_Pnt& p) {
  char buf[96];
  std::snprintf(buf, sizeof buf, "(%.4g, %.4g, %.4g)", p.X(), p.Y(), p.Z());
  return buf;
}

} // namespace

static std::string PipeSpineProblem(const TopoDS_Wire& spine, double radius,
                                    bool bendsOnly = false) {
  // Why a tube of `radius` cannot sweep `spine`, where: the first place the
  // path turns tighter than the tube is wide (its inside wall would fold
  // through itself), has a sharp corner, or doubles back.
  int index = 0;
  bool havePrev = false;
  gp_Vec prevTangent;
  for (BRepTools_WireExplorer ex(spine); ex.More(); ex.Next(), ++index) {
    const TopoDS_Edge& e = ex.Current();
    if (BRep_Tool::Degenerated(e))
      continue;
    BRepAdaptor_Curve c(e);
    const bool reversed = ex.Orientation() == TopAbs_REVERSED;
    const double t0 = reversed ? c.LastParameter() : c.FirstParameter();
    const double t1 = reversed ? c.FirstParameter() : c.LastParameter();
    gp_Pnt p;
    gp_Vec d;
    c.D1(t0, p, d);
    if (reversed)
      d.Reverse();
    if (!bendsOnly && havePrev && d.Magnitude() > 1e-12 &&
        prevTangent.Magnitude() > 1e-12) {
      const double angle = prevTangent.Angle(d);
      if (angle > M_PI - 1e-3)
        return "the path doubles back on itself at " + At(p) + " (segment " +
               std::to_string(index + 1) + " runs back along segment " +
               std::to_string(index) + ")";
      if (angle > 1e-3) {
        char buf[64];
        std::snprintf(buf, sizeof buf, "%.1f", angles::ToDegrees(angle));
        return "the path has a sharp corner of " + std::string(buf) +
               " degrees at " + At(p) + " (between segments " +
               std::to_string(index) + " and " + std::to_string(index + 1) +
               "): a tube is swept round a bend, so give the path one (a "
               "bent path's radius)";
      }
    }
    // The tightest the segment curves: a circle's own radius, else sampled.
    const int n = c.GetType() == GeomAbs_Circle ? 1 : 64;
    for (int k = 0; k <= n; ++k) {
      const double t =
          c.GetType() == GeomAbs_Circle ? t0 : t0 + (t1 - t0) * k / n;
      double rc = 0.0;
      gp_Pnt q;
      if (c.GetType() == GeomAbs_Circle) {
        rc = c.Circle().Radius();
        q = c.Value(0.5 * (t0 + t1));
      } else {
        BRepLProp_CLProps props(c, t, 2, 1e-9);
        q = props.Value();
        if (!props.IsTangentDefined() && !bendsOnly)
          return "the path stops and turns at " + At(q) + " (segment " +
                 std::to_string(index + 1) +
                 " has a cusp): the curve doubles back on itself";
        if (!props.IsTangentDefined())
          continue;
        const double k2 = props.Curvature();
        if (k2 < 1e-12)
          continue;
        rc = 1.0 / k2;
      }
      if (rc < radius * (1.0 - 1e-9)) {
        char buf[160];
        std::snprintf(buf, sizeof buf,
                      "the path bends on a %.4g mm radius at %s (segment %d), "
                      "tighter than the tube's %.4g mm outer radius: the "
                      "bend's inside would fold through itself",
                      rc, At(q).c_str(), index + 1, radius);
        return buf;
      }
    }
    c.D1(t1, p, prevTangent);
    if (reversed)
      prevTangent.Reverse();
    havePrev = true;
  }
  return {};
}

// Where a tube of `radius` along `spine` runs through itself: two places on
// the path closer than the tube's diameter that lie further apart along it
// than pi r, half a turn of the tightest bend the tube can make
// (PipeSpineProblem refuses a tighter one). Nearer than that along the path,
// a bend no tighter than r keeps them 2r apart; further, nothing does: the
// turns of a helix whose pitch is under the diameter, or a path that comes
// back past itself. MakePipeShell sweeps such a tube without complaint and
// BRepCheck passes it; it is a solid that crosses itself. The path is
// sampled at most r/8 apart (up to 20000 points), so a pair found is
// nearer than the diameter; one missed is within r/16 of clearing.
struct SelfApproach {
  double distance = 0.0;
  gp_Pnt a, b;
};
static std::optional<SelfApproach> PipeSelfApproach(const TopoDS_Wire& spine,
                                                    double radius) {
  std::vector<BRepAdaptor_Curve> curves;
  std::vector<double> lengths;
  double total = 0.0;
  for (BRepTools_WireExplorer ex(spine); ex.More(); ex.Next()) {
    if (BRep_Tool::Degenerated(ex.Current()))
      continue;
    curves.emplace_back(ex.Current());
    lengths.push_back(GCPnts_AbscissaPoint::Length(curves.back()));
    total += lengths.back();
  }
  if (total <= 0.0)
    return std::nullopt;
  const double step = std::max(radius / 8.0, total / 20000.0);
  std::vector<gp_Pnt> pts;
  std::vector<double> at; // arc length from the path's start
  double before = 0.0;
  for (size_t k = 0; k < curves.size(); k++) {
    const int n =
        std::max(2, static_cast<int>(std::ceil(lengths[k] / step)) + 1);
    GCPnts_UniformAbscissa uni(curves[k], n);
    if (uni.IsDone()) {
      // An edge's direction in the wire does not matter: only the distance
      // along the path between samples does, and it is the edge's own.
      for (int i = 1; i <= uni.NbPoints(); i++) {
        const double u = uni.Parameter(i);
        pts.push_back(curves[k].Value(u));
        at.push_back(before + GCPnts_AbscissaPoint::Length(
                                  curves[k], curves[k].FirstParameter(), u));
      }
    }
    before += lengths[k];
  }
  const bool closed = pts.size() > 2 && pts.front().Distance(pts.back()) < 1e-7;
  const double closer = 2.0 * radius * (1.0 - 1e-9);
  const double apart = M_PI * radius;
  // Cells a diameter wide: a pair nearer than that is in neighbouring ones.
  const double cell = 2.0 * radius;
  const auto key = [&](const gp_Pnt& p) {
    const auto c = [&](double v) {
      return static_cast<int64_t>(std::floor(v / cell)) & 0x1fffff;
    };
    return (c(p.X()) << 42) | (c(p.Y()) << 21) | c(p.Z());
  };
  std::unordered_map<int64_t, std::vector<size_t>> grid;
  for (size_t i = 0; i < pts.size(); i++)
    grid[key(pts[i])].push_back(i);
  std::optional<SelfApproach> best;
  for (size_t i = 0; i < pts.size(); i++) {
    for (int dx = -1; dx <= 1; dx++)
      for (int dy = -1; dy <= 1; dy++)
        for (int dz = -1; dz <= 1; dz++) {
          const gp_Pnt q(pts[i].X() + dx * cell, pts[i].Y() + dy * cell,
                         pts[i].Z() + dz * cell);
          const auto it = grid.find(key(q));
          if (it == grid.end())
            continue;
          for (const size_t j : it->second) {
            if (j <= i)
              continue;
            double along = std::abs(at[j] - at[i]);
            if (closed)
              along = std::min(along, total - along);
            if (along <= apart)
              continue;
            const double d = pts[i].Distance(pts[j]);
            if (d < closer && (!best || d < best->distance))
              best = SelfApproach{d, pts[i], pts[j]};
          }
        }
  }
  return best;
}

CADShape PipeOuterSolid(const RegenContext& ctx, uint64_t pathId,
                        double outerDiameter, double extra,
                        std::string* error) {
  const auto fail = [&](const std::string& why) {
    if (error != nullptr)
      *error = why;
    return CADShape();
  };
  const double r = outerDiameter * 0.5 + extra;
  if (r <= 1e-9)
    return fail("a tube's outer diameter must be positive");
  const TopoDS_Wire spine = ResolveSweepPathWire(ctx, pathId);
  if (spine.IsNull())
    return fail(SweepPathError(ctx, pathId, "the tube's path"));
  // The tube itself was refused if its path came back within its diameter
  // (PipeFeature::Execute); grown by a gap, the cutter can reach itself
  // where the tube does not, and a cut by a solid that crosses itself is
  // not a cope.
  if (const std::optional<SelfApproach> self = PipeSelfApproach(spine, r)) {
    char buf[400];
    std::snprintf(
        buf, sizeof buf,
        "the tube's path passes %.4g mm from itself, between %s and "
        "%s, and with the %.4g mm gap the cut is a %.4g mm tube, "
        "which runs through itself there: give a gap under about %.3g mm",
        self->distance, At(self->a).c_str(), At(self->b).c_str(), extra,
        2.0 * r, std::max(0.0, 0.5 * self->distance - 0.5 * outerDiameter));
    return fail(buf);
  }
  const TopoDS_Wire section = StartSectionCircle(spine, r);
  if (section.IsNull())
    return fail("could not build a section at the tube path's start");
  CADShape solid =
      SweepProfileAlongSpine(section, spine, SweepFrame::CorrectedFrenet);
  if (!solid.IsValid() || solid.Volume() < 1e-9) {
    const std::string why = PipeSpineProblem(spine, r);
    return fail("the tube's outer sweep failed" +
                (why.empty() ? std::string() : ": " + why));
  }
  return solid;
}

PipeFeature::PipeFeature(const std::string& name, uint64_t pathId,
                         double outerDiameter, double wallThickness,
                         ExtrudeMode mode)
    : pathId(pathId), outerDiameter(outerDiameter),
      wallThickness(wallThickness), mode(mode) {
  m_name = name;
}

void PipeFeature::VisitExprs(const ExprVisitor& visit) {
  visit({outerDiameter, ExprQuantity::Length, "outer_diameter"});
  visit({wallThickness, ExprQuantity::Length, "wall_thickness"});
}

bool PipeFeature::Execute(RegenContext& ctx) {
  const double rOuter = outerDiameter * 0.5;
  if (rOuter <= 1e-9) {
    SetError("pipe needs a positive outer diameter");
    return false;
  }
  if (wallThickness < 0.0 || wallThickness >= rOuter) {
    SetError("pipe wall must be thinner than the radius");
    return false;
  }

  const TopoDS_Wire spine = ResolveSweepPathWire(ctx, pathId);
  if (spine.IsNull()) {
    SetError(SweepPathError(ctx, pathId, "pipe path"));
    return false;
  }

  // A path that bends tighter than the tube's own radius folds the bend's
  // inside through itself: the sweep can still answer a "valid" solid,
  // which is not a tube anyone can make. Refused, naming where.
  if (const std::string why = PipeSpineProblem(spine, rOuter, true);
      !why.empty()) {
    SetError("pipe cannot follow its path: " + why);
    return false;
  }

  // Nor through itself further along: refused, naming where and, along a
  // helix, its pitch, which is what to change.
  if (const std::optional<SelfApproach> self =
          PipeSelfApproach(spine, rOuter)) {
    char buf[320];
    std::snprintf(buf, sizeof buf,
                  "pipe cannot follow its path: the path passes %.4g mm from "
                  "itself, between %s and %s, closer than the tube's %.4g mm "
                  "outer diameter, so the tube runs through itself",
                  self->distance, At(self->a).c_str(), At(self->b).c_str(),
                  outerDiameter.value);
    std::string why = buf;
    const auto* helix = dynamic_cast<const CurveFeature*>(ctx.FindById(pathId));
    if (helix != nullptr && helix->kind == Curve3DKind::Helix) {
      std::snprintf(buf, sizeof buf,
                    ": the turns of helix '%s' are its pitch, %.4g mm, apart; "
                    "give it a pitch over the tube's diameter, or a thinner "
                    "tube",
                    helix->GetName().c_str(), helix->pitch.value);
      why += buf;
    }
    SetError(why);
    return false;
  }

  const TopoDS_Wire outerWire = StartSectionCircle(spine, rOuter);
  if (outerWire.IsNull()) {
    SetError("pipe could not build a section at the path start");
    return false;
  }
  CADShape result =
      SweepProfileAlongSpine(outerWire, spine, SweepFrame::CorrectedFrenet);
  if (!result.IsValid() || result.Volume() < 1e-9) {
    const std::string why = PipeSpineProblem(spine, rOuter);
    SetError("pipe sweep failed" + (why.empty() ? std::string() : ": " + why));
    return false;
  }

  // Hollow: subtract an inner pipe swept down the same spine.
  if (wallThickness > 1e-9) {
    const TopoDS_Wire innerWire =
        StartSectionCircle(spine, rOuter - wallThickness);
    CADShape inner =
        SweepProfileAlongSpine(innerWire, spine, SweepFrame::CorrectedFrenet);
    if (!inner.IsValid()) {
      SetError("pipe bore sweep failed");
      return false;
    }
    result = result.Difference(inner);
    if (!result.IsValid() || result.Volume() < 1e-9) {
      SetError("pipe bore subtraction produced an invalid solid");
      return false;
    }
  }

  ElementMap map;
  topo::NamePrimitiveElements(result, std::to_string(GetId()), map);
  return ApplyBodyModeReporting(ctx.bodies, std::move(result), std::move(map),
                                mode, *this);
}
