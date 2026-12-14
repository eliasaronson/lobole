// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/features/PipeFeature.h"

#include "common/Logger.h"
#include "core/Angles.h"
#include "core/BodyMode.h"
#include "core/ElementHistory.h"
#include "core/SweepCrossing.h"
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

// Where a tube of `radius` along `spine` runs through itself: the turns of
// a helix whose pitch is under the diameter, or a path that comes back past
// itself (sweepcheck::PathSelfApproach). MakePipeShell sweeps such a tube
// without complaint and BRepCheck passes it; it is a solid that crosses
// itself.
using sweepcheck::SelfApproach;
static std::optional<SelfApproach> PipeSelfApproach(const TopoDS_Wire& spine,
                                                    double radius) {
  return sweepcheck::PathSelfApproach(spine, radius);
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
