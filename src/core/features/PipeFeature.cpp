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
#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepLProp_CLProps.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <GCPnts_UniformAbscissa.hxx>
#include <Geom_Surface.hxx>
#include <Standard_Failure.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <gp_Circ.hxx>
#include <gp_Pln.hxx>

#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Wire.hxx>
#include <algorithm>
#include <atomic>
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

std::atomic<uint64_t> gBoreBooleans{0};

// The plane a cap face lies on, its normal as the face's surface has it.
std::optional<gp_Dir> CapNormal(const TopoDS_Face& face) {
  BRepAdaptor_Surface s(TopoDS::Face(face.Oriented(TopAbs_FORWARD)));
  if (s.GetType() != GeomAbs_Plane)
    return std::nullopt;
  const gp_Pln pln = s.Plane();
  gp_Dir n = pln.Axis().Direction();
  if (!pln.Direct())
    n.Reverse();
  return n;
}

// The outer cap `outer` with the inner sweep's cap `inner`'s wire as its
// hole: the face the boolean leaves at that end, on the outer cap's plane.
std::optional<TopoDS_Face> AnnulusCap(const TopoDS_Face& outer,
                                      const TopoDS_Face& inner) {
  const std::optional<gp_Dir> no = CapNormal(outer), ni = CapNormal(inner);
  if (!no || !ni || no->IsNormal(*ni, 1e-6))
    return std::nullopt;
  const TopoDS_Face of = TopoDS::Face(outer.Oriented(TopAbs_FORWARD));
  const TopoDS_Face inf = TopoDS::Face(inner.Oriented(TopAbs_FORWARD));
  TopLoc_Location loc;
  const Handle(Geom_Surface) surface = BRep_Tool::Surface(of, loc);
  BRep_Builder b;
  TopoDS_Face face;
  b.MakeFace(face, surface, loc, BRep_Tool::Tolerance(of));
  for (TopoDS_Iterator it(of); it.More(); it.Next())
    b.Add(face, it.Value());
  // A hole runs the other way round the face's normal from its outline.
  const bool sameWay = no->Dot(*ni) > 0.0;
  for (TopoDS_Iterator it(inf); it.More(); it.Next())
    b.Add(face, sameWay ? it.Value().Reversed() : it.Value());
  return TopoDS::Face(face.Oriented(outer.Orientation()));
}

// The tube between two sweeps of one spine, `outer` the larger: the outer
// sweep's walls, the inner sweep's turned inside out, and the two annular
// caps -- the solid `outer.Difference(inner)` gives, built from the faces the
// sweeps already have instead of intersecting them. The faces come in the
// order that boolean puts them (outer wall 0, the start cap, then each
// outer wall with the inner wall before it, the end cap, the last inner
// wall), so every face and edge index -- and every name made from them
// ('2/face62', a clip's joint, a measurement) -- is the one the boolean
// gave; test_pipe.cpp holds it face by face, edge by edge, against the
// boolean. Nullopt when the sweeps are not that shape (a closed path has
// no caps), and the caller cuts.
std::optional<CADShape> TubeFromSweeps(const CADShape& outer,
                                       const CADShape& inner) {
  std::vector<TopoDS_Face> o, in;
  for (TopExp_Explorer e(outer.GetShape(), TopAbs_FACE); e.More(); e.Next())
    o.push_back(TopoDS::Face(e.Current()));
  for (TopExp_Explorer e(inner.GetShape(), TopAbs_FACE); e.More(); e.Next())
    in.push_back(TopoDS::Face(e.Current()));
  if (o.size() < 3 || o.size() != in.size())
    return std::nullopt;
  const size_t n = o.size() - 2; // the walls; the two caps last
  for (size_t k = 0; k < n; k++)
    if (CapNormal(o[k]) || CapNormal(in[k]))
      return std::nullopt;
  const std::optional<TopoDS_Face> start = AnnulusCap(o[n], in[n]);
  const std::optional<TopoDS_Face> end = AnnulusCap(o[n + 1], in[n + 1]);
  if (!start || !end)
    return std::nullopt;
  BRep_Builder b;
  TopoDS_Shell shell;
  b.MakeShell(shell);
  b.Add(shell, o[0]);
  b.Add(shell, *start);
  for (size_t k = 1; k < n; k++) {
    b.Add(shell, o[k]);
    b.Add(shell, in[k - 1].Reversed());
  }
  b.Add(shell, *end);
  b.Add(shell, in[n - 1].Reversed());
  shell.Closed(true);
  TopoDS_Solid solid;
  b.MakeSolid(solid);
  b.Add(solid, shell);
  TopoDS_Compound result; // as the boolean answers
  b.MakeCompound(result);
  b.Add(result, solid);
  return CADShape(result);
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

uint64_t PipeBoreBooleans() {
  return gBoreBooleans.load(std::memory_order_relaxed);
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

  // Hollow: an inner pipe swept down the same spine, its walls turned in
  // and the caps made rings (TubeFromSweeps) -- else cut from the outer.
  if (wallThickness > 1e-9) {
    const TopoDS_Wire innerWire =
        StartSectionCircle(spine, rOuter - wallThickness);
    CADShape inner =
        SweepProfileAlongSpine(innerWire, spine, SweepFrame::CorrectedFrenet);
    if (!inner.IsValid()) {
      SetError("pipe bore sweep failed");
      return false;
    }
    if (std::optional<CADShape> tube = TubeFromSweeps(result, inner)) {
      result = std::move(*tube);
    } else {
      gBoreBooleans.fetch_add(1, std::memory_order_relaxed);
      result = result.Difference(inner);
    }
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
