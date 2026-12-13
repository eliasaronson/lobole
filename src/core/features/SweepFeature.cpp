// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/features/SweepFeature.h"

#include "common/Logger.h"
#include "core/Angles.h"
#include "core/BodyMode.h"
#include "core/ElementHistory.h"
#include "core/Measure.h"
#include "core/features/CurveFeature.h"
#include "core/features/SketchFeature.h"
#include "core/sketch/SketchProfile.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepFill_TypeOfContact.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Tool.hxx>
#include <GCPnts_UniformAbscissa.hxx>
#include <GeomFill_CorrectedFrenet.hxx>
#include <GeomFill_Frenet.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Wire.hxx>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <optional>
#include <vector>

TopoDS_Wire ResolveSweepPathWire(const RegenContext& ctx, uint64_t pathId) {
  const Feature* f = ctx.FindById(pathId);
  if (!f)
    return TopoDS_Wire();
  if (const auto* sk = dynamic_cast<const SketchFeature*>(f))
    return sketch::BuildOpenPathWire(sk->plane, sk->entities);
  if (const auto* cv = dynamic_cast<const CurveFeature*>(f)) {
    const TopoDS_Shape& shape = cv->EdgeShape().GetShape();
    if (shape.IsNull())
      return TopoDS_Wire();
    // A bent path is several edges — straights and arcs — so the curve holds
    // a WIRE, and a spine is a wire either way.
    if (shape.ShapeType() == TopAbs_WIRE)
      return TopoDS::Wire(shape);
    if (shape.ShapeType() != TopAbs_EDGE)
      return TopoDS_Wire();
    BRepBuilderAPI_MakeWire wire(TopoDS::Edge(shape));
    return wire.IsDone() ? wire.Wire() : TopoDS_Wire();
  }
  return TopoDS_Wire();
}

std::string SweepPathError(const RegenContext& ctx, uint64_t pathId,
                           const std::string& role) {
  const Feature* f = ctx.FindById(pathId);
  if (f != nullptr && !f->GetError().empty())
    return role + " '" + f->GetName() +
           "' failed to build, so there is nothing to sweep along: fix that "
           "feature first";
  return role + " must be an open sketch chain or a 3D curve";
}

CADShape SweepSectionsAlongSpine(const std::vector<TopoDS_Wire>& profiles,
                                 const TopoDS_Wire& spine, SweepFrame frame,
                                 const TopoDS_Wire& guide, bool scaleToGuide,
                                 const gp_Dir& binormal) {
  if (profiles.empty() || spine.IsNull())
    return CADShape();
  try {
    // MakePipeShell (not MakePipe) so sharp path corners are handled: a plain
    // MakePipe truncates the sweep at the first corner. RightCorner mitres
    // them, the two pieces meeting on the corner's bisecting plane, as a
    // sharp path means: RoundCorner turned the section about the corner, and
    // an 8 x 5 bar swept round a right angle came out 2782.83 mm3 for the
    // mitred 2800. The trihedron mode controls how the section is carried.
    // Multiple profiles skin a solid through all sections along the spine (the
    // guided-loft path, mirroring FreeCAD's PartDesign Pipe).
    BRepOffsetAPI_MakePipeShell shell(spine);
    shell.SetTransitionMode(BRepBuilderAPI_RightCorner);
    if (!guide.IsNull()) {
      // A guide curve (auxiliary spine) supersedes the frame: it carries the
      // sections as they travel — the "two directions" sweep/loft.
      // ContactOnBorder makes them scale to touch the guide; NoContact only
      // reorients them.
      shell.SetMode(guide, /*CurvilinearEquivalence=*/Standard_True,
                    scaleToGuide ? BRepFill_ContactOnBorder
                                 : BRepFill_NoContact);
    } else {
      switch (frame) {
      case SweepFrame::Frenet:
        shell.SetMode(/*IsFrenet=*/Standard_True);
        break;
      case SweepFrame::CorrectedFrenet:
        shell.SetMode(/*IsFrenet=*/Standard_False);
        break;
      case SweepFrame::Fixed:
        break; // leave OCC's default discrete trihedron
      case SweepFrame::Binormal:
        shell.SetMode(binormal);
        break;
      }
    }
    for (const TopoDS_Wire& p : profiles) {
      if (p.IsNull())
        return CADShape();
      shell.Add(p);
    }
    shell.Build();
    if (!shell.IsDone() || !shell.MakeSolid())
      return CADShape();
    return CADShape(shell.Shape());
  } catch (const Standard_Failure&) {
    return CADShape();
  }
}

CADShape SweepProfileAlongSpine(const TopoDS_Wire& profile,
                                const TopoDS_Wire& spine, SweepFrame frame,
                                const TopoDS_Wire& guide,
                                const gp_Dir& binormal) {
  return SweepSectionsAlongSpine(std::vector<TopoDS_Wire>{profile}, spine,
                                 frame, guide, /*scaleToGuide=*/false,
                                 binormal);
}

// Where the turns of a sweep along a helix run into one another. In the
// axis' cylindrical frame a point at (r, phi, z), phi counted on along the
// turns, has the screw height z' = z - pitch phi / 2pi: a turn of the helix
// keeps z', and the next turn round crosses the same half-plane through the
// axis a pitch higher. The section at each place along the path, carried
// there by the sweep's own trihedron law (corrected Frenet turns it about
// the path as it goes; Frenet carries it unturned), throws a shadow Q in
// (r, z'), and the section one turn on throws Q'; the turns meet where Q
// and Q' + pitch do, at one radius. What counts is the reach ALONG the
// axis: a flat profile (wide across the axis, short along it) passes
// however far it reaches out, which a bounding radius against the pitch
// would refuse. The path is sampled 64 times a turn and each shadow sliced
// at 256 radii; a profile round the axis is not asked.
struct HelixTurnsMeet {
  double span = 0.0;   // the section's reach along the axis at `radius`
  double radius = 0.0; // the distance from the axis where it is
  double turnsIn = 0.0;
  double twistDeg = 0.0; // how far the frame turns the section, end to end
};
static std::optional<HelixTurnsMeet>
HelixSweepTurnsMeet(const TopoDS_Wire& profile, const TopoDS_Wire& spine,
                    const CurveFeature& helix, SweepFrame frame) {
  const double pitch = helix.pitch;
  const double turns = helix.turns;
  if (turns <= 1.0 || pitch <= 1e-9)
    return std::nullopt;
  TopoDS_Edge edge;
  int edges = 0;
  for (TopExp_Explorer ex(spine, TopAbs_EDGE); ex.More(); ex.Next(), edges++)
    edge = TopoDS::Edge(ex.Current());
  if (edges != 1)
    return std::nullopt;
  const glm::dvec3 d = glm::length(helix.axisDir) > 1e-9
                           ? glm::normalize(helix.axisDir)
                           : glm::dvec3(0, 0, 1);
  const glm::dvec3 axisX = HelixReference(d);
  const glm::dvec3 axisY = glm::cross(d, axisX);
  const double hand = helix.rightHanded ? 1.0 : -1.0;
  const auto vec = [](const gp_XYZ& p) {
    return glm::dvec3(p.X(), p.Y(), p.Z());
  };

  // The profile's boundary, in order.
  std::vector<glm::dvec3> boundary;
  for (BRepTools_WireExplorer ex(profile); ex.More(); ex.Next()) {
    if (BRep_Tool::Degenerated(ex.Current()))
      continue;
    BRepAdaptor_Curve c(ex.Current());
    const bool reversed = ex.Orientation() == TopAbs_REVERSED;
    const int n = c.GetType() == GeomAbs_Line ? 1 : 64;
    for (int k = 0; k < n; k++) {
      const double f = static_cast<double>(k) / n;
      const double t0 = reversed ? c.LastParameter() : c.FirstParameter();
      const double t1 = reversed ? c.FirstParameter() : c.LastParameter();
      boundary.push_back(vec(c.Value(t0 + f * (t1 - t0)).XYZ()));
    }
  }
  if (boundary.size() < 3)
    return std::nullopt;

  // The frames the sweep carries the section by: MakePipeShell's default
  // law (SweepFrame::Fixed) is the corrected Frenet one.
  Handle(GeomFill_TrihedronLaw) law;
  if (frame == SweepFrame::Frenet)
    law = new GeomFill_Frenet();
  else if (frame == SweepFrame::CorrectedFrenet || frame == SweepFrame::Fixed)
    law = new GeomFill_CorrectedFrenet();
  else
    return std::nullopt;
  Handle(BRepAdaptor_Curve) curve = new BRepAdaptor_Curve(edge);
  const int perTurn = 64;
  const int samples = static_cast<int>(std::ceil(turns * perTurn)) + 1;
  try {
    // SetCurve answers whether the law stayed plain Frenet (corrected
    // Frenet's "false" is that it corrects), not whether it failed.
    law->SetCurve(curve);
    GCPnts_UniformAbscissa uni(*curve, samples);
    if (!uni.IsDone() || uni.NbPoints() != samples)
      return std::nullopt;
    // One sample a turn on, by arc length (a helix's is even in angle).
    const double step = (turns * perTurn) / (samples - 1);
    const int turn = static_cast<int>(std::lround(perTurn / step));

    std::vector<std::vector<glm::dvec2>> shadows(samples);
    glm::dvec3 t0, n0, b0, o0;
    double phiPath = 0.0, phiPrev = 0.0;
    for (int i = 0; i < samples; i++) {
      const double u = uni.Parameter(i + 1);
      gp_Vec tv, nv, bv;
      law->D0(u, tv, nv, bv);
      const glm::dvec3 o = vec(curve->Value(u).XYZ());
      const glm::dvec3 t = glm::normalize(vec(tv.XYZ()));
      const glm::dvec3 n = glm::normalize(vec(nv.XYZ()));
      const glm::dvec3 b = glm::normalize(vec(bv.XYZ()));
      if (i == 0) {
        t0 = t, n0 = n, b0 = b, o0 = o;
      }
      const glm::dvec3 ov = o - helix.axisOrigin;
      const double phi = std::atan2(glm::dot(ov, axisY), glm::dot(ov, axisX));
      if (i > 0) {
        double dphi = phi - phiPrev;
        dphi -= 2.0 * M_PI * std::round(dphi / (2.0 * M_PI));
        phiPath += dphi;
      }
      phiPrev = phi;
      std::vector<glm::dvec2>& q = shadows[i];
      double winding = 0.0, prevOff = 0.0, firstOff = 0.0;
      for (size_t k = 0; k < boundary.size(); k++) {
        const glm::dvec3 l = boundary[k] - o0;
        const glm::dvec3 v = o + glm::dot(l, t0) * t + glm::dot(l, n0) * n +
                             glm::dot(l, b0) * b - helix.axisOrigin;
        const double x = glm::dot(v, axisX), y = glm::dot(v, axisY);
        double off = std::atan2(y, x) - phi;
        off -= 2.0 * M_PI * std::round(off / (2.0 * M_PI));
        if (k > 0) {
          double dw = off - prevOff;
          dw -= 2.0 * M_PI * std::round(dw / (2.0 * M_PI));
          winding += dw;
          off = prevOff + dw;
        } else {
          firstOff = off;
        }
        prevOff = off;
        q.push_back(
            {std::hypot(x, y),
             glm::dot(v, d) - hand * pitch * (phiPath + off) / (2.0 * M_PI)});
      }
      // A section round the axis has no shadow on one half-plane: its
      // angle about the axis winds a whole turn on the way round.
      double back = firstOff - prevOff;
      back -= 2.0 * M_PI * std::round(back / (2.0 * M_PI));
      if (std::abs(winding + back) > M_PI)
        return std::nullopt;
    }

    // The stretches of z' a shadow covers at radius r, in pairs.
    const auto stretches = [](const std::vector<glm::dvec2>& q, double r,
                              double shift, std::vector<double>& zs) {
      zs.clear();
      for (size_t k = 0; k < q.size(); k++) {
        const glm::dvec2& a = q[k];
        const glm::dvec2& b = q[(k + 1) % q.size()];
        if ((a.x <= r) != (b.x <= r))
          zs.push_back(shift + a.y + (b.y - a.y) * (r - a.x) / (b.x - a.x));
      }
      std::sort(zs.begin(), zs.end());
    };
    const auto rRange = [](const std::vector<glm::dvec2>& q) {
      glm::dvec2 out(q[0].x, q[0].x);
      for (const glm::dvec2& a : q)
        out = {std::min(out.x, a.x), std::max(out.y, a.x)};
      return out;
    };
    std::optional<HelixTurnsMeet> worst;
    constexpr int kSlices = 256;
    std::vector<double> lo, hi;
    for (int i = 0; i + turn < samples; i++) {
      const std::vector<glm::dvec2>& qa = shadows[i];
      const std::vector<glm::dvec2>& qb = shadows[i + turn];
      const glm::dvec2 ra = rRange(qa), rb = rRange(qb);
      const double r0 = std::max(ra.x, rb.x), r1 = std::min(ra.y, rb.y);
      if (r1 <= r0)
        continue;
      for (int k = 0; k < kSlices; k++) {
        const double r = r0 + (k + 0.5) * (r1 - r0) / kSlices;
        stretches(qa, r, 0.0, lo);
        stretches(qb, r, pitch, hi);
        bool meet = false;
        for (size_t a = 0; a + 1 < lo.size() && !meet; a += 2)
          for (size_t b = 0; b + 1 < hi.size() && !meet; b += 2)
            meet = hi[b] <= lo[a + 1] + 1e-9 * pitch &&
                   lo[a] <= hi[b + 1] + 1e-9 * pitch;
        if (!meet)
          continue;
        const double span =
            std::max(lo.back() - lo.front(), hi.back() - hi.front());
        if (!worst || span > worst->span)
          worst = HelixTurnsMeet{span, r, i * step / perTurn, 0.0};
      }
    }
    if (worst && frame != SweepFrame::Frenet) {
      // How far the frame turned the section by the end, against Frenet's.
      GeomFill_Frenet frenet;
      {
        frenet.SetCurve(curve);
        const auto turned = [&](double u) {
          gp_Vec t, n, b, ft, fn, fb;
          law->D0(u, t, n, b);
          frenet.D0(u, ft, fn, fb);
          return std::atan2(n.Dot(fb), n.Dot(fn));
        };
        // Summed over the samples, so a turn past half a revolution counts.
        double twist = 0.0;
        double prev = turned(uni.Parameter(1));
        for (int i = 2; i <= samples; i++) {
          const double now = turned(uni.Parameter(i));
          double dw = now - prev;
          dw -= 2.0 * M_PI * std::round(dw / (2.0 * M_PI));
          twist += dw;
          prev = now;
        }
        worst->twistDeg = angles::ToDegrees(std::abs(twist));
      }
    }
    return worst;
  } catch (const Standard_Failure&) {
    return std::nullopt;
  }
}

SweepFeature::SweepFeature(const std::string& name, uint64_t profileSketchId,
                           uint64_t pathSketchId, ExtrudeMode mode)
    : profileSketchId(profileSketchId), pathSketchId(pathSketchId), mode(mode) {
  m_name = name;
}

bool SweepFeature::Execute(RegenContext& ctx) {
  const auto* prof =
      dynamic_cast<const SketchFeature*>(ctx.FindById(profileSketchId));
  if (!prof) {
    SetError("sweep needs a profile sketch (missing or suppressed)");
    return false;
  }
  // A sketch that failed this regeneration still holds its last plane and
  // profile; building from those puts the feature where the reference used
  // to be (a rib on a plane 9e15 mm out spun a boolean for minutes).
  if (!prof->GetError().empty()) {
    SetError("profile sketch '" + prof->GetName() +
             "' failed: " + prof->GetError());
    return false;
  }

  const auto loops = sketch::BuildLoops(prof->entities);
  const TopoDS_Wire profileWire = sketch::BuildProfileWire(prof->plane, loops);
  if (profileWire.IsNull()) {
    SetError("sweep profile has no single closed loop");
    return false;
  }
  // The path can be a sketch (lines/arcs/splines) or a Curve3D (fit-spline,
  // helix, control-poly) — curves-3d Phase 1.
  const TopoDS_Wire spine = ResolveSweepPathWire(ctx, pathSketchId);
  if (spine.IsNull()) {
    SetError(SweepPathError(ctx, pathSketchId, "sweep path"));
    return false;
  }
  // Optional guide curve ("two directions", curves-3d Phase 3): a second
  // sketch/Curve3D that orients the section along the sweep.
  TopoDS_Wire guide;
  if (guideId != 0) {
    guide = ResolveSweepPathWire(ctx, guideId);
    if (guide.IsNull()) {
      SetError(SweepPathError(ctx, guideId, "sweep guide"));
      return false;
    }
  }

  // Along a helix, the turns a pitch apart must clear the profile: the
  // sweep builds them through each other without complaint, and BRepCheck
  // passes the solid (only check_geometry's deep check sees it). A guide
  // carries the section its own way, so it is not asked.
  if (const auto* helix =
          dynamic_cast<const CurveFeature*>(ctx.FindById(pathSketchId));
      helix != nullptr && helix->kind == Curve3DKind::Helix && guide.IsNull()) {
    if (const std::optional<HelixTurnsMeet> meet =
            HelixSweepTurnsMeet(profileWire, spine, *helix, frame)) {
      char buf[560];
      int n = std::snprintf(
          buf, sizeof buf,
          "sweep runs into itself: the turns of helix '%s' are its pitch, "
          "%.4g mm, apart along its axis, and the profile spans %.4g mm along "
          "it (%.4g mm from the axis, %.3g turns in), so one turn runs into "
          "the next; give the helix a pitch over %.4g mm, or a profile "
          "shorter along the axis",
          helix->GetName().c_str(), helix->pitch.value, meet->span,
          meet->radius, meet->turnsIn, meet->span);
      if (meet->twistDeg > 1.0 && n > 0 && n < static_cast<int>(sizeof buf))
        std::snprintf(buf + n, sizeof buf - n,
                      " (the %s frame turns the profile %.3g degrees about "
                      "the path by the end; frame 'frenet' carries it "
                      "unturned)",
                      frame == SweepFrame::Fixed ? "fixed" : "corrected_frenet",
                      meet->twistDeg);
      SetError(buf);
      return false;
    }
  }

  CADShape result = SweepProfileAlongSpine(profileWire, spine, frame, guide);
  // A sweep can also come back as something OCC calls a solid, with a
  // plausible volume, whose faces are NOT CONNECTED to one another — one
  // loose piece per path edge. A profile 7 degrees off perpendicular to the
  // spine start is enough to produce it, and the kernel says nothing:
  // MakePipeShell reports done, MakeSolid returns true, the body's digest
  // counts one solid, and the STEP writes a solid that no reader can read
  // back as one. Only BRepCheck sees it. Refusing here is what stops a part
  // that looks right in the viewport from being exported as loose surfaces.
  const bool disconnected =
      result.IsValid() && !Measure::CheckGeometry(result).valid;
  if (!result.IsValid() || result.Volume() < 1e-9 || disconnected) {
    if (disconnected) {
      const Measure::GeometryReport rep = Measure::CheckGeometry(result);
      std::string why;
      for (const std::string& r : rep.reasons)
        why += (why.empty() ? "" : ", ") + r;
      SetError("sweep produced an unusable solid (" +
               (why.empty() ? std::string("failed B-Rep validity") : why) +
               ") — the profile must be perpendicular to the path where the "
               "path STARTS; a few degrees off is enough");
      return false;
    }
    SetError("sweep failed (profile not perpendicular to the path start?)");
    return false;
  }
  // A profile with inner loops (a ring, a duct's wall): each hole swept the
  // same way and cut from the outer sweep, as an Extrude makes the ring.
  // Swept alone, the outer loop filled the hole: a square duct swept along
  // its path came out solid.
  const std::vector<TopoDS_Wire> holes =
      sketch::BuildProfileHoleWires(prof->plane, loops);
  for (size_t h = 0; h < holes.size(); h++) {
    const CADShape hole = SweepProfileAlongSpine(holes[h], spine, frame, guide);
    if (!hole.IsValid() || hole.Volume() < 1e-9) {
      SetError("sweep: inner loop " + std::to_string(h + 1) + " of " +
               std::to_string(holes.size()) +
               " of the profile did not sweep along the path");
      return false;
    }
    try {
      BRepAlgoAPI_Cut cut(result.GetShape(), hole.GetShape());
      cut.Build();
      if (!cut.IsDone()) {
        SetError("sweep: cutting inner loop " + std::to_string(h + 1) +
                 " from the outer sweep failed");
        return false;
      }
      result = CADShape(cut.Shape());
    } catch (const Standard_Failure&) {
      SetError("sweep: cutting inner loop " + std::to_string(h + 1) +
               " from the outer sweep failed inside OpenCASCADE");
      return false;
    }
  }
  if (!holes.empty() && (!result.IsValid() || result.Volume() < 1e-9 ||
                         !Measure::CheckGeometry(result).valid)) {
    SetError("sweep: the profile's inner loops left no valid solid");
    return false;
  }
  ElementMap map;
  topo::NamePrimitiveElements(result, std::to_string(GetId()), map);
  return ApplyBodyModeReporting(ctx.bodies, std::move(result), std::move(map),
                                mode, *this);
}
