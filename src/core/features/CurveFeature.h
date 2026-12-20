// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/BentPath.h"
#include "core/Feature.h" // Feature + CADShape (via CADKernel.h)

#include <glm/glm.hpp>
#include <string>
#include <vector>

// How a Curve3D builds its geometry. Stored as a plain enum (not a variant) so
// each kind's parameters live as members, mirroring DatumAxisFeature — the
// serializer emits only the active kind's fields.
enum class Curve3DKind {
  FitSpline,   // interpolate through `points` (OCC GeomAPI_Interpolate)
  Helix,       // procedural helix on an axis
  ControlPoly, // B-spline with `points` as control poles (clamped, uniform)
  // A bent TUBE's centreline: straights between `points`, each corner turned
  // on a former of `radius`. Exactly what a bender is programmed with, and
  // exactly line-arc-line — where a fitted spline through sampled arc points
  // is neither, has no radius anything can read back, and bows between the
  // points on the straights (docs/tube/README.md#members-and-their-paths).
  BentPath,
  // A flexible run's centreline (docs/assemblies/routing.md#flexible-routes):
  // pieces from points[i] to points[i+1], each the cubic Hermite span with
  // the scaled end tangents tangents[2i] and tangents[2i+1], built as
  // biarcs within 0.1 mm of it (arcs sweep, mesh and weigh as fast as a
  // bent tube; the exact cubic swept as a high-degree surface cost seconds a
  // hose); a piece whose two tangents are zero is a straight. What a hose or
  // cable route writes; its Length() is the spans' own.
  Hermite,
};

// Where a helix on `axis` starts when its start_deg is 0: the direction
// OpenCASCADE's gp_Ax3(P, V) chooses, written out so it is OUR rule and can be
// documented — +X for a Z axis, +Z for a Y axis, -Z... (see the .cpp). Every
// helix made before start_deg existed started here, so none of them moves.
[[nodiscard]] glm::dvec3 HelixReference(const glm::dvec3& axis);

// A free 3D curve as its own history feature — the first Lobole geometry that
// is NOT a sketch entity and NOT a solid body (curves-3d-plan Phase 0). Like a
// datum, it contributes no body: Execute caches a resulting OCC edge plus a
// tessellated polyline that downstream features (Sweep path, Loft guide) and
// the viewport read back. A degenerate definition fails Execute, stopping
// regeneration there (the datum contract).
//
// Reuses the 2D-spline geometry machinery conceptually: FitSpline/ControlPoly
// end in a Geom_BSplineCurve, Helix in a curve-on-surface edge. All three
// tessellate through the same GCPnts sampler into `m_polyline`.
// The name a kind is written and refused by. One spelling: the serializer
// and the RPC surface both read this, so a new kind cannot be spelled two
// ways (the `bent_path` round shipped a kind the format history did not
// know, and that is the family of mistake).
[[nodiscard]] inline const char* Curve3DKindName(Curve3DKind kind) {
  switch (kind) {
  case Curve3DKind::FitSpline:
    return "fit_spline";
  case Curve3DKind::Helix:
    return "helix";
  case Curve3DKind::ControlPoly:
    return "control_poly";
  case Curve3DKind::BentPath:
    return "bent_path";
  case Curve3DKind::Hermite:
    return "hermite";
  }
  return "fit_spline";
}

// The wire a bent path is built as through `points` on a former of `radius`,
// with its bends and its length: what CurveFeature's own path is made by, for
// a path that is a copy of one (tube::MemberBodies). Invalid when it cannot
// be bent.
[[nodiscard]] CADShape BentPathShape(const std::vector<glm::dvec3>& points,
                                     double radius,
                                     std::vector<bentpath::Bend>& bends,
                                     double& length);

class CurveFeature : public Feature {
public:
  CurveFeature(const std::string& name,
               Curve3DKind kind = Curve3DKind::FitSpline);

  std::string TypeName() const override { return "Curve3D"; }

  std::unique_ptr<Feature> Clone() const override {
    return std::make_unique<CurveFeature>(*this);
  }
  void DetachDerivedShapes() override { DetachShape(m_edgeShape); }

  void CopyDerivedState(const Feature& executed) override {
    RestoreExecuted<CurveFeature>(executed);
  }

  bool Execute(RegenContext& ctx) override;

  // A bent path whose corners cannot be bent (a straight too short for the
  // bends at its ends, a doubled-back corner) is refused when it is ADDED,
  // not committed broken: it names nothing, so its geometry can only come
  // out one way, and a broken path committed anyway went on to fail the pipe
  // swept along it with a second, false message
  // (docs/tube/README.md#members-and-their-paths).
  [[nodiscard]] std::string WhyIncomplete() const override;

  // Names the Frames its points stand on, and nothing else.
  void VisitFeatureRefs(const RefVisitor& visit) const override {
    if (kind != Curve3DKind::Helix)
      for (uint64_t id : pointFrames)
        visit(id);
  }

  // A point on a Frame that is not an earlier one of the part is refused
  // naming the Frames there are; a bent path is checked at the points its
  // Frames put it.
  [[nodiscard]] std::string WhyRefusedOn(const std::vector<Body>& input,
                                         const Document& doc) const override;

  [[nodiscard]] bool IsDatum() const override { return true; }
  [[nodiscard]] RegenDependency DependencyKind() const override {
    return RegenDependency::DatumFree;
  }
  void VisitExprs(const ExprVisitor& visit) override;

  // Result of the last Execute (transient, rebuilt each regeneration, never
  // serialized — the defining parameters below are the persistent state).
  [[nodiscard]] const std::vector<glm::dvec3>& Polyline() const {
    return m_polyline;
  }
  // Holds a single TopoDS_Edge; downstream sweep/loft extract it. Null shape
  // when Execute failed.
  [[nodiscard]] const CADShape& EdgeShape() const { return m_edgeShape; }

  Curve3DKind kind = Curve3DKind::FitSpline;

  // FitSpline: fit points to interpolate. ControlPoly: control poles.
  std::vector<glm::dvec3> points;
  // Each point's coordinates' texts, "" for a number; as many as the points.
  std::vector<Vec3Exprs> pointsExpr;
  // A point that is a Frame's origin: its id, 0 for the point as typed;
  // empty when none is, else as many as the points. Execute writes the
  // Frame's origin into `points` (docs/modeling/README.md#datums-on-datums).
  std::vector<uint64_t> pointFrames;
  [[nodiscard]] uint64_t PointFrame(size_t i) const {
    return i < pointFrames.size() ? pointFrames[i] : 0;
  }
  ExprInt degree{3};   // ControlPoly effective degree (clamped to points-1)
  bool closed = false; // FitSpline periodic (ControlPoly ignores in v1)
  // Hermite: two per piece, its start and end tangent, scaled (mm).
  std::vector<glm::dvec3> tangents;

  // BentPath: one bend record per corner, filled by Execute — the schedule a
  // shop bends from, and what a check reads. Transient, like the polyline.
  using Bend = bentpath::Bend;
  [[nodiscard]] const std::vector<Bend>& Bends() const { return m_bends; }
  [[nodiscard]] double Length() const { return m_length; }

  // Helix parameters (axis frame + geometry).
  glm::dvec3 axisOrigin{0.0};
  Vec3Exprs axisOriginExpr;
  glm::dvec3 axisDir{0.0, 0.0, 1.0};
  ExprValue radius{1.0};
  ExprValue pitch{1.0}; // rise along the axis per full turn
  ExprValue turns{1.0};
  bool rightHanded = true;
  // Where the helix starts round its axis (v128), degrees, right-handed about
  // the axis from HelixReference(axisDir). 0 is where every helix started
  // before the field existed.
  ExprValue startDeg{0.0};

private:
  std::vector<glm::dvec3> m_polyline;
  CADShape m_edgeShape;
  std::vector<Bend> m_bends;
  double m_length = 0.0;
};
