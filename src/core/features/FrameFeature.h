// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/ElementMap.h"
#include "core/Feature.h"

#include <glm/glm.hpp>
#include <optional>
#include <string>
#include <vector>

// How a Frame gets its placement.
//
//   Explicit    origin (+expressions) and two directions typed in.
//   FromElement the frame of ONE face or edge (a planar face: centroid +
//               normal; a cylindrical/conical/spherical face or a circular
//               edge: centre + axis), or of SEVERAL circular elements — a
//               bolt circle: origin = the mean of their centres, Z = their
//               common axis, X = toward the first of them.
//   Offset      another Frame (or the part origin when parentId is 0) moved
//               by a translation and an XYZ rotation, both expression-driven.
//   Through     three POINTS (docs/modeling/README.md#datums-on-datums): the
//               origin, the point Z aims at, and optionally one in the XZ
//               half-plane on +X. Each is a Frame of the part or three
//               numbers with expressions, so an axis from one hardpoint to
//               another follows either.
enum class FrameKind { Explicit, FromElement, Offset, Through };

// A point a datum stands on (docs/modeling/README.md#datums-on-datums): the
// origin of a Frame of the same part, earlier in its history, or three
// coordinates, each a number or an expression. A Frame's point is a
// reference the datum reports among its feature refs, so order and deletion
// are checked as for any.
struct DatumPoint {
  uint64_t frameId = 0; // a Frame of this part; 0 = `at`
  glm::dvec3 at{0.0};   // the coordinates; Execute writes a Frame's origin
  Vec3Exprs expr;       // their texts, "" for a number (none with a Frame)
  bool operator==(const DatumPoint&) const = default;
};

// What a route wants to know about a frame it passes through
// (docs/assemblies/routing.md#route-points): the hole the run goes through
// (a clip's bore, a gland's seal, a barb's outside for a hose), the straight
// it keeps out of the frame before it may bend (unset: 1.5 x the run's
// diameter), and the length inside a connector a wire's cut adds.
// Each number takes an expression of the part's variables.
struct FrameRoute {
  ExprValue boreMm;
  std::optional<ExprValue> stubMm;
  std::optional<ExprValue> internalMm;
  // A grommet's: the hole in a panel it is fitted in
  // (docs/assemblies/routing.md#allowance-and-the-grommet).
  std::optional<ExprValue> panelHoleMm;
  bool operator==(const FrameRoute&) const = default;
};

// A named datum frame as a history feature
// (docs/assemblies/solver.md#connector-frames). It is the thing a mate
// connector anchors to by NAME — the mate as designed, instead of the centroid
// of whatever face happened to be nearby — and the thing a script positions
// against without ever transcribing a coordinate. Contributes no body. A
// definition that does not resolve (an element gone, a parent missing, a bolt
// circle whose axes disagree) fails Execute and stops regeneration there, the
// datum contract, so nothing downstream silently mates to a stale frame.
class FrameFeature : public Feature {
public:
  FrameFeature(const std::string& name, FrameKind kind = FrameKind::Explicit);

  [[nodiscard]] std::string TypeName() const override { return "Frame"; }

  std::unique_ptr<Feature> Clone() const override {
    return std::make_unique<FrameFeature>(*this);
  }

  void CopyDerivedState(const Feature& executed) override {
    RestoreExecuted<FrameFeature>(executed);
  }

  bool Execute(RegenContext& ctx) override;

  void VisitFeatureRefs(const RefVisitor& visit) const override {
    visit(parentId); // Offset kind: the frame this one hangs off
    VisitRefs(elements, visit);
    if (kind == FrameKind::Through) { // the Frames its points stand on
      visit(throughOrigin.frameId);
      visit(toward.frameId);
      if (beside)
        visit(beside->frameId);
    }
  }

  // A Through frame naming a Frame that is not an earlier one of the part,
  // or whose points coincide or are collinear, is refused by add_feature,
  // modify_feature and the editor's accept, naming the points.
  [[nodiscard]] std::string WhyRefusedOn(const std::vector<Body>& input,
                                         const Document& doc) const override;

  [[nodiscard]] bool IsDatum() const override { return true; }
  [[nodiscard]] RegenDependency DependencyKind() const override {
    return kind == FrameKind::FromElement ? RegenDependency::FullChain
                                          : RegenDependency::DatumFree;
  }

  void VisitExprs(const ExprVisitor& visit) override {
    // Vectors the geometry reads whole, so each coordinate is a pair.
    if (kind == FrameKind::Through) {
      // A point on a Frame has no numbers of its own.
      if (throughOrigin.frameId == 0)
        VisitVec3Exprs(visit, throughOrigin.at, throughOrigin.expr,
                       ExprQuantity::Length, "origin");
      if (toward.frameId == 0)
        VisitVec3Exprs(visit, toward.at, toward.expr, ExprQuantity::Length,
                       "toward");
      if (beside && beside->frameId == 0)
        VisitVec3Exprs(visit, beside->at, beside->expr, ExprQuantity::Length,
                       "beside");
    }
    for (int i = 0; i < 3; i++) {
      const std::string k = std::to_string(i);
      if (kind != FrameKind::Through) // Through's origin is a point's
        visit({originExpr[i], origin[i], ExprQuantity::Length, "origin/" + k});
      visit({offsetExpr[i], offset[i], ExprQuantity::Length, "offset/" + k});
      visit({rotationExpr[i], rotationDeg[i], ExprQuantity::Angle,
             "rotation_deg/" + k});
    }
    if (route) {
      visit({route->boreMm, ExprQuantity::Length, "route/bore_mm"});
      if (route->stubMm)
        visit({*route->stubMm, ExprQuantity::Length, "route/stub_mm"});
      if (route->internalMm)
        visit({*route->internalMm, ExprQuantity::Length, "route/internal_mm"});
      if (route->panelHoleMm)
        visit(
            {*route->panelHoleMm, ExprQuantity::Length, "route/panel_hole_mm"});
    }
  }

  // The resolved frame, part space: columns X, Y, Z, origin (frame::Build).
  [[nodiscard]] const glm::dmat4& Matrix() const { return m_frame; }
  [[nodiscard]] glm::dvec3 Origin() const { return glm::dvec3(m_frame[3]); }
  [[nodiscard]] glm::dvec3 XAxis() const { return glm::dvec3(m_frame[0]); }
  [[nodiscard]] glm::dvec3 YAxis() const { return glm::dvec3(m_frame[1]); }
  [[nodiscard]] glm::dvec3 ZAxis() const { return glm::dvec3(m_frame[2]); }

  FrameKind kind = FrameKind::Explicit;

  // Explicit: the origin (expression-driven, mirrors ExtrudeFeature's
  // ExtrudeFeature::distance: a value and its text) and the axes as plain
  // directions.
  double origin[3] = {0.0, 0.0, 0.0};
  std::string originExpr[3];
  glm::dvec3 zAxis{0.0, 0.0, 1.0};
  glm::dvec3 xAxis{1.0, 0.0, 0.0};

  // FromElement: one face/edge, or several circular ones (a bolt circle).
  std::vector<ElementRef> elements;
  bool flip = false; // negate Z (a face's outward normal points AWAY from
                     // the part; a connector usually wants INTO it)

  // Offset: parent Frame feature id (0 = the part origin), then translate by
  // `offset` in the parent's axes and rotate by XYZ Euler degrees, applied
  // as parent · T(offset) · Rx · Ry · Rz.
  uint64_t parentId = 0;
  double offset[3] = {0.0, 0.0, 0.0};
  std::string offsetExpr[3];
  double rotationDeg[3] = {0.0, 0.0, 0.0};
  std::string rotationExpr[3];

  // Through: the origin, the point Z aims at (Z = toward - origin) and,
  // optionally, a point on the +X side of the XZ plane (X = its offset
  // square to Z); without one, X is frame::Build's fixed perpendicular.
  DatumPoint throughOrigin;
  DatumPoint toward{0, glm::dvec3(0.0, 0.0, 1.0), {}};
  std::optional<DatumPoint> beside;

  // The route block (v-pending; docs/assemblies/routing.md#route-points):
  // any Frame can be a route's stop, and one with this block has its fit
  // checked. Every kind takes one.
  std::optional<FrameRoute> route;

private:
  glm::dmat4 m_frame{1.0};
};

namespace frame {
// The frame of one face or edge among `bodies`: a planar face gives its
// centroid + outward normal + in-plane U; a cylindrical/conical/spherical
// face or a circular edge gives its centre + axis (`circular` = true). On
// failure `why` names what exists (the bodies' producers, or the similar
// names when a later feature extended this one). Shared by the Frame
// feature and the `frame` query so both answer identically.
bool ElementFrame(const std::vector<Body>& bodies, const ElementRef& ref,
                  glm::dvec3& origin, glm::dvec3& axis, glm::dvec3& xHint,
                  bool& circular, std::string& why);

// The origin of Frame `frameId`, which must be an earlier Frame of the
// regeneration that resolved; false with `why` naming the Frames before
// (docs/modeling/README.md#datums-on-datums). What every datum's point on a
// Frame reads.
bool PointOnFrame(const RegenContext& ctx, uint64_t frameId, glm::dvec3& out,
                  std::string& why);

// The same answer from a document as it stands, for a refusal before
// anything is committed: `self` is the feature asking (found by its id, the
// Frames before it count; not found, it is being added at the end and every
// Frame counts).
bool PointOnFrame(const Document& doc, const Feature& self, uint64_t frameId,
                  glm::dvec3& out, std::string& why);

// A copy of `f` with its expressions evaluated over `doc`'s variables, as
// regeneration would: what a refusal checks before anything is committed
// (a point typed as expressions carries its texts, not yet their values).
std::unique_ptr<Feature> EvaluatedCopy(const Feature& f, const Document& doc);

// A point's label in a refusal: "origin (Frame 'hp_a')" or
// "toward (1, 2, 3)". `doc` may be null (the name is then the id).
std::string PointLabel(const std::string& role, uint64_t frameId,
                       const glm::dvec3& at, const Document* doc,
                       const RegenContext* ctx = nullptr);

// Why points that must span something do not (empty = they do): two that
// coincide (within 1e-6 mm), or with `collinear` set, three on one line.
// Labels name each point (PointLabel).
std::string WhyDegenerate(const std::vector<glm::dvec3>& points,
                          const std::vector<std::string>& labels,
                          bool collinear);
} // namespace frame
