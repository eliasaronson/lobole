// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "cad/SketchPlane.h" // PlaneType
#include "core/ElementMap.h"
#include "core/Feature.h"

#include <cstdint>
#include <string>

// The geometry a split uses as its knife.
enum class SplitKnifeKind {
  Plane, // a base plane / datum plane (see datumId), offset along its normal
  Face,  // a planar face of the body itself, extended to an unbounded plane
};

// Divides one solid body into all the pieces a plane cuts it into, keeping
// every piece as its own body (the split-part operation commercial CAD
// provides; import feature-gap #1).
// Boolean-Subtract removes material — this keeps both sides. OCC
// BRepAlgoAPI_Splitter + CADShape::SplitSolids.
//
// The target body is referenced by the stable id of the feature that produced
// it (Body::createdBy), a whole-body reference needing no toponaming. The
// knife is either a plane (a base plane or an earlier DatumPlane by id, offset
// along its normal) or one of the body's own planar faces (an ElementRef,
// extended to an unbounded plane).
//
// Every piece is stamped with this feature's id (createdBy = GetId()). A
// later feature that names an element of a piece binds to the piece whose
// map names it (topo::FindOwningBody); one that names only the body (a
// Boolean, a Refine) takes the first piece. Faces are individually named
// per piece ("<id>/bN/...") so each piece stays selectable
// (docs/modeling/README.md#refused-on-the-bodies).
//
// Regeneration fails when the target body is missing, the knife plane does not
// resolve, the face ref no longer resolves or is non-planar, or the cut yields
// fewer than two solids (the plane missed the body).
class SplitFeature : public Feature {
public:
  SplitFeature(const std::string& name, uint64_t bodyId);

  [[nodiscard]] std::string TypeName() const override { return "Split"; }

  std::unique_ptr<Feature> Clone() const override {
    return std::make_unique<SplitFeature>(*this);
  }

  void CopyDerivedState(const Feature& executed) override {
    RestoreExecuted<SplitFeature>(executed);
  }

  bool Execute(RegenContext& ctx) override;
  // A mesh body is refused by name: the splitter needs faces to cut.
  [[nodiscard]] std::string WhyRefusedOn(const std::vector<Body>& input,
                                         const Document& doc) const override;
  uint64_t MaterialSource() const override { return bodyId; }

  void VisitFeatureRefs(const RefVisitor& visit) const override {
    visit(bodyId);
    visit(datumId); // Plane knife
    VisitRefs(face, visit);
  }

  [[nodiscard]] std::string WhyIncomplete() const override {
    if (bodyId == 0)
      return "pick the body to split";
    if (knife == SplitKnifeKind::Face && face.name.empty())
      return "pick the flat face to cut along";
    return "";
  }

  void VisitExprs(const ExprVisitor& visit) override {
    visit({offset, ExprQuantity::Length, "offset"});
  }

  uint64_t bodyId = 0; // producing-feature id of the body to split

  SplitKnifeKind knife = SplitKnifeKind::Plane;

  // Plane knife: 0 = one of the three base planes (basePlane), else an earlier
  // DatumPlane by feature id; `offset` shifts the plane signed along its
  // normal (so a base plane can cut a body that does not sit at the origin).
  uint64_t datumId = 0;
  PlaneType basePlane = PlaneType::XY;
  ExprValue offset{0.0};

  // Face knife: a planar face of the target body, extended to an unbounded
  // plane. ref.featureId must be bodyId.
  ElementRef face;
};

// The offset that lands the knife on the body's midpoint along the plane's
// normal — the only offset that is guaranteed to cut a body the plane's
// direction crosses at all.
//
// This exists because "offset" is measured FROM THE CHOSEN PLANE, so a value
// derived for one plane is meaningless for the next: 1.0 above XY is
// mid-body, and 1.0 above a datum that already sits on the body's top face is
// a knife in mid-air. Both the tool's initial default and its re-derivation
// on a plane change go through here.
double CenteredSplitOffset(const glm::dvec3& planeOrigin,
                           const glm::dvec3& planeNormal,
                           const glm::dvec3& bmin, const glm::dvec3& bmax);
