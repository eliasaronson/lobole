// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "cad/SketchPlane.h" // PlaneType
#include "core/ElementMap.h"
#include "core/Feature.h"
#include "core/SizeFit.h"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

// Tapers faces of one body by a draft angle (modeling M8): each face named by
// a stable ElementRef is tilted about its intersection line with a neutral
// plane, so a mould/casting can be pulled out (positive angle widens toward
// the neutral plane). BRepOffsetAPI_DraftAngle. All refs must address the
// same body (ref.featureId). The neutral plane is a base plane (XY/XZ/YZ) at
// the body's location — v1 keeps it simple; a datum-plane neutral is later.
// The body is modified in place; the drafted result gets fresh primitive-
// style names (draft reshapes faces). Fails per-feature when a ref no longer
// resolves or OCC rejects the taper (angle too large / self-intersecting).
class DraftFeature : public Feature {
public:
  DraftFeature(const std::string& name, uint64_t bodyId,
               std::vector<ElementRef> faces, double angleDeg,
               PlaneType neutralPlane = PlaneType::XY);

  std::string TypeName() const override { return "Draft"; }

  std::unique_ptr<Feature> Clone() const override {
    return std::make_unique<DraftFeature>(*this);
  }

  void CopyDerivedState(const Feature& executed) override {
    RestoreExecuted<DraftFeature>(executed);
  }
  // The first regeneration records the count of what was picked
  // (topo::PickCountChanged), which is part of what it is keyed on.
  bool RecordsWhatItIsKeyedOn() const override { return true; }

  bool Execute(RegenContext& ctx) override;
  [[nodiscard]] std::string WhyRefusedOn(const std::vector<Body>& input,
                                         const Document& doc) const override;

  void VisitFeatureRefs(const RefVisitor& visit) const override {
    visit(bodyId);
    VisitRefs(faces, visit);
  }

  [[nodiscard]] std::string WhyIncomplete() const override {
    return faces.empty() ? "pick at least one face to taper" : "";
  }

  void VisitExprs(const ExprVisitor& visit) override {
    visit({angleDeg, ExprQuantity::Angle, "angle_deg"});
  }
  ExprValue* FitField(const std::string& param) override {
    return param == "angle_deg" ? &angleDeg : nullptr;
  }
  [[nodiscard]] std::vector<std::string> FitParams() const override {
    return {"angle_deg"};
  }

  uint64_t bodyId = 0;
  std::vector<ElementRef> faces;
  ExprValue angleDeg{5.0};
  PlaneType neutralPlane =
      PlaneType::XY; // pull direction = this plane's normal

  // The last size search (core/SizeFit.h), kept with the executed state so
  // a feature that stays broken does not search again. Derived, never
  // serialized; restored by CopyDerivedState with the rest of the object.
  fit::Memo fitMemo;
};

// The largest angle the Draft tool opens with: a draft a mould or a casting
// takes, where the body leaves room for it.
inline constexpr double kDraftDefaultMaxDeg = 2.0;

// The Draft tool's default angle, in degrees, on `body` about `neutral` (the
// world plane at the body's base, as Execute puts it): the drafted faces tilt
// about it, so the farthest moves by the body's extent along the pull times
// tan(angle). That move is kept to a tenth of the body's thinnest wall
// (`thinnestWall`, ThinnestWall's answer, passed in because it costs a ray
// per face; its least extent where none measures), rounded down to 1, 2
// or 5 x 10^n, and the angle to kDraftDefaultMaxDeg. A literal 5 deg moved a
// 100 mm bar's far end 8.7 mm. nullopt when the body has no extent.
// ui::CreateDraft and list_elements {walls: true}'s `draft_angle_deg` (the
// action matrix's) both read it (docs/modeling/README.md#draft-default).
std::optional<double> DefaultDraftAngleDeg(const Body& body, PlaneType neutral,
                                           std::optional<double> thinnestWall);
