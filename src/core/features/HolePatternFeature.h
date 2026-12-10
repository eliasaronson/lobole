// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/ExprValue.h"
#include "core/Feature.h"

#include <glm/glm.hpp>

#include <cstdint>
#include <string>
#include <vector>

// One hole of a pattern: its stable id (the sketch entity it was read from,
// or its index in `points_mm`), where it is in the joint frame and where in
// the part.
struct PatternHole {
  uint32_t id = 0;
  glm::dvec2 uv{0.0};       // in the joint frame, mm
  glm::dvec3 position{0.0}; // in the part, mm
};

// A joint's hole layout (docs/modeling/holes-and-threads.md#hole-patterns):
// reference geometry, like a Frame -- it cuts nothing. It stands on an
// ANCHOR, a flat face (`face`) or a Frame, DatumPlane or DatumAxis
// (`frameId`), moved on it by `origin_mm` and turned by `rotation_deg`; that
// is its JOINT FRAME, whose Z points out of this part toward the part it
// joins. A face anchor's frame is the one a joint mate's connector stands on
// (datumframe::JointFaceFrame), so drilling the pattern's own holes through
// the face does not move it. The layout is a sketch on the anchor (its
// points and the centres of its circles and arcs, as a Hole reads them) or
// `points_mm` in the joint frame. A Hole with `pattern` drills each of its
// holes along the joint frame's -Z.
class HolePatternFeature : public Feature {
public:
  explicit HolePatternFeature(const std::string& name);

  std::string TypeName() const override { return "HolePattern"; }

  std::unique_ptr<Feature> Clone() const override {
    return std::make_unique<HolePatternFeature>(*this);
  }

  void CopyDerivedState(const Feature& executed) override {
    RestoreExecuted<HolePatternFeature>(executed);
  }

  bool Execute(RegenContext& ctx) override;

  // State computed in Execute and read afterwards (a Hole on it, the
  // overlays, get_state): run on a baked open too.
  [[nodiscard]] bool IsDatum() const override { return true; }

  void VisitFeatureRefs(const RefVisitor& visit) const override {
    visit(face.featureId); // the body the anchor face is on
    visit(frameId);        // or the Frame it stands on
    visit(sketchId);       // the layout's sketch
  }

  void VisitExprs(const ExprVisitor& visit) override {
    for (int i = 0; i < 2; i++)
      visit(ExprSlot(originExpr[i], origin[i], ExprQuantity::Length,
                     "origin_mm/" + std::to_string(i)));
    visit({rotationDeg, ExprQuantity::Angle, "rotation_deg"});
    for (size_t p = 0; p < points.size(); p++)
      for (int i = 0; i < 2; i++)
        visit(ExprSlot(pointExprs[p][i], points[p][i], ExprQuantity::Length,
                       "points_mm/" + std::to_string(p) + "/" +
                           std::to_string(i)));
  }

  [[nodiscard]] std::string WhyIncomplete() const override;

  // The anchor: one of the two.
  ElementRef face;
  uint64_t frameId = 0;
  // Where on the anchor, in the anchor's frame, and turned about its Z.
  double origin[2] = {0.0, 0.0};
  Vec2Exprs originExpr;
  ExprValue rotationDeg{0.0};
  // The layout: one of the two. `pointExprs` is as long as `points`.
  uint64_t sketchId = 0;
  std::vector<glm::dvec2> points;
  std::vector<Vec2Exprs> pointExprs;
  // The fastener the joint is for ("M5"), or empty (dowels: each Hole
  // states its diameter).
  std::string thread;

  // Valid after Execute. The joint frame in the part (columns X, Y, Z,
  // origin), the anchor's own frame before origin_mm and rotation_deg, and
  // the holes in id order of the layout.
  [[nodiscard]] const glm::dmat4& JointFrame() const { return m_joint; }
  [[nodiscard]] const glm::dmat4& AnchorFrame() const { return m_anchor; }
  [[nodiscard]] const std::vector<PatternHole>& Holes() const {
    return m_holes;
  }
  // The way a Hole on the pattern drills: into this part, -Z.
  [[nodiscard]] glm::dvec3 DrillAxis() const { return -glm::dvec3(m_joint[2]); }

private:
  glm::dmat4 m_joint{1.0};
  glm::dmat4 m_anchor{1.0};
  std::vector<PatternHole> m_holes;
};
