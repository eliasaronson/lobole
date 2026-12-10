// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/AxisRef.h"
#include "core/Feature.h"
#include "core/MeshFit.h"

#include <glm/glm.hpp>
#include <string>

enum class DatumAxisKind {
  TwoPoints,
  SketchLine,
  GlobalX,
  GlobalY,
  GlobalZ,
  FromFit
};

// A named model-space axis as its own history feature (modeling M2). Produces
// a cached origin + unit direction that features reference through
// AxisRef::Kind::DatumAxis (revolve, angled datum plane, later 3D patterns).
// Toponaming-free: built from world points, a global axis, or a sketch line by
// stable id — never a B-Rep edge — or (FromFit) the axis of a cylinder or
// cone refitted to a body's triangles round a stored point every
// regeneration (docs/modeling/README.md#datums-on-a-scan). Contributes no body;
// a degenerate definition fails Execute, stopping regeneration there
// (datum-plane contract).
class DatumAxisFeature : public Feature {
public:
  DatumAxisFeature(const std::string& name,
                   DatumAxisKind kind = DatumAxisKind::TwoPoints);

  [[nodiscard]] std::string TypeName() const override { return "DatumAxis"; }

  std::unique_ptr<Feature> Clone() const override {
    return std::make_unique<DatumAxisFeature>(*this);
  }

  void CopyDerivedState(const Feature& executed) override {
    RestoreExecuted<DatumAxisFeature>(executed);
  }

  bool Execute(RegenContext& ctx) override;

  void VisitFeatureRefs(const RefVisitor& visit) const override {
    visit(sketchId);          // SketchLine kind; 0 for the base axes
    visit(fit.bodyFeatureId); // FromFit: the body's feature
    if (kind == DatumAxisKind::TwoPoints) { // a point on a Frame
      visit(pFrame[0]);
      visit(pFrame[1]);
    }
  }

  // TwoPoints: a point on a Frame that is not an earlier one of the part,
  // or two points that coincide, is refused naming them.
  [[nodiscard]] std::string WhyRefusedOn(const std::vector<Body>& input,
                                         const Document& doc) const override;

  [[nodiscard]] bool IsDatum() const override { return true; }
  [[nodiscard]] RegenDependency DependencyKind() const override {
    return kind == DatumAxisKind::FromFit ? RegenDependency::FullChain
                                          : RegenDependency::DatumFree;
  }

  void VisitExprs(const ExprVisitor& visit) override {
    if (kind == DatumAxisKind::TwoPoints) {
      if (pFrame[0] == 0)
        VisitVec3Exprs(visit, p0, pExpr[0], ExprQuantity::Length, "points/0");
      if (pFrame[1] == 0)
        VisitVec3Exprs(visit, p1, pExpr[1], ExprQuantity::Length, "points/1");
    }
  }

  [[nodiscard]] const glm::dvec3& Origin() const { return m_origin; }
  [[nodiscard]] const glm::dvec3& Direction() const { return m_dir; } // unit

  DatumAxisKind kind = DatumAxisKind::TwoPoints;
  glm::dvec3 p0{0.0}, p1{1.0, 0.0, 0.0};    // TwoPoints (world space)
  std::array<Vec3Exprs, 2> pExpr;           // their texts
  // TwoPoints: a point that is a Frame's origin (its id; 0 = p0/p1 as
  // typed). Execute writes the Frame's origin into p0/p1
  // (docs/modeling/README.md#datums-on-datums).
  std::array<uint64_t, 2> pFrame{};
  uint64_t sketchId = 0;                    // SketchLine: sketch feature id
  uint32_t entityId = 0;                    // SketchLine: stable entity id
  // FromFit: the body, the seed point and the kind (cylinder or cone).
  meshfit::FitRef fit;
  // What the last Execute fitted ({} when it failed or is not FromFit).
  [[nodiscard]] const nlohmann::json& FitReport() const { return m_fitReport; }

private:
  glm::dvec3 m_origin{0.0};
  glm::dvec3 m_dir{1.0, 0.0, 0.0};
  nlohmann::json m_fitReport;
};
