// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/BlendFit.h"
#include "core/ElementMap.h"
#include "core/Feature.h"

#include <cstdint>
#include <vector>

enum class EdgeBlendOp { Fillet, Chamfer };

// Rounds (fillet) or bevels (chamfer) edges of one body, referenced by stable
// ElementRefs (modeling M7 / toponaming T5): each ref names an edge in the
// element map of the body produced by ref.featureId, so the blend follows
// upstream edits that renumber edges. All refs must address the same body.
// The body is modified in place (its createdBy stays the producer's id, like
// extrude Add/Cut) and its element map is re-propagated through the blend:
// each blend face is named "<spineEdgeName>;G<id>". Regeneration fails with a
// per-feature error when a ref no longer resolves (its generating entity was
// deleted or a boolean consumed the edge) or OCC rejects the blend, which
// then says the largest size that builds (core/BlendFit.h, a FitHint beside
// the error); the UI offers re-picking the edges. An
// edge-less blend is a no-op success so a just-created feature can preview
// while the user picks edges.
class FilletFeature : public Feature {
public:
  FilletFeature(const std::string& name, std::vector<ElementRef> edges,
                double radius, EdgeBlendOp op = EdgeBlendOp::Fillet);

  std::string TypeName() const override {
    return op == EdgeBlendOp::Chamfer ? "Chamfer" : "Fillet";
  }

  std::unique_ptr<Feature> Clone() const override {
    return std::make_unique<FilletFeature>(*this);
  }

  void CopyDerivedState(const Feature& executed) override {
    RestoreExecuted<FilletFeature>(executed);
  }
  // The first regeneration records the count of what was picked
  // (topo::PickCountChanged), which is part of what it is keyed on.
  bool RecordsWhatItIsKeyedOn() const override { return true; }

  bool Execute(RegenContext& ctx) override;

  // Heavy where the edges meet free-form faces: the builder intersects the
  // blend with them at every corner, a fraction of a second each, and a size
  // that does not fit is searched with several builds
  // (docs/ui/long-operations.md#heavy-features).
  [[nodiscard]] bool MayBuildOffFrame() const override { return true; }
  [[nodiscard]] double
  BuildCostS(const std::vector<Body>& input,
             const printfit::Process* print) const override;
  [[nodiscard]] std::string WhyRefusedOn(const std::vector<Body>& input,
                                         const Document& doc) const override;

  void VisitFeatureRefs(const RefVisitor& visit) const override {
    VisitRefs(edges, visit);
  }

  [[nodiscard]] std::string WhyIncomplete() const override {
    return edges.empty()
               ? std::string("pick at least one edge to ") +
                     (op == EdgeBlendOp::Chamfer ? "chamfer" : "fillet")
               : std::string();
  }

  void VisitExprs(const ExprVisitor& visit) override {
    visit({radius, ExprQuantity::Length, "radius"});
  }

  std::vector<ElementRef> edges; // all share featureId (one body per feature)
  EdgeBlendOp op = EdgeBlendOp::Fillet;
  ExprValue radius{0.5}; // fillet radius / chamfer distance
  // Optional expression driving `radius` (empty = plain literal), evaluated
  // against the document's parameters on every regeneration.

  // The last size search (core/BlendFit.h), kept with the executed state so
  // a feature that stays broken does not search again. Derived, never
  // serialized; restored by CopyDerivedState with the rest of the object.
  fit::Memo fitMemo;
};
