// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/BlendFit.h"
#include "core/ElementMap.h"
#include "core/Feature.h"

#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

enum class EdgeBlendOp { Fillet, Chamfer };

// What stopped a blend at the size asked: a bound that refuses, the edges
// (the builder took them into no contour), the builder reporting failure, a
// fault inside it that was caught, or a result it called done and the
// feature did not keep.
enum class BlendStop {
  None,
  Bound,
  Edges,
  Builder,
  Fault,
  Invalid,
  Gap,
  Volume
};
const char* BlendStopName(BlendStop s); // "bound", "edges", ...; "" for None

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
  ExprValue* FitField(const std::string& param) override {
    return param == "radius" ? &radius : nullptr;
  }
  [[nodiscard]] std::vector<std::string> FitParams() const override {
    return {"radius"};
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

  // What stopped the build at the size asked, by kind, where the last
  // Execute failed (the error is its sentence): what the blend scoreboard
  // counts (docs/modeling/README.md#the-blend-scoreboard). Derived like
  // fitMemo, never serialized.
  BlendStop stoppedBy = BlendStop::None;
};

// A mixed Fillet in two passes
// (docs/modeling/README.md#a-mixed-fillet-is-tried-in-two-passes): where
// one build of convex and concave rounds together is not kept, the convex
// ones are built first and the concave on that result, else the concave
// first. Which order kept is said in the feature's warning, since the corner
// where the two kinds meet is the order's.
enum class PassOrder { ConvexFirst, ConcaveFirst };

// The two orders' passes, each a list of two edge sets (body edge indices):
// [ConvexFirst] = {convex and neither, concave}, [ConcaveFirst] = {concave
// and neither, convex}. A builder's contour (a tangent chain) is one unit,
// convex or concave when every edge of it is. None when the edges are not
// of both kinds, so no retry runs.
std::optional<std::array<std::vector<std::vector<int>>, 2>>
FilletPasses(const Body& body, const std::vector<int>& indices);

// The order logic, apart from the builder: `pass(order, k)` builds pass k
// (0, then 1 on its result) and says whether it built -- pass 1 whether the
// result is kept. `stop` is asked before each pass: a cancelled build, never
// a clock, since the answer is the body.
struct TwoPasses {
  std::optional<PassOrder> kept;
  bool stopped = false; // `stop` said so before an order was kept
  int passes = 0;       // builds run
};
TwoPasses TryTwoPasses(const std::function<bool(PassOrder, int)>& pass,
                       const std::function<bool()>& stop);
