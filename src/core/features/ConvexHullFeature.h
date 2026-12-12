// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/Feature.h"

#include <nlohmann/json.hpp>

#include <cstdint>
#include <string>
#include <vector>

// Builds the 3D convex hull solid (or reference envelope) over `sources`:
// bodies of the part (including Derived copies and reference bodies), sketch
// points, and Frame origins. Planar-faced bodies contribute their exact B-Rep
// vertices; curved faces/edges are tessellated at `deflection_mm` (defaulting
// from the sources' bounding box) so the resulting hull lies inside the true
// hull by at most that deflection.
//
// Faces are named `<id>/h<k>` in deterministic normal order. Fewer than 4
// non-coplanar points is refused, naming what each source gave.
class ConvexHullFeature : public Feature {
public:
  ConvexHullFeature(const std::string& name,
                    std::vector<uint64_t> sources = {});

  [[nodiscard]] std::string TypeName() const override { return "ConvexHull"; }

  std::unique_ptr<Feature> Clone() const override {
    return std::make_unique<ConvexHullFeature>(*this);
  }

  void CopyDerivedState(const Feature& executed) override {
    RestoreExecuted<ConvexHullFeature>(executed);
  }

  bool Execute(RegenContext& ctx) override;

  void VisitFeatureRefs(const RefVisitor& visit) const override {
    for (uint64_t id : sources)
      visit(id);
  }

  void VisitExprs(const ExprVisitor& visit) override {
    if (hasDeflection)
      visit({deflectionMm, ExprQuantity::Length, "deflection_mm"});
  }

  [[nodiscard]] std::string WhyIncomplete() const override {
    if (sources.empty())
      return "pick at least one body, sketch or frame";
    return "";
  }

  [[nodiscard]] nlohmann::json ReportJson() const;
  // Session-only, rebuilt by Execute: what it built (ReportJson's).
  struct Report {
    bool built = false;
    double deflectionMm = 0.0;
    size_t points = 0;
    size_t faces = 0;
    std::string summary;
  };
  Report report;

  // Feature ids of sources (bodies by producing feature id, SketchFeature ids,
  // FrameFeature ids).
  std::vector<uint64_t> sources;
  bool reference = false;
  bool hasDeflection = false;
  ExprValue deflectionMm{0.0};
};
