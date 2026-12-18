// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/BodyMode.h" // ExtrudeMode
#include "core/Feature.h"

#include <cstdint>
#include <string>

// Sweeps a circular, optionally hollow, profile along a path — the common
// "pipe / tube" convenience over Sweep (curves-3d Phase 2). The path
// (`pathId`) is a sketch OR a Curve3D (fit-spline / helix / control-poly), via
// the same ResolveSweepPathWire as Sweep. A circle of `outerDiameter` is built
// normal to the path at its start and skinned down the spine; when
// `wallThickness` > 0 the bore is swept too and the tube made of both
// sweeps' faces, as the boolean cutting one from the other would have made
// it, face for face. Reuses
// SweepProfileAlongSpine — no duplicate sweep code. Modes reuse ApplyBodyMode.
// Regeneration fails per-feature when the path is missing/unusable, the wall is
// thicker than the radius, or OCC rejects the sweep.
// The OUTER solid a tube occupies: `pathId` swept by a circle of
// `outerDiameter` grown by `extra` on the radius, ignoring any wall. What a
// COPE cuts with — the outside of the neighbour is what a member has to
// clear, whether or not the neighbour is hollow, and subtracting a hollow
// tube would leave the member filling its bore. Returns an invalid CADShape
// with `error` (may be null) set when the path or the sweep will not build.
[[nodiscard]] CADShape PipeOuterSolid(const RegenContext& ctx, uint64_t pathId,
                                      double outerDiameter, double extra,
                                      std::string* error);

// How many hollow pipes this process cut their bore from the outer sweep by a
// boolean: only one whose two sweeps do not have the shape of a tube
// (PipeFeature::Execute builds every other one from the sweeps' faces).
[[nodiscard]] uint64_t PipeBoreBooleans();

class PipeFeature : public Feature {
public:
  PipeFeature(const std::string& name, uint64_t pathId, double outerDiameter,
              double wallThickness = 0.0,
              ExtrudeMode mode = ExtrudeMode::NewBody);

  std::string TypeName() const override { return "Pipe"; }

  std::unique_ptr<Feature> Clone() const override {
    return std::make_unique<PipeFeature>(*this);
  }

  void CopyDerivedState(const Feature& executed) override {
    RestoreExecuted<PipeFeature>(executed);
  }

  bool Execute(RegenContext& ctx) override;
  void VisitFeatureRefs(const RefVisitor& visit) const override {
    visit(pathId); // a sketch or a Curve3D
  }

  [[nodiscard]] RegenDependency DependencyKind() const override {
    return mode == ExtrudeMode::NewBody ? RegenDependency::PipeNewBody
                                        : RegenDependency::FullChain;
  }

  void VisitExprs(const ExprVisitor& visit) override;

  uint64_t pathId = 0; // a sketch OR a Curve3D
  ExprValue outerDiameter{2.0};
  ExprValue wallThickness{0.0}; // 0 = solid rod
  ExtrudeMode mode = ExtrudeMode::NewBody;
};
