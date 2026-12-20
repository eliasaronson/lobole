// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/ElementMap.h"
#include "core/Feature.h"
#include "core/sketch/SketchProfile.h" // sketch::ThinSide

#include <cstdint>

class SketchFeature;

enum class ExtrudeMode { NewBody, Add, Cut };

// End condition (M3.2/M3.3): Blind sweeps `distance` from the sketch plane;
// Symmetric centers `distance` on it; TwoSided sweeps `distance` forward and
// `distance2` backward; UpToFace sweeps to a referenced planar face
// (endTarget), following it across upstream edits. ThroughAll (v52, Cut
// only) sweeps past every body's extent, ignoring `distance`; `reversed`
// picks the side like a blind cut. ThroughAllBoth (v302, Cut only) does so
// both ways from the sketch plane. All build ONE prism of the computed total
// length translated back along the normal, so element names are identical to
// a blind extrude's.
enum class ExtrudeEnd {
  Blind,
  Symmetric,
  TwoSided,
  UpToFace,
  ThroughAll,
  ThroughAllBoth
};
// "blind" ... "through_all_both", as the file and the RPC spell them.
const char* ExtrudeEndName(ExtrudeEnd e);

// Extrudes a referenced SketchFeature's closed profile into a solid.
//   NewBody: append the prism as its own body
//   Add:     fuse the prism into an existing body (a boss)
//   Cut:     subtract the prism from existing bodies (a pocket/hole)
// References its sketch by stable id, so it survives feature reordering and
// undo. Regeneration fails (stopping the history there) if the sketch is
// missing or its profile is not a closed loop.
class ExtrudeFeature : public Feature {
public:
  ExtrudeFeature(const std::string& name, uint64_t sketchId, double distance,
                 ExtrudeMode mode, bool reversed = false);

  std::string TypeName() const override { return "Extrude"; }

  std::unique_ptr<Feature> Clone() const override {
    return std::make_unique<ExtrudeFeature>(*this);
  }
  void DetachDerivedShapes() override { DetachShape(m_tool); }

  void CopyDerivedState(const Feature& executed) override {
    RestoreExecuted<ExtrudeFeature>(executed);
  }

  bool Execute(RegenContext& ctx) override;
  void VisitFeatureRefs(const RefVisitor& visit) const override {
    visit(sketchId);
    VisitRefs(endTarget, visit); // "up to face"
    for (const uint64_t id : cutBodies)
      visit(id); // a cut's bodies
  }

  const CADShape* ToolShape() const override {
    return (mode == ExtrudeMode::Cut || mode == ExtrudeMode::Add) &&
                   m_tool.IsValid()
               ? &m_tool
               : nullptr;
  }
  const ElementMap* ToolMap() const override { return &m_toolMap; }
  bool ToolAdds() const override { return mode == ExtrudeMode::Add; }

  void VisitExprs(const ExprVisitor& visit) override {
    visit({distance, ExprQuantity::Length, "distance"});
    visit({distance2, ExprQuantity::Length, "distance2"});
    visit({thinThickness, ExprQuantity::Length, "thin/thickness"});
    visit({twistDeg, ExprQuantity::Angle, "twist_deg"});
    visit({taperDeg, ExprQuantity::Angle, "taper_deg"});
  }
  ExprValue* FitField(const std::string& param) override {
    return param == "taper_deg" ? &taperDeg : nullptr;
  }
  [[nodiscard]] std::vector<std::string> FitParams() const override {
    return {"taper_deg"};
  }

  // A twist is a Blind or Symmetric solid extrude's: the other end modes
  // and a thin wall are refused here, naming what is accepted, so the tool
  // window cannot accept one and the RPC cannot add one; Execute fails the
  // same way for a file that carries one.
  [[nodiscard]] std::string WhyIncomplete() const override;

  uint64_t sketchId = 0;
  ExprValue distance{1.0};
  // Optional expression driving `distance` (empty = plain literal),
  // evaluated against the document's parameters on every regeneration.
  // The backward side of a TwoSided extrude (with its expression twin).
  ExprValue distance2{1.0};
  ExtrudeEnd endMode = ExtrudeEnd::Blind;
  // UpToFace target: a planar face by stable element name (toponaming).
  // Planar only in v1 — a curved target needs a trimmed boolean, not a
  // distance.
  ElementRef endTarget;
  // Thin/wall extrude (M3.4): every loop becomes a hollow wall instead of a
  // filled profile. Composes with any end condition.
  bool thin = false;
  ExprValue thinThickness{1.0};
  sketch::ThinSide thinSide = sketch::ThinSide::Out;
  bool reversed = false;
  // Twisted extrude (v168, docs/modeling/README.md#twisted-extrudes): the
  // profile turns `twistDeg` about the sketch normal through the sketch
  // origin over the length, right-handed about the direction of travel when
  // positive. 0 = a plain prism. `herringbone` climbs the first half at that
  // rate and comes back over the second (a V; ignored at zero twist).
  ExprValue twistDeg{0.0};
  bool herringbone = false;
  // Tapered extrude (docs/modeling/README.md#tapered-extrudes): every wall
  // leans IN by `taperDeg` from the extrude direction over the length
  // (negative leans out), about the sketch plane, so the profile is the
  // section there. 0 = a straight prism. Blind only, not thin, not twisted;
  // refused past the angle at which the profile closes up.
  ExprValue taperDeg{0.0};
  ExtrudeMode mode = ExtrudeMode::NewBody;
  // Region selection (U2): each entry is one selected region — the sorted
  // entity ids of its outer loop (sketch::LoopEntityIds). Empty = the whole
  // sketch (every region), the pre-v34 behavior. A region that no longer
  // matches a loop fails regeneration with a reattach-style error.
  std::vector<std::vector<uint32_t>> regions;
  // A cut's scope (v304, docs/modeling/README.md#a-cut-limited-to-bodies):
  // the bodies it cuts, by the ids of the features that created them; every
  // other body it passes through is left whole. Empty = every body. Only a
  // cut has one, and every id must name a body before it.
  std::vector<uint64_t> cutBodies;

  // How far the walls can move in (out, for a negative taper: its holes')
  // before the profile closes up, mm; very large when nothing closes.
  [[nodiscard]] double
  TaperCloseDistance(const std::vector<sketch::Loop>& loops) const;
  // Leans `prism`'s walls by `deg` about the sketch plane, carrying
  // their names in `map`. False (`why` set) when the kernel cannot, or when
  // the leaned prism is not a valid solid.
  bool TaperPrism(const SketchFeature& sketch, bool reversed, double deg,
                  CADShape& prism, ElementMap& map, std::string* why) const;

  // The cut applied to `cutBodies` alone (their scope); false with the error
  // set when one names no body before it.
  bool CutScoped(RegenContext& ctx, CADShape prism, ElementMap map);

  // The last-swept cut or add prism and its face/edge names
  // (Feature::ToolShape).
  CADShape m_tool;
  ElementMap m_toolMap;
};
