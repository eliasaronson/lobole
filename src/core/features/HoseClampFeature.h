// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/Feature.h"

#include <string>

// A DIN 3017-1 worm-drive hose clamp, built from its table row and the
// diameter it is closed on (docs/parts/README.md#hose-clamps). The whole of
// a generated part document, placed as an occurrence, so the BOM counts it
// as bought.
//
// SIMPLIFIED like a retaining ring: the band, b1 wide and s1 thick (the
// standard's upper thickness), its inside ON the diameter it clamps, and
// the housing as an envelope b2 wide and h1 high over the band's inside --
// the two housing dimensions the standard bounds -- and b2 long round the
// band, a length the standard does not give: a bridge hollow along the band,
// its walls the band's thickness, so it weighs about what the stamped
// housing does. No worm screw or slots.
//
// Axis +Z, the band centred on z = 0; the housing on +X.
class HoseClampFeature : public Feature {
public:
  HoseClampFeature(const std::string& name, std::string size, double clampDMm);

  std::string TypeName() const override { return "HoseClamp"; }

  std::unique_ptr<Feature> Clone() const override {
    return std::make_unique<HoseClampFeature>(*this);
  }

  void CopyDerivedState(const Feature& executed) override {
    RestoreExecuted<HoseClampFeature>(executed);
  }

  // Steel unless told otherwise (W1; W2 to W5 are stainless).
  bool StampsOwnMaterial() const override { return true; }

  bool Execute(RegenContext& ctx) override;

  void VisitFeatureRefs(const RefVisitor&) const override {}

  void VisitExprs(const ExprVisitor& visit) override {
    visit({clampDMm, ExprQuantity::Length, "clamp_d_mm"});
  }

  // "A 20-32x9": the BOM's designation.
  [[nodiscard]] std::string Designation() const { return "A " + size; }

  std::string size;        // "20-32x9"
  ExprValue clampDMm{0.0}; // the diameter it is closed on, within its range

  // The band's inside and outside, named as a ring's are.
  static constexpr const char* kBandInside = "bore";
  static constexpr const char* kBandOutside = "outside";
};

class Document;

// The one HoseClamp feature a generated standard part is made of, or null.
[[nodiscard]] const HoseClampFeature* SoleHoseClampOf(const Document* doc);
