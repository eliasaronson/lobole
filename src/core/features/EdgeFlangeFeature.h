// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/Feature.h"
#include "core/SheetMetal.h"

#include <cstdint>
#include <string>
#include <vector>

// Where the flange's wall sits relative to the edge that was picked
// (docs/sheetmetal/README.md#features). All three are the same construction
// with a different SETBACK from the picked edge to the bend's tangent line, so
// the choice is about which mold line the original edge marks:
//   MaterialInside  - the OUTSIDE mold line lands on the picked edge, so the
//                     part does not grow past the profile that was drawn.
//   MaterialOutside - the INSIDE mold line lands on it; the wall hangs out
//                     past the original edge by a thickness.
//   BendOutside     - the bend STARTS at the edge, so the whole bend and
//                     wall are added outside and the panel keeps its size.
enum class FlangePosition { MaterialInside, MaterialOutside, BendOutside };

// Which dimension `length` states. A drawing almost never dimensions the flat
// wall — it dimensions to a mold line — so getting this wrong is a flange
// that is right by construction and wrong by a bend radius plus a thickness.
enum class FlangeLengthMode { Flat, Outside, Inside };

[[nodiscard]] std::string FlangePositionName(FlangePosition p);
[[nodiscard]] bool FlangePositionFromString(const std::string& name,
                                            FlangePosition& out);
[[nodiscard]] const std::string& FlangePositionList();

[[nodiscard]] std::string FlangeLengthModeName(FlangeLengthMode m);
[[nodiscard]] bool FlangeLengthModeFromString(const std::string& name,
                                              FlangeLengthMode& out);
[[nodiscard]] const std::string& FlangeLengthModeList();

// A wall bent up from an edge of an existing sheet panel: the feature that
// makes a flat blank into a part.
//
// One bend per picked edge, each recorded on the body as a BendRegion —
// axis, radius, angle, K and where that K came from — because the flat
// pattern is computed from what the features DID, not measured back off the
// cylindrical faces afterwards.
class EdgeFlangeFeature : public Feature {
public:
  EdgeFlangeFeature(const std::string& name, std::vector<ElementRef> edges,
                    double length, double angleDeg = 90.0);

  std::string TypeName() const override { return "EdgeFlange"; }

  std::unique_ptr<Feature> Clone() const override {
    return std::make_unique<EdgeFlangeFeature>(*this);
  }

  void CopyDerivedState(const Feature& executed) override {
    RestoreExecuted<EdgeFlangeFeature>(executed);
  }
  // The first regeneration records the count of what was picked
  // (topo::PickCountChanged), which is part of what it is keyed on.
  bool RecordsWhatItIsKeyedOn() const override { return true; }

  bool Execute(RegenContext& ctx) override;
  // The hint for a field under the rules' least (`param` "radius" or
  // "length"): `least` raised by `over` (a fraction, for an exclusive
  // least) and rounded up, confirmed by one build of a clone at it.
  [[nodiscard]] FitHint LeastHint(const RegenContext& ctx, const char* param,
                                  double asked, double least,
                                  double over) const;

  void VisitFeatureRefs(const RefVisitor& visit) const override {
    for (const ElementRef& e : edges)
      visit(e.featureId);
  }

  void VisitExprs(const ExprVisitor& visit) override {
    visit({length, ExprQuantity::Length, "length"});
    visit({angleDeg, ExprQuantity::Angle, "angle_deg"});
    visit({radius, ExprQuantity::Length, "radius"});
    visit({offsetStart, ExprQuantity::Length, "offset_start"});
    visit({offsetEnd, ExprQuantity::Length, "offset_end"});
  }
  ExprValue* FitField(const std::string& param) override {
    return param == "radius" ? &radius : param == "length" ? &length : nullptr;
  }
  [[nodiscard]] std::vector<std::string> FitParams() const override {
    return {"radius", "length"};
  }

  [[nodiscard]] std::string WhyIncomplete() const override {
    if (edges.empty())
      return "pick one or more straight edges of a sheet panel to flange";
    return {};
  }

  // The edges to bend up, each a straight edge of a flat panel of the same
  // sheet body.
  std::vector<ElementRef> edges;

  ExprValue length{10.0};   // mm, read as `lengthMode` says
  ExprValue angleDeg{90.0}; // the bend's included sweep, not the wall's pitch
  // 0 = the document's bend radius (itself the material's minimum unless the
  // rules pin it). Never a literal default: the tightest radius a sheet takes
  // is a property of the sheet.
  ExprValue radius{0.0};

  FlangePosition position = FlangePosition::MaterialInside;
  FlangeLengthMode lengthMode = FlangeLengthMode::Flat;

  // Inset of each end of the flange from the ends of the picked edge, mm.
  // Non-zero is what makes a bend line STOP inside a panel — and so what
  // makes relief necessary, since the metal either gets a cut to move into or
  // tears the panel beside it.
  ExprValue offsetStart{0.0};
  ExprValue offsetEnd{0.0};

  // Unset (nullopt) inherits the document's relief style, the Appearance
  // pattern. `Tear` and `None` both cut nothing; they differ in what the
  // DFM check is later entitled to say about it — Tear is a decision, None
  // is the claim that there is nothing to relieve.
  std::optional<sheet::ReliefStyle> reliefStyle;

  // Where two picked edges meet at a corner and their flanges only touch
  // there, carry both past the corner and mitre them into a closed corner.
  // Open (false) leaves the square notch a brake would leave.
  bool closedCorners = false;
};
