// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/Feature.h"

#include <nlohmann/json.hpp>

#include <optional>
#include <string>
#include <vector>

// The arithmetic of a cantilever snap hook (docs/modeling/README.md#snap-hook),
// apart from the feature so a test reads it without a document.
namespace snaphook {

// The strain concentration of a root fillet of radius r on a beam t thick,
// over the bending strain where the fillet meets the beam: 1 + 0.13
// (t / r)^0.9. Fitted to static studies of filleted cantilevers on this
// solver at r/t from 1/8 to 2 and two beam lengths, which it follows within
// 4 %.
double Concentration(double thicknessMm, double radiusMm);

// How much further a tapered beam's tip moves than a straight one's under
// the same load: 3 * integral of (1 - s)^2 / (1 - a s)^3 over 0..1, a = 1 -
// tip / root. 1 for a straight beam, in closed form for any other.
double TaperFactor(double rootThicknessMm, double tipThicknessMm);

// The largest tensile strain at the root, percent, of a beam bent
// `deflectionMm` at `lengthMm` from its root: the bending strain where the
// fillet meets the beam, on a beam a half radius shorter than drawn (the
// fillet stiffens that much of it), times Concentration. `nominal` is the
// plain 1.5 t y / L^2 without any of that.
//
// It leaves out what the root and shear give, so it is an upper bound: a
// study of the same hook reads up to a quarter less on a short beam.
struct Strain {
  double nominalPct = 0.0;
  double concentration = 1.0;
  double rootPct = 0.0;
};
Strain RootStrain(double lengthMm, double thicknessMm, double tipThicknessMm,
                  double radiusMm, double deflectionMm);

// What a load that linear theory says bends the tip `deflectionMm` really
// does to it: the elastica of the same (tapered) beam under that load, by
// shooting on the tip's slope. `slopeDeg` is the tip's slope on the
// elastica.
struct Elastica {
  double deflectionMm = 0.0;
  double slopeDeg = 0.0;
};
Elastica LargeDeflection(double lengthMm, double rootThicknessMm,
                         double tipThicknessMm, double deflectionMm);

// The push along the beam that carries a nose face at `faceDeg` from the
// beam's axis over a catch against `forceN` across it, with friction: W = P
// (mu + tan a) / (1 - mu tan a). nullopt when the face locks.
std::optional<double> AlongForce(double forceN, double faceDeg, double mu);

// The friction a hook's forces assume when none is given: nobody measured
// it, and the report says so.
inline constexpr double kAssumedFriction = 0.3;
// What the permissible strain is divided by when none is given: a strain
// the profile measured on this printer is taken as it is; a data sheet's
// yield strain, which no print confirmed, at half.
inline constexpr double kMeasuredFactor = 1.0;
inline constexpr double kUnmeasuredFactor = 2.0;

} // namespace snaphook

// A cantilever snap hook grown out of a planar face of a body
// (docs/modeling/README.md#snap-hook): a beam standing on the face at `at`,
// its nose pointing `toward`, which is the way it does NOT bend; it bends
// away from it by the undercut as the nose rides over a catch.
//
// Every size is a value, or 0 for "derive it": the length from the catch it
// passes through, the thickness from the undercut (or the undercut from the
// thickness) so the root sits at the permissible strain, the rest as ratios
// of those. What cannot be derived is refused, naming what to give.
class SnapHookFeature : public Feature {
public:
  SnapHookFeature(const std::string& name, ElementRef face);

  std::string TypeName() const override { return "SnapHook"; }

  std::unique_ptr<Feature> Clone() const override {
    return std::make_unique<SnapHookFeature>(*this);
  }

  void CopyDerivedState(const Feature& executed) override {
    RestoreExecuted<SnapHookFeature>(executed);
  }

  bool Execute(RegenContext& ctx) override;
  void VisitFeatureRefs(const RefVisitor& visit) const override {
    VisitRefs(face, visit);
  }
  void VisitExprs(const ExprVisitor& visit) override {
    visit({length, ExprQuantity::Length, "length_mm"});
    visit({thickness, ExprQuantity::Length, "thickness_mm"});
    visit({tipThickness, ExprQuantity::Length, "tip_thickness_mm"});
    visit({width, ExprQuantity::Length, "width_mm"});
    visit({undercut, ExprQuantity::Length, "undercut_mm"});
    visit({lip, ExprQuantity::Length, "lip_mm"});
    visit({rootRadius, ExprQuantity::Length, "root_radius_mm"});
    visit({catchThickness, ExprQuantity::Length, "catch_thickness_mm"});
    visit({insertionDeg, ExprQuantity::Angle, "insertion_deg"});
    visit({retentionDeg, ExprQuantity::Angle, "retention_deg"});
    visit({designFactor, ExprQuantity::Other, "design_factor"});
    visit({friction, ExprQuantity::Other, "friction"});
  }
  [[nodiscard]] std::string WhyIncomplete() const override;
  [[nodiscard]] std::string WhyRefusedOn(const std::vector<Body>& input,
                                         const Document& doc) const override;

  // The planar face the hook grows from, by stable toponame.
  ElementRef face;
  // Where on it, mm in the part's frame; unset = the face's centroid.
  std::optional<glm::dvec3> at;
  // The way the nose points, in the face's plane. Zero = not given yet.
  glm::dvec3 toward{0.0};

  // mm; 0 = derived.
  ExprValue length{0.0};         // the root to the catch
  ExprValue thickness{0.0};      // at the root
  ExprValue tipThickness{0.0};   // at the catch; derived: the root's
  ExprValue width{0.0};          // derived: half the length
  ExprValue undercut{0.0};       // the nose's depth, which is the deflection
  ExprValue lip{0.0};            // the nose's length past the catch
  ExprValue rootRadius{0.0};     // derived: half the thickness
  ExprValue catchThickness{0.0}; // what it passes through; 0 = none given
  // Degrees from the beam's axis; 0 = derived: a 30 degree ramp, and a
  // catch face square to the beam, which holds for good.
  ExprValue insertionDeg{0.0};
  ExprValue retentionDeg{0.0};
  // 0 = derived (snaphook::kMeasuredFactor / kUnmeasuredFactor, and
  // kAssumedFriction).
  ExprValue designFactor{0.0};
  ExprValue friction{0.0};

  // The hook's faces, as the suffix of the element name ("<id>/catch").
  // Front is the nose's side, the one the bend stretches.
  static constexpr const char* kRootFilletFront = "root_fillet_front";
  static constexpr const char* kRootFilletBack = "root_fillet_back";
  static constexpr const char* kCatch = "catch";
  static constexpr const char* kLand = "land";
  static constexpr const char* kRamp = "ramp";
  static constexpr const char* kTip = "tip";
  static constexpr const char* kFlankFront = "flank_front";
  static constexpr const char* kFlankBack = "flank_back";
  static constexpr const char* kFlankLeft = "flank_left";
  static constexpr const char* kFlankRight = "flank_right";

  // Session-only, rebuilt by Execute: what it built, with what, and what
  // that does to its root.
  struct Report {
    bool valid = false;
    double length = 0, thickness = 0, tipThickness = 0, width = 0;
    double undercut = 0, lip = 0, rootRadius = 0;
    double insertionDeg = 0, retentionDeg = 0;
    glm::dvec3 at{0.0}, axis{0.0}, toward{0.0};
    std::vector<std::string> derived; // which sizes were not given
    snaphook::Strain strain;
    // "in_layer" | "across_layers" | "upright"; empty with no print process.
    std::string flexPlane;
    // The limit: absent (0) when the part is not printed.
    double limitPct = 0, designFactor = 0, permissiblePct = 0;
    std::string limitFrom, limitSource; // "profile" | "material"
    // The forces: 0 when the print's material has no modulus.
    double deflectionForceN = 0, insertionForceN = 0;
    std::optional<double> removalForceN; // nullopt: the catch locks
    double friction = 0;
    bool frictionGiven = false;
    snaphook::Elastica elastica;
  };
  Report report;
  [[nodiscard]] nlohmann::json ReportJson() const;

private:
  struct Plan;
  Plan MakePlan(const std::vector<Body>& bodies, const printfit::Process* print,
                const glm::dvec3& printUp) const;
};
