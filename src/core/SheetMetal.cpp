// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/SheetMetal.h"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace sheet {
namespace {

// The materials this table carries bend data for. A slug outside it is refused
// rather than bent with a neighbour's numbers: titanium at aluminium's minimum
// radius cracks, and the part looks fine until it is made.
const std::vector<std::string>& SheetMaterials() {
  static const std::vector<std::string> v = {"aluminum_6061_t6",
                                             "aluminum_5052_h32",
                                             "steel",
                                             "stainless_steel",
                                             "brass",
                                             "copper"};
  return v;
}

bool IsAluminium(const std::string& material) {
  return material == "aluminum_6061_t6" || material == "aluminum_5052_h32";
}

// Metric stock. A shop outside the US orders by thickness and the gauge
// column is noise to them. Aluminium adds 3.2 mm (1/8"), between 3 and 4: a
// stock aluminium sheet on both sides of the Atlantic, and the thickness a
// rule asks for (an FS accumulator floor), which the B&S column misses by
// 0.06 mm (8ga is 3.264). Above 5 mm the column is plate, 6 to 12 mm: what a
// laser-cut tab or a bracket is cut from, flat or folded on a heavy brake
// (an FS car's 10 mm accumulator tabs, an 8 mm bracket).
const std::vector<double>& MetricThicknesses(const std::string& material) {
  static const std::vector<double> v = {12.0, 10.0, 8.0, 6.0, 5.0, 4.0, 3.0,
                                        2.5,  2.0,  1.5, 1.2, 1.0, 0.8, 0.5};
  static const std::vector<double> aluminium = {12.0, 10.0, 8.0, 6.0, 5.0,
                                                4.0,  3.2,  3.0, 2.5, 2.0,
                                                1.5,  1.2,  1.0, 0.8, 0.5};
  return IsAluminium(material) ? aluminium : v;
}

// US gauge is three different systems wearing one name, which is exactly the
// trap: 16ga steel is 1.519 mm and 16ga aluminium is 1.291 mm, a 15% error in
// every blank if one table is used for both.
//
// steel: Manufacturers' Standard Gauge for sheet steel.
// stainless_steel: US Standard Gauge for stainless sheet.
// aluminium/brass/copper: Brown & Sharpe (AWG).
struct GaugeRow {
  const char* designation;
  double mm;
};

const std::vector<GaugeRow>& SteelGauges() {
  static const std::vector<GaugeRow> v = {
      {"7ga", 4.554},  {"8ga", 4.176},  {"10ga", 3.416}, {"11ga", 3.038},
      {"12ga", 2.657}, {"14ga", 1.897}, {"16ga", 1.519}, {"18ga", 1.214},
      {"20ga", 0.912}, {"22ga", 0.759}, {"24ga", 0.607}};
  return v;
}

const std::vector<GaugeRow>& StainlessGauges() {
  static const std::vector<GaugeRow> v = {
      {"7ga", 4.763},  {"8ga", 4.365},  {"10ga", 3.571}, {"11ga", 3.175},
      {"12ga", 2.778}, {"14ga", 1.984}, {"16ga", 1.587}, {"18ga", 1.270},
      {"20ga", 0.952}, {"22ga", 0.794}, {"24ga", 0.635}};
  return v;
}

const std::vector<GaugeRow>& BrownSharpeGauges() {
  static const std::vector<GaugeRow> v = {
      {"6ga", 4.115},  {"8ga", 3.264},  {"10ga", 2.588},
      {"12ga", 2.053}, {"14ga", 1.628}, {"16ga", 1.291},
      {"18ga", 1.024}, {"20ga", 0.812}, {"22ga", 0.644}};
  return v;
}

const std::vector<GaugeRow>& GaugesForMaterial(const std::string& material) {
  if (material == "steel")
    return SteelGauges();
  if (material == "stainless_steel")
    return StainlessGauges();
  return BrownSharpeGauges(); // aluminium, brass, copper
}

std::string MetricDesignation(double mm) {
  std::ostringstream s;
  s << mm << "mm";
  return s.str();
}

// The inside radii a 90-degree bend is recommended at, as multiples of the
// thickness: the tightest of the range, and the end of it that needs no
// care.
struct RadiusRange {
  double tightest;
  double recommended;
};

// Aluminium by thickness: FAA Advisory Circular AC 43.13-1B (8 September
// 1998), "Acceptable Methods, Techniques, and Practices - Aircraft Inspection
// and Repair", Table 4-6, "Recommended radii for 90-degree bends in aluminum
// alloys", page 4-14. The columns are inches.
struct RadiusColumn {
  double inches;
  RadiusRange t6061T6;
  RadiusRange t5052H32;
};
constexpr RadiusColumn kAluminiumRadii[] = {
    {0.016, {0.0, 1.0}, {0.0, 0.0}}, {0.032, {0.5, 1.5}, {0.0, 0.0}},
    {0.064, {1.0, 2.0}, {0.5, 1.0}}, {0.128, {1.5, 3.0}, {0.5, 1.5}},
    {0.182, {2.0, 4.0}, {0.5, 1.5}}, {0.258, {3.0, 4.0}, {0.5, 1.5}},
};

// How tight this material bends, as a multiple of thickness. Between two of
// the aluminium table's columns the multiple is taken in proportion; past
// its last (6.55 mm) that column's holds, for want of a thicker one.
RadiusRange RadiusMultiples(const std::string& material, double t) {
  if (!IsAluminium(material)) {
    const double m = material == "stainless_steel" ? 1.5 : 1.0;
    return {m, m};
  }
  const auto at = [&](const RadiusColumn& c) {
    return material == "aluminum_6061_t6" ? c.t6061T6 : c.t5052H32;
  };
  const double inches = t / 25.4;
  const RadiusColumn* below = &kAluminiumRadii[0];
  if (inches <= below->inches)
    return at(*below);
  for (const RadiusColumn& c : kAluminiumRadii) {
    if (inches <= c.inches) {
      const double f = (inches - below->inches) / (c.inches - below->inches);
      const RadiusRange a = at(*below), b = at(c);
      return {std::lerp(a.tightest, b.tightest, f),
              std::lerp(a.recommended, b.recommended, f)};
    }
    below = &c;
  }
  return at(*below);
}

// The three-band K chart, by material hardness class.
struct KBands {
  double tight;  // R < 2t
  double medium; // 2t <= R < 4t
  double loose;  // R >= 4t
};

KBands BandsFor(const std::string& material) {
  if (material == "brass" || material == "copper")
    return {0.35, 0.41, 0.45}; // soft
  if (material == "stainless_steel")
    return {0.45, 0.50, 0.50}; // hard
  return {0.41, 0.46, 0.50};   // aluminium, steel
}

const char* BandName(double radius, double t) {
  if (t <= 0.0)
    return " R/t<2";
  const double ratio = radius / t;
  if (ratio < 2.0)
    return " R/t<2";
  if (ratio < 4.0)
    return " 2<=R/t<4";
  return " R/t>=4";
}

} // namespace

std::string ReliefStyleName(ReliefStyle style) {
  switch (style) {
  case ReliefStyle::None:
    return "none";
  case ReliefStyle::Rectangular:
    return "rectangular";
  case ReliefStyle::Obround:
    return "obround";
  case ReliefStyle::Tear:
    return "tear";
  }
  return "rectangular";
}

bool ReliefStyleFromString(const std::string& name, ReliefStyle& out) {
  if (name == "none") {
    out = ReliefStyle::None;
    return true;
  }
  if (name == "rectangular") {
    out = ReliefStyle::Rectangular;
    return true;
  }
  if (name == "obround") {
    out = ReliefStyle::Obround;
    return true;
  }
  if (name == "tear") {
    out = ReliefStyle::Tear;
    return true;
  }
  return false;
}

const std::string& ReliefStyleList() {
  static const std::string list = "none, rectangular, obround, tear";
  return list;
}

const std::vector<Gauge>& GaugeTable() {
  static const std::vector<Gauge> table = [] {
    std::vector<Gauge> v;
    for (const std::string& material : SheetMaterials()) {
      for (const GaugeRow& row : GaugesForMaterial(material))
        v.push_back({material, row.designation, row.mm});
      for (double mm : MetricThicknesses(material))
        v.push_back({material, MetricDesignation(mm), mm});
    }
    return v;
  }();
  return table;
}

const std::vector<std::string>& Materials() { return SheetMaterials(); }

std::vector<std::string> GaugesFor(const std::string& material) {
  std::vector<std::string> v;
  for (const Gauge& g : GaugeTable()) {
    if (g.material == material)
      v.push_back(g.designation);
  }
  return v;
}

std::optional<double> LookupGauge(const std::string& material,
                                  const std::string& designation,
                                  std::string* error) {
  const auto& materials = SheetMaterials();
  if (std::find(materials.begin(), materials.end(), material) ==
      materials.end()) {
    if (error) {
      std::string list;
      for (const std::string& m : materials)
        list += (list.empty() ? "" : ", ") + m;
      *error = "no sheet stock for material '" + material +
               "' - sheet data is carried for: " + list;
    }
    return std::nullopt;
  }
  for (const Gauge& g : GaugeTable()) {
    if (g.material == material && g.designation == designation)
      return g.thickness;
  }
  if (error) {
    std::string list;
    for (const std::string& d : GaugesFor(material))
      list += (list.empty() ? "" : ", ") + d;
    *error = "'" + designation + "' is not stocked in " + material +
             " - stocked: " + list;
  }
  return std::nullopt;
}

double MinBendRadius(const std::string& material, double t) {
  return RadiusMultiples(material, t).tightest * t;
}

double DefaultBendRadius(const std::string& material, double t) {
  // Never under 1 t: where the table lets a thin sheet be folded sharp, a
  // punch still has a nose.
  return std::max(RadiusMultiples(material, t).recommended, 1.0) * t;
}

double KFactor(const std::string& material, double radius, double t) {
  const KBands bands = BandsFor(material);
  if (t <= 0.0)
    return bands.tight;
  const double ratio = radius / t;
  if (ratio < 2.0)
    return bands.tight;
  if (ratio < 4.0)
    return bands.medium;
  return bands.loose;
}

std::string KFactorSource(const std::string& material, double radius,
                          double t) {
  return "table:" + material + BandName(radius, t);
}

double BendAllowance(double angleRad, double radius, double k, double t) {
  return std::abs(angleRad) * (radius + k * t);
}

double BendDeduction(double angleRad, double radius, double k, double t) {
  const double a = std::abs(angleRad);
  // The outside setback of both legs, less what the bend actually eats. At
  // 180 degrees tan(a/2) runs away, which is real: a hem is measured from its
  // allowance, never from its deduction.
  return 2.0 * (radius + t) * std::tan(a / 2.0) -
         BendAllowance(a, radius, k, t);
}

double SheetMetalRules::EffectiveBendRadius() const {
  if (bendRadius > 0.0)
    return bendRadius;
  return DefaultBendRadius(material, thickness);
}

double SheetMetalRules::EffectiveKFactor(double radius) const {
  if (kFactor > 0.0)
    return kFactor;
  return KFactor(material, radius, thickness);
}

std::string SheetMetalRules::KSource(double radius) const {
  if (kFactor > 0.0)
    return "rules";
  return KFactorSource(material, radius, thickness);
}

double SheetMetalRules::EffectiveReliefWidth() const {
  if (reliefWidth > 0.0)
    return reliefWidth;
  // Wide enough that the die does not drag the panel edge into the relief,
  // and never under a millimetre, which is about what a laser leaves clean.
  return std::max(1.5 * thickness, 1.0);
}

double SheetMetalRules::EffectiveReliefDepth(double radius) const {
  if (reliefDepth > 0.0)
    return reliefDepth;
  // Past the tangent line, or the bend tears from the corner of the cut.
  return radius + thickness;
}

std::string Validate(const SheetMetalRules& rules) {
  std::string error;
  const std::optional<double> t =
      LookupGauge(rules.material, rules.gauge, &error);
  if (!t)
    return error;
  if (std::abs(*t - rules.thickness) > 1e-6) {
    return "thickness " + std::to_string(rules.thickness) +
           " mm does not match " + rules.gauge + " " + rules.material + " (" +
           std::to_string(*t) + " mm)";
  }
  if (rules.bendRadius < 0.0)
    return "bend radius cannot be negative";
  if (rules.bendRadius > 0.0) {
    const double minR = MinBendRadius(rules.material, rules.thickness);
    if (rules.bendRadius < minR - 1e-9) {
      return "bend radius " + std::to_string(rules.bendRadius) +
             " mm is tighter than " + rules.material + " takes at " +
             rules.gauge + " (minimum " + std::to_string(minR) + " mm)";
    }
  }
  if (rules.kFactor < 0.0 || rules.kFactor >= 1.0) {
    return "K-factor must be inside (0, 1) - it is where the neutral axis "
           "sits as a fraction of thickness";
  }
  if (rules.reliefWidth < 0.0 || rules.reliefDepth < 0.0)
    return "relief width and depth cannot be negative";
  return {};
}

} // namespace sheet
