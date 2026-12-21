// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"

// What the sheet-metal RPCs answer (src/remote/RemoteSheetMetal.cpp,
// docs/sheetmetal/README.md). Result structs and their field lists only:
// tools/rpc_results_scan.py reads this file.
namespace remote {

// The rules a part's flanges are built under, each derived field resolved
// to the number a flange uses and labelled with where it came from.
struct SheetRules {
  double bend_radius_mm;
  std::string bend_radius_source;
  std::string gauge;
  double k_factor;
  std::string k_factor_source;
  std::string material;
  double min_bend_radius_mm;
  std::string relief;
  double relief_depth_mm;
  double relief_width_mm;
  double thickness_mm;
};
LOBOLE_RESULT(SheetRules, bend_radius_mm, bend_radius_source, gauge, k_factor,
              k_factor_source, material, min_bend_radius_mm, relief,
              relief_depth_mm, relief_width_mm, thickness_mm)

// The same, with each expression's text beside the number it drives
// (docs/sheetmetal/README.md#rules-that-are-expressions).
struct SheetRulesWithExprs {
  double bend_radius_mm;
  std::optional<std::string> bend_radius_mm_expr;
  std::optional<std::string> k_factor_expr;
  std::optional<std::string> relief_width_mm_expr;
  std::optional<std::string> relief_depth_mm_expr;
  std::string bend_radius_source;
  std::string gauge;
  double k_factor;
  std::string k_factor_source;
  std::string material;
  double min_bend_radius_mm;
  std::string relief;
  double relief_depth_mm;
  double relief_width_mm;
  double thickness_mm;
};
LOBOLE_RESULT(SheetRulesWithExprs, bend_radius_mm, bend_radius_mm_expr,
              k_factor_expr, relief_width_mm_expr, relief_depth_mm_expr,
              bend_radius_source, gauge, k_factor, k_factor_source, material,
              min_bend_radius_mm, relief, relief_depth_mm, relief_width_mm,
              thickness_mm)

// --- get_sheet_metal_rules ---------------------------------------------------

// A stocked sheet: its designation and what it is.
struct SheetGauge {
  std::string gauge;
  double thickness_mm;
};
LOBOLE_RESULT(SheetGauge, gauge, thickness_mm)

// Every sheet material (sheet::SheetMaterials()) and its stocked gauges.
struct SheetStock {
  std::vector<SheetGauge> aluminum_6061_t6;
  std::vector<SheetGauge> aluminum_5052_h32;
  std::vector<SheetGauge> steel;
  std::vector<SheetGauge> stainless_steel;
  std::vector<SheetGauge> brass;
  std::vector<SheetGauge> copper;
};
LOBOLE_RESULT(SheetStock, aluminum_6061_t6, aluminum_5052_h32, steel,
              stainless_steel, brass, copper)

struct SheetRulesAnswer {
  std::vector<std::string> relief_styles;
  remote::Nullable<SheetRulesWithExprs> rules;
  SheetStock stock;
};
LOBOLE_RESULT(SheetRulesAnswer, relief_styles, rules, stock)

// --- check_sheet_metal -------------------------------------------------------

// The hole, face or edge a finding is about.
struct SheetElement {
  uint64_t feature_id;
  std::string element;
};
LOBOLE_RESULT(SheetElement, feature_id, element)

// A finding: what the brake needs against what the part has. `bend` (the
// body's bend, 1-based) when it is about one.
struct SheetViolation {
  double actual_mm;
  std::optional<uint64_t> bend;
  std::optional<SheetElement> element;
  std::string kind;
  std::string message;
  double required_mm;
};
LOBOLE_RESULT(SheetViolation, actual_mm, bend, element, kind, message,
              required_mm)

struct SheetCheckAnswer {
  int bends_checked;
  int holes_checked;
  std::vector<std::string> not_checked;
  bool ok;
  std::vector<SheetViolation> violations;
};
LOBOLE_RESULT(SheetCheckAnswer, bends_checked, holes_checked, not_checked, ok,
              violations)

// --- list_bends --------------------------------------------------------------

struct SheetBend {
  double angle_deg;
  std::array<double, 3> axis;
  std::array<double, 3> axis_origin;
  bool below_minimum;
  int body;
  bool crushed;
  uint64_t feature_id;
  bool flat;
  std::optional<remote::Nullable<std::string>> folds;
  int index;
  double k_factor;
  std::string k_source;
  double min_radius_mm;
  double radius_mm;
  double width_mm;
  std::optional<double> allowance_mm;
};
LOBOLE_RESULT(SheetBend, angle_deg, axis, axis_origin, below_minimum, body,
              crushed, feature_id, flat, folds, index, k_factor, k_source,
              min_radius_mm, radius_mm, width_mm, allowance_mm)

struct SheetBendsAnswer {
  std::vector<SheetBend> bends;
  int count;
  SheetRules rules;
};
LOBOLE_RESULT(SheetBendsAnswer, bends, count, rules)

// --- set_sheet_metal_rules ---------------------------------------------------

// The rules as set, null once cleared, and the regeneration they caused.
struct SetSheetRulesAnswer : PartEdit {
  remote::Nullable<SheetRulesWithExprs> rules;
};
LOBOLE_RESULT_EXTENDS(SetSheetRulesAnswer, PartEdit, rules)

// --- export_dxf ------------------------------------------------------------

// The file written, its bend lines and the mark it etches.
struct DxfExportAnswer {
  std::string path;
  size_t bend_lines;
  std::string mark;
};
LOBOLE_RESULT(DxfExportAnswer, path, bend_lines, mark)

} // namespace remote
