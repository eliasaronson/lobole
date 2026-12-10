// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"

// What the tube-rule RPCs answer (src/remote/RemoteTube.cpp,
// docs/tube/README.md). Result structs and their field lists only:
// tools/rpc_results_scan.py reads this file.
namespace remote {

// A part's tube rules, every derived value resolved: the straight and the
// tail are a number (mm) when set, else the rule that makes them from the
// member's diameter. Each `_expr` is the text beside the number it drives.
struct TubeRulesRow {
  std::string material;
  double max_thinning;
  std::vector<double> former_radii_mm;
  std::variant<double, std::string> min_straight;
  std::variant<double, std::string> tail_length;
  std::optional<std::vector<std::string>> former_radii_mm_expr;
  std::optional<std::string> min_straight_expr;
  std::optional<std::string> tail_length_expr;
  std::optional<std::string> max_thinning_expr;
};
LOBOLE_RESULT(TubeRulesRow, material, max_thinning, former_radii_mm,
              min_straight, tail_length, former_radii_mm_expr,
              min_straight_expr, tail_length_expr, max_thinning_expr)

// The sizes stocked in each tube material (tube::Materials()), by
// designation.
struct TubeStocked {
  std::vector<std::string> steel;
  std::vector<std::string> steel_4130_normalized;
  std::vector<std::string> stainless_steel;
  std::vector<std::string> aluminum_6061_t6;
  std::vector<std::string> titanium;
};
LOBOLE_RESULT(TubeStocked, steel, steel_4130_normalized, stainless_steel,
              aluminum_6061_t6, titanium)

// get_tube_rules: the rules, or null with what is stocked.
struct TubeRulesAnswer {
  remote::Nullable<TubeRulesRow> rules;
  std::optional<TubeStocked> stocked;
};
LOBOLE_RESULT(TubeRulesAnswer, rules, stocked)

} // namespace remote
