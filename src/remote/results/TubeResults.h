// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"
#include "remote/results/CommonResults.h"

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

// set_tube_rules: the rules as set, null once cleared, and the expression
// requirements the dispatcher attaches after it. The rules drive no
// geometry, so the part is not regenerated.
struct TubeRulesSet {
  remote::Nullable<TubeRulesRow> rules;
  std::optional<std::vector<RequirementChange>> requirements;
};
LOBOLE_RESULT(TubeRulesSet, rules, requirements)

// A rule a member breaks: its bend (1-based, 0 = none) and the number
// required against the actual one (mm, or a fraction of the wall for
// thinning).
struct TubeViolation {
  std::string kind;
  std::string message;
  std::string member;
  int bend;
  double actual;
  double required;
};
LOBOLE_RESULT(TubeViolation, kind, message, member, bend, actual, required)

// check_frame, check_tube.
struct TubeCheckAnswer {
  std::vector<TubeViolation> violations;
  int members_checked;
  int bends_checked;
  std::vector<std::string> not_checked;
};
LOBOLE_RESULT(TubeCheckAnswer, violations, members_checked, bends_checked,
              not_checked)

// One member's STEP file.
struct TubeMemberFile {
  std::string member;
  std::string file;
  double volume_mm3;
};
LOBOLE_RESULT(TubeMemberFile, member, file, volume_mm3)

// export_members.
struct TubeMembersExport {
  std::string dir;
  std::vector<TubeMemberFile> files;
  int count;
};
LOBOLE_RESULT(TubeMembersExport, dir, files, count)

// A stock length and the pieces cut from it, mm.
struct TubeStick {
  std::string size;
  int stick;
  std::vector<double> pieces;
  double used_mm;
  double offcut_mm;
};
LOBOLE_RESULT(TubeStick, size, stick, pieces, used_mm, offcut_mm)

// export_cut_list, export_bend_schedule: the CSV written; a cut list given
// a stock length also the sticks to buy.
struct TubeCsvExport {
  std::string path;
  int rows;
  int members;
  int bends;
  std::optional<std::vector<TubeStick>> sticks;
  std::optional<double> stock_length_mm;
  std::optional<int> sticks_needed;
  std::optional<double> offcut_mm;
};
LOBOLE_RESULT(TubeCsvExport, path, rows, members, bends, sticks,
              stock_length_mm, sticks_needed, offcut_mm)

} // namespace remote
