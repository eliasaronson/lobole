// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"
#include "remote/results/CommonResults.h"

// What check_model answers (src/remote/RemoteCheckModel.cpp,
// docs/inspect/README.md#checking-a-whole-model). Result structs and their
// field lists only: tools/rpc_results_scan.py reads this file.
namespace remote {

// One thing a finding is about, with what a call or a click on it needs.
// `part_id` is a tab's id; `occurrence`, `a_ref` and `b_ref` are what the
// calls that take an occurrence take: an id, or a path of ids ("2/17") into
// a sub-assembly. Places are in the checked tab's frame.
struct CheckModelItem {
  std::string what;
  std::optional<std::string> part;
  std::optional<uint64_t> part_id;
  std::optional<uint64_t> feature_id;
  std::optional<size_t> body;
  std::optional<std::variant<uint64_t, std::string>> occurrence;
  std::optional<std::variant<uint64_t, std::string>> a_ref;
  std::optional<std::variant<uint64_t, std::string>> b_ref;
  std::optional<uint64_t> mate_id;
  std::optional<uint64_t> relation_id;
  std::optional<uint64_t> route_id;
  std::optional<uint64_t> requirement_id;
  std::optional<uint64_t> study_id;
  std::optional<double> volume_mm3;
  std::optional<double> depth_mm;
  std::optional<double> gap_mm;
  std::optional<std::array<double, 3>> at_mm;
  std::optional<std::array<double, 3>> bbox_min_mm;
  std::optional<std::array<double, 3>> bbox_max_mm;
  std::optional<size_t> count;
};
LOBOLE_RESULT(CheckModelItem, what, part, part_id, feature_id, body, occurrence,
              a_ref, b_ref, mate_id, relation_id, route_id, requirement_id,
              study_id, volume_mm3, depth_mm, gap_mm, at_mm, bbox_min_mm,
              bbox_max_mm, count)

struct CheckModelFinding {
  std::string severity;
  std::string code;
  std::string check;
  std::string message;
  size_t count;
  std::vector<CheckModelItem> items;
  std::optional<size_t> more;
  std::string fix;
};
LOBOLE_RESULT(CheckModelFinding, severity, code, check, message, count, items,
              more, fix)

struct CheckModelCheck {
  std::string check;
  std::string status;
  std::optional<std::string> why;
  std::optional<std::string> covered;
  size_t findings;
  double seconds;
};
LOBOLE_RESULT(CheckModelCheck, check, status, why, covered, findings, seconds)

struct CheckModelLook {
  std::string what;
  std::string how;
};
LOBOLE_RESULT(CheckModelLook, what, how)

struct CheckModelCounts {
  size_t errors;
  size_t warnings;
  size_t notes;
};
LOBOLE_RESULT(CheckModelCounts, errors, warnings, notes)

struct CheckModelAnswer {
  bool ok;
  bool complete;
  std::string summary;
  std::string part;
  uint64_t part_id;
  std::string type;
  CheckModelCounts counts;
  std::vector<CheckModelFinding> findings;
  std::vector<CheckModelCheck> checks;
  std::vector<CheckModelLook> to_look_at;
  std::optional<bool> changed;
  double seconds;
  Receipt receipt;
};
LOBOLE_RESULT(CheckModelAnswer, ok, complete, summary, part, part_id, type,
              counts, findings, checks, to_look_at, changed, seconds, receipt)

} // namespace remote
