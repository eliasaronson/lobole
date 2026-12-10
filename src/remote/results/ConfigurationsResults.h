// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"
#include "remote/results/CommonResults.h"

// What the configuration RPCs answer (src/remote/RemoteConfigurations.cpp,
// docs/configurations/README.md). Result structs and their field lists only:
// tools/rpc_results_scan.py reads this file.
namespace remote {

// A part configuration's parameter override.
struct ConfigParameterOverride {
  std::string name;
  std::string expression;
};
LOBOLE_RESULT(ConfigParameterOverride, name, expression)

// A degree of freedom an assembly configuration holds: a mate's turn
// (radians, and in degrees with its expression) and slide (mm).
struct ConfigurationMateOverride {
  uint64_t mate;
  std::optional<double> rotation;
  std::optional<double> rotation_deg;
  std::optional<std::string> rotation_deg_expr;
  std::optional<double> offset;
  std::optional<std::string> offset_expr;
};
LOBOLE_RESULT(ConfigurationMateOverride, mate, rotation, rotation_deg,
              rotation_deg_expr, offset, offset_expr)

// A configuration: a part's carries the parameter and feature lists, an
// assembly's the mate, occurrence and relation lists.
struct ConfigurationRow {
  uint64_t id;
  std::string name;
  std::optional<std::vector<ConfigParameterOverride>> parameter_overrides;
  std::optional<std::vector<uint64_t>> suppressed_features;
  std::optional<std::vector<uint64_t>> unsuppressed_features;
  std::optional<std::vector<ConfigurationMateOverride>> mate_overrides;
  std::optional<std::vector<uint64_t>> suppressed_mates;
  std::optional<std::vector<uint64_t>> suppressed_occurrences;
  std::optional<std::vector<uint64_t>> suppressed_relations;
};
LOBOLE_RESULT(ConfigurationRow, id, name, parameter_overrides,
              suppressed_features, unsuppressed_features, mate_overrides,
              suppressed_mates, suppressed_occurrences, suppressed_relations)

struct ConfigurationList {
  uint64_t active;
  std::vector<ConfigurationRow> configurations;
};
LOBOLE_RESULT(ConfigurationList, active, configurations)

// --- the edits ---------------------------------------------------------------
// On a part each carries the part's regen and digest; an assembly's has
// neither (it re-solves instead).

// add_configuration: the new configuration.
struct ConfigurationAdded : ProjectEdit {
  uint64_t id;
  std::string name;
};
LOBOLE_RESULT_EXTENDS(ConfigurationAdded, ProjectEdit, id, name)

// set_configuration: the configuration edited.
struct ConfigurationEdited : ProjectEdit {
  uint64_t id;
};
LOBOLE_RESULT_EXTENDS(ConfigurationEdited, ProjectEdit, id)

// set_active_configuration: the one now active (0 = base); a part's bodies
// and each one's volume, an assembly's visible occurrences.
struct ConfigurationActivated : ProjectEdit {
  uint64_t active;
  std::optional<size_t> bodies;
  std::optional<std::vector<double>> volumes;
  std::optional<int> visible_occurrences;
};
LOBOLE_RESULT_EXTENDS(ConfigurationActivated, ProjectEdit, active, bodies,
                      volumes, visible_occurrences)

} // namespace remote
