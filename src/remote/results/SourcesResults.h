// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"
#include "remote/results/CommonResults.h"

// What the part-source RPCs answer (src/remote/RemoteSources.cpp,
// docs/assemblies/README.md#part-sources). Result structs and their field
// lists only: tools/rpc_results_scan.py reads this file.
namespace remote {

// A part's source as declared (partsource::ToJson): a bought part's vendor,
// part number, listing and catalogue mass, or a made part's process.
struct PartSourceDeclared {
  std::string kind;
  std::optional<std::string> vendor;
  std::optional<std::string> part_number;
  std::optional<std::string> url;
  std::optional<double> catalogue_mass_g;
  std::optional<std::string> process;
};
LOBOLE_RESULT(PartSourceDeclared, kind, vendor, part_number, url,
              catalogue_mass_g, process)

// Where a part comes from: get_part_source, and set_part_source after it.
struct PartSourceAnswer {
  std::string part;
  remote::Nullable<PartSourceDeclared> source;
  std::string effective;
  std::optional<std::string> designation;
  std::optional<std::string> output;
  std::optional<std::string> missing;
};
LOBOLE_RESULT(PartSourceAnswer, part, source, effective, designation, output,
              missing)

// --- check_sources -----------------------------------------------------------

// One thing checked about a row.
struct SourceCheckItem {
  std::string what;
  std::string state;
  std::string why;
};
LOBOLE_RESULT(SourceCheckItem, what, state, why)

// One BOM row: its source, what makes it, and whether that was found.
struct SourceCheckRow {
  size_t row;
  std::string part;
  int quantity;
  std::string source;
  bool standard;
  std::string vendor;
  std::string part_number;
  std::string process;
  std::string output;
  bool ok;
  std::optional<std::string> why;
  std::optional<std::string> suggest;
  std::vector<SourceCheckItem> checks;
};
LOBOLE_RESULT(SourceCheckRow, row, part, quantity, source, standard, vendor,
              part_number, process, output, ok, why, suggest, checks)

struct SourceCounts {
  int bought;
  int made;
  int unsourced;
};
LOBOLE_RESULT(SourceCounts, bought, made, unsourced)

struct SourcesCheck {
  bool ok;
  std::string assembly;
  std::vector<SourceCheckRow> rows;
  SourceCounts by_source;
  std::vector<std::string> failing;
};
LOBOLE_RESULT(SourcesCheck, ok, assembly, rows, by_source, failing)

// --- set_part_reference ------------------------------------------------------

struct PartReferenceAnswer : PartEdit {
  std::string part;
  bool reference;
  size_t bodies;
  size_t reference_bodies;
};
LOBOLE_RESULT_EXTENDS(PartReferenceAnswer, PartEdit, part, reference, bodies,
                      reference_bodies)

} // namespace remote
