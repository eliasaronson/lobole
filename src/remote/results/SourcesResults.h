// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"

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

} // namespace remote
