// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"

// What the print-settings RPCs answer (src/remote/RemotePrint.cpp,
// docs/tolerances/README.md#slicer-settings), and the printed mass of a body
// that mass_properties (MeasureResults.h) and the motion studies carry.
// Result structs and their field lists only: tools/rpc_results_scan.py reads
// this file.
namespace remote {

// The print settings an estimate used: only those stated.
struct MassPrintSettings {
  std::optional<int> walls;
  std::optional<int> top_layers;
  std::optional<int> bottom_layers;
  std::optional<double> infill_pct;
  std::optional<std::string> infill_pattern;
  std::optional<bool> supports;
  std::optional<std::string> brim;
  std::optional<std::array<double, 3>> direction;
};
LOBOLE_RESULT(MassPrintSettings, walls, top_layers, bottom_layers, infill_pct,
              infill_pattern, supports, brim, direction)

// What a body weighs printed (walls, shells, infill), or {why} it cannot
// be said.
struct MassPrintedBody {
  std::optional<remote::Nullable<double>> mass_g;
  std::optional<double> volume_mm3;
  std::optional<double> solid_mm3;
  std::optional<double> shell_mm3;
  std::optional<double> core_mm3;
  std::optional<std::array<double, 3>> center_of_mass_mm;
  std::optional<std::array<std::array<double, 3>, 3>> inertia;
  std::optional<int> layers;
  std::optional<double> pixel_mm;
  std::optional<MassPrintSettings> settings;
  std::optional<bool> estimate;
  std::optional<std::string> method;
  std::optional<std::string> density_from;
  std::optional<std::string> why;
};
LOBOLE_RESULT(MassPrintedBody, mass_g, volume_mm3, solid_mm3, shell_mm3,
              core_mm3, center_of_mass_mm, inertia, layers, pixel_mm, settings,
              estimate, method, density_from, why)

// --- get_print_settings ------------------------------------------------------

// One body's settings: its own override, and what it resolves to.
struct PrintSettingsBody {
  size_t body;
  std::string name;
  uint64_t created_by;
  std::optional<MassPrintSettings> override;
  MassPrintSettings settings;
  std::string described;
  std::optional<std::string> source_part;
};
LOBOLE_RESULT(PrintSettingsBody, body, name, created_by, override, settings,
              described, source_part)

struct PrintSettingsReport {
  MassPrintSettings part;
  std::vector<PrintSettingsBody> bodies;
};
LOBOLE_RESULT(PrintSettingsReport, part, bodies)

} // namespace remote
