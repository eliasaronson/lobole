// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"
#include "remote/results/CommonResults.h"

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

// set_print_settings: the part's settings as get_print_settings reports
// them, the body an override was set on, and a note when the part is not
// printed.
struct PrintSettingsSet : PrintSettingsReport {
  std::optional<std::string> note;
  std::optional<std::string> set_on;
  std::optional<std::vector<RequirementChange>> requirements;
};
LOBOLE_RESULT_EXTENDS(PrintSettingsSet, PrintSettingsReport, note, set_on,
                      requirements)

// --- export_print_job --------------------------------------------------------
// Read back from ui::BuildPrintJob's summary, which the 3MF records too.

// One object of a plate: a piece and what it prints with -- its settings,
// and the Bambu Studio keys those become (`slicer`).
struct PrintJobObject {
  std::string name;
  std::string body;
  uint64_t created_by;
  MassPrintSettings settings;
  std::string described;
  std::map<std::string, std::string> slicer;
  size_t triangles;
  std::optional<std::string> mesh_note;
  std::optional<std::string> source_part;
};
LOBOLE_RESULT(PrintJobObject, name, body, created_by, settings, described,
              slicer, triangles, mesh_note, source_part)

// The plate's pieces against the bed, mm; exclude_mm the profile's keep-out
// zones, each [x0, y0, x1, y1].
struct PrintJobBedFit {
  std::string status;
  std::array<double, 3> extent_mm;
  std::array<double, 3> bed_mm;
  std::optional<std::vector<std::array<double, 4>>> exclude_mm;
};
LOBOLE_RESULT(PrintJobBedFit, status, extent_mm, bed_mm, exclude_mm)

struct PrintJobPlate {
  std::string name;
  std::string part;
  std::vector<PrintJobObject> objects;
  PrintJobBedFit bed_fit;
  std::array<double, 2> slicer_origin_mm;
};
LOBOLE_RESULT(PrintJobPlate, name, part, objects, bed_fit, slicer_origin_mm)

// The presets a project's slicer config names.
struct PrintSlicerConfig {
  std::string printer;
  std::string process;
  std::string filament;
};
LOBOLE_RESULT(PrintSlicerConfig, printer, process, filament)

struct PrintJobExport {
  std::string path;
  std::string name;
  std::string form;
  std::string filament;
  std::string filament_type;
  std::string profile;
  double layer_height_mm;
  std::array<double, 3> bed_mm;
  std::vector<PrintJobPlate> plates;
  std::string note;
  std::optional<PrintSlicerConfig> slicer_config;
  std::optional<std::vector<std::array<double, 4>>> bed_exclude_mm;
  std::optional<std::vector<std::string>> notes;
};
LOBOLE_RESULT(PrintJobExport, path, name, form, filament, filament_type,
              profile, layer_height_mm, bed_mm, plates, note, slicer_config,
              bed_exclude_mm, notes)

} // namespace remote
