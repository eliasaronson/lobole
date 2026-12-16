// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// An assembly to MuJoCo's MJCF or to URDF
// (docs/interchange/README.md#exporting-mjcf-and-urdf): the one helper
// export_mjcf, export_urdf and File › Export call. It reads the solved
// assembly -- flexible placements through the expansion the solver runs on,
// each leaf as the assembly has it (cut where an assembly cut reaches it),
// its mass from mass_properties' rows -- into a sim::Input, maps it
// (core/io/SimModel.h) and writes the file and its meshes. Every refusal
// comes before the first file.

#include "core/io/SimModel.h"

#include <cstddef>
#include <expected>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace ui {

struct AppState;

enum class SimFormat { Mjcf, Urdf };

struct SimExportOptions {
  std::string collision = "hull";   // sim::CollisionList()
  std::string drivers = "position"; // sim::DriversList(); MJCF only
  bool floating = false;
  std::optional<double> deflectionMm;
  std::optional<double> timestepS; // MJCF only
};

struct SimExportResult {
  std::string path;
  std::string meshesDir; // beside the file: "<stem>_meshes"
  size_t meshFiles = 0;
  size_t bodies = 0; // MJCF: bodies other than the world; URDF: links
  size_t joints = 0;
  size_t equalities = 0;
  size_t tendons = 0;
  size_t actuators = 0;
  // Each body and the occurrences merged into it.
  std::vector<std::pair<std::string, std::vector<std::string>>> merged;
  double timestepS = 0.0;
  std::string timestepFrom;
  std::string collision;
  double deflectionMm = 0.0;
  std::vector<sim::NotMapped> notMapped;
  // With collision "hull": the meshes whose convex hull is largest against
  // their own volume (hull / volume), worst first, at most five over 1.1.
  std::vector<std::pair<std::string, double>> hullExcess;
};

std::expected<SimExportResult, std::string>
ExportSim(AppState& state, SimFormat format, const SimExportOptions& options,
          const std::string& path);

// "4 bodies, 3 joints, 2 not mapped": the status line's words.
std::string SimExportSummary(const SimExportResult& r);

} // namespace ui
