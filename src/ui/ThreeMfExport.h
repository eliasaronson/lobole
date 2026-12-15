// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// 3MF export of a part or an assembly
// (docs/interchange/README.md#exporting-3mf): the one helper export_3mf and
// File › Export both call. The structure, names and colours are STEP's
// (ui/StepExport.h), so a file carries the same products whichever format it
// was asked in; the meshes are written through the 3MF core writer
// (core/io/ThreeMf.h).

#include <cstddef>
#include <expected>
#include <optional>
#include <string>
#include <vector>

class Document;

namespace ui {

struct AppState;

struct ThreeMfExportResult {
  size_t objects = 0;    // <object> elements
  size_t meshes = 0;     // of them, meshes: one per body of each product
  size_t components = 0; // <component> elements
  size_t items = 0;      // build items: placements at the top, or the part
  size_t triangles = 0;  // written, each mesh once however often placed
  size_t materials = 0;  // base materials
  double deflectionMm = 0.0;
  std::string deflectionFrom; // as StlExportResult's
  double smallestGapSideMm = 0.0;
  double chordShare = 0.0;
  std::string warning;
  // Meshes whose source is not watertight -- an open B-Rep, or triangles
  // leaving an edge not shared by exactly two -- written as they are.
  std::vector<std::string> notWatertight;
  size_t meshBodies = 0; // written as their own triangles, not re-meshed
};

// `part` null writes the active assembly, as placed; otherwise that part
// (only its `bodyIndex`'s body when >= 0), named after its tab. With no
// `deflectionMm`, a part meshes as ExportPartStl's does, an assembly at
// 0.1 mm. Nothing is written when it refuses.
std::expected<ThreeMfExportResult, std::string>
Export3mf(AppState& state, const Document* part, int bodyIndex,
          std::optional<double> deflectionMm, const std::string& path);

// "3 objects, 1240 triangles, chords 0.1 mm": the status line's words.
std::string ThreeMfExportSummary(const ThreeMfExportResult& r);

} // namespace ui
