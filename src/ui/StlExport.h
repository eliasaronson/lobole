// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// STL export of a part (docs/tolerances/README.md#exporting-a-printed-part):
// the one helper export_stl and File › Export both call, so a printed part's
// gaps survive the chords whichever way it is exported.

#include "core/Measure.h"

#include <cstddef>
#include <expected>
#include <optional>
#include <string>

class Document;

namespace ui {

struct AppState;

// OCC's own angular deflection, now passed rather than assumed: a chord is
// fine enough when it meets BOTH this and the linear deviation, so the
// linear one is an upper bound on what a chord takes (printfit::ChordLossMm).
inline constexpr double kStlAngularDeflectionRad = 0.5;

struct StlExportResult {
  size_t bodies = 0;
  double deflectionMm = 0.0; // what the file was meshed at
  // Where that came from: "asked" (the caller's), "profile" (the part's
  // print profile states one), "material" (the material's own, TPU's),
  // "gap" (a tenth of the smallest gap a side), or "default" (an unprinted
  // part: 0.1 mm).
  std::string deflectionFrom;
  // A printed part: its smallest clearance a side, and the share of it the
  // chords can take (deflection / that). 0 when not printed.
  double smallestGapSideMm = 0.0;
  double chordShare = 0.0;
  // Non-empty when an explicit deflection is coarser than the part's print
  // asks: how much of the smallest gap the chords can take; or when bodies
  // that meet could not be fused, and were written as they are.
  std::string warning;
  Measure::ShellReport shells; // of the SOURCE B-Rep, not the mesh
  // Mesh bodies written as their own triangles, not re-meshed: the
  // deflection did not apply to them (docs/interchange/README.md#mesh-bodies).
  size_t meshBodies = 0;
};

// The chord deviation a mesh export (STL, 3MF) meshes `part` at, and where
// it came from: `asked`, else the part's print's printfit::StlDeflectionMm,
// else kUnprintedDeflectionMm. An asked one coarser than the print's is kept
// and warned about. Refuses a non-positive one, naming `param`.
inline constexpr double kUnprintedDeflectionMm = 0.1;
struct ChordChoice {
  double mm = 0.0;
  std::string from; // "asked", "profile", "material", "gap", "default"
  double smallestGapSideMm = 0.0;
  double chordShare = 0.0;
  std::string warning;
};
std::expected<ChordChoice, std::string>
PartChordDeviation(const Document& part, std::optional<double> asked,
                   const std::string& param);

// The non-reference bodies of `part` (only `bodyIndex`'s when >= 0), those
// that meet fused, as binary STL. A fuse the kernel got wrong is not written:
// the bodies go out as they are, and `warning` names them. With no
// `deflectionMm`, a printed part meshes at its print's
// printfit::StlDeflectionMm and an unprinted one at 0.1 mm; an explicit one is
// exported as asked, and warned about when coarser.
std::expected<StlExportResult, std::string>
ExportPartStl(const Document& part, const std::string& path, int bodyIndex,
              std::optional<double> deflectionMm);

// The active assembly's placed bodies -- every visible leaf body at its
// solved placement, as export_visual places them -- as one binary STL in
// the assembly's frame, at `deflectionMm` (0.1 mm left out). Not fused: each
// part stays its own shell. The print-specific defaults are a part's
// (docs/interchange/README.md#an-assembly-as-stl).
std::expected<StlExportResult, std::string>
ExportAssemblyStl(AppState& state, const std::string& path,
                  std::optional<double> deflectionMm);

// "chords 0.01 mm", plus the share of the smallest gap on a printed part:
// the status line's words for a result.
std::string StlExportSummary(const StlExportResult& r);

struct BrepExportResult {
  size_t bodies = 0;
  // Every B-Rep body written is a valid one (Measure::CheckGeometry).
  bool valid = true;
  std::string warning; // names each body that is not, and why
};

// The non-reference bodies of `part` (only `bodyIndex`'s when >= 0) as they
// are, in one BREP file: a body alone, several as a compound in the part's
// order, never fused (docs/interchange/README.md#exporting-stl-and-brep).
// Each is checked; one that is not valid is written as the document has it
// and said to be.
std::expected<BrepExportResult, std::string>
ExportPartBrep(const Document& part, const std::string& path, int bodyIndex);

} // namespace ui
