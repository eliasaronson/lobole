// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/PartSource.h"

#include <cstdint>
#include <string>
#include <vector>

class Document;

// Part sources against the project (docs/assemblies/README.md#part-sources):
// what a BOM row says about where its part comes from, the output that
// makes a made part as FOUND in the project, and the check that every row
// is bought or made with what makes it. Pure functions of the project --
// no renderer, no ImGui -- so they are tested headlessly.
namespace ui {

struct AppState;
struct BomRow;
struct BomTable;

// What makes a made part, found among the project's documents: a CAM job
// cutting it, a drawing of it, its flat pattern, its cut list, its print
// process. `output` names it when found; else `why` says what is missing
// and how to add it. Cheap: no geometry is built (the BOM calls it per
// row); CheckSources adds the unfold.
struct FoundOutput {
  bool found = false;
  std::string output;
  std::string why;
};
FoundOutput FindOutput(AppState& state, uint64_t partId, const Document& part,
                       partsource::Process process);

// A standard part's standard ("iso4762") and designation ("ISO 4762
// M6x50"), from its one standard feature; false for a modelled part
// (docs/parts/README.md#bom-and-drawings). Defined in Bom.cpp.
bool StandardOf(const Document* part, std::string& standard,
                std::string& designation);

// Fills a BOM row's source columns: the part's declared source, else bought
// under its designation when the row is a standard part (row.standard set),
// else unsourced; and, for a made part, the output found.
void FillRowSource(AppState& state, const Document* part, BomRow& row);

// One thing checked about a row: `state` pass | fail | not_checked.
struct SourceCheckItem {
  std::string what;
  std::string state;
  std::string why;
};

struct SourceRowCheck {
  size_t row = 0; // index in the BOM
  std::string part;
  int quantity = 0;
  std::string source; // bought | made | unsourced
  bool standard = false;
  std::string vendor, partNumber, process, output;
  bool ok = false;
  std::vector<SourceCheckItem> checks;
  std::string why;     // the first failure, when not ok
  std::string suggest; // for an unsourced part: the source it looks like
};

struct SourcesReport {
  std::vector<SourceRowCheck> rows;
  int bought = 0, made = 0, unsourced = 0;
  bool ok = false; // every row passes, and there is at least one
};

// Every row of `bom` checked: unsourced fails; a bought part passes with a
// vendor and part number (or a standard designation) and fails when its
// catalogue mass is given and the row weighs more than
// partsource::kCatalogueMassTolerance off it; a made part fails without its
// output, and a sheet part's flat patterns are unfolded. What the app cannot
// check (that a vendor stocks the number, that a job verifies, the tooling)
// is listed not_checked, never passed.
SourcesReport CheckSources(AppState& state, const BomTable& bom);

// What a `sourced` requirement's answer depends on besides the assembly:
// every part's source, print process and recipe (its chain hash, the same
// in every session), and every job's and drawing's parts.
uint64_t SourcesStamp(AppState& state);

// The Source section of a part's Variables panel (SourcePanel.cpp).
void DrawPartSourceSection(AppState& state);

} // namespace ui
