// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/drawing/DrawingDimension.h"
#include "core/drawing/DrawingDocument.h"
#include "core/drawing/DrawingRender.h"

#include <string>
#include <vector>

// Vector export of a drawing sheet (workstream 13, D2/D4). GUI-free core code:
// consumes the same DrawingDocument (sheet + title block) and projected
// SheetViews the viewport renders, so export is headless and CI-testable
// without a GPU. SVG lands in D2 to close the LLM loop; the PDF writer is D4.

namespace DrawingExport {

// The title block's rows, top to bottom, label and value: ONE list the
// exporters and the viewport draw, so the sheet on screen is the sheet sent.
// A row may carry a second cell on its right (`label2`, `value2`): the
// UNITS row's SHEET "n / N".
struct TitleRow {
  const char* label;
  std::string value;
  const char* label2 = nullptr;
  std::string value2;
};
// Where the second cell's label and value start, from the block's left.
inline constexpr double kTitleCell2LabelMM = 96.0;
inline constexpr double kTitleCell2ValueMM = 118.0;
// `number` of `count`: the sheet's place in its drawing, 1-based.
std::vector<TitleRow> TitleBlockRows(const Sheet& sheet,
                                     const units::System& units, int number = 1,
                                     int count = 1);

// One sheet as it goes out (docs/drawings/README.md#export): the sheet
// with its title block's blanks filled, its place in the drawing, and what
// is drawn on it -- its views, dimensions and notes, already resolved, in
// sheet mm. Unresolved (dangling) dims are skipped.
struct SheetOut {
  Sheet sheet;
  int number = 1, count = 1;
  std::vector<drawing::SheetView> views;
  std::vector<drawing::ResolvedDim> dims;
  std::vector<drawing::ResolvedNote> notes;
};

// One sheet as an SVG in millimetre user units.
bool WriteSVG(const SheetOut& sheet, const std::string& path,
              std::string* error, const units::System& units);
// Every sheet, in order, one page each, as a vector PDF.
bool WritePDF(const std::vector<SheetOut>& sheets, const std::string& path,
              std::string* error, const units::System& units);
// One sheet as a DXF (AC1015 / R2000), sheet mm in model space
// (docs/drawings/README.md#dxf). DrawingDxf.cpp.
bool WriteDXF(const SheetOut& sheet, const std::string& path,
              std::string* error, const units::System& units);

// A dimension or a note as sheet furniture -- lines, filled arrowheads,
// knockouts and single-line texts -- set exactly as the SVG and the PDF set
// it: what the DXF writer draws. An unresolved dim is empty.
drawing::SheetGraphics DimGraphics(const drawing::ResolvedDim& dim);
drawing::SheetGraphics NoteGraphicsOf(const drawing::ResolvedNote& note);

// The one-sheet forms the tests write through: `doc`'s active sheet, holding
// `views`, `dims` and `notes`.
//
// Writes the sheet — border, title block, every view's visible (solid) and
// hidden (dashed) edges, and each resolved dimension (extension/dimension lines
// or a radial leader, arrows, value text) — as an SVG in millimetre user units.
// Returns false and fills *error on failure. `views` and `dims` are in sheet
// mm; unresolved (dangling) dims are skipped. `dims` may be empty.
bool SaveSVG(const DrawingDocument& doc,
             const std::vector<drawing::SheetView>& views,
             const std::vector<drawing::ResolvedDim>& dims,
             const std::string& path, std::string* error = nullptr,
             const std::vector<drawing::ResolvedNote>& notes = {},
             const units::System& units = {});

// Writes the same sheet as a minimal single-page vector PDF (base-14 Helvetica,
// no font embedding; millimetres scaled to points). Enough to send to a machine
// shop; if it ever needs more, vendoring libharu is the escape hatch. Returns
// false and fills *error on failure.
bool SavePDF(const DrawingDocument& doc,
             const std::vector<drawing::SheetView>& views,
             const std::vector<drawing::ResolvedDim>& dims,
             const std::string& path, std::string* error = nullptr,
             const std::vector<drawing::ResolvedNote>& notes = {},
             const units::System& units = {});

} // namespace DrawingExport
