// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"
#include "remote/results/CommonResults.h"

// What the drawing RPCs answer (src/remote/RemoteDrawings.cpp,
// docs/drawings/README.md). Result structs and their field lists only:
// tools/rpc_results_scan.py reads this file.
namespace remote {

// --- the sheets ------------------------------------------------------------

// A drawing document of the project, as list_drawings names it.
struct DrawingSheetRow {
  size_t dims;
  uint64_t id;
  size_t index;
  std::string name;
  size_t views;
};
LOBOLE_RESULT(DrawingSheetRow, dims, id, index, name, views)

struct DrawingListAnswer {
  std::vector<DrawingSheetRow> drawings;
};
LOBOLE_RESULT(DrawingListAnswer, drawings)

// --- the layout check --------------------------------------------------------

// One row of the layout report (core/drawing/DrawingValidate.h): check_drawing
// answers them, export_drawing and a dry run carry them as `issues`.
struct DrawingIssueRow {
  std::string detail;
  std::string kind;
  std::optional<uint64_t> view;
  std::optional<uint64_t> other_view;
  std::optional<uint64_t> dim;
  std::optional<uint64_t> note;
};
LOBOLE_RESULT(DrawingIssueRow, detail, kind, view, other_view, dim, note)

struct DrawingCheckAnswer {
  size_t dims;
  std::vector<DrawingIssueRow> issues;
  bool ok;
  Receipt receipt;
  size_t views;
};
LOBOLE_RESULT(DrawingCheckAnswer, dims, issues, ok, receipt, views)

// --- the views ---------------------------------------------------------------

// One occupant of a view's projection bill: an occurrence id on an assembly
// view, a body-owning feature id on a part view (what `hidden` accepts).
struct DrawingViewCostShare {
  uint64_t id;
  double ms;
  std::optional<std::string> name;
};
LOBOLE_RESULT(DrawingViewCostShare, id, ms, name)

// What a view's projection cost (docs/drawings/README.md#what-a-view-costs).
struct DrawingViewCost {
  double outline_ms;
  double hide_ms;
  int hlr_edges;
  int bodies;
  double self_ms;
  double pair_ms;
  int self_calls;
  int pair_calls;
  int self_hits;
  int pair_hits;
  bool projection_hit;
  size_t cache_bytes;
  std::vector<DrawingViewCostShare> by_occurrence;
};
LOBOLE_RESULT(DrawingViewCost, outline_ms, hide_ms, hlr_edges, bodies, self_ms,
              pair_ms, self_calls, pair_calls, self_hits, pair_hits,
              projection_hit, cache_bytes, by_occurrence)

// A section view's cut: the plane through `point` (world mm) square to the
// view's direction.
struct DrawingViewSection {
  std::array<double, 3> point;
  std::string label;
  std::optional<std::vector<std::string>> point_expr;
};
LOBOLE_RESULT(DrawingViewSection, point, label, point_expr)

// A detail view's circle on its parent view.
struct DrawingViewDetail {
  uint64_t view;
  std::array<double, 3> center;
  double radius_mm;
  std::string label;
  std::optional<std::vector<std::string>> center_expr;
  std::optional<std::string> radius_mm_expr;
};
LOBOLE_RESULT(DrawingViewDetail, view, center, radius_mm, label, center_expr,
              radius_mm_expr)

// A harness view's route and the end it is laid out from.
struct DrawingViewHarness {
  uint64_t route;
  uint64_t root;
};
LOBOLE_RESULT(DrawingViewHarness, route, root)

// A view on the sheet, with its projection's state and bill.
struct DrawingViewRow {
  uint64_t base_view;
  remote::Nullable<std::vector<std::vector<double>>> bbox;
  std::optional<int> bend_lines;
  uint64_t configuration;
  std::optional<DrawingViewCost> cost;
  size_t curves;
  bool has_geometry;
  std::vector<uint64_t> hidden;
  uint64_t id;
  std::string name;
  std::string orientation;
  std::vector<double> position;
  std::string quality;
  double scale;
  bool show_hidden;
  uint64_t source_id;
  bool stale;
  std::optional<DrawingViewSection> section;
  std::optional<DrawingViewDetail> detail;
  std::optional<uint64_t> exploded_view;
  std::optional<std::vector<std::string>> warnings;
  std::optional<std::string> error;
  std::optional<double> rotation_deg;
  std::optional<std::string> scale_expr;
  std::optional<std::vector<std::string>> position_expr;
  std::optional<std::string> rotation_deg_expr;
  std::optional<DrawingViewHarness> harness;
};
LOBOLE_RESULT(DrawingViewRow, base_view, bbox, bend_lines, configuration, cost,
              curves, has_geometry, hidden, id, name, orientation, position,
              quality, scale, show_hidden, source_id, stale, section, detail,
              exploded_view, warnings, error, rotation_deg, scale_expr,
              position_expr, rotation_deg_expr, harness)

struct DrawingViewsAnswer {
  std::vector<DrawingViewRow> views;
};
LOBOLE_RESULT(DrawingViewsAnswer, views)

// --- a view's projected curves -----------------------------------------------

// The 3D element a curve was traced to: an add_drawing_dim ref's `edge` or
// `sil_face`.
struct DrawingGeometryRef {
  uint64_t feature_id;
  std::string element;
};
LOBOLE_RESULT(DrawingGeometryRef, feature_id, element)

// The feature that made the element (a part source only).
struct DrawingGeometryMaker {
  std::string type;
  std::string name;
};
LOBOLE_RESULT(DrawingGeometryMaker, type, name)

// One distinct source edge or silhouette of a view, in sheet mm.
struct DrawingGeometryRow {
  std::optional<std::vector<std::vector<double>>> bbox;
  std::string kind;
  std::optional<std::vector<double>> p1;
  std::optional<std::vector<double>> p2;
  DrawingGeometryRef ref;
  std::optional<DrawingGeometryMaker> source_feature;
  uint64_t source_id;
  std::optional<std::string> type;
  bool visible;
  std::optional<std::vector<double>> center;
  std::optional<bool> closed;
  std::optional<double> radius;
};
LOBOLE_RESULT(DrawingGeometryRow, bbox, kind, p1, p2, ref, source_feature,
              source_id, type, visible, center, closed, radius)

struct DrawingGeometryAnswer {
  std::vector<DrawingGeometryRow> geometry;
};
LOBOLE_RESULT(DrawingGeometryAnswer, geometry)

// --- dimensions --------------------------------------------------------------

struct DrawingDimRow {
  uint64_t id;
  std::string kind;
  bool resolved;
  std::string text;
  double value;
  uint64_t view;
};
LOBOLE_RESULT(DrawingDimRow, id, kind, resolved, text, value, view)

struct DrawingDimsAnswer {
  std::vector<DrawingDimRow> dims;
};
LOBOLE_RESULT(DrawingDimsAnswer, dims)

// --- harness views -----------------------------------------------------------

struct DrawingHarnessAnswer {
  std::array<double, 4> bbox;
  uint64_t id;
  std::array<double, 2> position;
  uint64_t root;
  double scale;
  std::optional<uint64_t> spools;
  std::optional<uint64_t> wires;
};
LOBOLE_RESULT(DrawingHarnessAnswer, bbox, id, position, root, scale, spools,
              wires)

// --- balloons and weld notes -------------------------------------------------

struct DrawingBalloonPlaced {
  int item;
  uint64_t note;
  uint64_t occurrence;
  std::string part;
  std::vector<double> position;
  uint64_t view;
};
LOBOLE_RESULT(DrawingBalloonPlaced, item, note, occurrence, part, position,
              view)

struct DrawingBalloonsAnswer {
  int crossings;
  std::vector<DrawingBalloonPlaced> placed;
  std::vector<std::string> unplaced;
};
LOBOLE_RESULT(DrawingBalloonsAnswer, crossings, placed, unplaced)

// A weld note placed: the joint mate's path, the note and what it says.
struct DrawingWeldPlaced {
  std::vector<uint64_t> joint;
  uint64_t note;
  std::vector<double> position;
  std::string text;
};
LOBOLE_RESULT(DrawingWeldPlaced, joint, note, position, text)

// ...and the view it went on, when the layout chose among several.
struct DrawingWeldPlacedOnView : DrawingWeldPlaced {
  uint64_t view;
};
LOBOLE_RESULT_EXTENDS(DrawingWeldPlacedOnView, DrawingWeldPlaced, view)

struct DrawingWeldLayoutAnswer {
  std::vector<DrawingWeldPlacedOnView> placed;
  std::vector<std::string> unplaced;
};
LOBOLE_RESULT(DrawingWeldLayoutAnswer, placed, unplaced)

struct DrawingWeldNoteAnswer {
  std::vector<DrawingWeldPlaced> placed;
  std::vector<std::vector<uint64_t>> hidden_welds;
};
LOBOLE_RESULT(DrawingWeldNoteAnswer, placed, hidden_welds)

// --- notes -------------------------------------------------------------------

// A feature control frame (ISO 1101).
struct DrawingFcf {
  std::string symbol;
  double tolerance_mm;
  bool diameter;
  std::string modifier;
  std::vector<std::string> datums;
  std::optional<std::string> tolerance_mm_expr;
};
LOBOLE_RESULT(DrawingFcf, symbol, tolerance_mm, diameter, modifier, datums,
              tolerance_mm_expr)

struct DrawingNoteRow {
  std::string error;
  uint64_t id;
  bool leader_resolved;
  std::vector<double> pos;
  bool resolved;
  std::string resolved_text;
  std::string style;
  std::string table;
  std::string text;
  uint64_t view;
  std::optional<DrawingFcf> fcf;
  std::optional<uint64_t> dim;
  std::optional<std::vector<uint64_t>> joint;
};
LOBOLE_RESULT(DrawingNoteRow, error, id, leader_resolved, pos, resolved,
              resolved_text, style, table, text, view, fcf, dim, joint)

struct DrawingNotesAnswer {
  std::vector<DrawingNoteRow> notes;
};
LOBOLE_RESULT(DrawingNotesAnswer, notes)

} // namespace remote
