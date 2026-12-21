// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RemoteDrawings.h"

#include "core/Command.h"
#include "core/Document.h"
#include "core/drawing/DrawingCallout.h"
#include "core/drawing/DrawingExport.h"
#include "core/drawing/DrawingValidate.h"
#include "core/io/Serialization.h"
#include "remote/ExprArgs.h"
#include "remote/RemoteHelpers.h"
#include "remote/RemoteProject.h"
#include "remote/results/DrawingsResults.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h" // PartDocById / AssemblyDocById (view cost)
#include "ui/BackgroundJobs.h"
#include "ui/DocumentSlots.h"
#include "ui/DrawingActions.h"
#include "ui/HarnessDrawing.h"

#include <glm/glm.hpp>

#include <algorithm>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <variant>
#include <vector>

using nlohmann::json;

namespace remote {

// Drawing / sheet RPCs (create_drawing..) carved out of
// RemoteServer::HandleSemantic. Act on the active drawing tab / project.
// describe: one row per `m ==` branch below — extend together.
static constexpr MethodDoc DrawingMethods[] = {
    {"create_drawing",
     "Add a drawing document (sheet size, title block) to the project. "
     "Answers {index, name, id, size}: `size` the paper's name (\"A3\"), "
     "not a measure in mm.",
     "name?:string, sheet?:object", remote::NotInBatch,
     remote::Returns<DrawingCreated>()},
    {"set_drawing_sheet",
     "Edit a sheet of the active drawing {sheet?, name?, index?, active?, "
     "size?, landscape?, title_block?}: `sheet` (name or id; default the "
     "active one) is which, `name` renames it, `index` moves it in the "
     "order (0-based; sheet n of N is the n-th) and `active: true` shows it "
     "-- what a call naming no sheet then acts on. A name taken or blank, "
     "and an unknown sheet or size, are refused naming the accepted ones "
     "(docs/drawings/README.md#sheets). Answers the sheet and its paper: "
     "`size` its name, `extent` [width, height] in mm.",
     "active?:bool, index?:int, landscape?:bool, name?:string, "
     "size?:string, title_block?:object, sheet?:int|string",
     remote::NoFlags, remote::Returns<DrawingSheetSet>()},
    {"add_drawing_sheet",
     "Add a sheet to the active drawing {name?, index?, size?, landscape?, "
     "title_block?}, after the active one unless `index` says where. Its "
     "paper and title block start as the active sheet's; `name` defaults "
     "to the next free \"Sheet n\". It becomes the active sheet. Answers "
     "as set_drawing_sheet: `extent` [width, height] in mm.",
     "index?:int, landscape?:bool, name?:string, size?:string, "
     "title_block?:object",
     remote::NoFlags, remote::Returns<DrawingSheetSet>()},
    {"remove_drawing_sheet",
     "Remove a sheet {sheet} (name or id) and everything on it: its views, "
     "their dimensions and notes, its free notes. The last sheet is "
     "refused. Answers the views that went.",
     "sheet?:int|string", remote::NoFlags,
     remote::Returns<DrawingSheetRemoved>()},
    {"list_drawing_sheets",
     "The active drawing's sheets in order: id, name, paper, which is "
     "active, and how many views, dims and notes each holds.",
     "", remote::ReadOnly, remote::Returns<DrawingSheetsAnswer>()},
    {"list_drawings", "List drawing documents.", "", remote::ReadOnly,
     remote::Returns<DrawingListAnswer>()},
    {"set_drawing_view",
     "Edit a view {id, position?, scale?, name?, "
     "show_hidden?, quality?, base_view?, configuration?, rotation_deg?, "
     "sheet?}; folded axes note. `sheet` moves it, and the views folded "
     "from it, to that sheet (a folded view moves with its base). "
     "`rotation_deg` turns the view on the sheet, "
     "counter-clockwise about its own direction (a part modelled along X "
     "drawn upright is its front view at 90). "
     "`configuration` (name or id of the SOURCE part's configurations; 0 = "
     "whatever it has active) draws the part in that variant, so a sheet of "
     "the Flat configuration shows the blank whatever the model tab is on; a "
     "flat blank's bend lines draw as chain lines in a view square onto it. "
     "`quality` picks the projection: \"exact\" (the default — curve HLR, "
     "every curve traced to the 3D edge that made it, which is what a "
     "dimension attaches to) or \"fast\" (polygonal HLR over the shapes' "
     "triangulations: orders of magnitude cheaper, and a LOOK — polylines with "
     "no source refs, so nothing can be dimensioned against them). Exact is "
     "never silently swapped for fast when it is slow; ask for it. An "
     "exact costs what the SURFACES cost, not the part count: 16 bored "
     "boxes are 3.1 ms a view, one 4-turn helical spring is 6.4 s. "
     "`hidden` leaves occurrences OFF this view, by id or name, refused if the "
     "name is not in the source; on a PART view it leaves bodies off, by body "
     "name or the id of the feature that created one (the ground under a "
     "house), stored as feature ids. It is a per-SHEET choice, not a model "
     "change. "
     "When this call projects (the auto-placed form), it returns `cost_ms` "
     "and `by_occurrence` — which occupants carried it — plus a `warnings` "
     "line when one of them carried most of a slow view, so the name to put "
     "in `hidden` arrives with the bill rather than after a bisect. "
     "Exact HLR is priced by surface complexity, so one swept part can "
     "dominate a sheet: the single-cylinder engine is 47 s a view and 0.0 s "
     "with its two valve springs left off, while the other seventeen bodies "
     "still draw exactly. "
     "`section: {point: [x, y, z] world mm, label?}` makes it a SECTION "
     "view: cut by the plane through `point` square to the view's direction, "
     "what is nearer the reader taken away, the cut faces hatched, captioned "
     "SECTION A-A, and drawn as a lettered cutting-plane line on every other "
     "view of the source that sees the plane edge-on; `section: null` makes "
     "it a plain view again. `exploded_view` (name or id of one of the "
     "SOURCE assembly's exploded views; 0 or null = as assembled) draws "
     "every occurrence moved by its step at full factor, whatever the model "
     "tab's explode slider says; refused on a part. An edge the plane made is "
     "named by the face it "
     "was cut from (list_drawing_geometry's sil_face ref). A detail view "
     "takes `detail: {view?, center?, radius_mm?, label?}`, keeping what it "
     "does not name. Every view is then assembled again from its kept "
     "projection; only a change the projection reads (orientation, section, "
     "hidden, configuration, exploded_view, quality, show_hidden) projects -- "
     "off the frame "
     "on a windowed instance, the call waiting for it (see update_drawing).",
     "base_view?:int, configuration?:int|string|null, detail?:object, "
     "exploded_view?:int|string|null, hidden?:any[], name?:string, "
     "position?:number[2], position_expr?:any[], quality?:string, "
     "rotation_deg?:number, rotation_deg_expr?:string, scale?:number, "
     "scale_expr?:string, section?:object|null, sheet?:int|string, "
     "id:int, show_hidden?:bool",
     remote::NoFlags, remote::Returns<DrawingViewSet>()},
    {"check_drawing",
     "Validate sheet layout: views vs border/title block, overlaps, dim "
     "placement, dangling/stale {update?}. {drawing?} (name or id) checks "
     "THAT sheet rather than whichever one is active — a report about the "
     "wrong sheet is worse than none. `update` (default true) brings the "
     "views up to date first, waiting for their projection as update_drawing "
     "does; a dimension or note on a view still projecting is `pending`, "
     "never `dangling_dim`.",
     "drawing?:int|string, update?:bool", remote::NoFlags,
     remote::Returns<DrawingCheckAnswer>()},
    {"add_drawing_view",
     "Add an HLR view of a part/assembly {drawing, source, orientation, "
     "scale, position, configuration?, rotation_deg?, sheet?}. `sheet` "
     "(name or id; default the active one) is the sheet it goes on; a "
     "folded view goes on its base's. `rotation_deg` turns "
     "it on the sheet (see set_drawing_view). "
     "`configuration` (name or id of the SOURCE part's configurations; 0 = "
     "whatever it has active) draws the part in that variant, so a sheet of "
     "the Flat configuration shows the blank whatever the model tab is on; a "
     "flat blank's bend lines draw as chain lines in a view square onto it. "
     "Omit BOTH scale and position and it is placed the "
     "way the Add view button places it: fitted to the sheet, clear of the "
     "views already there, and projected (needs_update false). "
     "`quality` picks the projection: \"exact\" (the default — curve HLR, "
     "every curve traced to the 3D edge that made it, which is what a "
     "dimension attaches to) or \"fast\" (polygonal HLR over the shapes' "
     "triangulations: orders of magnitude cheaper, and a LOOK — polylines with "
     "no source refs, so nothing can be dimensioned against them). Exact is "
     "never silently swapped for fast when it is slow; ask for it. An "
     "exact costs what the SURFACES cost, not the part count: 16 bored "
     "boxes are 3.1 ms a view, one 4-turn helical spring is 6.4 s. "
     "`hidden` leaves occurrences OFF this view, by id or name, refused if the "
     "name is not in the source; on a PART view it leaves bodies off, by body "
     "name or the id of the feature that created one (the ground under a "
     "house), stored as feature ids. It is a per-SHEET choice, not a model "
     "change. "
     "Every answer carries the view's `scale` and `position` (fitted, when it "
     "is placed). "
     "When this call projects (the auto-placed form), it returns `cost_ms` "
     "and `by_occurrence` — which occupants carried it — plus a `warnings` "
     "line when one of them carried most of a slow view, so the name to put "
     "in `hidden` arrives with the bill rather than after a bisect. "
     "Exact HLR is priced by surface complexity, so one swept part can "
     "dominate a sheet: the single-cylinder engine is 47 s a view and 0.0 s "
     "with its two valve springs left off, while the other seventeen bodies "
     "still draw exactly. `exploded_view` draws one of an assembly's "
     "exploded views (see set_drawing_view). `section: {point: [x, y, z] world "
     "mm, label?}` "
     "makes it a section view (see set_drawing_view). "
     "`detail: {view, center: [x, y, z] world mm, radius_mm, label?}` makes "
     "it a DETAIL of another view: that view's projection (its source, "
     "orientation, turn, section and hidden occurrences or bodies, followed "
     "when they change) inside the circle, at this view's `scale` (required) "
     "with the circle's centre at `position` (required); the parent draws "
     "the circle "
     "lettered and the detail is captioned DETAIL B (5:1). `source` and the "
     "projection's own parameters are then the parent's and are refused "
     "here; `label` defaults to the sheet's next free view letter. An "
     "auto-placed view's projection runs off the frame on a windowed "
     "instance, the call waiting for it (see update_drawing)."
     " `dry_run: true` answers what the call would "
     "(docs/drawings/README.md#dry-runs) plus `issues`, the rows check_drawing "
     "would gain because of it, and adds nothing: no undo step, the sheet as "
     "it was.",
     "base_view?:int, configuration?:int|string|null, detail?:object, "
     "exploded_view?:int|string|null, hidden?:any[], name?:string, "
     "position?:number[2], position_expr?:any[], quality?:string, "
     "rotation_deg?:number, rotation_deg_expr?:string, scale?:number, "
     "scale_expr?:string, section?:object|null, sheet?:int|string, "
     "drawing?:int|string, dry_run?:bool, orientation?:string, "
     "source?:string",
     remote::NoFlags, remote::Returns<DrawingViewAdded>()},
    {"remove_drawing_view",
     "Remove a view by id (and its dimensions and saved projection). Nothing "
     "projects; it waits for a projection in flight to land first.",
     "id:int", remote::NoFlags, remote::Returns<ProjectEdit>()},
    {"list_drawing_views",
     "List views with placement and scale, each with what its projection "
     "COST: `cost.by_occurrence` names the occupants that carried it, "
     "dearest first, in the ids `hidden` accepts. Shares OVERLAP and are not "
     "normalised — a pair's time counts for both of its members, because "
     "leaving out either avoids it. A cached re-projection reports zero, "
     "which is what it spent.",
     "", remote::ReadOnly, remote::Returns<DrawingViewsAnswer>()},
    {"update_drawing",
     "Re-project all views from current geometry. {drawing?} names the sheet. "
     "`budget_s` bounds the WHOLE "
     "update: a view still running when it is gone stops, keeps its previous "
     "curves and reports that it ran out, so a slow sheet costs what you said "
     "instead of blocking the server for as long as it takes. Exact HLR is "
     "priced by SURFACE complexity, not part count — 16 bored boxes are "
     "3.1 ms a view and one 4-turn helical spring is 6.4 s — so a view's "
     "`quality: \"fast\"` is the other lever. Omit for no budget. A view "
     "that took over a second and was mostly ONE occupant says so in its "
     "`warnings`, naming it: on a 35-part speaker, one imported driver was "
     "87% of an 16.8 s view. "
     "Each view keeps its projection and saves it with the drawing "
     "(docs/drawings/README.md#saved-projections): a view whose inputs "
     "hash as they did is installed with no HLR, and one only moved on the "
     "sheet is assembled again; only the rest project."
     " The call waits for its projection "
     "without holding the frame: it projects on a `drawing` job "
     "(background_jobs) and the answer comes when the views land; "
     "cancel_background_job {kind: \"drawing\"} refuses it."
     " `async: true` answers at once with the views as they are (each "
     "projecting one marked `projecting`) and `job_id`, for a client that "
     "would rather poll background_jobs.",
     "async?:bool, budget_s?:number, drawing?:int|string", remote::NoFlags,
     remote::Returns<DrawingUpdated>()},
    {"list_drawing_geometry",
     "Projected 2D curves of a view (for picking/dimensioning): `center`, "
     "`radius`, `p1`/`p2` in the view plane, mm at model scale.",
     "view:int", remote::ReadOnly, remote::Returns<DrawingGeometryAnswer>()},
    {"add_drawing_dim",
     "Add a driven dimension between picked view geometry {view, kind, refs: "
     "[{edge | sil_face: {feature_id, element}, end?: 1 | 2, extreme?, "
     "occurrence?}]}. "
     "Each ref is a curve list_drawing_geometry gives (a silhouette as "
     "`sil_face`); `end` 1 is its first point (p1), 2 its last (p2), and "
     "without one a circle means its centre and anything else its midpoint. "
     "`extreme` (left | right | top | bottom, on the sheet) is instead the "
     "curve's point furthest that way -- the top of a curved outline, which "
     "is neither end (the curve's `bbox` in list_drawing_geometry says "
     "where). "
     "`offset` is the "
     "label's placement in SHEET millimetres from the measured geometry (not "
     "model mm — the view's scale sits between them); omit it and it is "
     "auto-placed clear of the views and the title block."
     " `dry_run: true` answers what the call would "
     "(docs/drawings/README.md#dry-runs) plus `issues`, the rows check_drawing "
     "would gain because of it, and adds nothing: no undo step, the sheet as "
     "it was.",
     "dry_run?:bool, kind?:string, offset?:number[2], refs:object[], "
     "view:int",
     remote::NoFlags, remote::Returns<DrawingDimAdded>()},
    {"remove_drawing_dim", "Remove a dimension by id.", "id:int",
     remote::NoFlags, remote::Returns<ProjectEdit>()},
    {"list_drawing_dims", "List dimensions with values.", "", remote::ReadOnly,
     remote::Returns<DrawingDimsAnswer>()},
    {"add_harness_view",
     "Add a flattened HARNESS view (docs/drawings/README.md#harness-views): "
     "route `route` (id or name) of assembly `source` (name or id; omitted, "
     "the project's one assembly with that route) laid out flat at TRUE "
     "length from `root` (a node name or id: one of the route's ends), each "
     "branch straight, the branches fanned at their breakouts so none cross, "
     "every segment's length, each branch's name and bundle, every "
     "connector's and breakout's name drawn on it; for a loom (`tables`, "
     "default true) its wire table on the title block and its spool and "
     "sleeve summary beside it, as `wires` and `spools` table notes. "
     "`scale` (drawing:model) omitted: the largest standard scale at which "
     "the drawing, its words included, fits the sheet left of the tables; "
     "`position` (sheet mm, where the root lands) omitted: centred there. "
     "Drawn from the route's solve, so it needs no projection and follows "
     "the route. One undo step. Refused, changing nothing: a rigid route (a "
     "hard line's drawing is its bend table), a root that is not an end "
     "(naming the ends), a wire table taller than the sheet holds (naming "
     "the sheet size that does). Answers the view's id, its `scale`, "
     "`position`, `bbox` and the table notes' ids.",
     "drawing?:int|string, source?:int|string, route:int|string, "
     "root:int|string, scale?:number>0, position?:number[2], tables?:bool, "
     "name?:string",
     remote::NoFlags, remote::Returns<DrawingHarnessAnswer>()},
    {"export_drawing",
     "Export the drawing to SVG, PDF or DXF by extension {path, sheet?}. A "
     "PDF holds every sheet, a page each; an SVG or a DXF is one sheet a "
     "file -- `path` itself for a one-sheet drawing or with `sheet` (name or "
     "id), else <stem>-<n>.<ext> per sheet, listed in `files`. A DXF is "
     "R2000, sheet mm, layers by kind, dimensions exploded "
     "(docs/drawings/README.md#dxf). The views are "
     "brought up to date first: a stale or half-projected sheet is never "
     "written."
     " The call waits for its projection "
     "without holding the frame: it projects on a `drawing` job "
     "(background_jobs) and the answer comes when the views land; "
     "cancel_background_job {kind: \"drawing\"} refuses it.",
     "path:string, sheet?:int|string", remote::NotInBatch,
     remote::Returns<DrawingExported>()},
    {"add_drawing_note",
     "Add a text note ({{expression}} resolves project variables, or "
     "source-part variables with view) {text, position: [x,y] sheet mm, view?, "
     "ref?, style?, table?} — ref draws a leader from that geometry (needs "
     "view); it is an add_drawing_dim ref ({edge | sil_face: {feature_id, "
     "element}, occurrence?, end? | extreme?}) or the short {feature_id, "
     "element} for an edge. The annotation class no dimension kind covers. "
     "`style`: \"text\" (default), \"balloon\" (the text in a circle, a dot "
     "on the part; with no text on an assembly view, the item number of the "
     "ref's occurrence in that view's parts list) or \"datum\" (a datum "
     "feature symbol: the letter in a box, a filled triangle on the ref). "
     "`table: \"bends\"` makes it a bend table of `view`'s part instead: one "
     "row per bend (direction, angle, radius, K, allowance), regenerated "
     "from the part every time, with `text` as its optional caption. "
     "`table: \"bom\"` makes it the parts list of `view`'s assembly: item, "
     "quantity, part, kind (made, printed, bought), material grade and unit "
     "mass of every part the view draws (its `hidden` occurrences left out), "
     "numbered as its balloons are, ruled, its bottom-right corner at "
     "`position`. `table: \"wires\"` and `\"spools\"` are a HARNESS "
     "view's loom (add_harness_view adds both): its wire table (wire, from, "
     "to, gauge, colour, cut length, part number) and its spool and sleeve "
     "summary, read from the route's solve each time. A datum's text is its "
     "letter: one capital, not I, O or Q, "
     "once per sheet. `style: \"fcf\"` is a feature control frame (ISO 1101): "
     "`fcf: {symbol, tolerance_mm, diameter?: bool (a Ø zone), modifier?: "
     "\"mmc\" | \"lmc\", datums?: [\"A\", \"B\"] primary first}`, symbol one "
     "of straightness, flatness, circularity, cylindricity, profile_line, "
     "profile_surface, parallelism, perpendicularity, angularity, position, "
     "coaxiality, symmetry, circular_runout, total_runout. A form tolerance "
     "takes no datum; orientation, coaxiality, symmetry and runout need one; "
     "a Ø or modifier the symbol cannot carry is refused. Each datum it names "
     "must be a `datum` note on this sheet. It stands at `position` with a "
     "leader to `ref`, or with `dim` (a dimension id) stacked with that "
     "dimension's value (under a callout's, over a linear one's) with no "
     "leader and `position` ignored. `gdt` (a datum feature's or "
     "geometric tolerance's id, list_tolerances) on a datum or fcf note on a "
     "view of a part draws the PART's letter or frame instead of its own "
     "`text`/`fcf` (refused beside a different `text` or any `fcf`), read "
     "again whenever the note is drawn, so a zone edited on the part redraws "
     "it (docs/drawings/README.md#a-note-on-a-model-frame)."
     " `dry_run: true` answers what the call would "
     "(docs/drawings/README.md#dry-runs) plus `issues`, the rows check_drawing "
     "would gain because of it, and adds nothing: no undo step, the sheet as "
     "it was.",
     "dim?:int, dry_run?:bool, fcf?:object, gdt?:int, position?:number[2], "
     "ref?:object, sheet?:int|string, style?:string, table?:string, "
     "text?:string, view?:int",
     remote::NoFlags, remote::Returns<DrawingNoteAdded>()},
    {"layout_balloons",
     "Balloon every row of the sheet's parts list round the given views "
     "{views: [ids]} (docs/drawings/README.md#balloon-layout): each row on "
     "the view that draws the most of it, its leader ending on a visible "
     "edge of the part clear of its neighbours' lines, the balloons on a "
     "ring round that view clear of the other views, the title block, "
     "tables, labels and each other, matched to their parts in the order "
     "they go round the view and untangled so no two leaders cross. The "
     "balloons already on those views are replaced, so run it again after "
     "the model moves. One undo step. Needs an assembly view (a parts list "
     "note numbers them when there is one). The views are brought up to "
     "date first, waiting for their projection as update_drawing does.",
     "views?:int[]", remote::NoFlags, remote::Returns<DrawingBalloonsAnswer>()},
    {"layout_weld_notes",
     "A weld note (ISO 2553 symbol) for every weld joint of the views' "
     "assembly {views: [ids]} (docs/drawings/README.md#weld-notes): each on "
     "the view that draws the most of the weld's toe line -- an edge of one "
     "side's part lying on the other side's face -- its arrow on that edge, "
     "the notes on a ring round the view as balloons are. What a note says "
     "(the weld's form, its throat `a`, its length, one side or both) is "
     "read from the joint mate whenever it is drawn (set_mate {joint: "
     "{weld}}). Every weld of the tree is noted -- the assembly's own and "
     "each placed sub-assembly's, once per placement -- and `joint` names "
     "it by PATH: the placement ids down to the document that holds it, "
     "then the mate's id ([id] for the assembly's own). The weld "
     "notes already on those views are replaced; a joint a view hides "
     "(set_weld_note shown: false) is left off. One undo step; the views "
     "are brought up to date first.",
     "views?:int[]", remote::NoFlags,
     remote::Returns<DrawingWeldLayoutAnswer>()},
    {"set_weld_note",
     "Hide or show one joint's weld note on a view {view, joint, shown} "
     "(docs/drawings/README.md#weld-notes); `joint` is the joint mate's id, "
     "or its path [placement ids..., mate id] for one inside a placed "
     "sub-assembly, as layout_weld_notes answers it. shown false removes it "
     "and the "
     "view keeps it off (a later layout_weld_notes leaves it out); shown "
     "true places it as the layout would. Refused when the joint is not a "
     "weld of the view's assembly, or, shown, when the view draws none of "
     "its toe line. One undo step.",
     "joint?:int|int[], shown?:bool, view?:int", remote::NoFlags,
     remote::Returns<DrawingWeldNoteAnswer>()},
    {"remove_drawing_note",
     "Remove a note by id. A datum a feature control frame names is refused, "
     "naming the frame: remove or change the frame first.",
     "id:int", remote::NoFlags, remote::Returns<ProjectEdit>()},
    {"list_drawing_notes", "List notes with leader state and table kind.", "",
     remote::ReadOnly, remote::Returns<DrawingNotesAnswer>()},
};
std::span<const MethodDoc> DrawingMethodDocs() { return DrawingMethods; }

namespace {

// Parse a sheet-size string, throwing the accepted list on failure (the
// silent A3-stays-A4 bug class). Case handled by SheetSizeFromString.
SheetSize ParseSheetSizeOrThrow(const std::string& s) {
  SheetSize size;
  if (!SheetSizeFromString(s, size))
    throw std::runtime_error("unknown sheet size '" + s +
                             "' (expected one of: a4, a3, a2, a1, a0, "
                             "letter)");
  return size;
}

// A `sheet` naming one of the drawing's sheets, by name or id; anything
// else is refused naming the sheets there are.
uint64_t SheetParam(const DrawingDocument& dwg, const json& v) {
  const Sheet* s = nullptr;
  if (v.is_string())
    s = dwg.SheetNamed(v.get<std::string>());
  else if (v.is_number_unsigned() ||
           (v.is_number_integer() && v.get<int64_t>() > 0))
    s = dwg.FindSheet(v.get<uint64_t>());
  if (!s)
    throw std::runtime_error("no sheet " + v.dump() +
                             " in this drawing; a sheet is named by its name "
                             "or id (its sheets: " +
                             dwg.SheetList() + ")");
  return s->id;
}

// A `sheet` parameter that is not an object dies deep in nlohmann as a raw
// type_error — `{"sheet": "A4"}` was the first thing an agent tried. Refuse
// naming the accepted shape, BEFORE any tab exists to half-configure.
void RequireSheetObject(const json& sj) {
  if (!sj.is_object())
    throw std::runtime_error(
        "sheet is an object: {size: a4|a3|a2|a1|a0|letter, landscape?: "
        "bool, title_block?: {project, document, author, date, notes, "
        "material, scale}} — for just a size, pass {\"size\": \"a4\"}");
  static const char* kTitleKeys =
      "{project?, document?, author?, date?, notes?, material?, scale?}";
  if (sj.contains("title_block")) {
    const json& tb = sj.at("title_block");
    if (!tb.is_object())
      throw std::runtime_error(
          std::string("title_block is an object of strings: ") + kTitleKeys);
    // A misspelt row is refused, not dropped: `materal` would leave the
    // block saying ALUMINUM where the shop needed the grade.
    for (const auto& [key, value] : tb.items()) {
      const std::string_view k = key;
      if (k != "project" && k != "document" && k != "author" && k != "date" &&
          k != "notes" && k != "material" && k != "scale")
        throw std::runtime_error("title_block has no row '" + key +
                                 "'; it takes " + kTitleKeys);
    }
  }
}

// Apply a create_drawing/set_drawing_sheet `sheet` JSON block. The shape
// (RequireSheetObject) and the size string (ParseSheetSizeOrThrow) must
// already be validated so this never half-applies.
void ApplySheetJson(Sheet& sheet, const json& sj) {
  if (sj.contains("size"))
    sheet.size = ParseSheetSizeOrThrow(sj.at("size").get<std::string>());
  sheet.landscape = sj.value("landscape", sheet.landscape);
  if (sj.contains("title_block")) {
    const json& tb = sj.at("title_block");
    sheet.titleBlock.project = tb.value("project", sheet.titleBlock.project);
    sheet.titleBlock.document = tb.value("document", sheet.titleBlock.document);
    sheet.titleBlock.author = tb.value("author", sheet.titleBlock.author);
    sheet.titleBlock.date = tb.value("date", sheet.titleBlock.date);
    sheet.titleBlock.notes = tb.value("notes", sheet.titleBlock.notes);
    sheet.titleBlock.material = tb.value("material", sheet.titleBlock.material);
    sheet.titleBlock.scale = tb.value("scale", sheet.titleBlock.scale);
  }
}

// One projected-geometry ref, the add_drawing_dim shape: {edge | sil_face:
// {feature_id, element}, occurrence?, end? | extreme?}.
ProjRef ParseProjRef(const json& rj, uint64_t viewId) {
  if (!rj.is_object())
    throw std::runtime_error("a ref is {edge | sil_face: {feature_id, "
                             "element}, occurrence?, end? | extreme?}");
  ProjRef r;
  r.viewId = viewId;
  r.end = rj.value("end", 0);
  r.extreme = rj.value("extreme", std::string{});
  if (!IsProjRefExtreme(r.extreme))
    throw std::runtime_error("extreme is left, right, top or bottom (the "
                             "sheet's sides) -- got '" +
                             r.extreme + "'");
  if (!r.extreme.empty() && r.end != 0)
    throw std::runtime_error(
        "a ref takes `end` or `extreme`, not both: one names a point");
  if (r.end < 0 || r.end > 2)
    throw std::runtime_error(
        "end is 1 (the curve's first point, p1) or 2 (its last, p2); "
        "leave it out for the whole curve -- got " +
        std::to_string(r.end));
  r.occurrenceId = rj.value("occurrence", uint64_t{0});
  if (rj.contains("edge"))
    r.edge = ElementRef{rj.at("edge").value("feature_id", uint64_t{0}),
                        rj.at("edge").value("element", std::string{})};
  if (rj.contains("sil_face"))
    r.silFace = ElementRef{rj.at("sil_face").value("feature_id", uint64_t{0}),
                           rj.at("sil_face").value("element", std::string{})};
  return r;
}

// A view's `section`: {point: [x, y, z] world mm, label?}; null = none.
SectionSpec ParseSection(const json& sj) {
  SectionSpec s;
  if (sj.is_null())
    return s;
  const json* point =
      sj.is_object() && sj.contains("point") ? &sj.at("point") : nullptr;
  if (point == nullptr || !point->is_array() || point->size() != 3 ||
      !point->at(0).is_number() || !point->at(1).is_number() ||
      !point->at(2).is_number())
    throw std::runtime_error(
        "section is {point: [x, y, z] (world mm, a point the cutting plane "
        "passes through; the plane is square to the view's direction), "
        "label?: \"A\"}, or null for no section");
  s.on = true;
  s.point = {point->at(0).get<double>(), point->at(1).get<double>(),
             point->at(2).get<double>()};
  s.label = sj.value("label", std::string{});
  return s;
}

// A view's `detail`: {view, center: [x, y, z] world mm, radius_mm, label?}.
DetailSpec ParseDetail(ui::AppState& state, const json& dj) {
  const auto shape = [] {
    return std::runtime_error(
        "detail is {view: the id of the view it details, center: [x, y, z] "
        "(world mm, the source's frame), radius_mm: the circle's radius in "
        "model mm, label?: \"B\"}");
  };
  if (!dj.is_object() || !dj.contains("view") || !dj.contains("center") ||
      !dj.contains("radius_mm"))
    throw shape();
  const json& c = dj.at("center");
  if (!c.is_array() || c.size() != 3 || !c.at(0).is_number() ||
      !c.at(1).is_number() || !c.at(2).is_number() ||
      !dj.at("radius_mm").is_number() || !dj.at("view").is_number_unsigned())
    throw shape();
  DetailSpec d;
  d.on = true;
  d.parentViewId = dj.at("view").get<uint64_t>();
  d.center = {c.at(0).get<double>(), c.at(1).get<double>(),
              c.at(2).get<double>()};
  d.radius = dj.at("radius_mm").get<double>();
  d.label = dj.value("label", std::string{});
  if (d.label.empty())
    d.label = ui::NextViewLetter(state);
  // The GUI's detail session asks the same question.
  if (const std::string why = ui::WhyDetailRefused(state, d); !why.empty())
    throw std::runtime_error(why);
  return d;
}

// A note's `fcf`: {symbol, tolerance_mm, diameter?, modifier?, datums?}.
FeatureControlFrame ParseFcf(const json& fj) {
  if (!fj.is_object() || !fj.contains("symbol") || !fj.contains("tolerance_mm"))
    throw std::runtime_error(
        "fcf is {symbol, tolerance_mm, diameter?: bool, modifier?: \"mmc\" | "
        "\"lmc\", datums?: [\"A\", ...]}");
  FeatureControlFrame f;
  const std::string symbol = fj.at("symbol").get<std::string>();
  if (!GeoSymbolFromString(symbol, f.symbol))
    throw std::runtime_error(UnknownGeoSymbol(symbol));
  if (!fj.at("tolerance_mm").is_number())
    throw std::runtime_error("fcf.tolerance_mm is the zone in model mm");
  f.tolerance = fj.at("tolerance_mm").get<double>();
  f.diameterZone = fj.value("diameter", false);
  const std::string modifier = fj.value("modifier", std::string("none"));
  if (!MaterialModifierFromString(modifier, f.modifier))
    throw std::runtime_error(UnknownMaterialModifier(modifier));
  if (fj.contains("datums")) {
    if (!fj.at("datums").is_array())
      throw std::runtime_error("fcf.datums is an array of letters, primary "
                               "first: [\"A\", \"B\"]");
    for (const json& d : fj.at("datums"))
      f.datums.push_back(d.get<std::string>());
  }
  if (const std::string why = ValidateFcf(f); !why.empty())
    throw std::runtime_error(why);
  return f;
}

DrawingFcf DrawingFcfOf(const FeatureControlFrame& f) {
  DrawingFcf out;
  out.symbol = GeoSymbolToString(f.symbol);
  out.tolerance_mm = f.tolerance.value;
  out.diameter = f.diameterZone;
  out.modifier = MaterialModifierToString(f.modifier);
  out.datums = f.datums;
  if (!f.tolerance.expr.empty())
    out.tolerance_mm_expr = f.tolerance.expr;
  return out;
}

// The layout report shared by check_drawing and export_drawing: resolve
// every dim, compute per-view staleness, run the validator. Reads only
// derived state (plus the document) — never mutates or snapshots.
std::vector<DrawingIssueRow> DrawingIssuesOf(ui::AppState& state) {
  std::vector<drawing::ResolvedDim> dims;
  for (const DrawingDim& dim : state.drawing->GetDims())
    dims.push_back(ui::ResolveDrawingDim(state, dim));
  std::map<uint64_t, bool> stale;
  for (const DrawingView& view : state.drawing->GetViews()) {
    const auto it = state.drawingRenders.find(view.id);
    stale[view.id] = it != state.drawingRenders.end() &&
                     ui::DrawingSourceVersion(state, view.sourceDocId) !=
                         it->second.solvedSourceVersion;
  }
  std::vector<drawing::ResolvedNote> notes;
  for (const auto& note : state.drawing->GetNotes())
    notes.push_back(ui::ResolveDrawingNote(state, note));
  std::vector<DrawingIssueRow> arr;
  for (const drawing::DrawingIssue& i : drawing::ValidateDrawing(
           *state.drawing, state.drawingRenders, dims, stale, notes)) {
    DrawingIssueRow ij;
    ij.kind = i.kind;
    ij.detail = i.detail;
    // On a view still projecting, a dimension with nothing to stand on yet
    // is PENDING, not dangling, and the view is not unprojected: it is on
    // its way (docs/drawings/README.md#projection-off-the-frame).
    uint64_t onView = i.viewId;
    if (onView == 0 && i.dimId != 0)
      if (const DrawingDim* d = state.drawing->FindDim(i.dimId))
        onView = d->viewId;
    if (onView == 0 && i.noteId != 0)
      for (const DrawingNote& n : state.drawing->GetNotes())
        if (n.id == i.noteId)
          onView = n.viewId;
    if (onView != 0 && ui::DrawingViewProjecting(state, onView) &&
        (i.kind == "dangling_dim" || i.kind == "unprojected_view" ||
         i.kind == "stale_view")) {
      ij.kind = "pending";
      ij.detail = "view " + std::to_string(onView) +
                  " is still projecting; this is checked once it lands";
    }
    if (i.viewId)
      ij.view = i.viewId;
    if (i.otherViewId)
      ij.other_view = i.otherViewId;
    if (i.noteId)
      ij.note = i.noteId;
    if (i.dimId)
      ij.dim = i.dimId;
    ij.sheet = i.sheetId;
    arr.push_back(std::move(ij));
  }
  return arr;
}

// The same rows as JSON, for the answers that are not structs yet
// (export_drawing, a dry run's `issues`).
json DrawingIssuesJson(ui::AppState& state) {
  return result::Encode(DrawingIssuesOf(state));
}

} // namespace

namespace {

// "exact" or "fast", REFUSED by name otherwise. A quality nobody recognises
// silently becoming "exact" is the substitution this project does not make —
// a sheet asked for fast and given exact takes a minute and a half a view and
// looks like a hang, and one asked for exact and given fast is a look
// presented as a deliverable.
// What a view leaves off, by id or by name, refused when the name is not in
// the source -- a silent miss would draw the spring you meant to drop and
// cost a minute a view to find out. An assembly source names occurrences; a
// part source names its bodies, by name or by the feature that created one,
// and stores the feature ids
// (docs/drawings/README.md#leaving-bodies-off-a-view).
std::vector<uint64_t> ParseHidden(ui::AppState& state, const DrawingView& view,
                                  const nlohmann::json& j) {
  std::vector<uint64_t> out;
  if (!j.is_array())
    throw std::runtime_error("`hidden` is an array of occurrence ids or names "
                             "(an assembly view), or of body names or "
                             "feature ids (a part view)");
  if (const Document* part =
          ui::DrawingSourceDocument(state, view.sourceDocId)) {
    if (j.empty())
      return out;
    // The configured copy when the view draws one: a body that exists only
    // in that configuration is still a body of this sheet.
    std::string err;
    const Document* drawn = ui::DrawingViewDocument(state, view, &err);
    const std::set<uint64_t> ids =
        ResolvePartBodies(drawn ? *drawn : *part, j, "hidden");
    return {ids.begin(), ids.end()};
  }
  const AssemblyDocument* asmDoc = nullptr;
  for (const ui::PartSlot& slot : state.parts)
    if (slot.id == view.sourceDocId && slot.kind == ui::DocKind::Assembly)
      asmDoc = slot.assembly ? slot.assembly.get() : state.assembly.get();
  for (const auto& e : j) {
    if (e.is_number_unsigned()) {
      out.push_back(e.get<uint64_t>());
      continue;
    }
    const std::string name = e.get<std::string>();
    std::vector<uint64_t> hits;
    std::vector<std::string> known;
    if (asmDoc != nullptr)
      for (const Occurrence& o : asmDoc->GetOccurrences()) {
        known.push_back(o.name);
        if (o.name == name)
          hits.push_back(o.id);
      }
    if (hits.empty())
      throw std::runtime_error("no occurrence '" + name +
                               "' in this view's source — " + KnownList(known));
    // A part placed twice answers to one name, and picking the first would
    // drop one spring and leave the other on the sheet — at a minute a view,
    // you find out slowly. Same rule as the fastener picks: say which.
    if (hits.size() > 1) {
      std::string ids;
      for (size_t k = 0; k < hits.size(); k++)
        ids += (k ? ", " : "") + std::to_string(hits[k]);
      throw std::runtime_error("'" + name + "' is " +
                               std::to_string(hits.size()) +
                               " occurrences in this view's source (" + ids +
                               ") — say which by id, or list them all");
    }
    out.push_back(hits.front());
  }
  return out;
}

// A view's `configuration`: a configuration of the SOURCE part, by name or
// id; 0 or null is the part's active one. Refused for an assembly source, and
// for a name the part does not have — naming the ones it does, since a
// misspelt "Flat" would otherwise draw the folded part and look right.
uint64_t ParseViewConfiguration(ui::AppState& state, const DrawingView& view,
                                const nlohmann::json& j) {
  if (j.is_null() || (j.is_number_unsigned() && j.get<uint64_t>() == 0))
    return 0;
  if (!j.is_string() && !j.is_number_unsigned())
    throw std::runtime_error(
        "`configuration` is a configuration name or id of the source part");
  const Document* doc = ui::DrawingSourceDocument(state, view.sourceDocId);
  if (doc == nullptr)
    throw std::runtime_error(
        "`configuration` applies to a view of a part; this view's source is "
        "an assembly");
  if (j.is_string())
    if (const Configuration* c = UniqueNamed(
            doc->GetConfigurations(), j.get<std::string>(), "configuration",
            [](const Configuration& x) -> const std::string& { return x.name; },
            [](const Configuration& x) { return x.id; }))
      return c->id;
  std::vector<std::string> known;
  for (const Configuration& c : doc->GetConfigurations()) {
    known.push_back(c.name);
    if (j.is_number_unsigned() && c.id == j.get<uint64_t>())
      return c.id;
  }
  throw std::runtime_error("no configuration " + j.dump() +
                           " in this view's source part — " + KnownList(known));
}

// `exploded_view` (name or id of one of the SOURCE assembly's exploded
// views; 0 or null = as assembled): the view draws it at full factor.
uint64_t ParseExplodedView(ui::AppState& state, const DrawingView& view,
                           const nlohmann::json& j) {
  if (j.is_null() || (j.is_number_unsigned() && j.get<uint64_t>() == 0))
    return 0;
  if (!j.is_string() && !j.is_number_unsigned())
    throw std::runtime_error("`exploded_view` is the name or id of one of "
                             "the source assembly's exploded views");
  const AssemblyDocument* asmDoc = ui::AssemblyDocById(state, view.sourceDocId);
  if (asmDoc == nullptr)
    throw std::runtime_error("`exploded_view` applies to a view of an "
                             "assembly; this view's source is a part");
  if (j.is_string())
    if (const ExplodedView* e = UniqueNamed(
            asmDoc->GetExplodedViews(), j.get<std::string>(), "exploded_view",
            [](const ExplodedView& x) -> const std::string& { return x.name; },
            [](const ExplodedView& x) { return x.id; }))
      return e->id;
  std::vector<std::string> known;
  for (const ExplodedView& e : asmDoc->GetExplodedViews()) {
    known.push_back(e.name);
    if (j.is_number_unsigned() && e.id == j.get<uint64_t>())
      return e.id;
  }
  throw std::runtime_error("no exploded view " + j.dump() +
                           " in this view's source assembly — " +
                           KnownList(known));
}

// Bend lines are drawn, not projected: they carry no source edge, so they are
// counted apart from the visible/hidden edges rather than among them.
int CountBends(const drawing::SheetView& sv) {
  return static_cast<int>(std::count_if(
      sv.curves.begin(), sv.curves.end(), [](const drawing::SheetCurve& c) {
        return c.kind == drawing::CurveKind::Bend;
      }));
}

std::string RequireQuality(const nlohmann::json& j) {
  const std::string q = j.get<std::string>();
  if (q != "exact" && q != "fast")
    throw std::runtime_error(
        "unknown view quality '" + q +
        "' — it is \"exact\" (curve HLR: every curve traced to the 3D edge "
        "that made it, which is what a dimension attaches to) or \"fast\" "
        "(polygonal HLR: orders of magnitude cheaper, polylines, nothing to "
        "dimension against)");
  return q;
}

namespace {

// `drawing` (name or id) switches to that tab first. Every verb that acts on
// A drawing takes it: without one, `check_drawing` judged whichever sheet
// happened to be active, which is how a general arrangement shipped with its
// side view inside its top view while its report said "ok".
void SelectDrawing(ui::AppState& state, const RpcParams& p) {
  if (!p.contains("drawing"))
    return;
  const nlohmann::json& which = p.at("drawing");
  for (size_t i = 0; i < state.parts.size(); i++) {
    const auto& slot = state.parts[i];
    if (slot.kind != ui::DocKind::Drawing)
      continue;
    if (which.is_number() ? slot.id == which.get<uint64_t>()
                          : slot.name == which.get<std::string>()) {
      ui::SetActivePart(state, i);
      return;
    }
  }
  std::string have;
  for (const auto& slot : state.parts)
    if (slot.kind == ui::DocKind::Drawing)
      have += (have.empty() ? "" : ", ") + slot.name;
  throw std::runtime_error("no drawing named " + which.dump() +
                           "; drawings: " + (have.empty() ? "(none)" : have));
}

} // namespace

} // namespace

namespace {
// The view an add_drawing_view (not a detail) asks for, every parameter
// checked: what the handler adds, and what a parked one projects ahead of it
// (ParkDrawingRequest). `autoPlace`: neither a position nor a scale given.
DrawingView AddViewFromParams(ui::AppState& state, const RpcParams& p,
                              bool& autoPlace) {
  // `source` = the source document's NAME (a part or an assembly), resolved
  // to its stable id.
  const std::string sourceName = p.at("source").get<std::string>();
  uint64_t sourceId = 0;
  for (const auto& slot : state.parts) {
    if (slot.name == sourceName && (slot.kind == ui::DocKind::Part ||
                                    slot.kind == ui::DocKind::Assembly)) {
      sourceId = slot.id;
      break;
    }
  }
  if (sourceId == 0)
    throw std::runtime_error("no part or assembly named '" + sourceName + "'");
  DrawingView v;
  v.sourceDocId = sourceId;
  if (p.contains("orientation") &&
      !ViewOrientationFromString(p.at("orientation").get<std::string>(),
                                 v.orientation))
    throw std::runtime_error("unknown orientation '" +
                             p.at("orientation").get<std::string>() + "'");
  // Default the label to the orientation (front/top/iso…) — clearer on the
  // sheet than repeating the source name across every view.
  v.name = p.value("name", std::string(ViewOrientationToString(v.orientation)));
  v.baseViewId = p.value("base_view", uint64_t{0});
  v.rotationDeg = p.value("rotation_deg", 0.0);
  if (p.contains("section"))
    v.section = ParseSection(p.at("section"));
  // Say nothing about size or place and you get what the "Add view" button
  // gives: a standard scale that fits this sheet, and a spot clear of the
  // views already on it. This RPC dropped every view at the sheet centre at
  // 1:1, so three scripted views landed in one pile while three clicked
  // ones laid themselves out — the same action, two behaviours.
  autoPlace = !p.contains("position") && !p.contains("scale");
  v.scale = p.value("scale", 1.0);
  if (p.contains("quality"))
    v.quality = RequireQuality(p.at("quality"));
  if (p.contains("configuration")) {
    v.configuration = ParseViewConfiguration(state, v, p.at("configuration"));
    // Two views of one part at one orientation, both called "top", are two
    // rows nobody can tell apart — the GUI names the configured one after
    // its configuration, and so does this.
    if (!p.contains("name") && v.configuration != 0) {
      const Document* src = ui::DrawingSourceDocument(state, sourceId);
      const Configuration* cfg =
          src ? src->FindConfiguration(v.configuration) : nullptr;
      if (cfg)
        v.name += " (" + cfg->name + ")";
    }
  }
  // After the configuration: a part view's bodies are the configured part's.
  if (p.contains("hidden"))
    v.hidden = ParseHidden(state, v, p.at("hidden"));
  if (p.contains("exploded_view"))
    v.explodedView = ParseExplodedView(state, v, p.at("exploded_view"));
  // The sheet: named, else the active one; a folded view is aligned to its
  // base, so it is on the base's sheet.
  v.sheetId = p.contains("sheet") ? SheetParam(*state.drawing, p.at("sheet"))
                                  : state.drawing->ActiveSheetId();
  if (v.baseViewId != 0)
    if (const DrawingView* base = state.drawing->FindView(v.baseViewId)) {
      if (p.contains("sheet") && v.sheetId != base->sheetId)
        throw std::runtime_error(
            "a view folded from '" + base->name +
            "' is aligned to it, so it goes on its sheet ('" +
            state.drawing->FindSheet(base->sheetId)->name + "')");
      v.sheetId = base->sheetId;
    }
  if (p.contains("position")) {
    const json& pos = p.at("position");
    v.position = {pos.at(0).get<double>(), pos.at(1).get<double>()};
  } else { // default to the sheet centre
    v.position = ChromeOf(*state.drawing->FindSheet(v.sheetId)).extent * 0.5;
  }
  return v;
}

// A set_drawing_view's view: `view` with the parameters applied, every one
// checked first. What the handler stores, and what a parked one projects
// ahead of it (ParkDrawingRequest).
// ---- Numbers that are expressions ----------------------------------------
// (docs/drawings/README.md#numbers-that-are-expressions): a view's scale,
// position, turn, section point and detail circle take `<key>_expr` beside
// them, evaluated over the project's variables when the call arrives
// (remote/ExprArgs.h); the getters answer each text beside its number.
constexpr const char* kDrawingScope = "a drawing reads the project's variables";
const std::vector<std::string> kViewExprKeys = {
    "scale",         "position",      "rotation_deg",
    "section/point", "detail/center", "detail/radius_mm"};

// The call's texts onto the view's slots, where it named them.
void BindView(const ExprArgs& ex, DrawingView& v) {
  drawing::VisitViewExprs(
      v, [&](const ExprSlot& slot) { ex.BindAt(slot.Path(), slot.Expr()); });
}

DrawingView SetViewFromParams(ui::AppState& state, const DrawingView& view,
                              const RpcParams& params) {
  // rpc-params: scale_expr, position_expr, rotation_deg_expr
  const ExprArgs ex(params, kViewExprKeys, state.projectSymbols, kDrawingScope);
  const RpcParams& p = ex.Params();
  if (p.contains("scale") && p.at("scale").get<double>() <= 0.0)
    throw std::runtime_error("scale must be positive");
  if (p.contains("base_view")) {
    const uint64_t baseId = p.at("base_view").get<uint64_t>();
    if (baseId != 0) {
      const DrawingView* base = state.drawing->FindView(baseId);
      if (!base || baseId == view.id)
        throw std::runtime_error("base_view must name another view");
      if (base->baseViewId == view.id)
        throw std::runtime_error(
            "base_view cycle: that view already folds from this one");
    }
  }
  DrawingView v = view;
  if (p.contains("configuration"))
    v.configuration =
        ParseViewConfiguration(state, view, p.at("configuration"));
  if (p.contains("section"))
    v.section = ParseSection(p.at("section"));
  if (p.contains("exploded_view")) {
    if (view.detail.on)
      throw std::runtime_error("a detail draws its parent's projection, so "
                               "`exploded_view` is the parent view's");
    v.explodedView = ParseExplodedView(state, view, p.at("exploded_view"));
  }
  if (p.contains("detail")) {
    if (!view.detail.on)
      throw std::runtime_error("this view is not a detail; add a detail "
                               "view with add_drawing_view {detail}");
    json dj = p.at("detail");
    if (!dj.is_object())
      throw std::runtime_error("detail is {view, center, radius_mm, label?}");
    // An edit keeps what it does not name.
    if (!dj.contains("view"))
      dj["view"] = view.detail.parentViewId;
    if (!dj.contains("center"))
      dj["center"] = {view.detail.center.x, view.detail.center.y,
                      view.detail.center.z};
    if (!dj.contains("radius_mm"))
      dj["radius_mm"] = view.detail.radius;
    if (!dj.contains("label"))
      dj["label"] = view.detail.label;
    v.detail = ParseDetail(state, dj);
    if (v.detail.parentViewId == view.id)
      throw std::runtime_error("a detail cannot be of itself");
  }
  if (p.contains("position")) {
    const json& pos = p.at("position");
    v.position = {pos.at(0).get<double>(), pos.at(1).get<double>()};
  }
  if (p.contains("scale"))
    v.scale = p.at("scale").get<double>();
  if (p.contains("name"))
    v.name = p.at("name").get<std::string>();
  if (p.contains("show_hidden"))
    v.showHidden = p.at("show_hidden").get<bool>();
  if (p.contains("quality"))
    v.quality = RequireQuality(p.at("quality"));
  if (p.contains("hidden"))
    v.hidden = ParseHidden(state, v, p.at("hidden"));
  if (p.contains("base_view"))
    v.baseViewId = p.at("base_view").get<uint64_t>();
  if (p.contains("rotation_deg"))
    v.rotationDeg = p.at("rotation_deg").get<double>();
  BindView(ex, v);
  return v;
}

// What a view's projection cost, by the name a reader can act on. The ids in
// `costBySource` are occurrence ids on an assembly view and body-owning
// feature ids on a part view, which is exactly what `hidden` accepts.
//
// Shares OVERLAP and are not normalised: a pair's cost counts for both of its
// members, because leaving out either one avoids that pair. Normalising them
// into a pie would be a tidier lie.
std::vector<DrawingViewCostShare>
CostBySourceOf(ui::AppState& state, const DrawingView& view,
               const drawing::SheetView& sheet) {
  std::vector<DrawingViewCostShare> arr;
  Document* part = ui::PartDocById(state, view.sourceDocId);
  const AssemblyDocument* asmDoc = ui::AssemblyDocById(state, view.sourceDocId);
  for (const auto& cost : sheet.costBySource) {
    DrawingViewCostShare entry;
    entry.id = cost.sourceId;
    entry.ms = cost.ms;
    if (asmDoc != nullptr) {
      if (const Occurrence* occ = asmDoc->FindById(cost.sourceId))
        entry.name = occ->name;
    } else if (part != nullptr) {
      for (size_t i = 0; i < part->FeatureCount(); i++)
        if (const Feature* f = part->GetFeature(i);
            f && f->GetId() == cost.sourceId)
          entry.name = f->GetName();
    }
    arr.push_back(std::move(entry));
  }
  return arr;
}

// The same, as JSON, for add_drawing_view's answer (not a struct yet).
json CostBySourceJson(ui::AppState& state, const DrawingView& view,
                      const drawing::SheetView& sheet) {
  return result::Encode(CostBySourceOf(state, view, sheet));
}

// "This view took 18 s and one occurrence was 88% of it" — with the name and
// the parameter that acts on it, because a diagnosis nobody can act on is not
// worth printing. Silent on fast views: every sheet would otherwise carry a
// paragraph about a tenth of a second.
std::optional<std::string> SlowViewWarning(ui::AppState& state,
                                           const DrawingView& view,
                                           const drawing::SheetView& sheet) {
  constexpr double kWorthSaying = 1000.0; // ms
  const double total = sheet.updateMs + sheet.hideMs;
  if (total < kWorthSaying || sheet.costBySource.empty())
    return std::nullopt;
  const auto& top = sheet.costBySource.front(); // sorted by cost
  if (top.ms < total * 0.5)
    return std::nullopt; // spread across the model: nothing to single out
  const std::vector<DrawingViewCostShare> named =
      CostBySourceOf(state, view, sheet);
  std::string name = named.empty() || !named.front().name
                         ? std::to_string(top.sourceId)
                         : *named.front().name;
  char buf[256];
  snprintf(buf, sizeof buf,
           "this view cost %.1f s and '%s' accounts for %.0f%% of it — "
           "`hidden` leaves it off this sheet, or `quality: \"fast\"` "
           "projects the whole view polygonally",
           total / 1000.0, name.c_str(), 100.0 * top.ms / total);
  return std::string(buf);
}

// An expression's text on a list_drawing_views row, where WriteSlotText puts
// it in a view's JSON: `<key>_expr` beside the number it drives, a list with
// "" for the literal entries when the number is a list.
void ViewSlotText(DrawingViewRow& row, const ExprSlot& slot) {
  if (!slot.Bound())
    return;
  const std::string& path = slot.Path();
  const auto entry = [&](std::optional<std::vector<std::string>>& texts,
                         size_t n, char k) {
    if (!texts)
      texts.emplace(n);
    texts->at(static_cast<size_t>(k - '0')) = slot.Expr();
  };
  if (path == "scale")
    row.scale_expr = slot.Expr();
  else if (path.starts_with("position/") && path.size() == 10)
    entry(row.position_expr, 2, path.back());
  else if (path == "rotation_deg" && row.rotation_deg)
    row.rotation_deg_expr = slot.Expr();
  else if (path.starts_with("section/point/") && row.section)
    entry(row.section->point_expr, 3, path.back());
  else if (path.starts_with("detail/center/") && row.detail)
    entry(row.detail->center_expr, 3, path.back());
  else if (path == "detail/radius_mm" && row.detail)
    row.detail->radius_mm_expr = slot.Expr();
}

// One list_drawing_views row: the view, its projection's state and what the
// projection cost.
DrawingViewRow DrawingViewRowOf(ui::AppState& state, const DrawingView& view) {
  DrawingViewRow vj;
  vj.id = view.id;
  vj.name = view.name;
  vj.sheet = view.sheetId;
  vj.source_id = view.sourceDocId;
  vj.orientation = ViewOrientationToString(view.orientation);
  vj.scale = view.scale.value;
  vj.base_view = view.baseViewId;
  vj.position = {view.position.x, view.position.y};
  vj.show_hidden = view.showHidden;
  vj.quality = view.quality;
  vj.hidden = view.hidden;
  vj.configuration = view.configuration;
  if (view.explodedView != 0)
    vj.exploded_view = view.explodedView;
  if (view.harness.on)
    vj.harness = DrawingViewHarness{view.harness.route, view.harness.root};
  if (view.section.on) {
    DrawingViewSection section;
    section.point = Xyz(view.section.point);
    section.label = view.section.label;
    vj.section = section;
  }
  if (view.detail.on) {
    DrawingViewDetail detail;
    detail.view = view.detail.parentViewId;
    detail.center = Xyz(view.detail.center);
    detail.radius_mm = view.detail.radius.value;
    detail.label = view.detail.label;
    vj.detail = detail;
  }
  if (view.rotationDeg != 0.0 || view.rotationDeg.Bound())
    vj.rotation_deg = view.rotationDeg.value;
  drawing::VisitViewExprs(
      const_cast<DrawingView&>(view),
      [&](const ExprSlot& slot) { ViewSlotText(vj, slot); });
  const auto it = state.drawingRenders.find(view.id);
  if (it == state.drawingRenders.end()) {
    vj.curves = 0;
    vj.has_geometry = false;
    vj.stale = true; // never projected
    return vj;       // bbox null
  }
  const drawing::SheetView& sv = it->second;
  vj.curves = sv.curves.size();
  vj.bend_lines = CountBends(sv);
  vj.has_geometry = sv.hasGeometry;
  vj.stale = ui::DrawingSourceVersion(state, view.sourceDocId) !=
             sv.solvedSourceVersion;
  // Sheet-mm bounds of the projected geometry — the rect check_drawing
  // judges and set_drawing_view layouts against.
  if (sv.hasGeometry)
    vj.bbox = std::vector<std::vector<double>>{{sv.bboxMin.x, sv.bboxMin.y},
                                               {sv.bboxMax.x, sv.bboxMax.y}};
  // What the projection COST, so "this sheet is slow" is a number rather
  // than a stopwatch. A view holds no geometry until something projects it,
  // and the bill is all HLR (W3).
  if (const auto warn = SlowViewWarning(state, view, sv))
    vj.warnings = std::vector<std::string>{*warn};
  const auto& stats = sv.projectionStats;
  DrawingViewCost cost;
  cost.outline_ms = sv.updateMs;
  cost.hide_ms = sv.hideMs;
  cost.hlr_edges = sv.dsEdges;
  cost.bodies = sv.bodies;
  cost.self_ms = stats.selfMs;
  cost.pair_ms = stats.pairMs;
  cost.self_calls = stats.selfCalls;
  cost.pair_calls = stats.pairCalls;
  cost.self_hits = stats.selfHits;
  cost.pair_hits = stats.pairHits;
  cost.projection_hit = stats.projectionHit;
  cost.cache_bytes = stats.cacheBytes;
  // WHICH occupants cost that, by name: the bill is rarely spread evenly
  // and `hidden` acts on names.
  cost.by_occurrence = CostBySourceOf(state, view, sv);
  vj.cost = cost;
  if (!sv.error.empty())
    vj.error = sv.error;
  return vj;
}
} // namespace

namespace {

// Whether the drawing's views project on a `drawing` job or inline, for one
// scope (AppState::drawingDeferProjection), put back as it was.
struct SyncProjection {
  ui::AppState& state;
  bool was;
  SyncProjection(ui::AppState& s, bool defer)
      : state(s), was(s.drawingDeferProjection) {
    s.drawingDeferProjection = defer;
  }
  ~SyncProjection() { state.drawingDeferProjection = was; }
  SyncProjection(const SyncProjection&) = delete;
  SyncProjection& operator=(const SyncProjection&) = delete;
};

// update_drawing's answer, from the views as they are now.
DrawingUpdated UpdateDrawingAnswer(ui::AppState& state) {
  DrawingUpdated out;
  for (const DrawingView& view : state.drawing->GetViews()) {
    DrawingViewUpdate& vj = out.views.emplace_back();
    vj.id = view.id;
    vj.name = view.name;
    if (ui::DrawingViewProjecting(state, view.id))
      vj.projecting = true;
    const auto it = state.drawingRenders.find(view.id);
    if (it != state.drawingRenders.end()) {
      int vis = 0, hid = 0, outline = 0;
      const int bends = CountBends(it->second);
      for (const drawing::SheetCurve& c : it->second.curves) {
        if (c.kind == drawing::CurveKind::Bend)
          continue; // counted above; not a projected edge either way
        if (c.visible)
          ++vis;
        else
          ++hid;
        if (c.kind == drawing::CurveKind::Outline)
          ++outline;
      }
      vj.curves = it->second.curves.size();
      vj.visible = vis;
      vj.hidden = hid;
      vj.silhouettes = outline;
      vj.bend_lines = bends;
      vj.has_geometry = it->second.hasGeometry;
      if (!it->second.error.empty())
        vj.error = it->second.error;
    }
  }
  if (const ui::BackgroundJob* job = ui::FindBackgroundJob(state, "drawing")) {
    out.job = "drawing";
    out.job_id = job->id;
  }
  return out;
}

// check_drawing's answer, judging the views as they are now.
DrawingCheckAnswer CheckDrawingAnswer(ui::AppState& state) {
  DrawingCheckAnswer out;
  out.issues = DrawingIssuesOf(state);
  const std::vector<DrawingIssueRow>& issues = out.issues;
  out.ok = issues.empty();
  out.views = state.drawing->ViewCount();
  out.dims = state.drawing->DimCount();
  // A sheet with no views passes every check there is. That is the "valid
  // over nothing" shape again (core/Receipt.h): `ok: true` is true and it is
  // not a drawing anyone can build from.
  receipt::Receipt receipt;
  const receipt::Oracle oracle{"designer/drawing-rules", "1"};
  const std::string claim = "the drawing is complete and consistent";
  if (state.drawing->ViewCount() == 0) {
    receipt.Unverifiable(claim, oracle,
                         "this sheet has no views — there is nothing for "
                         "the drawing rules to check");
  } else {
    receipt::Claim c(claim, oracle,
                     issues.empty() ? receipt::Verdict::Pass
                                    : receipt::Verdict::Fail);
    c.basis = receipt::Basis::Verified;
    c.value = static_cast<double>(state.drawing->DimCount());
    c.unit = "dimensions";
    c.note = std::to_string(state.drawing->ViewCount()) +
             " view(s) checked against the drawing rules";
    receipt.Add(std::move(c));
    // A dimension-free drawing is not wrong, and it is not a drawing you can
    // make a part from either. Said, not enforced.
    if (state.drawing->DimCount() == 0)
      receipt.Unverifiable("the drawing dimensions the part", oracle,
                           "no dimensions on this sheet, so nothing here says "
                           "how big anything is");
  }
  out.receipt = ReceiptOf(receipt);
  return out;
}

// export_drawing's answer: the file written (`update` brings the views up to
// date first, waiting), and the layout report, so a script cannot miss a
// broken sheet.
DrawingExported ExportDrawingAnswer(ui::AppState& state, const RpcParams& p,
                                    bool update) {
  const std::string path = p.at("path").get<std::string>();
  const uint64_t sheet =
      p.contains("sheet") ? SheetParam(*state.drawing, p.at("sheet")) : 0;
  std::string err;
  std::vector<std::string> files;
  if (!ui::ExportActiveDrawing(state, path, &err, update, sheet, &files))
    throw std::runtime_error(err);
  DrawingExported out;
  out.path = path;
  out.views = 0;
  for (const DrawingView& v : state.drawing->GetViews())
    if (sheet == 0 || v.sheetId == sheet)
      ++out.views;
  out.issues = DrawingIssuesOf(state);
  out.files = files;
  out.sheets = sheet != 0 ? 1 : state.drawing->GetSheets().size();
  return out;
}

// A request waiting on the drawing's projection
// (docs/drawings/README.md#requests-that-wait). Two shapes:
//   - asked for an update (update_drawing, check_drawing, export_drawing):
//     the update is on a `drawing` job; when it lands the answer is built
//     from the views as they landed -- not by the handler, which would
//     project again whatever ran out of its budget or failed;
//   - anything else: waits while a run is in flight, then has the view it
//     will add or change projected ahead of it (into the projection cache),
//     and is dispatched once that lands, so the handler's own projection is
//     a cache hit.
class DrawingWait final : public Parking {
public:
  DrawingWait(std::string method, uint64_t cancellations, uint64_t slot,
              bool answers)
      : m_method(std::move(method)), m_cancellations(cancellations),
        m_slot(slot), m_answers(answers) {}

  Next Poll(ui::AppState& state, const RpcParams& p, json& answer) override {
    if (state.drawingJobCancellations != m_cancellations)
      throw std::runtime_error(
          m_method +
          " was waiting for the drawing's views to project and the "
          "projection was cancelled (cancel_background_job drawing) -- call "
          "it again");
    if (state.drawingRun)
      return Next::Wait;
    if (!m_answers) {
      if (!m_prefetched) {
        m_prefetched = true;
        Prefetch(state, p);
        if (state.drawingRun)
          return Next::Wait;
      }
      return Next::Dispatch;
    }
    // The views landed. On the tab the request was for: the GUI may have
    // switched away meanwhile.
    if (const auto idx = ui::SlotIndexById(state, m_slot);
        idx && static_cast<int>(*idx) != state.activePart)
      ui::SetActivePart(state, *idx);
    if (!state.drawing)
      throw std::runtime_error("the active document is not a drawing");
    (void)p.contains("drawing");
    if (m_method == "update_drawing") {
      (void)p.contains("budget_s");
      (void)p.contains("async");
      answer = Answer(UpdateDrawingAnswer(state));
    } else if (m_method == "check_drawing") {
      (void)p.contains("update");
      answer = Answer(CheckDrawingAnswer(state));
    } else {
      answer = Answer(ExportDrawingAnswer(state, p, /*update=*/false));
    }
    return Next::Answer;
  }

private:
  // The view the request will add or change, projected now on a job, so the
  // handler finds it in the cache. A request the handler will refuse projects
  // nothing (the refusal is the handler's to word).
  void Prefetch(ui::AppState& state, const RpcParams& p) {
    if (!state.drawing)
      return;
    m_cancellations = state.drawingJobCancellations;
    try {
      SyncProjection deferred(state, /*defer=*/true);
      if (m_method == "add_drawing_view" && !p.contains("detail")) {
        bool autoPlace = false;
        const DrawingView v = AddViewFromParams(state, p, autoPlace);
        if (autoPlace) // a placed view is measured, so projected
          ui::PrefetchDrawingView(state, v);
      } else if (m_method == "set_drawing_view") {
        const DrawingView* view =
            state.drawing->FindView(p.at("id").get<uint64_t>());
        if (view != nullptr)
          ui::PrefetchDrawingView(state, SetViewFromParams(state, *view, p));
      } else if (m_method == "layout_balloons" ||
                 m_method == "layout_weld_notes" ||
                 m_method == "set_weld_note") {
        ui::RequestDrawingUpdate(state);
      }
    } catch (const std::exception&) {
      // Refused: dispatched as it is, and the handler says why.
    }
  }

  std::string m_method;
  uint64_t m_cancellations = 0;
  uint64_t m_slot = 0;
  bool m_answers = false;
  bool m_prefetched = false;
};

} // namespace

std::unique_ptr<Parking> ParkDrawingRequest(ui::AppState& state,
                                            const std::string& m,
                                            const RpcParams& p) {
  const bool update =
      m == "update_drawing" || m == "check_drawing" || m == "export_drawing";
  const bool change = m == "add_drawing_view" || m == "set_drawing_view" ||
                      m == "remove_drawing_view" || m == "layout_balloons" ||
                      m == "layout_weld_notes" || m == "set_weld_note";
  if (!update && !change) {
    // Anything else of this module that reads the sheet (its views, their
    // curves, the dimensions and notes resolved against them) waits for a
    // run in flight: right after an open or a tab switch the views are
    // still projecting, and a note on one would read as not resolving.
    if (!state.drawingRun || m == "create_drawing" || m == "list_drawings" ||
        m == "set_drawing_sheet" || m == "add_drawing_sheet" ||
        m == "list_drawing_sheets")
      return nullptr;
    for (const MethodDoc& row : DrawingMethodDocs())
      if (m == row.name)
        return std::make_unique<DrawingWait>(m, state.drawingJobCancellations,
                                             0, /*answers=*/false);
    return nullptr;
  }
  try {
    if (m == "update_drawing" && p.value("async", false))
      return nullptr; // answers at once by its nature
    if (m == "check_drawing" && !p.value("update", true))
      return nullptr; // judges the views as they are
    if (m != "export_drawing" && m != "layout_balloons" &&
        m != "layout_weld_notes" && m != "set_weld_note" &&
        m != "remove_drawing_view" && p.contains("drawing"))
      SelectDrawing(state, p); // as the handler would, before it waits
    if (!state.drawing || state.drawing->ViewCount() == 0)
      return nullptr; // the handler refuses, or has nothing to project
    const uint64_t slot =
        state.parts.at(static_cast<size_t>(state.activePart)).id;
    if (update) {
      {
        // Asked for even while a run is in flight: an update owed then is
        // asked for when that run ends, and this waits for both.
        SyncProjection deferred(state, /*defer=*/true);
        ui::RequestDrawingUpdate(
            state, m == "update_drawing" ? p.value("budget_s", 0.0) : 0.0);
      }
      if (!state.drawingRun)
        return nullptr; // nothing projects: the handler only assembles
      return std::make_unique<DrawingWait>(m, state.drawingJobCancellations,
                                           slot, /*answers=*/true);
    }
    // A change: the view it adds or edits is projected ahead of it, once any
    // run in flight has landed (DrawingWait::Prefetch).
    auto wait = std::make_unique<DrawingWait>(m, state.drawingJobCancellations,
                                              slot, /*answers=*/false);
    json unused;
    if (wait->Poll(state, p, unused) == Parking::Next::Dispatch)
      return nullptr;
    return wait;
  } catch (const std::exception&) {
    return nullptr; // the handler says what went wrong
  }
}

namespace {

// Set while a dry run's call runs for real, inside DryRunDrawingAdd.
bool g_inDryRun = false;

// `dry_run: true` on add_drawing_view, add_drawing_dim and add_drawing_note
// (docs/drawings/README.md#dry-runs): the call runs as it would -- the same
// placement, the same resolution, so what it answers is what the call made
// for real answers -- and the sheet is then put back exactly as it was: its
// document (version included, so it reads as clean as it did), its undo
// history, and the renders of what the call added. The answer is the call's
// own, less the id it would have taken, plus `issues`: the rows
// check_drawing (on the renders as they are) gains because of it.
// Where a note attached to a dimension stands when no position is given.
const json kSheetOrigin = json::array({0.0, 0.0});

// set_drawing_sheet's edit, in ApplySheetJson's shape.
json SheetEditOf(const RpcParams& p) {
  json sj = json::object();
  for (const char* key : {"size", "landscape", "title_block"})
    if (p.contains(key))
      sj[key] = p.at(key);
  return sj;
}

// set_drawing_sheet and add_drawing_sheet: edit a sheet of the active
// drawing, or add one. Every parameter is checked before anything changes.
// `target` is the sheet to edit, 0 to add one; `activate` shows it.
DrawingSheetSet EditDrawingSheet(ui::AppState& state, const RpcParams& p,
                                 uint64_t target, bool activate) {
  DrawingDocument& dwg = *state.drawing;
  const bool adding = target == 0;
  if (p.contains("size"))
    ParseSheetSizeOrThrow(p.at("size").get<std::string>()); // validate first
  if (p.contains("title_block") && !p.at("title_block").is_object())
    throw std::runtime_error(
        "title_block is an object of strings: {project?, document?, "
        "author?, date?, notes?, material?, scale?}");
  if (p.contains("name") &&
      (!p.at("name").is_string() ||
       !dwg.WhySheetNameRefused(target, p.at("name").get<std::string>())
            .empty()))
    throw std::runtime_error(
        p.at("name").is_string()
            ? dwg.WhySheetNameRefused(target, p.at("name").get<std::string>())
            : std::string("a sheet's name is a string"));
  int index = -1;
  if (p.contains("index")) {
    const int most =
        static_cast<int>(dwg.GetSheets().size()) - (adding ? 0 : 1);
    index = remote::IntParam(p.at("index"), "index (a sheet's place)", 0, most);
  }
  ui::SnapshotDrawing(state);
  uint64_t id = target;
  if (adding) {
    // A new sheet follows the active one: its paper and title block.
    Sheet sheet = dwg.ActiveSheet();
    sheet.name = p.value("name", std::string{});
    ApplySheetJson(sheet, SheetEditOf(p));
    if (const std::string why = dwg.AddSheet(sheet, index, &id); !why.empty()) {
      state.drawingHistory.undo.pop_back(); // nothing changed
      throw std::runtime_error(why);
    }
    dwg.SetActiveSheet(id);
  } else {
    ApplySheetJson(*dwg.FindSheet(id), SheetEditOf(p));
    if (p.contains("name"))
      (void)dwg.RenameSheet(id, p.at("name").get<std::string>());
    if (index >= 0)
      (void)dwg.MoveSheet(id, index);
    if (activate)
      dwg.SetActiveSheet(id);
  }
  dwg.BumpVersion();
  if (id == dwg.ActiveSheetId())
    state.sheetView.scale = 0.0; // refit the 2D camera to the paper
  const Sheet& sheet = *dwg.FindSheet(id);
  const SheetChrome chrome = ChromeOf(sheet);
  DrawingSheetSet out;
  out.id = sheet.id;
  out.name = sheet.name;
  out.index = static_cast<size_t>(dwg.SheetIndex(sheet.id));
  out.active = sheet.id == dwg.ActiveSheetId();
  out.size = SheetSizeToString(sheet.size);
  out.landscape = sheet.landscape;
  out.extent = {chrome.extent.x, chrome.extent.y};
  return out;
}

// The answer the call made for real gave, kept by the branch for the dry
// run to return.
std::variant<std::monostate, DrawingViewAdded, DrawingNoteAdded,
             DrawingDimAdded>
    g_dryRunAnswer;
template <class T> void KeepForDryRun(const T& answer) {
  if (g_inDryRun)
    g_dryRunAnswer = answer;
}

template <class T>
T DryRunDrawingAdd(ui::AppState& state, const std::string& m,
                   const RpcParams& p) {
  if (p.contains("drawing"))
    SelectDrawing(state, p);
  if (!state.drawing)
    throw std::runtime_error("the active document is not a drawing");
  const DrawingDocument before = *state.drawing;
  const ui::DrawingHistory history = state.drawingHistory;
  std::set<uint64_t> rendered;
  for (const auto& [id, view] : state.drawingRenders)
    rendered.insert(id);
  const json issuesBefore = DrawingIssuesJson(state);
  const auto restore = [&] {
    *state.drawing = before;
    state.drawingHistory = history;
    bool dropped = false;
    for (auto it = state.drawingRenders.begin();
         it != state.drawingRenders.end();) {
      if (rendered.contains(it->first)) {
        ++it;
        continue;
      }
      it = state.drawingRenders.erase(it);
      dropped = true;
    }
    // The sheet's assembled picture, without the view the call added. A dim
    // or a note added no render, and the views keep theirs as they were.
    if (dropped)
      ui::ReassembleDrawingViews(state);
  };
  T out;
  std::vector<DrawingIssueRow> issuesAfter;
  g_inDryRun = true;
  g_dryRunAnswer = std::monostate{};
  try {
    (void)HandleDrawingRpc(state, m, p);
    out = std::get<T>(g_dryRunAnswer);
    // A view the call adds unprojected is projected here, so what it would
    // overlap is known; the renders go with the restore.
    if constexpr (std::is_same_v<T, DrawingViewAdded>)
      if (out.needs_update)
        ui::UpdateDrawingRendersNow(state);
    issuesAfter = DrawingIssuesOf(state);
  } catch (...) {
    g_inDryRun = false;
    restore();
    throw;
  }
  g_inDryRun = false;
  restore();
  std::vector<DrawingIssueRow>& issues = out.issues.emplace();
  for (const DrawingIssueRow& issue : issuesAfter) {
    const json row = Answer(issue);
    if (std::find(issuesBefore.begin(), issuesBefore.end(), row) ==
        issuesBefore.end())
      issues.push_back(issue);
  }
  out.id.reset();
  out.dry_run = true;
  return out;
}

} // namespace

std::optional<json> HandleDrawingRpc(ui::AppState& state, const std::string& m,
                                     const RpcParams& p) {
  // A handler answers with complete results, so whatever it asks of the
  // drawing projects inline (UpdateDrawingRendersNow's semantics): the frame
  // is kept free by parking the request BEFORE it gets here
  // (ParkDrawingRequest), not by the handler deferring.
  SyncProjection inline_(state, /*defer=*/false);
  if (m == "create_drawing") {
    // Adds a drawing tab. Optional `sheet` seeds paper size / orientation /
    // title-block fields so a headless caller can set them in one call.
    std::string name;
    if (p.contains("name")) {
      name = p.at("name").get<std::string>();
      RequireFreshTabName(state, name);
    } else {
      name = FreshDefaultTabName(state, "Drawing");
    }
    // Validate BEFORE creating the tab — a bad shape or size string must
    // not leave a half-configured drawing behind.
    if (p.contains("sheet")) {
      RequireSheetObject(p.at("sheet"));
      if (p.at("sheet").contains("size"))
        ParseSheetSizeOrThrow(p.at("sheet").at("size").get<std::string>());
    }
    const size_t idx = ui::AddDrawing(state, name);
    if (p.contains("sheet") && state.drawing) {
      ApplySheetJson(state.drawing->ActiveSheet(), p.at("sheet"));
      state.drawing->BumpVersion();
    }
    DrawingCreated out;
    out.index = idx;
    out.name = name;
    out.id = state.parts[idx].id;
    out.size = SheetSizeToString(state.drawing->ActiveSheet().size);
    return remote::Answer(out);
  }
  if (m == "set_drawing_sheet") {
    if (!state.drawing)
      throw std::runtime_error("the active document is not a drawing");
    const uint64_t target = p.contains("sheet")
                                ? SheetParam(*state.drawing, p.at("sheet"))
                                : state.drawing->ActiveSheetId();
    if (p.contains("active") && !p.at("active").is_boolean())
      throw std::runtime_error("active is true or false");
    // rpc-params: index, landscape, name, size, title_block
    return remote::Answer(
        EditDrawingSheet(state, p, target, p.value("active", false)));
  }
  if (m == "add_drawing_sheet") {
    if (!state.drawing)
      throw std::runtime_error("the active document is not a drawing");
    // rpc-params: index, landscape, name, size, title_block
    return remote::Answer(EditDrawingSheet(state, p, 0, true));
  }
  if (m == "remove_drawing_sheet") {
    if (!state.drawing)
      throw std::runtime_error("the active document is not a drawing");
    DrawingDocument& dwg = *state.drawing;
    if (!p.contains("sheet"))
      throw std::runtime_error("name the sheet to remove (`sheet`, its name "
                               "or id; its sheets: " +
                               dwg.SheetList() + ")");
    const uint64_t id = SheetParam(dwg, p.at("sheet"));
    if (dwg.GetSheets().size() == 1)
      throw std::runtime_error(dwg.RemoveSheet(id)); // the last: refused
    DrawingSheetRemoved out;
    out.notes = 0;
    for (const DrawingView& v : dwg.GetViews())
      if (v.sheetId == id)
        out.views.push_back(v.id);
    for (const DrawingNote& n : dwg.GetNotes())
      if (dwg.SheetOf(n) == id)
        ++out.notes;
    ui::SnapshotDrawing(state);
    (void)dwg.RemoveSheet(id);
    ui::ReassembleDrawingViews(state); // drop the removed views' geometry
    state.sheetView.scale = 0.0;
    return remote::Answer(out);
  }
  if (m == "list_drawing_sheets") {
    if (!state.drawing)
      throw std::runtime_error("the active document is not a drawing");
    const DrawingDocument& dwg = *state.drawing;
    DrawingSheetsAnswer out;
    for (const Sheet& sheet : dwg.GetSheets()) {
      DrawingSheetInfo& row = out.sheets.emplace_back();
      const SheetChrome chrome = ChromeOf(sheet);
      row.id = sheet.id;
      row.name = sheet.name;
      row.index = static_cast<size_t>(dwg.SheetIndex(sheet.id));
      row.active = sheet.id == dwg.ActiveSheetId();
      row.size = SheetSizeToString(sheet.size);
      row.landscape = sheet.landscape;
      row.extent = {chrome.extent.x, chrome.extent.y};
      row.views = row.dims = row.notes = 0;
      for (const DrawingView& v : dwg.GetViews())
        row.views += v.sheetId == sheet.id ? 1 : 0;
      for (const DrawingDim& d : dwg.GetDims())
        row.dims += dwg.SheetOf(d) == sheet.id ? 1 : 0;
      for (const DrawingNote& n : dwg.GetNotes())
        row.notes += dwg.SheetOf(n) == sheet.id ? 1 : 0;
    }
    return remote::Answer(out);
  }
  if (m == "list_drawings") {
    ui::EnsureParts(state);
    DrawingListAnswer out;
    for (size_t i = 0; i < state.parts.size(); i++) {
      if (state.parts[i].kind != ui::DocKind::Drawing)
        continue;
      // The active drawing lives in AppState; a stashed one in its slot.
      const DrawingDocument* dwg = static_cast<int>(i) == state.activePart
                                       ? state.drawing.get()
                                       : state.parts[i].drawing.get();
      DrawingSheetRow& row = out.drawings.emplace_back();
      row.name = state.parts[i].name;
      row.index = i;
      row.id = state.parts[i].id;
      row.views = dwg ? dwg->ViewCount() : 0;
      row.dims = dwg ? dwg->DimCount() : 0;
    }
    return remote::Answer(out);
  }
  if (m == "add_drawing_view") {
    if (p.value("dry_run", false) && !g_inDryRun) {
      const DrawingViewAdded dry =
          DryRunDrawingAdd<DrawingViewAdded>(state, m, p);
      return remote::Answer(dry);
    }
    // `drawing` (name or id) switches to that drawing tab first — the doc
    // has always described it, and the handler used to refuse the key.
    // rpc-params: scale_expr, position_expr, rotation_deg_expr
    const ExprArgs ex(p, kViewExprKeys, state.projectSymbols, kDrawingScope);
    const RpcParams& p = ex.Params();
    if (p.contains("drawing"))
      SelectDrawing(state, p);
    if (!state.drawing)
      throw std::runtime_error("the active document is not a drawing");
    if (p.contains("detail")) {
      // A detail projects what its parent does, so what the parent decides
      // is not this call's to say: refused rather than silently ignored.
      // Every other view names its `source`.
      // rpc-params: source
      for (const char* key :
           {"source", "orientation", "base_view", "section", "hidden",
            "configuration", "rotation_deg", "quality", "exploded_view"})
        if (p.contains(key))
          throw std::runtime_error(
              std::string("a detail draws its parent's projection, so `") +
              key + "` is the parent view's; drop it here");
      if (!p.contains("scale") || !p.contains("position"))
        throw std::runtime_error(
            "a detail takes its `scale` (larger than its parent's, usually) "
            "and its `position`: where the circle's centre lands on the "
            "sheet");
      DrawingView v;
      v.detail = ParseDetail(state, p.at("detail"));
      const DrawingView* parent =
          state.drawing->FindView(v.detail.parentViewId);
      v.sourceDocId = parent->sourceDocId;
      v.orientation = parent->orientation;
      v.rotationDeg = parent->rotationDeg.value; // drawn as the parent's
      v.configuration = parent->configuration;
      v.showHidden = parent->showHidden;
      v.scale = p.at("scale").get<double>();
      if (!(v.scale > 0.0))
        throw std::runtime_error("scale must be positive");
      // A detail may stand on another sheet than its parent's.
      v.sheetId = p.contains("sheet")
                      ? SheetParam(*state.drawing, p.at("sheet"))
                      : state.drawing->ActiveSheetId();
      const json& pos = p.at("position");
      v.position = {pos.at(0).get<double>(), pos.at(1).get<double>()};
      v.name = p.value("name", "detail " + v.detail.label);
      BindView(ex, v);
      ui::SnapshotDrawing(state);
      DrawingViewAdded out;
      out.id = state.drawing->AddView(v);
      out.source_id = v.sourceDocId;
      out.label = v.detail.label;
      out.needs_update = true;
      KeepForDryRun(out);
      return remote::Answer(out);
    }
    bool autoPlace = false;
    DrawingView v = AddViewFromParams(state, p, autoPlace);
    BindView(ex, v);
    const uint64_t sourceId = v.sourceDocId;
    if (autoPlace) {
      // AddDrawingViewPlaced snapshots and re-projects itself, so it goes
      // BEFORE the snapshot below rather than alongside it.
      v.scale = 0.0; // <= 0 asks it to choose a standard scale
      const uint64_t id = ui::AddDrawingViewPlaced(state, v, /*defer=*/false);
      // Placing a view means measuring it, so it is already projected — and
      // therefore this is the one moment that knows what it cost. A view that
      // took seconds names the occurrence that carried it (W3's "an assembly
      // view is 66-86 s and looked like a hang" was only half the problem:
      // the other half is not knowing which part to leave out).
      DrawingViewAdded resp;
      resp.id = id;
      resp.source_id = sourceId;
      resp.needs_update = false;
      resp.auto_placed = true;
      if (const DrawingView* placed = state.drawing->FindView(id)) {
        resp.scale = placed->scale;
        resp.position =
            std::array<double, 2>{placed->position.x, placed->position.y};
      }
      const auto placed = state.drawingRenders.find(id);
      if (placed != state.drawingRenders.end()) {
        const DrawingView* added = state.drawing->FindView(id);
        if (added != nullptr) {
          resp.cost_ms = placed->second.updateMs + placed->second.hideMs;
          resp.by_occurrence = CostBySourceOf(state, *added, placed->second);
          if (const auto warn = SlowViewWarning(state, *added, placed->second))
            resp.warnings = std::vector<std::string>{*warn};
        }
      }
      KeepForDryRun(resp);
      return remote::Answer(resp);
    }
    ui::SnapshotDrawing(state);
    DrawingViewAdded resp;
    resp.id = state.drawing->AddView(v);
    // Projection is explicit (design §2, the FEM rule): the view is added now;
    // call update_drawing to project it.
    resp.source_id = sourceId;
    resp.needs_update = true;
    resp.scale = v.scale;
    resp.position = std::array<double, 2>{v.position.x, v.position.y};
    KeepForDryRun(resp);
    return remote::Answer(resp);
  }
  if (m == "remove_drawing_view") {
    if (!state.drawing)
      throw std::runtime_error("the active document is not a drawing");
    ui::SnapshotDrawing(state);
    if (!state.drawing->RemoveView(p.at("id").get<uint64_t>())) {
      state.drawingHistory.undo
          .pop_back(); // nothing changed; drop the snapshot
      throw std::runtime_error("no such view");
    }
    ui::ReassembleDrawingViews(state); // drop the removed view's geometry
    return remote::Answer(ProjectEdit{});
  }
  if (m == "set_drawing_view") {
    // rpc-params: scale_expr, position_expr, rotation_deg_expr
    // Edit a view in place — the missing mutation that used to force
    // remove+re-add (losing the view's dims). Everything is validated
    // BEFORE the undo snapshot so a failed call leaves no undo entry.
    if (!state.drawing)
      throw std::runtime_error("the active document is not a drawing");
    DrawingView* view = state.drawing->FindView(p.at("id").get<uint64_t>());
    if (!view)
      throw std::runtime_error("no such view");
    if (view->harness.on)
      // A harness is laid out from its route, flat: nothing it would read.
      for (const char* key :
           {"base_view", "configuration", "detail", "exploded_view", "hidden",
            "quality", "rotation_deg", "rotation_deg_expr", "section",
            "show_hidden"})
        if (p.contains(key))
          throw std::runtime_error(
              std::string("view ") + std::to_string(view->id) +
              " is a harness, laid out flat from its route: `" + key +
              "` means nothing to it (it takes name, position and scale)");
    const DrawingView edited = SetViewFromParams(state, *view, p);
    // To another sheet, checked before anything changes: a folded view
    // moves with its base, not alone.
    uint64_t toSheet = 0;
    if (p.contains("sheet")) {
      toSheet = SheetParam(*state.drawing, p.at("sheet"));
      DrawingDocument probe = *state.drawing;
      if (const std::string why = probe.MoveViewToSheet(view->id, toSheet);
          !why.empty())
        throw std::runtime_error(why);
    }
    ui::SnapshotDrawing(state);
    *view = edited;
    if (toSheet != 0)
      (void)state.drawing->MoveViewToSheet(view->id, toSheet);
    state.drawing->BumpVersion();
    // Assembled again from what each view keeps; only a change that is a
    // new projection (orientation, section, hidden, quality...) projects.
    ui::ReassembleDrawingViews(state);

    const ui::FoldedPosition folded = ui::DrawingFoldedPosition(state, *view);
    DrawingViewSet out;
    out.id = view->id;
    out.position = {view->position.x, view->position.y};
    out.effective_position = {folded.pos.x, folded.pos.y};
    std::vector<std::string> axes;
    if (folded.xLocked)
      axes.push_back("x");
    if (folded.yLocked)
      axes.push_back("y");
    if (!axes.empty()) {
      out.folded_axes = axes;
      if (p.contains("position") && (folded.pos.x != view->position.x ||
                                     folded.pos.y != view->position.y))
        out.note = "a folded child's shared axis follows its base view; "
                   "the overridden coordinate was ignored";
    }
    return remote::Answer(out);
  }
  if (m == "check_drawing") {
    if (p.contains("drawing"))
      SelectDrawing(state,
                    p); // {drawing}: check THAT sheet, not the active one
    // Report-only sheet-layout validation. update=true (default) re-projects
    // first so the verdict reflects current geometry (matching what
    // export_drawing would produce); update=false judges the cached renders
    // and reports staleness instead. Derived-cache write only — no snapshot.
    if (!state.drawing)
      throw std::runtime_error("the active document is not a drawing");
    if (p.value("update", true))
      ui::UpdateDrawingRendersNow(state);
    // Built by CheckDrawingAnswer, which a parked request answers with too.
    return remote::Answer(CheckDrawingAnswer(state));
  }
  if (m == "update_drawing") {
    if (p.contains("drawing"))
      SelectDrawing(state, p); // {drawing}: re-project THAT sheet
    if (!state.drawing)
      throw std::runtime_error("the active document is not a drawing");
    // `async`: answered at once, the views projecting on a `drawing` job
    // that background_jobs reports and cancel_background_job stops.
    if (p.value("async", false)) {
      SyncProjection deferred(state, /*defer=*/true);
      ui::RequestDrawingUpdate(state, p.value("budget_s", 0.0));
      return remote::Answer(UpdateDrawingAnswer(state));
    }
    // `budget_s` bounds the whole update. Without one it runs to completion,
    // which on a model carrying a swept surface can be a minute a view and
    // looks exactly like a hang.
    ui::UpdateDrawingRendersNow(state, p.value("budget_s", 0.0));
    return remote::Answer(UpdateDrawingAnswer(state));
  }
  if (m == "list_drawing_views") {
    if (!state.drawing)
      throw std::runtime_error("the active document is not a drawing");
    DrawingViewsAnswer out;
    for (const DrawingView& view : state.drawing->GetViews())
      out.views.push_back(DrawingViewRowOf(state, view));
    return remote::Answer(out);
  }
  if (m == "add_drawing_note") {
    // A dry run comes back through this branch for its keys.
    // rpc-params: none
    if (p.value("dry_run", false) && !g_inDryRun) {
      const DrawingNoteAdded dry =
          DryRunDrawingAdd<DrawingNoteAdded>(state, m, p);
      return remote::Answer(dry);
    }
    const ExprArgs ex(p, {"fcf/tolerance_mm"}, state.projectSymbols,
                      kDrawingScope);
    const RpcParams& p = ex.Params();
    if (!state.drawing)
      throw std::runtime_error("the active document is not a drawing");
    NoteTable table = NoteTable::None;
    if (p.contains("table")) {
      const std::string name = p.at("table").get<std::string>();
      if (!NoteTableFromString(name, table))
        throw std::runtime_error(UnknownNoteTable(name));
    }
    NoteStyle style = NoteStyle::Text;
    if (p.contains("style")) {
      const std::string name = p.at("style").get<std::string>();
      if (!NoteStyleFromString(name, style))
        throw std::runtime_error(UnknownNoteStyle(name));
    }
    if (style == NoteStyle::Weld)
      throw std::runtime_error(
          "a weld note is a joint's: layout_weld_notes places them, "
          "set_weld_note {view, joint, shown: true} places one "
          "(docs/drawings/README.md#weld-notes)");
    std::string text = p.value("text", std::string{});
    // A datum or a frame the PART holds, drawn from it (vNEXT,
    // docs/drawings/README.md#a-note-on-a-model-frame): its letter or frame
    // is the part's, read again each time the note is drawn.
    uint64_t gdt = 0;
    std::optional<FeatureControlFrame> modelFcf;
    if (p.contains("gdt")) {
      gdt = p.at("gdt").get<uint64_t>();
      if (style != NoteStyle::Datum && style != NoteStyle::Fcf)
        throw std::runtime_error(
            "`gdt` draws the part's datum feature (style \"datum\") or "
            "geometric tolerance (style \"fcf\")");
      if (!p.contains("view"))
        throw std::runtime_error("a note drawing the part's GD&T needs "
                                 "`view`, a view of that part");
      const DrawingView* v =
          state.drawing->FindView(p.at("view").get<uint64_t>());
      std::string why = "no such view";
      const Document* part =
          v ? ui::DrawingViewDocument(state, *v, &why) : nullptr;
      if (part == nullptr)
        throw std::runtime_error(why);
      if (style == NoteStyle::Datum) {
        const DatumFeature* d = part->FindDatumFeature(gdt);
        if (d == nullptr)
          throw std::runtime_error("the part this view draws has no datum "
                                   "feature " +
                                   std::to_string(gdt) + " (list_tolerances)");
        if (p.contains("text") && text != d->letter)
          throw std::runtime_error("datum feature " + std::to_string(gdt) +
                                   " is " + d->letter + ", not '" + text +
                                   "': drop `text`");
        text = d->letter;
      } else {
        const GeometricTolerance* g = part->FindGeometricTolerance(gdt);
        if (g == nullptr)
          throw std::runtime_error("the part this view draws has no "
                                   "geometric tolerance " +
                                   std::to_string(gdt) + " (list_tolerances)");
        if (p.contains("fcf"))
          throw std::runtime_error("a frame drawn from the part is the "
                                   "part's: drop `fcf`");
        modelFcf = g->fcf;
      }
    }
    if (style != NoteStyle::Fcf && (p.contains("fcf") || p.contains("dim")))
      throw std::runtime_error("`fcf` and `dim` belong to a feature control "
                               "frame: give it style \"fcf\"");
    if (text.empty() && table == NoteTable::None &&
        style != NoteStyle::Balloon && style != NoteStyle::Fcf)
      throw std::runtime_error("text must be non-empty");
    FeatureControlFrame fcf;
    uint64_t attachDim = 0;
    if (style == NoteStyle::Fcf) {
      if (modelFcf) {
        fcf = *modelFcf;
      } else {
        if (!p.contains("fcf"))
          throw std::runtime_error(
              "a feature control frame carries `fcf: {symbol, tolerance_mm, "
              "diameter?, modifier?, datums?}`, or draws the part's with "
              "`gdt`");
        fcf = ParseFcf(p.at("fcf"));
        ex.Bind("fcf/tolerance_mm", fcf.tolerance.expr);
      }
      if (p.contains("dim")) {
        attachDim = p.at("dim").get<uint64_t>();
        if (!state.drawing->FindDim(attachDim))
          throw std::runtime_error("no dimension " + std::to_string(attachDim) +
                                   " on this sheet for the frame to stand "
                                   "under");
        if (p.contains("ref"))
          throw std::runtime_error("a frame under a dimension has no leader; "
                                   "drop `ref` (or `dim`)");
      } else if (!p.contains("ref")) {
        throw std::runtime_error(
            "a feature control frame points at its feature: give it `view` "
            "and `ref`, or stand it under a dimension with `dim`");
      }
    }
    if (table == NoteTable::Bends && !p.contains("view"))
      throw std::runtime_error(
          "a bend table needs `view` — its rows are that view's part's bends");
    if (table == NoteTable::Bom && !p.contains("view"))
      throw std::runtime_error("a parts list needs `view` — its rows are the "
                               "parts that view of an assembly draws");
    if (table != NoteTable::None && p.contains("ref"))
      throw std::runtime_error("a table has no leader; drop `ref`");
    if (table != NoteTable::None && style != NoteStyle::Text)
      throw std::runtime_error("a table is drawn as a table; drop `style`");
    if (style != NoteStyle::Text && style != NoteStyle::Fcf &&
        !p.contains("ref"))
      throw std::runtime_error(std::string("a ") + NoteStyleToString(style) +
                               " points at geometry: give it `view` and "
                               "`ref`");
    const auto& pos = p.contains("position") || attachDim == 0
                          ? p.at("position")
                          : kSheetOrigin;
    if (!pos.is_array() || pos.size() != 2 || !pos.at(0).is_number() ||
        !pos.at(1).is_number())
      throw std::runtime_error("position is [x, y] in sheet mm");
    DrawingNote n;
    n.text = text;
    n.table = table;
    n.style = style;
    n.fcf = fcf;
    n.attachDim = attachDim;
    n.gdt = gdt;
    n.pos = {pos.at(0).get<double>(), pos.at(1).get<double>()};
    if (p.contains("view")) {
      n.viewId = p.at("view").get<uint64_t>();
      if (!state.drawing->FindView(n.viewId))
        throw std::runtime_error("no such view");
    }
    if (p.contains("sheet")) {
      const uint64_t sheet = SheetParam(*state.drawing, p.at("sheet"));
      if (n.viewId != 0 && state.drawing->FindView(n.viewId)->sheetId != sheet)
        throw std::runtime_error("a note on view " + std::to_string(n.viewId) +
                                 " is on that view's sheet; drop `sheet`, "
                                 "or `view` for a free note");
      if (n.viewId == 0)
        n.sheetId = sheet;
    }
    if (p.contains("ref")) {
      if (n.viewId == 0)
        throw std::runtime_error(
            "a leader ref needs `view` — the ref resolves against that "
            "view's projection");
      const json& rj = p.at("ref");
      if (rj.is_object() && (rj.contains("edge") || rj.contains("sil_face"))) {
        n.leader = ParseProjRef(rj, n.viewId);
      } else { // the short form: an edge's {feature_id, element}
        n.leader.viewId = n.viewId;
        n.leader.edge = ElementRef{rj.value("feature_id", uint64_t{0}),
                                   rj.value("element", std::string{})};
      }
    }
    // What the sheet refuses -- a datum letter used twice, a frame naming a
    // datum the sheet lacks, a leader to nothing -- asked the one way the
    // GUI's annotation sessions ask it.
    if (const std::string why = ui::WhyDrawingNoteRefused(state, n);
        !why.empty())
      throw std::runtime_error(why);
    const auto resolved = ui::ResolveDrawingNote(state, n);
    ui::SnapshotDrawing(state);
    DrawingNoteAdded out;
    out.id = state.drawing->AddNote(std::move(n));
    out.text = resolved.text;
    KeepForDryRun(out);
    return remote::Answer(out);
  }
  if (m == "remove_drawing_note") {
    if (!state.drawing)
      throw std::runtime_error("the active document is not a drawing");
    const uint64_t id = p.at("id").get<uint64_t>();
    for (const DrawingNote& n : state.drawing->GetNotes()) {
      if (n.id != id || n.style != NoteStyle::Datum)
        continue;
      for (const DrawingNote& frame : state.drawing->GetNotes())
        if (frame.style == NoteStyle::Fcf &&
            std::find(frame.fcf.datums.begin(), frame.fcf.datums.end(),
                      n.text) != frame.fcf.datums.end())
          throw std::runtime_error(
              "datum " + n.text + " is named by feature control frame " +
              std::to_string(frame.id) + "; remove or change the frame first");
    }
    ui::SnapshotDrawing(state);
    if (!state.drawing->RemoveNote(p.at("id").get<uint64_t>()))
      throw std::runtime_error("no note with that id");
    return remote::Answer(ProjectEdit{});
  }
  if (m == "list_drawing_notes") {
    if (!state.drawing)
      throw std::runtime_error("the active document is not a drawing");
    DrawingNotesAnswer out;
    for (const DrawingNote& n : state.drawing->GetNotes()) {
      const auto rn = ui::ResolveDrawingNote(state, n);
      DrawingNoteRow& row = out.notes.emplace_back();
      row.id = n.id;
      row.text = n.text;
      row.resolved_text = rn.text;
      row.resolved = rn.resolved;
      row.error = rn.error;
      row.pos = {n.pos.x, n.pos.y};
      row.view = n.viewId;
      row.sheet = state.drawing->SheetOf(n);
      row.table = NoteTableToString(n.table);
      row.style = NoteStyleToString(n.style);
      row.leader_resolved = rn.hasLeader;
      if (n.gdt != 0)
        row.gdt = n.gdt;
      if (n.style == NoteStyle::Fcf) {
        row.fcf = DrawingFcfOf(n.gdt != 0 ? rn.fcf : n.fcf);
        if (n.attachDim != 0)
          row.dim = n.attachDim;
        row.pos = {rn.pos.x, rn.pos.y}; // where it stands
      }
      if (n.style == NoteStyle::Weld)
        row.joint = n.joint;
    }
    return remote::Answer(out);
  }
  if (m == "layout_weld_notes") {
    if (!state.drawing)
      throw std::runtime_error("the active document is not a drawing");
    if (!p.contains("views") || !p.at("views").is_array())
      throw std::runtime_error("views is an array of view ids, the views the "
                               "weld notes go on");
    std::vector<uint64_t> views;
    for (const json& v : p.at("views"))
      views.push_back(v.get<uint64_t>());
    ui::WeldNoteLayoutReport report;
    std::string err;
    if (!ui::LayoutDrawingWeldNotes(state, views, report, &err))
      throw std::runtime_error(err);
    DrawingWeldLayoutAnswer out;
    for (const auto& w : report.placed) {
      DrawingWeldPlacedOnView& row = out.placed.emplace_back();
      row.note = w.note;
      row.view = w.view;
      row.joint = w.joint;
      row.text = w.text;
      row.position = {w.position.x, w.position.y};
    }
    out.unplaced = report.unplaced;
    return remote::Answer(out);
  }
  if (m == "set_weld_note") {
    if (!state.drawing)
      throw std::runtime_error("the active document is not a drawing");
    if (!p.contains("view") || !p.at("view").is_number_unsigned())
      throw std::runtime_error("set_weld_note needs `view`, an id");
    std::vector<uint64_t> joint;
    if (p.contains("joint") && p.at("joint").is_number_unsigned())
      joint = {p.at("joint").get<uint64_t>()};
    else if (p.contains("joint") && p.at("joint").is_array() &&
             !p.at("joint").empty() &&
             std::all_of(p.at("joint").begin(), p.at("joint").end(),
                         [](const json& x) { return x.is_number_unsigned(); }))
      joint = p.at("joint").get<std::vector<uint64_t>>();
    else
      throw std::runtime_error("set_weld_note needs `joint`: the joint "
                               "mate's id, or its path [placement ids..., "
                               "mate id]");
    if (!p.contains("shown") || !p.at("shown").is_boolean())
      throw std::runtime_error("set_weld_note needs `shown`: true or false");
    const uint64_t view = p.at("view").get<uint64_t>();
    ui::WeldNoteLayoutReport report;
    std::string why;
    if (!ui::SetWeldNoteShown(state, view, joint, p.at("shown").get<bool>(),
                              &report, &why))
      throw std::runtime_error(why);
    DrawingWeldNoteAnswer out;
    for (const auto& w : report.placed) {
      DrawingWeldPlaced& row = out.placed.emplace_back();
      row.note = w.note;
      row.joint = w.joint;
      row.text = w.text;
      row.position = {w.position.x, w.position.y};
    }
    if (const DrawingView* dv = state.drawing->FindView(view))
      out.hidden_welds = dv->hiddenWelds;
    return remote::Answer(out);
  }
  if (m == "layout_balloons") {
    if (!state.drawing)
      throw std::runtime_error("the active document is not a drawing");
    if (!p.contains("views") || !p.at("views").is_array())
      throw std::runtime_error("views is an array of view ids, the views the "
                               "balloons go round");
    std::vector<uint64_t> views;
    for (const json& v : p.at("views"))
      views.push_back(v.get<uint64_t>());
    ui::BalloonLayoutReport report;
    std::string err;
    if (!ui::LayoutDrawingBalloons(state, views, report, &err))
      throw std::runtime_error(err);
    DrawingBalloonsAnswer out;
    for (const auto& b : report.placed) {
      DrawingBalloonPlaced& row = out.placed.emplace_back();
      row.note = b.note;
      row.item = b.item;
      row.part = b.part;
      row.view = b.view;
      row.occurrence = b.occurrence;
      row.position = {b.position.x, b.position.y};
    }
    out.unplaced = report.unplaced;
    out.crossings = report.crossings;
    return remote::Answer(out);
  }
  if (m == "add_harness_view") {
    // Everything is read and checked before a tab is switched or the sheet
    // touched: a refusal leaves the world as it was.
    const auto named = [](const json& v, const ui::PartSlot& slot) {
      return v.is_number() ? slot.id == v.get<uint64_t>()
                           : slot.name == v.get<std::string>();
    };
    std::optional<size_t> drawingSlot;
    if (p.contains("drawing")) {
      for (size_t i = 0; i < state.parts.size(); i++)
        if (state.parts[i].kind == ui::DocKind::Drawing &&
            named(p.at("drawing"), state.parts[i]))
          drawingSlot = i;
      if (!drawingSlot)
        SelectDrawing(state, p); // refuses, naming the drawings
    } else if (!state.drawing) {
      throw std::runtime_error("the active document is not a drawing");
    }
    // The assembly: `source`, or every assembly that has the route.
    std::vector<uint64_t> assemblies;
    for (const ui::PartSlot& slot : state.parts)
      if (slot.kind == ui::DocKind::Assembly &&
          (!p.contains("source") || named(p.at("source"), slot)))
        assemblies.push_back(slot.id);
    if (p.contains("source") && assemblies.empty())
      throw std::runtime_error("no assembly named " + p.at("source").dump());
    const json& routeArg = p.at("route");
    std::vector<std::pair<uint64_t, uint64_t>> found; // {assembly, route}
    std::vector<std::string> have;
    for (const uint64_t a : assemblies)
      if (const AssemblyDocument* doc = ui::AssemblyDocById(state, a))
        for (const Route& r : doc->GetRoutes()) {
          have.push_back(std::to_string(r.id) + " '" + r.name + "'");
          if (routeArg.is_number() ? r.id == routeArg.get<uint64_t>()
                                   : r.name == routeArg.get<std::string>())
            found.emplace_back(a, r.id);
        }
    if (found.empty())
      throw std::runtime_error(
          "no route " + routeArg.dump() +
          (p.contains("source") ? " in " + p.at("source").dump() : "") +
          "; routes: " +
          (have.empty() ? std::string("none") : KnownList(have)));
    if (found.size() > 1)
      throw std::runtime_error("route " + routeArg.dump() + " names " +
                               std::to_string(found.size()) +
                               " routes; say which with `source` (an "
                               "assembly) or the route's id");
    ui::HarnessRequest req;
    req.assemblySlot = found[0].first;
    req.route = found[0].second;
    const json& rootArg = p.at("root");
    req.root = rootArg.is_number() ? std::to_string(rootArg.get<uint64_t>())
                                   : rootArg.get<std::string>();
    if (p.contains("scale"))
      req.scale = p.at("scale").get<double>();
    if (p.contains("position"))
      req.position = glm::dvec2(p.at("position").at(0).get<double>(),
                                p.at("position").at(1).get<double>());
    req.tables = p.value("tables", true);
    req.name = p.value("name", std::string{});
    // Asked of the sheet it would land on before switching to it.
    const DrawingDocument* target =
        !drawingSlot ? state.drawing.get()
        : static_cast<int>(*drawingSlot) == state.activePart
            ? state.drawing.get()
            : state.parts[*drawingSlot].drawing.get();
    if (target == nullptr)
      throw std::runtime_error("the active document is not a drawing");
    if (const std::string why =
            ui::WhyHarnessRefused(state, req, target->ActiveSheet());
        !why.empty())
      throw std::runtime_error("add_harness_view: " + why);
    SelectDrawing(state, p);
    ui::HarnessPlaced placed;
    std::string why;
    if (ui::AddHarnessView(state, req, placed, &why) == 0)
      throw std::runtime_error("add_harness_view: " + why);
    DrawingHarnessAnswer out;
    out.id = placed.view;
    out.root = placed.root;
    out.scale = placed.scale;
    out.position = {placed.position.x, placed.position.y};
    out.bbox = {placed.lo.x, placed.lo.y, placed.hi.x, placed.hi.y};
    if (placed.wires != 0) {
      out.wires = placed.wires;
      out.spools = placed.spools;
    }
    return remote::Answer(out);
  }
  if (m == "export_drawing") {
    if (!state.drawing)
      throw std::runtime_error("the active document is not a drawing");
    return remote::Answer(ExportDrawingAnswer(state, p, /*update=*/true));
  }
  if (m == "list_drawing_geometry") {
    // Discovery for dimensioning: the distinct source edges/silhouettes of a
    // view, each with the ref to pass to add_drawing_dim and a summary of its
    // sheet-mm geometry (endpoints, or circle centre + radius).
    if (!state.drawing)
      throw std::runtime_error("the active document is not a drawing");
    const uint64_t viewId = p.at("view").get<uint64_t>();
    const auto it = state.drawingRenders.find(viewId);
    if (it == state.drawingRenders.end())
      throw std::runtime_error("view not projected; call update_drawing first");
    // Deduplicate curves by their source ref (an edge splits into visible +
    // hidden segments): prefer a VISIBLE segment as the representative, and
    // OR `closed` across segments (a bore rim's full sweep may live on one
    // interval while another is a partial arc).
    const Document* srcDoc = nullptr;
    if (const DrawingView* view = state.drawing->FindView(viewId))
      srcDoc = ui::DrawingSourceDocument(state, view->sourceDocId);
    DrawingGeometryAnswer out;
    std::vector<DrawingGeometryRow>& edges = out.geometry;
    std::map<std::string, size_t> seen; // key -> index into `edges`
    for (const drawing::SheetCurve& c : it->second.curves) {
      const bool isEdge = c.edge.IsSet();
      const ElementRef& ref = isEdge ? c.edge : c.silFace;
      if (!ref.IsSet())
        continue;
      const std::string key = std::to_string(c.sourceId) + "|" +
                              (isEdge ? "e|" : "s|") +
                              std::to_string(ref.featureId) + "|" + ref.name;
      // Sets what this segment says and leaves the rest as it was: a
      // representative replaced keeps the keys only the old one had.
      const auto fillGeometry = [&](DrawingGeometryRow& e) {
        e.visible = c.visible;
        if (c.conicRadius > 0.0) {
          e.type = "circle";
          e.center = std::vector<double>{c.conicCenter.x, c.conicCenter.y};
          e.radius = c.conicRadius;
          e.closed = c.closed; // full circle (bore) vs arc (fillet)
        } else if (c.points.size() >= 2) {
          e.type = c.curveType == 0 ? "line" : "curve";
          e.p1 = std::vector<double>{c.points.front().x, c.points.front().y};
          e.p2 = std::vector<double>{c.points.back().x, c.points.back().y};
          // Where the curve reaches, for a ref's `extreme`: a curved
          // outline's top is neither p1 nor p2.
          glm::dvec2 lo(1e30), hi(-1e30);
          for (const glm::dvec2& q : c.points) {
            lo = glm::min(lo, q);
            hi = glm::max(hi, q);
          }
          e.bbox = std::vector<std::vector<double>>{{lo.x, lo.y}, {hi.x, hi.y}};
        }
      };
      const auto found = seen.find(key);
      if (found != seen.end()) {
        DrawingGeometryRow& e = edges[found->second];
        // A later full-sweep segment upgrades `closed`; a visible segment
        // replaces a hidden representative's geometry.
        if (c.conicRadius > 0.0 && c.closed && e.closed)
          e.closed = true;
        if (!e.visible && c.visible) {
          const bool wasClosed = e.closed.value_or(false);
          fillGeometry(e);
          if (e.closed)
            e.closed = *e.closed || wasClosed;
        }
        continue;
      }
      DrawingGeometryRow e;
      e.kind = isEdge ? "edge" : "silhouette";
      e.source_id = c.sourceId;
      e.ref = DrawingGeometryRef{ref.featureId, ref.name};
      // Which feature made THIS element (part sources only): the MappedName
      // encodes it (a hole's rim mentions the Hole feature id), which beats
      // ref.featureId — that is the body's creator, i.e. "Extrude" for every
      // element of the fused body. Prefer the LAST id in the name (the most
      // recent maker); fall back to the body creator.
      if (srcDoc) {
        const Feature* maker = nullptr;
        const auto ids = drawing::MappedNameFeatureIds(ref.name);
        for (auto it2 = ids.rbegin(); it2 != ids.rend() && !maker; ++it2)
          maker = const_cast<Document*>(srcDoc)->FindFeatureById(*it2);
        if (!maker)
          maker = const_cast<Document*>(srcDoc)->FindFeatureById(ref.featureId);
        if (maker)
          e.source_feature =
              DrawingGeometryMaker{maker->TypeName(), maker->GetName()};
      }
      fillGeometry(e);
      seen.emplace(key, edges.size());
      edges.push_back(std::move(e));
    }
    return remote::Answer(out);
  }
  if (m == "add_drawing_dim") {
    // A dry run comes back through this branch for its keys.
    // rpc-params: none
    if (p.value("dry_run", false) && !g_inDryRun) {
      const DrawingDimAdded dry =
          DryRunDrawingAdd<DrawingDimAdded>(state, m, p);
      return remote::Answer(dry);
    }
    if (!state.drawing)
      throw std::runtime_error("the active document is not a drawing");
    const uint64_t viewId = p.at("view").get<uint64_t>();
    if (!state.drawing->FindView(viewId))
      throw std::runtime_error("no such view");
    DrawingDim dim;
    dim.viewId = viewId;
    if (!DrawingDimKindFromString(p.value("kind", std::string("distance")),
                                  dim.kind))
      throw std::runtime_error("unknown dimension kind '" +
                               p.value("kind", std::string()) + "'");
    // refs: [{edge|sil_face: {feature_id, element}, end?, occurrence?}, ...]
    for (const json& rj : p.at("refs"))
      dim.refs.push_back(ParseProjRef(rj, viewId));
    if (p.contains("offset")) {
      const json& o = p.at("offset");
      // A bare number here died as a raw nlohmann type_error ("cannot use
      // at() with number") — the first shape an agent guessed.
      if (!o.is_array() || o.size() != 2 || !o.at(0).is_number() ||
          !o.at(1).is_number())
        throw std::runtime_error(
            "offset is [x, y] in sheet mm (the label's offset from the "
            "dimension's anchor); omit it to auto-place clear of the view");
      dim.labelOffset = {o.at(0).get<double>(), o.at(1).get<double>()};
    } else {
      // No offset given: place the dimension clear of the views, the title
      // block AND the labels already on the sheet (R12 — every below-the-
      // view dim used to land on the same line, and the pile ran into the
      // title block).
      dim.labelOffset = ui::AutoDimOffset(state, dim);
    }
    // A distance is BETWEEN two picks. One was accepted, never resolved, and
    // check_drawing then blamed "an edge consumed upstream" for it.
    if ((dim.kind == DrawingDimKind::Distance ||
         dim.kind == DrawingDimKind::DistanceX ||
         dim.kind == DrawingDimKind::DistanceY) &&
        dim.refs.size() < 2)
      throw std::runtime_error(
          "a " + std::string(p.at("kind").get<std::string>()) +
          " dimension measures between TWO picks (an edge's length is the "
          "distance between the edges or points at its two ends); got " +
          std::to_string(dim.refs.size()));
    // Refused, not added dangling: on a projected view a dimension that does
    // not resolve now never will, and the sheet would carry it as an issue
    // with no way to tell it from one a later edit broke.
    if (state.drawingRenders.contains(dim.viewId) &&
        !ui::ResolveDrawingDim(state, dim).resolved)
      throw std::runtime_error(
          "that dimension does not resolve on the projected view: a pick "
          "names no curve the view drew (list_drawing_geometry gives the "
          "ones it has, each with its ref), or names a silhouette as an "
          "`edge` -- a curve whose kind is silhouette is picked with "
          "`sil_face`");
    ui::SnapshotDrawing(state);
    const uint64_t id = state.drawing->AddDim(dim);
    // Echo the resolved value now (the view is already projected).
    const drawing::ResolvedDim rd =
        ui::ResolveDrawingDim(state, *state.drawing->FindDim(id));
    DrawingDimAdded out;
    out.id = id;
    out.resolved = rd.resolved;
    out.value = rd.value;
    out.text = rd.text;
    out.offset = {dim.labelOffset.x, dim.labelOffset.y};
    KeepForDryRun(out);
    return remote::Answer(out);
  }
  if (m == "remove_drawing_dim") {
    if (!state.drawing)
      throw std::runtime_error("the active document is not a drawing");
    ui::SnapshotDrawing(state);
    if (!state.drawing->RemoveDim(p.at("id").get<uint64_t>())) {
      state.drawingHistory.undo.pop_back();
      throw std::runtime_error("no such dimension");
    }
    return remote::Answer(ProjectEdit{});
  }
  if (m == "list_drawing_dims") {
    if (!state.drawing)
      throw std::runtime_error("the active document is not a drawing");
    DrawingDimsAnswer out;
    for (const DrawingDim& dim : state.drawing->GetDims()) {
      const drawing::ResolvedDim rd = ui::ResolveDrawingDim(state, dim);
      DrawingDimRow& row = out.dims.emplace_back();
      row.id = dim.id;
      row.kind = DrawingDimKindToString(dim.kind);
      row.view = dim.viewId;
      row.resolved = rd.resolved;
      row.value = rd.value;
      row.text = rd.text;
    }
    return remote::Answer(out);
  }
  return std::nullopt;
}

} // namespace remote
