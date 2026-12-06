// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// Harness views (docs/drawings/README.md#harness-views): a route's tree
// laid out flat at true length on a drawing sheet, with its wire table and
// its spool and sleeve summary beside it. The layout and the graphics are
// core/drawing/HarnessLayout.h; this is where a view names its route, the
// route is found solved, and the view and its tables are placed.

#include "core/drawing/DrawingDocument.h"
#include "core/drawing/DrawingRender.h"

#include <glm/glm.hpp>

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

struct Route;

namespace ui {

struct AppState;

// The route a harness view draws, solved where its assembly stands: null
// with `why` when the source is not an assembly, the route is gone, or it
// does not build. A route of an assembly not shown this session is solved
// here first (as a variable's edit solves one).
const Route* HarnessRoute(AppState& state, uint64_t assemblySlot,
                          uint64_t routeId, std::string* why);

// A harness view's sheet: its route laid out from its root, drawn at the
// view's scale with its root at the view's position. nullopt with `why`.
std::optional<drawing::SheetView>
HarnessSheetView(AppState& state, const DrawingView& view, std::string* why);

// Its lines' bounds at 1:1, the root at the origin: what placing it reads.
bool HarnessBox(AppState& state, const DrawingView& view, glm::dvec2& lo,
                glm::dvec2& hi);

// The text of a `wires` or `spools` table note on harness view `view`, or
// "" with `why` (the view is not a harness, its route has no wires).
std::string HarnessTableText(AppState& state, const DrawingView* view,
                             NoteTable table, const std::string& caption,
                             std::string* why);

// What add_harness_view and the Add view window's Harness section ask for.
struct HarnessRequest {
  uint64_t assemblySlot = 0;
  uint64_t route = 0;
  std::string root;            // a node's name or id: one of the route's ends
  std::optional<double> scale; // unset: the largest standard fit
  std::optional<glm::dvec2> position; // the root's place, sheet mm
  bool tables = true; // a loom's wire table and spool summary beside it
  std::string name;   // "" = "Harness <route>"
};
struct HarnessPlaced {
  uint64_t view = 0, wires = 0, spools = 0; // ids; 0 = not added
  uint64_t root = 0;
  double scale = 0.0;
  glm::dvec2 position{0.0};
  glm::dvec2 lo{0.0}, hi{0.0}; // the drawing's bounds, words included
};

// Adds a harness view of route `route` of assembly `assemblySlot` to the
// active drawing, laid out from its end `root`, and (`tables`, for a loom)
// its wire table standing on the title block and its spool summary above
// it, or beside it when the two do not stand one above the other. The
// scale, unless given, is the largest standard one at which the drawing,
// its words included, fits the sheet left of the tables; it is centred
// there unless `position` is given. One undo step. Refused, changing
// nothing (0, `why` filled), for a rigid route, a root that is not an end
// (naming the ends), a wire table taller than the sheet holds (naming the
// sheet that does).
uint64_t AddHarnessView(AppState& state, const HarnessRequest& request,
                        HarnessPlaced& placed, std::string* why);
// Why AddHarnessView would refuse `request` on a drawing whose sheet is
// `sheet`, or "": what add_harness_view asks before it switches to the
// drawing it names.
std::string WhyHarnessRefused(AppState& state, const HarnessRequest& request,
                              const Sheet& sheet);

// The routes of assembly `assemblySlot` a harness can be drawn of (hoses
// and cables), and a route's ends, by id with their names: what the Add
// view window lists.
std::vector<std::pair<uint64_t, std::string>>
HarnessRoutes(AppState& state, uint64_t assemblySlot);
std::vector<std::pair<uint64_t, std::string>>
HarnessEnds(AppState& state, uint64_t assemblySlot, uint64_t routeId);

} // namespace ui
