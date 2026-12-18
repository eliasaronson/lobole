// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// The Opening command (docs/assemblies/routing.md#openings-in-the-gui): pick
// the panel, then what passes through it -- a route or a part, clicked in
// the viewport or chosen from the lists -- and the outline it would cut is
// drawn on the panel's face before it is added. While a route is dragged
// (its live run, ui/RouteLive.h), every opening it passes is drawn where the
// run now crosses; the cut is written on release, as the route's part is.
// The edits themselves are ui/OpeningActions.h.

#include "core/Occurrence.h"

#include <glm/glm.hpp>

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

struct LineVertex3D;

namespace ui {

struct AppState;
struct SelectionItem;

struct OpeningSession {
  bool open = false;
  // The opening being changed (its id), or 0 for a new one.
  uint64_t editing = 0;
  uint64_t panel = 0; // the panel's occurrence; 0 until picked
  std::vector<uint64_t> panelPath;
  std::vector<OpeningThrough> through;
  std::optional<OpeningShape> shape;
  // The gap all round: derived from what passes until the person types one
  // (a route's own clearance_mm, else a tenth of what passes across).
  double clearanceMm = 0.0;
  bool clearanceTyped = false;
  std::string why;    // why Add is refused, or the last refusal
  std::string status; // what the last Add did

  // An outline drawn on the panel's face: a closed polyline in the
  // assembly's frame, and what it was drawn for.
  struct Preview {
    uint64_t key = 0;
    std::vector<std::vector<glm::dvec3>> loops;
    std::string error;
  };
  Preview candidate;                  // the tool's opening
  std::map<uint64_t, Preview> moving; // each opening a live run passes
};

OpeningSession& OpeningSessionOf(AppState& state);
[[nodiscard]] bool OpeningToolOpen(const AppState& state);
void OpenOpeningTool(AppState& state);
// The tool on opening `id` of the active assembly: its fields to change.
void EditOpeningInTool(AppState& state, uint64_t id);
void CloseOpeningTool(AppState& state);
// Routed from SlotPickClicked: the first pick is the panel, each after it a
// route or a part let through (a second click on one takes it out).
void OpeningToolPicked(AppState& state, const SelectionItem& item);
// The opening the tool would add or set.
[[nodiscard]] Opening OpeningFromTool(AppState& state);
// Adds it (or sets the one edited): one undo step, solved off the frame
// (docs/assemblies/routing.md#route-edits-off-the-frame); the session's
// `status` or `why` says how it went. False when refused at once.
bool ApplyOpeningTool(AppState& state);
void DrawOpeningToolWindow(AppState& state);

// Every frame on an assembly tab: the tool's preview when its opening
// changed, and while routes are live-dragged each opening they pass drawn
// where the live run crosses (solved again when a live run moved).
void UpdateOpeningPreviews(AppState& state);
// The previews, on top of the model.
void AppendOpeningOverlay(AppState& state, std::vector<LineVertex3D>& lines);

} // namespace ui
