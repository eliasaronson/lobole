// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "ui/AppState.h"

#include <string>
#include <string_view>
#include <vector>

namespace ui {

// Draws the icon toolbar row. Called inside the dockspace host window, above
// the DockSpace (see DockLayout).
void DrawToolbar(AppState& state);

// The background-import progress modal. Drawn by DockLayout at host-window
// level rather than by a toolbar: the toolbar shown depends on the active
// tab, and an import CHANGES the active tab while it runs (see the comment on
// the definition).
// A flyout group of the bar: one button showing the tool last used from it,
// and a caret that opens the rest. Each tool keeps its own "###tb_*" id.
struct ToolbarGroup {
  std::string id;                 // the group's ImGui id ("<id>/###more")
  std::vector<std::string> tbIds; // "###tb_*", in flyout order
};
// The command groups drawn so far, in bar order: what a test or a gate walks
// instead of keeping its own list of which tool sits in which flyout.
std::vector<ToolbarGroup> ToolbarGroups();
// Puts a grouped tool on its group's face, so its "###tb_*" id is a button
// from the next frame on. False when no group holds that id (it is a plain
// button, or its bar has not been drawn). This is what lets a script or a
// test name the TOOL without knowing where it sits.
bool RevealToolbarButton(std::string_view tbId);

void DrawImportModal(AppState& state);
void DrawCamRefusalModal(AppState& state);

} // namespace ui
