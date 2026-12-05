// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

namespace ui {

struct AppState;

// The Routes section of the assembly's Model panel
// (docs/ui/panels.md#assembly-tab-the-model-panel,
// docs/assemblies/routing.md#in-the-gui): every route with its kind and
// length, a route in error marked with why; the selected one's type, length
// mode, checks (a click frames the worst place), nodes (a via made soft and
// its radius) and a loom's wire table. Every edit is one set_route: one undo
// step, refused with the reason and nothing changed.
void DrawRoutesSection(AppState& state);

} // namespace ui
