// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "ui/AppState.h"

#include <cstddef>
#include <functional>
#include <string>

namespace ui {

// "Save / Discard / Cancel" before an action that would drop unsaved work
// (docs/versioning/README.md#the-unsaved-changes-prompt): closing the window,
// File > New, every open and reload a PERSON starts. One function holds the
// action, one modal asks, whichever button it was.
//
// Only an instance that asks (AppState::unsaved.asks, the person's visible
// window) holds anything. Everywhere else, and for an RPC, which calls the
// open directly, nothing here is ever up.

// Runs `go` now when nothing is unsaved; otherwise holds it until the person
// answers. `doing` finishes "Save them before ...?": "closing Loböle",
// "opening plate.lob". `go` returns false when it did not put another
// document in place, so autosave protects the old one again. Ignored while
// another action is already held, so check the return when that matters.
bool AfterUnsaved(AppState& state, std::string doing,
                  std::function<bool(AppState&)> go);

// The same for an action whose result a save now would write over (a merge
// being finished): no Save button, and `why` says so.
bool AfterUnsavedNoSave(AppState& state, std::string doing, std::string why,
                        std::function<bool(AppState&)> go);

// The window's close button and File > Exit: ends the app
// (AppState::quit) when nothing is unsaved or the person has answered.
// Takes the place of any other held action.
void RequestQuit(AppState& state);

// Is the prompt itself on screen? The other modals give way to it: two
// opened in one frame replace each other.
[[nodiscard]] bool UnsavedPromptUp(const AppState& state);

// How many documents hold edits since the last save or open. 0 with the
// project dirty: only the project's own (tab folders, variables, a rename).
[[nodiscard]] size_t DirtyDocumentCount(AppState& state);

// Keeps Escape from reaching the tools behind the prompt. Once a frame,
// before any panel draws.
void ClaimUnsavedPromptKeys(const AppState& state);

void DrawUnsavedPrompt(AppState& state);

} // namespace ui
