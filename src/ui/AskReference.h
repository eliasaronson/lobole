// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// "Ask about this" (docs/ui/terminal.md#ask-about-this): the thing clicked in
// the viewport, as one line a person can read and an agent can act on, typed
// into the terminal panel for the person to finish.

#include <string>
#include <string_view>

namespace ui {

struct AppState;
struct SelectionItem;

// A name from the document as it may stand in that line. A project can come
// from someone else, so only letters, digits and plain punctuation are kept:
// no control, invisible or direction character, nothing a shell or an
// agent's prompt acts on, 40 characters at most. "unnamed" when nothing is
// left.
[[nodiscard]] std::string PlainName(std::string_view name);

// The line for a clicked item, ending in a space for the question. "" with
// `why` set when it was not clicked in the viewport, or the geometry has
// changed since.
[[nodiscard]] std::string
AskReference(AppState& state, const SelectionItem& item, std::string* why);

// Whether a part tab's face, edge and body have a context menu: its one entry
// is Ask about this, which a build without the terminal does not have.
[[nodiscard]] bool ElementMenuOffered();

// The menu entry for `item`, greyed with the reason when there is no line for
// it. True when it was chosen and the model had changed meanwhile: the caller
// opens its menu again, which then says so. Draws nothing in a build without
// the terminal.
bool DrawAskMenuItem(AppState& state, const SelectionItem& item);

// The menu a right click on a part tab asked for (state.elementMenu). Drawn
// once a frame, after viewport input.
void DrawViewportElementMenu(AppState& state);

} // namespace ui
