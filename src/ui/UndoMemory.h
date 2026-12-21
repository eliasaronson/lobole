// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// How far undo goes (docs/ui/README.md#how-far-undo-goes): bounded by the
// memory the steps hold, over every tab together, not by their number -- a
// step costs a bracket next to nothing and a car a snapshot.

#include <cstddef>
#include <cstdint>

namespace ui {

struct AppState;

// What the steps may hold: the `undo_memory_mb` setting, or with none (0) a
// sixteenth of the memory this instance may use (fem::MemoryCeilingBytes).
// 0: no bound, where the platform does not say what that is.
uint64_t UndoMemoryLimit(const AppState& state);

// About what the undo and redo steps of every tab hold.
size_t UndoMemoryHeld(AppState& state);

// Holds the steps to UndoMemoryLimit: the oldest actions go first, whichever
// tab they were made in, and one made of steps in several tabs (a fastener
// and the holes it drilled) goes whole. The newest never goes. Once a tick,
// between requests: nothing may hold a mark into a history across it. Next to
// nothing when no step was made since. The steps dropped.
size_t TrimUndoHistory(AppState& state);

} // namespace ui
