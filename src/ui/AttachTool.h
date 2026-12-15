// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// The Attach command (docs/assemblies/README.md#attaching-in-the-gui): one
// occurrence made to ride on another where it stands, picked in the viewport
// or the Model panel, seated where it stands, on two faces of its parent or
// on the hole under it. The edit itself is ui::AttachOccurrence
// (ui/FlexibleActions.h), which the attach_occurrence RPC is too.

#include "core/ElementMap.h" // ElementRef

#include <cstdint>
#include <string>
#include <vector>

class AssemblyDocument;

namespace ui {

struct AppState;
struct SelectionItem;

enum class AttachSeatMode {
  Stands, // its offset in the parent's frame
  Faces,  // seated on a flat face and the round face centring it
  Hole,   // seated on the hole under it, as a placed fastener is
};

struct AttachSession {
  bool open = false;
  // The assembly it was opened on: a tab switch ends it.
  const AssemblyDocument* assembly = nullptr;
  uint64_t rider = 0;
  uint64_t parent = 0; // 0 = not picked yet
  AttachSeatMode mode = AttachSeatMode::Stands;
  // On two faces: the flat face it bears on and the round one centring it,
  // both on `parent` (down `innerPath` into a sub-assembly).
  ElementRef face;
  ElementRef axis;
  // Each in words, as the window names it: "flat face of 'Plate'".
  std::string faceWords;
  std::string axisWords;
  std::vector<uint64_t> innerPath;
  // Why Attach is refused as the picks stand ("" = it is offered), asked
  // again whenever they or the assembly change.
  std::string why;
  uint64_t checkedKey = 0;
};

AttachSession& AttachSessionOf(AppState& state);
[[nodiscard]] bool AttachToolOpen(const AppState& state);
// Opens the session on `rider`; 0 seeds it from the selection: the first
// selected occurrence rides, a second is what it rides on. With nothing
// selected it asks for the rider first.
void OpenAttachTool(AppState& state, uint64_t rider);
void CloseAttachTool(AppState& state);
// Whether the armed pick takes a whole occurrence (the rider or the parent):
// the Model panel's rows answer it then, as the viewport does.
[[nodiscard]] bool AttachToolWantsOccurrence(const AppState& state);
// Routed from SlotPickClicked for kAttachToolSlot, and from an occurrence's
// row while AttachToolWantsOccurrence.
void AttachToolPicked(AppState& state, const SelectionItem& item);
void SetAttachSeatMode(AppState& state, AttachSeatMode mode);
// Attaches as the picks stand: one undo step, then the session closes.
// False, with the session's `why` set and nothing changed, when refused.
bool ApplyAttachTool(AppState& state);
void DrawAttachToolWindow(AppState& state);

} // namespace ui
