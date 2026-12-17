// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "imgui.h"
#include "imgui_internal.h" // ImGuiInputEvent

namespace remote {

// The text field with the keyboard focus, or null.
ImGuiInputTextState* FocusedTextField();

// Whose the text field with the focus is: a script's `item_click` leaves one
// focused for its next call (docs/ui/README.md#typing-from-a-script), and a
// focus nobody is sitting at must not take what the person at the window
// does next. So a key of theirs ends the script's edit first, as Escape
// does, and then goes where it would have gone without the script.
//
// It sees the backend's events before ImGui does, one call a frame.
class ScriptedFocus {
public:
  // Between the backends' NewFrame and ImGui::NewFrame. `actionRunning`: a
  // ui_action is in the test engine, which drops the backend's events
  // itself. `pointer`: where the real pointer is.
  void BeforeNewFrame(bool actionRunning, ImVec2 pointer);

  // A script's text field has the focus.
  bool Holds() const { return m_scripts; }

private:
  // Ending the script's edit: Escape down, Escape up, then the person's own
  // events, each in a frame of its own.
  enum class Release { None, EscapeDown, EscapeUp };

  void TakeQueue();
  void GiveBack();

  ImGuiID m_field = 0;       // the focused text field, as of last frame
  bool m_scripts = false;    // ...and a script put the focus there
  bool m_scriptLast = false; // the last input was a script's
  Release m_release = Release::None;
  ImVector<ImGuiInputEvent> m_kept; // the person's events meanwhile
};

} // namespace remote
