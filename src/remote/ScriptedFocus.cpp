// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/ScriptedFocus.h"

#include <algorithm>

namespace remote {

namespace {

// What a person did, as against the pointer's position, a release, or an
// event the test engine left for the next frame.
bool IsPress(const ImGuiInputEvent& e) {
  if (e.AddedByTestEngine)
    return false;
  switch (e.Type) {
  case ImGuiInputEventType_Key:
    return e.Key.Down;
  case ImGuiInputEventType_Text:
    return true;
  case ImGuiInputEventType_MouseButton:
    return e.MouseButton.Down;
  case ImGuiInputEventType_MouseWheel:
    return true;
  default:
    return false;
  }
}

} // namespace

ImGuiInputTextState* FocusedTextField() {
  const ImGuiID active = ImGui::GetActiveID();
  return active == 0 ? nullptr : ImGui::GetInputTextState(active);
}

void ScriptedFocus::TakeQueue() {
  ImGuiContext& g = *ImGui::GetCurrentContext();
  for (const ImGuiInputEvent& e : g.InputEventsQueue)
    m_kept.push_back(e);
  g.InputEventsQueue.resize(0);
}

void ScriptedFocus::GiveBack() {
  ImGuiContext& g = *ImGui::GetCurrentContext();
  TakeQueue(); // behind what was kept: the order they came in
  g.InputEventsQueue.swap(m_kept);
  m_release = Release::None;
}

void ScriptedFocus::BeforeNewFrame(bool actionRunning, ImVec2 pointer) {
  ImGuiContext& g = *ImGui::GetCurrentContext();
  ImGuiIO& io = ImGui::GetIO();

  // A focus that moved last frame is the last input's doing.
  const ImGuiInputTextState* field = FocusedTextField();
  const ImGuiID id = field != nullptr ? field->ID : 0;
  if (id != m_field) {
    m_field = id;
    m_scripts = id != 0 && m_scriptLast;
  }

  if (actionRunning) {
    if (m_release != Release::None)
      GiveBack();
    m_scriptLast = true;
    return;
  }
  if (m_release == Release::EscapeDown) {
    TakeQueue();
    io.AddKeyEvent(ImGuiKey_Escape, false);
    m_release = Release::EscapeUp;
    return;
  }
  if (m_release == Release::EscapeUp) {
    GiveBack();
    m_scriptLast = false;
    return;
  }

  const ImGuiInputEvent* first =
      std::find_if(g.InputEventsQueue.begin(), g.InputEventsQueue.end(),
                   [](const ImGuiInputEvent& e) { return IsPress(e); });
  if (first == g.InputEventsQueue.end())
    return;
  const ImGuiInputEvent press = *first; // a copy: the queue grows below
  const bool pointing = press.Type == ImGuiInputEventType_MouseButton ||
                        press.Type == ImGuiInputEventType_MouseWheel;
  if (pointing) {
    // The script left ImGui's pointer where it last clicked, and the backend
    // reports the real one only when it moves: a click without a move would
    // land there.
    if (m_scriptLast) {
      ImGuiInputEvent at;
      at.Type = ImGuiInputEventType_MousePos;
      at.Source = ImGuiInputSource_Mouse;
      at.EventId = g.InputEventsNextEventId++;
      at.MousePos.PosX = pointer.x;
      at.MousePos.PosY = pointer.y;
      at.MousePos.MouseSource = ImGuiMouseSource_Mouse;
      g.InputEventsQueue.push_front(at);
    }
    // ImGui does the rest, as for any field: a click in it keeps the focus,
    // now the person's, and a click elsewhere takes it.
    if (press.Type == ImGuiInputEventType_MouseButton)
      m_scripts = false;
  } else if (m_scripts && !(press.Type == ImGuiInputEventType_Key &&
                            press.Key.Key == ImGuiKey_Escape)) {
    TakeQueue();
    io.AddKeyEvent(ImGuiKey_Escape, true);
    m_release = Release::EscapeDown;
  }
  m_scriptLast = false;
}

} // namespace remote
