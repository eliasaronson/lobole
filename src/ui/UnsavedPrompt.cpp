// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/UnsavedPrompt.h"

#include "common/Logger.h"
#include "core/io/Autosaver.h"
#include "ui/DocumentSlots.h"
#include "ui/FileDialogs.h"
#include "ui/ProjectActions.h"

#include "imgui.h"
#include "imgui_internal.h" // SetKeyOwner

#include <filesystem>
#include <utility>

namespace ui {

namespace {

constexpr const char* kTitle = "Unsaved changes###UnsavedPrompt";

// The action goes on: the state is cleared first, since it may hold another.
void Continue(AppState& state) {
  const std::function<bool(AppState&)> go = std::move(state.unsaved.go);
  state.unsaved.Clear();
  if (go && !go(state))
    KeepDiscardedWork(state); // nothing was replaced: autosave it again
}

bool Hold(AppState& state, UnsavedPrompt request) {
  UnsavedPrompt& u = state.unsaved;
  if (u.asks && ProjectDirty(state))
    SettleUnchangedDocuments(state);
  if (!u.asks || !ProjectDirty(state)) {
    request.go(state);
    return true;
  }
  if (u.go && !request.quits)
    return false; // one question at a time
  request.asks = true;
  // A save already waiting on its own question goes on waiting; what
  // follows it is the newer request.
  request.saving = u.saving;
  u = std::move(request);
  return true;
}

// A save that asked its own question (changed on disk, a lossy open) has
// been answered, or has not.
void PumpWaitingSave(AppState& state) {
  UnsavedPrompt& u = state.unsaved;
  if (!u.saving)
    return;
  if (state.lastSave.outcome == SaveOutcome::Asking) {
    if (state.diskChangeBlockedSave || state.lossySaveBlocked)
      return;            // its modal is up
    state.lastSave = {}; // taken down without an answer: not saved
  }
  u.saving = false;
  switch (state.lastSave.outcome) {
  case SaveOutcome::Saved:
    Continue(state);
    break;
  case SaveOutcome::Failed:
    u.error = state.lastSave.error; // back to the prompt, saying why
    break;
  default:
    u.Clear(); // not saved, by choice: the action is dropped
  }
}

} // namespace

bool AfterUnsaved(AppState& state, std::string doing,
                  std::function<bool(AppState&)> go) {
  UnsavedPrompt request;
  request.doing = std::move(doing);
  request.go = std::move(go);
  return Hold(state, std::move(request));
}

bool AfterUnsavedNoSave(AppState& state, std::string doing, std::string why,
                        std::function<bool(AppState&)> go) {
  UnsavedPrompt request;
  request.doing = std::move(doing);
  request.whyNoSave = std::move(why);
  request.go = std::move(go);
  return Hold(state, std::move(request));
}

void RequestQuit(AppState& state) {
  UnsavedPrompt request;
  request.doing = "closing Loböle";
  request.quits = true;
  request.go = [](AppState& s) {
    if (s.quit)
      s.quit();
    return true;
  };
  // Nothing is drawn any more on a device that could not be rebuilt, so
  // nothing can ask; the work was autosaved when it was lost.
  if (state.renderer.backstop) {
    request.go(state);
    return;
  }
  Hold(state, std::move(request));
}

bool UnsavedPromptUp(const AppState& state) {
  return state.unsaved.go != nullptr && !state.unsaved.saving;
}

size_t DirtyDocumentCount(AppState& state) {
  if (state.parts.empty())
    return state.document &&
                   state.document->SaveStamp() != state.lastSavedVersion
               ? 1
               : 0;
  size_t n = 0;
  for (size_t i = 0; i < state.parts.size(); i++)
    n += SlotDirty(state, i) ? 1 : 0;
  return n;
}

void ClaimUnsavedPromptKeys(const AppState& state) {
  // Escape is Cancel and nothing else: behind the modal it would also
  // cancel a feature preview, leave a sketch or clear the selection, which
  // read the key without asking whether a modal is up.
  if (UnsavedPromptUp(state))
    ImGui::SetKeyOwner(ImGuiKey_Escape, ImHashStr(kTitle),
                       ImGuiInputFlags_LockUntilRelease);
}

void DrawUnsavedPrompt(AppState& state) {
  PumpWaitingSave(state);
  UnsavedPrompt& u = state.unsaved;
  if (!UnsavedPromptUp(state))
    return;
  // Saved or replaced from elsewhere (Ctrl+S, an RPC): nothing left to ask.
  if (!ProjectDirty(state)) {
    Continue(state);
    return;
  }
  if (!ImGui::IsPopupOpen(kTitle))
    ImGui::OpenPopup(kTitle);
  ImGui::SetNextWindowSize(ImVec2(ImGui::GetFontSize() * 28.0f, 0),
                           ImGuiCond_Appearing);
  if (!ImGui::BeginPopupModal(kTitle, nullptr,
                              ImGuiWindowFlags_AlwaysAutoResize))
    return;

  const bool neverSaved = state.projectPath.empty();
  const std::string name =
      neverSaved ? std::string("This project")
                 : std::filesystem::path(state.projectPath).stem().string();
  const size_t documents = DirtyDocumentCount(state);
  std::string what = name;
  if (neverSaved)
    what += " has never been saved, and";
  what += " has unsaved changes";
  if (documents > 0)
    what += " in " + std::to_string(documents) +
            (documents == 1 ? " document" : " documents");
  what += ".";

  ImGui::PushTextWrapPos(ImGui::GetFontSize() * 27.0f);
  ImGui::TextUnformatted(what.c_str());
  ImGui::Spacing();
  if (u.whyNoSave.empty())
    ImGui::Text("Save them before %s?", u.doing.c_str());
  else
    ImGui::TextUnformatted(u.whyNoSave.c_str());
  if (!u.error.empty()) {
    ImGui::Spacing();
    ImGui::TextColored(ImVec4(0.95f, 0.45f, 0.45f, 1.0f), "Not saved: %s",
                       u.error.c_str());
  }
  ImGui::PopTextWrapPos();
  ImGui::Spacing();

  bool save = false, discard = false;
  if (u.whyNoSave.empty()) {
    save = ImGui::Button(neverSaved ? "Save...###unsaved_prompt_save"
                                    : "Save###unsaved_prompt_save");
    ImGui::SetItemDefaultFocus();
    ImGui::SameLine();
  }
  discard = ImGui::Button("Discard###unsaved_prompt_discard");
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("Go on without saving. The changes are gone: their "
                      "autosave is deleted too.");
  ImGui::SameLine();
  const bool cancel = ImGui::Button("Cancel###unsaved_prompt_cancel") ||
                      ImGui::IsKeyPressed(ImGuiKey_Escape, ImGuiInputFlags_None,
                                          ImHashStr(kTitle));

  if (save || discard || cancel)
    ImGui::CloseCurrentPopup();
  ImGui::EndPopup();

  if (cancel) {
    u.Clear();
  } else if (discard) {
    LOG_INFO("Unsaved changes to {} discarded before {}",
             neverSaved ? "a never-saved project" : state.projectPath, u.doing);
    DiscardWork(state);
    Continue(state);
  } else if (save) {
    u.error.clear();
    u.saving = true;
    SaveProjectAction(state); // leaves how it ended in state.lastSave
    PumpWaitingSave(state);
  }
}

} // namespace ui
