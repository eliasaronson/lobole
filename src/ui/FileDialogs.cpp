// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/FileDialogs.h"
#include "ui/AssemblyActions.h"
#include "ui/DerivedActions.h"
#include "ui/ImportJob.h"
#include "ui/MotionActions.h"
#include "ui/OpenJob.h"
#include "ui/ProjectImportJob.h"
#include "ui/SimExport.h"
#include "ui/SimulationView.h"
#include "ui/StepExport.h"
#include "ui/StlExport.h"
#include "ui/ThreeMfExport.h"

#include "cad/CADKernel.h"
#include "cad/OccSignals.h"
#include "common/Logger.h"
#include "common/Platform.h"
#include "common/Watchdog.h"
#include "core/io/Autosaver.h"
#include "core/io/CrashReports.h"
#include "core/io/ImportFormats.h"
#include "core/io/Serialization.h"
#include "ui/DocumentSlots.h"
#include "ui/DrawingActions.h"
#include "ui/HistoryPanel.h"
#include "ui/ImportActions.h"
#include "ui/ProjectActions.h"
#include "ui/UnsavedPrompt.h"
#include "ui/ViewActions.h"

#include "imgui.h"
#include "imgui_internal.h" // SetKeyOwner, GetTopMostPopupModal

#include <algorithm>
#include <chrono>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <iterator>
#include <optional>

#ifdef HAVE_NATIVEFILEDIALOG
#include <nfd.h>

namespace {
// A native dialog blocks the main thread for as long as the user keeps it
// open. The watchdog names that wait instead of reporting it as a hang with a
// stack; the label covers the dialog call only, not what is done with the
// answer afterwards.
template <class F> auto InDialog(F&& call) {
  const watchdog::Label label("file dialog", /*wantStack=*/false);
  return call();
}
} // namespace
#endif

namespace ui {

namespace {

constexpr const char* kSaveErrorTitle = "Not saved###SaveError";

// ---------------------------------------------------------------------------
// Shared pieces, compiled in every build: the recovery modal and the ImGui
// fallback browser. The NFD build ALSO needs the browser — on a system
// without GSettings schemas (bare NixOS env), GLib calls abort() the moment
// a GTK file chooser opens, so native dialogs must be probed before use.
// ---------------------------------------------------------------------------

// Whether there is anything at all to write.
//
// NOT `!state.document`, which is what Save and Save As guarded on until
// 2026-09-01. A project is more than its active tab, and `state.document` is
// NULL on an assembly or a drawing tab — AddAssembly and AddDrawing null it,
// because those tabs hold a different kind of document. So the guard meant
// Save and Save As did nothing, silently, anywhere except a part tab: you
// could build a whole assembly, press Ctrl+S, and get no dialog, no file and
// no message. Open Project was unaffected, which is why it looked like a
// dialog bug rather than a save bug.
//
// `SaveProject` itself never needed this — it walks the slots and writes every
// document, and works perfectly well from any tab.
bool NothingToSave(const AppState& state) {
  return state.parts.empty() && !state.document && !state.assembly &&
         !state.drawing;
}

// Container-aware GUI open: ui::OpenProject handles both project forms
// (directory with project.json, flat single-document file) — unlike
// OpenProjectFile above, which predates multi-document projects and is now
// only right for recovery sidecars (always flat).
// Off the frame, with a progress bar when it is slow (ui/OpenJob.h); the job
// marks the project opened once it has been adopted.
bool OpenPickedProject(AppState& state, const std::string& path) {
  std::string error;
  if (StartOpenProject(state, path, &error))
    return true;
  state.openError = "Could not open " + path + ": " + error;
  LOG_ERROR("{}", state.openError);
  return false;
}

// Every save a person starts ends here, and leaves how it ended in
// `state.lastSave` for an action waiting on it (ui/UnsavedPrompt.h).
void SaveTo(AppState& state, const std::string& path, bool overwrite = false,
            bool overwriteLossy = false) {
  std::string error;
  if (SaveProject(state, path, &error, overwrite, overwriteLossy)) {
    MarkProjectSaved(state, path);
    state.lastSave = {SaveOutcome::Saved, ""};
    return;
  }
  LOG_ERROR("Failed to save project: {}", error);
  state.lastSave = {state.diskChangeBlockedSave || state.lossySaveBlocked
                        ? SaveOutcome::Asking
                        : SaveOutcome::Failed,
                    error};
}

// Called where a save a person started returns: one that failed says why on
// screen ("Not saved", DrawSaveErrorModal), unless the unsaved-changes prompt
// is waiting on it and says so itself.
void ReportSave(AppState& state) {
  state.saveError.clear();
  if (state.lastSave.outcome != SaveOutcome::Failed || state.unsaved.saving)
    return;
  state.saveError = state.lastSave.error.empty() ? "the save gave no reason"
                                                 : state.lastSave.error;
}

// What the fallback browser is for: File > Import's CAD files, or File >
// Open File's documents (a static rather than AppState: one browser, one
// purpose at a time).
bool g_browserOpensDocuments = false;

void UpdateDirectoryContents(AppState& state) {
  state.directoryContents.clear();

  try {
    if (std::filesystem::exists(state.currentPath) &&
        std::filesystem::is_directory(state.currentPath)) {
      if (state.currentPath != "." && state.currentPath != "/" &&
          state.currentPath.find("..") == std::string::npos) {
        state.directoryContents.push_back("..");
      }

      for (const auto& entry :
           std::filesystem::directory_iterator(state.currentPath)) {
        std::string filename = entry.path().filename().string();

        if (entry.is_directory()) {
          state.directoryContents.push_back("[DIR] " + filename);
        } else {
          std::string ext = entry.path().extension().string();
          std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);

          if (g_browserOpensDocuments) {
            if (ext == ".json")
              state.directoryContents.push_back("[DOC] " + filename);
          } else if (interchange::FormatOf(filename) !=
                         interchange::ImportFormat::None ||
                     ext == ".dxf" || ext == ".svg") {
            state.directoryContents.push_back("[CAD] " + filename);
          } else {
            state.directoryContents.push_back(filename);
          }
        }
      }
    }
  } catch (const std::exception& e) {
    LOG_ERROR("Error reading directory '{}': {}", state.currentPath, e.what());
    state.directoryContents.push_back("Error reading directory");
  }

  std::sort(state.directoryContents.begin(), state.directoryContents.end());
}

void OpenBrowserFallback(AppState& state, bool documents = false) {
  g_browserOpensDocuments = documents;
  state.showFileBrowser = true;
  if (state.currentPath.empty() ||
      !std::filesystem::is_directory(state.currentPath)) {
    state.currentPath = std::filesystem::current_path().string();
  }
  UpdateDirectoryContents(state);
}

// When the autosave of `project` was last written: its single file, or the
// newest document of its directory. 0 when there is none.
int64_t AutosaveWritten(const std::string& project) {
  namespace fs = std::filesystem;
  std::error_code ec;
  fs::file_time_type newest = fs::file_time_type::min();
  const auto take = [&](const fs::path& p) {
    const auto t = fs::last_write_time(p, ec);
    if (!ec && t > newest)
      newest = t;
  };
  if (fs::is_regular_file(Autosaver::SidecarPath(project), ec))
    take(Autosaver::SidecarPath(project));
  const fs::path dir(Autosaver::SidecarDir(project));
  if (fs::is_directory(dir, ec))
    for (auto it = fs::recursive_directory_iterator(
             dir, fs::directory_options::skip_permission_denied, ec);
         it != fs::recursive_directory_iterator(); it.increment(ec)) {
      if (ec)
        break;
      if (it->is_regular_file(ec))
        take(it->path());
    }
  if (newest == fs::file_time_type::min())
    return 0;
  return std::chrono::duration_cast<std::chrono::seconds>(
             std::chrono::file_clock::to_sys(newest).time_since_epoch())
      .count();
}

// The picked project has an autosave newer than its saved form: work a
// session autosaved and never saved. What ended that session is not known
// here -- a crash, a stop (a kill, a logout) and an RPC that opened another
// project over it all leave one -- so the text says what is known: when it was
// written, and that it was never saved
// (docs/versioning/README.md#autosave-and-recovery).
void DrawRecoveryModal(AppState& state) {
  if (state.recoveryOffer.empty())
    return;
  if (!ImGui::IsPopupOpen("Recover autosave?"))
    ImGui::OpenPopup("Recover autosave?");
  if (ImGui::BeginPopupModal("Recover autosave?", nullptr,
                             ImGuiWindowFlags_AlwaysAutoResize)) {
    const size_t documents =
        Autosaver::RecoverableDocuments(state.recoveryOffer).size();
    Autosaver::UnsavedSlot when;
    when.modifiedUnix = AutosaveWritten(state.recoveryOffer);
    const std::string written = UnsavedWorkTime(when);
    if (documents > 0) {
      // A project with several documents autosaves one file each (F10), so
      // say how much is on offer rather than implying a single file.
      ImGui::TextWrapped(
          "%zu document%s of\n%s\n%s changes that were autosaved at %s and "
          "never saved. Recover them?",
          documents, documents == 1 ? "" : "s", state.recoveryOffer.c_str(),
          documents == 1 ? "has" : "have", written.c_str());
    } else {
      ImGui::TextWrapped("%s\nhas changes that were autosaved at %s and never "
                         "saved. Recover them?",
                         state.recoveryOffer.c_str(), written.c_str());
    }
    ImGui::TextDisabled("The session that made them ended without saving: a "
                        "crash, or a stop or restart.");
    if (ImGui::Button("Recover autosave")) {
      if (documents > 0) {
        // Open the project and lay the autosaved documents over it — NOT
        // open a sidecar as if it were the project, which on a multi-part
        // project would replace it with one part.
        std::string error;
        if (!RecoverProject(state, state.recoveryOffer, &error)) {
          LOG_ERROR("Could not recover the project: {}", error);
          KeepDiscardedWork(state);
        }
      } else {
        std::string error;
        if (OpenProjectFile(state, Autosaver::SidecarPath(state.recoveryOffer),
                            &error))
          MarkProjectRecovered(state, state.recoveryOffer);
        else {
          LOG_ERROR("Could not recover the autosave: {}", error);
          KeepDiscardedWork(state);
        }
      }
      state.recoveryOffer.clear();
      ImGui::CloseCurrentPopup();
    }
    ImGui::SameLine();
    if (ImGui::Button("Open saved file")) {
      if (!OpenPickedProject(state, state.recoveryOffer))
        KeepDiscardedWork(state);
      Autosaver::Clear(state.recoveryOffer); // explicit discard
      state.recoveryOffer.clear();
      ImGui::CloseCurrentPopup();
    }
    ImGui::EndPopup();
  }
}

// What a session that ended badly left, back in front of the user: its
// project with the autosaves laid over it, or — for a project never saved —
// the copy of the unsaved slot its report kept (the live slot is this
// session's to overwrite). Dirty either way: the recovered work is unsaved.
bool RecoverFromReport(AppState& state, const crash::Report& report,
                       std::string* error) {
  namespace fs = std::filesystem;
  std::error_code ec;
  const fs::path copies = report.dir / "autosave";
  if (!report.project.empty()) {
    if (!Autosaver::RecoverableDocuments(report.project).empty())
      return RecoverProject(state, report.project, error);
    const fs::path live = Autosaver::SidecarPath(report.project);
    const fs::path copy = copies / live.filename();
    const fs::path from =
        Autosaver::HasNewerAutosave(report.project) ? live : copy;
    if (!fs::exists(from, ec)) {
      *error = "the autosave of " + report.project + " is gone";
      return false;
    }
    if (!OpenProjectFile(state, from.string(), error))
      return false;
    MarkProjectRecovered(state, report.project);
    return true;
  }
  // The dead session's own slot, by the name the report kept -- never this
  // session's name for it, which is a different instance's (Autosaver.h).
  fs::path copy;
  for (const std::string& name : report.autosaves)
    if (name.ends_with(".json") && name.find('/') == std::string::npos &&
        Autosaver::IsUnsavedSlot(name))
      copy = copies / name;
  if (copy.empty() || !fs::exists(copy, ec)) {
    *error = "that session's project was never saved and had several "
             "documents, which cannot be reopened from their autosaves; "
             "they are in " +
             copies.string();
    return false;
  }
  if (!OpenProjectFile(state, copy.string(), error))
    return false;
  MarkProjectRecovered(state, "");
  return true;
}

// The last session ended badly and start-up collected its report
// (core/io/CrashReports.h). Said once, at start-up, with the ways out.
void DrawCrashNoticeModal(AppState& state) {
  const std::optional<crash::Report>& notice = crash::Notice();
  if (!notice)
    return;
  const char* title = "Loböle closed unexpectedly###CrashNotice";
  if (!ImGui::IsPopupOpen(title))
    ImGui::OpenPopup(title);
  if (!ImGui::BeginPopupModal(title, nullptr,
                              ImGuiWindowFlags_AlwaysAutoResize))
    return;
  const crash::Report r = *notice; // a copy: recovering ends the notice
  // A lost device is not a crash: that session saved the work, wrote this
  // report and restarted (docs/rendering/README.md#a-lost-device).
  ImGui::TextUnformatted(
      r.reason.rfind(crash::kDeviceLostReason, 0) == 0
          ? "Loböle restarted after its graphics device stopped working."
          : "Loböle closed unexpectedly last time.");
  ImGui::TextDisabled("%s", r.reason.c_str());
  ImGui::Spacing();
  ImGui::TextWrapped("A report was saved in\n%s\nIt stays on this computer: "
                     "nothing is sent anywhere. It may hold your design and "
                     "the names of your files, so share it only with someone "
                     "you would show them to.",
                     r.dir.string().c_str());
  if (!r.autosaves.empty())
    ImGui::TextWrapped("Unsaved work from that session can be recovered%s.",
                       r.project.empty() ? "" : (" into " + r.project).c_str());
  ImGui::Spacing();
  bool close = false;
  if (!r.autosaves.empty() &&
      ImGui::Button("Recover unsaved work###crash_recover")) {
    // Held by the unsaved-changes prompt, the notice stays for a Cancel.
    AfterUnsaved(state, "recovering the last session's work", [r](AppState& s) {
      crash::SetNotice(std::nullopt);
      std::string error;
      if (RecoverFromReport(s, r, &error))
        return true;
      LOG_ERROR("Could not recover the unsaved work: {}", error);
      return false;
    });
    close = !crash::Notice();
  }
  if (!r.autosaves.empty())
    ImGui::SameLine();
  if (ImGui::Button("Open report folder###crash_open")) {
    std::string error;
    if (!platform::RevealInFileManager(r.dir, &error))
      LOG_WARN("Could not show {}: {}", r.dir.string(), error);
  }
  ImGui::SameLine();
  if (ImGui::Button("Copy report###crash_copy")) {
    std::ifstream in(r.dir / "report.txt", std::ios::binary);
    const std::string text((std::istreambuf_iterator<char>(in)),
                           std::istreambuf_iterator<char>());
    ImGui::SetClipboardText(text.c_str());
  }
  ImGui::SameLine();
  if (ImGui::Button("Dismiss###crash_dismiss"))
    close = true;
  if (close) {
    crash::SetNotice(std::nullopt);
    ImGui::CloseCurrentPopup();
  }
  ImGui::EndPopup();
}

// A stopped session's never-saved work, offered back once by the next
// windowed start (docs/versioning/README.md#a-stop-offers-unsaved-work-back).
// Not a crash, so nothing here says one happened. Discard deletes it, so it
// asks first; Later leaves it in File > Open Recent > Unsaved work.
void DrawUnsavedOfferModal(AppState& state) {
  const std::optional<crash::UnsavedOffer>& offer =
      crash::PendingUnsavedOffer();
  if (!offer || crash::Notice())
    return; // the crash notice goes first
  const char* title = "Unsaved work###UnsavedOffer";
  if (!ImGui::IsPopupOpen(title))
    ImGui::OpenPopup(title);
  if (!ImGui::BeginPopupModal(title, nullptr,
                              ImGuiWindowFlags_AlwaysAutoResize))
    return;
  static bool confirmDiscard = false;
  const Autosaver::UnsavedSlot slot = offer->slot; // a copy: the offer ends
  const bool several = std::filesystem::is_directory(slot.path);
  ImGui::Text("Unsaved work from %s", UnsavedWorkTime(slot).c_str());
  ImGui::TextDisabled(
      "%zu document%s that %s never saved, from when Loböle last stopped.",
      slot.documents, slot.documents == 1 ? "" : "s",
      slot.documents == 1 ? "was" : "were");
  if (several)
    ImGui::TextWrapped("Each of its documents opens on its own, from File > "
                       "Open Recent > Unsaved work.");
  ImGui::Spacing();
  bool close = false;
  if (confirmDiscard) {
    ImGui::TextUnformatted("Delete this unsaved work? It cannot be undone.");
    if (ImGui::Button("Delete###unsaved_discard_confirm")) {
      std::string error;
      if (!Autosaver::DiscardUnsavedSlot(Autosaver::StateDir(), slot.tag,
                                         &error))
        LOG_ERROR("Could not discard the unsaved work: {}", error);
      close = true;
    }
    ImGui::SameLine();
    if (ImGui::Button("Keep###unsaved_discard_cancel"))
      confirmDiscard = false;
  } else {
    ImGui::BeginDisabled(several);
    if (ImGui::Button("Recover###unsaved_recover")) {
      // Held by the unsaved-changes prompt, the offer stays for a Cancel.
      AfterUnsaved(state, "recovering the last session's work",
                   [path = slot.path](AppState& s) {
                     crash::SetUnsavedOffer(std::nullopt);
                     std::string error;
                     if (RecoverUnsavedWork(s, path, &error))
                       return true;
                     s.openError = error;
                     return false;
                   });
      close = !crash::PendingUnsavedOffer();
    }
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (ImGui::Button("Discard...###unsaved_discard"))
      confirmDiscard = true;
    ImGui::SameLine();
    if (ImGui::Button("Later###unsaved_later"))
      close = true;
  }
  if (close) {
    confirmDiscard = false;
    crash::SetUnsavedOffer(std::nullopt);
    ImGui::CloseCurrentPopup();
  }
  ImGui::EndPopup();
}

// The start-up notices after the crash notice, one at a time and only when
// no other popup is up (two modals opened in one frame replace each other):
// the last start found no renderer; the settings file could not be read and
// was set aside; this start landed on a lower rung of the device ladder
// (docs/rendering/README.md#the-device-ladder); and, not at start-up, a
// fault inside OpenCASCADE was caught
// (docs/modeling/README.md#a-caught-kernel-fault). Each is said once.
void DrawStartupNotices(AppState& state) {
  if (crash::Notice() || crash::PendingUnsavedOffer())
    return; // the crash notice and the unsaved-work offer go first
  struct Notice {
    const char* title;
    std::string heading, body;
    std::function<void()> dismiss;
  };
  std::optional<Notice> n;
  if (const std::optional<std::string>& text = crash::StartupFailureNotice()) {
    n = Notice{"Loböle could not start last time###StartupFailureNotice",
               "The last start could not draw a window, and said why:", *text,
               [] { crash::SetStartupFailureNotice(std::nullopt); }};
  } else if (!state.settingsNote.empty()) {
    n = Notice{"Settings set aside###SettingsNotice",
               "Your settings could not be read.", state.settingsNote,
               [&state] { state.settingsNote.clear(); }};
  } else if (state.renderer.fallback && !state.rendererFallbackNoticeShown) {
    n = Notice{
        "Rendering on a fallback device###RendererFallback",
        (state.renderer.software ? "Rendering in software ("
                                 : "Rendering on ") +
            state.renderer.device + (state.renderer.software ? ")" : "") + ".",
        (state.renderer.restarted
             ? "Loböle could not get a hardware renderer, so it "
               "restarted itself on software rendering. The start "
               "before said: " +
                   state.renderer.reason + "."
             : "A better graphics device on this machine failed: " +
                   state.renderer.reason + ".") +
            "\n\nEverything works, slower" +
            (state.renderer.rayTracing
                 ? std::string(".")
                 : std::string(", and the path-traced still is not "
                               "available here.")) +
            (state.renderer.advice.empty()
                 ? std::string(" Updating the graphics driver usually "
                               "brings the device back.")
                 : "\n\nWhat to do about it:\n" + state.renderer.advice) +
            "\nThe notice in the menu bar opens this again, and Help "
            "> About says which device draws.",
        [&state] { state.rendererFallbackNoticeShown = true; }};
  } else if (occsig::FaultCount() > 0 && !state.kernelFaultNoticeShown) {
    n = Notice{"OpenCASCADE faulted###KernelFaultNotice",
               "A feature failed with a fault inside OpenCASCADE.",
               "The kernel crashed inside a feature's build, and Loböle "
               "caught it as that feature's error (its row in the tree says "
               "which). The app went on, but the fault may have written "
               "somewhere in memory first: save your work and restart "
               "Loböle before going on.",
               [&state] { state.kernelFaultNoticeShown = true; }};
  }
  if (!n)
    return;
  if (!ImGui::IsPopupOpen(n->title)) {
    if (ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopupId |
                                   ImGuiPopupFlags_AnyPopupLevel))
      return; // another popup is up: after it
    ImGui::OpenPopup(n->title);
  }
  if (!ImGui::BeginPopupModal(n->title, nullptr,
                              ImGuiWindowFlags_AlwaysAutoResize))
    return;
  ImGui::TextUnformatted(n->heading.c_str());
  ImGui::Spacing();
  ImGui::PushTextWrapPos(ImGui::GetFontSize() * 40.0f);
  ImGui::TextUnformatted(n->body.c_str());
  ImGui::PopTextWrapPos();
  ImGui::Spacing();
  if (ImGui::Button("Copy###startup_notice_copy"))
    ImGui::SetClipboardText((n->heading + "\n\n" + n->body).c_str());
  ImGui::SameLine();
  if (ImGui::Button("Dismiss###startup_notice_dismiss")) {
    n->dismiss();
    ImGui::CloseCurrentPopup();
  }
  ImGui::EndPopup();
}

// Safe mode's banner (docs/ui/settings.md#safe-mode): why, where the user's
// own files are, and the two ways out. A small window of its own over the
// top of the viewport, never docked, so the default layout under it is the
// one being tried.
void DrawSafeModeBanner(AppState& state) {
  if (!state.safeMode.active)
    return;
  const ImGuiViewport* vp = ImGui::GetMainViewport();
  ImGui::SetNextWindowPos(
      ImVec2(vp->WorkPos.x + vp->WorkSize.x * 0.5f,
             vp->WorkPos.y + ImGui::GetFrameHeight() * 2.0f),
      ImGuiCond_Always, ImVec2(0.5f, 0.0f));
  ImGui::SetNextWindowBgAlpha(0.95f);
  if (!ImGui::Begin(
          "Safe mode###SafeModeBanner", nullptr,
          ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoDocking |
              ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings |
              ImGuiWindowFlags_NoFocusOnAppearing)) {
    ImGui::End();
    return;
  }
  ImGui::TextColored(ImVec4(0.95f, 0.75f, 0.35f, 1.0f), "Safe mode: %s.",
                     state.safeMode.why.c_str());
  ImGui::TextUnformatted("Default settings and layout, no ray tracing, no "
                         "file opened. Nothing is written over yours:");
  ImGui::TextDisabled("  %s", state.safeMode.settingsPath.c_str());
  ImGui::TextDisabled("  %s", state.safeMode.layoutPath.c_str());
  if (ImGui::Button("Restart normally###safe_restart"))
    AfterUnsaved(state, "restarting", [](AppState& s) {
      if (s.restartNormally)
        s.restartNormally();
      return true;
    });
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("Start again with your own settings and layout.");
  ImGui::SameLine();
  if (ImGui::Button("Set them aside and restart###safe_set_aside"))
    AfterUnsaved(state, "restarting", [](AppState& s) {
      if (s.setAsideAndRestart)
        s.setAsideAndRestart();
      return true;
    });
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("Rename both files *.bad-<date> (kept, not deleted), "
                      "then start again on the defaults.");
  ImGui::End();
}

// F8: a save was refused because the project moved on disk. The user pressed
// Ctrl+S and something has to happen, so this is modal — and it names what
// each way out costs, because both of them lose something.
void DrawDiskChangeModal(AppState& state) {
  if (!state.diskChangeBlockedSave)
    return;
  if (!ImGui::IsPopupOpen("Project changed on disk"))
    ImGui::OpenPopup("Project changed on disk");
  if (!ImGui::BeginPopupModal("Project changed on disk", nullptr,
                              ImGuiWindowFlags_AlwaysAutoResize))
    return;

  const std::string name =
      std::filesystem::path(state.projectPath).filename().string();
  ImGui::TextWrapped(
      "Something else wrote to %s — a command in the terminal, another "
      "editor, or a second Lobole window.",
      name.c_str());
  ImGui::Spacing();
  ImGui::TextWrapped("Saving now would replace it with what is open here.");
  // Only a git-backed project can promise this, so only it says so.
  const bool recoverable = ProjectHasHistory(state);
  if (recoverable) {
    ImGui::TextWrapped("The version on disk is already in your History, so "
                       "that is recoverable.");
  }
  ImGui::Spacing();

  if (ImGui::Button("Reload from disk###disk_reload")) {
    // An answer to what becomes of the unsaved work, so nothing more is
    // asked, and an action waiting on the save is dropped.
    std::string error;
    DiscardWork(state);
    if (!ReopenProject(state, &error)) {
      LOG_ERROR("Could not reload the project: {}", error);
      KeepDiscardedWork(state);
    }
    state.lastSave = {SaveOutcome::Cancelled, ""};
    state.diskChangeBlockedSave = false;
    state.diskChanged = false;
    ImGui::CloseCurrentPopup();
  }
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("Throw away what is open here and open what is on disk.");
  ImGui::SameLine();
  if (ImGui::Button("Save anyway###disk_overwrite")) {
    state.diskChangeBlockedSave = false;
    SaveTo(state, state.projectPath, /*overwrite=*/true);
    ReportSave(state);
    ImGui::CloseCurrentPopup();
  }
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip(recoverable
                          ? "Replace what is on disk. The History keeps it."
                          : "Replace what is on disk. It is not kept.");
  ImGui::SameLine();
  if (ImGui::Button("Cancel###disk_cancel")) {
    // The banner stays: the project HAS moved, and dismissing the save does
    // not un-move it.
    state.diskChangeBlockedSave = false;
    state.lastSave = {SaveOutcome::Cancelled, ""};
    ImGui::CloseCurrentPopup();
  }
  ImGui::EndPopup();
}

// A save back over a project whose open could not keep all of it
// (AppState::openDrops) was refused: it would lose that content for good.
// The safe answer is the default -- a copy elsewhere, leaving the original
// as it is -- and overwriting is a choice made with the losses in front of
// the user.
void DrawLossySaveModal(AppState& state) {
  if (!state.lossySaveBlocked)
    return;
  const char* title = "Save over an incomplete open?###lossy_save";
  if (!ImGui::IsPopupOpen(title))
    ImGui::OpenPopup(title);
  if (!ImGui::BeginPopupModal(title, nullptr,
                              ImGuiWindowFlags_AlwaysAutoResize))
    return;
  const std::string name =
      std::filesystem::path(state.projectPath).filename().string();
  ImGui::TextWrapped("%s opened without some of what is in it:", name.c_str());
  ImGui::Spacing();
  ImGui::Indent();
  for (const readctx::Drop& d : state.openDrops.drops) {
    if (d.derived)
      continue;
    ImGui::BulletText("%s%s%s: %s", d.path.c_str(),
                      d.pointer.empty() ? "" : " ", d.pointer.c_str(),
                      d.reason.c_str());
  }
  ImGui::Unindent();
  ImGui::Spacing();
  ImGui::TextWrapped("Saving over it would lose that for good. A copy "
                     "elsewhere keeps the original as it is.");
  ImGui::Spacing();
  ImGui::SetItemDefaultFocus();
  if (ImGui::Button("Save a copy...###lossy_copy")) {
    state.lossySaveBlocked = false;
    ImGui::CloseCurrentPopup();
    SaveProjectDialog(state);
  }
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("Save to another project. The one on disk is kept.");
  ImGui::SameLine();
  if (ImGui::Button("Overwrite anyway###lossy_overwrite")) {
    state.lossySaveBlocked = false;
    SaveTo(state, state.projectPath, /*overwrite=*/false,
           /*overwriteLossy=*/true);
    ReportSave(state);
    ImGui::CloseCurrentPopup();
  }
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("Replace the project on disk with what is open here. "
                      "What it could not keep is listed in the log.");
  ImGui::SameLine();
  if (ImGui::Button("Cancel###lossy_cancel")) {
    state.lossySaveBlocked = false;
    state.lastSave = {SaveOutcome::Cancelled, ""};
    ImGui::CloseCurrentPopup();
  }
  ImGui::EndPopup();
}

// A save that failed, and why. Waits for any other modal to be gone: two
// opened in one frame replace each other.
void DrawSaveErrorModal(AppState& state) {
  if (!ImGui::IsPopupOpen(kSaveErrorTitle)) {
    if (state.saveError.empty() || ImGui::GetTopMostPopupModal() != nullptr)
      return;
    ImGui::OpenPopup(kSaveErrorTitle);
  }
  ImGui::SetNextWindowSize(ImVec2(ImGui::GetFontSize() * 26.0f, 0),
                           ImGuiCond_Appearing);
  if (!ImGui::BeginPopupModal(kSaveErrorTitle, nullptr,
                              ImGuiWindowFlags_AlwaysAutoResize))
    return;
  const std::string name =
      state.projectPath.empty()
          ? std::string("The project")
          : std::filesystem::path(state.projectPath).filename().string();
  ImGui::PushTextWrapPos(ImGui::GetFontSize() * 30.0f);
  ImGui::Text("%s was not saved: %s", name.c_str(), state.saveError.c_str());
  ImGui::Spacing();
  ImGui::TextUnformatted("Your changes are still here, unsaved.");
  ImGui::PopTextWrapPos();
  ImGui::Spacing();
  ImGui::SetItemDefaultFocus();
  if (ImGui::Button("Close###save_error_close") ||
      ImGui::IsKeyPressed(ImGuiKey_Escape, ImGuiInputFlags_None,
                          ImHashStr(kSaveErrorTitle)))
    state.saveError.clear();
  if (state.saveError.empty()) // closed here, or saved from elsewhere
    ImGui::CloseCurrentPopup();
  ImGui::EndPopup();
}

void DrawBrowserWindow(AppState& state) {
  if (!state.showFileBrowser)
    return;

  // One window either way; "###" keeps its id when the title changes.
  ImGui::Begin(g_browserOpensDocuments ? "Open File###FileBrowser"
                                       : "Import CAD File###FileBrowser",
               &state.showFileBrowser, ImGuiWindowFlags_AlwaysAutoResize);

  ImGui::Text("Current Path: %s", state.currentPath.c_str());
  ImGui::Separator();

  if (ImGui::Button("Refresh")) {
    UpdateDirectoryContents(state);
  }
  ImGui::SameLine();
  if (ImGui::Button("Cancel")) {
    state.showFileBrowser = false;
  }

  ImGui::Separator();

  if (ImGui::BeginListBox("##files", ImVec2(400, 300))) {
    for (const auto& item : state.directoryContents) {
      if (ImGui::Selectable(item.c_str(), false,
                            ImGuiSelectableFlags_AllowDoubleClick)) {
        if (ImGui::IsMouseDoubleClicked(0)) {
          if (item == "..") {
            try {
              std::filesystem::path parentPath =
                  std::filesystem::path(state.currentPath).parent_path();
              state.currentPath =
                  parentPath.empty()
                      ? "."
                      : std::filesystem::weakly_canonical(parentPath).string();
              UpdateDirectoryContents(state);
            } catch (const std::exception& e) {
              LOG_ERROR("Error navigating to parent directory: {}", e.what());
            }
          } else if (item.starts_with("[DIR]")) {
            try {
              std::filesystem::path newPath =
                  std::filesystem::path(state.currentPath) / item.substr(6);
              state.currentPath =
                  std::filesystem::weakly_canonical(newPath).string();
              UpdateDirectoryContents(state);
            } catch (const std::exception& e) {
              LOG_ERROR("Error entering directory: {}", e.what());
            }
          } else if (item.starts_with("[DOC]")) {
            const std::string fullPath =
                (std::filesystem::path(state.currentPath) / item.substr(6))
                    .string();
            std::string error;
            if (!OpenPickedFile(state, fullPath, &error))
              state.openError = error;
            state.showFileBrowser = false;
          } else if (item.starts_with("[CAD]")) {
            std::string fullPath =
                (std::filesystem::path(state.currentPath) / item.substr(6))
                    .string();
            LOG_INFO("Loading selected file: {}", fullPath);
            std::string error;
            // Background + progress modal (ui/ImportJob.h): a real assembly
            // STEP takes tens of seconds, and doing it inline froze the
            // window for all of them.
            if (!RequestImport(state, fullPath, &error))
              LOG_ERROR("Import failed: {}", error);
            state.showFileBrowser = false;
          }
        }
      }
    }
    ImGui::EndListBox();
  }

  ImGui::TextUnformatted(
      g_browserOpensDocuments
          ? "Double-click directories to enter, a .json document to open"
          : "Double-click directories to enter, CAD files to load");

  ImGui::End();
}

#ifdef HAVE_NATIVEFILEDIALOG
// Whether native dialogs are usable. nativefiledialog-extended talks to the
// XDG desktop portal over D-Bus on Linux (out-of-process — the old
// in-process GTK chooser aborted the app on bare environments); NFD_Init
// failing means no usable backend, so callers fall back to the ImGui
// browser instead.
bool NativeDialogsSafe() {
  static const bool ok = [] {
    if (NFD_Init() == NFD_OKAY)
      return true;
    LOG_WARN("Native file dialogs unavailable ({}); using the built-in "
             "browser where possible.",
             NFD_GetError() ? NFD_GetError() : "no backend");
    return false;
  }();
  return ok;
}
#endif

} // namespace

void DrawFileBrowser(AppState& state) {
  // First, and alone while it is up: two modals opened in one frame replace
  // each other, and the window can be closed while any of these shows.
  DrawUnsavedPrompt(state);
  if (!UnsavedPromptUp(state)) {
    DrawRecoveryModal(state);
    DrawCrashNoticeModal(state);
    DrawUnsavedOfferModal(state);
    DrawStartupNotices(state);
    DrawDiskChangeModal(state);
    DrawLossySaveModal(state);
    DrawSaveErrorModal(state);
  }
  DrawSafeModeBanner(state);
  DrawBrowserWindow(state);
}

std::string UnsavedWorkTime(const Autosaver::UnsavedSlot& slot) {
  const std::time_t t = static_cast<std::time_t>(slot.modifiedUnix);
  std::tm tm{};
#if defined(_WIN32)
  localtime_s(&tm, &t);
#else
  localtime_r(&t, &tm);
#endif
  char text[32];
  std::strftime(text, sizeof text, "%Y-%m-%d %H:%M", &tm);
  return text;
}

bool RecoverUnsavedWork(AppState& state, const std::string& path,
                        std::string* error) {
  // The ordinary open, off the frame: the open marks it unsaved work
  // (MarkProjectOpened), so recovering and opening the slot by its path are
  // one road.
  if (!StartOpenProject(state, path, error)) {
    if (error)
      *error = "Could not recover " + path + ": " + *error;
    return false;
  }
  return true;
}

bool OpenPickedFile(AppState& state, const std::string& path,
                    std::string* error) {
  namespace fs = std::filesystem;
  const fs::path p(path);
  // A project's own index, or its project.json, is that project.
  const std::string name = p.filename().string();
  if (name == "index.json" || name == "project.json" ||
      DocumentIO::IsProjectFolderName(NormalizeProjectPick(path))) {
    OpenProjectOrOfferRecovery(state, NormalizeProjectPick(path));
    return true;
  }
  if (p.extension() != ".json") {
    if (error)
      *error = "Open File opens a single-file Loböle document (.json), or a "
               "project's index.json or project.json; " +
               name +
               " is neither (a CAD file comes in through File > Import, a "
               ".lob project through File > Open Project)";
    return false;
  }
  OpenProjectOrOfferRecovery(state, path);
  return true;
}

void OpenProjectOrOfferRecovery(AppState& state, const std::string& path) {
  // The work open now first; the autosave of `path` is looked for after,
  // since it may be the same project and its autosave just discarded.
  const std::string name = std::filesystem::path(path).filename().string();
  AfterUnsaved(state, "opening " + (name.empty() ? path : name),
               [path](AppState& s) {
                 // Unsaved work is opened as what it is, never offered "its"
                 // autosave.
                 if (!Autosaver::IsUnsavedSlotPath(path) &&
                     (Autosaver::HasNewerAutosave(path) ||
                      !Autosaver::RecoverableDocuments(path).empty())) {
                   // Defer to the recovery modal (DrawFileBrowser) — the user
                   // picks between the saved file and the newer autosave.
                   s.recoveryOffer = path;
                   return true;
                 }
                 return OpenPickedProject(s, path);
               });
}

#ifdef HAVE_NATIVEFILEDIALOG
bool FileDialogsAvailable() { return NativeDialogsSafe(); }
#else
bool FileDialogsAvailable() { return false; }
#endif

#ifdef HAVE_NATIVEFILEDIALOG

void ImportFileDialog(AppState& state) {
  if (!NativeDialogsSafe()) {
    OpenBrowserFallback(state);
    return;
  }
  nfdu8char_t* outPath = nullptr;
  // Exactly what an import reads: STEP, IGES, BREP, STL, OBJ, PLY and glTF
  // become an Import feature, DXF and SVG a sketch (RequestImport routes by
  // extension).
  const nfdu8filteritem_t filters[] = {
      {"CAD files", "step,stp,igs,iges,stl,obj,ply,glb,gltf,brep,dxf,svg"}};

  nfdresult_t result =
      InDialog([&] { return NFD_OpenDialogU8(&outPath, filters, 1, nullptr); });
  if (result == NFD_OKAY) {
    std::string filePath(outPath);
    NFD_FreePathU8(outPath);
    LOG_INFO("Selected file: {}", filePath);
    std::string error;
    if (!RequestImport(state, filePath, &error))
      LOG_ERROR("Import failed: {}", error);
  } else if (result == NFD_CANCEL) {
    LOG_DEBUG("User cancelled file dialog");
  } else {
    LOG_ERROR("Error opening file dialog: {}", NFD_GetError());
    OpenBrowserFallback(state);
  }
}

void OpenReferenceImageDialog(AppState& state) {
  if (!NativeDialogsSafe()) {
    state.sketchEdit.actionMsg =
        "Native file dialog unavailable; cannot pick an image.";
    return;
  }
  nfdu8char_t* outPath = nullptr;
  const nfdu8filteritem_t filters[] = {{"Images", "png,jpg,jpeg,bmp"}};
  nfdresult_t result =
      InDialog([&] { return NFD_OpenDialogU8(&outPath, filters, 1, nullptr); });
  if (result == NFD_OKAY) {
    std::string filePath(outPath);
    NFD_FreePathU8(outPath);
    LOG_INFO("Reference image selected: {}", filePath);
    AddReferenceImageToSketch(state, filePath);
  } else if (result == NFD_CANCEL) {
    LOG_DEBUG("User cancelled reference-image dialog");
  } else {
    LOG_ERROR("Error opening reference-image dialog: {}", NFD_GetError());
  }
}

void OpenProjectDialog(AppState& state) {
  // Projects are folders (.lob, or the old .dsgn), so this is a FOLDER
  // picker — select the project itself and hit Open. A pick inside a project
  // (or of the project.json) normalizes up to the project root.
  if (!NativeDialogsSafe())
    return;
  nfdu8char_t* outPath = nullptr;
  if (InDialog([&] { return NFD_PickFolderU8(&outPath, nullptr); }) ==
      NFD_OKAY) {
    const std::string path = NormalizeProjectPick(outPath);
    NFD_FreePathU8(outPath);
    OpenProjectOrOfferRecovery(state, path);
  }
}

void ImportAssemblyDialog(AppState& state) {
  if (!NativeDialogsSafe())
    return;
  nfdu8char_t* outPath = nullptr;
  if (InDialog([&] { return NFD_PickFolderU8(&outPath, nullptr); }) ==
      NFD_OKAY) {
    const std::string path(outPath);
    NFD_FreePathU8(outPath);
    OpenProjectImportWindow(state, path);
  }
}

void OpenFileDialog(AppState& state) {
  // The single-file form Open Project's folder chooser cannot pick: a
  // document saved as one .json, a project's index.json, or unsaved work
  // (docs/versioning/README.md#opening-a-file).
  if (!NativeDialogsSafe()) {
    OpenBrowserFallback(state, /*documents=*/true);
    return;
  }
  nfdu8char_t* outPath = nullptr;
  const nfdu8filteritem_t filters[] = {{"Loböle document", "json"}};
  const nfdresult_t result =
      InDialog([&] { return NFD_OpenDialogU8(&outPath, filters, 1, nullptr); });
  if (result == NFD_OKAY) {
    const std::string path(outPath);
    NFD_FreePathU8(outPath);
    std::string error;
    if (!OpenPickedFile(state, path, &error)) {
      state.openError = error;
      LOG_ERROR("{}", error);
    }
  } else if (result != NFD_CANCEL) {
    LOG_ERROR("Error opening file dialog: {}", NFD_GetError());
    OpenBrowserFallback(state, /*documents=*/true);
  }
}

void ExportDialog(AppState& state) {
  if (!NativeDialogsSafe())
    return;
  // A drawing tab exports to vector sheet formats (SVG / PDF), not the mesh /
  // B-Rep writers below.
  if (state.drawing) {
    if (state.drawing->GetViews().empty())
      return; // nothing projected to export yet
    nfdu8char_t* out = nullptr;
    const nfdu8filteritem_t sheetFilters[] = {{"SVG", "svg"}, {"PDF", "pdf"}};
    if (InDialog([&] {
          return NFD_SaveDialogU8(&out, sheetFilters, 2, nullptr, "sheet.pdf");
        }) != NFD_OKAY) {
      return;
    }
    std::string path(out);
    NFD_FreePathU8(out);
    std::string ext = std::filesystem::path(path).extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
    if (ext != ".svg" && ext != ".pdf")
      path += ".pdf"; // default
    // Written now when nothing needs projecting, else when the last view
    // lands: an export never writes a stale or half-projected sheet.
    std::string error;
    if (!ExportActiveDrawingWhenProjected(state, path, &error))
      LOG_ERROR("Drawing export failed: {}", error);
    else if (!state.drawingProjections.exportPath.empty())
      LOG_INFO("Exporting drawing to {} once its views are projected", path);
    else
      LOG_INFO("Exported drawing to {}", path);
    return;
  }

  const bool haveAssembly =
      state.assembly && state.assembly->OccurrenceCount() > 0;
  const bool havePart = state.document && !state.document->GetBodies().empty();
  if (!haveAssembly && !havePart)
    return;
  // STEP first on both: it is the format another CAD system opens. An
  // assembly writes STL as its placed bodies, but no BREP (a part's bodies).
  // MuJoCo and URDF write the assembly as a mechanism for a physics engine
  // (docs/interchange/README.md#exporting-mjcf-and-urdf).
  const nfdu8filteritem_t asmFilters[] = {{"STEP", "step,stp"},
                                          {"Mesh", "3mf,stl,glb,gltf,obj,ply"},
                                          {"MuJoCo", "xml,mjcf"},
                                          {"URDF", "urdf"}};
  const nfdu8filteritem_t partFilters[] = {
      {"CAD / mesh", "step,stp,3mf,stl,brep,glb,gltf,obj,ply"}};
  nfdu8char_t* outPath = nullptr;
  if (InDialog([&] {
        return NFD_SaveDialogU8(&outPath,
                                haveAssembly ? asmFilters : partFilters,
                                haveAssembly ? 4 : 1, nullptr,
                                haveAssembly ? "assembly.step" : "part.step");
      }) != NFD_OKAY) {
    return;
  }
  std::string path(outPath);
  NFD_FreePathU8(outPath);
  if (std::filesystem::path(path).extension().empty())
    path += ".step";
  std::string error;
  state.exportNoteUntil = 0.0; // an STL, 3MF or BREP export words its own
  const bool ok = ExportActiveDocument(state, path, &error);
  if (ok)
    LOG_INFO("Exported to {}", path);
  else
    LOG_ERROR("Export failed: {}", error);
  // Said in the viewport, not only the log. An STL, 3MF or BREP export has
  // set its own note (the chords it took, the bodies); every other format
  // says that it landed.
  if (state.exportNoteUntil <= 0.0) {
    state.exportNote =
        ok ? "Exported " + std::filesystem::path(path).filename().string()
           : "Export failed: " + error;
    state.exportNoteFailed = !ok;
    state.exportNoteUntil = ImGui::GetTime() + 6.0;
  }
}

void ExportBomDialog(AppState& state) {
  if (!state.assembly)
    return;
  if (!NativeDialogsSafe())
    return;
  nfdu8char_t* outPath = nullptr;
  const nfdu8filteritem_t filters[] = {{"CSV", "csv"}};
  if (InDialog([&] {
        return NFD_SaveDialogU8(&outPath, filters, 1, nullptr, "bom.csv");
      }) != NFD_OKAY)
    return;
  std::string path(outPath);
  NFD_FreePathU8(outPath);
  if (!path.ends_with(".csv"))
    path += ".csv";
  std::ofstream out(path);
  if (!out) {
    LOG_ERROR("BOM export failed: cannot write {}", path);
    return;
  }
  out << BomToCsv(ComputeBom(state));
  LOG_INFO("BOM exported to {}", path);
}

void ExportMotionDialog(AppState& state, uint64_t studyId) {
  if (!state.assembly || !NativeDialogsSafe())
    return;
  const MotionStudy* s = state.assembly->FindMotionStudyById(studyId);
  if (!s)
    return;
  // A name from the study, filesystem-safe: "camshaft, one turn" is a
  // perfectly good study name and a poor file name.
  std::string name = s->name.empty() ? "motion" : s->name;
  for (char& c : name)
    if (!std::isalnum(static_cast<unsigned char>(c)) && c != '-')
      c = '_';
  nfdu8char_t* outPath = nullptr;
  const nfdu8filteritem_t filters[] = {{"glTF binary", "glb"}};
  if (InDialog([&] {
        return NFD_SaveDialogU8(&outPath, filters, 1, nullptr,
                                (name + ".glb").c_str());
      }) != NFD_OKAY)
    return;
  std::string path(outPath);
  NFD_FreePathU8(outPath);
  if (!path.ends_with(".glb"))
    path += ".glb";
  std::string error;
  size_t nodes = 0, frames = 0;
  if (ExportMotionGlb(state, studyId, path, &error, &nodes, &frames)) {
    state.motionAddRefusal.clear();
    LOG_INFO("Motion exported to {} ({} nodes, {} frames)", path, nodes,
             frames);
  } else {
    // Shown in the panel, not only logged: a click that silently did
    // nothing is the thing this button replaces.
    state.motionAddRefusal = "Export failed: " + error;
  }
}

#else // no nativefiledialog: the ImGui browser is the only picker

void ImportFileDialog(AppState& state) { OpenBrowserFallback(state); }

void OpenReferenceImageDialog(AppState& state) {
  state.sketchEdit.actionMsg =
      "Reference-image import needs the native file dialog.";
}

void OpenFileDialog(AppState& state) {
  OpenBrowserFallback(state, /*documents=*/true);
}

void OpenProjectDialog(AppState&) {
  LOG_WARN("Open Project requires nativefiledialog");
}

void ImportAssemblyDialog(AppState&) {
  LOG_WARN("Import Assembly from Project requires nativefiledialog");
}

void ExportDialog(AppState&) { LOG_WARN("Export requires nativefiledialog"); }

void ExportBomDialog(AppState&) {
  LOG_WARN("BOM export requires nativefiledialog");
}

void ExportMotionDialog(AppState&, uint64_t) {
  LOG_WARN("Motion export requires nativefiledialog");
}

#endif

// Save As, leaving how it ended in `state.lastSave`.
static void SaveAs(AppState& state) {
  if (NothingToSave(state)) {
    LOG_WARN("Save As: there is no document to save");
    state.lastSave = {SaveOutcome::Failed, "there is no document to save"};
    return;
  }
  std::string path;
  if (state.saveDialogAnswer) {
    path = *state.saveDialogAnswer;
    state.saveDialogAnswer.reset();
    if (path.empty()) {
      state.lastSave = {SaveOutcome::Cancelled, ""};
      return;
    }
  } else {
#ifdef HAVE_NATIVEFILEDIALOG
    if (!NativeDialogsSafe()) {
      state.lastSave = {SaveOutcome::Failed,
                        "no file dialog can open here to ask where"};
      return;
    }
    nfdu8char_t* outPath = nullptr;
    // `.lob` ONLY — a project saved from the GUI is always the directory form.
    // The flat single-file form is still loaded (legacy files, the RPC,
    // tests), but offering it here created projects that File > Open Project
    // could never return: it is a FOLDER picker, so a flat `foo.json` was
    // reachable only through Open Recent. ProjectSaveTarget enforces it for a
    // name typed by hand, which the filter alone does not.
    const nfdu8filteritem_t filters[] = {{"Lobole project", "lob"}};
    const nfdresult_t result = InDialog([&] {
      return NFD_SaveDialogU8(&outPath, filters, 1, nullptr, "project.lob");
    });
    if (result == NFD_CANCEL) {
      state.lastSave = {SaveOutcome::Cancelled, ""};
      return;
    }
    if (result != NFD_OKAY) {
      const char* why = NFD_GetError();
      state.lastSave = {SaveOutcome::Failed, why ? why : "the dialog failed"};
      LOG_ERROR("Error opening file dialog: {}", state.lastSave.error);
      return;
    }
    path = outPath;
    NFD_FreePathU8(outPath);
#else
    LOG_WARN("Save Project requires nativefiledialog");
    state.lastSave = {SaveOutcome::Failed,
                      "this build has no file dialog to ask where"};
    return;
#endif
  }
  // SaveProject, not DocumentIO::Save: a multi-document project writes the
  // container form; a lone part still lands in the flat form.
  SaveTo(state, DocumentIO::ProjectSaveTarget(path));
}

void SaveProjectDialog(AppState& state) {
  SaveAs(state);
  ReportSave(state);
}

void ExportMotionVideoDialog(AppState& state, uint64_t studyId) {
  if (!state.assembly)
    return;
  const MotionStudy* s = state.assembly->FindMotionStudyById(studyId);
  if (!s)
    return;
  std::string path;
  if (state.saveDialogAnswer) {
    path = *state.saveDialogAnswer;
    state.saveDialogAnswer.reset();
  } else {
#ifdef HAVE_NATIVEFILEDIALOG
    if (!NativeDialogsSafe())
      return;
    std::string name = s->name.empty() ? "motion" : s->name;
    for (char& c : name)
      if (!std::isalnum(static_cast<unsigned char>(c)) && c != '-')
        c = '_';
    // The file type IS the format: the first is the default.
    nfdu8char_t* outPath = nullptr;
    const nfdu8filteritem_t filters[] = {{"MP4 video (H.264)", "mp4"},
                                         {"WebM video (VP9)", "webm"},
                                         {"GIF animation", "gif"},
                                         {"PNG frames (a folder)", "png"}};
    if (InDialog([&] {
          return NFD_SaveDialogU8(&outPath, filters, 4, nullptr,
                                  (name + ".mp4").c_str());
        }) != NFD_OKAY)
      return;
    path = outPath;
    NFD_FreePathU8(outPath);
#else
    return;
#endif
  }
  MotionVideoRequest req;
  req.studyId = studyId;
  std::string ext = std::filesystem::path(path).extension().string();
  std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
  if (ext == ".png") {
    // Frames need a folder, and a save dialog names a file: the folder is
    // the file's name without its extension, beside where it was chosen.
    req.format = "png";
    req.path = std::filesystem::path(path).replace_extension().string();
  } else {
    req.path = path; // the extension says the format, or it is refused
  }
  std::string error;
  if (StartMotionVideo(state, req, &error))
    state.motionAddRefusal.clear();
  else
    state.motionAddRefusal = "Export failed: " + error;
}

void ExportStudyResultDialog(AppState& state, uint64_t studyId) {
  const StudyHost host = StudyHostOf(state);
  const fem::Study* s = host ? host.Find(studyId) : nullptr;
  if (!s)
    return;
  std::string path;
  if (state.saveDialogAnswer) {
    path = *state.saveDialogAnswer;
    state.saveDialogAnswer.reset();
  } else {
#ifdef HAVE_NATIVEFILEDIALOG
    if (!NativeDialogsSafe())
      return;
    std::string name = s->name.empty() ? "study" : s->name;
    for (char& c : name)
      if (!std::isalnum(static_cast<unsigned char>(c)) && c != '-')
        c = '_';
    nfdu8char_t* outPath = nullptr;
    const nfdu8filteritem_t filters[] = {{"VTK unstructured grid", "vtu"}};
    if (InDialog([&] {
          return NFD_SaveDialogU8(&outPath, filters, 1, nullptr,
                                  (name + ".vtu").c_str());
        }) != NFD_OKAY)
      return;
    path = outPath;
    NFD_FreePathU8(outPath);
#else
    return;
#endif
  }
  if (!path.ends_with(".vtu"))
    path += ".vtu";
  VtuExport done;
  std::string error;
  // The case on show is the one written.
  const int caseIndex = state.simulation.activeCase;
  if (ExportStudyResultVtu(state, studyId, path, caseIndex, &done, &error)) {
    char size[32];
    std::snprintf(size, sizeof(size), "%.1f MB", done.bytes / 1e6);
    state.simulation.exportNote =
        "Exported " + std::to_string(done.cells) + " elements (" + size +
        ") to " + std::filesystem::path(path).filename().string();
    LOG_INFO("Study result exported to {} ({} points, {} cells)", path,
             done.points, done.cells);
  } else {
    // Shown under the button, not only logged: a click that silently did
    // nothing is the thing a refusal is for.
    state.simulation.exportNote = "Export failed: " + error;
  }
}

bool ExportActiveDocument(AppState& state, const std::string& path,
                          std::string* error) {
  RefreshLinks(state); // the gate: docs/modeling/derived.md#copies-that-keep-up
  const auto fail = [&](std::string why) {
    if (error != nullptr)
      *error = std::move(why);
    return false;
  };
  std::string ext = std::filesystem::path(path).extension().string();
  std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);

  // Visual mesh formats (glTF/OBJ/PLY): tessellation of the part or the whole
  // assembly, materials carried through. Works on either tab.
  if (ext == ".glb" || ext == ".gltf" || ext == ".obj" || ext == ".ply") {
    const std::vector<MeshExport::Item> items = BuildVisualExportItems(state);
    if (items.empty())
      return fail("nothing to export");
    std::string why;
    return MeshExport::SaveVisual(path, items, 0.1, &why) || fail(why);
  }
  // STEP: the part or the assembly, with names, colours and structure (X4).
  if (ext == ".step" || ext == ".stp") {
    if (!state.assembly && !state.document)
      return fail("STEP export needs a part or an assembly tab");
    const auto counts = ExportStep(
        state, state.assembly ? nullptr : state.document.get(), -1, path);
    return counts.has_value() || fail(counts.error());
  }
  // 3MF: the part or the assembly as placed, through the one helper
  // export_3mf uses (docs/interchange/README.md#exporting-3mf).
  if (ext == ".3mf") {
    if (!state.assembly && !state.document)
      return fail("3MF export needs a part or an assembly tab");
    const auto r =
        Export3mf(state, state.assembly ? nullptr : state.document.get(), -1,
                  std::nullopt, path);
    state.exportNoteUntil =
        (ImGui::GetCurrentContext() ? ImGui::GetTime() : 0.0) + 6.0;
    if (!r) {
      state.exportNote = "Export failed: " + r.error();
      state.exportNoteFailed = true;
      return fail(r.error());
    }
    state.exportNote = "Exported " +
                       std::filesystem::path(path).filename().string() + " — " +
                       ThreeMfExportSummary(*r);
    state.exportNoteFailed = false;
    return true;
  }
  // MuJoCo (MJCF) and URDF: the assembly as a mechanism, through the one
  // helper export_mjcf and export_urdf use
  // (docs/interchange/README.md#exporting-mjcf-and-urdf).
  if (ext == ".xml" || ext == ".mjcf" || ext == ".urdf") {
    if (!state.assembly)
      return fail("MuJoCo and URDF export write an assembly: switch to an "
                  "assembly tab");
    const auto r = ExportSim(
        state, ext == ".urdf" ? SimFormat::Urdf : SimFormat::Mjcf, {}, path);
    state.exportNoteUntil =
        (ImGui::GetCurrentContext() ? ImGui::GetTime() : 0.0) + 6.0;
    if (!r) {
      state.exportNote = "Export failed: " + r.error();
      state.exportNoteFailed = true;
      return fail(r.error());
    }
    state.exportNote = "Exported " +
                       std::filesystem::path(path).filename().string() + " — " +
                       SimExportSummary(*r);
    state.exportNoteFailed = false;
    return true;
  }
  if (ext != ".stl" && ext != ".brep")
    return fail("unknown export format \"" + ext +
                "\" — use .step/.stp, .3mf, .stl, .brep, .glb, .gltf, .obj, "
                ".ply, or on an assembly .xml/.mjcf (MuJoCo) or .urdf");
  // BREP is one part's bodies: the part tab only. STL is also every placed body
  // of an assembly (docs/interchange/README.md#an-assembly-as-stl).
  if (!state.document && !(ext == ".stl" && state.assembly))
    return fail("BREP export needs a part tab; use STEP, STL or glTF/OBJ/PLY "
                "for an assembly");
  // STL through the one helper export_stl uses: a printed part meshes at its
  // print profile's chord deviation, so there is nothing to ask
  // (docs/tolerances/README.md#exporting-a-printed-part). The GUI never
  // passes a coarser one, so it never warns; it says what it did.
  if (ext == ".stl") {
    const std::string file = std::filesystem::path(path).filename().string();
    const auto r = state.document
                       ? ExportPartStl(*state.document, path, -1, std::nullopt)
                       : ExportAssemblyStl(state, path, std::nullopt);
    // No ImGui context when a test drives this directly.
    state.exportNoteUntil =
        (ImGui::GetCurrentContext() ? ImGui::GetTime() : 0.0) + 6.0;
    if (!r) {
      state.exportNote = "Export failed: " + r.error();
      state.exportNoteFailed = true;
      return fail(r.error());
    }
    state.exportNote = "Exported " + file + " — " + StlExportSummary(*r);
    state.exportNoteFailed = false;
    return true;
  }
  // BREP through the one helper export_brep uses: the bodies as they are.
  const auto r = ExportPartBrep(*state.document, path, -1);
  state.exportNoteUntil =
      (ImGui::GetCurrentContext() ? ImGui::GetTime() : 0.0) + 6.0;
  state.exportNoteFailed = !r || !r->valid;
  if (!r) {
    state.exportNote = "Export failed: " + r.error();
    return fail(r.error());
  }
  state.exportNote =
      "Exported " + std::filesystem::path(path).filename().string() + " — " +
      (r->valid ? std::to_string(r->bodies) +
                      (r->bodies == 1 ? " body" : " bodies, as they are")
                : r->warning);
  return true;
}

// The plain save, leaving how it ended in `state.lastSave`.
static void SaveInPlace(AppState& state) {
  if (NothingToSave(state)) {
    LOG_WARN("Save: there is no document to save");
    state.lastSave = {SaveOutcome::Failed, "there is no document to save"};
    return;
  }
  if (state.projectPath.empty()) {
    SaveAs(state); // first save: pick a home
    return;
  }
  SaveTo(state, state.projectPath);
  // A .dsgn whose .lob is already taken: the project needs another name,
  // so ask for one rather than leave the save a line in the log.
  if (state.lastSave.outcome == SaveOutcome::Failed &&
      ProjectWriteTarget(state.projectPath) != state.projectPath)
    SaveAs(state);
}

void SaveProjectAction(AppState& state) {
  SaveInPlace(state);
  ReportSave(state);
}

void ClaimSaveErrorKeys(const AppState& state) {
  // As ClaimUnsavedPromptKeys: Escape closes the message and nothing else.
  if (!state.saveError.empty() && !UnsavedPromptUp(state))
    ImGui::SetKeyOwner(ImGuiKey_Escape, ImHashStr(kSaveErrorTitle),
                       ImGuiInputFlags_LockUntilRelease);
}

} // namespace ui
