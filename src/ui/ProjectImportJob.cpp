// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/ProjectImportJob.h"

#include "cad/CADKernel.h" // ArmOccSignalHandlers
#include "common/Logger.h"
#include "ui/AppState.h"
#include "ui/BackgroundJobs.h"
#include "ui/ImportJob.h"
#include "ui/OpenJob.h"
#include "ui/Widgets.h" // DrawJobProgress

#include "imgui.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <thread>
#include <utility>

namespace ui {

namespace {

constexpr const char* kKind = "import_project";
constexpr const char* kWindow =
    "Import an assembly from a project###project_import";

int& TestHold() {
  static int ms = [] {
    const char* env = std::getenv("LOBOLE_TEST_IMPORT_PROJECT_MS");
    return env ? std::max(0, std::atoi(env)) : 0;
  }();
  return ms;
}

bool Finish(AppState& state, const std::shared_ptr<ProjectImportJob>& job,
            const BackgroundJob& bg) {
  state.projectImportJob = nullptr;
  using Outcome = ProjectImportJob::Outcome;
  if (bg.cancel.load()) {
    job->outcome = Outcome::Cancelled;
    LOG_INFO("The import from '{}' was cancelled; nothing changed",
             job->request.path);
    return true;
  }
  const auto failed = [&](const std::string& why) {
    job->outcome = Outcome::Failed;
    job->error = why;
    LOG_ERROR("Import from '{}': {}", job->request.path, why);
    return true;
  };
  if (!job->read)
    return failed(job->read.error());
  auto report = LandProjectImport(state, std::move(*job->read));
  if (!report)
    return failed(report.error());
  job->report = std::move(*report);
  job->outcome = Outcome::Landed;
  return true;
}

} // namespace

void SetTestProjectImportHold(int ms) { TestHold() = std::max(0, ms); }

bool ProjectImportRunning(const AppState& state) {
  return BackgroundJobRunning(state, kKind);
}

std::shared_ptr<ProjectImportJob>
StartProjectImport(AppState& state, const ProjectImportRequest& request,
                   std::string* error) {
  if (OpenRunning(state) || ImportRunning(state) ||
      ProjectImportRunning(state)) {
    if (error)
      *error = OpenRunning(state) ? "a project is being opened"
                                  : "an import is already running";
    return nullptr;
  }
  auto job = std::make_shared<ProjectImportJob>();
  job->request = request;
  job->target = TakeImportTarget(state);
  auto bg = std::make_unique<BackgroundJob>();
  bg->kind = kKind;
  const std::string from =
      std::filesystem::path(request.path).filename().string();
  bg->label = "Importing " +
              (request.assembly.empty()
                   ? std::to_string(request.parts.size()) + " part(s)"
                   : "'" + request.assembly + "'") +
              " from " + from;
  bg->cancellable = true;
  BackgroundJob* raw = bg.get();
  job->progress.cancel = &raw->cancel;
  job->progress.delayEachMs = TestHold();
  bg->thread = std::thread([job, raw] {
    ArmOccSignalHandlers(); // OCC's handler is per thread
    try {
      job->read = ReadProjectImport(job->request, std::move(job->target),
                                    &job->progress);
    } catch (const std::exception& e) {
      job->read = std::unexpected(std::string(e.what()));
    } catch (...) {
      job->read = std::unexpected(std::string("the read failed"));
    }
    raw->done.store(true); // last: the result is visible before this
  });
  bg->finish = [job, raw](AppState& s) { return Finish(s, job, *raw); };
  state.projectImportJob = job;
  StartBackgroundJob(state, std::move(bg));
  return job;
}

void OpenProjectImportWindow(AppState& state, const std::string& path) {
  AppState::ProjectImportWindow& w = state.projectImport;
  w = {};
  w.path = NormalizeProjectPick(path);
  auto assemblies = ListProjectAssemblies(w.path);
  if (!assemblies) {
    w.error = assemblies.error();
    return;
  }
  w.assemblies = std::move(*assemblies);
  if (w.assemblies.empty())
    w.error = "This project holds no assembly.";
}

void DrawProjectImportWindow(AppState& state) {
  static std::shared_ptr<ProjectImportJob> watched; // the window's own
  AppState::ProjectImportWindow& w = state.projectImport;
  using Outcome = ProjectImportJob::Outcome;
  if (watched && watched->outcome != Outcome::Running) {
    if (watched->outcome == Outcome::Failed)
      w.error = watched->error;
    else if (watched->outcome == Outcome::Landed)
      w = {};
    watched = nullptr;
  }
  if (w.path.empty()) {
    // Closed, rather than only no longer submitted: see DrawOpenProjectModal.
    if (ImGui::IsPopupOpen(kWindow) &&
        ImGui::BeginPopupModal(kWindow, nullptr,
                               ImGuiWindowFlags_AlwaysAutoResize)) {
      ImGui::CloseCurrentPopup();
      ImGui::EndPopup();
    }
    return;
  }
  if (!ImGui::IsPopupOpen(kWindow))
    ImGui::OpenPopup(kWindow);
  const float em = ImGui::GetFontSize();
  ImGui::SetNextWindowSize(ImVec2(em * 28.0f, 0), ImGuiCond_Appearing);
  if (!ImGui::BeginPopupModal(kWindow, nullptr,
                              ImGuiWindowFlags_AlwaysAutoResize))
    return;

  ImGui::PushTextWrapPos(em * 30.0f);
  if (watched) {
    BackgroundJob* bg = FindBackgroundJob(state, kKind);
    const int done = watched->progress.done.load();
    const int total = watched->progress.total.load();
    JobProgress bar;
    bar.status = "Reading '" + watched->request.assembly +
                 "' and the documents it needs";
    // More are found as the assemblies are read, so there is no total to
    // measure against yet.
    bar.overlay =
        std::to_string(done) + " of " + std::to_string(total) + " found so far";
    bar.fraction = -1.0;
    bar.cancelAsked = bg && bg->cancel.load();
    bar.cancelId = "###project_import_stop";
    bar.cancelTip = "Stop reading. Nothing has been brought in yet.";
    if (DrawJobProgress(bar) && bg)
      bg->cancel.store(true);
    ImGui::PopTextWrapPos();
    ImGui::EndPopup();
    return;
  }

  ImGui::TextUnformatted(w.path.c_str());
  ImGui::Spacing();
  if (!w.assemblies.empty()) {
    w.chosen =
        std::clamp(w.chosen, 0, static_cast<int>(w.assemblies.size()) - 1);
    ImGui::SetNextItemWidth(em * 18.0f);
    if (ImGui::BeginCombo("Assembly###project_import_assembly",
                          w.assemblies[w.chosen].c_str())) {
      for (int i = 0; i < static_cast<int>(w.assemblies.size()); i++) {
        const std::string row =
            w.assemblies[i] + "###project_import_row" + std::to_string(i);
        if (ImGui::Selectable(row.c_str(), i == w.chosen))
          w.chosen = i;
      }
      ImGui::EndCombo();
    }
    char prefix[64];
    std::snprintf(prefix, sizeof prefix, "%s", w.prefix.c_str());
    ImGui::SetNextItemWidth(em * 18.0f);
    if (ImGui::InputTextWithHint("Put before each name###project_import_prefix",
                                 "optional", prefix, sizeof prefix))
      w.prefix = prefix;
    ImGui::TextDisabled(
        "It comes with its parts, sub-assemblies and the variables they "
        "read, as copies. Without a prefix, a name that is taken here gets a "
        "number behind it.");
  }
  if (!w.error.empty()) {
    ImGui::Spacing();
    ImGui::TextUnformatted(w.error.c_str());
  }
  ImGui::PopTextWrapPos();
  ImGui::Spacing();
  ImGui::BeginDisabled(w.assemblies.empty());
  if (ImGui::Button("Import###project_import_go")) {
    w.error.clear();
    watched = StartProjectImport(
        state, {w.path, {}, w.assemblies[w.chosen], w.prefix}, &w.error);
  }
  ImGui::EndDisabled();
  ImGui::SameLine();
  if (ImGui::Button("Cancel###project_import_close") ||
      ImGui::IsKeyPressed(ImGuiKey_Escape)) {
    w = {};
    ImGui::CloseCurrentPopup();
  }
  ImGui::EndPopup();
}

void DrawUndoRefusal(AppState& state) {
  constexpr const char* kModal = "Not undone###undo_refused";
  if (state.undoRefusal.empty())
    return;
  if (!ImGui::IsPopupOpen(kModal))
    ImGui::OpenPopup(kModal);
  if (!ImGui::BeginPopupModal(kModal, nullptr,
                              ImGuiWindowFlags_AlwaysAutoResize))
    return;
  ImGui::PushTextWrapPos(ImGui::GetFontSize() * 30.0f);
  ImGui::TextUnformatted(state.undoRefusal.c_str());
  ImGui::PopTextWrapPos();
  ImGui::Spacing();
  if (ImGui::Button("Close###undo_refused_close") ||
      ImGui::IsKeyPressed(ImGuiKey_Escape)) {
    state.undoRefusal.clear();
    ImGui::CloseCurrentPopup();
  }
  ImGui::EndPopup();
}

} // namespace ui
