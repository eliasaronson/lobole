// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "ui/ProjectActions.h" // OpenProgress
#include "ui/ProjectImport.h"

#include <expected>
#include <memory>
#include <optional>
#include <string>

namespace ui {

struct AppState;

// An import from another project off the frame
// (docs/ui/long-operations.md#importing-from-a-project): the read runs on the
// registry's "import_project" job, on a snapshot of what the open project
// holds, and the job's finish moves the documents in. Cancel drops the read
// and changes nothing.
struct ProjectImportJob {
  ProjectImportRequest request;
  ImportTarget target; // moved into the read by the worker
  OpenProgress progress;
  // Written by the worker before `done`, read by the finish after the join.
  std::expected<ProjectImportRead, std::string> read =
      std::unexpected(std::string("not started"));
  enum class Outcome { Running, Landed, Failed, Cancelled };
  Outcome outcome = Outcome::Running;
  ProjectImportReport report; // Landed
  std::string error;          // Failed
};

// Starts `request`. Null, with the reason in `error`, while a project opens
// or another import runs.
std::shared_ptr<ProjectImportJob>
StartProjectImport(AppState& state, const ProjectImportRequest& request,
                   std::string* error);

// Tests only: every read holds `ms` before each document (0: none), so a
// cancel can be asked while it runs. Also LOBOLE_TEST_IMPORT_PROJECT_MS.
void SetTestProjectImportHold(int ms);

[[nodiscard]] bool ProjectImportRunning(const AppState& state);

// File > Import Assembly from Project..., once a project is picked: opens the
// window that lists its assemblies. What cannot be listed is said in it.
void OpenProjectImportWindow(AppState& state, const std::string& path);

// The window, and the progress bar while its import runs. Drawn every frame
// at the host-window level.
void DrawProjectImportWindow(AppState& state);

// Why an undo or a redo was refused (AppState::undoRefusal), until closed.
void DrawUndoRefusal(AppState& state);

} // namespace ui
