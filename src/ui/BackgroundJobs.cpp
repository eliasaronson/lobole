// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/BackgroundJobs.h"
#include "ui/FeatureBuildJob.h"

#include "common/Logger.h"
#include "core/Document.h"
#include "core/InputHash.h"
#include "core/Occurrence.h"
#include "ui/AppActionsInternal.h" // SlotDoc, SlotAssembly

#include "ui/AppState.h"
#include "ui/ProjectActions.h"
#include "ui/RendererSync.h"
#include "ui/RequirementsPanel.h"
#ifdef HAVE_CAM
#include "ui/CamSetupSheet.h"
#endif

#include <algorithm>
#include <chrono>

namespace ui {

void PollBackgroundJobs(AppState& state) {
  // Order is not load-bearing — no job's completion feeds another's — but it
  // is kept stable so a log read across frames is comparable.

  // Advance an in-flight offline render by one sample batch. Not a worker
  // thread at all: it slices on the main thread with its own one-shot submits
  // (docs/ui/long-operations.md#what-is-not-on-the-registry says why that is
  // the one candidate for a real background render thread later).
  PumpRenderJob(state);
#ifdef HAVE_CAM
  // The Generate window's setup sheet: its picture is a capture, taken here
  // rather than inside the window's drawing.
  PumpSetupSheet(state);
#endif

  // (A git fetch/push/clone is a "sync" entry in the registry below — A3
  // phase 2 — and was the one polled from a collapsible TreeNode.)

  // Everything else — the FEM solves and meshes, a git sync, an adaptive
  // pass — is a registry entry whose `finish` knows which document it
  // belongs to. (The FEM polls used to take "the active document", so a
  // solve started on a part tab was not reaped while an assembly tab was
  // active; phase 3 gave the job its part slot id instead.)
  ReapBackgroundJobs(state);

  // A part whose regeneration stopped at a heavy feature gets its `feature`
  // job here, and a build an edit superseded or a user cancelled is settled
  // here (ui/FeatureBuildJob.h), after the reap that landed what finished.
  PollFeatureBuilds(state);

  // Not a job, and here for the same reason the jobs are: an expression
  // requirement measured in place must not depend on which panel is open
  // (docs/requirements/README.md#expression). A value edited anywhere -- a
  // panel, an undo, a configuration switched -- moves its row by the next
  // frame. Microseconds a requirement, and nothing without one.
  RefreshRequirementsInPlace(state);

  // The shapes an edit or a solve replaced, let go by the memos that were
  // the last to hold them.
  TrimShapeMemos(state);

  // Last: a project closed since the last frame gives its freed heap back,
  // after the reap above let go of what its jobs held.
  TrimHeapAfterClose();
}

// --- The registry ------------------------------------------------------------

namespace {
double g_testJobLatency = 0.0; // SetTestJobLatency
} // namespace

void SetTestJobLatency(double seconds) { g_testJobLatency = seconds; }

bool BackgroundJobDone(const BackgroundJob& job) {
  if (!job.done.load())
    return false;
  return g_testJobLatency <= 0.0 ||
         std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                       job.started)
                 .count() >= g_testJobLatency;
}

void ReapBackgroundJobs(AppState& state) {
  // By index, and only over the entries that existed when this started: a
  // `finish` is allowed to start the NEXT job (that is how a queue of
  // adaptive passes advances), and that lands at the back of the vector.
  const size_t had = state.backgroundJobs.size();
  for (size_t i = 0; i < had && i < state.backgroundJobs.size(); i++) {
    BackgroundJob& job = *state.backgroundJobs[i];
    if (job.finishing || !BackgroundJobDone(job))
      continue;
    if (job.thread.joinable())
      job.thread.join();
    if (job.finish) {
      struct Finishing {
        bool& on;
        explicit Finishing(bool& b) : on(b) { on = true; }
        ~Finishing() { on = false; }
      } guard(job.finishing);
      if (!job.finish(state))
        continue; // asked to be called again next frame
    }
    job.finish = nullptr;
    job.reaped = true;
    // How it ended, kept for a status asked by id after the end.
    FinishedJob f;
    f.id = job.id;
    f.kind = job.kind;
    f.label = job.label;
    f.studyId = job.studyId;
    f.error = job.error;
    f.cancelReason = job.cancelReason;
    // A cancel a job could not act on (it is not cancellable, or stopped
    // being so -- an import once it materializes) left it to run to its
    // end: that is "done", not "cancelled"
    // (docs/ui/long-operations.md#the-cancel-rule).
    f.outcome = !job.error.empty()                     ? "failed"
                : job.cancel.load() && job.cancellable ? "cancelled"
                                                       : "done";
    f.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                              job.started)
                    .count();
    state.finishedJobs.push_back(std::move(f));
    while (state.finishedJobs.size() > 64)
      state.finishedJobs.pop_front();
  }
  std::erase_if(
      state.backgroundJobs,
      [](const std::unique_ptr<BackgroundJob>& j) { return j->reaped; });
}

BackgroundJob& StartBackgroundJob(AppState& state,
                                  std::unique_ptr<BackgroundJob> job) {
  job->started = std::chrono::steady_clock::now();
  job->id = state.nextJobId++;
  state.backgroundJobs.push_back(std::move(job));
  return *state.backgroundJobs.back();
}

uint64_t ProjectStamp(AppState& state) {
  inputhash::Hasher h;
  h.U64(state.activePart >= 0 &&
                static_cast<size_t>(state.activePart) < state.parts.size()
            ? state.parts[static_cast<size_t>(state.activePart)].id
            : 0);
  for (size_t i = 0; i < state.parts.size(); i++) {
    h.U64(state.parts[i].id);
    if (const Document* d = SlotDoc(state, i)) {
      h.U64(d->InstanceId());
      h.U64(d->Version());
      h.U64(d->SaveStamp());
      h.U64(d->SymbolsRevision());
    } else if (const AssemblyDocument* a = SlotAssembly(state, i)) {
      h.U64(a->InstanceId());
      h.U64(a->Version());
      h.U64(a->SaveStamp());
    }
  }
  return h.Digest();
}

void TrimShapeMemos(AppState& state, double minIntervalS) {
  static auto s_last = std::chrono::steady_clock::time_point{};
  static uint64_t s_stamp = 0;
  const auto now = std::chrono::steady_clock::now();
  if (std::chrono::duration<double>(now - s_last).count() < minIntervalS)
    return;
  const uint64_t stamp = ProjectStamp(state);
  if (stamp == s_stamp)
    return;
  s_last = now;
  s_stamp = stamp;
  const size_t gone = ForgetUnheldShapeMemos();
  if (gone > 0)
    LOG_DEBUG("Shape memos: {} shapes nothing else held let go in {:.1f} ms",
              gone,
              std::chrono::duration<double, std::milli>(
                  std::chrono::steady_clock::now() - now)
                  .count());
  // And the heap the replaced shapes, their tessellations and the draw
  // freed goes back to the system, off the frame.
  ReturnFreedHeap();
}

bool BackgroundJobRunning(const AppState& state, const std::string& kind) {
  for (const std::unique_ptr<BackgroundJob>& j : state.backgroundJobs)
    if (j->kind == kind && !j->reaped)
      return true;
  return false;
}

BackgroundJob* FindBackgroundJob(AppState& state, const std::string& kind) {
  for (std::unique_ptr<BackgroundJob>& j : state.backgroundJobs)
    if (j->kind == kind && !j->reaped)
      return j.get();
  return nullptr;
}

size_t CancelBackgroundJobs(AppState& state, const std::string& kind) {
  size_t asked = 0;
  for (std::unique_ptr<BackgroundJob>& j : state.backgroundJobs)
    if (j->kind == kind && !j->reaped) {
      j->cancel.store(true);
      asked++;
    }
  return asked;
}

void JoinBackgroundJobs(AppState& state, const std::string& kind) {
  // A `finish` may start a successor of the same kind, so loop until none is
  // left rather than joining the ones present now.
  for (;;) {
    BackgroundJob* job = FindBackgroundJob(state, kind);
    if (job == nullptr || job->finishing)
      return; // none left, or called from its own finish
    if (job->thread.joinable())
      job->thread.join();
    else if (!job->done.load())
      return; // no thread and not done: a sliced job that only the loop
              // advances, and waiting here would wait forever
    job->done.store(true);
    ReapBackgroundJobs(state);
  }
}

std::vector<BackgroundJobInfo> ListBackgroundJobs(const AppState& state) {
  std::vector<BackgroundJobInfo> out;
  const auto now = std::chrono::steady_clock::now();
  for (const std::unique_ptr<BackgroundJob>& j : state.backgroundJobs) {
    if (j->reaped)
      continue;
    BackgroundJobInfo info;
    info.id = j->id;
    info.owner = j->owner;
    info.studyId = j->studyId;
    info.kind = j->kind;
    info.label = j->label;
    info.cancellable = j->cancellable;
    info.fraction = j->fraction.load();
    info.elapsedSeconds =
        std::chrono::duration<double>(now - j->started).count();
    out.push_back(std::move(info));
  }
  return out;
}

BackgroundJob* FindBackgroundJobById(AppState& state, uint64_t id) {
  for (std::unique_ptr<BackgroundJob>& j : state.backgroundJobs)
    if (j->id == id && !j->reaped)
      return j.get();
  return nullptr;
}

const FinishedJob* FinishedJobById(const AppState& state, uint64_t id) {
  for (const FinishedJob& f : state.finishedJobs)
    if (f.id == id)
      return &f;
  return nullptr;
}

bool CancelBackgroundJobById(AppState& state, uint64_t id,
                             const std::string& reason) {
  BackgroundJob* job = FindBackgroundJobById(state, id);
  if (job == nullptr)
    return false;
  if (!job->cancel.exchange(true))
    job->cancelReason = reason;
  return true;
}

size_t CancelJobsOwnedBy(AppState& state, uint64_t owner,
                         const std::string& reason) {
  if (owner == 0)
    return 0;
  size_t asked = 0;
  for (std::unique_ptr<BackgroundJob>& j : state.backgroundJobs)
    if (j->owner == owner && !j->reaped) {
      if (!j->cancel.exchange(true))
        j->cancelReason = reason;
      asked++;
    }
  return asked;
}

} // namespace ui
