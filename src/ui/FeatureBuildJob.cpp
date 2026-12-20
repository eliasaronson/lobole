// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/FeatureBuildJob.h"

#include "cad/CADKernel.h"
#include "common/Logger.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/HeavyBuild.h"
#include "core/io/GeometryCache.h"
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/BackgroundJobs.h"
#include "ui/RouteActions.h"
#include "ui/VariableActions.h" // PollDeferredAssemblySolves

#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <thread>

namespace ui {

namespace {

// What one `feature` job builds and how it ended. Shared by the worker,
// the finish and the poll.
struct Build {
  uint64_t slotId = 0;
  size_t hash = 0;
  std::string featureName;
  std::shared_ptr<heavy::Request> request;
  // The request this build answers (Document::PendingSerial). An edit
  // whose execution asked for it carries the same serial
  // (Command::CausedBuild); a user cancel rolls that edit back when it is
  // still the top of the part's undo stack.
  uint64_t serial = 0;
  // The part's request serial the build was last matched to: a new one
  // with the same key moves `serial` to the edit that made it (the poll).
  uint64_t matchedSerial = 0;
  bool superseded = false;    // cancelled by the poll: the key moved
  bool cancelApplied = false; // a user cancel's document side is done
  bool built = false;         // written by the worker before done
  std::string error;
};

// A part slot's document and undo stack. A document with no tabs yet (no
// EnsureParts) is the lone part, slot id 0.
struct Part {
  uint64_t slotId = 0;
  Document* doc = nullptr;
  CommandStack* commands = nullptr;
};

std::vector<Part> PartsOf(AppState& state) {
  std::vector<Part> out;
  if (state.parts.empty()) {
    if (state.document)
      out.push_back({0, state.document.get(), state.commands.get()});
    return out;
  }
  for (size_t i = 0; i < state.parts.size(); i++) {
    if (state.parts[i].kind != DocKind::Part)
      continue;
    Document* doc = SlotDoc(state, i);
    if (doc == nullptr)
      continue;
    CommandStack* commands = static_cast<int>(i) == state.activePart
                                 ? state.commands.get()
                                 : state.parts[i].commands.get();
    out.push_back({state.parts[i].id, doc, commands});
  }
  return out;
}

std::optional<Part> PartBySlot(AppState& state, uint64_t slotId) {
  for (const Part& p : PartsOf(state))
    if (p.slotId == slotId)
      return p;
  return std::nullopt;
}

// The build a job runs, when `bg` is a `feature` job this module started.
std::map<const BackgroundJob*, std::shared_ptr<Build>>& Payloads() {
  static std::map<const BackgroundJob*, std::shared_ptr<Build>> m;
  return m;
}

std::shared_ptr<Build> PayloadOf(const BackgroundJob* bg) {
  const auto it = Payloads().find(bg);
  return it == Payloads().end() ? nullptr : it->second;
}

BackgroundJob* RunningJob(AppState& state, uint64_t jobId) {
  if (jobId == 0)
    return nullptr;
  BackgroundJob* bg = FindBackgroundJobById(state, jobId);
  return bg != nullptr && !bg->reaped ? bg : nullptr;
}

// The document side of a user's cancel: the edit that made the build is
// rolled back and discarded when it is still the last thing done to the
// part -- no undo step, the features and bytes as before, as a refused call
// leaves them; otherwise the feature is left not built (cancelled), with
// everything after it waiting, until something changes its inputs or a
// build is asked for (Document::RequestBuild).
void ApplyCancel(AppState& state, Build& build) {
  if (build.cancelApplied || build.superseded)
    return;
  build.cancelApplied = true;
  const std::optional<Part> part = PartBySlot(state, build.slotId);
  if (!part)
    return;
  Document& doc = *part->doc;
  auto& track = state.featureBuilds[build.slotId];
  if (Command* top =
          part->commands != nullptr ? part->commands->Top() : nullptr;
      top != nullptr && build.serial != 0 &&
      top->CausedBuild() == build.serial) {
    const std::string what = part->commands->UndoDescription();
    track.revertedStamp = top->Stamp();
    part->commands->RollbackSince(part->commands->UndoDepth() - 1, doc);
    LOG_INFO("Build of '{}' cancelled: the edit that made it ({}) is rolled "
             "back",
             build.featureName, what);
  } else {
    doc.CancelBuild(build.hash);
    LOG_INFO("Build of '{}' cancelled: it is left not built",
             build.featureName);
  }
  track.serialSeen = doc.PendingSerial();
}

// Writes the part's baked geometry a save made while it was building could
// not (docs/ui/long-operations.md#heavy-features): once the part has no
// unbuilt feature, and only when nothing edited it since that save.
void PayOwedBake(AppState::FeatureBuildTrack& track, Document& doc,
                 bool unchangedSinceSave) {
  if (track.bakeDir.empty())
    return;
  if (!unchangedSinceSave) {
    track.bakeDir.clear(); // an edit since: the next save bakes
    return;
  }
  if (doc.HasUnbuilt()) {
    track.bakeVersion = doc.Version(); // this landing was ours, not an edit
    return;
  }
  const std::string dir = std::move(track.bakeDir);
  track.bakeDir.clear();
  if (!doc.CommitGeometry())
    return;
  std::string error;
  if (!DocumentIO::SaveGeometry(doc, dir, &error))
    LOG_WARN("Could not bake geometry after the build landed: {}", error);
  else
    LOG_INFO("Baked the geometry the save while it built left out ({})", dir);
}

bool Finish(AppState& state, BackgroundJob& bg,
            const std::shared_ptr<Build>& build) {
  Payloads().erase(&bg);
  auto& track = state.featureBuilds[build->slotId];
  if (track.jobId == bg.id)
    track.jobId = 0;
  const bool userCancel = bg.cancel.load() && !build->superseded;
  // Paid for, whoever still wants it: the store keeps a heavy feature's
  // build for an undo, a copy or a reopen whose key it is. A cancel keeps
  // nothing (the cancel rule).
  if (!userCancel)
    for (heavy::Built& b : build->request->filed)
      heavy::Put(std::move(b));
  build->request->filed.clear();
  if (build->superseded)
    return true;
  if (userCancel) {
    ApplyCancel(state, *build);
    return true;
  }
  const std::optional<Part> part = PartBySlot(state, build->slotId);
  if (!part)
    return true;
  Document& doc = *part->doc;
  const heavy::Request* pending = doc.PendingBuild();
  if (pending == nullptr || pending->hash != build->hash)
    return true; // the part moved on; the store has it for when it comes back
  if (!build->built) {
    // The job threw outside any feature: left not built, as a cancel
    // leaves it, rather than asked for again by the next poll.
    LOG_ERROR("Build of '{}' failed off the frame: {}", build->featureName,
              build->error.empty() ? std::string("it stopped") : build->error);
    doc.CancelBuild(build->hash);
    track.serialSeen = doc.PendingSerial();
    return true;
  }
  const bool unchangedSinceSave = doc.Version() == track.bakeVersion;
  // Installs what the job built and executes nothing: a feature an edit
  // made while it built changed is asked for again, and continues it.
  doc.LandBuild(*build->request);
  track.serialSeen = doc.PendingSerial();
  if (doc.PendingBuild() != nullptr) {
    track.continuesCausedBy = build->serial;
    track.continuesAtSerial = doc.PendingSerial();
  }
  PayOwedBake(track, doc, unchangedSinceSave);
  LOG_INFO("Build of '{}' landed after {:.1f} s", build->featureName,
           std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                         bg.started)
               .count());
  return true;
}

void Start(AppState& state, const Part& part) {
  // The job's own request: the part from the feature to its end, on deep
  // copies of what it reads. OpenCASCADE writes to a builder's arguments
  // and the frame meshes the document's shapes.
  std::shared_ptr<heavy::Request> request = part.doc->SnapshotRest();
  auto& track = state.featureBuilds[part.slotId];
  auto build = std::make_shared<Build>();
  build->slotId = part.slotId;
  build->hash = request->hash;
  build->featureName = request->featureName;
  build->request = request;
  build->serial = part.doc->PendingSerial();
  build->matchedSerial = build->serial;
  // A continuation answers the edit that made the build it continues.
  if (track.continuesAtSerial != 0 &&
      track.continuesAtSerial == part.doc->PendingSerial())
    build->serial = track.continuesCausedBy;
  track.continuesAtSerial = 0;
  track.continuesCausedBy = 0;
  auto bg = std::make_unique<BackgroundJob>();
  bg->kind = kFeatureBuildKind;
  bg->label = "Building '" + request->featureName + "'";
  bg->cancellable = true;
  bg->owner = 0; // an edit's build outlives the client that made it
  BackgroundJob* raw = bg.get();
  bg->thread = std::thread([build, raw] {
    // OCC's signal handler is per thread.
    ArmOccSignalHandlers();
    try {
      build->built = heavy::Run(*build->request, &raw->cancel, &raw->fraction);
    } catch (const std::exception& e) {
      build->error = e.what();
    } catch (...) {
      build->error = "the build threw";
    }
    raw->done.store(true); // last: everything above is visible first
  });
  bg->finish = [build, raw](AppState& s) { return Finish(s, *raw, build); };
  Payloads()[raw] = build;
  BackgroundJob& started = StartBackgroundJob(state, std::move(bg));
  track.jobId = started.id;
  const size_t tail =
      request->rest ? request->rest->FeatureCount() - request->index - 1 : 0;
  LOG_INFO("Building '{}' and the {} feature(s) after it off the frame "
           "(estimated {:.1f} s)",
           request->featureName, tail, request->estimateS);
}

} // namespace

uint64_t StartTrialBuild(AppState& state,
                         std::shared_ptr<heavy::Request> request,
                         uint64_t owner) {
  struct Trial {
    std::shared_ptr<heavy::Request> request; // SnapshotRest'd by the trial
    bool built = false;
    std::string error;
  };
  auto trial = std::make_shared<Trial>();
  trial->request = std::move(request);
  auto bg = std::make_unique<BackgroundJob>();
  bg->kind = kFeatureBuildKind;
  bg->label = "Trying '" + trial->request->featureName + "'";
  bg->cancellable = true;
  bg->owner = owner;
  BackgroundJob* raw = bg.get();
  bg->thread = std::thread([trial, raw] {
    ArmOccSignalHandlers();
    try {
      trial->built = heavy::Run(*trial->request, &raw->cancel, &raw->fraction);
    } catch (const std::exception& e) {
      trial->error = e.what();
    } catch (...) {
      trial->error = "the build threw";
    }
    raw->done.store(true);
  });
  bg->finish = [trial](AppState&) {
    // A cancelled trial leaves nothing (Run answered false); a failed
    // build is an evaluation whose feature carries the error, and is stored
    // too.
    if (trial->built)
      for (heavy::Built& b : trial->request->filed)
        heavy::Put(std::move(b));
    trial->request->filed.clear();
    if (!trial->error.empty())
      LOG_ERROR("Trial build of '{}' failed off the frame: {}",
                trial->request->featureName, trial->error);
    return true;
  };
  LOG_INFO("Trying '{}' off the frame before committing it (estimated "
           "{:.1f} s)",
           trial->request->featureName, trial->request->estimateS);
  return StartBackgroundJob(state, std::move(bg)).id;
}

void OptPartsIntoOffFrameBuilds(AppState& state) {
  for (const Part& p : PartsOf(state))
    p.doc->SetBuildsOffFrame(true);
}

void PollFeatureBuilds(AppState& state) {
  OptPartsIntoOffFrameBuilds(state);
  for (const Part& part : PartsOf(state)) {
    auto& track = state.featureBuilds[part.slotId];
    const uint64_t serial = part.doc->PendingSerial();
    track.serialSeen = serial;
    const heavy::Request* pending = part.doc->PendingBuild();
    BackgroundJob* bg = RunningJob(state, track.jobId);
    std::shared_ptr<Build> build = bg != nullptr ? PayloadOf(bg) : nullptr;
    if (build != nullptr) {
      if (bg->cancel.load() && !build->superseded) {
        ApplyCancel(state, *build);
        continue; // what the part asks for next is the next poll's
      }
      if (pending == nullptr || pending->hash != build->hash) {
        // Restart: the edit changed what the feature builds from, so this
        // build could only land as a cache entry nobody reads.
        build->superseded = true;
        bg->cancelReason = "superseded: an edit changed what it builds from";
        bg->cancel.store(true);
        track.jobId = 0;
        build = nullptr;
      } else {
        // The same evaluation, asked for again (a preview accepted while it
        // builds: removed and added back): it answers the newer request,
        // and so belongs to the edit that made that one.
        if (serial != build->matchedSerial) {
          build->serial = serial;
          build->matchedSerial = serial;
        }
        continue;
      }
    }
    if (pending != nullptr)
      Start(state, part);
  }
  PollDeferredAssemblySolves(state);
  PollDeferredRouteSolves(state);
}

uint64_t FeatureBuildSlotOf(AppState& state, const Document* doc) {
  for (const Part& p : PartsOf(state))
    if (p.doc == doc)
      return p.slotId;
  return 0;
}

Document* FeatureBuildDoc(AppState& state, uint64_t slotId) {
  const std::optional<Part> p = PartBySlot(state, slotId);
  return p ? p->doc : nullptr;
}

CommandStack* FeatureBuildCommands(AppState& state, uint64_t slotId) {
  const std::optional<Part> p = PartBySlot(state, slotId);
  return p ? p->commands : nullptr;
}

bool FeatureBuildRunning(AppState& state, uint64_t slotId) {
  const auto it = state.featureBuilds.find(slotId);
  return it != state.featureBuilds.end() &&
         RunningJob(state, it->second.jobId) != nullptr;
}

bool AnyFeatureBuildPending(AppState& state) {
  for (const Part& p : PartsOf(state))
    if (p.doc->PendingBuild() != nullptr)
      return true;
  return false;
}

bool CancelFeatureBuild(AppState& state, uint64_t slotId) {
  const auto it = state.featureBuilds.find(slotId);
  if (it == state.featureBuilds.end())
    return false;
  BackgroundJob* bg = RunningJob(state, it->second.jobId);
  if (bg == nullptr)
    return false;
  bg->cancelReason = "cancelled";
  bg->cancel.store(true);
  return true;
}

bool SettleFeatureBuilds(AppState& state, double seconds) {
  const auto end =
      std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(seconds));
  for (;;) {
    PollBackgroundJobs(state);
    bool any = false;
    for (const Part& p : PartsOf(state))
      if (p.doc->PendingBuild() != nullptr)
        any = true;
    if (!any)
      return true;
    if (std::chrono::steady_clock::now() > end)
      return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
}

std::string FeatureBuildStatus(AppState& state) {
  if (!state.document)
    return {};
  const uint64_t slot = FeatureBuildSlotOf(state, state.document.get());
  const auto it = state.featureBuilds.find(slot);
  if (it == state.featureBuilds.end())
    return {};
  BackgroundJob* bg = RunningJob(state, it->second.jobId);
  if (bg == nullptr)
    return {};
  const double s = std::chrono::duration<double>(
                       std::chrono::steady_clock::now() - bg->started)
                       .count();
  std::string out =
      bg->label + " (" + std::to_string(static_cast<int>(s)) + " s";
  if (const double f = bg->fraction.load(); f >= 0.0)
    out +=
        ", " + std::to_string(static_cast<int>(std::lround(100.0 * f))) + "%";
  return out + ")";
}

} // namespace ui
