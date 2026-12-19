// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/MotionActions.h"

#include "core/AssemblySolve.h"
#include "core/CollisionCache.h"
#include "core/Document.h"
#include "core/MeshCollide.h"
#include "core/io/GlbAnimation.h"
#include "core/io/Serialization.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/BackgroundJob.h"
#include "ui/BackgroundJobs.h"
#include "ui/RendererSync.h" // FollowPlaybackCaps
#include "ui/SequencePlayback.h"
#include "ui/ViewActions.h" // VisibleSceneBounds

#include "cad/CADKernel.h" // ArmOccSignalHandlers
#include "common/Logger.h"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <set>
#include <thread>

namespace ui {

// The deep copies a motion job's worker reads, by the live shape each was
// copied from (MotionWorkerCopy). An entry holds its live shape, so the
// address it is keyed by is never another's while it is here.
struct MotionShapeCopies {
  struct Entry {
    CADShape live;
    CADShape copy; // at no location: LocatedLike puts it where a body has it
    uint64_t round = 0;
  };
  std::map<std::pair<const void*, int>, Entry> byShape;
  // The collision meshes built on kept copies, by copy and deflection: a
  // copy is the same shape on the next run, so its mesh is the same mesh.
  // An entry holds its copy, so the address is never another's here.
  struct MeshEntry {
    CADShape shape;
    std::shared_ptr<const collide::Mesh> mesh;
    uint64_t round = 0;
  };
  std::map<std::pair<const void*, double>, MeshEntry> meshes;
  uint64_t round = 0; // CopySubtree's: what it did not use goes
  // Held by every run reading these copies (MotionRun::holdsKept): while
  // anyone else holds it a worker may be reading them, and preparing a run
  // meshes its copies on the frame, so a new run's copies are its own.
  std::shared_ptr<const int> token = std::make_shared<const int>(0);
};

namespace {

// The kept copies, or null when a running worker may be reading them.
MotionShapeCopies* KeptCopies(AppState& state) {
  if (!state.motionShapeCopies)
    state.motionShapeCopies = std::make_shared<MotionShapeCopies>();
  MotionShapeCopies* kept = state.motionShapeCopies.get();
  return kept->token.use_count() > 1 ? nullptr : kept;
}

// `part` with every B-rep a deep copy: from `kept` (and kept there), or this
// call's own when it is null.
std::unique_ptr<Document> CopyDetached(const Document& part,
                                       MotionShapeCopies* kept,
                                       std::string* error,
                                       size_t* copied = nullptr) {
  bool failed = false;
  size_t made = 0;
  // The triangulation comes along: a shape the frame has meshed is not
  // meshed again for the run's collision meshes.
  const auto detach = [&](const CADShape& live) -> CADShape {
    if (kept == nullptr) {
      CADShape own = live.DetachedUnlocated(/*withMesh=*/true);
      made++;
      failed = failed || !own.IsValid();
      return own.IsValid() ? own.LocatedLike(live) : live;
    }
    MotionShapeCopies::Entry& e = kept->byShape[{
        live.GeometryId(), static_cast<int>(live.GetShape().Orientation())}];
    if (!e.copy.IsValid()) {
      e.live = live;
      e.copy = live.DetachedUnlocated(/*withMesh=*/true);
      made++;
    }
    e.round = kept->round;
    failed = failed || !e.copy.IsValid();
    return e.copy.IsValid() ? e.copy.LocatedLike(live) : live;
  };
  std::unique_ptr<Document> copy = Document::CopyWithGeometry(part, detach);
  if (copied != nullptr)
    *copied += made;
  if (failed) {
    if (error)
      *error = "a body's shape would not copy for the worker "
               "(BRepBuilderAPI_Copy failed), and the worker may not read "
               "the part's own";
    return nullptr;
  }
  return copy;
}

} // namespace

std::unique_ptr<Document> MotionWorkerCopy(AppState& state,
                                           const Document& part,
                                           std::string* error,
                                           std::shared_ptr<const void>* holds) {
  MotionShapeCopies* kept = KeptCopies(state);
  if (kept != nullptr && holds != nullptr)
    *holds = kept->token;
  return CopyDetached(part, kept, error);
}

SubtreeRefs WalkSubtree(AppState& state, const AssemblyDocument& root) {
  SubtreeRefs refs;
  const assembly::PartResolver resolve = PartResolverFor(state);
  const assembly::AssemblyResolver asmResolve = AssemblyResolverFor(state);
  refs.partConfigs = assembly::SubtreePartConfigurations(root, asmResolve);
  std::set<uint64_t> seenAssemblies;
  for (const auto& [slotId, version] :
       assembly::SubtreeVersions(root, resolve, asmResolve)) {
    (void)version;
    if (AssemblyDocById(state, slotId) != nullptr &&
        seenAssemblies.insert(slotId).second)
      refs.assemblies.push_back(slotId);
  }
  return refs;
}

namespace {

std::string RevisionOf(AppState& state, const AssemblyDocument& asmDoc,
                       uint64_t studyId) {
  const auto* study = asmDoc.FindMotionStudyById(studyId);
  if (!study)
    return {};
  nlohmann::json revision{{"assembly", reinterpret_cast<uintptr_t>(&asmDoc)},
                          {"content", motion::AssemblyDigest(asmDoc)},
                          {"study", DocumentIO::MotionStudyToJson(*study)}};
  auto children = nlohmann::json::array();
  for (const auto& [id, version] : assembly::SubtreeVersions(
           asmDoc, PartResolverFor(state), AssemblyResolverFor(state))) {
    auto row = nlohmann::json{{"id", id}, {"version", version}};
    if (const AssemblyDocument* sub = AssemblyDocById(state, id))
      row["version"] = motion::AssemblyDigest(*sub);
    if (auto* part = PartDocById(state, id))
      row["instance"] = part->InstanceId();
    children.push_back(std::move(row));
  }
  revision["children"] = std::move(children);
  return revision.dump();
}

std::string Revision(AppState& state, uint64_t studyId) {
  if (!state.assembly)
    return {};
  return RevisionOf(state, *state.assembly, studyId);
}

// Everything a run reads, copied so the worker shares nothing with the tab.
struct MotionRun {
  uint64_t studyId = 0;
  uint64_t ranAgainst = 0; // the assembly's InstanceId, not its address
  MotionStudy study;
  AssemblyDocument asmCopy;
  // (part, configuration) -> a copy evaluated in it
  std::map<std::pair<uint64_t, uint64_t>, std::unique_ptr<Document>> parts;
  std::map<uint64_t, std::unique_ptr<AssemblyDocument>> assemblies;
  std::map<const void*, std::shared_ptr<const collide::Mesh>> meshes;
  motion::Result result;
  std::shared_ptr<collide::ExactContactCache> contacts;
  std::string revision;
  uint64_t inputHash = 0; // motion::InputKey of what this run reads
  std::chrono::steady_clock::time_point started;
  // Set when `parts` read the kept copies (MotionShapeCopies::token).
  std::shared_ptr<const void> holdsKept;
  std::string copiesNote; // what CopySubtree copied, for the log
};

// Copies of every document under the assembly, and a resolver over them.
bool CopySubtree(AppState& state, MotionRun& run, std::string* error) {
  const assembly::PartResolver resolve = PartResolverFor(state);
  const SubtreeRefs refs = WalkSubtree(state, *state.assembly);
  MotionShapeCopies* kept = KeptCopies(state);
  size_t copied = 0;
  if (kept != nullptr) {
    kept->round++;
    run.holdsKept = kept->token;
  }
  // One copy per (part, configuration), not per occurrence: a part placed
  // four times built four Documents to overwrite each other (16 copies for
  // 10 parts on the SO-101 gripper). CopyWithGeometry, not a plain copy: a
  // plain one ends in a Regenerate that re-executes every boolean in the
  // part -- 54% of a profile of this call -- and the run only READS it.
  // Its shapes are deep copies (MotionWorkerCopy): the bodies it is handed
  // are the tab's own, which the frame goes on meshing and cutting.
  //
  // A part placed mirrored is read as its opposite hand
  // (Document::Mirrored), which a copy carries only when the live part has
  // built it: built here, on the live part where it stays until an edit, so
  // its deep copies are kept with the rest. A copy left to reflect its own
  // bodies made new shapes every run, meshed again for the collision
  // meshes and unknown to every memo kept by shape.
  [[maybe_unused]] const auto built =
      assembly::Flatten(*state.assembly, resolve, AssemblyResolverFor(state));
  for (const auto& key : refs.partConfigs)
    if (const Document* pd = resolve(key.first, key.second)) {
      std::string why;
      run.parts[key] = CopyDetached(*pd, kept, &why, &copied);
      if (!run.parts[key]) {
        if (error)
          *error = why;
        return false;
      }
    }
  for (const uint64_t slotId : refs.assemblies)
    if (const AssemblyDocument* ad = AssemblyDocById(state, slotId))
      run.assemblies[slotId] = std::make_unique<AssemblyDocument>(*ad);
  // What this assembly's run did not read goes: the kept copies are one
  // assembly's, not every one the session has run.
  if (kept != nullptr)
    std::erase_if(kept->byShape, [kept](const auto& kv) {
      return kv.second.round != kept->round;
    });
  run.copiesNote =
      std::to_string(run.parts.size()) + " parts, " + std::to_string(copied) +
      " shapes deep-copied" +
      (kept != nullptr ? " (" + std::to_string(kept->byShape.size()) + " kept)"
                       : std::string(" (its own: another run holds the "
                                     "kept ones)"));
  return true;
}

assembly::PartResolver PartsOf(MotionRun& run) {
  return [&run](uint64_t id, uint64_t configuration) -> const Document* {
    const auto it = run.parts.find({id, configuration});
    return it == run.parts.end() ? nullptr : it->second.get();
  };
}

assembly::AssemblyResolver AssembliesOf(MotionRun& run) {
  return [&run](uint64_t id) -> const AssemblyDocument* {
    const auto it = run.assemblies.find(id);
    return it == run.assemblies.end() ? nullptr : it->second.get();
  };
}

// The triangulation is the one thing a run needs that MUTATES a shape
// (BRepMesh attaches it), so it happens here, on the main thread, before any
// worker exists. The shapes are the run's copies (MotionWorkerCopy), which
// no other running job's worker holds.
void PrebuildMeshes(MotionRun& run, MotionShapeCopies* kept) {
  // A mirrored placement's opposite hand (Document::Mirrored) and a leaf's
  // assembly-cut copy (Document::CutByAssembly) are built here, on the main
  // thread, like everything else the worker reads, and meshed with the
  // rest: a cut shares the faces it did not cut with the copy it was cut
  // from, so meshed in the worker it would write onto them.
  std::vector<const Document*> docs;
  for (const auto& [id, doc] : run.parts)
    docs.push_back(doc.get());
  if (const auto flat =
          assembly::Flatten(run.asmCopy, PartsOf(run), AssembliesOf(run)))
    for (const assembly::FlatInstance& inst : *flat)
      if ((inst.mirrored || inst.cutKey != 0) && inst.part != nullptr)
        docs.push_back(inst.part);
  if (!run.study.checkClash || run.study.clashMode != "mesh")
    return;
  const double deflection = run.study.clashDeflectionMm;
  std::set<const void*> keptCopies;
  if (kept != nullptr)
    for (const auto& [live, e] : kept->byShape)
      keptCopies.insert(e.copy.GeometryId());
  for (const Document* doc : docs)
    for (const Body& b : doc->GetBodies()) {
      if (b.reference || !b.shape.IsValid())
        continue;
      const void* key = b.shape.GeometryId();
      if (run.meshes.count(key))
        continue;
      // A kept copy's mesh from the run before. A body that is no kept copy
      // (an assembly cut's) is new to every run, and is not kept.
      if (kept != nullptr) {
        const auto it = kept->meshes.find({key, deflection});
        if (it != kept->meshes.end()) {
          it->second.round = kept->round;
          run.meshes[key] = it->second.mesh;
          continue;
        }
      }
      run.meshes[key] = collide::Mesh::Build(b.shape, deflection);
      if (kept != nullptr && keptCopies.count(key) != 0)
        kept->meshes[{key, deflection}] = {b.shape, run.meshes[key],
                                           kept->round};
    }
  if (kept != nullptr)
    std::erase_if(kept->meshes, [kept](const auto& kv) {
      return kv.second.round != kept->round;
    });
}

// The copies the worker reads, and the collision meshes it would otherwise
// build off the main thread.
bool CopyForWorker(AppState& state, MotionRun& run, std::string* error) {
  const auto t0 = std::chrono::steady_clock::now();
  if (!CopySubtree(state, run, error))
    return false;
  const auto t1 = std::chrono::steady_clock::now();
  // The kept copies' meshes are kept with them, when the run reads those.
  PrebuildMeshes(run, run.holdsKept ? state.motionShapeCopies.get() : nullptr);
  const auto ms = [](auto a, auto b) {
    return std::chrono::duration<double, std::milli>(b - a).count();
  };
  LOG_INFO("motion copies: {} in {:.0f} ms, collision meshes in {:.0f} ms",
           run.copiesNote, ms(t0, t1),
           ms(t1, std::chrono::steady_clock::now()));
  return true;
}

bool Prepare(AppState& state, uint64_t studyId, MotionRun& run,
             std::string* error, bool copyDocs,
             const RunOverride* override = nullptr) {
  if (!state.assembly) {
    if (error)
      *error = "the active document is not an assembly";
    return false;
  }
  const MotionStudy* s = state.assembly->FindMotionStudyById(studyId);
  if (!s) {
    if (error)
      *error = "no motion study with id " + std::to_string(studyId);
    return false;
  }
  const std::string why =
      motion::WhyNot(*state.assembly, *s, AssemblyResolverFor(state));
  if (!why.empty()) {
    if (error)
      *error = why;
    return false;
  }
  if (!state.motionContacts)
    state.motionContacts = std::make_shared<collide::ExactContactCache>();
  run.contacts = state.motionContacts;
  run.revision = Revision(state, studyId);
  run.studyId = studyId;
  run.ranAgainst = state.assembly->InstanceId();
  run.study = *s;
  // What THIS run checks. Applied to the copy only, after the revision was
  // taken from the stored study — so the study is not edited and a preview
  // of an unchanged study is not stale. Before PrebuildMeshes, which reads it.
  if (override) {
    run.study.checkClash = override->checkClash;
    run.study.clashMode = override->clashMode;
  }
  run.asmCopy = *state.assembly;
  run.started = std::chrono::steady_clock::now();
  // What the answer depends on, hashed from the live documents the copies
  // are about to be taken from (docs/simulation/README.md#studies-as-jobs).
  run.inputHash = motion::InputKey(*state.assembly, PartResolverFor(state),
                                   AssemblyResolverFor(state), run.study);
  // The copies exist so the worker shares nothing with the tab, and are made
  // only for a run that leaves the main thread — a synchronous run reads the
  // live documents it is blocking anyway. They are cheap now
  // (docs/assemblies/README.md#background-motion-copies-without-regenerating);
  // they were not, and a plain Document copy still is not.
  if (copyDocs)
    return CopyForWorker(state, run, error);
  return true;
}

// `result` as the study's own: what MotionResultFor answers, and what the
// assembly carries into the project when it is saved.
void Install(AppState& state, AssemblyDocument& asmDoc, uint64_t studyId,
             motion::Result result, std::string revision) {
  asmDoc.StoreMotionResult(studyId,
                           std::make_shared<const motion::Result>(result));
  state.motionResults[studyId] = std::move(result);
  state.motionResultRevisions[studyId] = std::move(revision);
}

// A result the session holds for exactly these inputs, installed as the
// study's own: the stored run answers, and nothing is computed.
bool ReuseStored(AppState& state, const MotionRun& run, JobStart* job) {
  if (job != nullptr && job->recompute)
    return false;
  const std::shared_ptr<const motion::Result> stored =
      state.motionResultsByInput.Find(run.inputHash);
  if (!stored)
    return false;
  if (state.motionPlaybackStudy == run.studyId)
    StopMotionPlayback(state);
  Install(state, *state.assembly, run.studyId, *stored, run.revision);
  if (job != nullptr)
    job->reused = true;
  return true;
}

// Keep a finished run by its input hash -- a whole one only: a cancelled or
// refused run is not the answer to its inputs.
void Remember(AppState& state, motion::Result& result, uint64_t inputHash) {
  result.inputHash = inputHash;
  if (!result.cancelled && result.error.empty())
    state.motionResultsByInput.Put(
        inputHash, std::make_shared<const motion::Result>(result));
}

} // namespace

bool StartMotionRun(AppState& state, uint64_t studyId, std::string* error,
                    const RunOverride* override, JobStart* jobStart) {
  auto run = std::make_shared<MotionRun>();
  if (!Prepare(state, studyId, *run, error, /*copyDocs=*/false, override))
    return false;
  // Answered from a stored run before asking whether one is running: a
  // reuse starts nothing, so it waits for nothing.
  if (ReuseStored(state, *run, jobStart))
    return true;
  if (BackgroundJobRunning(state, "motion")) {
    if (error)
      *error = "a motion study is already running (background_jobs lists "
               "it with its job id; cancel_study {job} stops it)";
    return false;
  }
  if (!CopyForWorker(state, *run, error))
    return false;
  // Keep the previous result visible, with its revision, while running.

  auto bg = std::make_unique<BackgroundJob>();
  bg->kind = "motion";
  bg->label = "Motion study '" + run->study.name + "'";
  bg->cancellable = true;
  bg->studyId = studyId;
  bg->owner = jobStart ? jobStart->owner : 0;
  BackgroundJob* raw = bg.get();
  bg->thread = std::thread([run, raw]() {
    ArmOccSignalHandlers();
    run->result = motion::Run(
        run->asmCopy, PartsOf(*run), AssembliesOf(*run), run->study,
        [raw] { return raw->cancel.load(); },
        [raw](double f) { raw->fraction.store(f); }, &run->meshes,
        run->contacts.get());
    raw->error = run->result.error;
    raw->done.store(true); // last
  });
  bg->finish = [run](AppState& s) {
    Remember(s, run->result, run->inputHash);
    // Only for the document it was run against: a tab switched underneath
    // a run does not receive somebody else's collision table.
    if (s.assembly && s.assembly->InstanceId() == run->ranAgainst) {
      // The poses being played are about to be replaced.
      if (s.motionPlaybackStudy == run->studyId)
        StopMotionPlayback(s);
      Install(s, *s.assembly, run->studyId, std::move(run->result),
              run->revision);
    }
    return true;
  };
  BackgroundJob& started = StartBackgroundJob(state, std::move(bg));
  if (jobStart)
    jobStart->jobId = started.id;
  return true;
}

motion::Result RunMotionNow(AppState& state, uint64_t studyId,
                            JobStart* jobStart) {
  MotionRun run;
  std::string error;
  if (!Prepare(state, studyId, run, &error, /*copyDocs=*/false)) {
    motion::Result r;
    r.error = error;
    return r;
  }
  if (ReuseStored(state, run, jobStart))
    return state.motionResults[studyId];
  // A caller that hangs up mid-run stops it: nobody is left to read it.
  const std::function<bool()> gone = state.rpcCallerGone;
  motion::Result r = motion::Run(run.asmCopy, PartResolverFor(state),
                                 AssemblyResolverFor(state), run.study, gone,
                                 nullptr, &run.meshes, run.contacts.get());
  Remember(state, r, run.inputHash);
  if (state.motionPlaybackStudy == studyId)
    StopMotionPlayback(state);
  Install(state, *state.assembly, studyId, r, run.revision);
  return r;
}

const motion::Result* MotionResultFor(const AppState& state, uint64_t studyId) {
  const auto it = state.motionResults.find(studyId);
  return it == state.motionResults.end() ? nullptr : &it->second;
}

void DropMotionResult(AppState& state, uint64_t studyId) {
  state.motionResults.erase(studyId);
  state.motionResultRevisions.erase(studyId);
  if (state.assembly)
    state.assembly->StoreMotionResult(studyId, nullptr);
}

void AdoptSavedMotionResults(AppState& state) {
  if (!state.assembly)
    return;
  for (const uint64_t id : state.assembly->MotionResultIds()) {
    const std::shared_ptr<const motion::Result> saved =
        state.assembly->MotionResult(id);
    const MotionStudy* study = state.assembly->FindMotionStudyById(id);
    if (!saved || study == nullptr)
      continue;
    // The session's own (a tab switched back to): it keeps the revision it
    // was run at, which says whether anything moved since.
    const auto have = state.motionResults.find(id);
    if (have != state.motionResults.end() &&
        have->second.inputHash == saved->inputHash)
      continue;
    // Current when the inputs hash as they did when it ran; stale (a
    // revision nothing produces) when they do not.
    const bool current =
        saved->inputHash != 0 &&
        motion::InputKey(*state.assembly, PartResolverFor(state),
                         AssemblyResolverFor(state),
                         *study) == saved->inputHash;
    state.motionResults[id] = *saved;
    state.motionResultRevisions[id] =
        current ? Revision(state, id) : std::string("saved, inputs moved");
    if (current && !saved->cancelled && saved->error.empty())
      state.motionResultsByInput.Put(saved->inputHash, saved);
  }
}

void InstallMotionResult(AppState& state, size_t slotIndex, uint64_t studyId,
                         const motion::Result& result) {
  if (slotIndex >= state.parts.size() ||
      state.parts[slotIndex].kind != DocKind::Assembly)
    return;
  const bool active = static_cast<int>(slotIndex) == state.activePart &&
                      state.assembly != nullptr;
  AssemblyDocument* asmDoc =
      active ? state.assembly.get() : state.parts[slotIndex].assembly.get();
  if (asmDoc == nullptr || asmDoc->FindMotionStudyById(studyId) == nullptr)
    return;
  if (active && state.motionPlaybackStudy == studyId)
    StopMotionPlayback(state);
  std::string rev = RevisionOf(state, *asmDoc, studyId);
  const auto shared = std::make_shared<const motion::Result>(result);
  asmDoc->StoreMotionResult(studyId, shared);
  if (active) {
    state.motionResults[studyId] = result;
    state.motionResultRevisions[studyId] = std::move(rev);
  } else {
    state.parts[slotIndex].motionResults[studyId] = result;
    state.parts[slotIndex].motionResultRevisions[studyId] = std::move(rev);
  }
  if (result.inputHash != 0 && !result.cancelled && result.error.empty())
    state.motionResultsByInput.Put(result.inputHash, shared);
}

bool MotionResultStale(AppState& state, uint64_t studyId) {
  const auto it = state.motionResultRevisions.find(studyId);
  return it == state.motionResultRevisions.end() ||
         it->second != Revision(state, studyId);
}

std::string MotionStaleWhy(AppState& state, uint64_t studyId) {
  const auto it = state.motionResultRevisions.find(studyId);
  if (it == state.motionResultRevisions.end())
    return "it has not run";
  const std::string now = Revision(state, studyId);
  if (it->second == now)
    return {};
  if (it->second == "saved, inputs moved")
    return "its saved run's inputs no longer hash as they did when it ran";
  nlohmann::json was, is;
  try {
    was = nlohmann::json::parse(it->second);
    is = nlohmann::json::parse(now);
  } catch (const std::exception&) {
    return "its inputs changed";
  }
  std::vector<std::string> why;
  if (was.value("assembly", uintptr_t{0}) != is.value("assembly", uintptr_t{0}))
    why.push_back("the assembly was reopened");
  else if (was.value("content", uint64_t{0}) !=
           is.value("content", uint64_t{0}))
    why.push_back("the assembly changed since (an occurrence, a mate, or a "
                  "flexible placement's configuration: put it back as it "
                  "was when the study ran, or run the study again)");
  if (was.contains("study") && is.contains("study") &&
      was["study"] != is["study"]) {
    std::string keys;
    for (const auto& [k, v] : is["study"].items())
      if (!was["study"].contains(k) || was["study"][k] != v)
        keys += (keys.empty() ? "" : ", ") + k;
    for (const auto& [k, v] : was["study"].items())
      if (!is["study"].contains(k))
        keys += (keys.empty() ? "" : ", ") + k;
    why.push_back("the study's own " + keys);
  }
  if (was.contains("children") && is.contains("children")) {
    std::map<uint64_t, nlohmann::json> before;
    for (const auto& row : was["children"])
      before[row.value("id", uint64_t{0})] = row;
    std::vector<std::string> parts;
    for (const auto& row : is["children"]) {
      const uint64_t id = row.value("id", uint64_t{0});
      const auto b = before.find(id);
      if (b != before.end() && b->second == row)
        continue;
      std::string name = std::to_string(id);
      for (const auto& slot : state.parts)
        if (slot.id == id)
          name = "'" + slot.name + "'";
      parts.push_back(name);
    }
    if (!parts.empty()) {
      std::string list;
      for (size_t k = 0; k < parts.size() && k < 4; k++)
        list += (k ? ", " : "") + parts[k];
      if (parts.size() > 4)
        list += " and " + std::to_string(parts.size() - 4) + " more";
      why.push_back((parts.size() == 1 ? "part " : "parts ") + list +
                    " changed");
    }
  }
  if (why.empty())
    return "its inputs changed";
  std::string out;
  for (size_t k = 0; k < why.size(); k++)
    out += (k ? "; " : "") + why[k];
  return out;
}

namespace {

// The study, ready to be posed: validated, and under the configuration it
// names. A study that names its configuration is posed under it: a pose of
// the "full load" study with the rack at idle would be a pose the study
// never made. Switching is a document change, so it is an undo step.
MotionStudy* StudyToPose(AppState& state, uint64_t studyId,
                         std::string* error) {
  const auto fail = [&](const std::string& m) -> MotionStudy* {
    if (error)
      *error = m;
    return nullptr;
  };
  if (!state.assembly)
    return fail("the active document is not an assembly");
  MotionStudy* s = state.assembly->FindMotionStudyById(studyId);
  if (!s)
    return fail("no motion study with id " + std::to_string(studyId));
  const std::string why =
      motion::WhyNot(*state.assembly, *s, AssemblyResolverFor(state));
  if (!why.empty())
    return fail(why);
  if (s->configuration &&
      state.assembly->ActiveConfiguration() != *s->configuration) {
    SnapshotAssembly(state);
    state.assembly->SetActiveConfiguration(*s->configuration);
    SolveActiveAssembly(state);
  }
  return s;
}

// WALK the driver to `target`, in the study's own steps, rather than jumping
// to it.
//
// A mechanism's pose is not a function of its driver alone. A slider-crank
// at 180 degrees has the crank and rod collinear, and BOTH branches close
// the loop exactly — the piston at +107 and the piston at -193 are equally
// valid answers to "crank at 180". Which one the solver returns depends on
// where it started, and jumping 90 degrees into that singularity landed the
// engine on the mirrored branch: the piston out through the bottom of the
// crankcase, reported as a clean solve because it IS one.
//
// The run does not have this problem, because it walks its samples in
// order and each solve starts from the last. A scrub is the same path at
// the same spacing, so it costs what one run sample costs per step and is
// bounded by the study's own sample count.
void WalkDriver(AppState& state, const MotionStudy& s, double target) {
  // The driver may be inside a flexible placement (v129): read and set
  // through its path, which for this document's own mates is empty.
  const assembly::AssemblyResolver subs = AssemblyResolverFor(state);
  const double current = assembly::MateDofAt(*state.assembly, s.driverPath,
                                             s.driverMate, s.driverDof, subs)
                             .value_or(0.0);
  const double span = s.to - s.from;
  const int steps = std::max(s.samples - 1, 1);
  const double stride = std::abs(span) / steps;
  int walk = 1;
  if (stride > 1e-12)
    walk = static_cast<int>(std::ceil(std::abs(target - current) / stride));
  walk = std::clamp(walk, 1, steps);
  for (int k = 1; k <= walk; k++) {
    const double v = current + (target - current) * (double(k) / walk);
    assembly::SetMateDofAt(*state.assembly, s.driverPath, s.driverMate,
                           s.driverDof, v, subs);
    SolveActiveAssemblyDriven(state, s.driverMate, s.driverDof,
                              /*diagnose=*/false, // a motion sample
                              s.driverPath);
  }
  state.gpu.syncedDocumentVersion = UINT64_MAX; // the placements changed
}

// The study's result as the answer from where ApplyMotionSample just left
// the assembly (docs/simulation/README.md#studies-as-jobs). The start pose
// is an input -- a run walks from it to the first sample, and where that
// walk begins picks the branch -- but a pose written in from the result's
// own samples is on the path the result describes, so walking back from it
// retraces that path. Without this, every leave_at after the first hashed
// a pose the store had never seen and ran the whole study again, and the
// result read stale. Only the result being posed from is re-keyed: another
// study's start pose really did move. The hash it was run for stays in the
// store, so an undo back to that pose is answered too.
void RekeyAfterLeave(AppState& state, uint64_t studyId,
                     const motion::Result& posedFrom) {
  const auto it = state.motionResults.find(studyId);
  if (it == state.motionResults.end() || posedFrom.inputHash == 0 ||
      it->second.inputHash != posedFrom.inputHash)
    return;
  const MotionStudy* s = state.assembly->FindMotionStudyById(studyId);
  if (s == nullptr)
    return;
  motion::Result& installed = it->second;
  installed.inputHash = motion::InputKey(
      *state.assembly, PartResolverFor(state), AssemblyResolverFor(state), *s);
  const auto shared = std::make_shared<const motion::Result>(installed);
  if (!installed.cancelled && installed.error.empty())
    state.motionResultsByInput.Put(installed.inputHash, shared);
  // What the project saves with the assembly: a project saved here reopens
  // with its result current.
  state.assembly->StoreMotionResult(studyId, shared);
  state.motionResultRevisions[studyId] = Revision(state, studyId);
}

} // namespace

bool ApplyMotionPose(AppState& state, uint64_t studyId, double t,
                     std::string* error) {
  MotionStudy* s = StudyToPose(state, studyId, error);
  if (!s)
    return false;
  WalkDriver(state, *s, motion::ValueAt(*s, t));
  return true;
}

bool ApplyMotionValue(AppState& state, uint64_t studyId, int sample,
                      double value, std::string* error) {
  MotionStudy* s = StudyToPose(state, studyId, error);
  if (!s)
    return false;
  const int steps = std::max(s->samples - 1, 1);
  const double t = static_cast<double>(std::clamp(sample, 0, steps)) / steps;
  WalkDriver(state, *s, motion::ValueAt(*s, t)); // onto the run's own path
  WalkDriver(state, *s, value); // under one spacing: a single step
  return true;
}

bool ApplyMotionSample(AppState& state, uint64_t studyId,
                       const motion::Result& result, size_t sample,
                       const double* value, std::string* error) {
  const auto fail = [&](const std::string& m) {
    if (error)
      *error = m;
    return false;
  };
  if (sample >= result.samples.size())
    return fail("sample " + std::to_string(sample) + " of a run with " +
                std::to_string(result.samples.size()) + " samples");
  const motion::Sample& at = result.samples[sample];
  if (!at.solved)
    return fail("sample " + std::to_string(sample) +
                " did not solve (residual " + std::to_string(at.residualMm) +
                " mm), so the run has no pose there to leave the assembly in");
  MotionStudy* s = StudyToPose(state, studyId, error);
  if (!s)
    return false;
  AssemblyDocument& asmDoc = *state.assembly;
  const assembly::AssemblyResolver subs = AssemblyResolverFor(state);
  // Where the run had everything: each top-level placement, and each moving
  // mate's value (a flexible placement's inner ones through its path).
  // One the run did not move keeps its bits, and one back where it stood
  // as saved takes those (assembly::PoseToWrite): a sample's matrix read
  // back is a few ULP, or a quaternion's sign, off the pose it came from.
  for (const auto& [occId, world] : at.worlds)
    if (Occurrence* o = asmDoc.FindById(occId)) {
      glm::dvec3 pos = glm::dvec3(world[3]);
      glm::dquat rot = glm::normalize(glm::quat_cast(glm::dmat3(world)));
      if (assembly::PoseToWrite(pos, rot, asmDoc, *o)) {
        o->position = pos;
        o->orientation = rot;
      }
    }
  for (const motion::Sample::MateValue& v : at.mates) {
    if (v.turns)
      assembly::SetMateDofAt(asmDoc, v.path, v.mate, MateDof::Rotation,
                             v.rotation, subs);
    if (v.slides)
      assembly::SetMateDofAt(asmDoc, v.path, v.mate, MateDof::Offset, v.offset,
                             subs);
  }
  if (value != nullptr)
    assembly::SetMateDofAt(asmDoc, s->driverPath, s->driverMate, s->driverDof,
                           *value, subs);
  // The one solve: from the recorded pose it only settles, and to a value
  // between samples it is the single step the walk would have ended on.
  SolveActiveAssemblyDriven(state, s->driverMate, s->driverDof,
                            /*diagnose=*/false, s->driverPath);
  state.gpu.syncedDocumentVersion = UINT64_MAX; // the placements changed
  RekeyAfterLeave(state, studyId, result);
  return true;
}

bool ExportMotionGlb(AppState& state, uint64_t studyId, const std::string& path,
                     std::string* error, size_t* nodesOut, size_t* framesOut) {
  const auto fail = [&](const std::string& m) {
    if (error)
      *error = m;
    return false;
  };
  if (!state.assembly)
    return fail("the active document is not an assembly");
  const MotionStudy* s = state.assembly->FindMotionStudyById(studyId);
  if (!s)
    return fail("no motion study with id " + std::to_string(studyId));
  const motion::Result* r = MotionResultFor(state, studyId);
  if (!r || r->samples.empty())
    return fail("motion study '" + s->name +
                "' has not been run — run_motion_study first; the export is "
                "the run's poses, not a guess at them");
  for (size_t i = 0; i < r->samples.size(); i++)
    if (!r->samples[i].solved)
      return fail("sample " + std::to_string(i) + " of '" + s->name +
                  "' did not solve (residual " +
                  std::to_string(r->samples[i].residualMm) +
                  " mm) — an animation that held a frame there would be "
                  "a lie; fix the mechanism and run it again");

  // One node per top-level occurrence: its leaves' meshes in ITS frame, so
  // the node's keyframes are the occurrence placements the run recorded —
  // and, inside a FLEXIBLE placement (v129), one per occurrence of it that
  // moves, keyed {root, occurrence}; what does not move rides in the root's.
  auto flat = assembly::Flatten(*state.assembly, PartResolverFor(state),
                                AssemblyResolverFor(state));
  if (!flat)
    return fail(flat.error());
  using Key = std::pair<uint64_t, uint64_t>;
  std::set<Key> moving;
  for (const motion::Sample::LeafWorld& l : r->samples.front().leaves)
    moving.insert({l.root, l.occurrence});
  std::map<Key, glb::Node> nodes;
  for (const Occurrence& o : state.assembly->GetOccurrences()) {
    if (!o.visible || state.assembly->OccurrenceSuppressed(o.id))
      continue;
    const glm::dmat4 rootWorld = OccurrenceMatrix(o);
    for (const assembly::FlatInstance& inst : *flat) {
      if (inst.rootOccurrenceId != o.id || !inst.visible || !inst.part)
        continue;
      Key key{o.id, 0};
      glm::dmat4 frame = rootWorld;
      if (!inst.innerIds.empty() && moving.count({o.id, inst.innerIds[0]})) {
        key.second = inst.innerIds[0];
        frame = rootWorld *
                (inst.levels.size() >= 2 ? inst.levels[1].local : inst.local);
      }
      glb::Node& n = nodes[key];
      if (n.name.empty())
        n.name = key.second == 0
                     ? o.name
                     : o.name + "/" +
                           (inst.levels.size() >= 2 ? inst.levels[1].name
                                                    : inst.name);
      const glm::dmat4 inv = glm::inverse(frame);
      for (const Body& b : inst.part->GetBodies()) {
        if (b.reference || !b.shape.IsValid())
          continue;
        glb::AppendShape(n.mesh, b.shape, inv * inst.world);
      }
    }
  }
  std::erase_if(
      nodes, [](const auto& kv) { return kv.second.mesh.positions.empty(); });
  // Keyframes from the run. 24 frames per second, so a 49-sample study
  // plays in two seconds: derived from the sample count, not a duration
  // someone typed.
  std::vector<double> times;
  for (const motion::Sample& sample : r->samples)
    times.push_back(sample.t * (r->samples.size() - 1) / 24.0);
  std::vector<glb::Node> out;
  for (auto& [key, n] : nodes) {
    for (const motion::Sample& sample : r->samples) {
      glm::dmat4 world(1.0);
      if (key.second == 0) {
        for (const auto& [occId, m] : sample.worlds)
          if (occId == key.first)
            world = m;
      } else {
        for (const motion::Sample::LeafWorld& l : sample.leaves)
          if (l.root == key.first && l.occurrence == key.second)
            world = l.world;
      }
      n.keyframes.push_back(world);
    }
    out.push_back(std::move(n));
  }
  if (!glb::Write(path, out, times, error))
    return false;
  if (nodesOut)
    *nodesOut = out.size();
  if (framesOut)
    *framesOut = times.size();
  return true;
}

// --- playback (docs/ui/panels.md#assembly-tab-the-model-panel) ---------------

namespace {
// kPlaybackSamplesPerSecond (MotionActions.h) is the rate the GLB export
// plays at too, so the panel and the exported file show a study at the same
// speed.
constexpr double kMaxPlaybackStep = 0.25; // s: a stalled frame does not skip

bool FindWorld(const motion::Sample& s, uint64_t occId, glm::dmat4& out) {
  for (const auto& [id, m] : s.worlds)
    if (id == occId) {
      out = m;
      return true;
    }
  return false;
}

bool FindLeaf(const motion::Sample& s, uint64_t root, uint64_t occ,
              glm::dmat4& out) {
  for (const motion::Sample::LeafWorld& l : s.leaves)
    if (l.root == root && l.occurrence == occ) {
      out = l.world;
      return true;
    }
  return false;
}

// Rigid placements: position lerped, orientation slerped, between the two
// samples either side.
glm::dmat4 Blend(const glm::dmat4& a, const glm::dmat4& b, double f) {
  const glm::dquat qa = glm::normalize(glm::quat_cast(glm::dmat3(a)));
  const glm::dquat qb = glm::normalize(glm::quat_cast(glm::dmat3(b)));
  const glm::dvec3 p = glm::mix(glm::dvec3(a[3]), glm::dvec3(b[3]), f);
  return glm::translate(glm::dmat4(1.0), p) *
         glm::mat4_cast(glm::slerp(qa, qb, f));
}

// The two samples playback stands between, and how far along.
bool PlaybackSpan(const AppState& state, const motion::Result*& r, size_t& i,
                  double& f) {
  if (state.motionPlaybackStudy == 0)
    return false;
  r = state.motionPlaybackPinned
          ? state.motionPlaybackPinned.get()
          : MotionResultFor(state, state.motionPlaybackStudy);
  if (!r || r->samples.size() < 2)
    return false;
  const size_t n = r->samples.size();
  const double pos = std::clamp(state.motionPlaybackPos, 0.0, double(n - 1));
  i = std::min(static_cast<size_t>(pos), n - 2);
  f = pos - double(i);
  return true;
}

void PushAllLive(AppState& state) {
  if (!state.assembly)
    return;
  for (const Occurrence& o : state.assembly->GetOccurrences())
    PushOccurrenceLive(state, o.id);
  FollowPlaybackCaps(state); // a section's cut faces go with them
}
} // namespace

std::string MotionPosesRefusal(const motion::Result& r) {
  if (!r.error.empty())
    return r.error;
  if (r.cancelled)
    return "the run was cancelled";
  if (r.samples.size() < 2)
    return "the run has fewer than two samples";
  for (size_t i = 0; i < r.samples.size(); i++)
    if (!r.samples[i].solved)
      return "sample " + std::to_string(i) +
             " did not solve, so there is no pose to show there";
  return {};
}

std::shared_ptr<MotionPoses> PosesToPlay(AppState& state, uint64_t studyId,
                                         std::string* error) {
  auto poses = std::make_shared<MotionPoses>();
  if (MotionPlaybackRefusal(state, studyId).empty()) {
    // The stored run, fresh and whole: the poses Play would show. A copy,
    // so a run finishing meanwhile cannot change them under the video.
    poses->result = std::make_shared<const motion::Result>(
        *MotionResultFor(state, studyId));
    poses->done.store(true);
    return poses;
  }
  // No run to play: make one, without the collision checks — only the poses
  // are wanted, and the exact checks can take minutes on an engine.
  auto run = std::make_shared<MotionRun>();
  RunOverride preview;
  preview.checkClash = false;
  if (!Prepare(state, studyId, *run, error, /*copyDocs=*/true, &preview))
    return nullptr;
  MotionPoses* raw = poses.get();
  poses->worker = std::thread([run, raw] {
    ArmOccSignalHandlers();
    auto r = std::make_shared<motion::Result>(motion::Run(
        run->asmCopy, PartsOf(*run), AssembliesOf(*run), run->study,
        [raw] { return raw->cancel.load(); }, nullptr, &run->meshes,
        run->contacts.get()));
    raw->error = MotionPosesRefusal(*r);
    raw->result = std::move(r);
    raw->done.store(true); // last
  });
  return poses;
}

void ShowMotionPoses(AppState& state, uint64_t studyId,
                     const std::shared_ptr<const motion::Result>& poses,
                     double pos) {
  if (state.motionPlaybackStudy != studyId ||
      state.motionPlaybackPinned != poses) {
    state.motionPlaybackStudy = studyId;
    state.motionPlaybackPinned = poses;
    state.gpu.syncedDocumentVersion =
        UINT64_MAX; // a full resync reads them too
  }
  state.motionPlaying = false; // the caller moves it
  state.motionPlaybackPos = pos;
  PushAllLive(state); // matrices only: no solve, no re-tessellation
}

std::string MotionPlaybackRefusal(AppState& state, uint64_t studyId) {
  if (!state.assembly)
    return "the active document is not an assembly";
  if (!state.assembly->FindMotionStudyById(studyId))
    return "no motion study with id " + std::to_string(studyId);
  const motion::Result* r = MotionResultFor(state, studyId);
  if (!r || r->samples.size() < 2)
    return "run it first (Preview or Validate): playback shows the poses a "
           "run made";
  if (r->cancelled)
    return "the last run was cancelled; run it again";
  if (MotionResultStale(state, studyId))
    return "the result is stale (the model or the study changed); run it "
           "again";
  for (size_t i = 0; i < r->samples.size(); i++)
    if (!r->samples[i].solved)
      return "sample " + std::to_string(i) +
             " did not solve, so there is no pose to show there";
  return {};
}

bool StartMotionPlayback(AppState& state, uint64_t studyId, std::string* why) {
  const std::string no = MotionPlaybackRefusal(state, studyId);
  if (!no.empty()) {
    if (why)
      *why = no;
    return false;
  }
  StopSequencePlayback(state); // both place the same occurrences
  if (state.motionPlaybackStudy != studyId)
    state.motionPlaybackPos = 0.0; // a new study starts at its beginning
  state.motionPlaybackStudy = studyId;
  state.motionPlaying = true;
  state.motionPlaybackLastTick = -1.0;          // the first tick sets the clock
  state.gpu.syncedDocumentVersion = UINT64_MAX; // pickers follow the pose
  return true;
}

void StopMotionPlayback(AppState& state) {
  if (state.motionPlaybackStudy == 0)
    return;
  state.motionPlaybackStudy = 0;
  state.motionPlaybackPinned.reset();
  state.motionPlaying = false;
  state.motionPlaybackPos = 0.0;
  // Back to the document's own placements, and picking with them.
  state.gpu.syncedDocumentVersion = UINT64_MAX;
}

void TickMotionPlayback(AppState& state, double now) {
  TickSequencePlayback(state, now);
  if (state.motionPlaybackStudy == 0)
    return;
  // Poses a video export is showing: it moves them itself, and they are not
  // the stored result, so that result's staleness is no reason to stop.
  if (state.motionPlaybackPinned)
    return;
  // Anything that invalidated the result — an edit, a new run, a tab
  // switch — ends playback rather than showing poses of something else.
  if (!MotionPlaybackRefusal(state, state.motionPlaybackStudy).empty()) {
    StopMotionPlayback(state);
    return;
  }
  if (!state.motionPlaying) {
    state.motionPlaybackLastTick = -1.0;
    return;
  }
  const motion::Result* r = MotionResultFor(state, state.motionPlaybackStudy);
  const double last = static_cast<double>(r->samples.size() - 1);
  if (state.motionPlaybackLastTick >= 0.0) {
    const double dt =
        std::clamp(now - state.motionPlaybackLastTick, 0.0, kMaxPlaybackStep);
    state.motionPlaybackPos += dt * kPlaybackSamplesPerSecond;
    if (state.motionPlaybackPos > last) // loop: a mechanism runs round
      state.motionPlaybackPos = std::fmod(state.motionPlaybackPos, last);
  }
  state.motionPlaybackLastTick = now;
  PushAllLive(state); // matrices only: no solve, no re-tessellation
}

bool MotionPlaybackWorld(const AppState& state, uint64_t occurrenceId,
                         glm::dmat4& world) {
  // An assembly sequence being played is the other pose playback shows.
  if (SequencePlaybackWorld(state, occurrenceId, world))
    return true;
  const motion::Result* r = nullptr;
  size_t i = 0;
  double f = 0.0;
  if (!PlaybackSpan(state, r, i, f))
    return false;
  glm::dmat4 a, b;
  if (!FindWorld(r->samples[i], occurrenceId, a) ||
      !FindWorld(r->samples[i + 1], occurrenceId, b))
    return false;
  world = Blend(a, b, f);
  return true;
}

bool MotionPlaybackLocal(AppState& state, const Occurrence& root,
                         const std::vector<uint64_t>& innerPath,
                         const glm::dmat4& docLocal, glm::dmat4& local) {
  if (!root.flexible || innerPath.empty())
    return false;
  const motion::Result* r = nullptr;
  size_t i = 0;
  double f = 0.0;
  if (!PlaybackSpan(state, r, i, f))
    return false;
  glm::dmat4 la, lb, ra, rb;
  if (!FindLeaf(r->samples[i], root.id, innerPath[0], la) ||
      !FindLeaf(r->samples[i + 1], root.id, innerPath[0], lb) ||
      !FindWorld(r->samples[i], root.id, ra) ||
      !FindWorld(r->samples[i + 1], root.id, rb))
    return false;
  const AssemblyDocument* sub = AssemblyDocById(state, root.partId);
  const Occurrence* inner = sub ? sub->FindById(innerPath[0]) : nullptr;
  if (inner == nullptr)
    return false;
  // docLocal = P * rest, with P where the document has that occurrence now;
  // the played one stands at the leaf's recorded pose instead.
  // By hand, as Flatten composed docLocal
  // (docs/assemblies/README.md#mirrored-sub-assemblies).
  const glm::dmat4 rest =
      glm::inverse(assembly::HandedStep(assembly::InnerPlacement(root, *inner),
                                        root.mirror, *inner,
                                        PartResolverFor(state))
                       .local) *
      docLocal;
  local = glm::inverse(Blend(ra, rb, f)) * Blend(la, lb, f) * rest;
  return true;
}

// --- Holds -------------------------------------------------------------------

std::string WhyNotMotionHolds(AppState& state, const MotionStudy& study,
                              const std::vector<MotionHold>& holds) {
  if (!state.assembly)
    return "no assembly tab is active";
  MotionStudy probe = study;
  probe.holds = holds;
  for (size_t k = 0; k < holds.size(); k++)
    if (std::string why = motion::WhyNotHold(*state.assembly, probe, k,
                                             PartResolverFor(state),
                                             AssemblyResolverFor(state));
        !why.empty())
      return why;
  return {};
}

bool SetMotionHolds(AppState& state, uint64_t studyId,
                    std::vector<MotionHold> holds, std::string* error) {
  const auto fail = [&](std::string why) {
    if (error)
      *error = std::move(why);
    return false;
  };
  if (!state.assembly)
    return fail("no assembly tab is active");
  MotionStudy* s = state.assembly->FindMotionStudyById(studyId);
  if (s == nullptr)
    return fail("no motion study " + std::to_string(studyId));
  if (std::string why = WhyNotMotionHolds(state, *s, holds); !why.empty())
    return fail(std::move(why));
  SnapshotAssembly(state);
  s = state.assembly->FindMotionStudyById(studyId);
  s->holds = std::move(holds);
  DropMotionResult(state, studyId);
  state.assembly->BumpVersion();
  return true;
}

// --- Nearest approach as a job ----------------------------------------------

namespace {

// The sliced job's own state: the studies still to bring up to date, the
// study run it is waiting for, then the measure on its worker. The worker
// touches only `in` (the bodies copied) and its own atomics.
struct ClearanceJob {
  std::vector<uint64_t> studies;
  motion::NearestAsk ask;
  MotionClearanceDone done;
  uint64_t against = 0; // the assembly's InstanceId, not its address
  std::vector<std::string> revisions; // each study's run, as measured over
  uint64_t owner = 0;
  size_t next = 0;
  uint64_t waitingJob = 0; // the "motion" job it started, 0 = none
  std::shared_ptr<motion::NearestIn> in;
  motion::NearestOut out;
  std::thread worker;
  std::atomic<bool> cancel{false};
  std::atomic<bool> finished{false};
  std::atomic<double> fraction{0.0};
  bool delivered = false;
  ~ClearanceJob() {
    cancel.store(true);
    if (worker.joinable())
      worker.join();
  }
  void Deliver(AppState& s, std::string error) {
    if (delivered)
      return;
    delivered = true;
    MotionClearanceOutcome o;
    o.studies = studies;
    o.asmInstance = against;
    o.error = std::move(error);
    if (o.error.empty()) {
      o.in = in;
      o.out = out;
      o.revisions = revisions;
    }
    if (done)
      done(s, o);
  }
  // One tick on the main thread; true once it has delivered.
  bool Tick(AppState& s, BackgroundJob& job) {
    if (!s.assembly || s.assembly->InstanceId() != against) {
      if (waitingJob != 0)
        (void)CancelBackgroundJobById(s, waitingJob,
                                      "its motion_clearance's tab was left");
      Deliver(s, "the assembly it measures is no longer the active tab");
      return true;
    }
    if (!in) {
      if (job.cancel.load()) {
        if (waitingJob != 0)
          (void)CancelBackgroundJobById(s, waitingJob,
                                        "its motion_clearance was cancelled");
        Deliver(s, "cancelled");
        return true;
      }
      while (next < studies.size()) {
        const uint64_t sid = studies[next];
        const MotionStudy* study = s.assembly->FindMotionStudyById(sid);
        if (study == nullptr) {
          Deliver(s, "motion study " + std::to_string(sid) + " is gone");
          return true;
        }
        if (waitingJob != 0) {
          if (BackgroundJob* run = FindBackgroundJobById(s, waitingJob)) {
            job.label =
                "Nearest approach: running study '" + study->name + "' first";
            job.fraction.store(run->fraction.load() >= 0.0
                                   ? 0.5 * run->fraction.load()
                                   : -1.0);
            return false;
          }
          waitingJob = 0;
          const motion::Result* r = MotionResultFor(s, sid);
          if (r == nullptr || !r->error.empty()) {
            Deliver(s, "study " + std::to_string(sid) + " did not run" +
                           (r ? ": " + r->error : std::string()));
            return true;
          }
          if (r->cancelled) {
            Deliver(s, "the run of study " + std::to_string(sid) +
                           " was cancelled");
            return true;
          }
          next++;
          continue;
        }
        if (MotionResultFor(s, sid) && !MotionResultStale(s, sid)) {
          next++;
          continue;
        }
        if (BackgroundJobRunning(s, "motion")) {
          job.label = "Nearest approach: waiting for the motion run under way";
          job.fraction.store(-1.0);
          return false;
        }
        JobStart js;
        js.owner = owner;
        std::string why;
        if (!StartMotionRun(s, sid, &why, nullptr, &js)) {
          Deliver(s, "study " + std::to_string(sid) + " cannot run: " + why);
          return true;
        }
        if (js.reused)
          continue; // a stored run answered: it is current now
        waitingJob = js.jobId;
        return false;
      }
      // Every run current: gather on the main thread, measure on a worker.
      std::vector<motion::StudyRun> runs;
      revisions.clear();
      for (const uint64_t sid : studies) {
        const motion::Result* r = MotionResultFor(s, sid);
        if (r == nullptr || !r->error.empty() || r->cancelled) {
          Deliver(s, "study " + std::to_string(sid) + " has no usable run" +
                         (r && !r->error.empty() ? ": " + r->error
                                                 : std::string()));
          return true;
        }
        runs.push_back({sid,
                        s.assembly->FindMotionStudyById(sid)->driverDof ==
                            MateDof::Rotation,
                        r});
        revisions.push_back(s.motionResultRevisions[sid]);
      }
      in = std::make_shared<motion::NearestIn>();
      if (const auto ok = motion::PrepareNearest(
              *s.assembly, PartResolverFor(s), AssemblyResolverFor(s), runs,
              ask, /*copies=*/true, *in);
          !ok) {
        in.reset();
        Deliver(s, ok.error());
        return true;
      }
      job.label = "Nearest approach: measuring " +
                  std::to_string(in->leaves.size()) + " parts over " +
                  std::to_string(in->samples.size()) + " samples";
      worker = std::thread([this] {
        ArmOccSignalHandlers();
        out = motion::Nearest(*in, cancel, fraction);
        finished.store(true); // last
      });
      return false;
    }
    if (job.cancel.load())
      cancel.store(true);
    job.fraction.store(0.5 + 0.5 * fraction.load());
    if (!finished.load())
      return false;
    worker.join();
    if (cancel.load()) {
      Deliver(s, "cancelled");
      return true;
    }
    if (out.pairsScreened == 0) {
      Deliver(s, "nothing it names moves relative to what it is measured "
                 "against over the studies (" +
                     std::to_string(out.pairsRigid) +
                     " pairs stay rigid to each other), so no motion brings "
                     "anything nearer; name the moving parts with `of`, or "
                     "another study");
      return true;
    }
    Deliver(s, {});
    return true;
  }
};

} // namespace

bool StartMotionClearance(AppState& state, std::vector<uint64_t> studies,
                          motion::NearestAsk ask, MotionClearanceDone done,
                          std::string* error, uint64_t owner, uint64_t* jobId) {
  const auto fail = [&](std::string why) {
    if (error)
      *error = std::move(why);
    return false;
  };
  if (!state.assembly)
    return fail("no assembly tab is active");
  if (studies.empty())
    return fail("no motion study named");
  for (const uint64_t sid : studies) {
    const MotionStudy* s = state.assembly->FindMotionStudyById(sid);
    if (s == nullptr)
      return fail("no motion study " + std::to_string(sid));
    if (std::string why =
            motion::WhyNot(*state.assembly, *s, AssemblyResolverFor(state));
        !why.empty())
      return fail("study " + std::to_string(sid) + " cannot run: " + why);
  }
  auto cj = std::make_shared<ClearanceJob>();
  cj->studies = std::move(studies);
  cj->ask = std::move(ask);
  cj->done = std::move(done);
  cj->against = state.assembly->InstanceId();
  cj->owner = owner;
  auto bg = std::make_unique<BackgroundJob>();
  bg->kind = "motion_clearance";
  bg->label = "Nearest approach";
  bg->cancellable = true;
  bg->owner = owner;
  bg->done.store(true); // sliced: `finish` is called every tick
  BackgroundJob* raw = bg.get();
  bg->finish = [cj, raw](AppState& s) { return cj->Tick(s, *raw); };
  BackgroundJob& started = StartBackgroundJob(state, std::move(bg));
  if (jobId)
    *jobId = started.id;
  return true;
}

bool StartMotionClearanceFromPanel(AppState& state, uint64_t studyId,
                                   std::string* error) {
  if (BackgroundJobRunning(state, "motion_clearance")) {
    if (error)
      *error = "a nearest approach is already being measured";
    return false;
  }
  motion::NearestAsk ask;
  ask.withinMm = MotionNearestWithinMm(state);
  if (ask.withinMm <= 0.0) {
    if (error)
      *error = "nothing visible to measure";
    return false;
  }
  const AppState::MotionNearestAsk& want = state.motionNearest;
  ask.limit = static_cast<size_t>(std::max(1, want.limit));
  ask.exact = want.exact;
  // A part the window names that is gone is the default again, as the
  // combo shows it.
  if (want.of != 0 && state.assembly->FindById(want.of) != nullptr)
    ask.of = {{want.of}};
  if (want.against != 0 && state.assembly->FindById(want.against) != nullptr)
    ask.against = {{want.against}};
  state.motionClearanceStudy = studyId;
  return StartMotionClearance(
      state, {studyId}, std::move(ask),
      [](AppState& s, const MotionClearanceOutcome& o) {
        s.motionClearanceLast = std::make_shared<MotionClearanceOutcome>(o);
      },
      error);
}

const MotionClearanceOutcome* ShownMotionClearance(AppState& state,
                                                   uint64_t studyId) {
  const std::shared_ptr<const MotionClearanceOutcome> last =
      state.motionClearanceLast;
  if (!last || state.motionClearanceStudy != studyId || !state.assembly ||
      state.assembly->InstanceId() != last->asmInstance)
    return nullptr;
  if (!last->error.empty())
    return last.get();
  for (size_t k = 0; k < last->studies.size(); k++) {
    const uint64_t sid = last->studies[k];
    const auto it = state.motionResultRevisions.find(sid);
    if (k >= last->revisions.size() ||
        it == state.motionResultRevisions.end() ||
        it->second != last->revisions[k] || MotionResultStale(state, sid)) {
      state.motionClearanceLast.reset(); // measured over a run that is gone
      return nullptr;
    }
  }
  return last.get();
}

double MotionNearestWithinMm(AppState& state) {
  if (state.motionNearest.withinMm > 0.0)
    return state.motionNearest.withinMm;
  glm::vec3 lo, hi;
  if (!VisibleSceneBounds(state, lo, hi))
    return 0.0;
  // Near enough to matter: a tenth of the assembly's size.
  return std::max(1e-3, 0.1 * glm::length(glm::dvec3(hi - lo)));
}

// --- A mate's range (docs/assemblies/README.md#finding-a-mates-range) -------

namespace {
constexpr const char* kRangeRunning =
    "a range search is already running (background_jobs lists it; "
    "cancel_background_job stops it)";
} // namespace

bool StartMateRange(AppState& state, const motion::RangeAsk& ask,
                    MateRangeDone done, std::string* error, uint64_t owner,
                    uint64_t* jobId) {
  const auto fail = [&](std::string why) {
    if (error)
      *error = std::move(why);
    return false;
  };
  if (!state.assembly)
    return fail("no assembly tab is active");
  if (std::string why = motion::WhyNotRange(*state.assembly, ask.mate, ask.dof,
                                            AssemblyResolverFor(state));
      !why.empty())
    return fail(why);
  if (BackgroundJobRunning(state, "mate_range"))
    return fail(kRangeRunning);
  // The worker's own copies, and every collision mesh it may ask for built
  // here: tessellating is the one step that writes to a shape.
  auto run = std::make_shared<MotionRun>();
  run->asmCopy = *state.assembly;
  run->study.checkClash = true;
  run->study.clashMode = "mesh";
  {
    std::string why;
    if (!CopyForWorker(state, *run, &why))
      return fail(why);
  }
  auto out = std::make_shared<MateRangeOutcome>();
  out->ask = ask;
  out->asmInstance = state.assembly->InstanceId();
  out->stamp = ProjectStamp(state);
  if (const Mate* m = state.assembly->FindMateById(ask.mate))
    out->name = m->name;

  auto bg = std::make_unique<BackgroundJob>();
  bg->kind = "mate_range";
  bg->label = "Finding the range of " +
              (out->name.empty() ? "mate " + std::to_string(ask.mate)
                                 : "'" + out->name + "'");
  bg->cancellable = true;
  bg->owner = owner;
  BackgroundJob* raw = bg.get();
  bg->thread = std::thread([run, out, raw]() {
    ArmOccSignalHandlers();
    out->result = motion::FindRange(
        run->asmCopy, PartsOf(*run), AssembliesOf(*run), out->ask,
        [raw] { return raw->cancel.load(); },
        [raw](double f) { raw->fraction.store(f); }, &run->meshes);
    raw->error = out->result.error;
    raw->done.store(true); // last
  });
  bg->finish = [run, out, done](AppState& s) {
    if (!s.assembly || s.assembly->InstanceId() != out->asmInstance)
      out->error = "the assembly it searched is no longer the active tab";
    else if (out->result.cancelled)
      out->error = "cancelled";
    else
      out->error = out->result.error;
    out->overtaken = out->error.empty() && ProjectStamp(s) != out->stamp;
    if (done)
      done(s, *out);
    return true;
  };
  BackgroundJob& started = StartBackgroundJob(state, std::move(bg));
  if (jobId)
    *jobId = started.id;
  return true;
}

motion::RangeResult MateRangeNow(AppState& state, const motion::RangeAsk& ask) {
  motion::RangeResult r;
  if (!state.assembly) {
    r.error = "no assembly tab is active";
    return r;
  }
  // Not beside a running search: one at a time (the job's worker reads
  // copies of its own, so it is not for the shapes' sake).
  if (BackgroundJobRunning(state, "mate_range")) {
    r.error = kRangeRunning;
    return r;
  }
  return motion::FindRange(*state.assembly, PartResolverFor(state),
                           AssemblyResolverFor(state), ask,
                           state.rpcCallerGone);
}

const MateRangeOutcome* ShownMateRange(AppState& state, uint64_t mate) {
  const std::shared_ptr<const MateRangeOutcome> last = state.mateRangeLast;
  if (!last || last->ask.mate != mate || !state.assembly ||
      state.assembly->InstanceId() != last->asmInstance)
    return nullptr; // another assembly's: kept for when it is back in front
  if (ProjectStamp(state) != last->stamp) {
    state.mateRangeLast.reset(); // found on documents that have moved on
    return nullptr;
  }
  return last.get();
}

std::optional<std::pair<double, double>>
FoundLimits(const motion::RangeResult& r, double margin, std::string* why) {
  const auto fail = [&](std::string w) {
    if (why)
      *why = std::move(w);
    return std::nullopt;
  };
  if (!r.error.empty())
    return fail(r.error);
  for (const auto& [end, word] :
       {std::pair{&r.down, "min"}, std::pair{&r.up, "max"}})
    if (end->state == motion::RangeEnd::State::Free)
      return fail(std::string("the ") + word + " end is free (" +
                  motion::RangeEndText(r, *end) +
                  "): there is no limit to write there");
  const double lo = r.down.value + margin, hi = r.up.value - margin;
  if (lo > hi)
    return fail(
        "a margin of " +
        assembly::FormatRangedValue(
            r.turns ? RangedValue::Rotation : RangedValue::Offset, margin) +
        " each end leaves no range between " +
        assembly::FormatRangedValue(r.turns ? RangedValue::Rotation
                                            : RangedValue::Offset,
                                    r.down.value) +
        " and " +
        assembly::FormatRangedValue(
            r.turns ? RangedValue::Rotation : RangedValue::Offset, r.up.value));
  return std::pair{lo, hi};
}

bool ApplyMateRange(AppState& state, uint64_t mateId, MateDof dof, double lo,
                    double hi, std::string* why) {
  const auto fail = [&](std::string w) {
    if (why)
      *why = std::move(w);
    return false;
  };
  if (!state.assembly)
    return fail("no assembly tab is active");
  Mate* m = state.assembly->FindMateById(mateId);
  if (m == nullptr)
    return fail("mate " + std::to_string(mateId) + " is gone");
  Mate trial = *m;
  (dof == MateDof::Rotation ? trial.rotationRange : trial.offsetRange) =
      MateRange{lo, hi};
  std::string w = assembly::MateRangeProblem(trial);
  if (w.empty())
    w = assembly::RangeRefusal(trial, dof, assembly::MateDofValue(trial, dof));
  if (!w.empty())
    return fail(w);
  SnapshotAssembly(state);
  (dof == MateDof::Rotation ? m->rotationRange : m->offsetRange) =
      MateRange{lo, hi};
  m->exprError.clear();
  SolveActiveAssembly(state);
  return true;
}

} // namespace ui
