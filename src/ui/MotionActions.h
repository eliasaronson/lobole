// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/MateRange.h"
#include "core/MotionClearance.h"
#include "core/MotionStudy.h"
#include "ui/BackgroundJobs.h"

#include <glm/glm.hpp>

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

class AssemblyDocument;
class Document;

namespace ui {

// Every unique (partId, configurationId) and assembly slot id reachable
// beneath `root` (matching MotionRun's CopySubtree walk).
struct SubtreeRefs {
  std::vector<std::pair<uint64_t, uint64_t>> partConfigs;
  std::vector<uint64_t> assemblies;
};
SubtreeRefs WalkSubtree(AppState& state, const AssemblyDocument& root);

struct AppState;

// The copy of `part` a motion job's worker reads: Document::CopyWithGeometry,
// every body's B-rep a deep copy (CADShape::DetachedUnlocated, its
// triangulation carried) that shares no TShape with `part`'s -- the frame
// goes on meshing, cutting and bounding the live shapes while the worker
// runs, and OpenCASCADE writes onto a shape for all three
// (docs/assemblies/README.md#background-motion-copies-share-no-shape).
// The deep copies are kept in `state.motionShapeCopies` by live shape, so
// the next job reads the same ones and what is remembered by shape
// identity (exact contacts, face frames, meshes) still answers it. A run
// reading them holds them (`holds`, set when the copy is from them); while
// one does, its worker may be reading them, and preparing a run meshes its
// copies on the frame, so this call's are its own. Null with `error` when a
// shape will not copy.
std::unique_ptr<Document>
MotionWorkerCopy(AppState& state, const Document& part, std::string* error,
                 std::shared_ptr<const void>* holds = nullptr);

// Motion studies on the active assembly tab
// (docs/assemblies/README.md#motion-studies).
//
// A run is a job (kind "motion") on the A3 registry: the worker solves a COPY
// of the assembly against COPIES of its parts (MotionWorkerCopy: their
// bodies are deep copies, sharing no TShape with the tab's), with every
// collision mesh built on the main thread before the worker starts, so
// nothing it touches is shared with the tab. Its result lands in
// `state.motionResults` on finish and is keyed by the study AND the document it
// was run against — a result never outlives a tab switch to a different
// assembly.

// What ONE run checks, instead of what the study says: the panel's Preview
// (no collisions) and Validate (exact) are runs, not edits. The stored study
// is never touched, and the result's staleness is still judged against it —
// so a preview of an unchanged study is fresh.
struct RunOverride {
  bool checkClash = true;
  std::string clashMode = "exact"; // "mesh" | "exact"
};

// Start an async run. False (with `error`) if one is already running or
// the study cannot run (WhyNot). `override` (may be null) changes what this
// run checks without editing the study.
//
// A run whose input hash (motion::InputKey) matches a result the session
// holds is answered from it and starts nothing: `job->reused` says so,
// unless `job->recompute` asked for a run anyway
// (docs/simulation/README.md#studies-as-jobs). Otherwise `job->jobId` is
// the started job's id, and `job->owner` the connection it dies with.
bool StartMotionRun(AppState& state, uint64_t studyId, std::string* error,
                    const RunOverride* override = nullptr,
                    JobStart* job = nullptr);

// Run on the main thread, now. The same result as the job, for a caller
// that would rather wait than poll; reused as StartMotionRun says. It stops
// (cancelled) when `state.rpcCallerGone` says its caller has gone.
motion::Result RunMotionNow(AppState& state, uint64_t studyId,
                            JobStart* job = nullptr);

// --- Holds (docs/assemblies/README.md#holding-a-second-mate) ---------------
//
// Why `holds` cannot stand on `study` (motion::WhyNotHold for each, as the
// run checks them), or empty. The Motion window and set_motion_study refuse
// with the same words.
std::string WhyNotMotionHolds(AppState& state, const MotionStudy& study,
                              const std::vector<MotionHold>& holds);
// Replace the study's holds: checked first (nothing changes on a refusal,
// `error` says why), then one undo step, the stored result dropped.
bool SetMotionHolds(AppState& state, uint64_t studyId,
                    std::vector<MotionHold> holds, std::string* error);

// --- Nearest approach as a job
// (docs/assemblies/README.md#nearest-approach-over-a-motion) ----------------
//
// A job of kind "motion_clearance", sliced on the main thread until its
// measure starts: each study whose stored run is missing or stale is run
// first, as a "motion" job of its own (one at a time, waiting for one
// already running), then the leaves are gathered (motion::PrepareNearest,
// the bodies copied) and motion::Nearest measures them on a worker.
// Cancellable: nothing is answered, the study runs it started are cancelled
// too. `done` runs on the main thread once, with the outcome.
struct MotionClearanceOutcome {
  std::vector<uint64_t> studies;
  std::shared_ptr<const motion::NearestIn> in; // set when measured
  motion::NearestOut out;
  std::string error; // a refusal; "cancelled" when cancelled
  // What it measured over: the assembly (its identity) and each study's
  // run, by the revision it was run at, in `studies` order.
  uint64_t asmInstance = 0;
  std::vector<std::string> revisions;
};
using MotionClearanceDone =
    std::function<void(AppState&, const MotionClearanceOutcome&)>;
// False with `error` when a study is not there or cannot run (motion::WhyNot);
// `owner` is the connection the job dies with (0: none). `jobId` gets the
// started job's id.
bool StartMotionClearance(AppState& state, std::vector<uint64_t> studies,
                          motion::NearestAsk ask, MotionClearanceDone done,
                          std::string* error, uint64_t owner = 0,
                          uint64_t* jobId = nullptr);
// The Motion window's Nearest approach for one study, asking what
// `state.motionNearest` says: by default every moving part against every
// visible one, within a tenth of the assembly's size. Its outcome lands in
// `state.motionClearanceLast`.
bool StartMotionClearanceFromPanel(AppState& state, uint64_t studyId,
                                   std::string* error);
// The Motion window's last Nearest approach for `studyId`, or null: none,
// another study's, another assembly's (by identity, a study id is the
// assembly's own), or measured over a run that is no longer the study's
// current one -- dropped then.
const MotionClearanceOutcome* ShownMotionClearance(AppState& state,
                                                   uint64_t studyId);
// The Within the window asks: the one typed, else a tenth of the visible
// assembly's size; 0 when nothing is visible.
double MotionNearestWithinMm(AppState& state);

// --- A mate's range as a job (docs/assemblies/README.md#finding-a-mates-range)
//
// A job of kind "mate_range": the documents under the assembly copied and
// their collision meshes built on the main thread, then motion::FindRange on
// a worker. Cancellable; `done` runs on the main thread once, with the
// outcome. Refused (false, `error`) when the mate's range cannot be searched
// (motion::WhyNotRange) or a search is already running.
struct MateRangeOutcome {
  motion::RangeAsk ask;
  std::string name; // the mate's, when asked
  motion::RangeResult result;
  std::string error; // a refusal; "cancelled" when cancelled
  // What was searched: the assembly (its identity, not its address) and
  // the documents as they stood (ProjectStamp). `overtaken`: they had moved
  // on when it landed, so the range is for the assembly as it was asked --
  // nothing may be written from it (kMateRangeOvertaken).
  uint64_t asmInstance = 0, stamp = 0;
  bool overtaken = false;
};
inline constexpr const char* kMateRangeOvertaken =
    "the assembly or a part it reads changed while the range was searched "
    "off the frame";
using MateRangeDone = std::function<void(AppState&, const MateRangeOutcome&)>;
bool StartMateRange(AppState& state, const motion::RangeAsk& ask,
                    MateRangeDone done, std::string* error, uint64_t owner = 0,
                    uint64_t* jobId = nullptr);
// The same search on the frame, on the live documents: what a `batch` runs.
// Refused (`error`) while a `mate_range` job runs: one search at a time.
motion::RangeResult MateRangeNow(AppState& state, const motion::RangeAsk& ask);
// The Edit Mate window's last Find range for `mate`, or null: none, another
// mate's, another assembly's (by identity: a mate id is the assembly's
// own), or searched on documents that have moved on since (ProjectStamp:
// an edit, an undo) -- dropped then, so neither it nor its Set as limits
// outlives what it was found on.
const MateRangeOutcome* ShownMateRange(AppState& state, uint64_t mate);
// The range a search found, each end pulled in by `margin` (rad or mm): the
// limits "Set as limits" and `mate_range {apply}` write. nullopt with `why`
// when an end is free (there is no value to write) or the margin closes it.
std::optional<std::pair<double, double>>
FoundLimits(const motion::RangeResult& r, double margin, std::string* why);
// Writes [lo, hi] as the mate's range on `dof`: checked on a copy first
// (MateRangeProblem, RangeRefusal: nothing changes on a refusal, `why`
// says why), then one undo step and a solve.
bool ApplyMateRange(AppState& state, uint64_t mate, MateDof dof, double lo,
                    double hi, std::string* why);

// Leave the live assembly where sample `sample` of `result` has it: every
// placement and moving mate value the run recorded there, written in, and
// ONE solve to settle it -- not a walk from wherever the assembly is. With
// `value` (the driver, radians or mm), the driver is set to it after the
// sample's pose and the one solve steps there: the nearest sample is less
// than a spacing away, so a slider-crank stays on the run's branch. Refuses
// a sample that did not solve: there is no pose to leave it in.
bool ApplyMotionSample(AppState& state, uint64_t studyId,
                       const motion::Result& result, size_t sample,
                       const double* value, std::string* error);

// The stored result for a study of the ACTIVE assembly, or null.
const motion::Result* MotionResultFor(const AppState& state, uint64_t studyId);
// Forget a study's result: its definition changed, or it is gone. The
// assembly's saved copy goes with it.
void DropMotionResult(AppState& state, uint64_t studyId);
// The active assembly's saved motion results, installed as the ones
// MotionResultFor answers: current when their inputs hash as they did when
// they ran, stale otherwise, and kept by their hash for a later run.
void AdoptSavedMotionResults(AppState& state);
// Install an adopted motion result into assembly slot `slotIndex` (active or
// inactive), keeping the assembly's saved copy, tab state, revision and the
// session input-hash store in sync.
void InstallMotionResult(AppState& state, size_t slotIndex, uint64_t studyId,
                         const motion::Result& result);
// Conservative revision check; retained results remain available as evidence.
bool MotionResultStale(AppState& state, uint64_t studyId);
// Which input moved since the study ran, in words (empty when it is
// current): the study's own fields by name, the assembly (an occurrence, a
// mate, a flexible placement's configuration), or a part by name -- what a
// "stale (its inputs changed)" refusal says, so a caller knows what to put
// back or that it must run the study again.
std::string MotionStaleWhy(AppState& state, uint64_t studyId);

// Drive the study's mate to parameter t (0..1) and re-solve: the scrub.
// Deliberately NO undo snapshot, like the explode slider — a scrub is a look,
// not an edit, and 48 snapshots per drag would bury the real history.
bool ApplyMotionPose(AppState& state, uint64_t studyId, double t,
                     std::string* error);

// Leave the live assembly at a driver VALUE (radians or mm) between the
// samples: walk to sample `sample` exactly as the scrub does, then step from
// it to `value` — less than one sample spacing away, so the last solve
// starts where the run's own did and a slider-crank stays on its branch.
bool ApplyMotionValue(AppState& state, uint64_t studyId, int sample,
                      double value, std::string* error);

// Write the run's animation as a GLB. Refuses without a result, and refuses
// when any sample is unsolved: an animation that quietly holds a frame is
// the substitution this project does not make.
bool ExportMotionGlb(AppState& state, uint64_t studyId, const std::string& path,
                     std::string* error, size_t* nodesOut = nullptr,
                     size_t* framesOut = nullptr);

// --- Video (docs/assemblies/README.md#motion-video) -------------------------
//
// The study as a MOVIE, played the way the Motion window's Play plays it:
// the run's poses at the playback's rate, interpolated between samples with
// the playback's own interpolation, and each frame the viewport's own render
// (FrameCapture: the model's renderers at the viewport's settings, no
// overlays, at the requested size, in the windowed and offscreen app alike).
// It needs no stored run: without a fresh one it makes its own, collision-
// free like Preview, and keeps it to itself. mp4 (H.264), webm (VP9) and gif
// (a palette pass over the whole animation) are encoded by ffmpeg as an
// external program, fed raw RGB on its stdin; png writes numbered frames
// into a folder and needs nothing. A job of kind "motion-video", sliced on
// the main thread (posing and capturing need the documents and the
// renderers); the encoding is on a worker. The document is never posed, so
// the assembly is where it was.

// The formats, as a refusal names them.
inline constexpr const char* kMotionVideoFormats = "mp4, webm, gif, png";
inline constexpr const char* kMotionVideoQualities = "low, medium, high";

// Frames per second a video has unless asked: a display's.
inline constexpr double kMotionVideoFps = 60.0;
// Samples per second the Motion window plays a study at — and so the video:
// its length is what Play takes, (samples - 1) / this.
inline constexpr double kPlaybackSamplesPerSecond = 24.0;

struct MotionVideoRequest {
  uint64_t studyId = 0;
  std::string path;               // a file, or for png a FOLDER
  std::string format;             // empty = read from the path's extension
  uint32_t width = 0, height = 0; // pixels; 0 = the viewport's
  double fps = 0.0;               // frames per second; 0 = derived
  int frames = 0;                 // 0 = derived
  std::string quality;            // empty = medium; not for png
  // An assembly sequence's film only: its pace (a ratio of the timeline's
  // own), and whether the step's moving parts are highlighted.
  double speed = 1.0;
  bool highlight = true;
};

// What an export will do, every default resolved.
struct MotionVideoPlan {
  std::string format, path, quality;
  std::string ffmpeg; // its full path; empty for png
  uint32_t width = 0, height = 0;
  double fps = 0.0;
  int frames = 0;
  std::string studyName;
};

struct MotionVideoResult {
  bool ok = false;
  bool cancelled = false;
  std::string error;
  MotionVideoPlan plan;
  int framesWritten = 0;
  uint64_t bytes = 0; // the file, or the frames in the folder
  double seconds = 0.0;
  std::vector<std::string> warnings;
};

// Every refusal, and every default, without starting anything.
bool PlanMotionVideo(AppState& state, const MotionVideoRequest& req,
                     MotionVideoPlan* plan, std::string* error);

// What a video films: a study's run, or an assembly sequence's timeline
// (docs/assemblies/README.md#playing-and-filming-a-sequence). The poses may
// still be being made (on a worker) when the job starts; each frame is one
// shown in the viewport, display-only, and captured.
class VideoPoses {
public:
  virtual ~VideoPoses() = default;
  // Made, or refused (Refusal says why).
  virtual bool Ready() const = 0;
  virtual std::string Refusal() const = 0;
  // How long Play takes them, seconds: the video's length at its fps
  // unless `frames` was asked for. Read once Ready.
  virtual double Seconds() const = 0;
  // Show the pose at `fraction` of the way through (0 the first frame, 1
  // the last) in the viewport. The document is not touched.
  virtual void Show(AppState& state, double fraction) = 0;
  // The viewport back to the document's placements, and a worker still
  // making the poses told to stop. True once nothing of it is running.
  virtual bool Release(AppState& state) = 0;
};

// The file side of a video -- path, format, quality, fps, size, ffmpeg, a
// renderer -- as export_motion_video plans it; `rpc` names the method in a
// refusal. `seconds` is how long Play takes the poses; < 0 when that is
// known only once they are made, and `frames` is then left 0 unless asked.
bool PlanVideoFile(AppState& state, const MotionVideoRequest& req,
                   const std::string& rpc, double seconds,
                   MotionVideoPlan* plan, std::string* error);
// Start the job (kind "motion-video") that films `poses` to `plan`: the
// capture, the encoder thread and the outcome in state.motionVideoLast are
// one for every pose source. `framesAsked` 0: as many as Play takes at the
// plan's fps, decided once the poses are made. `label` names the job.
bool StartVideoJob(AppState& state, const MotionVideoPlan& plan,
                   int framesAsked, std::shared_ptr<VideoPoses> poses,
                   const std::string& label, std::string* error);
// A video already being exported: why another is refused, or empty.
std::string VideoJobRunningRefusal(AppState& state);
// Start the job (kind "motion-video"). False, with `error`, for any refusal
// PlanMotionVideo makes, a video already being exported, or an encoder that
// cannot be started.
bool StartMotionVideo(AppState& state, const MotionVideoRequest& req,
                      std::string* error, MotionVideoPlan* planOut = nullptr);
// ffmpeg's full path on PATH, or empty: what `ping` reports as a feature.
std::string FfmpegPath();

// The poses to play a study with when there may be no stored run to play:
// the stored result when playback could show it, else a collision-free run
// of the study (what Preview runs) on a worker, kept here and NOT stored as
// the study's result. `result` is set before `done`; a refusal is `error`.
struct MotionPoses {
  std::atomic<bool> done{false};
  std::atomic<bool> cancel{false};
  std::shared_ptr<const motion::Result> result;
  std::string error;
  std::thread worker;
  ~MotionPoses() {
    cancel.store(true);
    if (worker.joinable())
      worker.join();
  }
};
std::shared_ptr<MotionPoses> PosesToPlay(AppState& state, uint64_t studyId,
                                         std::string* error);
// Why these poses cannot be played (a sample did not solve, the run was
// cancelled or refused), or empty.
std::string MotionPosesRefusal(const motion::Result& r);
// Show `poses` at playback position `pos` (samples, 0 .. n-1) in the
// viewport: the playback's pose, its interpolation included, pushed to the
// renderers. The document is not touched. StopMotionPlayback ends it.
void ShowMotionPoses(AppState& state, uint64_t studyId,
                     const std::shared_ptr<const motion::Result>& poses,
                     double pos);

// PLAYBACK: the poses a run made, shown in the viewport without solving and
// without editing the document — display-only, like an exploded view. Refused
// (false, with why) with no result, a stale one, or an unsolved sample: the
// rule the GLB export has, for the same reason.
bool StartMotionPlayback(AppState& state, uint64_t studyId, std::string* why);
void StopMotionPlayback(AppState& state);
// Why playback (and the export) cannot use this study's result, or empty.
std::string MotionPlaybackRefusal(AppState& state, uint64_t studyId);
// Advance by wall clock (seconds); called once per frame from the main loop.
void TickMotionPlayback(AppState& state, double now);
// The playback pose of a TOP-LEVEL occurrence, if playback is showing one.
bool MotionPlaybackWorld(const AppState& state, uint64_t occurrenceId,
                         glm::dmat4& world);
// v129: a mesh INSIDE a flexible placement moves on its own. Given where the
// mesh sits in `root`'s frame now (`docLocal`, DocumentRenderMesh::localXf)
// and its path below root, the played place in root's PLAYED frame; false
// when playback has no pose of its own for it (it folds into the root).
bool MotionPlaybackLocal(AppState& state, const Occurrence& root,
                         const std::vector<uint64_t>& innerPath,
                         const glm::dmat4& docLocal, glm::dmat4& local);

} // namespace ui
