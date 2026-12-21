// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "cad/MeshExport.h" // MeshExport::Item
#include "core/AssemblySolve.h"
#include "core/ElementMap.h"               // ElementRef
#include "core/drawing/DrawingDimension.h" // drawing::ResolvedDim
#include "core/io/Autosaver.h"
#include "core/io/ReadContext.h"
#include "render/SketchRenderer.h" // Vertex3D, PrimVertex
#include "ui/AppState.h"

#include <nlohmann/json.hpp>

#include <atomic>
#include <cstdint>
#include <expected>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

class SketchPlane;
class SketchFeature;
class SplitFeature;
class FilletFeature; // defined in core/features/FilletFeature.h
struct RTStillDesc;  // defined in RayTracingRenderer.h
struct Ray;          // defined in FaceSelector.h

// Opening, saving, autosaving and recovering a project.
//
// Split out of ui/AppActions.h, which declared 170 functions across every
// domain in the app and was included by 64 files -- so a change to any one
// of them rebuilt 73 targets (146 s) instead of the handful that care.
// docs/architecture.md#the-ui-actions-layer.

namespace ui {

// Save/open a project directory. A multi-part project writes a project.json
// index + one `parts/<name>/` directory each; a single-part project stays
// the flat `.lob` (index.json + features/) form.
// Open detects project.json to load all parts, else loads one part.
// Save the project. Refuses when the project on disk changed since we last
// read or wrote it (F8) — the write would replace someone else's work with
// no way back — unless `overwriteExternalChanges` says to do it anyway.
//
// A `.dsgn` (the extension before the rename) is never written: saving the
// project opened from one writes ProjectWriteTarget(path), the `.lob` beside
// it, starting from a copy of the `.dsgn` so its git history comes along.
// Any other `.dsgn` target, or a `.lob` that already exists there, is
// refused (docs/versioning/README.md#the-dsgn-extension).
// Every save funnels through here: Ctrl+S, Save As, naming a version, and
// the save_project RPC, so this is the one guard that covers them all.
//
// Refuses, too, a save back over a project whose open kept going past
// something it could not keep (AppState::openDrops): the save would lose
// that for good. `overwriteLossy` saves anyway, and the drops are logged
// once more as it does. A save to any other path is never refused for it.
bool SaveProject(AppState& state, const std::string& path, std::string* error,
                 bool overwriteExternalChanges = false,
                 bool overwriteLossy = false);

// Whether a save to `path` would be the one SaveProject refuses for a lossy
// open, and the drops it would lose, one per line.
bool SaveWouldLoseDrops(const AppState& state, const std::string& path);

// Open `path` and lay every autosaved document over it (F10). The project
// itself comes from disk; each document with a sidecar newer than its saved
// form is replaced by the sidecar. All-or-nothing on purpose: a project half
// from one session and half from another is a state nobody can reason about.
//
// Leaves the project DIRTY — the recovered work has not been saved, and
// pretending otherwise would invite closing without a prompt.
bool RecoverProject(AppState& state, const std::string& path,
                    std::string* error = nullptr);

// A part file read in over the part in front outside an open -- a
// checkpoint, a recovery sidecar: ReplaceDocument, and then an older file's
// studies move into simulations as an open's do (MoveStudiesIntoSimulations,
// which skips a study a simulation of that part already holds). Without the
// move they would sit in the part's holder and be gone on the next save.
void AdoptPartFile(AppState& state, std::unique_ptr<Document> doc);

// A recovery sidecar (always one flat part file) opened as the document.
// False, with the loader's own reason in `error`, when it does not load: the
// caller then recovers nothing rather than marking the untouched project
// recovered.
bool OpenProjectFile(AppState& state, const std::string& path,
                     std::string* error);

// What the GEOMETRY did between a version and now, for one part document
// (F11 layer 3). The recipe as it was is extracted from the revision,
// regenerated, and boolean-diffed against the part in front of you.
//
// This is where compare_geometry's machinery belongs and a merge's does not:
// a diff has two operands by construction. `Measure::CompareBodySets` does
// the booleans; this only finds the other operand.
//
// Also MATERIALIZES the result (SetGeometryDelta): the honest answer to
// "what changed?" is a shape, not a number, so the diff solids go straight
// on the model — red where material went away, green where it arrived.
GeometryChange CompareVersionGeometry(AppState& state,
                                      const std::string& revision,
                                      const std::string& documentDir);

// Show the user a changed item: switch to the document that holds it and
// select it, so the feature tree highlights the row (F11 G2 follow-on).
// `frame` also fits the camera to it, which is the double-click gesture —
// a single click should not move the view under someone reading a list.
//
// Returns false when there is nothing to show: the item was REMOVED by the
// change, or its document is gone. Saying so beats a click that silently
// does nothing.
bool RevealItem(AppState& state, const std::string& document,
                const std::string& documentKind, uint64_t itemId, bool frame);

// Autosave every DIRTY document of the project, one atomic file each (F10).
//
// Lives here rather than in Autosaver because only this layer knows what
// documents a project has. That is the bug it fixes: autosave was handed
// `state.document` — the ACTIVE TAB — so a multi-document project autosaved
// one part, and an assembly or drawing tab (where that pointer is null)
// autosaved nothing at all, silently.
//
// A project that IS one document keeps the single-file sidecar unchanged.
// Returns the number of documents written.
int AutosaveProject(AppState& state, Autosaver& autosaver, double now);

// Give the project a remote (F9 C2), and stop it committing built geometry
// (F9 C4) — for one person the baked bodies make opening a load instead of a
// rebuild, but on a shared project they are megabytes of binary pushed on
// every save, conflicting on every concurrent edit, and discarded either way
// because the chain hash decides at load. Saves and commits that change, so
// the remote's first push does not carry them.
bool AddProjectRemote(AppState& state, const std::string& name,
                      const std::string& url, std::string* error = nullptr);

// Record what the project directory at `path` looks like NOW, as the thing
// later saves compare against. Called wherever the app and the disk are known
// to agree: after LOADING one (we just read it), and after saving one
// (including the commit that save makes).
void StampDiskState(AppState& state, const std::string& path);

// Has someone else written to the project since StampDiskState? Walks the
// directory, so it is a save-time / poll-time question, not a per-frame one.
// False when there is no stamp to compare (a project never saved, or a Save
// As to a path we have not seen).
bool ProjectChangedOnDisk(AppState& state);

// Opening a project is a READ and an ADOPT
// (docs/ui/long-operations.md#opening-a-project).
//
// The read loads every document in the project and touches nothing in
// AppState, so it can run on a worker while the app keeps drawing, and a
// cancel leaves the project that was open exactly as it was. It is where the
// time goes: a part whose baked geometry cannot be used is rebuilt from its
// recipe, and the bike (21 parts) spent 20 s doing that on the UI thread.
// The adopt swaps the result in on the main thread, and is milliseconds.
struct LoadedProject {
  std::string path;
  bool container = false;           // a project.json with several documents
  std::unique_ptr<Document> single; // !container: the one document
  std::vector<PartSlot> parts;      // container: every document, in order
  nlohmann::json index;             // container: project.json, for the adopt
  // Parts whose baked geometry could not be used, so they were rebuilt, and
  // why, in words, when every one of them shares a reason ("from an older
  // build", "none saved", "the recipe changed since").
  int rebuiltParts = 0;
  std::string rebuildReason;
  // What the load kept going past (docs/versioning/README.md#a-lossy-load):
  // a file the index does not list, a saved result that does not read.
  readctx::LoadReport drops;
  // Taken by the read, off the frame, so the adopt need not
  // (docs/ui/long-operations.md#opening-a-project):
  // the project variables the parts were regenerated against (container),
  SymbolTable scopeSymbols;
  // the folder's stamp and git head as read (F8; StampDiskState),
  DocumentIO::ProjectStamp diskStamp;
  std::string diskStampHead;
  // and each part's content hash, by parts[i]: {its SaveStamp then, the
  // hash}, {0, 0} where it was not taken (StampAllSaved).
  std::vector<std::pair<uint64_t, uint64_t>> readContent;
};

// What the read publishes while it runs, for the progress bar. Written by
// the worker(s), read by the main thread.
struct OpenProgress {
  std::atomic<int> done{0};
  std::atomic<int> total{0};
  // Checked before each document starts; points at the job's own flag, so
  // the modal's Cancel and the cancel_background_job RPC are one switch.
  const std::atomic<bool>* cancel = nullptr;
  std::mutex mutex;                  // guards `building`
  std::vector<std::string> building; // the parts being loaded right now
  // A pause before each document, so a GUI test can see the progress modal
  // and press Cancel on any machine. Zero everywhere else.
  int delayEachMs = 0;
};

[[nodiscard]] std::expected<LoadedProject, std::string>
ReadProject(const std::string& path, OpenProgress* progress = nullptr);
bool AdoptProject(AppState& state, LoadedProject&& loaded, std::string* error);

// Moves every assembly's pre-v160 clearance assertions into the project's
// requirements (docs/requirements/README.md#clearance-assertions).
void AdoptAssertionsAsRequirements(AppState& state);

// ReadProject then AdoptProject, synchronously: what every caller that needs
// the answer before it returns uses (the RPC, restore, merge, sync, tests).
// The opens a person starts go through StartOpenProject (ui/OpenJob.h).
bool OpenProject(AppState& state, const std::string& path, std::string* error);

// The open project read again from disk -- a reload, a branch switched, a
// merge finished -- and marked opened, so it reads as saved: the stamps of
// the documents it replaced said nothing about the new ones, and a project
// just read was dirty.
bool ReopenProject(AppState& state, std::string* error);

// One study (FEM or motion) of the open project, and whether
// AdoptProjectResults matched and installed a saved result for it from `path`.
struct AdoptedStudyRow {
  uint64_t document = 0;
  std::optional<uint64_t> simulation;
  uint64_t study = 0;
  std::string name;
  uint64_t inputHash = 0;
  bool adopted = false;
  std::string from;
};

// Reads the FEM and motion results saved in the project at `path` and installs
// each one whose stored input hash equals the current input hash of a study
// in the open project (matched by hash, not by id or name). Nothing is solved;
// missing or invalid `path` is refused before anything is installed.
[[nodiscard]] std::expected<std::vector<AdoptedStudyRow>, std::string>
AdoptProjectResults(AppState& state, const std::string& path);

// One part ImportParts copied into the open project.
struct ImportedPart {
  std::string name;
  uint64_t id = 0;     // its document id in the open project
  uint64_t fromId = 0; // its document id in the project it came from
  size_t bodies = 0;
  // Its saved geometry could not be used (or a copied reference was
  // renumbered), so features were built again rather than read.
  bool rebuilt = false;
  std::string folder;
};

// Copies the part documents named `names` from the saved project at `path`
// into the open one (docs/modeling/README.md#importing-parts): features,
// baked bodies, materials, mass and source, under the same names. Every
// parameter, name and reference is checked before the open project changes,
// so a refusal leaves it as it was. The tab in front stays in front.
[[nodiscard]] std::expected<std::vector<ImportedPart>, std::string>
ImportParts(AppState& state, const std::string& path,
            const std::vector<std::string>& names);

// The project root the loaders expect for any pick: the project.json inside a
// container project, or any file or folder inside a .lob (or .dsgn),
// normalizes up to the owning project folder.
std::string NormalizeProjectPick(const std::string& path);

// Does `path` name a project (a .lob or .dsgn, a container folder or its
// project.json, a flat .json) rather than a file to import? What `--file`
// asks before it opens or imports.
[[nodiscard]] bool IsProjectPath(const std::string& path);

// Where a save to `path` is written: the `.lob` beside a `.dsgn`, any other
// path itself. SaveProject writes there and MarkProjectSaved tracks it.
std::string ProjectWriteTarget(const std::string& path);

// Track the on-disk identity for dirty-state + autosave: call after every
// clean save (also clears the autosave sidecar) / open / new. "" = unsaved.
// Given the path SaveProject was given: a `.dsgn` is tracked as the `.lob`
// it was written to, and the menu bar says so.
void MarkProjectSaved(AppState& state, const std::string& path,
                      const std::string& message = "save");

void MarkProjectOpened(AppState& state, const std::string& path);

// Hands the heap a closed project freed back to the system, once, on the
// frame after it closed (MarkProjectOpened asks): by then the jobs that held
// its pieces have been reaped. glibc keeps freed memory in its arenas, and a
// cgroup counts it as used (docs/architecture.md#a-closed-project-is-let-go).
// PollBackgroundJobs calls it.
void TrimHeapAfterClose();

// The shape memos (volumes, exact boxes, face frames, collision meshes,
// input digests) hold each shape they remember, so a regeneration's old
// shapes lived on in them -- with the triangulation a draw wrote into
// them -- until their rings, thousands deep, pushed them out: each new pose
// of the FS car's steering rack kept its ten route parts' old bodies, about
// 20 MB (docs/architecture.md#a-closed-project-is-let-go). The entries no
// one else holds go: nothing can ask about them again. Returns how many
// shapes went. A closed project's memos go the same way.
size_t ForgetUnheldShapeMemos();
// ForgetUnheldShapeMemos while a project is open, once the project's stamp
// moved (an edit, a solve, a job that landed) and at most every
// `minIntervalS`: on the FS car a round is 17-33 ms of the frame, so an edit
// made every frame (a drag) pays it every few seconds, not every frame.
// PollBackgroundJobs calls it.
void TrimShapeMemos(AppState& state, double minIntervalS = 5.0);
// Hands the heap freed since back to the system (malloc_trim), on a thread
// of its own: glibc keeps what a regeneration, a route's re-solve and the
// draw after them freed in its arenas, fragmented, so an edit made again and
// again grew the process by what it churned, not by what it kept -- the FS
// car's rack set to 200 new values, each drawn, grew 3.0 MB a value where
// 2.0 MB is held (docs/architecture.md#a-closed-project-is-let-go). On the
// car a trim takes 17-160 ms, so it never runs on the frame; one asked while
// another runs is dropped. TrimShapeMemos calls it after its round.
void ReturnFreedHeap();
// Waits for a ReturnFreedHeap still running (tests).
void WaitFreedHeapReturned();

// After loading a recovery sidecar: the document belongs at `path` but is
// deliberately dirty (unsaved recovered changes), so autosave keeps running
// and a save prompt is meaningful.
void MarkProjectRecovered(AppState& state, const std::string& path);

// True when any document in the project (every tab, not just the active one)
// has edits since its last clean save/open.
bool ProjectDirty(AppState& state);
// The same for the document in slot `i`.
bool SlotDirty(AppState& state, size_t i);

// Stamps saved every dirty document whose content is what was opened or
// saved -- an edit undone, a solve back on its saved bits -- as autosave does
// before it writes one, so a question about unsaved work is asked only when
// there is some.
void SettleUnchangedDocuments(AppState& state);

// The open project's unsaved work is given up, on the person's word: its
// autosaves (or this instance's unsaved slot) are deleted now, and again when
// the project that takes its place is marked opened.
void DiscardWork(AppState& state);
// ...and the replacement did not happen: the project is still open, so
// autosave writes its unsaved work again. No-op when nothing was discarded.
void KeepDiscardedWork(AppState& state);
// The stamp slot `i`'s dirty check compares against its lastSavedVersion,
// whichever kind of document it holds; 0 for an empty slot.
uint64_t SlotVersion(AppState& state, size_t i);

// Window title: "<project name>[*] - Loböle", * = ProjectDirty. The name is
// the project path's stem; "Untitled" before the first save.
std::string WindowTitle(AppState& state);

// Applies (and removes) the transient view rollback that "edit sketch" wants:
// the model stops just before the first feature built FROM the open sketch,
// so the solid the sketch produced is not sitting in front of the sketch —
// the rollback SolidWorks and Fusion do on Edit Sketch. Reconciles against
// sketchEdit.activeSketchId, so the seventeen places that enter or leave a
// sketch session (including teardown paths like a tab switch or an undo that
// removed the sketch) do not each have to remember to put the marker back.
// Call once per frame, BEFORE SyncDocumentRenderers — it can regenerate, and
// the projection that follows must see the bodies it settled on.
void SyncSketchViewRollback(AppState& state);

} // namespace ui
