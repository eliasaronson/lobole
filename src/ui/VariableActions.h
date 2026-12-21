// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <set>

#include "cad/MeshExport.h" // MeshExport::Item
#include "core/AssemblySolve.h"
#include "core/ElementMap.h"               // ElementRef
#include "core/drawing/DrawingDimension.h" // drawing::ResolvedDim
#include "core/io/Autosaver.h"
#include "render/SketchRenderer.h" // Vertex3D, PrimVertex
#include "ui/AppState.h"

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

class SketchPlane;
class SketchFeature;
class SplitFeature;
class FilletFeature; // defined in core/features/FilletFeature.h
class FrameFeature;  // defined in core/features/FrameFeature.h
struct RTStillDesc;  // defined in RayTracingRenderer.h
struct Ray;          // defined in FaceSelector.h

// Project-wide variables, and the global undo router.
//
// Split out of ui/AppActions.h, which declared 170 functions across every
// domain in the app and was included by 64 files -- so a change to any one
// of them rebuilt 73 targets (146 s) instead of the handful that care.
// docs/architecture.md#the-ui-actions-layer.

namespace ui {

struct LinkUpdate; // ui/DerivedActions.h

// Re-evaluate the project table into state.projectSymbols and regenerate every
// part against it (wiring each slot's Document to the project symbols first).
// Call after any project-var edit or structural change (open/new/add part).
void SyncProjectScope(AppState& state);

// The same after an open's read, whose parts were regenerated against
// `readWith` -- the project table as the read evaluated it: a part
// regenerates only when it reads a value that evaluates differently now,
// rather than every part once more
// (docs/ui/long-operations.md#opening-a-project). The rest is
// SyncProjectScope's: the assemblies, jobs, drawings and simulations
// follow.
void SyncProjectScopeAfterRead(AppState& state, const SymbolTable& readWith);

// Solves again every assembly that places, directly or through a
// sub-assembly, a part whose slot id is in `changed`
// (docs/assemblies/README.md#assemblies-follow-their-parts), deepest first,
// one that solved counting as changed for those placing it. With `exprs`
// each assembly's expressions are evaluated first and one whose values
// moved is solved too (a project-variable edit). The open assembly is
// solved through SolveActiveAssemblyReport; one on another tab in place,
// its routes following. What SyncProjectScope runs after a variable edit
// and RefreshLinks after a gate updated a part. Returns how many assemblies
// were solved to follow a part.
// An assembly a part it places is still building a heavy feature for (off
// the frame) is not solved then: it is solved by PollDeferredAssemblySolves
// once no part it places builds.
size_t SolveAssembliesPlacing(AppState& state, std::set<uint64_t> changed,
                              bool exprs = false);
// Solves the assemblies SolveAssembliesPlacing left waiting for builds whose
// parts are all built now (called by PollFeatureBuilds), and whether some
// still wait (by name).
void PollDeferredAssemblySolves(AppState& state);
[[nodiscard]] std::vector<std::string>
DeferredAssemblySolves(const AppState& state);
// The solve an open or a tab switch runs on the assembly in front whose parts
// moved (AssemblyPartsStale): run now, or -- while a part it places still
// builds a heavy feature -- left to PollDeferredAssemblySolves, which solves
// it once they have landed. Solved against the bodies before the feature, a
// mate on a face made at or after it reads as broken (the FS car's open: 36
// errored mates that were only not built yet).
void SolveActiveAssemblyUnlessBuilding(AppState& state);
// Every assembly whose solve waits for builds to land, by name: an edit's
// follow-up (DeferredAssemblySolves) and an open's or a tab switch's look.
// What a call that reads an assembly waits for besides the builds.
[[nodiscard]] std::vector<std::string>
PendingAssemblySolves(const AppState& state);

// What the gate a project-variable edit ran took (SyncProjectScope runs it
// once the parts have regenerated, before the assemblies placing them are
// solved, so no solve reads a copy behind its source), handed to the caller
// that answers for the edit and cleared.
std::vector<LinkUpdate> TakeScopeLinkUpdates();

// Project-variable edits, undoable across tabs (projectVarHistory + regen-all).
// Set returns false only for an invalid name. Remove is refused (returns false,
// fills outRefs) while any part references it. Rename rewrites references in
// every part; false if newName is invalid/taken or oldName is absent.
bool SetProjectVariable(AppState& state, const std::string& name,
                        const std::string& expression,
                        const std::string& comment);

bool RemoveProjectVariable(AppState& state, const std::string& name,
                           std::vector<std::string>* outRefs);

bool RenameProjectVariable(AppState& state, const std::string& oldName,
                           const std::string& newName);

// Human-readable references to a project variable across ALL parts (+ project
// params), for delete-refusal messages.
std::vector<std::string> ProjectVarReferences(AppState& state,
                                              const std::string& name);

const Parameter* FindProjectParameter(const AppState& state,
                                      const std::string& name);

// The requirements that read a variable
// (docs/variables/README.md#rename-and-delete): an `expression` requirement's
// formula and any requirement's bound expressions. `part` 0 asks about the
// PROJECT variable (a requirement on a part that shadows the name with a local
// one reads that one instead); a part's id asks about that part's local one.
// Labels, for a delete refusal: "requirement 'wall round the seat'".
std::vector<std::string> RequirementReferences(const AppState& state,
                                               const std::string& name,
                                               uint64_t part);

// A part-LOCAL variable renamed / deleted, as the Variables panel and the
// RPCs do it: the part's own command (undoable on its tab), plus the
// requirements that read it -- rewritten by a rename, a refusal for a
// delete. Rename returns false as RenameVariableCommand does; Remove
// returns false with `outRefs` filled while anything reads it.
bool RenamePartVariable(AppState& state, Document& doc,
                        const std::string& oldName, const std::string& newName);
bool RemovePartVariable(AppState& state, Document& doc, const std::string& name,
                        std::vector<std::string>* outRefs);

// Project tables (docs/variables/README.md#tables), on the same cross-tab
// undo as the variables. Set adds or replaces the table of that name and
// returns "" -- or the refusal (lookuptable::Validate's) and changes
// nothing. Remove is refused while any expression reads the table, naming
// them, or when there is no such table, naming the ones there are.
[[nodiscard]] std::string SetProjectTable(AppState& state,
                                          lookuptable::Table table);
[[nodiscard]] std::string RemoveProjectTable(AppState& state,
                                             const std::string& name);
[[nodiscard]] std::vector<std::string>
ProjectTableReferences(AppState& state, const std::string& name);
// Does expression `text` read table `name` (a lookup naming it, quoted)?
[[nodiscard]] bool ExprReadsTable(const std::string& text,
                                  const std::string& name);

// Pushes ONE project-variable undo entry for an edit that is about to change
// both the project variables and some features' fields: undo restores the
// variables as they are now AND puts `features` (their JSON as it is now)
// back. Call it before making the edit; then edit and SyncProjectScope.
void PushProjectVarUndoWithFeatures(
    AppState& state, std::vector<ProjectVarSnapshot::FeatureState> features);

// False, changing nothing and with `why` said, when the step is an import
// whose documents something else has come to use
// (docs/assemblies/README.md#undoing-an-import).
bool UndoProjectVars(AppState& state, std::string* why = nullptr);

bool RedoProjectVars(AppState& state, std::string* why = nullptr);

// Global Undo/Redo: route Ctrl+Z / Edit>Undo to whichever source — the active
// tab's stack or the cross-tab project-var stack — was most recently mutated.
// Use these at the dispatch sites instead of the per-tab stacks directly.
bool CanGlobalUndo(const AppState& state);

bool CanGlobalRedo(const AppState& state);

// `why` is set when the step it would take is refused (UndoProjectVars).
void GlobalUndo(AppState& state, std::string* why = nullptr);

void GlobalRedo(AppState& state, std::string* why = nullptr);

struct ProjectVarUpdate {
  std::string name;
  std::string expression;
  std::optional<std::string> comment; // nullopt preserves existing comment
};

struct BatchVariableEdit {
  std::string name;
  uint64_t part = 0; // 0 = project variable; else part slot id
  std::string expression;
};

// Updates or adds multiple project variables in ONE undo snapshot and runs
// SyncProjectScope once (narrow readers pass).
bool SetProjectVariables(AppState& state,
                         const std::vector<ProjectVarUpdate>& updates);

// Applies project and/or part-local variable edits as ONE projectVarHistory
// undo step, then syncs project scope and solves downstream assemblies once.
// Sets only variables that exist: false, changing nothing, when one is gone.
bool ApplyVariableEdits(AppState& state,
                        const std::vector<BatchVariableEdit>& edits);

// Per-axis inspect result for a skeleton Frame's origin coordinates (Stage 5).
struct FrameAxisBinding {
  bool unlocked = false;
  std::string varName;    // bare variable name when unlocked
  bool isProject = false; // true = projectParameters, false = part-local
  double value = 0.0;     // evaluated origin coordinate (mm)
  std::string lockReason; // non-empty when !unlocked
};

struct FrameGizmoBinding {
  bool eligible = false; // Frame gets a translate gizmo (all/partial/locked)
  std::array<FrameAxisBinding, 3> axes;
  glm::dvec3 origin{0.0}; // part-space origin coordinates
};

// An axis is draggable only when its coordinate is a bare variable whose
// own expression is a plain number (a drag writes a number into it) and no
// configuration the Frame is shown in overrides it (a drag would write the
// base value while the configured one is shown). `configuration` is the one
// the Frame is evaluated in (null: the base); the 3-argument form takes
// `doc`'s active one.
FrameGizmoBinding InspectFrameOriginBinding(const AppState& state,
                                            const Document& doc,
                                            const FrameFeature& fr,
                                            const Configuration* configuration);
FrameGizmoBinding InspectFrameOriginBinding(const AppState& state,
                                            const Document& doc,
                                            const FrameFeature& fr);

// Commits Frame coordinate edits in one undo step (project variables via
// SetProjectVariables, or part-local variables on `partId` — 0 = active doc).
// Every name must already be a variable of that part or of the project:
// false, changing nothing, otherwise. A part-local edit made from another tab
// undoes only the variables it wrote.
bool CommitFrameVarUpdates(
    AppState& state, uint64_t partId,
    const std::vector<std::pair<std::string, std::string>>& edits);

// Extracts the coordinate prefix and axis (0=X, 1=Y, 2=Z) before a trailing
// `_x`/`_y`/`_z` suffix for Variables panel folding; false if not a triple
// name.
bool ParseCoordVarName(std::string_view name, std::string_view& prefixOut,
                       int& axisOut);

} // namespace ui
