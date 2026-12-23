// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/fem/SimDocument.h"
#include <memory>

// The few helpers that more than one RemoteServer translation unit needs.
// Not a public interface: only src/remote includes this.
//
// RemoteServer.cpp was 2,947 lines and three subjects -- the socket, the
// dispatch, and the GUI-action queue. Splitting it
// (docs/architecture.md#the-remote-json-rpc) left exactly two helpers used by
// two of them, plus two the session owns and the dispatch reports in `ping`.

#include "core/io/Serialization.h"
#include "remote/InspectionContracts.h"
#include "remote/RemoteServer.h"
#include "remote/RpcContract.h"
#include "ui/AppState.h"

#include <glm/glm.hpp>

#include <optional>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <vector>

// The mode this server was started in.
const char* ModeName(RemoteMode mode);

// Whether the binary on disk is still the one this process is running. A
// rebuild REPLACES the file; a process already running keeps the old inode,
// serves happily, and answers questions about a build nobody can look at any
// more -- which cost this project two diagnosis detours in one day.
bool BinaryReplaced();

// "unknown parameter 'x' for method m; did you mean 'y'?" -- the suggestion is
// an edit distance over the method's accepted keys, which is what makes a typo
// fixable from the message alone.
std::string UnknownParamError(const std::string& method,
                              const std::vector<std::string>& unknown,
                              const std::set<std::string>& accepted);

// "unknown method 'x'; close: ..." -- the methods near `method` by name, and
// for a name that looks like an import (import_stl, import_mesh, import_obj)
// which method reads which file, since the one that reads every 3D format is
// called import_step. The same sentence for a call and for describe/help.
std::string UnknownMethodError(const std::string& method);

// A refused call of `method`, for the log and the tally
// (remote/RefusalLog.h; docs/scripting/rpc.md#what-gets-refused).
void NoteRefusal(const std::string& method, const nlohmann::json& diagnostic,
                 const std::string& message);

// The refusal for params `method`'s describe row does not take -- a key it
// does not list, or params that are not an object -- or nullopt when they are
// fine (or the method is unknown, or takes a free-form spec). Checked BEFORE
// the handler runs, for every way a request arrives: a refusal that comes
// after the handler has written a file is a refusal of something already
// done (docs/scripting/rpc.md#parameters).
//
// A ContractError: `what()` is the sentence, `diagnostic` the structured
// refusal (code unknown_argument, the key, the keys the row takes).
std::optional<remote::ContractError>
UndeclaredParamsError(const std::string& method, const nlohmann::json& params);

namespace remote {
struct MethodDoc;
}
namespace ui {
struct LinkUpdate;
}

// The answer's `links_updated` rows for what a gate did
// (remote::LinkUpdated, the envelope every result schema carries):
// [{part, part_id, features, broken}]. Defined in RemoteUiActions.cpp.
nlohmann::json LinksUpdatedAnswer(const std::vector<ui::LinkUpdate>& updates);
// The same rows as their structs.
std::vector<remote::LinkUpdated>
LinksUpdatedRows(const std::vector<ui::LinkUpdate>& updates);
// A handler that runs a gate itself, its edit being the cause (set_variable),
// notes what it took here; the response's `links_updated` carries it beside
// what the gate before the call took. Defined in RemoteUiActions.cpp.
void NoteLinksTaken(const std::vector<ui::LinkUpdate>& updates);

// What get_state REPORTS of a feature (DocumentIO::kFeatureReportedKeys) in a
// spec sent back to modify_feature (docs/scripting/rpc.md#a-row-sent-back):
// each one equal to what feature `index` of `doc` reports now is dropped from
// `spec`; one that differs is refused naming the field that moves it.
// Defined in RemoteDispatch.cpp.
namespace remote {
void TakeReportedEcho(ui::AppState& state, Document& doc, size_t index,
                      nlohmann::json& spec);
// add_feature's: a reported key on a new feature is refused, naming it.
void RefuseReportedKeys(const nlohmann::json& spec);
} // namespace remote

// One area of describe's index (docs/scripting/rpc.md#describe): a group of
// methods, or a vocabulary (`vocabulary`: feature types, materials, enums).
struct DescribeAreaDef {
  const char* name;
  const char* summary; // one line
  bool vocabulary;
};
// Every area, in the index's order.
std::span<const DescribeAreaDef> DescribeAreas();

// A module's MethodDoc table and the area its rows are in, unless a row
// names another (MethodDoc::area). Iterates as its rows.
struct MethodTable {
  const char* area;
  std::span<const remote::MethodDoc> rows;
  auto begin() const { return rows.begin(); }
  auto end() const { return rows.end(); }
};
// Every module's table, in describe's order: the one list of them.
std::span<const MethodTable> AllMethodTables();
// The area `method` is in, or nullptr for no method. Throws logic_error,
// naming the row, when a table or a row names an area that is not a method
// area of DescribeAreas().
const char* MethodArea(const std::string& method);

// The request schema of `method` -- an inspection contract or a typed
// MethodDoc row (docs/scripting/rpc.md#typed-contracts) -- or nullptr.
const nlohmann::json* RequestSchemaOf(const std::string& method);

// Refuses (ContractError) a request its schema does not accept; a method
// without one passes. add_feature and modify_feature also hold the spec in
// `feature` to its type's contract.
void ValidateRequestContract(const std::string& method,
                             const nlohmann::json& params);

// A feature type's whole contract column -- its `type`, the keys every spec
// may carry (kFeatureCommonContract) and the row's own typed fields -- and
// the schema built from it, or nullptr for a type no row names
// (docs/scripting/rpc.md#typed-feature-specs).
std::string FeatureContractColumn(const DocumentIO::FeatureTypeInfo& info);
const nlohmann::json* FeatureSchemaOf(const std::string& type);

// The vocabulary a typed row names as `@name`, or nullptr.
const remote::contract::Vocabulary* ContractVocabulary(std::string_view name);

// The active tab's revision ({session, part_id, instance, version}) -- a
// part's, an assembly's or a CAM job's -- or null on any other tab
// (docs/scripting/rpc.md#the-revision-guard).
nlohmann::json ActiveRevision(ui::AppState& state);
// The revision of the job slot `slot` (index into state.parts), active or
// stashed; null when it is not a job.
nlohmann::json JobSlotRevision(const ui::AppState& state, size_t slot);

// Where each of the active tab's undo histories stood before a call, so a
// refused call can be taken back whole: the part's command stack, and the
// snapshot histories of an assembly, a drawing and a CAM job. A refusal
// leaves the document as it was; without this, a handler that checked one
// thing after changing another left the change behind under an error.
//
// And each one's redo: the first edit a call makes clears redo, as any new
// edit does, so a rollback that only took the call's own steps back left
// the user's redo gone. The marks keep it (the command stack holds what it
// clears while its RedoMark lives; the snapshot histories are copied) and
// the rollback puts it back.
struct EditMarks {
  const void* document = nullptr;
  const void* commands = nullptr;
  size_t commandDepth = 0;
  CommandStack::RedoMark commandRedo;
  // The active part's Revision(): what a rollback leaves it reading
  // (Document::RestoredTo), so a refused call moves no revision.
  uint64_t revision = 0;
  const void* assembly = nullptr;
  // The active assembly's and job's Revision(), restored by a rollback as
  // the part's is.
  uint64_t assemblyRevision = 0;
  uint64_t jobRevision = 0;
  size_t assemblyUndo = 0;
  std::vector<AssemblySnapshot> assemblyRedo;
  std::vector<uint64_t> assemblyRedoStamps;
  const void* drawing = nullptr;
  size_t drawingUndo = 0;
  std::vector<DrawingDocument> drawingRedo;
  std::vector<uint64_t> drawingRedoStamps;
  const void* job = nullptr;
  size_t jobUndo = 0;
  std::vector<cam::JobDocument> jobRedo;
  std::vector<uint64_t> jobRedoStamps;
  const void* sim = nullptr;
  size_t simUndo = 0;
  std::vector<fem::SimDocument> simRedo;
  std::vector<uint64_t> simRedoStamps;
  // The project scope (variables, tables, templates): one cross-tab history,
  // whichever tab is active. Its redo is kept whole, because the first edit
  // a call makes clears it and a rollback has to put it back.
  size_t projectVarUndo = 0;
  std::vector<ui::ProjectVarSnapshot> projectVarRedo;
  // Whether project.json read saved: a tab's rename or folder, unwound from
  // the project history, leaves the project as saved as it was.
  bool projectMetaDirty = false;
  // The other tabs that were saved as they stood, by slot id: a project
  // edit regenerates every part, which moves each one's stamp, so the
  // rollback that restores them stamps them saved again.
  std::vector<uint64_t> savedOtherSlots;
  // The other part tabs' own undo histories: an edit that names its part
  // (set_tolerance {part}) lands on that tab's stashed stack, not the active
  // one's. A stack made since the mark (null here) rolls back to empty.
  struct StashedStack {
    uint64_t slot = 0;
    const void* document = nullptr;
    const void* commands = nullptr;
    size_t depth = 0;
    CommandStack::RedoMark redo;
    uint64_t revision = 0;
  };
  std::vector<StashedStack> stashedStacks;
  // The simulation tabs behind the active one, which an RPC edits without
  // switching (SimSlotUndoGuard): each one's document as it stood and its
  // history's depth, so a rollback puts it back exactly.
  struct StashedSim {
    uint64_t slot = 0;
    const void* sim = nullptr;
    size_t undo = 0;
    uint64_t version = 0;
    std::shared_ptr<const fem::SimDocument> before;
    std::vector<fem::SimDocument> redo;
    std::vector<uint64_t> redoStamps;
  };
  std::vector<StashedSim> stashedSims;
  // Whether the active tab was saved as it stood: a rollback restores the
  // content, and a restore moves the version on (so no cache serves the
  // state it replaced) -- which would read as an unsaved edit nobody made.
  int activePart = -1;
  uint64_t activeStamp = 0;
  uint64_t lastSaved = 0;
};
// `forRollback` false takes only what tells whether a call edited anything
// (the depths, the tabs, the stamps): no redo, no copies, for a mark that
// is only compared.
EditMarks MarkEdits(const ui::AppState& state, bool forRollback = true);

// Undo everything pushed since `marks` on the tab that is still the one
// marked, and put every history's redo back as it was. Returns what was taken
// back, in words ("2 edit(s) undone and the job restored"), or "" when nothing
// had changed.
std::string RollBackEdits(ui::AppState& state, const EditMarks& marks);

// A parameter of the wrong TYPE, said the way a refusal says things: which
// method, what each key it was handed actually is, and where to read what
// each one takes. nlohmann's own message ("type must be string, but is
// boolean") names none of those, so a caller who guessed `ssao: true` for a
// parameter that takes off|half|full learns nothing from it.
// A string anywhere in `params` holding a NUL byte, refused before any
// handler runs (remote/RpcErrors.h, FirstNulString).
std::optional<remote::ContractError>
NulStringError(const std::string& method, const nlohmann::json& params);

std::string TypeErrorMessage(const std::string& method,
                             const nlohmann::json& params,
                             const std::set<std::string>& seen,
                             const std::string& what);

// Points the camera at a named standard view. The semantic `view` RPC and the
// GUI-action path both need it, and a second copy would let the two disagree
// about what "front" means.
bool ApplyStandardView(ui::AppState& state, const std::string& name, bool fit,
                       const glm::vec3* boxMin = nullptr,
                       const glm::vec3* boxMax = nullptr);

// The one live server, owned by RemoteSession.cpp. The reusable test the
// engine runs takes no argument, so the queued action is reached through it.
extern RemoteServer* g_RemoteServerInstance;
