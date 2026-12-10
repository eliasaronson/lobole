// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"
#include "remote/results/CommonResults.h"
#include "remote/results/DispatchResults.h"
#include "remote/results/RequirementsResults.h"

// What the project RPCs answer (src/remote/RemoteProject.cpp): input hashes,
// exports, variables, tables and units. Result structs and their field
// lists only: tools/rpc_results_scan.py reads this file.
namespace remote {

// --- input_hashes ------------------------------------------------------------

struct InputHashDocument {
  uint64_t id;
  std::string name;
  std::string type;
  std::string input_hash;
};
LOBOLE_RESULT(InputHashDocument, id, name, type, input_hash)

// A FEM study's input hash, null (with `error`) for one a run would refuse.
struct InputHashStudy {
  uint64_t document;
  uint64_t simulation;
  uint64_t study;
  std::string name;
  remote::Nullable<std::string> input_hash;
  std::optional<std::string> error;
};
LOBOLE_RESULT(InputHashStudy, document, simulation, study, name, input_hash,
              error)

struct InputHashMotionStudy {
  uint64_t document;
  uint64_t study;
  std::string name;
  std::string input_hash;
};
LOBOLE_RESULT(InputHashMotionStudy, document, study, name, input_hash)

struct InputHashVariable {
  std::string name;
  std::string input_hash;
};
LOBOLE_RESULT(InputHashVariable, name, input_hash)

struct InputHashesAnswer {
  std::vector<InputHashDocument> documents;
  std::vector<InputHashStudy> studies;
  std::vector<InputHashMotionStudy> motion_studies;
  std::vector<InputHashVariable> variables;
  std::string project;
};
LOBOLE_RESULT(InputHashesAnswer, documents, studies, motion_studies, variables,
              project)

// --- export_stl --------------------------------------------------------------

// What was written: the chord deviation and where it came from, the SOURCE
// B-Rep's watertightness, and for a printed part its smallest gap a side and
// the share of it the chords take.
struct ExportStlAnswer {
  size_t bodies;
  std::string deflection_from;
  double deflection_mm;
  int free_edges;
  std::string path;
  int shells;
  bool watertight;
  std::optional<double> chord_share;
  std::optional<double> smallest_gap_side_mm;
  std::optional<std::string> warning;
  std::optional<size_t> mesh_bodies;
  std::optional<std::string> mesh_note;
};
LOBOLE_RESULT(ExportStlAnswer, bodies, deflection_from, deflection_mm,
              free_edges, path, shells, watertight, chord_share,
              smallest_gap_side_mm, warning, mesh_bodies, mesh_note)

// --- list_variables ----------------------------------------------------------

struct VariableRow {
  std::optional<std::string> comment;
  std::string expression;
  std::string name;
  std::string scope;
  double value;
  std::optional<std::string> error;
};
LOBOLE_RESULT(VariableRow, comment, expression, name, scope, value, error)

struct VariableList {
  std::vector<VariableRow> variables;
};
LOBOLE_RESULT(VariableList, variables)

// --- tables ------------------------------------------------------------------

// A row of a lookup table: its key (a number, or a string when it is not
// one) and one value per column, in base units.
struct LookupTableRow {
  std::variant<double, std::string> key;
  std::vector<double> values;
};
LOBOLE_RESULT(LookupTableRow, key, values)

struct LookupTableDef {
  std::vector<std::string> columns;
  std::string name;
  std::vector<LookupTableRow> rows;
  std::optional<std::string> comment;
};
LOBOLE_RESULT(LookupTableDef, columns, name, rows, comment)

struct TableList {
  std::vector<LookupTableDef> tables;
};
LOBOLE_RESULT(TableList, tables)

// A job's number whose expression does not stand.
struct ProjectRegenJobFailed {
  std::string owner;
  std::string error;
};
LOBOLE_RESULT(ProjectRegenJobFailed, owner, error)

struct ProjectRegenJob {
  std::string job;
  std::vector<ProjectRegenJobFailed> failed;
};
LOBOLE_RESULT(ProjectRegenJob, job, failed)

struct ProjectRegenDrawing {
  std::string drawing;
  std::vector<RegenAssemblyFailed> failed;
};
LOBOLE_RESULT(ProjectRegenDrawing, drawing, failed)

// The active part's regen, and beside it every assembly, job and drawing
// whose expressions no longer stand after a project-scope edit.
struct ProjectRegenSummary : RegenSummary {
  std::optional<std::vector<ProjectRegenJob>> jobs;
  std::optional<std::vector<ProjectRegenDrawing>> drawings;
};
LOBOLE_RESULT_EXTENDS(ProjectRegenSummary, RegenSummary, jobs, drawings)

// A call that edits the project's variables or tables: the active part's
// regen and digest (absent with no part open; `regen` then only when an
// assembly, job or drawing broke), and the requirements it moved.
struct VariableEdit {
  std::optional<Digest> digest;
  std::optional<ProjectRegenSummary> regen;
  std::optional<std::vector<RequirementChange>> requirements;
};
LOBOLE_RESULT(VariableEdit, digest, regen, requirements)

// set_variable: the variable's value now, its scope, and why its expression
// does not evaluate when it does not.
struct SetVariableAnswer : VariableEdit {
  double value;
  std::string scope;
  std::optional<std::string> error;
};
LOBOLE_RESULT_EXTENDS(SetVariableAnswer, VariableEdit, value, scope, error)

// set_table: the table as stored. `regen` and `digest` are the active part's
// (absent with no part open; `regen` then only when an assembly, job or
// drawing broke).
struct SetTableAnswer {
  std::optional<Digest> digest;
  std::optional<ProjectRegenSummary> regen;
  std::optional<std::vector<RequirementChange>> requirements;
  LookupTableDef table;
};
LOBOLE_RESULT(SetTableAnswer, digest, regen, requirements, table)

// --- units -------------------------------------------------------------------

struct UnitsAnswer {
  std::string angle;
  std::string length;
  std::string mass;
};
LOBOLE_RESULT(UnitsAnswer, angle, length, mass)

// --- the project in git (docs/versioning/README.md) --------------------------

// A call that reopens the project from its files (a pull, a branch switch,
// a merge): the expression requirements the new files moved, which the
// dispatcher attaches after the handler.
struct ProjectReopened {
  std::optional<std::vector<RequirementChange>> requirements;
};
LOBOLE_RESULT(ProjectReopened, requirements)

struct RemoteRow {
  std::string name;
  std::string url;
};
LOBOLE_RESULT(RemoteRow, name, url)

struct RemoteList {
  std::vector<RemoteRow> remotes;
  std::string upstream;
  bool has_upstream;
  int ahead;
  int behind;
};
LOBOLE_RESULT(RemoteList, remotes, upstream, has_upstream, ahead, behind)

struct FetchAnswer {
  int ahead;
  int behind;
};
LOBOLE_RESULT(FetchAnswer, ahead, behind)

// pull, branch_merge: how the merge went, and the conflicts left. A pull
// whose merged files would not open carries why (`open_error`).
struct MergeAnswer : ProjectReopened {
  std::string status;
  size_t conflicts;
  size_t needs_decision;
  std::optional<std::string> open_error;
};
LOBOLE_RESULT_EXTENDS(MergeAnswer, ProjectReopened, status, conflicts,
                      needs_decision, open_error)

struct PushAnswer {
  std::string status;
};
LOBOLE_RESULT(PushAnswer, status)

// clone_project: where it was cloned, opened, with its active part's regen.
struct CloneAnswer : ProjectEdit {
  std::string path;
};
LOBOLE_RESULT_EXTENDS(CloneAnswer, ProjectEdit, path)

struct BranchList {
  std::vector<std::string> branches;
  std::string current;
};
LOBOLE_RESULT(BranchList, branches, current)

// branch_create, branch_switch: the branch now checked out.
struct BranchAnswer : ProjectReopened {
  std::string current;
};
LOBOLE_RESULT_EXTENDS(BranchAnswer, ProjectReopened, current)

struct ConflictField {
  std::string field;
  std::string mine;
  std::string theirs;
  std::string base;
};
LOBOLE_RESULT(ConflictField, field, mine, theirs, base)

struct ConflictRow {
  std::string kind;
  std::string path;
  std::string document;
  std::string document_kind;
  std::string item_kind;
  std::string name;
  uint64_t id;
  std::string summary;
  bool auto_resolvable;
  bool mine_deleted;
  bool theirs_deleted;
  std::vector<ConflictField> fields;
};
LOBOLE_RESULT(ConflictRow, kind, path, document, document_kind, item_kind, name,
              id, summary, auto_resolvable, mine_deleted, theirs_deleted,
              fields)

struct ConflictList {
  bool in_merge;
  std::vector<ConflictRow> conflicts;
  size_t needs_decision;
};
LOBOLE_RESULT(ConflictList, in_merge, conflicts, needs_decision)

struct ConflictResolved {
  size_t needs_decision;
};
LOBOLE_RESULT(ConflictResolved, needs_decision)

// --- the project's files -----------------------------------------------------

// save_project: where it was saved (a .dsgn saved as .lob moves: the path
// asked for is `migrated_from`), and what a save over a lossy open lost.
struct SaveProjectAnswer {
  std::string path;
  std::optional<std::string> migrated_from;
  std::optional<std::string> warning;
};
LOBOLE_RESULT(SaveProjectAnswer, path, migrated_from, warning)

// What a load kept going past (readctx::Drop).
struct OpenDrop {
  std::string path;
  std::string pointer;
  std::string reason;
  bool derived;
};
LOBOLE_RESULT(OpenDrop, path, pointer, reason, derived)

struct OpenFailedFeature {
  std::string part;
  std::string feature;
  uint64_t feature_id;
  std::string error;
};
LOBOLE_RESULT(OpenFailedFeature, part, feature, feature_id, error)

struct OpenBuildingFeature {
  std::string part;
  std::string feature;
  uint64_t feature_id;
};
LOBOLE_RESULT(OpenBuildingFeature, part, feature, feature_id)

// open_project: what opened, what it could not keep, and the active part's
// regen and digest.
struct OpenProjectAnswer : ProjectEdit {
  bool autosave_available;
  std::string autosave_path;
  std::optional<bool> unsaved_work;
  int rebuilt_parts;
  std::optional<std::string> rebuild_reason;
  std::vector<OpenDrop> dropped;
  std::vector<OpenFailedFeature> failed_features;
  std::optional<std::vector<OpenBuildingFeature>> building_features;
  std::optional<std::string> warning;
};
LOBOLE_RESULT_EXTENDS(OpenProjectAnswer, ProjectEdit, autosave_available,
                      autosave_path, unsaved_work, rebuilt_parts,
                      rebuild_reason, dropped, failed_features,
                      building_features, warning)

// checkpoint_create: a named version (`ref`, the project in git) or, with
// no git, a snapshot of the active part (`path`, `part_only`).
struct CheckpointCreated {
  std::string name;
  std::optional<std::string> ref;
  std::optional<std::string> path;
  std::optional<bool> part_only;
};
LOBOLE_RESULT(CheckpointCreated, name, ref, path, part_only)

struct CheckpointRow {
  std::string name;
  std::optional<std::string> ref;
  int64_t modified_unix;
};
LOBOLE_RESULT(CheckpointRow, name, ref, modified_unix)

struct CheckpointList {
  std::vector<CheckpointRow> checkpoints;
};
LOBOLE_RESULT(CheckpointList, checkpoints)

struct HistoryEntry {
  std::string hash;
  std::string subject;
  // `unix`: the key is a predefined macro under GNU C++.
  int64_t unix_;
  bool named;
};
LOBOLE_RESULT(HistoryEntry, hash, subject, unix_, named)

struct HistoryLog {
  std::vector<HistoryEntry> log;
};
LOBOLE_RESULT(HistoryLog, log)

struct ChangedOnDisk {
  bool changed;
  std::string path;
};
LOBOLE_RESULT(ChangedOnDisk, changed, path)

struct AutosaveNow {
  int documents;
};
LOBOLE_RESULT(AutosaveNow, documents)

// An unsaved session's autosave slot.
struct UnsavedSlotRow {
  std::string path;
  std::string tag;
  int64_t modified_unix;
  size_t documents;
  remote::Nullable<std::string> kind;
  bool offered;
};
LOBOLE_RESULT(UnsavedSlotRow, path, tag, modified_unix, documents, kind,
              offered)

struct AutosaveStatus {
  std::vector<std::string> documents;
  bool single_file;
  remote::Nullable<UnsavedSlotRow> unsaved_offer;
  std::vector<UnsavedSlotRow> unsaved_slots;
};
LOBOLE_RESULT(AutosaveStatus, documents, single_file, unsaved_offer,
              unsaved_slots)

// --- exports ---------------------------------------------------------------

// export_step: the products (distinct part, configuration and material) and
// placed instances written; a part's `bodies`, an assembly's `shapes`.
struct StepExportAnswer {
  std::string path;
  size_t products;
  size_t instances;
  std::optional<size_t> bodies;
  std::optional<size_t> shapes;
};
LOBOLE_RESULT(StepExportAnswer, path, products, instances, bodies, shapes)

struct BrepExportAnswer {
  std::string path;
  size_t bodies;
};
LOBOLE_RESULT(BrepExportAnswer, path, bodies)

// export_visual: the items written and the tab they came from.
struct VisualExportAnswer {
  std::string path;
  size_t items;
  std::optional<std::string> document;
  std::optional<std::string> kind;
};
LOBOLE_RESULT(VisualExportAnswer, path, items, document, kind)

// --- tab folders
// ---------------------------------------------------------------

struct FolderCreated {
  std::string folder;
  bool created;
  std::vector<std::string> folders;
};
LOBOLE_RESULT(FolderCreated, folder, created, folders)

struct FolderMoved {
  std::string folder;
  std::vector<TabAnswer> moved;
  std::vector<std::string> folders;
};
LOBOLE_RESULT(FolderMoved, folder, moved, folders)

struct FolderRenamed {
  std::string folder;
  std::string renamed_from;
  bool merged;
  std::vector<std::string> folders;
};
LOBOLE_RESULT(FolderRenamed, folder, renamed_from, merged, folders)

struct FolderDissolved {
  std::string folder;
  std::vector<TabAnswer> moved_to_top_level;
  std::vector<std::string> folders;
};
LOBOLE_RESULT(FolderDissolved, folder, moved_to_top_level, folders)

// --- validation_revision ----------------------------------------------------

// A document's revision: a part's instance and version, an assembly's
// instance and the hash of everything its solve reads.
struct ValidationRevisionRow {
  uint64_t id;
  uint64_t instance;
  std::optional<uint64_t> version;
  std::optional<std::string> recipe;
};
LOBOLE_RESULT(ValidationRevisionRow, id, instance, version, recipe)

// An occurrence whose part is in no tab.
struct MissingReference {
  uint64_t assembly;
  uint64_t occurrence;
};
LOBOLE_RESULT(MissingReference, assembly, occurrence)

struct ValidationRevision {
  std::vector<ValidationRevisionRow> revision;
  std::vector<MissingReference> missing_references;
};
LOBOLE_RESULT(ValidationRevision, revision, missing_references)

} // namespace remote
