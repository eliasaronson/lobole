// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"
#include "remote/results/CommonResults.h"
#include "remote/results/DispatchResults.h"
#include "remote/results/ModelingResults.h"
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

// --- export_3mf --------------------------------------------------------------

struct Export3mfAnswer {
  size_t components;
  std::string deflection_from;
  double deflection_mm;
  size_t items;
  size_t materials;
  size_t meshes;
  std::vector<std::string> not_watertight;
  size_t objects;
  std::string path;
  size_t triangles;
  bool watertight;
  std::optional<double> chord_share;
  std::optional<double> smallest_gap_side_mm;
  std::optional<std::string> warning;
  std::optional<size_t> mesh_bodies;
  std::optional<std::string> mesh_note;
};
LOBOLE_RESULT(Export3mfAnswer, components, deflection_from, deflection_mm,
              items, materials, meshes, not_watertight, objects, path,
              triangles, watertight, chord_share, smallest_gap_side_mm, warning,
              mesh_bodies, mesh_note)

// --- export_mjcf, export_urdf
// -------------------------------------------------

// Something of the assembly left out of the model, or held approximately:
// its kind ("mate", "relation", "spring", ...), its id (with `path` for one
// inside a flexible placement) and why.
struct SimNotMappedRow {
  std::string kind;
  std::optional<uint64_t> id;
  std::optional<std::string> name;
  std::optional<std::vector<uint64_t>> path;
  std::string why;
};
LOBOLE_RESULT(SimNotMappedRow, kind, id, name, path, why)

// A body of the model and the occurrences merged into it.
struct SimMergedRow {
  std::string body;
  std::vector<std::string> occurrences;
};
LOBOLE_RESULT(SimMergedRow, body, occurrences)

// A mesh whose convex hull (what MuJoCo collides) is much larger than it.
struct SimHullRow {
  std::string mesh;
  double hull_over_volume;
};
LOBOLE_RESULT(SimHullRow, mesh, hull_over_volume)

struct ExportMjcfAnswer {
  size_t actuators;
  size_t bodies;
  std::string collision;
  double deflection_mm;
  size_t equalities;
  size_t joints;
  size_t mesh_files;
  std::string meshes_dir;
  std::vector<SimMergedRow> merged;
  std::vector<SimNotMappedRow> not_mapped;
  std::string path;
  size_t tendons;
  std::string timestep_from;
  double timestep_s;
  std::optional<std::vector<SimHullRow>> hull_excess;
};
LOBOLE_RESULT(ExportMjcfAnswer, actuators, bodies, collision, deflection_mm,
              equalities, joints, mesh_files, meshes_dir, merged, not_mapped,
              path, tendons, timestep_from, timestep_s, hull_excess)

struct ExportUrdfAnswer {
  std::string collision;
  double deflection_mm;
  size_t joints;
  size_t links;
  size_t mesh_files;
  std::string meshes_dir;
  std::vector<SimMergedRow> merged;
  std::vector<SimNotMappedRow> not_mapped;
  std::string path;
  std::optional<std::vector<SimHullRow>> hull_excess;
};
LOBOLE_RESULT(ExportUrdfAnswer, collision, deflection_mm, joints, links,
              mesh_files, meshes_dir, merged, not_mapped, path, hull_excess)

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
// ProjectRegenJobFailed..ProjectRegenSummary live in CommonResults.h so
// RequirementsResults.h (which ProjectResults.h includes) can share them.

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

// import_parts: each part copied in, its id here and where it came from,
// and whether its features were built again rather than read.
struct ImportedPartRow {
  std::string name;
  uint64_t id;
  uint64_t from_id;
  uint64_t bodies;
  bool rebuilt;
  std::optional<std::string> folder;
};
LOBOLE_RESULT(ImportedPartRow, name, id, from_id, bodies, rebuilt, folder)

struct ImportPartsAnswer {
  std::string path;
  std::vector<ImportedPartRow> parts;
  std::vector<OpenFailedFeature> failed_features;
  std::optional<std::string> warning;
};
LOBOLE_RESULT(ImportPartsAnswer, path, parts, failed_features, warning)

// import_assembly: the assembly here, how many documents came with it, what
// their names were given, the project's own things they read (each by its
// name here), and what stayed, by kind.
struct ImportedAssemblyRow {
  std::string name;
  uint64_t id;
  uint64_t from_id;
};
LOBOLE_RESULT(ImportedAssemblyRow, name, id, from_id)

struct ImportedDocumentRow {
  std::string name;
  std::string from_name;
  uint64_t id;
  uint64_t from_id;
  std::string type; // "part" or "assembly"
  std::optional<uint64_t> bodies;
  std::optional<bool> rebuilt;
  std::optional<std::string> folder;
  std::optional<std::string> because;
};
LOBOLE_RESULT(ImportedDocumentRow, name, from_name, id, from_id, type, bodies,
              rebuilt, folder, because)

struct ImportLeftRow {
  std::string kind;
  uint64_t count;
  std::vector<std::string> names; // the first of them
};
LOBOLE_RESULT(ImportLeftRow, kind, count, names)

struct ImportAssemblyAnswer {
  std::string path;
  ImportedAssemblyRow assembly;
  uint64_t parts;
  uint64_t assemblies;
  uint64_t rebuilt;
  std::string prefix;
  std::string suffix;
  std::string variable_prefix;
  std::string variable_suffix;
  std::vector<std::string> variables;
  std::vector<std::string> tables;
  std::vector<std::string> route_types;
  std::vector<std::string> shared_route_types;
  std::vector<ImportedDocumentRow> not_placed;
  std::optional<std::vector<ImportedDocumentRow>> documents;
  std::vector<ImportLeftRow> left_behind;
  std::vector<std::string> unclaimed;
  std::vector<OpenFailedFeature> failed_features;
  std::vector<std::string> warnings;
};
LOBOLE_RESULT(ImportAssemblyAnswer, path, assembly, parts, assemblies, rebuilt,
              prefix, suffix, variable_prefix, variable_suffix, variables,
              tables, route_types, shared_route_types, not_placed, documents,
              left_behind, unclaimed, failed_features, warnings)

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
// One item of the model's GD&T a STEP export did not write, and why.
struct StepPmiNotWritten {
  uint64_t id;
  std::string why;
};
LOBOLE_RESULT(StepPmiNotWritten, id, why)

// What semantic PMI a STEP export wrote (docs/interchange/README.md#pmi):
// the schema, the datums, dimensions and geometric tolerances written, and
// every item that was not.
struct StepPmiAnswer {
  std::string schema;
  size_t datums;
  size_t dimensions;
  size_t tolerances;
  std::vector<StepPmiNotWritten> not_written;
};
LOBOLE_RESULT(StepPmiAnswer, schema, datums, dimensions, tolerances,
              not_written)

struct StepExportAnswer {
  std::string path;
  size_t products;
  size_t instances;
  std::optional<size_t> bodies;
  std::optional<size_t> shapes;
  // Faces written as two halves (a face along its seam line), when any: the
  // file reads back with this many faces more than the part has.
  std::optional<size_t> faces_split;
  StepPmiAnswer pmi;
};
LOBOLE_RESULT(StepExportAnswer, path, products, instances, bodies, shapes,
              faces_split, pmi)

struct BrepExportAnswer {
  std::string path;
  size_t bodies;
  // Every B-Rep body written is a valid solid.
  bool valid;
  std::optional<std::string> warning;
};
LOBOLE_RESULT(BrepExportAnswer, path, bodies, valid, warning)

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

// --- generated components
// -----------------------------------------------------

// What owns a generated part: the generator's namespace and key, the
// fingerprint of what it built, and the hash of the recipe it left.
struct ComponentGenerator {
  std::string namespace_;
  std::string key;
  std::string fingerprint;
  std::string recipe_hash;
};
LOBOLE_RESULT(ComponentGenerator, namespace_, key, fingerprint, recipe_hash)

// A guarded component revision (generated::Revision): claim_component and
// update_component refuse any other.
struct ComponentRevision {
  uint64_t instance;
  uint64_t version;
  std::string recipe_hash;
};
LOBOLE_RESULT(ComponentRevision, instance, version, recipe_hash)

// component_status: a part's ownership (unowned, owned, or modified by
// hand since), or {state: "missing"} when nothing owns the key asked.
struct ComponentStatus {
  std::optional<uint64_t> part_id;
  std::optional<remote::Nullable<ComponentGenerator>> generator;
  std::optional<ComponentRevision> revision;
  std::string state;
};
LOBOLE_RESULT(ComponentStatus, part_id, generator, revision, state)

// claim_component: the part's ownership after the claim, and the
// requirements the dispatcher attaches.
struct ComponentClaimed : ComponentStatus {
  std::optional<std::vector<RequirementChange>> requirements;
};
LOBOLE_RESULT_EXTENDS(ComponentClaimed, ComponentStatus, requirements)

// update_component: the preview (reuse or update, the assemblies that stand
// on the part) and, applied, the revision it left and what it rebuilt.
struct ComponentUpdate : ProjectEdit {
  std::string action;
  uint64_t part_id;
  std::vector<uint64_t> affected_assemblies;
  bool applied;
  std::optional<ComponentRevision> revision;
  std::optional<bool> geometry_reused;
};
LOBOLE_RESULT_EXTENDS(ComponentUpdate, ProjectEdit, action, part_id,
                      affected_assemblies, applied, revision, geometry_reused)

// --- import_step
// ----------------------------------------------------------------

// What a mesh became and why: auto's choice, or the one asked for.
struct ImportRepresentation {
  std::string chosen;
  std::string why;
};
LOBOLE_RESULT(ImportRepresentation, chosen, why)

// A mesh read off the frame: its triangles, the time expected, the limit.
struct ImportMeshCost {
  size_t triangles;
  double expected_s;
  size_t limit;
};
LOBOLE_RESULT(ImportMeshCost, triangles, expected_s, limit)

struct ImportOccurrence {
  uint64_t id;
  std::string name;
};
LOBOLE_RESULT(ImportOccurrence, id, name)

// A part tab of an assembly import whose feature did not build.
struct ImportFailedFeature {
  std::string part;
  std::string feature;
  std::string error;
};
LOBOLE_RESULT(ImportFailedFeature, part, feature, error)

// import_step: into the part (its bodies, regen and digest, and how the
// file was placed) or as an assembly (its tabs and occurrences, and what
// did not build). `up_axis` either way.
struct ImportStepAnswer : ProjectEdit {
  std::optional<size_t> bodies;
  std::optional<std::array<double, 3>> recentred_by;
  std::optional<ImportUpAxisRow> up_axis;
  std::optional<ImportPlacementRow> placement;
  std::optional<double> scale;
  std::optional<std::string> warning;
  std::optional<ImportRepresentation> representation;
  std::optional<ImportRecognitionRow> recognition;
  std::optional<ImportMeshCost> mesh;
  std::optional<size_t> assembly_index;
  std::optional<std::vector<ImportOccurrence>> occurrences;
  std::optional<size_t> parts;
  std::optional<bool> ok;
  std::optional<std::vector<ImportFailedFeature>> failed;
};
LOBOLE_RESULT_EXTENDS(ImportStepAnswer, ProjectEdit, bodies, recentred_by,
                      up_axis, placement, scale, warning, representation,
                      recognition, mesh, assembly_index, occurrences, parts, ok,
                      failed)

// --- batch
// ------------------------------------------------------------------------

// A feature a folded regen warning was said of.
struct BatchWarningFeature {
  size_t index;
  std::string name;
  std::optional<std::string> face_appearance;
};
LOBOLE_RESULT(BatchWarningFeature, index, name, face_appearance)

// A batch's regen warning: one feature's, as a regen lists it, or one text
// said of many features folded into one row -- how many, up to ten of
// them, and how many more.
struct BatchRegenWarning {
  std::optional<size_t> index;
  std::optional<std::string> name;
  std::string warning;
  std::optional<std::string> face_appearance;
  std::optional<size_t> count;
  std::optional<std::vector<BatchWarningFeature>> features;
  std::optional<size_t> more;
};
LOBOLE_RESULT(BatchRegenWarning, index, name, warning, face_appearance, count,
              features, more)

// The batch's one regeneration summary: a regen whose repeated warnings
// are folded.
struct BatchRegen {
  bool ok;
  std::vector<RegenFailed> failed;
  std::vector<BatchRegenWarning> warnings;
  std::optional<std::vector<RegenOwner>> owners;
  std::optional<std::vector<RegenUnbuilt>> unbuilt;
  std::optional<std::vector<RegenAssembly>> assemblies;
  std::optional<size_t> executed;
  std::optional<size_t> cached;
};
LOBOLE_RESULT(BatchRegen, ok, failed, warnings, owners, unbuilt, assemblies,
              executed, cached)

// One call of a batch: its answer (held to its own row, its regen and
// digest stripped) and the id it created, or, with stop_on_error false,
// its error.
struct BatchCall {
  size_t call;
  std::string method;
  std::optional<remote::AnyValue> id;
  std::optional<remote::AnyValue> result;
  std::optional<std::string> error;
  std::optional<remote::FreeObject> diagnostic;
};
LOBOLE_RESULT(BatchCall, call, method, id, result, error, diagnostic)

struct BatchFailure {
  size_t call;
  std::string method;
  std::string error;
  std::optional<remote::FreeObject> diagnostic;
};
LOBOLE_RESULT(BatchFailure, call, method, error, diagnostic)

// batch: every call's answer, how many regenerations ran, the calls that
// failed, and the geometry once -- the regen and digest against the bodies
// before the first call -- with `expect` judged after it.
struct BatchAnswer : Envelope {
  size_t calls;
  std::vector<BatchCall> results;
  size_t regenerations;
  std::optional<std::vector<BatchFailure>> failed;
  std::optional<BatchRegen> regen;
  std::optional<Digest> digest;
  std::optional<ExpectAnswer> expect;
  // `revision` is the Envelope's: the revision the batch left.
  std::optional<std::vector<RequirementChange>> requirements;
};
LOBOLE_RESULT_EXTENDS(BatchAnswer, Envelope, calls, results, regenerations,
                      failed, regen, digest, expect, requirements)

} // namespace remote
