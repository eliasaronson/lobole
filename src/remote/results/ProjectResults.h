// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"
#include "remote/results/CommonResults.h"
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

} // namespace remote
