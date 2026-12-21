// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// Documents copied from another saved project into the open one: parts by
// name (docs/modeling/README.md#importing-parts), or an assembly with all it
// needs (docs/assemblies/README.md#importing-an-assembly).
//
// An import is a READ and a LANDING, as opening a project is a read and an
// adopt. The read runs on any thread, on a snapshot of what the open project
// holds: it loads the documents, follows their references, chooses names and
// ids nobody has, and checks everything. The landing moves the result into
// AppState on the main thread, as one undo step. A refusal comes before the
// landing, so it changes nothing.

#include "core/LookupTable.h"
#include "core/Route.h"
#include "ui/AppState.h"

#include <cstdint>
#include <expected>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace ui {

struct OpenProgress; // ui/ProjectActions.h

// What to import. Either `parts` or `assembly`.
struct ProjectImportRequest {
  std::string path;
  std::vector<std::string> parts;
  std::string assembly;
  // An assembly's: words put in front of every name brought. Empty: the
  // names as they are, or with the lowest number behind them that frees
  // every one when any of them is taken here.
  std::string prefix;
};

struct ImportedDocument {
  std::string name;     // here
  std::string fromName; // in the project it came from
  uint64_t id = 0;
  uint64_t fromId = 0;
  DocKind kind = DocKind::Part;
  size_t bodies = 0;
  // Its saved geometry could not be used, so it was built.
  bool rebuilt = false;
  std::string folder;
  // Why it came, when no placement of the assembly asks for it: "feature
  // 'Upright copy' of 'upright_FR' reads it".
  std::string because;
};

struct ImportedFailure { // a feature that does not build
  std::string part;
  std::string feature;
  uint64_t id = 0;
  std::string error;
};

struct ProjectImportReport {
  std::string path; // the project's root
  std::vector<ImportedDocument> documents;
  std::vector<ImportedFailure> failed;

  // An assembly's.
  std::string assembly; // its name here
  uint64_t assemblyId = 0;
  // What every name brought was given in front and behind; a variable's and
  // a table's as an identifier takes it.
  std::string prefix, suffix;
  std::string variablePrefix, variableSuffix;
  std::vector<std::string> variables, tables, routeTypes; // as named here
  // Route types that were here with the same content, now read by both.
  std::vector<std::string> sharedRouteTypes;
  // What the project holds that did not come, by kind, with its names.
  std::vector<std::pair<std::string, std::vector<std::string>>> leftBehind;
  // Generated parts whose component a part here already is: their copies
  // carry no generator stamp.
  std::vector<std::string> unclaimed;
  std::vector<std::string> warnings;
};

// What the open project holds, as a read needs to know it. Taken on the main
// thread; the landing takes it again and refuses when it has changed.
struct ImportTarget {
  struct Tab {
    uint64_t id = 0;
    std::string name;
    bool operator==(const Tab&) const = default;
  };
  std::string projectPath;
  bool dirty = false;
  uint64_t projectGeneration = 0;
  uint64_t nextId = 1;
  std::vector<Tab> tabs;
  std::vector<std::string> folders;
  std::vector<Parameter> parameters;
  std::vector<lookuptable::Table> tables;
  std::vector<route::RouteType> routeTypes;
  SymbolTable symbols;
  // Names an expression here reads and nothing here defines: a variable
  // brought under one would give it a value nobody chose.
  std::set<std::string> unresolved;
  // {namespace, key} of each generated part -> its tab's name.
  std::map<std::pair<std::string, std::string>, std::string> components;

  // Whether a read made against this still fits `now`.
  [[nodiscard]] bool SameAs(const ImportTarget& now) const;
};
[[nodiscard]] ImportTarget TakeImportTarget(AppState& state);

// A finished read: documents ready to move in.
struct ProjectImportRead {
  ImportTarget target;
  ProjectImportReport report;
  std::vector<PartSlot> slots;
  std::vector<std::string> folders; // new ones, in the source's order
  std::vector<Parameter> parameters;
  std::vector<lookuptable::Table> tables;
  std::vector<route::RouteType> routeTypes;
  uint64_t nextId = 1;
  // The project's scope as it will be, which the documents are evaluated in
  // until they land. On the heap: the documents point at it.
  struct Scope {
    SymbolTable symbols;
    std::vector<Parameter> parameters;
  };
  std::unique_ptr<Scope> scope;
  // An assembly's numbers moved when its expressions were evaluated (a file
  // edited by hand): the landing solves it.
  bool solve = false;
};

// Reads what `request` asks for. Any thread; touches no AppState.
[[nodiscard]] std::expected<ProjectImportRead, std::string>
ReadProjectImport(const ProjectImportRequest& request, ImportTarget target,
                  OpenProgress* progress = nullptr);

// Moves a finished read into the open project: one undo step, the tab in
// front stays in front. Refused, changing nothing, when the project's tabs,
// variables, tables or route types are no longer those it was read against.
[[nodiscard]] std::expected<ProjectImportReport, std::string>
LandProjectImport(AppState& state, ProjectImportRead&& read);

// ReadProjectImport and LandProjectImport, synchronously.
[[nodiscard]] std::expected<ProjectImportReport, std::string>
ImportFromProject(AppState& state, const ProjectImportRequest& request);

// Copies the parts named `names` (docs/modeling/README.md#importing-parts).
[[nodiscard]] std::expected<std::vector<ImportedDocument>, std::string>
ImportParts(AppState& state, const std::string& path,
            const std::vector<std::string>& names);

// The assemblies the project at `path` holds, in its order; from its index
// alone. A project of one part holds none.
[[nodiscard]] std::expected<std::vector<std::string>, std::string>
ListProjectAssemblies(const std::string& path);

// The documents one import brought, held by its undo entry
// (ProjectVarSnapshot::imported): the tabs are in the project, or here.
struct ImportedDocuments {
  std::vector<uint64_t> ids;
  std::vector<std::string> folders; // made by it
  std::vector<PartSlot> held;       // while undone
  bool here = true;                 // in the project
};
// What outside the import still uses what it brought ("occurrence 'Car A' in
// 'Scene'", ...), so undoing it would leave that dangling. Empty: nothing.
// `after` is the project's scope once it is undone.
[[nodiscard]] std::vector<std::string>
ImportStillUsedBy(AppState& state, const ImportedDocuments& documents,
                  const ProjectVarSnapshot& after);
// Takes the documents out of the project, or puts them back: undo and redo.
void MoveImported(AppState& state, ImportedDocuments& documents, bool here);

} // namespace ui
