// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"
#include "remote/results/CommonResults.h"

// What the feature-template RPCs answer (src/remote/RemoteTemplates.cpp,
// docs/modeling/templates.md). Result structs and their field lists only:
// tools/rpc_results_scan.py reads this file.
namespace remote {

// A template's parameter: its kind (length, angle, count, string,
// reference) and the example it was saved with -- a number (mm, degrees),
// a string, or a reference in the `on` form, as saved or imported.
struct TemplateParam {
  std::string name;
  std::string kind;
  remote::AnyValue example;
  std::optional<std::string> comment;
  std::optional<std::vector<std::string>> choices;
};
LOBOLE_RESULT(TemplateParam, name, kind, example, comment, choices)

// A feature the template holds, by its template-local id.
struct TemplateFeatureRow {
  uint64_t id;
  std::string type;
  std::string name;
};
LOBOLE_RESULT(TemplateFeatureRow, id, type, name)

struct TemplateSummary {
  std::vector<TemplateFeatureRow> features;
  std::string name;
  std::vector<TemplateParam> parameters;
  uint64_t revision;
  std::optional<std::string> comment;
};
LOBOLE_RESULT(TemplateSummary, features, name, parameters, revision, comment)

// A Template instance in the project, and whether the library's template
// is still the one it expands (null when that cannot be said).
struct TemplateInstanceRow {
  uint64_t feature_id;
  std::string name;
  std::string part;
  uint64_t part_id;
  uint64_t revision;
  remote::Nullable<bool> template_changed;
};
LOBOLE_RESULT(TemplateInstanceRow, feature_id, name, part, part_id, revision,
              template_changed)

// --- save_template -----------------------------------------------------------

// A literal Save as template offers to make a parameter.
struct TemplateCandidate {
  uint64_t feature_id;
  std::string feature;
  std::string path;
  std::string label;
  std::string kind;
  double value;
  std::string suggested;
};
LOBOLE_RESULT(TemplateCandidate, feature_id, feature, path, label, kind, value,
              suggested)

struct TemplateSuggestions {
  std::vector<TemplateCandidate> literals;
  std::vector<std::string> references;
  std::vector<std::string> variables;
};
LOBOLE_RESULT(TemplateSuggestions, literals, references, variables)

// A dry run answers the suggestions and the template it would save (or the
// `error` saving would meet); a save, the template and the instances it
// marked changed.
struct SaveTemplateAnswer {
  std::optional<TemplateSuggestions> suggestions;
  std::optional<TemplateSummary> template_;
  std::optional<std::vector<TemplateInstanceRow>> instances_marked;
  std::optional<std::string> error;
};
LOBOLE_RESULT(SaveTemplateAnswer, suggestions, template_, instances_marked,
              error)

// --- list_templates ----------------------------------------------------------

// Where a String or Reference parameter lands: a JSON pointer into the
// template-local feature's JSON.
struct TemplateBinding {
  uint64_t feature;
  std::string path;
  std::string param;
};
LOBOLE_RESULT(TemplateBinding, feature, path, param)

// The saved JSON (tmpl::ToJson): the features as the document writes them,
// with local ids and null where a binding puts its value.
struct TemplateDefinition {
  std::string name;
  uint64_t revision;
  std::optional<std::string> comment;
  std::vector<TemplateParam> parameters;
  std::vector<remote::FreeObject> features;
  std::vector<TemplateBinding> bindings;
};
LOBOLE_RESULT(TemplateDefinition, name, revision, comment, parameters, features,
              bindings)

struct TemplateListRow {
  std::vector<TemplateFeatureRow> features;
  std::vector<TemplateInstanceRow> instances;
  std::string name;
  std::vector<TemplateParam> parameters;
  uint64_t revision;
  std::optional<std::string> comment;
  std::optional<TemplateDefinition> definition;
};
LOBOLE_RESULT(TemplateListRow, features, instances, name, parameters, revision,
              comment, definition)

struct TemplateList {
  std::vector<TemplateListRow> templates;
};
LOBOLE_RESULT(TemplateList, templates)

// --- update_template_instances, unlink_template -----------------------------

// The instances moved to the library's revision.
struct TemplatesUpdated : PartEdit {
  std::vector<uint64_t> updated;
};
LOBOLE_RESULT_EXTENDS(TemplatesUpdated, PartEdit, updated)

// The plain features an instance became, with the ids it had.
struct TemplateUnlinked : PartEdit {
  std::vector<uint64_t> features;
};
LOBOLE_RESULT_EXTENDS(TemplateUnlinked, PartEdit, features)

// --- export_templates, import_templates
// ---------------------------------------

struct TemplatesExported {
  std::string path;
  std::vector<std::string> templates;
};
LOBOLE_RESULT(TemplatesExported, path, templates)

struct TemplatesImported {
  std::vector<std::string> imported;
};
LOBOLE_RESULT(TemplatesImported, imported)

} // namespace remote
