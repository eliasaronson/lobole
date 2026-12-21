// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/Command.h"

#include "common/Logger.h"
#include "core/io/Serialization.h"

#include <algorithm>
#include <set>

namespace {
uint64_t g_actionClock = 0;
}
uint64_t NextActionStamp() { return ++g_actionClock; }
uint64_t LastActionStamp() { return g_actionClock; }

AddFeatureCommand::AddFeatureCommand(std::unique_ptr<Feature> feature)
    : m_feature(std::move(feature)) {
  m_description =
      "Add " + m_feature->TypeName() + " '" + m_feature->GetName() + "'";
}

std::string AddFeatureCommand::Description() const { return m_description; }

bool AddFeatureCommand::Execute(Document& doc) {
  m_index = doc.FeatureCount();
  doc.AddFeature(std::move(m_feature));
  return true;
}

void AddFeatureCommand::Undo(Document& doc) {
  m_feature = doc.RemoveFeature(m_index);
}

RemoveFeatureCommand::RemoveFeatureCommand(size_t index) : m_index(index) {}

std::string RemoveFeatureCommand::Description() const {
  return m_description.empty() ? "Remove feature" : m_description;
}

bool RemoveFeatureCommand::Execute(Document& doc) {
  m_removed = doc.RemoveFeature(m_index);
  if (!m_removed) {
    return false;
  }
  m_description =
      "Remove " + m_removed->TypeName() + " '" + m_removed->GetName() + "'";
  return true;
}

void RemoveFeatureCommand::Undo(Document& doc) {
  doc.InsertFeature(std::move(m_removed), m_index);
}

RemoveFeaturesCommand::RemoveFeaturesCommand(std::vector<size_t> indices)
    : m_indices(std::move(indices)) {}

std::string RemoveFeaturesCommand::Description() const {
  return m_description.empty() ? "Remove features" : m_description;
}

bool RemoveFeaturesCommand::Execute(Document& doc) {
  std::sort(m_indices.begin(), m_indices.end());
  m_indices.erase(std::unique(m_indices.begin(), m_indices.end()),
                  m_indices.end());
  if (m_indices.empty() || m_indices.back() >= doc.FeatureCount()) {
    return false;
  }
  m_removed.clear();
  m_removed.resize(m_indices.size());
  {
    Document::BulkEdit bulk(doc); // one Regenerate when the guard releases
    // Highest first, so the lower indices are still the ones we were given.
    for (size_t k = m_indices.size(); k-- > 0;) {
      m_removed[k] = doc.RemoveFeature(m_indices[k]);
    }
  }
  if (m_removed.size() == 1) {
    m_description = "Remove " + m_removed[0]->TypeName() + " '" +
                    m_removed[0]->GetName() + "'";
  } else {
    m_description = "Remove " + std::to_string(m_removed.size()) + " features";
  }
  return true;
}

void RemoveFeaturesCommand::Undo(Document& doc) {
  Document::BulkEdit bulk(doc);
  // Lowest first: each insert lands at its original index because everything
  // below it is already back.
  for (size_t k = 0; k < m_indices.size(); k++) {
    doc.InsertFeature(std::move(m_removed[k]), m_indices[k]);
  }
}

MoveFeatureCommand::MoveFeatureCommand(size_t from, size_t to)
    : m_from(from), m_to(to) {}

std::string MoveFeatureCommand::Description() const {
  return "Reorder feature";
}

bool MoveFeatureCommand::Execute(Document& doc) {
  m_broken.clear();
  if (m_from == m_to) {
    return false;
  }
  // Baseline: which features already carry an error, keyed by stable id (the
  // move shifts indices). A pre-existing error must not block reordering
  // features unrelated to it.
  std::set<uint64_t> preErrored;
  for (const auto& f : doc.GetFeatures()) {
    if (!f->GetError().empty()) {
      preErrored.insert(f->GetId());
    }
  }
  if (!doc.MoveFeature(m_from, m_to)) {
    return false;
  }
  // Trial-regen validity: any feature that was clean before but errors now
  // means the new order dangles a reference (e.g. an extrude ahead of the
  // sketch it consumes). Revert and reject, naming the first casualty.
  for (const auto& f : doc.GetFeatures()) {
    if (!f->GetError().empty() && !preErrored.contains(f->GetId())) {
      m_broken = f->GetName();
      doc.MoveFeature(m_to, m_from); // restore the original order
      return false;
    }
  }
  return true;
}

void MoveFeatureCommand::Undo(Document& doc) { doc.MoveFeature(m_to, m_from); }

ModifyFeatureCommand::ModifyFeatureCommand(size_t index, nlohmann::json before,
                                           nlohmann::json after)
    : m_index(index), m_before(std::move(before)), m_after(std::move(after)) {}

std::string ModifyFeatureCommand::Description() const {
  return "Edit " + m_after.value("type", "feature") + " '" +
         m_after.value("name", "") + "'";
}

bool ModifyFeatureCommand::Execute(Document& doc) {
  return doc.ReplaceFeature(m_index, DocumentIO::FeatureFromJson(m_after));
}

void ModifyFeatureCommand::Undo(Document& doc) {
  doc.ReplaceFeature(m_index, DocumentIO::FeatureFromJson(m_before));
}

SetVariableCommand::SetVariableCommand(std::string name, std::string expression,
                                       std::string comment)
    : m_name(std::move(name)), m_expression(std::move(expression)),
      m_comment(std::move(comment)) {}

std::string SetVariableCommand::Description() const {
  return "Set variable '" + m_name + "'";
}

bool SetVariableCommand::Execute(Document& doc) {
  if (const Parameter* prior = doc.FindParameter(m_name)) {
    m_existed = true;
    m_oldExpression = prior->expression;
    m_oldComment = prior->comment;
  } else {
    m_existed = false;
  }
  m_oldSketches = SolvedSketches::Before(doc);
  const bool ok = doc.SetParameter(m_name, m_expression, m_comment);
  if (!doc.InBulkEdit()) // else they move when the bulk edit regenerates
    m_oldSketches.Settle(doc);
  return ok;
}

void SetVariableCommand::Undo(Document& doc) {
  m_oldSketches.PutBack(doc, /*lastEdit=*/true);
  if (m_existed) {
    doc.SetParameter(m_name, m_oldExpression, m_oldComment);
  } else {
    doc.RemoveParameter(m_name);
  }
}

DeleteVariableCommand::DeleteVariableCommand(std::string name)
    : m_name(std::move(name)) {}

std::string DeleteVariableCommand::Description() const {
  return "Delete variable '" + m_name + "'";
}

bool DeleteVariableCommand::Execute(Document& doc) {
  const Parameter* prior = doc.FindParameter(m_name);
  if (prior == nullptr) {
    return false;
  }
  m_expression = prior->expression;
  m_comment = prior->comment;
  m_references.clear();
  return doc.RemoveParameter(m_name, &m_references);
}

void DeleteVariableCommand::Undo(Document& doc) {
  doc.SetParameter(m_name, m_expression, m_comment);
}

RenameVariableCommand::RenameVariableCommand(std::string oldName,
                                             std::string newName)
    : m_oldName(std::move(oldName)), m_newName(std::move(newName)) {}

std::string RenameVariableCommand::Description() const {
  return "Rename variable '" + m_oldName + "' to '" + m_newName + "'";
}

bool RenameVariableCommand::Execute(Document& doc) {
  return doc.RenameParameter(m_oldName, m_newName);
}

void RenameVariableCommand::Undo(Document& doc) {
  doc.RenameParameter(m_newName, m_oldName);
}

// ---- Tolerances -----------------------------------------------------------

SetToleranceCommand::SetToleranceCommand(Tolerance tolerance)
    : m_after(std::move(tolerance)) {}

std::string SetToleranceCommand::Description() const {
  if (m_after.printedPress)
    return "Set tolerance printed press";
  return m_after.isoClass.empty() ? "Set tolerance"
                                  : "Set tolerance " + m_after.isoClass;
}

bool SetToleranceCommand::Execute(Document& doc) {
  // By SUBJECT, matching what SetTolerance replaces. ToleranceFor would
  // answer about the face's SIZE, which for a distance edit is either nothing
  // (so undo would delete rather than restore) or an unrelated size tolerance
  // (so undo would restore that and leave the edit standing).
  if (const Tolerance* prev =
          doc.ToleranceForSubject(m_after.ref, m_after.ref2)) {
    m_before = *prev;
    m_hadBefore = true;
  }
  // Redo must land the same id the first Execute assigned, or anything
  // holding one is pointing at a tolerance that no longer exists.
  const Tolerance& stored = doc.SetTolerance(m_after);
  m_after.id = stored.id;
  return true;
}

void SetToleranceCommand::Undo(Document& doc) {
  if (m_hadBefore)
    doc.SetTolerance(m_before);
  else
    doc.RemoveTolerance(m_after.id);
}

SetSheetMetalRulesCommand::SetSheetMetalRulesCommand(
    std::optional<sheet::SheetMetalRules> rules)
    : m_after(std::move(rules)) {}

std::string SetSheetMetalRulesCommand::Description() const {
  if (!m_after)
    return "Clear sheet-metal rules";
  return "Set sheet metal " + m_after->gauge + " " + m_after->material;
}

bool SetSheetMetalRulesCommand::Execute(Document& doc) {
  m_before = doc.SheetMetal();
  doc.SetSheetMetal(m_after);
  return true;
}

void SetSheetMetalRulesCommand::Undo(Document& doc) {
  doc.SetSheetMetal(m_before);
}

SetPrintProcessCommand::SetPrintProcessCommand(
    std::optional<printfit::Process> process)
    : m_after(std::move(process)) {}

std::string SetPrintProcessCommand::Description() const {
  if (!m_after)
    return "Clear print process";
  return "Print in " + printfit::Label(*m_after);
}

bool SetPrintProcessCommand::Execute(Document& doc) {
  m_before = doc.PrintProcess();
  doc.SetPrintProcess(m_after);
  return true;
}

void SetPrintProcessCommand::Undo(Document& doc) {
  doc.SetPrintProcess(m_before);
}

SetUnitsCommand::SetUnitsCommand(units::System units) : m_after(units) {}

std::string SetUnitsCommand::Description() const {
  return std::string("Set units ") + units::ToString(m_after.length) + ", " +
         units::ToString(m_after.mass) + ", " + units::ToString(m_after.angle);
}

bool SetUnitsCommand::Execute(Document& doc) {
  m_before = doc.Units();
  if (m_before == m_after)
    return false;
  doc.SetUnits(m_after);
  return true;
}

void SetUnitsCommand::Undo(Document& doc) { doc.SetUnits(m_before); }

SetTubeRulesCommand::SetTubeRulesCommand(std::optional<tube::TubeRules> rules)
    : m_after(std::move(rules)) {}

std::string SetTubeRulesCommand::Description() const {
  if (!m_after)
    return "Clear tube rules";
  return "Set tube rules " + m_after->material;
}

bool SetTubeRulesCommand::Execute(Document& doc) {
  m_before = doc.Tube();
  if (!m_before && !m_after)
    return false;
  doc.SetTube(m_after);
  return true;
}

void SetTubeRulesCommand::Undo(Document& doc) { doc.SetTube(m_before); }

SetRollbackCommand::SetRollbackCommand(int index) : m_after(index) {}

std::string SetRollbackCommand::Description() const {
  return m_after < 0 ? "Roll to end"
                     : "Roll back to feature " + std::to_string(m_after + 1);
}

bool SetRollbackCommand::Execute(Document& doc) {
  m_before = doc.Rollback();
  doc.SetRollback(m_after);
  // SetRollback clamps "at or past the end" to the end: what it stored is
  // what redo restores.
  m_after = doc.Rollback();
  return m_after != m_before;
}

void SetRollbackCommand::Undo(Document& doc) { doc.SetRollback(m_before); }

SetHandNamesCommand::SetHandNamesCommand(Document::HandNames names)
    : m_after(std::move(names)) {}

std::string SetHandNamesCommand::Description() const {
  return "Set hand names";
}

bool SetHandNamesCommand::Execute(Document& doc) {
  m_before = doc.GetHandNames();
  if (m_before == m_after)
    return false;
  doc.SetHandNames(m_after);
  return true;
}

void SetHandNamesCommand::Undo(Document& doc) { doc.SetHandNames(m_before); }

SetPartSourceCommand::SetPartSourceCommand(partsource::Source source)
    : m_after(std::move(source)) {}

std::string SetPartSourceCommand::Description() const {
  switch (m_after.kind) {
  case partsource::Kind::Bought:
    return "Bought from " + m_after.vendor;
  case partsource::Kind::Made:
    return std::string("Made: ") + partsource::ProcessName(m_after.process);
  case partsource::Kind::Unsourced:
    break;
  }
  return "Clear source";
}

bool SetPartSourceCommand::Execute(Document& doc) {
  m_before = doc.PartSource();
  doc.SetPartSource(m_after);
  return true;
}

void SetPartSourceCommand::Undo(Document& doc) { doc.SetPartSource(m_before); }

SetPartMassCommand::SetPartMassCommand(PartMass mass)
    : m_after(std::move(mass)) {}

std::string SetPartMassCommand::Description() const {
  if (m_after.fromSource)
    return "Part mass from its source";
  if (m_after.massG)
    return "Part mass " + std::to_string(*m_after.massG) + " g";
  return "Clear part mass";
}

bool SetPartMassCommand::Execute(Document& doc) {
  m_before = doc.GetPartMass();
  doc.SetPartMass(m_after);
  return true;
}

void SetPartMassCommand::Undo(Document& doc) { doc.SetPartMass(m_before); }

SetPartReferenceCommand::SetPartReferenceCommand(bool reference)
    : m_after(reference) {}

std::string SetPartReferenceCommand::Description() const {
  return m_after ? "Mark as reference part" : "Unmark reference part";
}

bool SetPartReferenceCommand::Execute(Document& doc) {
  m_before = doc.IsReference();
  doc.SetReference(m_after);
  return true;
}

void SetPartReferenceCommand::Undo(Document& doc) {
  doc.SetReference(m_before);
}

SetPrintSettingsCommand::SetPrintSettingsCommand(
    printset::PartSettings settings)
    : m_after(std::move(settings)) {}

std::string SetPrintSettingsCommand::Description() const {
  return "Set print settings";
}

bool SetPrintSettingsCommand::Execute(Document& doc) {
  m_before = doc.PrintSettings();
  doc.SetPrintSettings(m_after);
  return true;
}

void SetPrintSettingsCommand::Undo(Document& doc) {
  doc.SetPrintSettings(m_before);
}

ClearToleranceCommand::ClearToleranceCommand(uint64_t toleranceId)
    : m_id(toleranceId) {}

std::string ClearToleranceCommand::Description() const {
  if (m_datum)
    return "Clear datum feature " + m_datum->letter;
  if (m_frame)
    return std::string("Clear ") + GeoSymbolToString(m_frame->fcf.symbol) +
           " tolerance";
  return "Clear tolerance";
}

bool ClearToleranceCommand::Execute(Document& doc) {
  if (const Tolerance* t = doc.FindTolerance(m_id)) {
    m_removed = *t;
    m_had = true;
    return doc.RemoveTolerance(m_id);
  }
  if (const DatumFeature* d = doc.FindDatumFeature(m_id)) {
    m_datum = *d;
    return doc.RemoveDatumFeature(m_id);
  }
  if (const GeometricTolerance* g = doc.FindGeometricTolerance(m_id)) {
    m_frame = *g;
    return doc.RemoveGeometricTolerance(m_id);
  }
  return false;
}

void ClearToleranceCommand::Undo(Document& doc) {
  if (m_had)
    doc.SetTolerance(m_removed);
  if (m_datum)
    doc.SetDatumFeature(*m_datum);
  if (m_frame)
    doc.SetGeometricTolerance(*m_frame);
}

SetDatumFeatureCommand::SetDatumFeatureCommand(DatumFeature datum)
    : m_after(std::move(datum)) {}

std::string SetDatumFeatureCommand::Description() const {
  return "Set datum feature " + m_after.letter;
}

bool SetDatumFeatureCommand::Execute(Document& doc) {
  const DatumFeature* prev = m_after.id != 0 ? doc.FindDatumFeature(m_after.id)
                                             : doc.DatumFeatureOn(m_after.ref);
  m_before.reset();
  if (prev != nullptr)
    m_before = *prev;
  m_after.id = doc.SetDatumFeature(m_after).id;
  return true;
}

void SetDatumFeatureCommand::Undo(Document& doc) {
  doc.RemoveDatumFeature(m_after.id);
  if (m_before)
    doc.SetDatumFeature(*m_before);
}

SetGeometricToleranceCommand::SetGeometricToleranceCommand(
    GeometricTolerance frame)
    : m_after(std::move(frame)) {}

std::string SetGeometricToleranceCommand::Description() const {
  return std::string("Set ") + GeoSymbolToString(m_after.fcf.symbol) +
         " tolerance";
}

bool SetGeometricToleranceCommand::Execute(Document& doc) {
  m_before.reset();
  if (m_after.id != 0)
    if (const GeometricTolerance* prev = doc.FindGeometricTolerance(m_after.id))
      m_before = *prev;
  m_after.id = doc.SetGeometricTolerance(m_after).id;
  return true;
}

void SetGeometricToleranceCommand::Undo(Document& doc) {
  doc.RemoveGeometricTolerance(m_after.id);
  if (m_before)
    doc.SetGeometricTolerance(*m_before);
}

// ---- Configurations -------------------------------------------------------

AddConfigurationCommand::AddConfigurationCommand(std::string name)
    : m_name(std::move(name)) {}

std::string AddConfigurationCommand::Description() const {
  return m_name.empty() ? "Add configuration"
                        : "Add configuration '" + m_name + "'";
}

bool AddConfigurationCommand::Execute(Document& doc) {
  if (m_id == 0) {
    Configuration& c = doc.AddConfiguration(m_name);
    m_id = c.id;
    m_name = c.name;
  } else {
    Configuration c;
    c.id = m_id;
    c.name = m_name;
    doc.RestoreConfiguration(std::move(c));
  }
  return true;
}

void AddConfigurationCommand::Undo(Document& doc) {
  doc.RemoveConfiguration(m_id);
}

RemoveConfigurationCommand::RemoveConfigurationCommand(uint64_t id)
    : m_id(id) {}

std::string RemoveConfigurationCommand::Description() const {
  return "Remove configuration";
}

bool RemoveConfigurationCommand::Execute(Document& doc) {
  const Configuration* c = doc.FindConfiguration(m_id);
  if (!c)
    return false;
  m_snapshot = DocumentIO::ConfigurationToJson(*c);
  m_activeBefore = doc.ActiveConfiguration();
  return doc.RemoveConfiguration(m_id); // may drop to base + regenerate
}

void RemoveConfigurationCommand::Undo(Document& doc) {
  doc.RestoreConfiguration(DocumentIO::ConfigurationFromJson(m_snapshot));
  doc.SetActiveConfiguration(m_activeBefore); // restores selection + regen
}

ModifyConfigurationCommand::ModifyConfigurationCommand(std::string description,
                                                       nlohmann::json before,
                                                       nlohmann::json after)
    : m_description(std::move(description)), m_before(std::move(before)),
      m_after(std::move(after)) {}

std::string ModifyConfigurationCommand::Description() const {
  return m_description;
}

bool ModifyConfigurationCommand::Execute(Document& doc) {
  return doc.ReplaceConfiguration(DocumentIO::ConfigurationFromJson(m_after));
}

void ModifyConfigurationCommand::Undo(Document& doc) {
  doc.ReplaceConfiguration(DocumentIO::ConfigurationFromJson(m_before));
}

SetActiveConfigurationCommand::SetActiveConfigurationCommand(uint64_t id)
    : m_id(id) {}

std::string SetActiveConfigurationCommand::Description() const {
  return "Set active configuration";
}

bool SetActiveConfigurationCommand::Execute(Document& doc) {
  m_before = doc.ActiveConfiguration();
  return doc.SetActiveConfiguration(m_id);
}

void SetActiveConfigurationCommand::Undo(Document& doc) {
  doc.SetActiveConfiguration(m_before);
}

// Every edit, undo and redo is one line in the log, BEFORE it runs: the log
// is the session's activity journal, and a crash report's session.log is how
// its last steps are known (docs/architecture.md#crashes-and-stalls).
bool CommandStack::Execute(std::unique_ptr<Command> command, Document& doc) {
  LOG_INFO("edit: {}", command->Description());
  const uint64_t serialBefore = doc.PendingSerial();
  if (!command->Execute(doc)) {
    return false;
  }
  doc.MarkEdited(); // Document::SaveStamp: every step is an unsaved change
  command->SetStamp(NextActionStamp());
  // The heavy build its regeneration stopped at, if it asked for a new one.
  if (doc.PendingBuild() != nullptr && doc.PendingSerial() != serialBefore)
    command->SetCausedBuild(doc.PendingSerial());
  m_undo.push_back(std::move(command));
  ClearRedo();
  return true;
}

void CommandStack::PushApplied(std::unique_ptr<Command> command) {
  LOG_INFO("edit: {}", command->Description());
  command->SetStamp(NextActionStamp());
  m_undo.push_back(std::move(command));
  ClearRedo();
}

void CommandStack::Undo(Document& doc) {
  if (m_undo.empty()) {
    return;
  }
  LOG_INFO("undo: {}", m_undo.back()->Description());
  m_undo.back()->Undo(doc);
  doc.MarkEdited();
  m_redo.push_back(std::move(m_undo.back()));
  m_undo.pop_back();
}

void CommandStack::Redo(Document& doc) {
  if (m_redo.empty()) {
    return;
  }
  LOG_INFO("redo: {}", m_redo.back()->Description());
  m_redo.back()->Execute(doc);
  doc.MarkEdited();
  m_undo.push_back(std::move(m_redo.back()));
  m_redo.pop_back();
}

void CommandStack::ClearRedo() {
  if (m_redoHold.expired()) {
    m_clearedRedo.clear();
  } else {
    for (auto& command : m_redo)
      m_clearedRedo.push_back(std::move(command));
  }
  m_redo.clear();
}

CommandStack::RedoMark CommandStack::MarkRedo() const {
  RedoMark mark;
  mark.redo.reserve(m_redo.size());
  for (const auto& command : m_redo)
    mark.redo.push_back(command.get());
  mark.hold = m_redoHold.lock();
  if (!mark.hold) {
    m_clearedRedo.clear();
    mark.hold = std::make_shared<int>(0);
    m_redoHold = mark.hold;
  }
  return mark;
}

bool CommandStack::RestoreRedo(const RedoMark& mark) {
  // Where each entry the mark saw is now: still on redo, or cleared aside.
  const auto find = [](std::vector<std::unique_ptr<Command>>& in,
                       const Command* c) {
    return std::find_if(in.begin(), in.end(),
                        [c](const auto& p) { return p.get() == c; });
  };
  for (const Command* c : mark.redo)
    if (find(m_redo, c) == m_redo.end() &&
        find(m_clearedRedo, c) == m_clearedRedo.end())
      return false;
  std::vector<std::unique_ptr<Command>> redo;
  redo.reserve(mark.redo.size());
  for (const Command* c : mark.redo) {
    auto it = find(m_redo, c);
    if (it != m_redo.end()) {
      redo.push_back(std::move(*it));
      m_redo.erase(it);
    } else {
      it = find(m_clearedRedo, c);
      redo.push_back(std::move(*it));
      m_clearedRedo.erase(it);
    }
  }
  m_redo = std::move(redo);
  return true;
}

std::string CommandStack::UndoDescription() const {
  return m_undo.empty() ? std::string() : m_undo.back()->Description();
}

std::string CommandStack::RedoDescription() const {
  return m_redo.empty() ? std::string() : m_redo.back()->Description();
}

size_t HeapBytes(const nlohmann::json& j) {
  constexpr size_t kMapNode = 48; // what a std::map keeps beside each entry
  size_t n = sizeof(j);
  if (j.is_object())
    for (const auto& [key, value] : j.items())
      n += kMapNode + sizeof(std::string) + key.size() + HeapBytes(value);
  else if (j.is_array())
    for (const auto& value : j)
      n += HeapBytes(value);
  else if (j.is_string())
    n += sizeof(std::string) + j.get_ref<const std::string&>().size();
  return n;
}

size_t HeapBytes(const Feature* feature) {
  return feature != nullptr ? HeapBytes(DocumentIO::FeatureToJson(*feature))
                            : 0;
}

size_t HeapBytes(const std::vector<Body>& bodies) {
  constexpr size_t kFaceBytes = 4096;
  size_t n = 0;
  for (const Body& b : bodies)
    n += sizeof(Body) + b.elementMap.names.size() * kFaceBytes;
  return n;
}

size_t AddFeatureCommand::HeldBytes() const {
  return HeapBytes(m_feature.get());
}
size_t RemoveFeatureCommand::HeldBytes() const {
  return HeapBytes(m_removed.get());
}
size_t RemoveFeaturesCommand::HeldBytes() const {
  size_t n = 0;
  for (const auto& f : m_removed)
    n += HeapBytes(f.get());
  return n;
}
size_t ModifyFeatureCommand::HeldBytes() const {
  return HeapBytes(m_before) + HeapBytes(m_after);
}
size_t RemoveConfigurationCommand::HeldBytes() const {
  return HeapBytes(m_snapshot);
}
size_t ModifyConfigurationCommand::HeldBytes() const {
  return HeapBytes(m_before) + HeapBytes(m_after);
}
size_t CompositeCommand::HeldBytes() const {
  size_t n = 0;
  for (const auto& part : m_parts)
    n += sizeof(Command) + part->HeldBytes();
  return n;
}

void CommandStack::DropOldest(size_t n) {
  m_undo.erase(m_undo.begin(),
               m_undo.begin() +
                   static_cast<std::ptrdiff_t>(std::min(n, m_undo.size())));
}

// --- CompositeCommand --------------------------------------------------------

CompositeCommand::CompositeCommand(std::vector<std::unique_ptr<Command>> parts,
                                   std::string description)
    : m_parts(std::move(parts)), m_description(std::move(description)) {}

bool CompositeCommand::Execute(Document& doc) {
  // Redo: forward order, inside ONE bulk edit so the document regenerates
  // once — the same shape the batch had when it ran.
  Document::BulkEdit bulk(doc);
  bool ok = true;
  for (auto& part : m_parts)
    ok = part->Execute(doc) && ok;
  return ok;
}

void CompositeCommand::Undo(Document& doc) {
  Document::BulkEdit bulk(doc);
  for (auto it = m_parts.rbegin(); it != m_parts.rend(); ++it)
    (*it)->Undo(doc);
}

void CommandStack::CoalesceSince(size_t depth, const std::string& description) {
  if (depth >= m_undo.size() || m_undo.size() - depth < 2)
    return;
  std::vector<std::unique_ptr<Command>> parts;
  parts.reserve(m_undo.size() - depth);
  for (size_t i = depth; i < m_undo.size(); i++)
    parts.push_back(std::move(m_undo[i]));
  m_undo.resize(depth);
  uint64_t caused = 0;
  for (const auto& p : parts)
    caused = std::max(caused, p->CausedBuild());
  auto composite =
      std::make_unique<CompositeCommand>(std::move(parts), description);
  composite->SetStamp(NextActionStamp());
  composite->SetCausedBuild(caused);
  m_undo.push_back(std::move(composite));
}

void CommandStack::NoteCausedBuild(const Document& doc, uint64_t serialBefore) {
  if (!m_undo.empty() && doc.PendingBuild() != nullptr &&
      doc.PendingSerial() != serialBefore)
    m_undo.back()->SetCausedBuild(doc.PendingSerial());
}

size_t CommandStack::RollbackSince(size_t depth, Document& doc) {
  size_t undone = 0;
  if (depth >= m_undo.size())
    return undone;
  LOG_INFO("undo: {} edit(s) rolled back", m_undo.size() - depth);
  {
    // One regeneration for the whole unwind, not one per command.
    Document::BulkEdit bulk(doc);
    while (m_undo.size() > depth) {
      m_undo.back()->Undo(doc);
      m_undo.pop_back();
      undone++;
    }
  }
  doc.MarkEdited();
  return undone;
}

void CommandStack::ShiftFeatureIndices(size_t at, int delta) {
  for (auto& c : m_undo)
    c->ShiftFeatureIndices(at, delta);
  for (auto& c : m_redo)
    c->ShiftFeatureIndices(at, delta);
  for (auto& c : m_clearedRedo)
    c->ShiftFeatureIndices(at, delta);
}
