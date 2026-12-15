// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/AssemblyPartEdit.h"

#include "core/Document.h"
#include "core/Feature.h"
#include "core/features/BearingFeature.h"
#include "core/features/FastenerFeature.h"
#include "core/features/HoseClampFeature.h"
#include "core/features/RetainingRingFeature.h"
#include "core/features/SphericalFeatures.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h" // UndoAssembly
#include "ui/DerivedActions.h"  // RefreshLinks

namespace ui {

namespace {

class PreparedAddFeatureCommand : public Command {
public:
  PreparedAddFeatureCommand(std::unique_ptr<Feature> feature,
                            std::function<void(Feature&)> prepare)
      : m_feature(std::move(feature)), m_prepare(std::move(prepare)) {}

  std::string Description() const override { return m_desc; }

  bool Execute(Document& doc) override {
    if (!m_prepared && m_prepare) {
      m_prepare(*m_feature);
      m_prepared = true;
    }
    m_desc = "Add " + m_feature->TypeName();
    m_index = doc.FeatureCount();
    doc.AddFeature(std::move(m_feature));
    return true;
  }

  void Undo(Document& doc) override { m_feature = doc.RemoveFeature(m_index); }

  void ShiftFeatureIndices(size_t at, int delta) override {
    ShiftIndex(m_index, at, delta);
  }

private:
  std::unique_ptr<Feature> m_feature;
  std::function<void(Feature&)> m_prepare;
  bool m_prepared = false;
  std::string m_desc;
  size_t m_index = 0;
};

} // namespace

CommandStack* CommandsOfPart(AppState& state, Document& part) {
  if (state.document.get() == &part)
    return state.commands.get();
  for (PartSlot& slot : state.parts)
    if (slot.doc.get() == &part) {
      if (!slot.commands)
        slot.commands = std::make_unique<CommandStack>();
      return slot.commands.get();
    }
  return nullptr;
}

bool ExecuteFeatureBatch(AppState& state, Document& doc,
                         std::vector<BatchFeature> features,
                         const std::string& label, std::string& why) {
  CommandStack* cmds = CommandsOfPart(state, doc);
  if (cmds == nullptr) {
    why = "that part has no undo history";
    return false;
  }
  const size_t beforeCount = doc.FeatureCount();
  std::vector<std::unique_ptr<Command>> steps;
  steps.reserve(features.size());
  for (auto& item : features)
    steps.push_back(std::make_unique<PreparedAddFeatureCommand>(
        std::move(item.feature), std::move(item.prepare)));
  auto composite = std::make_unique<CompositeCommand>(std::move(steps), label);
  if (!cmds->Execute(std::move(composite), doc)) {
    why = "could not add features to part";
    return false;
  }
  if (!doc.Regenerate()) {
    // Roll back on regen error.
    (void)cmds->Undo(doc);
    why = "hole regeneration failed";
    return false;
  }
  for (size_t i = beforeCount; i < doc.FeatureCount(); i++) {
    const Feature* f = doc.GetFeature(i);
    if (f != nullptr && !f->GetError().empty()) {
      why = f->GetError();
      (void)cmds->Undo(doc);
      return false;
    }
  }
  return true;
}

AssemblyPartEdit::AssemblyPartEdit(AppState& state)
    : m_state(state), m_asmUndo(state.assemblyHistory.undo.size()),
      m_asmRedo(state.assemblyHistory.redo),
      m_asmRedoStamps(state.assemblyHistory.redoStamps) {}

// Before the first command on `doc`: where its stack stands.
void AssemblyPartEdit::Touch(Document& doc) {
  for (const Part& p : m_parts)
    if (p.doc == &doc)
      return;
  CommandStack* cs = CommandsOfPart(m_state, doc);
  if (cs == nullptr)
    return;
  uint64_t slotId = 0;
  for (size_t i = 0; i < m_state.parts.size(); i++)
    if (m_state.parts[i].doc.get() == &doc ||
        (static_cast<int>(i) == m_state.activePart &&
         m_state.document.get() == &doc))
      slotId = m_state.parts[i].id;
  m_parts.push_back({slotId, &doc, cs, cs->UndoDepth(), cs->MarkRedo()});
}

void AssemblyPartEdit::Abandon() {
  auto& h = m_state.assemblyHistory;
  while (h.undo.size() > m_asmUndo && UndoAssembly(m_state)) {
  }
  h.redo = m_asmRedo;
  h.redoStamps = m_asmRedoStamps;
  bool any = false;
  for (auto it = m_parts.rbegin(); it != m_parts.rend(); ++it) {
    if (it->cs->RollbackSince(it->depth, *it->doc) > 0) {
      it->doc->Regenerate();
      any = true;
    }
    if (it->cs->UndoDepth() == it->depth)
      (void)it->cs->RestoreRedo(it->redo);
  }
  if (any)
    RefreshLinks(m_state, /*notice=*/false, /*follow=*/true);
  m_parts.clear();
}

void AssemblyPartEdit::Commit(const std::string& label) {
  auto& h = m_state.assemblyHistory;
  std::vector<std::pair<uint64_t, uint64_t>> steps;
  // The assembly's steps since the mark become one: the state before the
  // first, stamped as the last, carrying every part edit linked to any.
  if (h.undo.size() > m_asmUndo) {
    for (size_t i = m_asmUndo; i < h.undoStamps.size(); i++)
      if (auto it = h.partSteps.find(h.undoStamps[i]);
          it != h.partSteps.end()) {
        steps.insert(steps.end(), it->second.begin(), it->second.end());
        h.partSteps.erase(it);
      }
    const uint64_t last = h.undoStamps.back();
    h.undo.resize(m_asmUndo + 1);
    h.undoStamps.resize(m_asmUndo + 1);
    h.undoStamps.back() = last;
  }
  for (const Part& p : m_parts) {
    if (p.cs->UndoDepth() <= p.depth)
      continue;
    p.cs->CoalesceSince(p.depth, label);
    steps.emplace_back(p.slotId, p.cs->TopUndoStamp());
  }
  if (h.undo.size() > m_asmUndo && !steps.empty())
    h.partSteps[h.undoStamps.back()] = std::move(steps);
  m_parts.clear();
}

std::string UncuttablePartReason(const Document* doc,
                                 const std::string& displayName,
                                 const std::string& verb,
                                 const std::string& gerund) {
  if (doc == nullptr)
    return displayName + " has no loaded part";
  if (SoleFastenerOf(doc) != nullptr || SoleBearingOf(doc) != nullptr ||
      SoleSphericalBearingOf(doc) != nullptr || SoleRodEndOf(doc) != nullptr ||
      SoleInnerRingOf(doc) != nullptr || SoleRetainingRingOf(doc) != nullptr ||
      SoleHoseClampOf(doc) != nullptr)
    return displayName + " is a standard part and cannot be " + verb;
  if (doc->RouteOwnerOf().IsSet())
    return displayName + " is a route part and cannot be " + verb;
  if (doc->SpringOwnerOf().IsSet())
    return displayName + " is a spring's part and cannot be " + verb;
  if (doc->PartSource().kind == partsource::Kind::Bought) {
    const partsource::Source& src = doc->PartSource();
    std::string detail;
    if (!src.vendor.empty() || !src.partNumber.empty())
      detail = " (" + src.vendor +
               (!src.vendor.empty() && !src.partNumber.empty() ? " " : "") +
               src.partNumber + ")";
    return displayName + " is a bought part" + detail + " and cannot be " +
           verb;
  }
  for (const Body& b : doc->GetBodies())
    if (!b.reference && b.IsMesh())
      return MeshBodyRefusal(b, gerund + " " + displayName);
  return {};
}

std::string NonDrillableReason(const Document* doc,
                               const std::string& displayName) {
  return UncuttablePartReason(doc, displayName, "drilled", "drilling");
}

} // namespace ui
