// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/Document.h"
#include "core/SolvedSketches.h"

#include <nlohmann/json.hpp>

#include <memory>
#include <string>
#include <vector>

// A process-wide monotonic "action clock". Every user-visible undoable action
// draws a stamp from it — feature commands (below), plus the snapshot-based
// project-variable / assembly / drawing histories in AppState. Comparing the
// top-of-stack stamps lets the global Undo route to whichever source the user
// most recently touched, without merging their separate stacks (Phase V).
uint64_t NextActionStamp();
// The last one drawn.
uint64_t LastActionStamp();

// A reversible edit of the Document. Every model modification — from the
// GUI, scripts, or an AI assistant — goes through a Command so that undo,
// history, and replay all see the same stream of edits.
class Command {
public:
  virtual ~Command() = default;

  virtual std::string Description() const = 0;
  virtual bool Execute(Document& doc) = 0;
  virtual void Undo(Document& doc) = 0;

  // Action-clock stamp (see NextActionStamp), assigned when the command is
  // pushed onto a CommandStack; travels with the command through undo/redo.
  uint64_t Stamp() const { return m_stamp; }
  void SetStamp(uint64_t stamp) { m_stamp = stamp; }

  // The heavy-feature build this edit asked for (Document::PendingSerial at
  // its execution, 0 for none): a cancel of that build rolls this edit back
  // while it is still the top of its stack
  // (docs/ui/long-operations.md#heavy-features).
  uint64_t CausedBuild() const { return m_causedBuild; }
  void SetCausedBuild(uint64_t serial) { m_causedBuild = serial; }

  // About how much memory it holds beyond itself: a feature taken out of the
  // document, an edit's before and after. 0 for the few numbers of most
  // (docs/ui/README.md#how-far-undo-goes).
  virtual size_t HeldBytes() const { return 0; }

  // A feature was put into the document at index `at` (`delta` +1), or the
  // one there taken out (-1), by something that is not on this stack: an
  // assembly's write of a part's Opening feature
  // (docs/assemblies/routing.md#the-opening-feature). A command that names
  // features by index moves every index past it, so its undo and redo still
  // name the features they meant, as though that one had always been there.
  virtual void ShiftFeatureIndices(size_t at, int delta) {
    (void)at;
    (void)delta;
  }
  // The rule every index follows under ShiftFeatureIndices.
  static void ShiftIndex(size_t& index, size_t at, int delta) {
    if (delta > 0 && index >= at)
      index += static_cast<size_t>(delta);
    else if (delta < 0 && index > at)
      index -= static_cast<size_t>(-delta);
  }

private:
  uint64_t m_stamp = 0;
  uint64_t m_causedBuild = 0;
};

// About what a JSON value, or a feature no document holds, takes on the heap.
size_t HeapBytes(const nlohmann::json& j);
size_t HeapBytes(const Feature* feature);
// Bodies nothing else holds: B-Reps, a few kB a face with the edges and
// curves round it.
size_t HeapBytes(const std::vector<Body>& bodies);

class AddFeatureCommand : public Command {
public:
  explicit AddFeatureCommand(std::unique_ptr<Feature> feature);

  std::string Description() const override;
  bool Execute(Document& doc) override;
  void Undo(Document& doc) override;
  size_t HeldBytes() const override;
  void ShiftFeatureIndices(size_t at, int delta) override {
    ShiftIndex(m_index, at, delta);
  }

private:
  // Held here while not applied; moved into the document on Execute and
  // reclaimed on Undo.
  std::unique_ptr<Feature> m_feature;
  std::string m_description;
  size_t m_index = 0;
};

class RemoveFeatureCommand : public Command {
public:
  explicit RemoveFeatureCommand(size_t index);

  std::string Description() const override;
  bool Execute(Document& doc) override;
  void Undo(Document& doc) override;
  size_t HeldBytes() const override;
  void ShiftFeatureIndices(size_t at, int delta) override {
    ShiftIndex(m_index, at, delta);
  }

private:
  size_t m_index;
  std::unique_ptr<Feature> m_removed;
  std::string m_description;
};

// Removes SEVERAL features as one undo step (a multi-selection's Delete).
// Indices are taken in any order and removed highest-first inside a BulkEdit,
// so the document regenerates once for the batch rather than once per
// feature. Refuses (removes nothing) if any index is out of range: a partial
// delete that undoes as a whole would restore features that were never
// removed. Undo reinserts each feature at its original index, lowest-first.
class RemoveFeaturesCommand : public Command {
public:
  explicit RemoveFeaturesCommand(std::vector<size_t> indices);

  std::string Description() const override;
  bool Execute(Document& doc) override;
  void Undo(Document& doc) override;
  size_t HeldBytes() const override;
  void ShiftFeatureIndices(size_t at, int delta) override {
    for (size_t& i : m_indices)
      ShiftIndex(i, at, delta);
  }

private:
  std::vector<size_t> m_indices; // sorted ascending after Execute
  std::vector<std::unique_ptr<Feature>> m_removed; // parallel to m_indices
  std::string m_description;
};

// Reorders one feature (drag in the feature tree). Execute performs the move
// and regenerates; if the new order dangles a reference — some feature that was
// error-free now fails to regenerate — it reverts and returns false, naming the
// broken feature through BrokenFeature() so the UI can explain the refusal.
// Undo moves the feature back to its original position.
class MoveFeatureCommand : public Command {
public:
  MoveFeatureCommand(size_t from, size_t to);

  std::string Description() const override;
  bool Execute(Document& doc) override;
  void Undo(Document& doc) override;
  void ShiftFeatureIndices(size_t at, int delta) override {
    ShiftIndex(m_from, at, delta);
    ShiftIndex(m_to, at, delta);
  }

  // After a rejected Execute: the name of the feature the move would break
  // (empty when the move succeeded, or failed for a non-dependency reason).
  const std::string& BrokenFeature() const { return m_broken; }

private:
  size_t m_from, m_to;
  std::string m_broken;
};

// Parameter edit of one feature, snapshotted as JSON before/after. Execute
// rebuilds the feature from the "after" snapshot, so it is idempotent: the
// UI can mutate the feature live during a drag and still push this command
// normally on release (the redundant execute is a no-op state-wise).
class ModifyFeatureCommand : public Command {
public:
  ModifyFeatureCommand(size_t index, nlohmann::json before,
                       nlohmann::json after);

  std::string Description() const override;
  bool Execute(Document& doc) override;
  void Undo(Document& doc) override;
  size_t HeldBytes() const override;
  void ShiftFeatureIndices(size_t at, int delta) override {
    ShiftIndex(m_index, at, delta);
  }

private:
  size_t m_index;
  nlohmann::json m_before, m_after;
};

// Adds a parameter or redefines an existing one. Undo restores the previous
// definition, or removes the parameter if it was newly added.
class SetVariableCommand : public Command {
public:
  SetVariableCommand(std::string name, std::string expression,
                     std::string comment = "");

  std::string Description() const override;
  bool Execute(Document& doc) override;
  void Undo(Document& doc) override;
  size_t HeldBytes() const override { return m_oldSketches.HeldBytes(); }

private:
  std::string m_name, m_expression, m_comment;
  // Prior definition, captured on Execute for Undo.
  bool m_existed = false;
  std::string m_oldExpression, m_oldComment;
  SolvedSketches m_oldSketches; // where the ones it moved stood
};

// Deletes a parameter. Fails (see References()) if any expression still
// references it, so references never dangle silently. Undo re-adds the
// parameter at the end of the table (original position is not preserved).
class DeleteVariableCommand : public Command {
public:
  explicit DeleteVariableCommand(std::string name);

  std::string Description() const override;
  bool Execute(Document& doc) override;
  void Undo(Document& doc) override;

  // After a failed Execute: the parameters/features that blocked deletion.
  const std::vector<std::string>& References() const { return m_references; }

private:
  std::string m_name;
  std::string m_expression, m_comment; // captured for Undo
  std::vector<std::string> m_references;
};

// Renames a parameter and rewrites every referencing expression.
class RenameVariableCommand : public Command {
public:
  RenameVariableCommand(std::string oldName, std::string newName);

  std::string Description() const override;
  bool Execute(Document& doc) override;
  void Undo(Document& doc) override;

private:
  std::string m_oldName, m_newName;
};

// ---- Tolerances (docs/tolerances/README.md) ---------------------------------

// Sets or replaces the tolerance on one element. Upsert, because a face
// cannot be two sizes at once: Undo restores whatever was on that element
// before, INCLUDING nothing.
class SetToleranceCommand : public Command {
public:
  explicit SetToleranceCommand(Tolerance tolerance);

  std::string Description() const override;
  bool Execute(Document& doc) override;
  void Undo(Document& doc) override;

  uint64_t ToleranceId() const { return m_after.id; }

private:
  Tolerance m_after;
  Tolerance m_before;
  bool m_hadBefore = false;
};

// Clears a tolerance, a datum feature or a geometric tolerance by its id
// (one id counter: one id names one of them), snapshotting it for Undo
// (which restores it with its original id, so references survive
// undo/redo). The caller checks Document::CheckRemoveGdt first.
class ClearToleranceCommand : public Command {
public:
  explicit ClearToleranceCommand(uint64_t toleranceId);

  std::string Description() const override;
  bool Execute(Document& doc) override;
  void Undo(Document& doc) override;

private:
  uint64_t m_id;
  Tolerance m_removed;
  bool m_had = false;
  std::optional<DatumFeature> m_datum;
  std::optional<GeometricTolerance> m_frame;
};

// Sets a datum feature (docs/tolerances/README.md#geometric-tolerances):
// adds one, or replaces the one with its id or on its face, snapshotting
// what it replaced. Redo lands the id the first Execute assigned. The
// caller checks Document::CheckDatumFeature first.
class SetDatumFeatureCommand : public Command {
public:
  explicit SetDatumFeatureCommand(DatumFeature datum);

  std::string Description() const override;
  bool Execute(Document& doc) override;
  void Undo(Document& doc) override;

  uint64_t DatumId() const { return m_after.id; }

private:
  DatumFeature m_after;
  std::optional<DatumFeature> m_before;
};

// Sets a geometric tolerance: adds one, or replaces the one with its id.
// The caller checks Document::CheckGeometricTolerance first.
class SetGeometricToleranceCommand : public Command {
public:
  explicit SetGeometricToleranceCommand(GeometricTolerance frame);

  std::string Description() const override;
  bool Execute(Document& doc) override;
  void Undo(Document& doc) override;

  uint64_t FrameId() const { return m_after.id; }

private:
  GeometricTolerance m_after;
  std::optional<GeometricTolerance> m_before;
};

// ---- Sheet metal (docs/sheetmetal/README.md) --------------------------------

// Sets (or clears, with nullopt) the document's sheet-metal rules. One
// command for the whole object rather than one per field: the gauge, the
// radius and the K are read together by every flange, so a half-applied edit
// is a part briefly made of a thickness nobody chose. Geometry-bearing —
// unlike a tolerance this DOES rebuild, which is why Execute regenerates.
class SetSheetMetalRulesCommand : public Command {
public:
  explicit SetSheetMetalRulesCommand(
      std::optional<sheet::SheetMetalRules> rules);

  std::string Description() const override;
  bool Execute(Document& doc) override;
  void Undo(Document& doc) override;

private:
  std::optional<sheet::SheetMetalRules> m_after;
  std::optional<sheet::SheetMetalRules> m_before;
};

// Sets (or clears, with nullopt) how the part is printed
// (docs/tolerances/README.md#printed-parts). It drives the geometry of the
// holes modelled from it -- a clearance fit's allowance, a printed
// teardrop -- and rebuilds those (Document::SetPrintProcess); otherwise it
// changes what the fit checks report.
class SetPrintProcessCommand : public Command {
public:
  explicit SetPrintProcessCommand(std::optional<printfit::Process> process);

  std::string Description() const override;
  bool Execute(Document& doc) override;
  void Undo(Document& doc) override;

private:
  std::optional<printfit::Process> m_after;
  std::optional<printfit::Process> m_before;
};

// Sets where a part comes from (core/PartSource.h): bought or made, or
// back to unsourced. Drives no geometry.
class SetPartSourceCommand : public Command {
public:
  explicit SetPartSourceCommand(partsource::Source source);

  std::string Description() const override;
  bool Execute(Document& doc) override;
  void Undo(Document& doc) override;

private:
  partsource::Source m_after;
  partsource::Source m_before;
};

// Sets what a whole part weighs (PartMass, set_part_mass); an empty one
// clears it. Drives no geometry.
class SetPartMassCommand : public Command {
public:
  explicit SetPartMassCommand(PartMass mass);

  std::string Description() const override;
  bool Execute(Document& doc) override;
  void Undo(Document& doc) override;

private:
  PartMass m_after;
  PartMass m_before;
};

// Marks or unmarks a part as a reference part (Skeleton Modelling stage 3).
class SetPartReferenceCommand : public Command {
public:
  explicit SetPartReferenceCommand(bool reference);

  std::string Description() const override;
  bool Execute(Document& doc) override;
  void Undo(Document& doc) override;

private:
  bool m_after = false;
  bool m_before = false;
};

// Sets a part's slicer settings (core/PrintSettings.h), the part's and its
// bodies' overrides together. Drives no geometry but a printed hole's
// teardrop, which follows the part's direction.
class SetPrintSettingsCommand : public Command {
public:
  explicit SetPrintSettingsCommand(printset::PartSettings settings);

  std::string Description() const override;
  bool Execute(Document& doc) override;
  void Undo(Document& doc) override;

private:
  printset::PartSettings m_after;
  printset::PartSettings m_before;
};

// ---- Document settings that drive no history of their own -----------------
// Each holds the value before and after, like SetSheetMetalRulesCommand, so
// a units change, the tube shop, the rollback bar and the hand names undo,
// and a `batch` takes them (docs/scripting/rpc.md#batch). Execute returns
// false for a value that is already the document's: no undo step for
// nothing.

// The units the document is READ in (core/Units.h). Display only.
class SetUnitsCommand : public Command {
public:
  explicit SetUnitsCommand(units::System units);
  std::string Description() const override;
  bool Execute(Document& doc) override;
  void Undo(Document& doc) override;

private:
  units::System m_after;
  units::System m_before;
};

// The bending shop (or none, with nullopt): drives no geometry.
class SetTubeRulesCommand : public Command {
public:
  explicit SetTubeRulesCommand(std::optional<tube::TubeRules> rules);
  std::string Description() const override;
  bool Execute(Document& doc) override;
  void Undo(Document& doc) override;

private:
  std::optional<tube::TubeRules> m_after;
  std::optional<tube::TubeRules> m_before;
};

// Moves the rollback bar (-1 = the end). Regenerates, as SetRollback does.
class SetRollbackCommand : public Command {
public:
  explicit SetRollbackCommand(int index);
  std::string Description() const override;
  bool Execute(Document& doc) override;
  void Undo(Document& doc) override;
  void ShiftFeatureIndices(size_t at, int delta) override {
    ShiftMarker(m_after, at, delta);
    ShiftMarker(m_before, at, delta);
  }

private:
  static void ShiftMarker(int& marker, size_t at, int delta) {
    if (marker < 0)
      return;
    auto index = static_cast<size_t>(marker);
    ShiftIndex(index, at, delta);
    marker = static_cast<int>(index);
  }
  int m_after;
  int m_before = -1;
};

// What the part's two hands are called (Document::HandNames).
class SetHandNamesCommand : public Command {
public:
  explicit SetHandNamesCommand(Document::HandNames names);
  std::string Description() const override;
  bool Execute(Document& doc) override;
  void Undo(Document& doc) override;

private:
  Document::HandNames m_after;
  Document::HandNames m_before;
};

// ---- Configurations (the study command trio, verbatim) --------------------

// Adds a new (empty) configuration; the created id is captured for redo.
class AddConfigurationCommand : public Command {
public:
  explicit AddConfigurationCommand(std::string name = "");
  std::string Description() const override;
  bool Execute(Document& doc) override;
  void Undo(Document& doc) override;
  uint64_t ConfigurationId() const { return m_id; }

private:
  std::string m_name;
  uint64_t m_id = 0;
};

// Removes a configuration, snapshotting it (and the active id, restored on
// undo since removing the active config falls back to base).
class RemoveConfigurationCommand : public Command {
public:
  explicit RemoveConfigurationCommand(uint64_t id);
  std::string Description() const override;
  bool Execute(Document& doc) override;
  void Undo(Document& doc) override;
  size_t HeldBytes() const override;

private:
  uint64_t m_id;
  nlohmann::json m_snapshot;
  uint64_t m_activeBefore = 0;
};

// One configuration edit (rename, override add/remove, suppression toggle),
// snapshotted as ConfigurationToJson before/after — idempotent like
// ModifyFeatureCommand.
class ModifyConfigurationCommand : public Command {
public:
  ModifyConfigurationCommand(std::string description, nlohmann::json before,
                             nlohmann::json after);
  std::string Description() const override;
  bool Execute(Document& doc) override;
  void Undo(Document& doc) override;
  size_t HeldBytes() const override;

private:
  std::string m_description;
  nlohmann::json m_before, m_after;
};

// Switches the active configuration (0 = base). Regenerates on both apply and
// undo.
class SetActiveConfigurationCommand : public Command {
public:
  explicit SetActiveConfigurationCommand(uint64_t id);
  std::string Description() const override;
  bool Execute(Document& doc) override;
  void Undo(Document& doc) override;

private:
  uint64_t m_id;
  uint64_t m_before = 0;
};

// N commands applied as ONE undo step (the `batch` RPC). Built from commands
// already on the stack — they ran individually and are collapsed afterwards —
// so it is only ever pushed with PushApplied. Undo runs them in reverse.
class CompositeCommand : public Command {
public:
  CompositeCommand(std::vector<std::unique_ptr<Command>> parts,
                   std::string description);

  std::string Description() const override { return m_description; }
  bool Execute(Document& doc) override;
  void Undo(Document& doc) override;
  void ShiftFeatureIndices(size_t at, int delta) override {
    for (auto& c : m_parts)
      c->ShiftFeatureIndices(at, delta);
  }

  size_t Size() const { return m_parts.size(); }
  size_t HeldBytes() const override;

private:
  std::vector<std::unique_ptr<Command>> m_parts;
  std::string m_description;
};

class CommandStack {
public:
  // Executes the command and pushes it onto the undo stack (clearing any
  // redoable commands). Returns false and discards the command if it failed.
  bool Execute(std::unique_ptr<Command> command, Document& doc);

  // Pushes a command whose effect is ALREADY applied to the document (live
  // UI edits followed by a snapshot command). Undo/redo behave exactly as
  // with Execute, but the current feature objects are left untouched — an
  // Execute here would ReplaceFeature with an identical copy, dangling every
  // pointer the caller still holds (the material-change segfault).
  void PushApplied(std::unique_ptr<Command> command);

  // How many undoable commands are on the stack — the mark a `batch` takes
  // before running so it can collapse or discard exactly what it pushed.
  size_t UndoDepth() const { return m_undo.size(); }

  // The top undoable command (null when empty): what a cancelled build asks
  // whether it was made by (Command::CausedBuild).
  Command* Top() { return m_undo.empty() ? nullptr : m_undo.back().get(); }
  // Records that the top command asked for the document's pending build,
  // when it moved since `serialBefore`: for an edit whose regeneration ran
  // after its Execute (a batch's BulkEdit).
  void NoteCausedBuild(const Document& doc, uint64_t serialBefore);

  // Collapses everything pushed since `depth` into ONE undo step. Fewer than
  // two commands is a no-op (one command is already one step). The document
  // is untouched: the commands are applied and stay applied.
  void CoalesceSince(size_t depth, const std::string& description);

  // Undoes and DISCARDS everything pushed since `depth`, newest first — a
  // failed batch leaving nothing half-applied. Returns how many it undid.
  size_t RollbackSince(size_t depth, Document& doc);

  // Where the redo stack stood, so a refused call can put it back: the
  // first edit a call makes clears redo, as any new edit does, and a
  // rollback that only undid the call's commands left the user's redo gone
  // (docs/scripting/rpc.md#a-refused-call-changes-nothing). While a mark is
  // alive the entries an edit clears are kept aside, not destroyed.
  struct RedoMark {
    std::vector<const Command*> redo;
    std::shared_ptr<void> hold;
  };
  RedoMark MarkRedo() const;
  // Puts the redo stack back as `mark` saw it, dropping whatever was pushed
  // onto it since. False, with nothing changed, when an entry the mark saw
  // is gone (redone since, and discarded by the rollback that undid it).
  bool RestoreRedo(const RedoMark& mark);

  bool CanUndo() const { return !m_undo.empty(); }
  bool CanRedo() const { return !m_redo.empty(); }
  void Undo(Document& doc);
  void Redo(Document& doc);

  // Action-clock stamp of the top undoable / redoable command (0 when empty).
  // Backs the global Undo/Redo recency arbitration against the project-var
  // stack (Phase V).
  uint64_t TopUndoStamp() const {
    return m_undo.empty() ? 0 : m_undo.back()->Stamp();
  }
  uint64_t TopRedoStamp() const {
    return m_redo.empty() ? 0 : m_redo.back()->Stamp();
  }

  std::string UndoDescription() const;
  std::string RedoDescription() const;

  // Its steps, oldest action first, each with its stamp and about what it
  // holds; and dropping the oldest `n` undo steps, or every redo step
  // (ui::TrimUndoHistory). Nothing may hold a depth or a RedoMark across a
  // drop.
  const std::vector<std::unique_ptr<Command>>& UndoSteps() const {
    return m_undo;
  }
  const std::vector<std::unique_ptr<Command>>& RedoSteps() const {
    return m_redo;
  }
  void DropOldest(size_t n);
  void DropRedo() { m_redo.clear(); }

  // Command::ShiftFeatureIndices over every command it holds, undo and redo.
  void ShiftFeatureIndices(size_t at, int delta);

private:
  // What a new edit does to redo: clears it, into m_clearedRedo while a
  // RedoMark holds it.
  void ClearRedo();

  std::vector<std::unique_ptr<Command>> m_undo;
  std::vector<std::unique_ptr<Command>> m_redo;
  // Emptied when a mark starts a new hold: no mark alive can name them.
  mutable std::vector<std::unique_ptr<Command>> m_clearedRedo;
  mutable std::weak_ptr<void> m_redoHold;
};
