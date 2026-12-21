// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// One edit of an assembly that also writes features into the parts it
// places -- fit_fastener drilling its holes
// (docs/parts/README.md#placing-is-one-undo-step), push_assembly_cut writing
// a cut into its parts (docs/assemblies/README.md#pushing-a-cut-into-the-parts)
// -- held as ONE undo step: the part commands are recorded on the assembly
// step (AssemblyHistory::partSteps), and undo or redo of that step replays
// them on each part's own stack.

#include "core/AssemblySnapshot.h"
#include "core/Command.h"
#include "core/Occurrence.h" // AssemblyDocument

#include <functional>
#include <memory>
#include <string>
#include <vector>

class Document;
class Feature;

namespace ui {

struct AppState;

// The undo stack of a part document the project holds (the open tab's, or a
// stashed slot's, made when it has none yet); null for a document the
// project does not hold.
CommandStack* CommandsOfPart(AppState& state, Document& part);

// A feature to add, and what to set on it just before it goes in (an id of
// a feature added before it in the same batch).
struct BatchFeature {
  std::unique_ptr<Feature> feature;
  std::function<void(Feature&)> prepare;
};

// Adds `features` to the end of `doc` as one command on its own stack,
// labelled `label`, and regenerates. False with `why` -- and the command
// taken back -- when the document has no stack, fails to regenerate, or a
// new feature carries an error.
bool ExecuteFeatureBatch(AppState& state, Document& doc,
                         std::vector<BatchFeature> features,
                         const std::string& label, std::string& why);

// Why the part `doc` (shown as `displayName`) cannot have material cut out
// of it by an assembly edit, or "": a standard, route, spring or bought part,
// or one with a mesh body. `verb` and `gerund` word it ("drilled",
// "drilling").
std::string UncuttablePartReason(const Document* doc,
                                 const std::string& displayName,
                                 const std::string& verb,
                                 const std::string& gerund);
// UncuttablePartReason as fit_fastener's drill words it.
std::string NonDrillableReason(const Document* doc,
                               const std::string& displayName);

// Everything one such call changes -- features on each part's own stack,
// edits on the assembly's -- held as ONE edit. Touch(doc) before the first
// command on a part; Abandon() takes all of it back and puts every redo
// stack as it was, so a refused or failed call changes nothing; Commit()
// leaves one assembly step whose undo and redo take the part edits with it.
// Commit needs at least one assembly step since construction to carry them.
class AssemblyPartEdit {
public:
  explicit AssemblyPartEdit(AppState& state);
  AssemblyPartEdit(const AssemblyPartEdit&) = delete;
  AssemblyPartEdit& operator=(const AssemblyPartEdit&) = delete;

  void Touch(Document& doc);
  void Abandon();
  void Commit(const std::string& label);

private:
  struct Part {
    uint64_t slotId;
    Document* doc;
    CommandStack* cs;
    size_t depth;
    CommandStack::RedoMark redo;
  };
  AppState& m_state;
  size_t m_asmUndo;
  std::vector<AssemblySnapshot> m_asmRedo;
  std::vector<uint64_t> m_asmRedoStamps;
  std::vector<Part> m_parts;
};

} // namespace ui
