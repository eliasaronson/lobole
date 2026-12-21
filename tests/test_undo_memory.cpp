// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// How far undo goes (docs/ui/README.md#how-far-undo-goes): bounded by what the
// steps hold, oldest action first across the tabs, and an assembly's steps
// sharing what they have in common.

#include <catch2/catch_test_macros.hpp>

#include "core/AssemblySnapshot.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/Feature.h" // BoxFeature
#include "remote/RemoteAssembly.h"
#include "remote/RpcParams.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/DocumentSlots.h"
#include "ui/UndoMemory.h"
#include "ui/VariableActions.h" // GlobalUndo, GlobalRedo

#include <nlohmann/json.hpp>

#include <memory>
#include <string>

namespace {

struct Rig {
  ui::AppState state;
  size_t part = 0, assembly = 0;
  explicit Rig(int occurrences) {
    state.document = std::make_unique<Document>();
    state.commands = std::make_unique<CommandStack>();
    ui::EnsureParts(state);
    state.document->AddFeature(
        std::make_unique<BoxFeature>("Box", glm::vec3(0), 10, 10, 10));
    part = static_cast<size_t>(state.activePart);
    assembly = ui::AddAssembly(state, "Rig");
    ui::SetActivePart(state, assembly);
    for (int i = 0; i < occurrences; i++) {
      Occurrence o;
      o.partId = state.parts[part].id;
      o.name = "a placement of the box, number " + std::to_string(i);
      o.fixed = true;
      o.position = {20.0 * i, 0.0, 0.0};
      state.assembly->AddOccurrence(o);
    }
    // Each test starts with no step older than its own.
    state.assemblyHistory = {};
    if (state.parts[part].commands)
      *state.parts[part].commands = CommandStack();
  }
  Occurrence& Occ(size_t i) { return state.assembly->GetOccurrences()[i]; }
  // One undo step: occurrence `i` moved to y = `y`.
  void Move(size_t i, double y) {
    ui::SnapshotAssembly(state);
    Occ(i).position.y = y;
  }
  size_t Steps() const { return state.assemblyHistory.undo.size(); }
};

} // namespace

TEST_CASE("An assembly's undo steps share what an edit left alone",
          "[undo][assembly]") {
  Rig rig(400);
  const Occurrence* where = &rig.Occ(0);
  rig.Move(0, 1.0);
  const size_t one = ui::UndoMemoryHeld(rig.state);
  CHECK(one > 400 * sizeof(Occurrence));
  for (int k = 1; k <= 50; k++)
    rig.Move(static_cast<size_t>(k), k);
  // Fifty more steps moved one placement each: not fifty more assemblies.
  CHECK(ui::UndoMemoryHeld(rig.state) < 4 * one);
  // A step does not move the document's own objects.
  CHECK(where == &rig.Occ(0));

  // Every step comes back whole, and forward again.
  for (int k = 50; k >= 1; k--) {
    REQUIRE(ui::UndoAssembly(rig.state));
    REQUIRE(rig.state.assembly->GetOccurrences().size() == 400);
    CHECK(rig.Occ(static_cast<size_t>(k)).position.y == 0.0);
    CHECK(rig.Occ(static_cast<size_t>(k - 1)).position.y ==
          (k == 1 ? 1.0 : k - 1.0));
  }
  for (int k = 1; k <= 50; k++)
    REQUIRE(ui::RedoAssembly(rig.state));
  for (int k = 1; k <= 50; k++)
    CHECK(rig.Occ(static_cast<size_t>(k)).position.y == k);

  // One removed and one added between two steps: the others are still shared,
  // and each comes back in its place.
  const uint64_t gone = rig.Occ(7).id;
  ui::SnapshotAssembly(rig.state);
  rig.state.assembly->RemoveOccurrence(gone);
  const size_t before = ui::UndoMemoryHeld(rig.state);
  ui::SnapshotAssembly(rig.state);
  CHECK(ui::UndoMemoryHeld(rig.state) < before + one / 4);
  REQUIRE(ui::UndoAssembly(rig.state));
  REQUIRE(ui::UndoAssembly(rig.state));
  CHECK(rig.Occ(7).id == gone);
}

TEST_CASE("Undo is held to its memory, the oldest steps first", "[undo]") {
  Rig rig(50);
  constexpr int kSteps = 400;
  for (int k = 1; k <= kSteps; k++)
    rig.Move(0, k);

  // Room for all of it (the default, a share of the machine): all of it stays.
  CHECK(ui::UndoMemoryLimit(rig.state) > 100000000);
  CHECK(ui::TrimUndoHistory(rig.state) == 0);
  CHECK(rig.Steps() == kSteps);

  const size_t all = ui::UndoMemoryHeld(rig.state);
  rig.state.settings.undoMemoryMb = static_cast<double>(all) / 2e6;
  const size_t dropped = ui::TrimUndoHistory(rig.state);
  CHECK(dropped > 0);
  CHECK(rig.Steps() == kSteps - dropped);
  CHECK(rig.Steps() > kSteps / 4);
  CHECK(ui::UndoMemoryHeld(rig.state) <= ui::UndoMemoryLimit(rig.state));
  CHECK(rig.state.assemblyHistory.undoStamps.size() == rig.Steps());

  // What is left undoes, step by step, to where it was cut; there it says so.
  while (ui::CanGlobalUndo(rig.state))
    ui::GlobalUndo(rig.state);
  CHECK(rig.Occ(0).position.y == static_cast<double>(dropped));
  CHECK(ui::CanGlobalRedo(rig.state));

  // Redo is not what goes to keep the step undo takes next: it is there until
  // the next edit clears it.
  ui::GlobalRedo(rig.state);
  const size_t redo = rig.state.assemblyHistory.redo.size();
  rig.state.settings.undoMemoryMb = 1e-6;
  CHECK(ui::TrimUndoHistory(rig.state) == 0);
  CHECK(rig.Steps() == 1);
  CHECK(rig.state.assemblyHistory.redo.size() == redo);
}

TEST_CASE("The last step made is never dropped", "[undo]") {
  Rig rig(50);
  rig.state.settings.undoMemoryMb = 1e-6; // under any one step
  for (int k = 1; k <= 5; k++) {
    rig.Move(0, k);
    ui::TrimUndoHistory(rig.state);
    CHECK(rig.Steps() == 1);
  }
  REQUIRE(ui::CanGlobalUndo(rig.state));
  ui::GlobalUndo(rig.state);
  CHECK(rig.Occ(0).position.y == 4.0);
}

TEST_CASE("The oldest step goes whichever tab it was made in, and one made "
          "in two tabs goes whole",
          "[undo]") {
  Rig rig(50);
  const auto box = [&](const char* name) {
    CommandStack& cs = *rig.state.parts[rig.part].commands;
    cs.Execute(std::make_unique<AddFeatureCommand>(std::make_unique<BoxFeature>(
                   name, glm::vec3(0), 10, 10, 10)),
               *rig.state.parts[rig.part].doc);
    return cs.TopUndoStamp();
  };
  REQUIRE(rig.state.parts[rig.part].commands);
  const CommandStack& part = *rig.state.parts[rig.part].commands;

  box("older");
  // A step of the assembly that also edited the part, as a fitted fastener
  // and the hole it drilled.
  rig.Move(0, 1.0);
  rig.state.assemblyHistory
      .partSteps[rig.state.assemblyHistory.undoStamps.back()] = {
      {rig.state.parts[rig.part].id, box("hole")}};
  const size_t joint = ui::UndoMemoryHeld(rig.state);
  for (int k = 2; k <= 30; k++)
    rig.Move(0, k);
  REQUIRE(part.UndoDepth() == 2);

  // Just over: the oldest goes, in the other tab, and nothing after it that
  // the tenth of slack does not ask for.
  const size_t held = ui::UndoMemoryHeld(rig.state);
  REQUIRE(joint < held);
  rig.state.settings.undoMemoryMb = 1e-6 * static_cast<double>(held - 1);
  REQUIRE(ui::TrimUndoHistory(rig.state) > 0);
  // The hole and its fastener are there together or gone together.
  const bool hole = part.UndoDepth() == 1;
  CHECK(part.UndoDepth() <= 1);
  CHECK(hole == (rig.state.assemblyHistory.partSteps.size() == 1));
  CHECK(hole == (rig.Steps() == 30));

  // The joint step the newest: both its halves stay.
  rig.Move(0, 99.0);
  rig.state.assemblyHistory
      .partSteps[rig.state.assemblyHistory.undoStamps.back()] = {
      {rig.state.parts[rig.part].id, box("hole 2")}};
  rig.state.settings.undoMemoryMb = 1e-6;
  ui::TrimUndoHistory(rig.state);
  CHECK(part.UndoDepth() == 1);
  CHECK(rig.Steps() == 1);
  CHECK(rig.state.assemblyHistory.partSteps.size() == 1);
}

// Each took its snapshot back and left the snapshot's stamp behind, so every
// step made after it answered the global undo with another's place in time.
TEST_CASE("A refused edit takes its undo step's stamp back with it",
          "[undo][remote]") {
  Rig rig(3);
  rig.Move(0, 1.0);
  for (const char* method :
       {"remove_occurrence", "remove_mate", "remove_relation"}) {
    INFO(method);
    const nlohmann::json none = {{"id", 9999}};
    remote::RpcParams p{none};
    CHECK_THROWS(remote::HandleAssemblyRpc(rig.state, method, p));
    CHECK(rig.Steps() == 1);
    CHECK(rig.state.assemblyHistory.undoStamps.size() == 1);
  }
}
