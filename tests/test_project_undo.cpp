// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Undo for the project-level edits: a document's units, tube rules,
// rollback bar and hand names, a tab's name and the folder verbs. Each is an
// undo step on a history that already existed, so global undo takes it
// back, redo puts it back, and a refused call's or a batch's rollback
// unwinds it (docs/ui/README.md#undo-of-tabs-and-folders,
// docs/scripting/rpc.md#batch).

#include <catch2/catch_test_macros.hpp>

#include "core/Command.h"
#include "core/Document.h"
#include "core/Feature.h" // BoxFeature
#include "remote/RemoteAssembly.h"
#include "remote/RemoteModeling.h"
#include "remote/RemoteProject.h"
#include "remote/RemoteServerInternal.h"
#include "remote/RemoteTube.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/DocumentSlots.h"
#include "ui/VariableActions.h" // GlobalUndo, GlobalRedo

#include <nlohmann/json.hpp>

#include <algorithm>
#include <functional>
#include <string>

using nlohmann::json;

namespace {

struct App {
  ui::AppState state;
  App() {
    state.document = std::make_unique<Document>();
    state.commands = std::make_unique<CommandStack>();
    ui::EnsureParts(state);
    for (const char* name : {"A", "B"})
      state.document->AddFeature(
          std::make_unique<BoxFeature>(name, glm::vec3(0), 10, 10, 10));
    MarkSaved();
  }
  // As a save leaves it: every document and project.json read saved.
  void MarkSaved() {
    state.lastSavedVersion = state.document   ? state.document->SaveStamp()
                             : state.assembly ? state.assembly->SaveStamp()
                                              : 0;
    state.projectMetaDirty = false;
  }
  bool Dirty() const {
    const uint64_t stamp = state.document   ? state.document->SaveStamp()
                           : state.assembly ? state.assembly->SaveStamp()
                                            : 0;
    return stamp != state.lastSavedVersion || state.projectMetaDirty;
  }
  json Project(const std::string& m, const json& params) {
    remote::RpcParams p{params};
    auto r = remote::HandleProjectRpc(state, m, p);
    REQUIRE(r.has_value());
    return *r;
  }
};

// Edit, undo, redo: the state each step leaves is the one before or after
// the edit, exactly; every step is one undo entry and reads unsaved.
template <typename T>
void EditUndoRedo(App& app, const std::function<T()>& read,
                  const std::function<void()>& edit) {
  const T before = read();
  REQUIRE_FALSE(app.Dirty());
  edit();
  const T after = read();
  REQUIRE_FALSE(after == before);
  CHECK(app.Dirty());
  REQUIRE(ui::CanGlobalUndo(app.state));
  app.MarkSaved(); // undo is an edit too: it must read unsaved again
  ui::GlobalUndo(app.state);
  CHECK(read() == before);
  CHECK(app.Dirty());
  REQUIRE(ui::CanGlobalRedo(app.state));
  app.MarkSaved();
  ui::GlobalRedo(app.state);
  CHECK(read() == after);
  CHECK(app.Dirty());
  ui::GlobalUndo(app.state);
  CHECK(read() == before);
  app.MarkSaved();
}

} // namespace

TEST_CASE("A part's units are an undo step", "[undo][units]") {
  App app;
  const size_t depth = app.state.commands->UndoDepth();
  EditUndoRedo<units::System>(
      app, [&] { return app.state.document->Units(); },
      [&] { app.Project("set_units", {{"length", "in"}, {"mass", "lb"}}); });
  // The same units again are no step.
  app.Project("set_units", {{"length", "mm"}});
  CHECK(app.state.commands->UndoDepth() == depth);
  // A refused one changes nothing and pushes nothing.
  CHECK_THROWS(app.Project("set_units", {{"length", "inches"}}));
  CHECK(app.state.commands->UndoDepth() == depth);
  CHECK_FALSE(app.Dirty());
}

TEST_CASE("An assembly's units are an undo step", "[undo][units]") {
  App app;
  ui::SetActivePart(app.state, ui::AddAssembly(app.state, "Asm"));
  app.MarkSaved();
  EditUndoRedo<units::System>(
      app, [&] { return app.state.assembly->Units(); },
      [&] { app.Project("set_units", {{"angle", "rad"}}); });
}

TEST_CASE("Tube rules are an undo step", "[undo][tube]") {
  App app;
  const auto rules = [&] {
    const auto& t = app.state.document->Tube();
    return t ? t->material : std::string("(none)");
  };
  const auto tube = [&](const json& params) {
    remote::RpcParams p{params};
    json out;
    REQUIRE(remote::HandleTubeRpc(app.state, app.state.document.get(),
                                  "set_tube_rules", p, out));
  };
  EditUndoRedo<std::string>(
      app, rules, [&] { tube({{"material", "steel_4130_normalized"}}); });
  tube({{"material", "steel_4130_normalized"}});
  app.MarkSaved();
  EditUndoRedo<std::string>(app, rules, [&] { tube({{"clear", true}}); });
}

TEST_CASE("The rollback bar is an undo step", "[undo][rollback]") {
  App app;
  const auto modeling = [&](const json& params) {
    remote::RpcParams p{params};
    REQUIRE(remote::HandleModelingRpc(app.state, *app.state.document,
                                      "set_rollback", p));
  };
  const auto bar = [&] { return app.state.document->Rollback(); };
  const auto bodies = [&] { return app.state.document->GetBodies().size(); };
  REQUIRE(bodies() == 2);
  EditUndoRedo<int>(app, bar, [&] { modeling({{"index", 1}}); });
  // The geometry follows the bar both ways.
  modeling({{"index", 1}});
  CHECK(bodies() == 1);
  ui::GlobalUndo(app.state);
  CHECK(bodies() == 2);
  ui::GlobalRedo(app.state);
  CHECK(bodies() == 1);
  // Past the end is the end: no step when it is already there.
  modeling({{"index", -1}});
  const size_t depth = app.state.commands->UndoDepth();
  modeling({{"index", 99}});
  CHECK(app.state.commands->UndoDepth() == depth);
}

TEST_CASE("Hand names are an undo step on their part's history",
          "[undo][bom]") {
  App app;
  const auto names = [&] {
    return app.state.document->GetHandNames().asModelled;
  };
  EditUndoRedo<std::string>(app, names, [&] {
    const json params = {{"part", "Part 1"}, {"as_modelled", "LH"}};
    remote::RpcParams p{params};
    REQUIRE(remote::HandleAssemblyRpc(app.state, "set_hand_names", p));
  });
}

TEST_CASE("A tab rename is an undo step on the project history",
          "[undo][tabs]") {
  App app;
  ui::AddPart(app.state, "Other");
  ui::SetActivePart(app.state, 0);
  app.MarkSaved();
  const auto name = [&] { return app.state.parts[0].name; };
  const auto rename = [&](const std::string& to, std::string* why) {
    const ui::TabLayoutUndo undo(app.state); // as rename_part and the tab do
    return ui::RenameDocument(app.state, 0, to, why);
  };
  EditUndoRedo<std::string>(app, name, [&] {
    std::string why;
    REQUIRE(rename("Bracket", &why));
  });
  // A refused rename, and a rename to its own name, are no step.
  const size_t depth = app.state.projectVarHistory.undo.size();
  std::string why;
  CHECK_FALSE(rename("Other", &why));
  CHECK(rename(name(), &why));
  CHECK(app.state.projectVarHistory.undo.size() == depth);
  CHECK_FALSE(app.Dirty());
  // A name another tab took since is kept where it is: undo does not make
  // two tabs answer to one name.
  REQUIRE(rename("Bracket", &why));
  ui::AddPart(app.state, "Part 1"); // no undo step: made outside the history
  ui::GlobalUndo(app.state);
  CHECK(app.state.parts[0].name == "Bracket");
}

TEST_CASE("The folder verbs are undo steps on the project history",
          "[undo][tabs]") {
  App app;
  ui::AddPart(app.state, "Bolt");
  ui::AddPart(app.state, "Nut");
  ui::SetActivePart(app.state, 0);
  app.MarkSaved();
  const auto layout = [&] { return ui::CaptureTabLayout(app.state); };
  const size_t depth = app.state.projectVarHistory.undo.size();

  EditUndoRedo<ui::TabLayout>(app, layout, [&] {
    app.Project("create_folder", {{"folder", "Hardware"}});
  });
  app.Project("create_folder", {{"folder", "Hardware"}});
  app.MarkSaved();
  const size_t created = app.state.projectVarHistory.undo.size();
  CHECK(created == depth + 1);
  // Idempotent: the same folder again is no step.
  app.Project("create_folder", {{"folder", "Hardware"}});
  CHECK(app.state.projectVarHistory.undo.size() == created);

  // Two tabs moved: one step.
  EditUndoRedo<ui::TabLayout>(app, layout, [&] {
    app.Project("move_to_folder", {{"part", json::array({"Bolt", "Nut"})},
                                   {"folder", "Hardware"}});
    CHECK(app.state.projectVarHistory.undo.size() == created + 1);
  });
  app.Project("move_to_folder",
              {{"part", json::array({"Bolt", "Nut"})}, {"folder", "Hardware"}});
  app.MarkSaved();
  EditUndoRedo<ui::TabLayout>(app, layout, [&] {
    app.Project("rename_folder",
                {{"folder", "Hardware"}, {"new_name", "Fasteners"}});
  });
  EditUndoRedo<ui::TabLayout>(app, layout, [&] {
    app.Project("dissolve_folder", {{"folder", "Hardware"}});
  });
  // Undo never loses a folder a tab made since still uses.
  app.Project("dissolve_folder", {{"folder", "Hardware"}});
  const size_t washer = ui::AddPart(app.state, "Washer"); // no undo step
  ui::MoveToFolder(app.state, washer, "Standard parts");  // as a placement
  ui::GlobalUndo(app.state);
  CHECK(app.state.parts[1].folder == "Hardware"); // the dissolve undone
  CHECK(app.state.parts[washer].folder == "Standard parts");
  CHECK(std::ranges::find(app.state.tabFolders, "Standard parts") !=
        app.state.tabFolders.end());
}

TEST_CASE("Undo takes the most recent of a part edit and a tab edit",
          "[undo][tabs]") {
  App app;
  app.Project("set_units", {{"length", "in"}});
  {
    const ui::TabLayoutUndo undo(app.state);
    std::string why;
    REQUIRE(ui::RenameDocument(app.state, 0, "Bracket", &why));
  }
  app.Project("set_units", {{"length", "cm"}});
  ui::GlobalUndo(app.state);
  CHECK(app.state.document->Units().length == units::Length::Inch);
  CHECK(app.state.parts[0].name == "Bracket");
  ui::GlobalUndo(app.state);
  CHECK(app.state.parts[0].name == "Part 1");
  ui::GlobalUndo(app.state);
  CHECK(app.state.document->Units().length == units::Length::Millimetre);
}

TEST_CASE("A rollback unwinds units, a rename and a folder move, and the "
          "saved flag",
          "[undo][tabs][batch]") {
  App app;
  ui::AddPart(app.state, "Bolt");
  ui::SetActivePart(app.state, 0);
  app.Project("create_folder", {{"folder", "Hardware"}});
  ui::GlobalUndo(app.state); // a redo the rollback must keep
  app.MarkSaved();
  const ui::TabLayout layout = ui::CaptureTabLayout(app.state);
  const units::System units = app.state.document->Units();
  const size_t redo = app.state.projectVarHistory.redo.size();
  REQUIRE(redo == 1);

  const EditMarks marks = MarkEdits(app.state);
  app.Project("set_units", {{"length", "in"}});
  {
    const ui::TabLayoutUndo undo(app.state);
    std::string why;
    REQUIRE(ui::RenameDocument(app.state, 0, "Bracket", &why));
  }
  app.Project("create_folder", {{"folder", "F"}});
  app.Project("move_to_folder", {{"part", "Bolt"}, {"folder", "F"}});
  REQUIRE(app.Dirty());

  const std::string what = RollBackEdits(app.state, marks);
  INFO(what);
  CHECK(what.find("names and folders") != std::string::npos);
  CHECK(app.state.document->Units() == units);
  CHECK(ui::CaptureTabLayout(app.state) == layout);
  CHECK_FALSE(app.Dirty());
  CHECK(app.state.projectVarHistory.redo.size() == redo);
  CHECK(app.state.commands->UndoDepth() == marks.commandDepth);
}
