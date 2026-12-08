// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include <catch2/catch_test_macros.hpp>

#include "core/Document.h"
#include "core/Feature.h" // BoxFeature
#include "core/io/GitVault.h"
#include "core/io/Serialization.h"
#include "ui/AppState.h"
#include "ui/DocumentSlots.h"
#include "ui/ProjectActions.h"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <set>
#include <string>
#include <unistd.h>

// A save writes exactly the project, and a file no save wrote is named as
// such when it refuses an open
// (docs/versioning/README.md#a-save-writes-exactly-the-project).

namespace fs = std::filesystem;

namespace {

void RemoveTree(const fs::path& p) {
  std::error_code ec;
  fs::remove_all(p, ec);
  if (ec) // git may still be running `maintenance --auto` in the tree
    fs::remove_all(p, ec);
}

fs::path Scratch(const char* name) {
  const fs::path p =
      fs::temp_directory_path() /
      ("lobole-exact-" + std::to_string(::getpid()) + "-" + name);
  RemoveTree(p);
  fs::create_directories(p);
  return p;
}

ui::AppState Fresh() {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  return state;
}

void AddBox(ui::AppState& state, const char* name) {
  state.document->AddFeature(
      std::make_unique<BoxFeature>(name, glm::vec3(0), 10, 10, 10));
}

// Every file under `dir` except the repository's, relative.
std::set<std::string> Files(const fs::path& dir) {
  std::set<std::string> out;
  for (auto it = fs::recursive_directory_iterator(dir);
       it != fs::recursive_directory_iterator(); ++it) {
    if (it->path().filename() == ".git") {
      it.disable_recursion_pending();
      continue;
    }
    if (it->is_regular_file())
      out.insert(fs::relative(it->path(), dir).generic_string());
  }
  return out;
}

bool AnyUnder(const std::set<std::string>& files, const std::string& prefix) {
  return std::any_of(files.begin(), files.end(), [&](const std::string& f) {
    return f.starts_with(prefix);
  });
}

void Save(ui::AppState& state, const fs::path& lob,
          bool overwriteExternal = false) {
  std::string error;
  REQUIRE(ui::SaveProject(state, lob.string(), &error, overwriteExternal));
  ui::MarkProjectSaved(state, lob.string());
}

} // namespace

TEST_CASE("A save removes what the project no longer holds", "[io][save]") {
  const fs::path root = Scratch("prune");
  const fs::path lob = root / "p.lob";
  ui::AppState state = Fresh();
  AddBox(state, "Kept");
  AddBox(state, "Deleted");
  ui::AddPart(state, "Renamed");
  AddBox(state, "Box");
  ui::AddPart(state, "Closed");
  AddBox(state, "Box");
  Save(state, lob);
  const auto before = Files(lob);
  REQUIRE(AnyUnder(before, "parts/Renamed/"));
  REQUIRE(AnyUnder(before, "parts/Closed/"));
  REQUIRE(before.contains("parts/Part 1/features/2-box.json"));

  // A feature deleted, a part renamed (its folder is its name), a part
  // closed: each leaves the files of what it was.
  ui::SetActivePart(state, 0);
  state.document->RemoveFeature(1);
  std::string why;
  REQUIRE(ui::RenameDocument(state, 1, "Moved", &why));
  REQUIRE(ui::DeletePart(state, 2, &why));
  Save(state, lob);

  const auto after = Files(lob);
  CHECK_FALSE(after.contains("parts/Part 1/features/2-box.json"));
  CHECK(after.contains("parts/Part 1/features/1-box.json"));
  CHECK_FALSE(AnyUnder(after, "parts/Renamed/"));
  CHECK_FALSE(AnyUnder(after, "parts/Closed/"));
  CHECK(AnyUnder(after, "parts/Moved/"));

  ui::AppState back = Fresh();
  std::string error;
  REQUIRE(ui::OpenProject(back, lob.string(), &error));
  CHECK(back.parts.size() == 2);

  // The history records the removal: the last commit holds none of it, and
  // nothing is left in the folder that it does not.
  if (GitVault::Available()) {
    const auto tree = GitVault::ListTree(lob.string(), "HEAD");
    const std::set<std::string> committed(tree.begin(), tree.end());
    CHECK_FALSE(committed.contains("parts/Part 1/features/2-box.json"));
    CHECK_FALSE(AnyUnder(committed, "parts/Renamed/"));
    CHECK_FALSE(AnyUnder(committed, "parts/Closed/"));
    CHECK(GitVault::Untracked(lob.string()).empty());
    CHECK_FALSE(GitVault::Dirty(lob.string()));
  }
  RemoveTree(root);
}

TEST_CASE("A save leaves a folder a person put in the project alone",
          "[io][save]") {
  const fs::path root = Scratch("theirs");
  const fs::path lob = root / "p.lob";
  ui::AppState state = Fresh();
  AddBox(state, "Box");
  ui::AddPart(state, "Second");
  Save(state, lob);
  // Not a document folder (no index.json): not the format's to remove.
  fs::create_directories(lob / "parts" / "notes");
  std::ofstream(lob / "parts" / "notes" / "todo.txt") << "mine\n";
  Save(state, lob, /*overwriteExternal=*/true); // the folder is a change
  CHECK(fs::exists(lob / "parts" / "notes" / "todo.txt"));
  RemoveTree(root);
}

TEST_CASE("A save removes a document folder left with no file in it",
          "[io][save]") {
  // A document's folders with their files moved out (by hand: git tracks
  // no directory, so no checkout or clean removes them) stayed through
  // every save: they hold no index.json, so they were not the format's.
  const fs::path root = Scratch("shells");
  const fs::path lob = root / "p.lob";
  ui::AppState state = Fresh();
  AddBox(state, "Box");
  ui::AddPart(state, "Second");
  Save(state, lob);
  fs::create_directories(lob / "assemblies" / "document-1195" / "occurrences");
  fs::create_directories(lob / "parts" / "document-7" / "features");
  fs::create_directories(lob / "parts" / "notes");
  std::ofstream(lob / "parts" / "notes" / "todo.txt") << "mine\n";
  Save(state, lob, /*overwriteExternal=*/true);
  CHECK_FALSE(fs::exists(lob / "assemblies" / "document-1195"));
  CHECK_FALSE(fs::exists(lob / "assemblies")); // nothing else was in it
  CHECK_FALSE(fs::exists(lob / "parts" / "document-7"));
  CHECK(fs::exists(lob / "parts" / "notes" / "todo.txt"));
  CHECK(fs::exists(lob / "parts" / "Second" / "index.json"));
  RemoveTree(root);
}

TEST_CASE("A save switching between the two forms leaves only the new one",
          "[io][save]") {
  const fs::path root = Scratch("forms");
  const fs::path lob = root / "p.lob";
  ui::AppState state = Fresh();
  AddBox(state, "First");
  ui::AddPart(state, "Second");
  AddBox(state, "Box");
  Save(state, lob);
  REQUIRE(fs::exists(lob / "project.json"));

  // Down to one part: the one-part form. Before, project.json stayed, and
  // the open read it -- the two-part project saved before, not this one.
  std::string why;
  REQUIRE(ui::DeletePart(state, 1, &why));
  Save(state, lob);
  CHECK_FALSE(fs::exists(lob / "project.json"));
  CHECK_FALSE(fs::exists(lob / "parts"));
  CHECK(fs::exists(lob / "index.json"));
  {
    ui::AppState back = Fresh();
    std::string error;
    REQUIRE(ui::OpenProject(back, lob.string(), &error));
    CHECK(back.parts.size() == 1);
    REQUIRE(back.document->FeatureCount() == 1);
    CHECK(back.document->GetFeature(0)->GetName() == "First");
  }

  // And back to the container: the one-part form's files go.
  ui::AddPart(state, "Third");
  Save(state, lob);
  CHECK(fs::exists(lob / "project.json"));
  CHECK_FALSE(fs::exists(lob / "index.json"));
  CHECK_FALSE(fs::exists(lob / "features"));
  {
    ui::AppState back = Fresh();
    std::string error;
    REQUIRE(ui::OpenProject(back, lob.string(), &error));
    CHECK(back.parts.size() == 2);
  }
  if (GitVault::Available())
    CHECK(GitVault::Untracked(lob.string()).empty());
  RemoveTree(root);
}

TEST_CASE("A stray file in a project folder is named, never a bare refusal",
          "[io][open]") {
  const fs::path root = Scratch("stray");
  const fs::path lob = root / "p.lob";
  ui::AppState state = Fresh();
  AddBox(state, "Box");
  ui::AddPart(state, "Second");
  Save(state, lob);
  const fs::path features = lob / "parts" / "Part 1" / "features";
  REQUIRE(fs::exists(features / "1-box.json"));

  SECTION("an id no index lists opens, and says what it left out") {
    std::ofstream(features / "99-refine.json")
        << R"({"id": 99, "name": "refine", "type": "Refine"})" << "\n";
    auto loaded = ui::ReadProject(lob.string());
    REQUIRE(loaded);
    const auto json = loaded->drops.ToJson().dump();
    CHECK(json.find("99-refine.json") != std::string::npos);
  }
  SECTION("a second file claiming a listed id refuses, naming the stray") {
    // What a copy of an older checkout over this one leaves: the file an
    // older save wrote for id 1, beside the one the last save wrote.
    std::ofstream(features / "1-refine.json")
        << R"({"id": 1, "name": "refine", "type": "Refine"})" << "\n";
    auto loaded = ui::ReadProject(lob.string());
    REQUIRE_FALSE(loaded);
    INFO(loaded.error());
    CHECK(loaded.error().find("1-refine.json") != std::string::npos);
    if (GitVault::Available()) {
      CHECK(loaded.error().find("parts/Part 1/features/1-refine.json is not "
                                "in the project's history") !=
            std::string::npos);
      CHECK(loaded.error().find("git clean") != std::string::npos);
    }
  }
  SECTION("a document folder project.json does not list is not opened, and "
          "the next save removes it") {
    fs::copy(lob / "parts" / "Second", lob / "parts" / "Old",
             fs::copy_options::recursive);
    ui::AppState back = Fresh();
    std::string error;
    REQUIRE(ui::OpenProject(back, lob.string(), &error));
    CHECK(back.parts.size() == 2);
    ui::MarkProjectOpened(back, lob.string());
    Save(back, lob);
    CHECK_FALSE(fs::exists(lob / "parts" / "Old"));
  }
  RemoveTree(root);
}
