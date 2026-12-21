// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "core/Document.h"
#include "core/Feature.h" // BoxFeature
#include "core/features/DerivedFeature.h"
#include "remote/InputKeys.h"
#include "ui/AppActionsInternal.h" // SlotDoc
#include "ui/AppState.h"
#include "ui/DerivedActions.h"
#include "ui/DocumentSlots.h"
#include "ui/ProjectActions.h"
#include "ui/ProjectImport.h"
#include "ui/VariableActions.h"

#include <filesystem>
#include <string>
#include <unistd.h>

// import_parts: parts copied from a saved project into the open one
// (docs/modeling/README.md#importing-parts).

namespace fs = std::filesystem;
using Catch::Matchers::ContainsSubstring;

namespace {

fs::path Scratch(const char* name) {
  const fs::path p =
      fs::temp_directory_path() /
      ("lobole-import-" + std::to_string(::getpid()) + "-" + name);
  std::error_code ec;
  fs::remove_all(p, ec);
  fs::create_directories(p);
  return p;
}

ui::AppState Fresh(const char* first = "Part 1") {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  state.document->SetProjectSymbols(&state.projectSymbols);
  state.document->SetProjectParameters(&state.projectParameters);
  ui::EnsureParts(state, first);
  return state;
}

Document& Doc(ui::AppState& state, const std::string& name) {
  for (size_t i = 0; i < state.parts.size(); i++)
    if (state.parts[i].name == name) {
      Document* d = ui::SlotDoc(state, i);
      REQUIRE(d != nullptr);
      return *d;
    }
  FAIL("no part named " << name);
  throw 0;
}

uint64_t IdOf(const ui::AppState& state, const std::string& name) {
  for (const ui::PartSlot& s : state.parts)
    if (s.name == name)
      return s.id;
  return 0;
}

// A source project: "Bracket" (a box, a mass and a source), "Copy" (a
// Derived of Bracket) and "Reads L" (a variable of its own reading the
// project's L), saved to `lob`. Returns each part's input hash by name.
std::map<std::string, uint64_t> SaveSource(const fs::path& lob) {
  ui::AppState src = Fresh("Bracket");
  src.document->AddFeature(
      std::make_unique<BoxFeature>("Block", glm::vec3(0), 40, 20, 10));
  REQUIRE(src.document->Regenerate());
  src.document->SetPartMass({123.0, false, MassBasis::Measured, "weighed"});
  partsource::Source bought;
  bought.kind = partsource::Kind::Bought;
  bought.vendor = "Acme";
  bought.partNumber = "BR-1";
  src.document->SetPartSource(bought);

  ui::AddPart(src, "Copy");
  {
    auto d =
        std::make_unique<DerivedFeature>("Bracket copy", IdOf(src, "Bracket"));
    d->reference = false;
    REQUIRE(
        derived::TakeSnapshot(*d, Doc(src, "Bracket"), *src.document).empty());
    src.document->AddFeature(std::move(d));
    REQUIRE(src.document->Regenerate());
  }

  src.projectParameters.push_back({"L", "25", "", 0.0, {}});
  ui::SyncProjectScope(src);
  ui::AddPart(src, "Reads L");
  REQUIRE(src.document->SetParameter("w", "L * 2"));
  src.document->AddFeature(
      std::make_unique<BoxFeature>("Plate", glm::vec3(0), 10, 10, 2));
  REQUIRE(src.document->Regenerate());

  std::string err;
  REQUIRE(ui::SaveProject(src, lob.string(), &err));
  INFO(err);
  std::map<std::string, uint64_t> keys;
  for (const char* n : {"Bracket", "Copy", "Reads L"})
    keys[n] = remote::PartKey(Doc(src, n));
  return keys;
}

// What a refusal must leave as it was.
struct World {
  std::vector<std::string> names;
  uint64_t next = 0;
  int active = 0;
  std::vector<std::string> folders;
  bool operator==(const World&) const = default;
};
World Of(const ui::AppState& s) {
  World w;
  for (const ui::PartSlot& p : s.parts)
    w.names.push_back(p.name);
  w.next = s.nextPartId;
  w.active = s.activePart;
  w.folders = s.tabFolders;
  return w;
}

} // namespace

TEST_CASE("import_parts copies parts with their bodies, mass and source, "
          "renumbering ids the open project used and moving a copy's "
          "source with it",
          "[import_parts][project]") {
  const fs::path dir = Scratch("copy");
  const fs::path lob = dir / "source.lob";
  const auto keys = SaveSource(lob);

  ui::AppState dst = Fresh();
  dst.document->AddFeature(
      std::make_unique<BoxFeature>("Mine", glm::vec3(0), 5, 5, 5));
  REQUIRE(dst.document->Regenerate());
  ui::AddPart(dst, "Gone");
  std::string why;
  REQUIRE(ui::DeletePart(dst, 1, &why)); // id 2 was used, and is not reused
  ui::SetActivePart(dst, 0);
  REQUIRE(dst.nextPartId == 3);

  const auto got = ui::ImportParts(dst, lob.string(), {"Copy", "Bracket"});
  REQUIRE(got.has_value());
  REQUIRE(got->size() == 2);
  CHECK(dst.activePart == 0); // the tab in front stays in front
  CHECK(IdOf(dst, "Copy") == 3);
  CHECK(IdOf(dst, "Bracket") == 4);
  CHECK((*got)[0].fromId == 2);
  CHECK((*got)[1].fromId == 1);
  CHECK(dst.nextPartId == 5);

  Document& bracket = Doc(dst, "Bracket");
  CHECK(bracket.GetPartMass().massG == 123.0);
  CHECK(bracket.PartSource().vendor == "Acme");
  CHECK(bracket.GetBodies().size() == 1);
  CHECK_FALSE((*got)[1].rebuilt); // read from its baked geometry
  CHECK(remote::PartKey(bracket) == keys.at("Bracket"));

  Document& copy = Doc(dst, "Copy");
  const auto* d =
      dynamic_cast<const DerivedFeature*>(copy.GetFeatures().front().get());
  REQUIRE(d != nullptr);
  CHECK(d->sourcePart == 4); // followed its source to its new id
  CHECK(d->GetError().empty());
  CHECK(remote::PartKey(copy) == keys.at("Copy"));
  CHECK_FALSE(ui::DerivedStale(dst, *d, &copy).value_or(true));

  // Saved and opened again, each part is the part it was.
  const fs::path again = dir / "dest.lob";
  std::string err;
  REQUIRE(ui::SaveProject(dst, again.string(), &err));
  ui::AppState re = Fresh();
  REQUIRE(ui::OpenProject(re, again.string(), &err));
  CHECK(re.openRebuiltParts == 0);
  CHECK(remote::PartKey(Doc(re, "Bracket")) == keys.at("Bracket"));
  CHECK(remote::PartKey(Doc(re, "Copy")) == keys.at("Copy"));
  CHECK(IdOf(re, "Bracket") == 4);
  fs::remove_all(dir);
}

TEST_CASE("import_parts keeps an id the open project never handed out",
          "[import_parts][project]") {
  const fs::path dir = Scratch("keep");
  const fs::path lob = dir / "source.lob";
  SaveSource(lob);
  ui::AppState dst = Fresh(); // id 1 used, the allocator at 2
  const auto got = ui::ImportParts(dst, lob.string(), {"Copy", "Bracket"});
  REQUIRE(got.has_value());
  CHECK(IdOf(dst, "Copy") == 2); // its own
  CHECK(IdOf(dst, "Bracket") == 3);
  const auto* d = dynamic_cast<const DerivedFeature*>(
      Doc(dst, "Copy").GetFeatures().front().get());
  REQUIRE(d != nullptr);
  CHECK(d->sourcePart == 3);
  CHECK(dst.nextPartId == 4);
  fs::remove_all(dir);
}

TEST_CASE("import_parts refuses, changing nothing, what it cannot copy as it "
          "is",
          "[import_parts][project]") {
  const fs::path dir = Scratch("refuse");
  const fs::path lob = dir / "source.lob";
  SaveSource(lob);
  ui::AppState dst = Fresh("Bracket");
  const World before = Of(dst);
  const auto refused = [&](const std::vector<std::string>& names,
                           const std::string& needle,
                           const std::string& path = {}) {
    const auto got =
        ui::ImportParts(dst, path.empty() ? lob.string() : path, names);
    REQUIRE_FALSE(got.has_value());
    CHECK_THAT(got.error(), ContainsSubstring(needle));
    CHECK(Of(dst) == before);
  };
  // A name the file does not hold: the refusal names the parts it does.
  refused({"Nope"}, "its parts are 'Bracket', 'Copy' and 'Reads L'");
  // A name the open project has.
  refused({"Bracket"}, "already has a document named 'Bracket'");
  refused({"Copy", "Copy"}, "listed twice");
  refused({}, "names no part");
  // A copy without its source.
  refused({"Copy"}, "copies from 'Bracket', which `parts` does not list");
  // A project variable missing here, then here with another value.
  refused({"Reads L"}, "the project variable 'L'");
  dst.projectParameters.push_back({"L", "30", "", 0.0, {}});
  ui::SyncProjectScope(dst);
  const World withL = Of(dst);
  const auto got = ui::ImportParts(dst, lob.string(), {"Reads L"});
  REQUIRE_FALSE(got.has_value());
  CHECK_THAT(got.error(), ContainsSubstring("another part"));
  CHECK(Of(dst) == withL);
  refused({"x"}, "does not exist", (dir / "missing.lob").string());
  // The same value: accepted, and it reads the open project's L.
  dst.projectParameters.back().expression = "25";
  ui::SyncProjectScope(dst);
  REQUIRE(ui::ImportParts(dst, lob.string(), {"Reads L"}).has_value());
  CHECK(Doc(dst, "Reads L").Symbols().at("w") == 50.0);
  fs::remove_all(dir);
}
