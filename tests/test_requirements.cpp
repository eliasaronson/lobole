// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Design requirements: the model, its saved form and its states
// (docs/requirements/README.md). Measuring goes through the RPC handlers
// and is tested over the RPC (tests/requirements_smoke.py); this pins what
// needs no app: the vocabulary and its refusals, the five states, the saved
// form in both places a project keeps it, and the old clearance assertions
// loading as requirements.

#include "TestPaths.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/InputHash.h"
#include "core/Occurrence.h"
#include "core/Receipt.h"
#include "core/Requirements.h"
#include "core/fem/FemStudy.h"
#include "core/fem/SimDocument.h"
#include "core/io/ReadContext.h"
#include "core/io/Serialization.h"
#include "remote/RemoteRequirements.h"
#include "remote/RpcErrors.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/BackgroundJobs.h"
#include "ui/DocumentSlots.h"
#include "ui/ProjectActions.h"
#include "ui/RequirementsPanel.h"
#include "ui/SimRunActions.h"
#include "ui/VariableActions.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>

using Catch::Matchers::ContainsSubstring;
using nlohmann::json;

namespace {

req::Requirement Mass(double lo, double hi) {
  req::Requirement r;
  r.id = 3;
  r.name = "mass";
  r.source = "the head must stay carryable";
  r.measure = {{"kind", "mass"}, {"document", 1}};
  r.bound = req::BoundFromJson({{"kind", "within"}, {"min", lo}, {"max", hi}});
  return r;
}

std::string Refusal(const json& measure, const json& bound) {
  try {
    req::Validate(measure, req::BoundFromJson(bound));
  } catch (const std::exception& e) {
    return e.what();
  }
  return "";
}

} // namespace

TEST_CASE("an unknown measure or bound is refused, naming the accepted ones",
          "[requirements]") {
  CHECK_THAT(Refusal({{"kind", "stress"}, {"document", 1}}, {{"kind", "pass"}}),
             ContainsSubstring("accepted: study_probe, study_result"));
  CHECK_THAT(Refusal({{"kind", "mass"}, {"document", 1}},
                     {{"kind", "under"}, {"value", 1}}),
             ContainsSubstring("accepted: at_most, at_least, within, pass"));
  CHECK_THAT(Refusal({{"kind", "mass"}, {"part", 1}},
                     {{"kind", "at_most"}, {"value", 1}}),
             ContainsSubstring("unknown key 'part' (accepted: document, "
                               "group, occurrences, excluding)"));
  CHECK_THAT(Refusal({{"kind", "mass"}}, {{"kind", "at_most"}, {"value", 1}}),
             ContainsSubstring("needs `document`"));
  // A number is bounded, a verdict passes.
  CHECK_THAT(Refusal({{"kind", "mass"}, {"document", 1}}, {{"kind", "pass"}}),
             ContainsSubstring("is a number"));
  CHECK_THAT(Refusal({{"kind", "check_literals"}},
                     {{"kind", "at_most"}, {"value", 0}}),
             ContainsSubstring("is a verdict"));
  CHECK_THAT(Refusal({{"kind", "mass"}, {"document", 1}},
                     {{"kind", "within"}, {"min", 5}, {"max", 1}}),
             ContainsSubstring("min is above max"));
  CHECK_THAT(Refusal({{"kind", "contact"},
                      {"document", 1},
                      {"a", 2},
                      {"b", 2},
                      {"expect", "touching"}},
                     {{"kind", "pass"}}),
             ContainsSubstring("cannot clear itself"));
  // A side is an id or an id chain into a sub-assembly, never names
  // (docs/requirements/README.md#pairs-of-occurrences).
  CHECK(
      Refusal(
          {{"kind", "contained_in"}, {"document", 1}, {"a", "2/17"}, {"b", 3}},
          {{"kind", "at_most"}, {"value", 0}})
          .empty());
  CHECK(req::OccurrenceChain("2/17", "a") == std::vector<uint64_t>{2, 17});
  for (const char* bad : {"Unit/Pod", "2//17", "/2", "2/", ""})
    CHECK_THAT(
        Refusal({{"kind", "clearance"}, {"document", 1}, {"a", bad}, {"b", 3}},
                {{"kind", "at_least"}, {"value", 0}}),
        ContainsSubstring("ids, not names"));
  CHECK_THAT(Refusal({{"kind", "seal"}, {"document", 1}, {"a", "2"}, {"b", 2}},
                     {{"kind", "at_least"}, {"value", 0}}),
             ContainsSubstring("cannot clear itself"));
  CHECK_THAT(
      Refusal({{"kind", "clearance"}, {"document", 1}, {"a", "2/17"}, {"b", 2}},
              {{"kind", "at_least"}, {"value", 0}}),
      ContainsSubstring("overlap"));
  CHECK_THAT(Refusal({{"kind", "contact"},
                      {"document", 1},
                      {"a", 2},
                      {"b", 3},
                      {"expect", "near"}},
                     {{"kind", "pass"}}),
             ContainsSubstring("accepted: clear, touching, not_clashing"));
  CHECK_THAT(Refusal({{"kind", "study_probe"}, {"document", 1}, {"study", 2}},
                     {{"kind", "at_most"}, {"value", 1}}),
             ContainsSubstring("exactly one of the two"));
  CHECK(Refusal({{"kind", "study_probe"},
                 {"document", 1},
                 {"study", 2},
                 {"readings", {{"p", {{"face", "Face1"}}}}},
                 {"expression", "p_tx * 2"}},
                {{"kind", "at_most"}, {"value", "lens_max"}})
            .empty());
  // A bearing's bore is a number, over named occurrences.
  CHECK(Refusal({{"kind", "bearing_bore"},
                 {"document", 1},
                 {"occurrences", nlohmann::json::array({4, 5})}},
                {{"kind", "at_least"}, {"value", "shaft_d_min"}})
            .empty());
  CHECK_THAT(Refusal({{"kind", "bearing_bore"},
                      {"document", 1},
                      {"occurrences", nlohmann::json::array({4})}},
                     {{"kind", "pass"}}),
             ContainsSubstring("is a number"));
  CHECK_THAT(Refusal({{"kind", "bearing_bore"},
                      {"document", 1},
                      {"occurrences", nlohmann::json::array()}},
                     {{"kind", "at_least"}, {"value", 15}}),
             ContainsSubstring("non-empty list of bearing occurrence ids"));
  CHECK_THAT(Refusal({{"kind", "bearing_bore"},
                      {"document", 1},
                      {"occurrences", nlohmann::json::array({"6002"})}},
                     {{"kind", "at_least"}, {"value", 15}}),
             ContainsSubstring("occurrence ids"));
  CHECK_THAT(Refusal({{"kind", "bearing_bore"}, {"document", 1}},
                     {{"kind", "at_least"}, {"value", 15}}),
             ContainsSubstring("needs `occurrences`"));
  // A section's area, on ONE stated plane.
  CHECK(Refusal({{"kind", "section_area"},
                 {"document", 1},
                 {"of", "enclosed"},
                 {"base_plane", "xy"},
                 {"offset", 1200},
                 {"bodies", {"South wall", 4}}},
                {{"kind", "within"}, {"min", 1.1e8}, {"max", 1.2e8}})
            .empty());
  CHECK(Refusal({{"kind", "section_area"},
                 {"document", 1},
                 {"of", "material"},
                 {"origin", {0, 0, 5}},
                 {"normal", {0, 0, 1}}},
                {{"kind", "at_most"}, {"value", 10}})
            .empty());
  const json plane{{"kind", "section_area"},
                   {"document", 1},
                   {"of", "enclosed"},
                   {"base_plane", "xy"},
                   {"offset", 5}};
  const json atLeast{{"kind", "at_least"}, {"value", 1}};
  CHECK_THAT(Refusal(plane, {{"kind", "pass"}}),
             ContainsSubstring("is a number"));
  json m = plane;
  m["of"] = "inside";
  CHECK_THAT(Refusal(m, atLeast),
             ContainsSubstring("accepted: material, enclosed"));
  m = plane;
  m["base_plane"] = "top";
  CHECK_THAT(Refusal(m, atLeast), ContainsSubstring("accepted: xy, xz, yz"));
  m = plane;
  m.erase("offset");
  CHECK_THAT(Refusal(m, atLeast), ContainsSubstring("needs `offset`"));
  m = plane;
  m["origin"] = {0, 0, 0};
  CHECK_THAT(Refusal(m, atLeast), ContainsSubstring("exactly one"));
  m = plane;
  m.erase("of");
  CHECK_THAT(Refusal(m, atLeast), ContainsSubstring("needs `of`"));
  m = {{"kind", "section_area"},
       {"document", 1},
       {"of", "material"},
       {"origin", {0, 0, 0}}};
  CHECK_THAT(Refusal(m, atLeast), ContainsSubstring("`normal` is missing"));
  m["normal"] = {0, 0, 0};
  CHECK_THAT(Refusal(m, atLeast), ContainsSubstring("not zero"));
  m = plane;
  m["bodies"] = json::array();
  CHECK_THAT(Refusal(m, atLeast), ContainsSubstring("non-empty list"));
  m["bodies"] = {1.5};
  CHECK_THAT(Refusal(m, atLeast), ContainsSubstring("not 1.5"));

  // line_of_sight: numeric count (0 failing), stable occurrence ids/chains.
  const json los{{"kind", "line_of_sight"},
                 {"document", 1},
                 {"from", {{"points_mm", {{100, 0, 0}}}}},
                 {"to", {{"occurrence", 2}}},
                 {"expect", "clear"}};
  CHECK(Refusal(los, {{"kind", "at_most"}, {"value", 0}}).empty());
  CHECK_THAT(Refusal(los, {{"kind", "pass"}}),
             ContainsSubstring("is a number"));
  json badLos = los;
  badLos["expect"] = "maybe";
  CHECK_THAT(Refusal(badLos, {{"kind", "at_most"}, {"value", 0}}),
             ContainsSubstring("accepted: clear, blocked"));
  CHECK(Refusal({{"kind", "line_of_sight"},
                 {"document", 1},
                 {"from", {{"points_mm", {{100, 0, 0}}}}},
                 {"to", {{"occurrence", 2}}},
                 {"expect", "blocked"},
                 {"by", {3}}},
                {{"kind", "at_most"}, {"value", 0}})
            .empty());
  badLos = los;
  badLos["by"] = {3};
  CHECK_THAT(Refusal(badLos, {{"kind", "at_most"}, {"value", 0}}),
             ContainsSubstring("only accepted when `expect` is 'blocked'"));
  badLos = los;
  badLos["to"] = {{"occurrence", "Lamp"}};
  CHECK_THAT(Refusal(badLos, {{"kind", "at_most"}, {"value", 0}}),
             ContainsSubstring("ids, not names"));
}

TEST_CASE("a measure key of the wrong type is refused by its own name",
          "[requirements]") {
  // nlohmann's own answer named neither the field nor what goes in it:
  // "type must be number, but is string" for document: "Garden shed".
  CHECK_THAT(Refusal({{"kind", "mass"}, {"document", "Garden shed"}},
                     {{"kind", "at_most"}, {"value", 1}}),
             ContainsSubstring("`measure.document` is the id of the "
                               "part|assembly it measures (list_parts), not "
                               "its name"));
  CHECK_THAT(Refusal({{"kind", "study_result"},
                      {"document", 1},
                      {"study", "Load case"},
                      {"quantity", "max_von_mises"}},
                     {{"kind", "at_most"}, {"value", 1}}),
             ContainsSubstring("`measure.study` is a study id"));
  CHECK_THAT(Refusal({{"kind", "check_seat"},
                      {"document", 1},
                      {"occurrences", {2}},
                      {"allow_unverified", "yes"}},
                     {{"kind", "pass"}}),
             ContainsSubstring("`measure.allow_unverified` is true or false"));
  CHECK_THAT(Refusal({{"kind", "section_area"},
                      {"document", 1},
                      {"of", "enclosed"},
                      {"base_plane", "xy"},
                      {"offset", "2340"}},
                     {{"kind", "at_least"}, {"value", 1}}),
             ContainsSubstring("`measure.offset` is a number"));
  CHECK_THAT(Refusal({{"kind", "check_literals"}, {"documents", {1, "x"}}},
                     {{"kind", "pass"}}),
             ContainsSubstring("`measure.documents` lists part ids"));
}

TEST_CASE("a requirement's state: only current evidence is a pass",
          "[requirements]") {
  req::Requirement r = Mass(100, 200);
  CHECK(req::StateOf(r, "", 42) == "unchecked");

  r.evidence.taken = true;
  r.evidence.revision = r.revision;
  r.evidence.inputHash = 42;
  r.evidence.value = 150;
  r.evidence.pass = req::Holds(r.bound, 150, 0, 100, 200);
  CHECK(req::StateOf(r, "", 42) == "pass");
  // The model moved: the hash of what it would measure is not the one it
  // measured.
  CHECK(req::StateOf(r, "", 43) == "stale");
  // A reference that is gone is unresolved whatever the evidence said.
  CHECK(req::StateOf(r, "document 1 is gone", 42) == "unresolved");
  // An edit leaves evidence of the old revision: unchecked, not pass.
  r.revision = 2;
  CHECK(req::StateOf(r, "", 42) == "unchecked");
  r.revision = 1;
  r.evidence.pass = req::Holds(r.bound, 250, 0, 100, 200);
  CHECK(req::StateOf(r, "", 42) == "fail");
  // A measure that could not be taken is not a fail and never a pass.
  r.evidence.error = "the study failed";
  CHECK(req::StateOf(r, "", 42) == "unresolved");
}

TEST_CASE("bounds hold as stated", "[requirements]") {
  const req::Bound most =
      req::BoundFromJson({{"kind", "at_most"}, {"value", 2}});
  CHECK(req::Holds(most, 2.0, 2.0, 0, 0));
  CHECK_FALSE(req::Holds(most, 2.0001, 2.0, 0, 0));
  const req::Bound least =
      req::BoundFromJson({{"kind", "at_least"}, {"value", "run_gap / 2"}});
  CHECK(least.value.expr == "run_gap / 2");
  CHECK(req::Holds(least, 0.6, 0.6, 0, 0));
  CHECK_FALSE(req::Holds(least, 0.5, 0.6, 0, 0));
  CHECK_FALSE(req::Holds(most, std::nan(""), 2.0, 0, 0));
}

TEST_CASE("the saved form round-trips, evidence and expressions included",
          "[requirements]") {
  req::Requirement r = Mass(100, 200);
  r.bound = req::BoundFromJson(
      {{"kind", "within"}, {"min", "head_min_g"}, {"max", 200}});
  r.revision = 4;
  r.evidence.taken = true;
  r.evidence.value = 151.5;
  r.evidence.unit = "g";
  r.evidence.pass = true;
  r.evidence.inputHash = 0xfedcba9876543210ull;
  r.evidence.revision = 4;
  r.evidence.limitMin = 120;
  r.evidence.limitMax = 200;
  const json j = req::ToJson(r);
  CHECK(j.at("evidence").at("input_hash") == "0xfedcba9876543210");
  const req::Requirement back = req::FromJson(j);
  CHECK(req::ToJson(back) == j);
  CHECK(back.bound.min.expr == "head_min_g");
  CHECK(back.evidence.inputHash == r.evidence.inputHash);

  // A file naming a measure this build does not know does not load as
  // something else.
  json bad = j;
  bad["measure"]["kind"] = "massive";
  CHECK_THROWS_WITH(req::FromJson(bad), ContainsSubstring("massive"));
  // Evidence holding a detail its measure does not write (a mass writes
  // none) is the record of a check this build cannot read: dropped and
  // reported, naming the requirement, and the row is unchecked
  // (docs/scripting/rpc.md#a-requirements-detail).
  json stray = j;
  stray["evidence"]["detail"] = {{"bodies", 3}};
  {
    readctx::CollectDrops collect;
    const req::Requirement dropped = req::FromJson(stray);
    CHECK_FALSE(dropped.evidence.taken);
    CHECK(req::ToJson(dropped).contains("evidence") == false);
    const readctx::LoadReport report = collect.Take();
    REQUIRE(report.drops.size() == 1);
    CHECK(report.drops[0].derived);
    CHECK_THAT(report.drops[0].reason,
               ContainsSubstring("requirement 3 'mass'") &&
                   ContainsSubstring("writes no detail"));
  }
  // A key the kind's struct does not hold is named.
  json old = j;
  old["measure"] = {{"kind", "expression"}, {"expression", "1"}};
  old["bound"] = {{"kind", "at_least"}, {"value", 0}};
  old["evidence"]["detail"] = {
      {"scope", "project"}, {"inputs", json::object()}, {"worst_input", "od"}};
  {
    readctx::CollectDrops collect;
    CHECK_FALSE(req::FromJson(old).evidence.taken);
    const readctx::LoadReport report = collect.Take();
    REQUIRE(report.drops.size() == 1);
    CHECK_THAT(report.drops[0].reason,
               ContainsSubstring("`worst_input`") &&
                   ContainsSubstring("expression measure"));
  }
  // And what the measure does write loads with its evidence.
  old["evidence"]["detail"].erase("worst_input");
  CHECK(req::FromJson(old).evidence.taken);
  json dup = json::array({j, j});
  CHECK_THROWS_WITH(req::ListFromJson(dup), ContainsSubstring("share id"));
}

TEST_CASE("a lone part's file carries the project's requirements",
          "[requirements][serialization]") {
  namespace fs = std::filesystem;
  const fs::path dir = fs::temp_directory_path() / "designer_req_lone";
  fs::create_directories(dir);
  const fs::path path = dir / "part.json";
  Document doc;
  doc.SetRequirementsRaw(req::ListToJson({Mass(1, 2)}));
  REQUIRE(DocumentIO::Save(doc, path.string()));
  auto back = DocumentIO::Load(path.string());
  REQUIRE(back);
  const auto list = req::ListFromJson((*back)->GetRequirementsRaw());
  REQUIRE(list.size() == 1);
  CHECK(list[0].name == "mass");
  CHECK(list[0].source == "the head must stay carryable");

  // Refused on load, naming it, rather than read as another measure.
  std::ifstream in(path);
  json j;
  in >> j;
  in.close();
  j["requirements"][0]["measure"]["kind"] = "massive";
  std::ofstream(path) << j.dump();
  auto refused = DocumentIO::Load(path.string());
  REQUIRE_FALSE(refused);
  CHECK_THAT(refused.error(), ContainsSubstring("massive"));
  fs::remove_all(dir);
}

TEST_CASE("an assembly's saved clearance assertions load as requirements",
          "[requirements][assembly]") {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  ui::AddAssembly(state, "Planetary");
  auto golden = DocumentIO::LoadAssembly(
      (std::filesystem::path(TestSourceDir()) /
       "tests/golden/assembly/v100-clearance-assertions.json")
          .string());
  REQUIRE(golden);
  REQUIRE((*golden)->GetAssertions().size() == 2);
  state.assembly = std::move(*golden);
  const uint64_t asmId = state.parts[state.activePart].id;

  ui::AdoptAssertionsAsRequirements(state);
  CHECK(state.assembly->GetAssertions().empty());
  REQUIRE(state.requirements.size() == 2);
  const req::Requirement& r = state.requirements[0];
  CHECK(r.name == "carrier to planet");
  CHECK(r.Kind() == "clearance");
  CHECK(r.Document() == asmId);
  CHECK(r.measure.at("a") == 1);
  CHECK(r.measure.at("b") == 2);
  CHECK(r.measure.at("mode") == "mesh");
  CHECK(r.bound.kind == "at_least");
  CHECK(r.bound.value == 2.0);
  CHECK(r.source == "room for the retaining clip");
  // Its old verdict was keyed on another hash: not carried as evidence.
  CHECK_FALSE(r.evidence.taken);
  CHECK(state.requirements[1].measure.at("mode") == "exact");
  CHECK(state.requirements[1].id != r.id);
  CHECK(state.nextRequirementId > state.requirements[1].id);
  CHECK(state.projectMetaDirty);
}

// ---- The `expression` measure (docs/requirements/README.md#expression) ----

namespace {

struct ReqApp {
  ui::AppState state;
  ReqApp() {
    state.document = std::make_unique<Document>();
    state.commands = std::make_unique<CommandStack>();
    ui::EnsureParts(state);
  }
  json Call(const std::string& method, const json& params) {
    remote::RpcParams p{params};
    auto r = remote::HandleRequirementsRpc(state, method, p);
    REQUIRE(r.has_value());
    return *r;
  }
  std::string Refusal(const std::string& method, const json& params) {
    try {
      Call(method, params);
    } catch (const std::exception& e) {
      return e.what();
    }
    return "";
  }
  json Row(uint64_t id) {
    // Named: a range-for over Call(...).at(...) iterates a temporary that is
    // gone before the loop starts, until C++23's P2718 (GCC 15). On GCC 13
    // (Ubuntu 24.04) it read freed memory and found no row.
    const json listed = Call("list_requirements", json::object());
    for (const json& r : listed.at("requirements"))
      if (r.at("id") == id)
        return r;
    FAIL("no requirement " << id);
    return {};
  }
  uint64_t Add(const std::string& name, const json& measure,
               const json& bound) {
    return Call("add_requirement",
                {{"name", name}, {"measure", measure}, {"bound", bound}})
        .at("id")
        .get<uint64_t>();
  }
  uint64_t PartId() const { return state.parts[state.activePart].id; }
};

std::string Finding(const json& row) {
  std::string out;
  for (const std::string& l : req::FindingLines(row))
    out += l + "\n";
  return out;
}

} // namespace

TEST_CASE("an expression requirement over the project's variables passes and "
          "fails as the values move",
          "[requirements]") {
  ReqApp app;
  REQUIRE(ui::SetProjectVariable(app.state, "od", "18", ""));
  REQUIRE(ui::SetProjectVariable(app.state, "bore", "15", ""));
  const uint64_t id =
      app.Add("wall", {{"kind", "expression"}, {"expression", "od - bore"}},
              {{"kind", "at_least"}, {"value", 4}});
  // Measured as it is stated, no Check: microseconds.
  json row = app.Row(id);
  CHECK(row.at("state") == "fail");
  CHECK(row.at("value") == 3.0);
  CHECK(row.at("detail").at("inputs") == json{{"bore", 15.0}, {"od", 18.0}});
  CHECK_THAT(
      Finding(row),
      ContainsSubstring("od - bore = 3 mm (bore 15, od 18), must be >= 4 mm"));
  // The edit that thickens the wall moves it, and says so.
  REQUIRE(ui::SetProjectVariable(app.state, "od", "20", ""));
  const json moved = remote::RefreshExpressionRequirements(app.state);
  REQUIRE(moved.size() == 1);
  CHECK(moved[0].at("id") == id);
  CHECK(moved[0].at("state") == "pass");
  CHECK(moved[0].at("value") == 5.0);
  CHECK(app.Row(id).at("state") == "pass");
  // A bound may be an expression in the same scope.
  const uint64_t rel =
      app.Add("bore under od", {{"kind", "expression"}, {"expression", "bore"}},
              {{"kind", "at_most"}, {"value", "od - 5"}});
  CHECK(app.Row(rel).at("state") == "pass");
  CHECK(app.Row(rel).at("limit") == 15.0);
}

TEST_CASE("a part-scope expression reads the part as its features see it, "
          "configurations included",
          "[requirements][configurations]") {
  ReqApp app;
  REQUIRE(ui::SetProjectVariable(app.state, "depth", "9", ""));
  Document& doc = *app.state.document;
  REQUIRE(doc.SetParameter("lip", "depth / 3"));
  Configuration& deep = doc.AddConfiguration("Deep");
  deep.parameterOverrides.push_back({"depth", "15"});
  const uint64_t deepId = deep.id;
  const uint64_t part = app.PartId();
  const uint64_t inPart = app.Add(
      "lip",
      {{"kind", "expression"}, {"expression", "lip"}, {"document", part}},
      {{"kind", "at_most"}, {"value", 4}});
  const uint64_t inProject =
      app.Add("depth", {{"kind", "expression"}, {"expression", "depth"}},
              {{"kind", "at_most"}, {"value", 12}});
  const uint64_t inDeep = app.Add("lip, deep",
                                  {{"kind", "expression"},
                                   {"expression", "lip"},
                                   {"document", part},
                                   {"configuration", deepId}},
                                  {{"kind", "at_most"}, {"value", 4}});
  CHECK(app.Row(inPart).at("value") == 3.0);
  CHECK(app.Row(inDeep).at("value") == 5.0); // Deep, though base is active
  CHECK(app.Row(inDeep).at("state") == "fail");
  CHECK(app.Row(inDeep).at("detail").at("configuration") == "Deep");
  // Deep active: the part sees its override, the project does not.
  REQUIRE(doc.SetActiveConfiguration(deepId));
  remote::RefreshExpressionRequirements(app.state);
  CHECK(app.Row(inPart).at("value") == 5.0);
  CHECK(app.Row(inPart).at("state") == "fail");
  CHECK(app.Row(inProject).at("value") == 9.0);
  // `configuration: 0` reads the base while Deep is active.
  const uint64_t inBase = app.Add("lip, base",
                                  {{"kind", "expression"},
                                   {"expression", "lip"},
                                   {"document", part},
                                   {"configuration", 0}},
                                  {{"kind", "at_most"}, {"value", 4}});
  CHECK(app.Row(inBase).at("value") == 3.0);
  // A configuration the part lacks is refused naming the ones it has.
  CHECK_THAT(app.Refusal("add_requirement",
                         {{"name", "x"},
                          {"measure",
                           {{"kind", "expression"},
                            {"expression", "lip"},
                            {"document", part},
                            {"configuration", 999}}},
                          {"bound", {{"kind", "at_most"}, {"value", 1}}}}),
             ContainsSubstring("its configurations: 0 (base), " +
                               std::to_string(deepId) + " (Deep)"));
  CHECK_THAT(app.Refusal("add_requirement",
                         {{"name", "x"},
                          {"measure",
                           {{"kind", "expression"},
                            {"expression", "lip"},
                            {"configuration", deepId}}},
                          {"bound", {{"kind", "at_most"}, {"value", 1}}}}),
             ContainsSubstring("needs `document`"));
}

TEST_CASE("a table cell edited makes a lookup's expression move",
          "[requirements][variables]") {
  ReqApp app;
  lookuptable::Table t;
  t.name = "bearings";
  t.columns = {"d", "D"};
  t.rows.push_back({"6002", {15, 32}});
  REQUIRE(ui::SetProjectTable(app.state, t).empty());
  REQUIRE(ui::SetProjectVariable(app.state, "od", "40", ""));
  const uint64_t id =
      app.Add("wall",
              {{"kind", "expression"},
               {"expression", "od - lookup(\"bearings\", 6002, \"D\")"}},
              {{"kind", "at_least"}, {"value", 4}});
  CHECK(app.Row(id).at("value") == 8.0);
  t.rows[0].values[1] = 37;
  REQUIRE(ui::SetProjectTable(app.state, t).empty());
  const json moved = remote::RefreshExpressionRequirements(app.state);
  REQUIRE(moved.size() == 1);
  CHECK(moved[0].at("state") == "fail");
  CHECK(app.Row(id).at("value") == 3.0);
  // A table it reads cannot be deleted from under it.
  CHECK_THAT(ui::RemoveProjectTable(app.state, "bearings"),
             ContainsSubstring("requirement 'wall'"));
  CHECK_THAT(app.Refusal("add_requirement",
                         {{"name", "x"},
                          {"measure",
                           {{"kind", "expression"},
                            {"expression", "lookup(\"screws\", 3, \"d\")"}}},
                          {"bound", {{"kind", "at_most"}, {"value", 1}}}}),
             ContainsSubstring("looks up table 'screws'"));
}

TEST_CASE("an expression's names are held to its scope",
          "[requirements][variables]") {
  ReqApp app;
  REQUIRE(ui::SetProjectVariable(app.state, "od", "18", ""));
  REQUIRE(ui::SetProjectVariable(app.state, "bore", "15", ""));
  const json bound{{"kind", "at_least"}, {"value", 4}};
  // Refused when stated: an unknown name names the variables there are, a
  // formula that does not compile says where.
  CHECK_THAT(
      app.Refusal(
          "add_requirement",
          {{"name", "x"},
           {"measure", {{"kind", "expression"}, {"expression", "od - bor"}}},
           {"bound", bound}}),
      ContainsSubstring("'bor', which is not a variable of the project "
                        "(its variables: bore, od)"));
  CHECK_THAT(app.Refusal("add_requirement",
                         {{"name", "x"},
                          {"measure",
                           {{"kind", "expression"}, {"expression", "od - "}}},
                          {"bound", bound}}),
             ContainsSubstring("does not read"));
  CHECK_THAT(
      app.Refusal("add_requirement",
                  {{"name", "x"},
                   {"measure", {{"kind", "expression"}, {"expression", "od"}}},
                   {"bound", {{"kind", "at_least"}, {"value", "odd"}}}}),
      ContainsSubstring("bound.value 'odd' reads 'odd'"));

  const uint64_t id = app.Add(
      "wall", {{"kind", "expression"}, {"expression", "od - bore"}}, bound);
  // A rename rewrites it; a delete is refused naming it.
  REQUIRE(ui::RenameProjectVariable(app.state, "bore", "seat_d"));
  CHECK(app.Row(id).at("measure").at("expression") == "od - seat_d");
  CHECK(app.Row(id).at("state") == "fail");
  REQUIRE(ui::UndoProjectVars(app.state));
  CHECK(app.Row(id).at("measure").at("expression") == "od - bore");
  std::vector<std::string> refs;
  CHECK_FALSE(ui::RemoveProjectVariable(app.state, "bore", &refs));
  REQUIRE(refs.size() == 1);
  CHECK(refs[0] == "requirement 'wall'");
  // A name that goes anyway (a merge) reads unresolved, naming it: never 0.
  std::erase_if(app.state.projectParameters,
                [](const Parameter& p) { return p.name == "bore"; });
  ui::SyncProjectScope(app.state);
  json row = app.Row(id);
  CHECK(row.at("state") == "unresolved");
  CHECK(row.at("note") == "variable 'bore' is not in the project");
  // An evaluation error is unresolved with the evaluator's message.
  REQUIRE(ui::SetProjectVariable(app.state, "bore", "0", ""));
  const uint64_t ratio = app.Add(
      "ratio", {{"kind", "expression"}, {"expression", "od / bore"}}, bound);
  row = app.Row(ratio);
  CHECK(row.at("state") == "unresolved");
  CHECK_THAT(row.at("note").get<std::string>(),
             ContainsSubstring("division by zero"));
  CHECK_FALSE(row.contains("value"));
}

TEST_CASE("a part-local variable a requirement reads is renamed with it and "
          "kept from deletion",
          "[requirements][variables]") {
  ReqApp app;
  Document& doc = *app.state.document;
  REQUIRE(doc.SetParameter("lip", "3"));
  const uint64_t id = app.Add("lip",
                              {{"kind", "expression"},
                               {"expression", "lip * 2"},
                               {"document", app.PartId()}},
                              {{"kind", "at_most"}, {"value", 8}});
  REQUIRE(ui::RenamePartVariable(app.state, doc, "lip", "rim"));
  CHECK(app.Row(id).at("measure").at("expression") == "rim * 2");
  std::vector<std::string> refs;
  CHECK_FALSE(ui::RemovePartVariable(app.state, doc, "rim", &refs));
  CHECK(refs == std::vector<std::string>{"requirement 'lip'"});
  // The part removed: the requirement reads unresolved, saying why.
  ui::AddPart(app.state, "Other");
  REQUIRE(ui::DeletePart(app.state, 0));
  CHECK(app.Row(id).at("state") == "unresolved");
  CHECK_THAT(app.Row(id).at("note").get<std::string>(),
             ContainsSubstring("is gone"));
}

TEST_CASE("the expression golden round-trips with its evidence",
          "[requirements][serialization]") {
  auto golden =
      DocumentIO::Load((std::filesystem::path(TestSourceDir()) /
                        "tests/golden/v189-expression-requirement.json")
                           .string());
  REQUIRE(golden);
  const auto list = req::ListFromJson((*golden)->GetRequirementsRaw());
  REQUIRE(list.size() == 2);
  CHECK(list[0].Kind() == "expression");
  CHECK(list[0].evidence.detail.at("inputs").at("od") == 18.0);
  CHECK(list[1].measure.at("configuration") == 7);
  CHECK(list[1].bound.max.expr == "od + 12");
  CHECK(list[1].evidence.limitMax == 30.0);
  for (const req::Requirement& r : list)
    CHECK(req::ToJson(req::FromJson(req::ToJson(r))) == req::ToJson(r));
}

// A table of requirements on one assembly reads its key once per change of
// the model, not once a row, and not once a frame: the FS car's panel took
// every row's key, a walk of the whole assembly each, and stalled the frame
// 6 s. Counted, not timed (docs/ui/testing.md#tests-that-time-things). The
// rows still go stale when the model moves.
TEST_CASE("A requirements table keys its assembly once per change, and still "
          "goes stale after an edit",
          "[requirements][assembly]") {
  ReqApp app;
  ui::AppState& state = app.state;
  state.document->AddFeature(std::make_unique<BoxFeature>(
      "Block", glm::dvec3(0, 0, 0), 10.0, 10.0, 10.0));
  state.document->Regenerate();
  const uint64_t part = app.PartId();
  ui::AddAssembly(state, "Rig");
  const uint64_t asmId = state.parts[state.activePart].id;
  Occurrence o;
  o.name = "Block";
  o.partId = part;
  o.fixed = true;
  const uint64_t occ = state.assembly->AddOccurrence(o);
  constexpr int kRows = 40;
  std::vector<uint64_t> ids;
  for (int i = 0; i < kRows; i++)
    ids.push_back(app.Add("light " + std::to_string(i),
                          {{"kind", "mass"}, {"document", asmId}},
                          {{"kind", "at_most"}, {"value", 1e6}}));

  // As if checked now: evidence under the current input hash.
  for (req::Requirement& r : state.requirements) {
    r.evidence.taken = true;
    r.evidence.value = 1.0;
    r.evidence.pass = true;
    r.evidence.inputHash = remote::testing::RequirementInputHash(state, r.id);
    r.evidence.revision = r.revision;
  }
  const uint64_t before = remote::testing::AssemblyKeysTaken();
  json rows = remote::RequirementRows(state);
  CHECK(remote::testing::AssemblyKeysTaken() - before <= 1);
  REQUIRE(rows.at("requirements").size() == kRows);
  for (const json& row : rows.at("requirements"))
    CHECK(row.at("state") == "pass");
  // Again and again, as frames ask, with nothing changed: no more keys.
  const uint64_t once = remote::testing::AssemblyKeysTaken();
  for (int frame = 0; frame < 30; frame++)
    rows = remote::RequirementRows(state);
  CHECK(remote::testing::AssemblyKeysTaken() == once);

  // The block moved: one key for the new model, and every row is stale.
  state.assembly->FindById(occ)->position = {5, 0, 0};
  state.assembly->BumpVersion();
  rows = remote::RequirementRows(state);
  CHECK(remote::testing::AssemblyKeysTaken() - once == 1);
  for (const json& row : rows.at("requirements"))
    CHECK(row.at("state") == "stale");

  // An edit of a part the assembly does not place reads nothing of it: no
  // key, though every mutating call asks for one before and after it.
  const uint64_t moved = remote::testing::AssemblyKeysTaken();
  ui::AddPart(state, "Elsewhere");
  for (int edit = 0; edit < 3; edit++) {
    state.document->AddFeature(std::make_unique<BoxFeature>(
        "Box", glm::dvec3(0, 0, 10.0 * edit), 5.0, 5.0, 5.0));
    state.document->Regenerate();
    rows = remote::RequirementRows(state);
  }
  CHECK(remote::testing::AssemblyKeysTaken() == moved);
}

// The memo knows an assembly by its InstanceId, not by its address alone:
// another assembly put where a freed one stood, at the same save stamp, is
// another assembly, and its key is its own. Moved into the same object here,
// which is what an allocator handing the freed address back amounts to.
TEST_CASE("Another assembly at a freed one's address and stamp gets its own "
          "key",
          "[requirements][assembly]") {
  ReqApp app;
  ui::AppState& state = app.state;
  state.document->AddFeature(std::make_unique<BoxFeature>(
      "Block", glm::dvec3(0, 0, 0), 10.0, 10.0, 10.0));
  state.document->Regenerate();
  const uint64_t part = app.PartId();
  ui::AddAssembly(state, "Rig");
  const uint64_t asmId = state.parts[state.activePart].id;
  Occurrence o;
  o.name = "Block";
  o.partId = part;
  o.fixed = true;
  state.assembly->AddOccurrence(o);
  const uint64_t id = app.Add("light", {{"kind", "mass"}, {"document", asmId}},
                              {{"kind", "at_most"}, {"value", 1e6}});
  for (req::Requirement& r : state.requirements) {
    r.evidence.taken = true;
    r.evidence.value = 1.0;
    r.evidence.pass = true;
    r.evidence.inputHash = remote::testing::RequirementInputHash(state, r.id);
    r.evidence.revision = r.revision;
  }
  REQUIRE(app.Row(id).at("state") == "pass");

  // The same block placed elsewhere, in a new assembly.
  AssemblyDocument other;
  o.position = {50, 0, 0};
  other.AddOccurrence(o);
  const AssemblyDocument* at = state.assembly.get();
  while (other.SaveStamp() < at->SaveStamp())
    other.BumpVersion();
  REQUIRE(other.SaveStamp() == at->SaveStamp());
  REQUIRE(other.InstanceId() != at->InstanceId());
  *state.assembly = std::move(other);
  REQUIRE(state.assembly.get() == at);
  CHECK(app.Row(id).at("state") == "stale");
}

// An assembly's key holds while its own documents do: moving its placement
// in ANOTHER assembly (a video posing the FS car in a scene, every frame)
// took the car's key again in the requirement refresh after the call, 60 ms
// of a 70 ms set_occurrence_transform. Counted, not timed.
TEST_CASE("An assembly's key is not taken again for an edit of another "
          "assembly that places it",
          "[requirements][assembly]") {
  ReqApp app;
  ui::AppState& state = app.state;
  state.document->AddFeature(std::make_unique<BoxFeature>(
      "Block", glm::dvec3(0, 0, 0), 10.0, 10.0, 10.0));
  state.document->Regenerate();
  const uint64_t part = app.PartId();
  ui::AddAssembly(state, "Car");
  const uint64_t carId = state.parts[state.activePart].id;
  Occurrence o;
  o.name = "Block";
  o.partId = part;
  o.fixed = true;
  state.assembly->AddOccurrence(o);
  const uint64_t id = app.Add("light", {{"kind", "mass"}, {"document", carId}},
                              {{"kind", "at_most"}, {"value", 1e6}});
  ui::AddAssembly(state, "Scene");
  Occurrence placed;
  placed.name = "car";
  placed.partId = carId;
  placed.refKind = OccurrenceRef::Assembly;
  const uint64_t occ = state.assembly->AddOccurrence(placed);
  for (req::Requirement& r : state.requirements) {
    r.evidence.taken = true;
    r.evidence.value = 1.0;
    r.evidence.pass = true;
    r.evidence.inputHash = remote::testing::RequirementInputHash(state, r.id);
    r.evidence.revision = r.revision;
  }
  (void)remote::RequirementRows(state);
  const uint64_t once = remote::testing::AssemblyKeysTaken();
  for (int frame = 0; frame < 5; frame++) {
    state.assembly->FindById(occ)->position = {100.0 * (frame + 1), 0, 0};
    state.assembly->BumpVersion();
    const json rows = remote::RequirementRows(state);
    CHECK(rows.at("requirements").at(0).at("state") == "pass");
  }
  CHECK(remote::testing::AssemblyKeysTaken() == once);

  // The part inside the car edited: its key is taken again, the row stale.
  for (size_t i = 0; i < state.parts.size(); i++)
    if (state.parts[i].id == part)
      ui::SetActivePart(state, i);
  state.document->AddFeature(std::make_unique<BoxFeature>(
      "Boss", glm::dvec3(0, 0, 10), 4.0, 4.0, 4.0));
  state.document->Regenerate();
  const json rows = remote::RequirementRows(state);
  CHECK(remote::testing::AssemblyKeysTaken() - once == 1);
  CHECK(app.Row(id).at("state") == "stale");
  (void)rows;
}

// The panel's rows read every placed body's digest for their input hashes,
// and the first of a session took them on the frame (2.2 s on the FS car).
// They are taken on a worker, from deep copies, while the rows read
// "checking"; then the rows are what list_requirements says. A COST check:
// the main thread computes no digest (docs/requirements/README.md#the-panel).
TEST_CASE("The requirements panel takes the bodies' digests off the frame",
          "[requirements][assembly]") {
  ReqApp app;
  ui::AppState& state = app.state;
  state.document->AddFeature(std::make_unique<BoxFeature>(
      "Block", glm::dvec3(0, 0, 0), 10.0, 20.0, 30.0));
  state.document->Regenerate();
  const uint64_t part = app.PartId();
  ui::AddAssembly(state, "Rig");
  const uint64_t asmId = state.parts[state.activePart].id;
  Occurrence o;
  o.name = "Block";
  o.partId = part;
  o.fixed = true;
  state.assembly->AddOccurrence(o);
  const uint64_t id = app.Add("light", {{"kind", "mass"}, {"document", asmId}},
                              {{"kind", "at_most"}, {"value", 1e6}});
  // Stating it took its hash once; a new body is one no hash has read.
  state.parts[0].doc->AddFeature(std::make_unique<BoxFeature>(
      "Second", glm::dvec3(40, 0, 0), 5.0, 5.0, 5.0));
  REQUIRE(state.parts[0].doc->Regenerate());
  const CADShape fresh = state.parts[0].doc->GetBodies().back().shape;
  REQUIRE_FALSE(inputhash::KnowsShapeDigest(fresh));
  remote::testing::SetPanelDigestMinimum(1);
  const size_t computed = inputhash::ShapeDigestsComputedOnThisThread();

  json rows = remote::testing::PanelRowsNow(state);
  REQUIRE(rows.at("requirements").size() == 1);
  CHECK(rows.at("requirements")[0].at("state") == "checking");
  CHECK(ui::BackgroundJobRunning(state, "requirements-digests"));
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(60);
  while (ui::BackgroundJobRunning(state, "requirements-digests") &&
         std::chrono::steady_clock::now() < deadline)
    ui::ReapBackgroundJobs(state);
  REQUIRE_FALSE(ui::BackgroundJobRunning(state, "requirements-digests"));
  CHECK(inputhash::KnowsShapeDigest(fresh));

  rows = remote::testing::PanelRowsNow(state);
  CHECK(rows.at("requirements")[0].at("state") == "unchecked");
  // No digest was computed here: the worker's are read.
  CHECK(inputhash::ShapeDigestsComputedOnThisThread() == computed);
  // The digest of the worker's deep copy is the shape's own.
  inputhash::Hasher memo, own;
  memo.Shape(fresh);
  own.U64(inputhash::ShapeDigestOf(fresh.GetShape()));
  CHECK(memo.Digest() == own.Digest());
  CHECK(remote::testing::RequirementInputHash(state, id) != 0);
  remote::testing::SetPanelDigestMinimum(0);
}

TEST_CASE("reported requirement validation and refusals name what is accepted",
          "[requirements]") {
  // Core schema validation.
  CHECK_THAT(Refusal({{"kind", "reported"}}, {{"kind", "pass"}}),
             ContainsSubstring("needs `by`"));
  CHECK_THAT(Refusal({{"kind", "reported"}, {"by", ""}}, {{"kind", "pass"}}),
             ContainsSubstring("`by` cannot be empty"));
  CHECK_THAT(Refusal({{"kind", "reported"}, {"by", "calc"}},
                     {{"kind", "at_most"}, {"value", 10.0}}),
             ContainsSubstring("set a non-empty `unit`"));
  CHECK_THAT(Refusal({{"kind", "reported"}, {"by", "calc"}, {"unit", ""}},
                     {{"kind", "at_most"}, {"value", 10.0}}),
             ContainsSubstring("`unit` cannot be empty"));
  CHECK_THAT(Refusal({{"kind", "reported"}, {"by", "calc"}, {"unit", "deg"}},
                     {{"kind", "pass"}}),
             ContainsSubstring("omit `unit`"));
  CHECK_THAT(
      Refusal(
          {{"kind", "reported"}, {"by", "calc"}, {"inputs", {{"bogus", {1}}}}},
          {{"kind", "pass"}}),
      ContainsSubstring("unknown key 'bogus'"));

  // App-reference & report_evidence refusals.
  ReqApp app;
  const uint64_t part = app.PartId();
  CHECK_THAT(app.Refusal("add_requirement",
                         {{"name", "missing doc"},
                          {"measure",
                           {{"kind", "reported"},
                            {"by", "calc"},
                            {"inputs", {{"documents", {part + 999}}}}}},
                          {"bound", {{"kind", "pass"}}}}),
             ContainsSubstring("names no document"));
  CHECK_THAT(app.Refusal("add_requirement",
                         {{"name", "missing var"},
                          {"measure",
                           {{"kind", "reported"},
                            {"by", "calc"},
                            {"inputs", {{"variables", {"no_such_var"}}}}}},
                          {"bound", {{"kind", "pass"}}}}),
             ContainsSubstring("no project variable 'no_such_var'"));
  CHECK_THAT(
      app.Refusal(
          "add_requirement",
          {{"name", "missing study"},
           {"measure",
            {{"kind", "reported"},
             {"by", "calc"},
             {"inputs",
              {{"studies", {{{"document", part}, {"study", "Nope"}}}}}}}},
           {"bound", {{"kind", "pass"}}}}),
      ContainsSubstring("no study \"Nope\""));

  REQUIRE(ui::SetProjectVariable(app.state, "track", "1210", ""));
  const uint64_t numId = app.Add("tilt angle",
                                 {{"kind", "reported"},
                                  {"by", "fs_ev/fs_tilt"},
                                  {"inputs", {{"variables", {"track"}}}},
                                  {"unit", "deg"}},
                                 {{"kind", "at_least"}, {"value", 60.0}});
  const uint64_t verdId = app.Add("hoop check",
                                  {{"kind", "reported"},
                                   {"by", "fs_ev/fs_frame"},
                                   {"inputs", {{"documents", {part}}}}},
                                  {{"kind", "pass"}});
  // A row naming nothing it was computed from would never go stale: refused
  // when stated, whatever `values` a report might carry later.
  CHECK_THAT(app.Refusal(
                 "add_requirement",
                 {{"name", "bare report"},
                  {"measure", {{"kind", "reported"}, {"by", "fs_ev/fs_frame"}}},
                  {"bound", {{"kind", "pass"}}}}),
             ContainsSubstring("must name at least one document"));
  CHECK_THAT(app.Refusal("add_requirement",
                         {{"name", "empty report"},
                          {"measure",
                           {{"kind", "reported"},
                            {"by", "fs_ev/fs_frame"},
                            {"inputs", {{"variables", json::array()}}}}},
                          {"bound", {{"kind", "pass"}}}}),
             ContainsSubstring("must name at least one document"));
  const uint64_t appVolId =
      app.Add("vol", {{"kind", "volume"}, {"document", part}},
              {{"kind", "at_most"}, {"value", 1e6}});

  const std::string numHash =
      app.Row(numId).at("current_input_hash").get<std::string>();
  const std::string verdHash =
      app.Row(verdId).at("current_input_hash").get<std::string>();

  // Type mismatches & missing provenance.
  CHECK_THAT(
      app.Refusal(
          "report_evidence",
          {{"rows",
            {{{"id", numId}, {"input_hash", numHash}, {"pass", true}}}}}),
      ContainsSubstring("report `value`, not `pass`"));
  CHECK_THAT(
      app.Refusal(
          "report_evidence",
          {{"rows",
            {{{"id", verdId}, {"input_hash", verdHash}, {"value", 1.0}}}}}),
      ContainsSubstring("report `pass`, not `value`"));
  CHECK_THAT(
      app.Refusal(
          "report_evidence",
          {{"rows",
            {{{"id", appVolId}, {"input_hash", numHash}, {"value", 1.0}}}}}),
      ContainsSubstring("not 'reported'"));

  // Report valid evidence on numId first, then check stale_revision &
  // atomicity.
  app.Call("report_evidence", {{"rows",
                                {{{"id", numId},
                                  {"input_hash", numHash},
                                  {"value", 62.0},
                                  {"version", "1"}}}}});
  CHECK(app.Row(numId).at("state") == "pass");

  // Wrong input_hash is refused with stale_revision, leaving existing evidence
  // untouched.
  CHECK_THAT(
      app.Refusal("report_evidence", {{"rows",
                                       {{{"id", numId},
                                         {"input_hash", "0xdeadbeefcafebabe"},
                                         {"value", 50.0}}}}}),
      ContainsSubstring("stale"));
  CHECK(app.Row(numId).at("state") == "pass");
  CHECK(app.Row(numId).at("value") == 62.0);

  // Two rows where the second is refused: all-or-nothing, so the first is NOT
  // written.
  CHECK_THAT(
      app.Refusal(
          "report_evidence",
          {{"rows",
            {{{"id", verdId}, {"input_hash", verdHash}, {"pass", true}},
             {{"id", numId}, {"input_hash", numHash}, {"pass", true}}}}}),
      ContainsSubstring("report `value`, not `pass`"));
  CHECK(app.Row(verdId).at("state") == "unchecked");
}

TEST_CASE("reported requirements track staleness, bounds, receipts, variables, "
          "and rules",
          "[requirements]") {
  ReqApp app;
  ui::AppState& state = app.state;
  REQUIRE(ui::SetProjectVariable(state, "load_n", "500", ""));
  REQUIRE(ui::SetProjectVariable(state, "beam_h", "10", ""));
  REQUIRE(ui::SetProjectVariable(state, "min_tilt", "60", ""));

  // Part 1 (declared) and Part 2 (undeclared).
  auto box = std::make_unique<BoxFeature>("Beam", glm::dvec3(0, 0, 0), 80.0,
                                          10.0, 10.0);
  box->height.expr = "beam_h";
  box->SetMaterial("steel");
  state.document->AddFeature(std::move(box));
  REQUIRE(state.document->Regenerate());
  const uint64_t part1 = app.PartId();
  const size_t part2Idx = ui::AddPart(state, "Unused");
  const uint64_t part2 = state.parts[part2Idx].id;
  state.document->AddFeature(std::make_unique<BoxFeature>(
      "Aux", glm::dvec3(0, 0, 0), 10.0, 10.0, 10.0));
  REQUIRE(state.document->Regenerate());
  ui::SetActivePart(state, 0);

  // A simulation study on part 1 whose load magnitude comes from a FEM study.
  fem::SimDocument sim;
  sim.SetSubject({fem::SubjectKind::Part, part1, 0, "Part 1"});
  fem::Study st;
  st.id = sim.AllocateId();
  st.name = "Static";
  st.type = fem::AnalysisType::Static;
  st.meshSize = 5.0;
  const auto& body = state.document->GetBodies()[0];
  fem::Load fix;
  fix.id = sim.AllocateId();
  fix.type = fem::LoadType::Fixed;
  fix.face =
      ElementRef{body.createdBy, std::to_string(body.createdBy) + "/face0"};
  st.loads.push_back(fix);
  fem::Load force;
  force.id = sim.AllocateId();
  force.type = fem::LoadType::Force;
  force.face =
      ElementRef{body.createdBy, std::to_string(body.createdBy) + "/face1"};
  force.magnitude = 500.0;
  force.direction = glm::dvec3(0, 0, -1);
  st.loads.push_back(force);
  const uint64_t studyId = st.id;
  sim.RestoreStudy(st);
  const size_t simIdx = ui::AddSimulation(state, "Sim", std::move(sim));
  ui::SetActivePart(state, 0);

  const uint64_t repId =
      app.Call("add_requirement",
               {{"name", "tilt"},
                {"rule", "T 2.9.3"},
                {"measure",
                 {{"kind", "reported"},
                  {"by", "fs_ev/fs_tilt"},
                  {"inputs",
                   {{"documents", {part1}},
                    {"studies", {{{"document", part1}, {"study", studyId}}}},
                    {"variables", {"load_n"}}}},
                  {"unit", "deg"}}},
                {"bound", {{"kind", "at_least"}, {"value", "min_tilt"}}}})
          .at("id")
          .get<uint64_t>();
  const uint64_t appVolId =
      app.Call("add_requirement",
               {{"name", "beam vol"},
                {"rule", "T 2.9.3"},
                {"measure", {{"kind", "volume"}, {"document", part1}}},
                {"bound", {{"kind", "at_most"}, {"value", 1e6}}}})
          .at("id")
          .get<uint64_t>();

  // Unchecked initially, with script note.
  json row = app.Row(repId);
  CHECK(row.at("state") == "unchecked");
  CHECK(row.at("note") == "computed by fs_ev/fs_tilt: run it and report again");
  CHECK_THAT(Finding(row), ContainsSubstring("computed by fs_ev/fs_tilt"));

  // Rules roll-up starts at unchecked (over unchecked + unchecked).
  json listed = app.Call("list_requirements", json::object());
  REQUIRE(listed.at("rules").size() == 1);
  CHECK(listed.at("rules")[0].at("rule") == "T 2.9.3");
  CHECK(listed.at("rules")[0].at("state") == "unchecked");
  CHECK(listed.at("rules")[0].at("requirements") ==
        json::array({repId, appVolId}));

  // Report fail under expression bound: limit kept, FindingLines includes
  // values.
  const std::string h1 = row.at("current_input_hash").get<std::string>();
  app.Call("report_evidence", {{"rows",
                                {{{"id", repId},
                                  {"input_hash", h1},
                                  {"value", 57.2},
                                  {"values", {{"track", 1210}, {"cog_z", 291}}},
                                  {"version", "2.1"}}}}});
  row = app.Row(repId);
  CHECK(row.at("state") == "fail");
  CHECK(row.at("limit") == 60.0);
  CHECK(row.at("reported") ==
        json{{"by", "fs_ev/fs_tilt"}, {"version", "2.1"}});
  CHECK_THAT(Finding(row),
             ContainsSubstring("measured 57.2 deg (cog_z 291, track 1210), "
                               "must be >= 60 deg"));

  // Rule rolls fail over unchecked.
  listed = app.Call("list_requirements", json::object());
  CHECK(listed.at("rules")[0].at("state") == "fail");

  // Report passing value; remove appVolId temporarily to test single-row
  // receipt.
  app.Call("report_evidence", {{"rows",
                                {{{"id", repId},
                                  {"input_hash", h1},
                                  {"value", 62.0},
                                  {"values", {{"track", 1210}}},
                                  {"version", "2.1"}}}}});
  CHECK(app.Row(repId).at("state") == "pass");
  const json chkPassOnly = app.Call("check_requirements", {{"ids", {repId}}});
  CHECK(chkPassOnly.at("receipt").at("standing") == "provisional");
  CHECK(chkPassOnly.at("receipt").at("claims")[0].at("basis") == "reported");
  CHECK(chkPassOnly.at("receipt").at("claims")[0].at("oracle") ==
        json{{"id", "script/fs_ev/fs_tilt"}, {"version", "2.1"}});

  // Check all requirements -> appVolId becomes pass, rule T 2.9.3 rolls pass.
  const json chkAll = app.Call("check_requirements", json::object());
  CHECK(chkAll.at("all_pass") == true);
  CHECK(chkAll.at("rules")[0].at("state") == "pass");
  // The script's pass is counted apart from the measured one, in the summary
  // and in its rule's roll-up; all_pass counts both (a stated requirement
  // with current evidence), and the receipt stands provisional.
  CHECK(chkAll.at("summary").at("pass") == 1);
  CHECK(chkAll.at("summary").at("pass_reported") == 1);
  CHECK(chkAll.at("rules")[0].at("pass_reported") == 1);
  CHECK(chkAll.at("receipt").at("standing") == "provisional");
  CHECK_FALSE(chkAll.contains("needs_script"));

  // Editing an undeclared part leaves repId pass.
  state.parts[part2Idx].doc->AddFeature(std::make_unique<BoxFeature>(
      "Aux2", glm::dvec3(20, 0, 0), 5.0, 5.0, 5.0));
  REQUIRE(state.parts[part2Idx].doc->Regenerate());
  CHECK(app.Row(repId).at("state") == "pass");

  // Editing the declared part makes repId stale.
  state.document->AddFeature(
      std::make_unique<BoxFeature>("Rib", glm::dvec3(10, 0, 0), 5.0, 5.0, 5.0));
  REQUIRE(state.document->Regenerate());
  CHECK(app.Row(repId).at("state") == "stale");
  const std::string h2 =
      app.Row(repId).at("current_input_hash").get<std::string>();
  CHECK(h2 != h1);
  app.Call("report_evidence",
           {{"rows", {{{"id", repId}, {"input_hash", h2}, {"value", 63.0}}}}});
  CHECK(app.Row(repId).at("state") == "pass");

  // Editing the declared variable makes it stale.
  REQUIRE(ui::SetProjectVariable(state, "load_n", "750", ""));
  CHECK(app.Row(repId).at("state") == "stale");
  const std::string h3 =
      app.Row(repId).at("current_input_hash").get<std::string>();
  app.Call("report_evidence",
           {{"rows", {{{"id", repId}, {"input_hash", h3}, {"value", 63.0}}}}});
  CHECK(app.Row(repId).at("state") == "pass");

  // Editing the declared FEM study's load makes it stale -- in the panel's
  // cached rows too, which are kept until the project's content moves.
  const auto panelState = [&](uint64_t id) {
    const json rows = remote::testing::PanelRowsNow(state);
    for (const json& r : rows.at("requirements"))
      if (r.at("id") == id)
        return r.at("state").get<std::string>();
    return std::string("missing");
  };
  CHECK(panelState(repId) == "pass");
  fem::SimDocument* liveSim = ui::SimBySlotId(state, state.parts[simIdx].id);
  REQUIRE(liveSim != nullptr);
  fem::Study editedStudy = *liveSim->FindStudy(studyId);
  editedStudy.loads[1].magnitude = 900.0;
  REQUIRE(liveSim->ReplaceStudy(editedStudy));
  CHECK(app.Row(repId).at("state") == "stale");
  CHECK(panelState(repId) == "stale");

  // check_requirements skips reported, lists needs_script, receipt Unverified.
  const json chkStale = app.Call("check_requirements", json::object());
  CHECK(chkStale.at("all_pass") == false);
  CHECK(chkStale.at("checked") == 1); // only appVolId checked
  REQUIRE(chkStale.contains("needs_script"));
  REQUIRE(chkStale.at("needs_script").size() == 1);
  CHECK(chkStale.at("needs_script")[0].at("id") == repId);
  CHECK(chkStale.at("needs_script")[0].at("by") == "fs_ev/fs_tilt");
  CHECK(chkStale.at("needs_script")[0].at("state") == "stale");
  CHECK(chkStale.at("receipt").at("standing") == "unverified");
  CHECK(chkStale.at("rules")[0].at("state") == "stale");

  // DesignSweep skips reported rows and names them under not_swept.
  const json sweepPlan = ui::GetRequirementsEngine().sweepPlan(
      state,
      {{"variables", {{{"name", "beam_h"}, {"min", 8.0}, {"max", 12.0}}}}});
  bool foundInNotSwept = false;
  for (const json& ns : sweepPlan.at("not_swept"))
    if (ns.at("id") == repId && ns.at("kind") == "reported")
      foundInNotSwept = true;
  CHECK(foundInNotSwept);

  // delete_variable refuses while inputs.variables names it; rename rewrites
  // it.
  std::vector<std::string> refs;
  CHECK_FALSE(ui::RemoveProjectVariable(state, "load_n", &refs));
  REQUIRE_FALSE(refs.empty());
  CHECK_THAT(refs[0], ContainsSubstring("tilt"));
  CHECK(ui::RenameProjectVariable(state, "load_n", "force_n"));
  const json renamedRow = app.Row(repId);
  CHECK(renamedRow.at("measure").at("inputs").at("variables") ==
        json::array({"force_n"}));

  // Deleting a declared document turns the reported requirement unresolved.
  std::string delWhy;
  // Detach simulation first? Keeping part2, let's add a second reported req on
  // part2 & delete part2.
  const uint64_t onPart2 = app.Add("part2 check",
                                   {{"kind", "reported"},
                                    {"by", "aux"},
                                    {"inputs", {{"documents", {part2}}}}},
                                   {{"kind", "pass"}});
  CHECK(ui::DeletePart(state, part2Idx, &delWhy));
  CHECK(app.Row(onPart2).at("state") == "unresolved");
  CHECK_THAT(app.Row(onPart2).at("note").get<std::string>(),
             ContainsSubstring("names no document"));
}

TEST_CASE("the v276 reported golden round-trips with its evidence current",
          "[requirements][serialization]") {
  const std::string goldenPath = (std::filesystem::path(TestSourceDir()) /
                                  "tests/golden/v276-reported-requirement.json")
                                     .string();
  ui::AppState opened;
  std::string err;
  REQUIRE(ui::OpenProject(opened, goldenPath, &err));

  const json listed = remote::RequirementRows(opened);
  REQUIRE(listed.at("requirements").size() == 3);
  const json& r0 = listed.at("requirements")[0];
  const json& r1 = listed.at("requirements")[1];
  const json& r2 = listed.at("requirements")[2];
  CHECK(r0.at("rule") == "T 2.9.3");
  CHECK(r1.at("rule") == "T 3.10.1");
  CHECK(r2.at("rule") == "T 2.9.3");
  CHECK(r0.at("state") == "pass");
  CHECK(r1.at("state") == "pass");
  CHECK(r0.at("reported") == json{{"by", "fs_ev/fs_tilt"}, {"version", "1"}});
  CHECK(r1.at("reported") == json{{"by", "fs_ev/fs_frame"}});

  // Round-trip save + reopen to a temporary path keeps reported evidence
  // current.
  const auto tmp =
      std::filesystem::temp_directory_path() / "lobole_vnext_reported_rt.json";
  std::filesystem::remove(tmp);
  REQUIRE(ui::SaveProject(opened, tmp.string(), &err));
  ui::AppState reopened;
  REQUIRE(ui::OpenProject(reopened, tmp.string(), &err));
  std::filesystem::remove(tmp);
  const json after = remote::RequirementRows(reopened);
  CHECK(after.at("requirements")[0].at("state") == "pass");
  CHECK(after.at("requirements")[1].at("state") == "pass");
  CHECK(after.at("requirements")[2].at("rule") == "T 2.9.3");
}

// Every reported row is read before and after each mutating call, to say
// which of them the call turned stale (SnapshotReportedStates). A generator
// states hundreds against the same documents: their inputs are hashed once
// per input set while the content stands, not once a row per call. A COST
// check, by count (docs/ui/testing.md#tests-that-time-things).
TEST_CASE("reported rows hash each input set once per change",
          "[requirements]") {
  ReqApp app;
  ui::AppState& state = app.state;
  state.document->AddFeature(std::make_unique<BoxFeature>(
      "Block", glm::dvec3(0, 0, 0), 10.0, 10.0, 10.0));
  REQUIRE(state.document->Regenerate());
  const uint64_t part = app.PartId();
  REQUIRE(ui::SetProjectVariable(state, "load_n", "500", ""));
  constexpr int kRows = 200;
  for (int i = 0; i < kRows; i++)
    app.Add("r" + std::to_string(i),
            {{"kind", "reported"},
             {"by", "calc"},
             {"inputs", {{"documents", {part}}, {"variables", {"load_n"}}}}},
            {{"kind", "pass"}});
  const uint64_t other = app.Add("other",
                                 {{"kind", "reported"},
                                  {"by", "calc"},
                                  {"inputs", {{"variables", {"load_n"}}}}},
                                 {{"kind", "pass"}});

  auto snap = remote::SnapshotReportedStates(state);
  REQUIRE(snap.size() == kRows + 1);
  const uint64_t once = remote::testing::ReportedInputHashesTaken();
  for (int call = 0; call < 10; call++)
    snap = remote::SnapshotReportedStates(state);
  CHECK(remote::testing::ReportedInputHashesTaken() == once);

  // The variable moved: two input sets, hashed once each, and every row
  // that names it reads the new hash.
  const uint64_t before = remote::testing::RequirementInputHash(state, other);
  REQUIRE(ui::SetProjectVariable(state, "load_n", "750", ""));
  snap = remote::SnapshotReportedStates(state);
  snap = remote::SnapshotReportedStates(state);
  CHECK(remote::testing::ReportedInputHashesTaken() - once == 2);
  CHECK(remote::testing::RequirementInputHash(state, other) != before);
}

// A mutating call answers the requirements it moved beside its own answer
// (docs/scripting/rpc.md#what-a-response-carries). Hundreds of reported
// rows go stale on one assembly edit: each is named with its state, and
// list_requirements says which script reports it again.
TEST_CASE("a call names the reported rows it turned stale, without their "
          "notes",
          "[requirements]") {
  ReqApp app;
  ui::AppState& state = app.state;
  REQUIRE(ui::SetProjectVariable(state, "load_n", "500", ""));
  const uint64_t id = app.Add("stiff",
                              {{"kind", "reported"},
                               {"by", "calc"},
                               {"inputs", {{"variables", {"load_n"}}}}},
                              {{"kind", "pass"}});
  const std::string hash =
      app.Row(id).at("current_input_hash").get<std::string>();
  app.Call("report_evidence",
           {{"rows", {{{"id", id}, {"input_hash", hash}, {"pass", true}}}}});
  REQUIRE(app.Row(id).at("state") == "pass");
  auto before = remote::SnapshotReportedStates(state);
  REQUIRE(ui::SetProjectVariable(state, "load_n", "750", ""));
  const json moved = remote::RefreshRequirementsAfterCall(state, before);
  CHECK(moved ==
        json::array({{{"id", id}, {"name", "stiff"}, {"state", "stale"}}}));
  CHECK(app.Row(id).at("note") == "computed by calc: run it and report again");

  // A row with a value keeps its bound, and its finding once.
  REQUIRE(ui::SetProjectVariable(state, "od", "18", ""));
  REQUIRE(ui::SetProjectVariable(state, "bore", "13", ""));
  const uint64_t wall =
      app.Add("wall", {{"kind", "expression"}, {"expression", "od - bore"}},
              {{"kind", "at_least"}, {"value", 4}});
  before = remote::SnapshotReportedStates(state);
  REQUIRE(ui::SetProjectVariable(state, "bore", "15", ""));
  const json failed = remote::RefreshRequirementsAfterCall(state, before);
  REQUIRE(failed.size() == 1);
  CHECK(failed[0].at("id") == wall);
  CHECK(failed[0].at("state") == "fail");
  CHECK(failed[0].at("bound").at("kind") == "at_least");
  CHECK_THAT(failed[0].at("finding").get<std::string>(),
             ContainsSubstring("od - bore = 3 mm"));
  CHECK(failed[0].value("note", std::string()) !=
        failed[0].at("finding").get<std::string>());
}

// A line of sight's evidence holds a row per sampled point: thousands on a
// car, megabytes a requirement. The rows answer without them unless asked.
TEST_CASE("requirement rows leave a line of sight's points out unless asked "
          "for its whole detail",
          "[requirements]") {
  ReqApp app;
  req::Requirement r;
  r.id = 9;
  r.name = "seen";
  r.measure = {{"kind", "line_of_sight"},
               {"document", 999},
               {"from", {{"points_mm", {{0, 0, 0}}}}},
               {"to", {{"points_mm", {{0, 0, 100}}}}},
               {"expect", "clear"}};
  r.bound = req::BoundFromJson({{"kind", "pass"}});
  r.evidence.taken = true;
  r.evidence.pass = true;
  const json point = {{"point_mm", {0.0, 0.0, 0.0}},
                      {"holds", true},
                      {"fraction", 1.0},
                      {"blocked_by", json::array()}};
  r.evidence.detail = {{"pass", true},
                       {"lines", 2},
                       {"failing", 0},
                       {"refined", 0},
                       {"spacing_mm", 5.0},
                       {"deflection_mm", 0.1},
                       {"sampled", true},
                       {"points", {point, point}},
                       {"blocked_by", json::array()},
                       {"worst", json::array()},
                       {"samples", {{"from", 2}, {"to", 1}}}};
  app.state.requirements.push_back(r);
  const json lean = app.Call("list_requirements", json::object());
  const json whole = app.Call("list_requirements", {{"detail", true}});
  const json& leanDetail = lean.at("requirements")[0].at("detail");
  CHECK_FALSE(leanDetail.contains("points"));
  CHECK(leanDetail.at("lines") == 2);
  CHECK(whole.at("requirements")[0].at("detail").at("points").size() == 2);
  // the panel reads them whole
  CHECK(remote::RequirementRows(app.state)
            .at("requirements")[0]
            .at("detail")
            .contains("points"));
}

TEST_CASE("a stack_up requirement names its method and quantity",
          "[requirements][tolerances]") {
  const json terms = json::array({1, 2});
  const json atLeast = {{"kind", "at_least"}, {"value", 0}};
  json m = {{"kind", "stack_up"},
            {"document", 1},
            {"terms", terms},
            {"method", "rss"},
            {"quantity", "min"}};
  CHECK(Refusal(m, atLeast).empty());
  m["method"] = "six_sigma";
  CHECK_THAT(Refusal(m, atLeast),
             ContainsSubstring("worst_case, rss, monte_carlo"));
  m["method"] = "monte_carlo";
  m["quantity"] = "outside_ppm";
  CHECK_THAT(Refusal(m, {{"kind", "at_most"}, {"value", 100}}),
             ContainsSubstring("needs limits_mm"));
  m["limits_mm"] = {{"min", 0.0}};
  CHECK(Refusal(m, {{"kind", "at_most"}, {"value", 100}}).empty());
  m["method"] = "rss";
  CHECK_THAT(Refusal(m, {{"kind", "at_most"}, {"value", 100}}),
             ContainsSubstring("Monte Carlo's"));
  m["method"] = "worst_case";
  m["quantity"] = "min";
  m["terms"] = json::array({1});
  CHECK_THAT(Refusal(m, atLeast), ContainsSubstring("two or more"));
}
