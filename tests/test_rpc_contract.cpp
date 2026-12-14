// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "remote/InspectionContracts.h"
#include "remote/RemoteHelpers.h"
#include "remote/RemoteServerInternal.h"
#include "remote/ReturnsCheck.h"
#include "remote/RpcContract.h"

#include <nlohmann/json.hpp>

#include <set>
#include <stdexcept>
#include <string>
#include <vector>

// The typed MethodDoc column (docs/scripting/rpc.md#typed-contracts): what
// it parses to, the JSON Schema it publishes, and what the one validator
// says about a request it refuses.

using nlohmann::json;
namespace contract = remote::contract;

namespace {

const std::vector<std::string> kMates = {"fastened", "revolute", "slider"};
const contract::Vocabulary kMateVocab = {kMates, "a gear is a relation"};

const contract::Vocabulary* Vocab(std::string_view name) {
  return name == "mate_types" ? &kMateVocab : nullptr;
}

json Schema(const char* column) {
  const auto c = contract::ParseColumn(column);
  REQUIRE(c.has_value());
  return contract::RequestSchema(*c, Vocab);
}

// The diagnostic of the refusal `params` earns, or null when accepted.
json Refusal(const json& schema, const json& params) {
  try {
    remote::ValidateInspectionValue(schema, params, "m");
  } catch (const remote::ContractError& e) {
    json d = e.diagnostic;
    d["message"] = e.what();
    return d;
  }
  return nullptr;
}

} // namespace

TEST_CASE("an untyped column is not a contract, an empty one is complete",
          "[remote][contract]") {
  CHECK_FALSE(contract::ParseColumn("a, b").has_value());
  CHECK_FALSE(contract::ParseColumn("*").has_value());
  const auto none = contract::ParseColumn("");
  REQUIRE(none.has_value());
  CHECK(none->params.empty());
  CHECK(Schema("") == json{{"type", "object"},
                           {"properties", json::object()},
                           {"required", json::array()},
                           {"additionalProperties", false}});
  CHECK(contract::ParamNames("a?:int, b:string|null") ==
        std::vector<std::string>{"a", "b"});
  CHECK(contract::ParamNames("a, b") == std::vector<std::string>{"a", "b"});
  CHECK(contract::ParamNames("*").empty());
}

TEST_CASE("the column grammar renders the schema subset",
          "[remote][contract]") {
  const json s = Schema("id:int>=1, offset?:number>0<=10, part?:string|int, "
                        "kind?:'a'|'b', type?:@mate_types, at?:number[3], "
                        "path?:int[]|null, spec:object, anything?:any, "
                        "expect_revision?:revision");
  CHECK(s["required"] == json{"id", "spec"});
  CHECK(s["properties"]["id"] == json{{"type", "integer"}, {"minimum", 1.0}});
  CHECK(s["properties"]["offset"] ==
        json{{"type", "number"}, {"exclusiveMinimum", 0.0}, {"maximum", 10.0}});
  CHECK(s["properties"]["part"] ==
        json{{"anyOf", {{{"type", "string"}}, {{"type", "integer"}}}}});
  CHECK(s["properties"]["kind"] ==
        json{{"type", "string"}, {"enum", {"a", "b"}}});
  CHECK(s["properties"]["type"]["enum"] == json(kMates));
  CHECK(s["properties"]["at"] == json{{"type", "array"},
                                      {"items", {{"type", "number"}}},
                                      {"minItems", 3},
                                      {"maxItems", 3}});
  CHECK(s["properties"]["path"]["anyOf"][1] == json{{"type", "null"}});
  CHECK(s["properties"]["spec"] == json{{"type", "object"}});
  CHECK(s["properties"]["anything"] == json::object());
  CHECK(s["properties"]["expect_revision"] == contract::RevisionSchema());
}

TEST_CASE("a malformed column is refused naming the key",
          "[remote][contract]") {
  const auto refuses = [](const char* column, const std::string& fragment) {
    try {
      const auto c = contract::ParseColumn(column);
      if (c)
        (void)contract::RequestSchema(*c, Vocab);
    } catch (const std::invalid_argument& e) {
      INFO(e.what());
      CHECK(std::string(e.what()).find(fragment) != std::string::npos);
      return;
    }
    FAIL("accepted: " << column);
  };
  refuses("a:int, b", "'b': untyped");
  refuses("a:integer", "unknown type 'integer'");
  refuses("a:string>0", "a range applies to int or number");
  refuses("a:int, a?:int", "listed twice");
  refuses("a:'open", "unterminated literal");
  refuses("a:int[x]", "count");
  refuses("a:@nope", "no vocabulary 'nope'");
  refuses("a:int)", "unexpected");
}

TEST_CASE("a refusal names the key, what it must be and what it got",
          "[remote][contract]") {
  const json s = Schema("id:int>=1, kind?:'exact'|'mesh', type?:@mate_types, "
                        "part?:string|int, at?:number[3]");
  CHECK(Refusal(s, {{"id", 3}, {"kind", "mesh"}, {"part", "P"}}).is_null());
  CHECK(Refusal(s, {{"id", 3.0}}).is_null()); // an integral number is an int

  const json missing = Refusal(s, json::object());
  CHECK(missing["code"] == "missing_argument");
  CHECK(missing["param"] == "id");
  CHECK(missing["message"] ==
        "m: missing required parameter 'id' (an integer >= 1)");

  const json type = Refusal(s, {{"id", "3"}});
  CHECK(type["code"] == "invalid_argument");
  CHECK(type["path"] == "/params/id");
  CHECK(type["observed"] == "3");
  CHECK(type["message"] == "m: 'id' must be an integer >= 1; got \"3\"");

  const json range = Refusal(s, {{"id", 0}});
  CHECK(range["code"] == "invalid_argument");
  CHECK(range["param"] == "id");

  const json fraction = Refusal(s, {{"id", 1.5}});
  CHECK(fraction["param"] == "id");

  const json enumMiss = Refusal(s, {{"id", 1}, {"kind", "fast"}});
  CHECK(enumMiss["accepted"] == json{"exact", "mesh"});
  CHECK(enumMiss["message"] ==
        "m: 'kind' must be one of: exact, mesh; got \"fast\"");

  const json vocab = Refusal(s, {{"id", 1}, {"type", "revolut"}});
  CHECK(vocab["accepted"] == json(kMates));
  // The vocabulary's remedy ends the sentence.
  CHECK(vocab["message"] == "m: 'type' must be one of: fastened, revolute, "
                            "slider; got \"revolut\". a gear is a relation");

  const json either = Refusal(s, {{"id", 1}, {"part", true}});
  CHECK(either["message"] == "m: 'part' must be a string or an integer; got "
                             "true");

  const json shape = Refusal(s, {{"id", 1}, {"at", {1, 2}}});
  CHECK(shape["param"] == "at");
  CHECK(shape["message"] ==
        "m: 'at' must be an array of 3 × a number; got [1,2]");

  const json unknown = Refusal(s, {{"id", 1}, {"typo", 1}});
  CHECK(unknown["code"] == "unknown_argument");
  CHECK(unknown["accepted"] == json{"at", "id", "kind", "part", "type"});
}

// Portable schemas (docs/scripting/mcp.md#portable-schemas): some model
// vendors refuse a whole tool list over one `"type": [..]`, so every
// alternative is an `anyOf`. Every request and result schema describe
// publishes is walked; a planted type array must fail the walk.
namespace {

void TypeArrays(const json& schema, const std::string& where,
                std::vector<std::string>& out) {
  if (schema.is_object()) {
    if (const auto t = schema.find("type"); t != schema.end() && t->is_array())
      out.push_back(where +
                    (schema.contains("enum") ? " (beside an enum)" : ""));
    for (auto it = schema.begin(); it != schema.end(); ++it)
      TypeArrays(it.value(), where + "/" + it.key(), out);
  } else if (schema.is_array()) {
    for (size_t i = 0; i < schema.size(); i++)
      TypeArrays(schema[i], where + "[" + std::to_string(i) + "]", out);
  }
}

} // namespace

TEST_CASE("every published schema writes alternatives as anyOf",
          "[remote][contract]") {
  std::vector<std::string> bad;
  size_t schemas = 0;
  for (const auto& table : AllMethodTables())
    for (const remote::MethodDoc& d : table)
      if (const json* s = RequestSchemaOf(d.name)) {
        schemas++;
        TypeArrays(*s, std::string(d.name) + ".request", bad);
      }
  const auto& inspection = remote::InspectionContracts().at("methods");
  for (auto it = inspection.begin(); it != inspection.end(); ++it) {
    schemas++;
    TypeArrays(it.value().at("result"), it.key() + ".result", bad);
  }
  CHECK(schemas > 50);
  INFO("type arrays: " << json(bad).dump());
  CHECK(bad.empty());

  // The column grammar's own alternatives are anyOf...
  std::vector<std::string> own;
  TypeArrays(Schema("path?:string|null"), "column", own);
  CHECK(own.empty());
  // ...and the walk sees a planted array, an enum beside it too.
  std::vector<std::string> planted;
  TypeArrays(json::parse(R"({"properties": {"a": {"type": ["string", "null"]},
                         "b": {"type": ["string", "null"], "enum": ["x"]}}})"),
             "planted", planted);
  CHECK(planted ==
        std::vector<std::string>{"planted/properties/a",
                                 "planted/properties/b (beside an enum)"});
}

// The `returns` column (docs/scripting/rpc.md#typed-results), which the
// server holds its own answers to
// (docs/scripting/rpc.md#the-server-checks-its-answers). rpc_contracts_smoke
// holds every row's schema equal to tools/rpc_contract.py's.
TEST_CASE("the returns grammar nests objects and arrays",
          "[remote][contract]") {
  CHECK_THROWS_AS(contract::ParseResultColumn(""), std::invalid_argument);
  // `{}`: an answer with no keys (remote::Done), closed.
  const auto none = contract::ParseResultColumn("{}");
  CHECK(none.fields.empty());
  CHECK_FALSE(none.open);
  // Prose: not every entry is `key:type`.
  CHECK_THROWS_AS(contract::ParseResultColumn("{ok, port}: see the doc"),
                  std::invalid_argument);
  const auto c = contract::ParseResultColumn(
      "id:int, bodies?:{name:string, volume_mm3:number|null}[], "
      "frame:number[3][], extra:{k:int, *}, at:number[2]");
  const json s = contract::ResultSchema(c);
  CHECK(s["required"] == json{"id", "frame", "extra", "at"});
  CHECK(s["additionalProperties"] == false);
  // What the dispatcher adds to any answer is beside the row's keys.
  CHECK(s["properties"]["links_updated"] == contract::LinksUpdatedSchema());
  const json& bodies = s["properties"]["bodies"];
  CHECK(bodies["type"] == "array");
  CHECK(bodies["items"]["required"] == json{"name", "volume_mm3"});
  CHECK(bodies["items"]["properties"]["volume_mm3"]["anyOf"].size() == 2);
  const json& frame = s["properties"]["frame"];
  CHECK(frame["type"] == "array");
  CHECK_FALSE(frame.contains("minItems"));
  CHECK(frame["items"]["minItems"] == 3);
  CHECK(frame["items"]["items"]["type"] == "number");
  // `*` leaves the object open.
  CHECK_FALSE(s["properties"]["extra"].contains("additionalProperties"));
  CHECK(s["properties"]["at"]["maxItems"] == 2);

  // An answer is validated by the one validator, at /result paths.
  const auto drift = [&](const json& answer) -> json {
    try {
      remote::ValidateInspectionValue(s, answer, "m", "/result");
    } catch (const remote::ContractError& e) {
      return e.diagnostic;
    }
    return nullptr;
  };
  const json good = {{"id", 1},
                     {"frame", {{1, 2, 3}}},
                     {"extra", {{"k", 1}, {"more", true}}},
                     {"at", {0.5, 1}}};
  CHECK(drift(good).is_null());
  json extra = good;
  extra["surplus"] = 1;
  CHECK(drift(extra)["path"] == "/result/surplus");
  json nested = good;
  nested["bodies"] = {{{"name", "a"}, {"volume_mm3", "big"}}};
  CHECK(drift(nested)["path"] == "/result/bodies/0/volume_mm3");
  json missing = good;
  missing.erase("frame");
  CHECK(drift(missing)["code"] == "missing_argument");
}

TEST_CASE("a malformed returns column is refused naming the key",
          "[remote][contract]") {
  CHECK_THROWS_WITH(contract::ParseResultColumn("a:int, b:{c}"),
                    Catch::Matchers::ContainsSubstring("'c'"));
  CHECK_THROWS_WITH(contract::ParseResultColumn("a:int, a:string"),
                    Catch::Matchers::ContainsSubstring("listed twice"));
  CHECK_THROWS_WITH(contract::ParseResultColumn("a:widget"),
                    Catch::Matchers::ContainsSubstring("unknown type"));
}

TEST_CASE("every typed returns row parses, and the check holds it",
          "[remote][contract]") {
  size_t typed = 0;
  for (const auto& table : AllMethodTables())
    for (const remote::MethodDoc& d : table) {
      INFO(d.name);
      REQUIRE_NOTHROW((void)contract::ParseResultColumn(d.returns.Text()));
      typed++;
      CHECK(remote::returns::ReturnsSchemaOf(d.name) != nullptr);
    }
  CHECK(typed > 100);
}

// describe's index groups the surface by area
// (docs/scripting/rpc.md#describe): every row is in a method area, so a new
// method cannot be left out of the index, and every area is a name an agent
// would type and one line it can afford to read.
TEST_CASE("every method is in an area of describe's index",
          "[remote][contract]") {
  std::set<std::string> methodAreas, used, names;
  for (const DescribeAreaDef& a : DescribeAreas()) {
    INFO(a.name);
    CHECK(names.insert(a.name).second); // listed once
    const std::string name = a.name, summary = a.summary;
    CHECK(name.find_first_not_of("abcdefghijklmnopqrstuvwxyz_") ==
          std::string::npos);
    CHECK(!summary.empty());
    CHECK(summary.find('\n') == std::string::npos);
    CHECK(summary.size() <= 200);
    if (!a.vocabulary)
      methodAreas.insert(a.name);
  }
  size_t rows = 0;
  for (const MethodTable& table : AllMethodTables())
    for (const remote::MethodDoc& d : table) {
      INFO(d.name);
      const char* area = nullptr;
      REQUIRE_NOTHROW(area = MethodArea(d.name));
      REQUIRE(area != nullptr);
      CHECK(methodAreas.count(area) == 1);
      used.insert(area);
      rows++;
    }
  CHECK(rows > 100);
  // assembly outgrew its describe cap and was split by what the methods do
  // (docs/scripting/rpc.md#describe): placements and mates stay in it.
  CHECK(std::string_view(MethodArea("add_mate")) == "assembly");
  CHECK(std::string_view(MethodArea("add_fastener")) == "standard_parts");
  CHECK(std::string_view(MethodArea("bom")) == "bom");
  CHECK(std::string_view(MethodArea("set_part_source")) == "bom");
  // An area nothing is filed under is a heading over nothing; CAM's is
  // empty only in a build without it.
  for (const std::string& a : methodAreas) {
    INFO(a);
#ifndef HAVE_CAM
    if (a == "cam")
      continue;
#endif
    CHECK(used.count(a) == 1);
  }
}
