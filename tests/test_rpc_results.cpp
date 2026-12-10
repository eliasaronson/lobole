// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Result structs (remote/RpcResult.h,
// docs/scripting/rpc.md#an-answer-is-a-struct): the wire JSON and the row text
// both come from one declaration.
#include "remote/InspectionContracts.h"
#include "remote/RemoteHelpers.h"
#include "remote/RemoteServerInternal.h"
#include "remote/ReturnsCheck.h"
#include "remote/RpcContract.h"
#include "remote/results/RoutingResults.h"
#include <catch2/catch_test_macros.hpp>
#include <nlohmann/json.hpp>
#include <string>

namespace remote {
namespace {
struct ProbeInner {
  int a;
};
LOBOLE_RESULT(ProbeInner, a)
struct ProbeRow {
  uint64_t id;
  double length_mm;
  std::optional<double> slack_pct;
  remote::Nullable<double> mass_g;
  std::string class_;
  std::vector<std::array<double, 3>> points_mm;
  std::variant<int, std::string> clip;
  std::optional<std::vector<ProbeInner>> inner;
};
LOBOLE_RESULT(ProbeRow, id, length_mm, slack_pct, mass_g, class_, points_mm,
              clip, inner)
struct ProbeMore : ProbeRow {
  int node;
};
LOBOLE_RESULT_EXTENDS(ProbeMore, ProbeRow, node)
} // namespace
} // namespace remote

using nlohmann::json;

namespace {
const remote::MethodDoc& Row(const std::string& name) {
  for (const auto& table : AllMethodTables())
    for (const remote::MethodDoc& d : table)
      if (name == d.name)
        return d;
  FAIL("no row " << name);
  throw;
}
} // namespace

TEST_CASE("a struct with no fields answers {} and its row says {}",
          "[remote][contract]") {
  CHECK(remote::Answer(remote::Done{}) == nlohmann::json::object());
  CHECK(remote::kResultShape<remote::Done>.column() == "{}");
  CHECK(remote::contract::ParseResultColumn("{}").has_value());
}

TEST_CASE("a result struct is its row text and its wire JSON",
          "[remote][contract]") {
  CHECK(remote::result::Column<remote::ProbeMore>() ==
        "id:int, length_mm:number, slack_pct?:number, mass_g:number|null, "
        "class:string, points_mm:number[3][], clip:int|string, "
        "inner?:{a:int}[], node:int");
  remote::ProbeMore p;
  p.id = 7;
  p.length_mm = 2.0;
  p.class_ = "x";
  p.points_mm = {{1, 2, 3}};
  p.clip = 3;
  p.node = 4;
  const json j = remote::Answer(p);
  CHECK(j == json::parse(R"({"id":7,"length_mm":2.0,"mass_g":null,
      "class":"x","points_mm":[[1.0,2.0,3.0]],"clip":3,"node":4})"));
  CHECK_FALSE(j.contains("slack_pct")); // an empty optional is no key
  // The answer passes the schema its own text makes.
  const auto c = remote::contract::ParseResultColumn(
      remote::result::Column<remote::ProbeMore>());
  REQUIRE(c);
  CHECK_NOTHROW(remote::ValidateInspectionValue(
      remote::contract::ResultSchema(*c), j, "probe", "/result"));
}

// The regression: list_routes' row lacked fields add_route's had, and every
// strict call on a flexible route broke. A route is now one struct.
TEST_CASE("the route rows are RouteRow, by construction",
          "[remote][contract]") {
  const std::string route = remote::result::Column<remote::RouteRow>();
  for (const char* m :
       {"add_route", "set_route", "set_route_wires", "insert_route_node"}) {
    INFO(m);
    const std::string text(Row(m).returns.Text());
    CHECK(Row(m).returns.StructBacked());
    CHECK(text.rfind(route, 0) == 0);
  }
  const std::string list(Row("list_routes").returns.Text());
  CHECK(list.find("routes:{" + route + "}[]") != std::string::npos);
  CHECK(route.find("length_mode?:string") != std::string::npos);
  CHECK(route.find("segments?:{from:int") != std::string::npos);
  // the server's check reads the struct's text
  CHECK(remote::returns::ReturnsSchemaOf("list_routes") != nullptr);
}

TEST_CASE("every result schema carries the envelope", "[remote][contract]") {
  const auto c = remote::contract::ParseResultColumn("a:int");
  REQUIRE(c);
  const json s = remote::contract::ResultSchema(*c);
  REQUIRE(s["properties"].contains("links_updated"));
  CHECK(s["properties"]["links_updated"]["items"]["properties"]["broken"]
         ["items"]["required"] == json::array({"feature_id", "name", "error"}));
}

TEST_CASE("a struct-backed row names its fields", "[remote][contract]") {
  const remote::ReturnsColumn r = remote::Returns<remote::RouteReport>();
  CHECK(r.Names("errored_routes"));
  CHECK_FALSE(r.Names("requirements"));
  CHECK_FALSE(r.Names("route")); // a field, not a substring
}
