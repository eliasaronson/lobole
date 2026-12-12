// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// An element field given as ONE query (remote/ElementQuery.h): a Fillet's
// edges, a Shell's open_faces, a Draft's faces, resolved to stable names
// when the feature is added (docs/modeling/README.md#selecting-by-query).
// Through the RPC handlers, the path an agent uses.

#include <catch2/catch_test_macros.hpp>

#include "core/Command.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/io/Serialization.h"
#include "remote/ElementQuery.h"
#include "remote/RemoteMeasure.h"
#include "remote/RemoteModeling.h"
#include "ui/AppState.h"
#include "ui/DocumentSlots.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <set>
#include <string>

#include <unistd.h>

using nlohmann::json;

namespace {

struct Fixture {
  ui::AppState state;
  Fixture() {
    state.document = std::make_unique<Document>();
    state.commands = std::make_unique<CommandStack>();
    ui::EnsureParts(state);
  }
  json Call(const std::string& method, const json& params) {
    remote::RpcParams p{params};
    std::optional<json> r =
        remote::HandleModelingRpc(state, *state.document, method, p);
    if (!r)
      r = remote::HandleMeasureRpc(state, state.document.get(), method, p);
    REQUIRE(r.has_value());
    return *r;
  }
  // The refusal's text; fails when the call was accepted.
  std::string Refused(const std::string& method, const json& params) {
    try {
      Call(method, params);
    } catch (const std::exception& e) {
      return e.what();
    }
    FAIL("accepted: " << params.dump());
    return {};
  }
  // A 40 x 30 x 5 plate with four 4 mm holes; returns the extrude's id.
  uint64_t Plate() {
    json entities =
        json::array({{{"type", "rect"}, {"c1", {-20, -15}}, {"c2", {20, 15}}}});
    for (const double x : {-12.0, 12.0})
      for (const double y : {-8.0, 8.0})
        entities.push_back(
            {{"type", "circle"}, {"center", {x, y}}, {"radius", 2.0}});
    const uint64_t sk = Call("add_feature", {{"feature",
                                              {{"type", "Sketch"},
                                               {"name", "S"},
                                               {"plane",
                                                {{"origin", {0, 0, 0}},
                                                 {"normal", {0, 0, 1}},
                                                 {"uAxis", {1, 0, 0}}}},
                                               {"entities", entities}}}})
                            .at("id");
    return Call("add_feature", {{"feature",
                                 {{"type", "Extrude"},
                                  {"name", "Plate"},
                                  {"sketch_id", sk},
                                  {"distance", 5.0}}}})
        .at("id");
  }
  json StoredEdges(uint64_t id) {
    const Feature* f = state.document->FindFeatureById(id);
    REQUIRE(f != nullptr);
    return DocumentIO::FeatureToJson(*f).at("edges");
  }
};

std::set<std::string> Names(const json& refs) {
  std::set<std::string> out;
  for (const json& r : refs)
    out.insert(r.contains("element") ? r.at("element").get<std::string>()
                                     : std::string());
  return out;
}

} // namespace

TEST_CASE("A Fillet's edges by query resolve to the names it matched",
          "[remote][toponaming]") {
  Fixture fx;
  const uint64_t plate = fx.Plate();
  const json query = {
      {"made_by", plate}, {"circular", true}, {"expected_count", 8}};
  const json r = fx.Call("add_feature", {{"feature",
                                          {{"type", "Fillet"},
                                           {"name", "Round"},
                                           {"radius", 0.5},
                                           {"edges", query}}}});
  REQUIRE(r.at("regen").at("ok").get<bool>());
  const json& resolved = r.at("resolved");
  CHECK(resolved.at("field") == "edges");
  CHECK(resolved.at("count") == 8);
  // The stored feature holds the eight names and no query: what get_state
  // and the file carry.
  const json stored = fx.StoredEdges(r.at("id"));
  REQUIRE(stored.is_array());
  CHECK(stored.size() == 8);
  CHECK(Names(stored) == Names(resolved.at("elements")));
  for (const json& e : stored)
    CHECK(e.at("feature_id") == plate);
}

TEST_CASE("A query matching another count is refused, changing nothing",
          "[remote][toponaming]") {
  Fixture fx;
  const uint64_t plate = fx.Plate();
  const size_t features = fx.state.document->FeatureCount();
  const size_t undo = fx.state.commands->UndoDepth();
  const uint64_t version = fx.state.document->Version();
  const std::string why = fx.Refused(
      "add_feature",
      {{"feature",
        {{"type", "Fillet"},
         {"name", "Round"},
         {"radius", 0.5},
         {"edges",
          {{"made_by", plate}, {"circular", true}, {"expected_count", 4}}}}}});
  CHECK(why.find("matched 8 edges") != std::string::npos);
  CHECK(why.find("expected_count is 4") != std::string::npos);
  // ...naming the eight, so the corrected call needs no lookup.
  const json q = fx.Call(
      "query_geometry",
      {{"element_type", "edge"}, {"made_by", plate}, {"circular", true}});
  for (const json& m : q.at("matches"))
    CHECK(why.find(m.at("element").get<std::string>()) != std::string::npos);
  CHECK(fx.state.document->FeatureCount() == features);
  CHECK(fx.state.commands->UndoDepth() == undo);
  CHECK(fx.state.document->Version() == version);
}

TEST_CASE("A feature query refuses a missing count and an unknown key",
          "[remote][toponaming]") {
  Fixture fx;
  const uint64_t plate = fx.Plate();
  const auto fillet = [&](const json& edges) {
    return json{{"feature",
                 {{"type", "Fillet"},
                  {"name", "Round"},
                  {"radius", 0.5},
                  {"edges", edges}}}};
  };
  CHECK(fx.Refused("add_feature",
                   fillet({{"made_by", plate}, {"circular", true}}))
            .find("needs expected_count") != std::string::npos);
  const std::string unknown = fx.Refused(
      "add_feature",
      fillet({{"made_by", plate}, {"circulr", true}, {"expected_count", 8}}));
  CHECK(unknown.find("'circulr'") != std::string::npos);
  CHECK(unknown.find("circular") != std::string::npos); // the accepted set
  CHECK(fx.Refused("add_feature", fillet({{"made_by", plate},
                                          {"circular", true},
                                          {"between", {"x", "y"}},
                                          {"expected_count", 1}}))
            .find("no face named 'x'") != std::string::npos);
  CHECK(fx.state.document->FeatureCount() == 2);
}

TEST_CASE("query_geometry and a feature query select the same elements",
          "[remote][toponaming]") {
  Fixture fx;
  const uint64_t plate = fx.Plate();
  const json q = fx.Call("query_geometry", {{"element_type", "edge"},
                                            {"made_by", plate},
                                            {"circular", true},
                                            {"radius", 2.0},
                                            {"expected_count", 8}});
  CHECK(q.at("ok").get<bool>());
  const json r = fx.Call("add_feature", {{"feature",
                                          {{"type", "Chamfer"},
                                           {"name", "Bevel"},
                                           {"radius", 0.3},
                                           {"edges",
                                            {{"made_by", plate},
                                             {"circular", true},
                                             {"radius", 2.0},
                                             {"expected_count", 8}}}}}});
  CHECK(Names(q.at("matches")) == Names(r.at("resolved").at("elements")));
}

TEST_CASE("between picks the top rim of a slab", "[remote][toponaming]") {
  Fixture fx;
  const uint64_t plate = fx.Plate();
  const std::string top = std::to_string(plate) + "/cap1";
  // The top face by name, the walls by a face query: the four outer edges
  // of the top, and not the hole rims (those join the top to a bore, made
  // by the plate too, so the query says plane).
  const json q = fx.Call(
      "query_geometry",
      {{"element_type", "edge"},
       {"between",
        {top,
         {{"made_by", plate}, {"role", "side"}, {"geometry_type", "plane"}}}},
       {"expected_count", 4}});
  CHECK(q.at("ok").get<bool>());
  const json r = fx.Call("add_feature", {{"feature",
                                          {{"type", "Fillet"},
                                           {"name", "Rim"},
                                           {"radius", 1.0},
                                           {"edges",
                                            {{"between",
                                              {top,
                                               {{"made_by", plate},
                                                {"role", "side"},
                                                {"geometry_type", "plane"},
                                                {"expected_count", 4}}}},
                                             {"expected_count", 4}}}}}});
  REQUIRE(r.at("regen").at("ok").get<bool>());
  CHECK(Names(r.at("resolved").at("elements")) == Names(q.at("matches")));
  for (const json& m : q.at("matches"))
    CHECK(m.at("midpoint")[2].get<double>() == 5.0);
}

TEST_CASE("modify_feature resolves a query on the bodies before the feature",
          "[remote][toponaming]") {
  Fixture fx;
  const uint64_t plate = fx.Plate();
  const uint64_t id = fx.Call("add_feature", {{"feature",
                                               {{"type", "Fillet"},
                                                {"name", "Round"},
                                                {"radius", 0.5},
                                                {"edges",
                                                 {{"made_by", plate},
                                                  {"circular", true},
                                                  {"expected_count", 8}}}}}})
                          .at("id");
  // The rims it consumed are the input of the replacement, not the output.
  const json r = fx.Call(
      "modify_feature",
      {{"feature_id", id},
       {"feature",
        {{"type", "Fillet"},
         {"radius", 0.4},
         {"edges",
          {{"made_by", plate}, {"circular", true}, {"expected_count", 8}}}}}});
  CHECK(r.at("resolved").at("count") == 8);
  CHECK(fx.StoredEdges(id).size() == 8);
}

TEST_CASE("Shell and Draft take a face query", "[remote][toponaming]") {
  Fixture fx;
  const uint64_t plate = fx.Plate();
  const json shell = fx.Call(
      "add_feature",
      {{"feature",
        {{"type", "Shell"},
         {"name", "Hollow"},
         {"body_id", plate},
         {"thickness", 1.0},
         {"open_faces",
          {{"made_by", plate}, {"role", "end_cap"}, {"expected_count", 1}}}}}});
  CHECK(shell.at("resolved").at("field") == "open_faces");
  CHECK(shell.at("resolved").at("count") == 1);
  fx.state.commands->Undo(*fx.state.document);
  // circular is an edge's: a face query refuses it rather than ignore it.
  CHECK(fx.Refused("add_feature", {{"feature",
                                    {{"type", "Draft"},
                                     {"name", "Taper"},
                                     {"body_id", plate},
                                     {"neutral_plane", "xy"},
                                     {"faces",
                                      {{"made_by", plate},
                                       {"circular", true},
                                       {"expected_count", 4}}}}}})
            .find("circular is for edges") != std::string::npos);
}

TEST_CASE("A match with no stable name is refused naming it",
          "[remote][toponaming]") {
  Fixture fx;
  const uint64_t plate = fx.Plate();
  // The bodies as a feature without edge names would leave them: the
  // resolver sees elements it cannot store.
  std::vector<Body> bodies = fx.state.document->GetBodies();
  REQUIRE(bodies.size() == 1);
  bodies[0].elementMap.edgeNames.clear();
  json spec = {
      {"type", "Fillet"},
      {"edges",
       {{"geometry_type", "circle"}, {"radius", 2.0}, {"expected_count", 8}}}};
  try {
    (void)remote::ResolveElementQuery(fx.state, *fx.state.document, bodies,
                                      spec);
    FAIL("an unnamed match was accepted");
  } catch (const std::runtime_error& e) {
    const std::string why = e.what();
    CHECK(why.find("no stable name") != std::string::npos);
    CHECK(why.find("of body 0") != std::string::npos);
  }
  CHECK(spec.at("edges").is_object()); // nothing replaced
  (void)plate;
}

TEST_CASE("A file whose Fillet holds a query is refused on open",
          "[remote][toponaming][io]") {
  Fixture fx;
  const uint64_t plate = fx.Plate();
  fx.Call(
      "add_feature",
      {{"feature",
        {{"type", "Fillet"},
         {"name", "Round"},
         {"radius", 0.5},
         {"edges",
          {{"made_by", plate}, {"circular", true}, {"expected_count", 8}}}}}});
  json fillet = DocumentIO::FeatureToJson(*fx.state.document->GetFeature(2));
  fillet["edges"] = {{"made_by", plate}, {"expected_count", 8}};
  try {
    (void)DocumentIO::FeatureFromJson(fillet);
    FAIL("a stored query was read");
  } catch (const std::exception& e) {
    CHECK(std::string(e.what()).find("a stored feature names its elements") !=
          std::string::npos);
  }
  // And the whole file, through the loader.
  const auto dir = std::filesystem::temp_directory_path() /
                   ("lobole_element_query_" + std::to_string(::getpid()));
  std::filesystem::create_directories(dir);
  const auto path = dir / "part.json";
  REQUIRE(DocumentIO::Save(*fx.state.document, path.string()).has_value());
  json file;
  {
    std::ifstream in(path);
    in >> file;
  }
  bool edited = false;
  for (json& f : file.at("features"))
    if (f.value("type", "") == "Fillet") {
      f["edges"] = {{"made_by", plate}, {"expected_count", 8}};
      edited = true;
    }
  REQUIRE(edited);
  {
    std::ofstream out(path);
    out << file.dump();
  }
  const auto loaded = DocumentIO::Load(path.string());
  CHECK_FALSE(loaded.has_value());
  if (!loaded.has_value())
    CHECK(loaded.error().find("holds a query") != std::string::npos);
  std::filesystem::remove_all(dir);
}

TEST_CASE("query_geometry reports dihedral_deg, tolerance_mm and "
          "min_curvature_radius_mm, and check_geometry accepts deep",
          "[remote][toponaming]") {
  Fixture fx;
  const uint64_t plate = fx.Plate();
  (void)plate;

  const json edges = fx.Call("query_geometry", {{"element_type", "edge"}});
  REQUIRE_FALSE(edges.at("matches").empty());
  // A 40 x 30 x 5 plate with four bores: its twelve outside edges and the
  // eight rims of its bores are all square, the solid's interior angle 90
  // degrees at each.
  int square = 0;
  for (const json& m : edges.at("matches")) {
    CHECK(m.contains("tolerance_mm"));
    CHECK(m.at("tolerance_mm").get<double>() > 0.0);
    if (!m.contains("dihedral_deg"))
      continue;
    const double deg = m.at("dihedral_deg").get<double>();
    CAPTURE(m);
    CHECK(std::abs(deg - 90.0) < 1e-6);
    square++;
  }
  CHECK(square == 20);

  const json cyls = fx.Call("query_geometry", {{"element_type", "face"},
                                               {"geometry_type", "cylinder"},
                                               {"radius", 2.0}});
  REQUIRE(cyls.at("count").get<size_t>() == 4);
  REQUIRE(cyls.at("matches").at(0).contains("min_curvature_radius_mm"));
  CHECK(
      std::abs(
          cyls.at("matches").at(0).at("min_curvature_radius_mm").get<double>() -
          2.0) < 1e-6);
  // A bore is hollowed into the plate: its signed radius is negative.
  for (const json& m : cyls.at("matches"))
    CHECK(std::abs(m.at("min_curvature_radius_signed_mm").get<double>() + 2.0) <
          1e-6);

  const json planes = fx.Call(
      "query_geometry", {{"element_type", "face"}, {"geometry_type", "plane"}});
  REQUIRE_FALSE(planes.at("matches").empty());
  CHECK_FALSE(planes.at("matches").at(0).contains("min_curvature_radius_mm"));

  const json cg = fx.Call("check_geometry", {{"deep", true}});
  CHECK(cg.at("ok").get<bool>());
  CHECK(cg.at("valid").get<bool>());
  REQUIRE(cg.contains("deep"));
  CHECK(cg.at("deep").at("checked").get<bool>());
  CHECK(cg.at("deep").at("reasons").empty());
  REQUIRE(cg.at("bodies").size() == 1);
  CHECK(cg.at("bodies").at(0).contains("max_tolerance_mm"));
  CHECK(cg.at("bodies").at(0).at("loose").empty());
  CHECK(cg.at("bodies").at(0).at("deep").at("checked").get<bool>());

  CHECK(fx.Refused("check_geometry", {{"deep", "yes"}}).find("deep") !=
        std::string::npos);
}
