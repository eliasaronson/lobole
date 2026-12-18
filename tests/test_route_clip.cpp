// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// clip_route and route_clip_sites in the app (docs/assemblies/routing.md
// #clip-sites): a hose 20 mm over a plate, a clip part with its bore and
// seat Frames. The search changes nothing; the clips it chooses are placed,
// each a stop of the run and held by a clip joint, the run's spacing then
// kept, the plate a route input; one undo takes clips, stops and joints;
// a site that stands off is refused with nothing placed, and placed on a
// spacer that fills it.

#include "core/Command.h"
#include "core/Document.h"
#include "core/Occurrence.h"
#include "core/RouteAsked.h"
#include "core/RouteSites.h"
#include "core/RouteSolve.h"
#include "core/features/FrameFeature.h"
#include "core/io/SerializationInternal.h"
#include "remote/RemoteRouting.h"
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/BackgroundJobs.h"
#include "ui/DocumentSlots.h"
#include "ui/RouteActions.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <nlohmann/json.hpp>

#include <cmath>
#include <memory>
#include <set>
#include <string>
#include <utility>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
using nlohmann::json;

namespace {

void AddFrame(Document& d, const std::string& name, glm::dvec3 origin,
              glm::dvec3 z, double bore) {
  auto f = std::make_unique<FrameFeature>(name, FrameKind::Explicit);
  for (int i = 0; i < 3; i++)
    f->origin[i] = origin[i];
  f->zAxis = z;
  f->xAxis = std::abs(z.z) < 0.9 ? glm::dvec3(0, 0, 1) : glm::dvec3(1, 0, 0);
  if (bore > 0.0)
    f->route = FrameRoute{ExprValue{bore}, std::nullopt, std::nullopt};
  d.AddFeature(std::move(f));
}

// Ports 1000 mm apart along X, a 1200 mm plate whose top is 20 mm under the
// run, and a clip: a 10 mm wide block round a 12 mm bore along X, its seat
// `seatMm` under the bore's axis.
struct Rig {
  ui::AppState state;
  uint64_t occA = 0, occB = 0, plateOcc = 0, platePart = 0;
  uint64_t clipPart = 0, spacerPart = 0;
  uint64_t asmSlot = 0;
  uint64_t route = 0;

  explicit Rig(double seatMm = 20.0, bool block = false,
               RouteKind kind = RouteKind::Hose, bool tube = false,
               double tubeRadiusMm = 18.5, bool roof = false) {
    state.document = std::make_unique<Document>();
    state.commands = std::make_unique<CommandStack>();
    ui::EnsureParts(state);
    state.parts.at(0).name = "Fitting";
    AddFrame(*state.document, "Outlet", {0, 0, 0}, {1, 0, 0}, 12.0);
    const uint64_t partA = state.parts.at(0).id;
    ui::AddPart(state, "Block");
    AddFrame(*state.document, "Inlet", {0, 0, 0}, {-1, 0, 0}, 12.0);
    const uint64_t partB = state.parts.back().id;
    ui::AddPart(state, "Plate");
    if (tube) // a tube along the run, its top 21.5 mm under it
      state.document->AddFeature(std::make_unique<CylinderFeature>(
          "Plate", glm::dvec3(-100, -21.5 - tubeRadiusMm, 0.3),
          glm::dvec3(1, 0, 0), tubeRadiusMm, 1200.0));
    else
      state.document->AddFeature(std::make_unique<BoxFeature>(
          "Plate", glm::dvec3(-100, -30, -50), 1200.0, 10.0, 100.0));
    if (block) // a second body of the plate's, 18 mm from the run at x 500
      state.document->AddFeature(std::make_unique<BoxFeature>(
          "Slab", glm::dvec3(470, -18, 10), 60.0, 3.0, 20.0));
    if (roof) // a second body of the plate's 20 mm over the run: it holds
      state.document->AddFeature(std::make_unique<BoxFeature>(
          "Roof", glm::dvec3(-100, 20, -50), 1200.0, 10.0, 100.0));
    state.document->Regenerate();
    platePart = state.parts.back().id;
    ui::AddPart(state, "P-clip");
    AddFrame(*state.document, "Bore", {0, 0, 0}, {1, 0, 0}, 12.0);
    AddFrame(*state.document, "Seat", {0, -seatMm, 0}, {0, -1, 0}, 0.0);
    state.document->AddFeature(std::make_unique<BoxFeature>(
        "Clip", glm::dvec3(-5, -seatMm, -8), 10.0, seatMm + 8.0, 16.0));
    state.document->Regenerate();
    clipPart = state.parts.back().id;
    ui::AddPart(state, "Spacer");
    AddFrame(*state.document, "Foot", {0, 0, 0}, {0, 0, 1}, 0.0);
    state.document->AddFeature(std::make_unique<BoxFeature>(
        "Spacer", glm::dvec3(-6, -8, 0), 12.0, 16.0, 5.0));
    state.document->Regenerate();
    spacerPart = state.parts.back().id;
    asmSlot = ui::AddAssembly(state, "Rig");
    AssemblyDocument& a = *state.assembly;
    Occurrence oa;
    oa.name = "Fitting";
    oa.partId = partA;
    oa.fixed = true;
    occA = a.AddOccurrence(oa);
    Occurrence ob;
    ob.name = "Block";
    ob.partId = partB;
    ob.fixed = true;
    ob.position = {1000, 0, 0};
    occB = a.AddOccurrence(ob);
    Occurrence op;
    op.name = "Plate";
    op.partId = platePart;
    op.fixed = true;
    plateOcc = a.AddOccurrence(op);
    ui::SolveActiveAssembly(state);
    Route h;
    h.name = "Hose";
    h.kind = kind;
    h.section.odMm = 10.0;
    h.section.wallMm = 2.0;
    h.section.minBendRadiusMm = 40.0;
    h.maxUnsupportedMm = 250.0;
    RouteNode n1;
    n1.id = 1;
    n1.name = "Outlet";
    n1.kind = RouteNodeKind::Stop;
    n1.at.occurrenceId = occA;
    n1.at.anchor.frameId = 1;
    RouteNode n2 = n1;
    n2.id = 2;
    n2.name = "Inlet";
    n2.at.occurrenceId = occB;
    h.nodes = {n1, n2};
    std::string why;
    route = ui::AddRoute(state, h, &why);
    INFO(why);
    REQUIRE(route != 0);
  }
  json Call(const std::string& m, const json& params) {
    const auto out =
        remote::HandleRoutingRpc(state, m, remote::RpcParams(params));
    REQUIRE(out);
    return *out;
  }
  json Clip() const {
    return {{"part", "P-clip"}, {"frame", "Bore"}, {"seat", "Seat"}};
  }
  const Route& R() const { return *state.assembly->FindRouteById(route); }
};

const route::Check* CheckOf(const Route& r, const std::string& name) {
  for (const route::Check& c : r.solved->checks)
    if (c.name == name)
      return &c;
  return nullptr;
}

} // namespace

TEST_CASE("route_clip_sites finds where clips hold a hose and changes "
          "nothing",
          "[route][route_sites]") {
  Rig r;
  const uint64_t version = r.state.assembly->Version();
  const size_t undo = r.state.assemblyHistory.undo.size();
  const json out = r.Call("route_clip_sites", {{"route", "Hose"},
                                               {"on", {"Plate"}},
                                               {"clip", r.Clip()},
                                               {"rejected", true}});
  CHECK(r.state.assembly->Version() == version);
  CHECK(r.state.assemblyHistory.undo.size() == undo);
  CHECK_THAT(out.at("spacing_mm").get<double>(), WithinAbs(250.0, 1e-9));
  CHECK_THAT(out.at("reach_mm").get<double>(), WithinAbs(20.0, 1e-9));
  CHECK_THAT(out.at("width_mm").get<double>(), WithinAbs(10.0, 1e-9));
  REQUIRE(out.at("supports").size() == 3);
  REQUIRE(out.at("chosen").size() == 3);
  CHECK(out.at("unsupported").empty());
  for (const json& c : out.at("chosen")) {
    CHECK(c.at("on") == "Plate");
    CHECK(c.at("stand_off_mm").get<double>() == 0.0);
  }
  CHECK(out.at("longest_mm").get<double>() <= 250.0 + 1e-6);
  // every place turned down says by which rule (here, past the plate's
  // ends there is no surface at all; on it, none is)
  for (const json& c : out.at("rejected")) {
    CHECK(!c.at("rule").get<std::string>().empty());
    CHECK(c.contains("reason"));
  }
  // neither a spacing nor the route's: refused
  json p = {{"route", "Hose"},
            {"on", {"Plate"}},
            {"reach_mm", 20.0},
            {"width_mm", 10.0}};
  r.state.assembly->FindRouteById(r.route)->maxUnsupportedMm.reset();
  CHECK_THROWS_WITH(r.Call("route_clip_sites", p),
                    ContainsSubstring("spacing_mm"));
}

TEST_CASE("An occurrence path is a name, an id, a path or a list of ids, "
          "wherever a routing call takes one",
          "[route][route_sites]") {
  // docs/assemblies/routing.md#clip-sites: `on`, `keep_clear` and
  // `clearance_to` take [occurrence paths or ids]; an id chain written as a
  // list was refused as "no occurrence '[3]'".
  Rig r;
  const auto sites = [&](const json& on) {
    return r
        .Call("route_clip_sites",
              {{"route", "Hose"}, {"on", on}, {"clip", r.Clip()}})
        .at("chosen");
  };
  const json byName = sites(json::array({"Plate"}));
  REQUIRE(!byName.empty());
  CHECK(sites(json::array({r.plateOcc})) == byName);
  CHECK(sites(json::array({std::to_string(r.plateOcc)})) == byName);
  CHECK(sites(json::array({json::array({r.plateOcc})})) == byName);
  json keep = {{"route", "Hose"}, {"on", {"Plate"}}, {"clip", r.Clip()}};
  keep["keep_clear"] = json::array({"Block"});
  const json keptByName = r.Call("route_clip_sites", keep);
  keep["keep_clear"] = json::array({json::array({r.occB})});
  CHECK(r.Call("route_clip_sites", keep) == keptByName);
  json report = {{"route", "Hose"}};
  report["clearance_to"] = json::array({"Plate"});
  const json named = r.Call("route_report", report);
  report["clearance_to"] = json::array({json::array({r.plateOcc})});
  CHECK(r.Call("route_report", report) == named);
  // anything else is refused naming what is taken
  for (const json& bad :
       {json(-1), json(1.5), json::array(), json::array({"Plate"}),
        json::object({{"occurrence", 1}})})
    CHECK_THROWS_WITH(sites(json::array({bad})),
                      ContainsSubstring("a list of ids"));
}

TEST_CASE("route_report and route_clip_sites off the frame answer what they "
          "answer in place, and a cancelled one answers nothing",
          "[route][route_sites]") {
  Rig r;
  r.Call("set_route", {{"route", "Hose"}, {"clearance_mm", 2.0}});
  struct Ask {
    const char* method;
    json params;
  };
  const std::vector<Ask> asks = {
      {"route_report", {{"route", "Hose"}, {"directions", true}}},
      {"route_clip_sites",
       {{"route", "Hose"},
        {"on", {"Plate"}},
        {"clip", r.Clip()},
        {"rejected", true}}}};
  for (const Ask& ask : asks) {
    INFO(ask.method);
    const json here = r.Call(ask.method, ask.params);
    const remote::RpcParams p(ask.params);
    const auto wait = remote::ParkRoutingRequest(r.state, ask.method, p);
    REQUIRE(wait);
    REQUIRE(ui::BackgroundJobRunning(r.state, ask.method));
    // it answers for the assembly it was asked of, whatever comes after
    Occurrence* plate = r.state.assembly->FindById(r.plateOcc);
    const glm::dvec3 stood = plate->position;
    plate->position.y -= 5.0;
    ui::JoinBackgroundJobs(r.state, ask.method);
    plate->position = stood;
    json got;
    REQUIRE(wait->Poll(r.state, p, got) == remote::Parking::Next::Answer);
    CHECK(got == here);

    const auto stopped = remote::ParkRoutingRequest(r.state, ask.method, p);
    REQUIRE(stopped);
    CHECK(ui::CancelBackgroundJobs(r.state, ask.method) == 1);
    ui::JoinBackgroundJobs(r.state, ask.method);
    CHECK_THROWS_WITH(stopped->Poll(r.state, p, got),
                      ContainsSubstring("was cancelled"));

    // a call that is refused starts no job: the handler refuses it
    json bad = ask.params;
    bad["route"] = "No such run";
    CHECK(remote::ParkRoutingRequest(r.state, ask.method,
                                     remote::RpcParams(bad)) == nullptr);
    bad = ask.params;
    bad["rout"] = 1;
    CHECK(remote::ParkRoutingRequest(r.state, ask.method,
                                     remote::RpcParams(bad)) == nullptr);
    CHECK_FALSE(ui::BackgroundJobRunning(r.state, ask.method));
  }
}

TEST_CASE("clip_route finds its sites off the frame and places them as its "
          "handler does",
          "[route][route_sites]") {
  const auto ask = [](const Rig& r) {
    return json{{"route", "Hose"}, {"on", {"Plate"}}, {"clip", r.Clip()}};
  };
  Rig inPlace;
  const json here = inPlace.Call("clip_route", ask(inPlace));

  Rig r;
  const json params = ask(r);
  const remote::RpcParams p(params);
  const size_t occs = r.state.assembly->GetOccurrences().size();
  const size_t undo = r.state.assemblyHistory.undo.size();
  const uint64_t version = r.state.assembly->Version();
  const auto untouched = [&] {
    return r.state.assembly->GetOccurrences().size() == occs &&
           r.state.assemblyHistory.undo.size() == undo &&
           r.R().nodes.size() == 2;
  };
  json got;
  // cancelled: refused, nothing placed
  auto wait = remote::ParkRoutingRequest(r.state, "clip_route", p);
  REQUIRE(wait);
  CHECK(ui::CancelBackgroundJobs(r.state, "clip_route") == 1);
  ui::JoinBackgroundJobs(r.state, "clip_route");
  CHECK_THROWS_WITH(wait->Poll(r.state, p, got),
                    ContainsSubstring("was cancelled"));
  CHECK(untouched());
  CHECK(r.state.assembly->Version() == version);

  // the assembly, or a part, edited before the sites landed: refused
  for (const bool part : {false, true}) {
    wait = remote::ParkRoutingRequest(r.state, "clip_route", p);
    REQUIRE(wait);
    REQUIRE(ui::BackgroundJobRunning(r.state, "clip_route"));
    if (part)
      AddFrame(*ui::PartDocById(r.state, r.platePart), "Mark", {0, 0, 0},
               {0, 0, 1}, 0.0);
    else
      r.state.assembly->BumpVersion();
    ui::JoinBackgroundJobs(r.state, "clip_route");
    REQUIRE(wait->Poll(r.state, p, got) == remote::Parking::Next::Dispatch);
    CHECK_THROWS_WITH(r.Call("clip_route", params),
                      ContainsSubstring("the document changed while"));
    CHECK(untouched());
  }

  // a call that is refused starts no job: the handler refuses it
  for (const auto& [key, value] :
       {std::pair<const char*, json>{"route", "No such run"}, {"rout", 1}}) {
    json bad = params;
    bad[key] = value;
    CHECK(remote::ParkRoutingRequest(r.state, "clip_route",
                                     remote::RpcParams(bad)) == nullptr);
  }
  CHECK_FALSE(ui::BackgroundJobRunning(r.state, "clip_route"));

  // left alone: the clips its handler places by itself, as one undo step,
  // once the run with their stops is solved on its route_edit job
  wait = remote::ParkRoutingRequest(r.state, "clip_route", p);
  REQUIRE(wait);
  CHECK(untouched()); // nothing before the sites are found
  ui::JoinBackgroundJobs(r.state, "clip_route");
  REQUIRE(wait->Poll(r.state, p, got) == remote::Parking::Next::Wait);
  CHECK(untouched()); // nor before the run is solved
  ui::JoinBackgroundJobs(r.state, "route_edit");
  REQUIRE(wait->Poll(r.state, p, got) == remote::Parking::Next::Dispatch);
  CHECK(r.Call("clip_route", params) == here);
  CHECK(r.state.assemblyHistory.undo.size() == undo + 1);
}

TEST_CASE("a route edit is solved off the frame and lands as it is made in "
          "place",
          "[route][route_sites]") {
  // Each edit that solves a route: its handler run as a trial that changes
  // nothing, the route solved on a route_edit job, then the handler again
  // -- building nothing on the frame -- answering what it answers in place.
  struct Ask {
    std::string method;
    json params;
  };
  const auto stop = [](uint64_t occ, const char* frame) {
    json at = {{"occurrence", occ}, {"frame", frame}};
    return json{{"stop", at}};
  };
  const auto asks = [&](const Rig& r, bool clears) {
    json via = {{"occurrence", r.plateOcc}};
    via["point_mm"] = json::array({500.0, 40.0, 30.0});
    json insert = {{"route", "Hose"}};
    insert["node"] = json{{"via", via}};
    json add = {{"name", "Second"},
                {"kind", "hose"},
                {"od_mm", 6.0},
                {"wall_mm", 1.0},
                {"min_bend_radius_mm", 30.0},
                {"slack_pct", 0.0}};
    add["nodes"] = json::array({stop(r.occA, "Outlet"), stop(r.occB, "Inlet")});
    if (clears)
      add["clearance_mm"] = 1.0;
    json set = {{"route", "Hose"}, {"clearance_mm", 1.5}};
    json clip = {{"route", "Hose"}, {"clip", r.Clip()}};
    clip["on"] = json::array({"Plate"});
    return std::vector<Ask>{{"set_route", set},
                            {"insert_route_node", insert},
                            {"add_route", add},
                            {"clip_route", clip}};
  };
  const auto rig = [](bool clears) {
    auto r = std::make_unique<Rig>();
    if (clears)
      r->Call("set_route", {{"route", "Hose"}, {"clearance_mm", 2.0}});
    return r;
  };
  const json none = json::object();
  for (const bool clears : {false, true}) {
    for (size_t k = 0; k < 4; k++) {
      const auto inPlace = rig(clears);
      const Ask in = asks(*inPlace, clears)[k];
      INFO(in.method << (clears ? " keeping a clearance" : ""));
      const json here = inPlace->Call(in.method, in.params);

      const auto r = rig(clears);
      const Ask ask = asks(*r, clears)[k];
      const remote::RpcParams p(ask.params);
      ui::AppState& st = r->state;
      const size_t undo = st.assemblyHistory.undo.size();
      const size_t parts = st.parts.size();
      const uint64_t saved = st.assembly->SaveStamp();
      const json before = r->Call("list_routes", none);
      const auto untouched = [&] {
        return st.assemblyHistory.undo.size() == undo &&
               st.parts.size() == parts && st.assembly->SaveStamp() == saved &&
               r->Call("list_routes", none) == before;
      };
      // nothing solved yet, in this process: what lands is the job's
      route::RunStore::Shared().Clear();
      json got;
      auto wait = remote::ParkRoutingRequest(st, ask.method, p);
      REQUIRE(wait);
      if (ask.method == "clip_route") {
        ui::JoinBackgroundJobs(st, "clip_route");
        REQUIRE(wait->Poll(st, p, got) == remote::Parking::Next::Wait);
      }
      REQUIRE(ui::BackgroundJobRunning(st, "route_edit"));
      CHECK(untouched()); // the trial put everything back
      ui::JoinBackgroundJobs(st, "route_edit");
      REQUIRE(wait->Poll(st, p, got) == remote::Parking::Next::Dispatch);
      const uint64_t built = route::ThreadBuildCount();
      CHECK(r->Call(ask.method, ask.params) == here);
      CHECK(route::ThreadBuildCount() == built); // nothing on the frame
      CHECK(st.assemblyHistory.undo.size() == undo + 1);

      // cancelled, or overtaken by an edit: refused, nothing changed
      const auto r2 = rig(clears);
      ui::AppState& s2 = r2->state;
      for (const bool cancel : {true, false}) {
        INFO((cancel ? "cancelled" : "overtaken"));
        const size_t undo2 = s2.assemblyHistory.undo.size();
        const json before2 = r2->Call("list_routes", none);
        wait = remote::ParkRoutingRequest(s2, ask.method, p);
        REQUIRE(wait);
        if (ask.method == "clip_route") {
          ui::JoinBackgroundJobs(s2, "clip_route");
          REQUIRE(wait->Poll(s2, p, got) == remote::Parking::Next::Wait);
        }
        if (cancel)
          CHECK(ui::CancelBackgroundJobs(s2, "route_edit") == 1);
        else
          AddFrame(*ui::PartDocById(s2, r2->platePart), "Mark", {0, 0, 0},
                   {0, 0, 1}, 0.0);
        ui::JoinBackgroundJobs(s2, "route_edit");
        if (cancel) {
          CHECK_THROWS_WITH(wait->Poll(s2, p, got),
                            ContainsSubstring("was cancelled"));
        } else {
          REQUIRE(wait->Poll(s2, p, got) == remote::Parking::Next::Dispatch);
          CHECK_THROWS_WITH(r2->Call(ask.method, ask.params),
                            ContainsSubstring("the document changed while"));
        }
        CHECK(s2.assemblyHistory.undo.size() == undo2);
        CHECK(r2->Call("list_routes", none) == before2);
      }
    }
  }
}

TEST_CASE("set_route's nodes keep the ids of those still in their place",
          "[route]") {
  Rig r;
  const auto stop = [](const char* occ, const char* frame) {
    return json{{"stop", {{"occurrence", occ}, {"frame", frame}}}};
  };
  const auto via = [](double x) {
    return json{{"via", {{"occurrence", "Plate"}, {"point_mm", {x, 5, 0}}}}};
  };
  const json a = stop("Fitting", "Outlet"), z = stop("Block", "Inlet");
  const auto ids = [&] {
    std::vector<uint64_t> out;
    for (const RouteNode& n : r.R().nodes)
      out.push_back(n.id);
    return out;
  };
  r.Call("set_route", {{"route", "Hose"}, {"nodes", {a, via(300), z}}});
  CHECK(ids() == std::vector<uint64_t>{1, 3, 2});
  // a span stated beside `nodes` numbers them as listed...
  r.Call("set_route",
         {{"route", "Hose"},
          {"nodes", {a, via(300), via(700), z}},
          {"spans", {{{"from", 1u}, {"to", 4u}, {"slack_pct", 4}}}}});
  CHECK(ids() == std::vector<uint64_t>{1, 3, 4, 2});
  REQUIRE(r.R().spans.size() == 1);
  CHECK(r.R().spans[0].from == 1);
  CHECK(r.R().spans[0].to == 2);
  // ...and, kept by the route, is still between the stops it was stated
  // between when a via point before its end goes
  r.Call("set_route", {{"route", "Hose"}, {"nodes", {a, via(700), z}}});
  CHECK(ids() == std::vector<uint64_t>{1, 4, 2});
  REQUIRE(r.R().spans.size() == 1);
  CHECK(r.R().spans[0].to == 2);
  // an id is not handed to another node while its own is replaced
  r.Call("set_route", {{"route", "Hose"}, {"nodes", {a, via(500), z}}});
  CHECK(ids() == std::vector<uint64_t>{1, 5, 2});
}

TEST_CASE("clip_route places the chosen clips, each a stop held by a clip "
          "joint, as one undo step",
          "[route][route_sites]") {
  Rig r;
  const size_t occs = r.state.assembly->GetOccurrences().size();
  const size_t mates = r.state.assembly->GetMates().size();
  REQUIRE(CheckOf(r.R(), "clip_spacing")->status == "fail");
  CHECK_FALSE(
      ui::RouteInputParts(r.state, *r.state.assembly).contains(r.platePart));
  const json out = r.Call(
      "clip_route", {{"route", "Hose"}, {"on", {"Plate"}}, {"clip", r.Clip()}});
  REQUIRE(out.at("clips").size() == 3);
  const Route& h = r.R();
  REQUIRE(h.error.empty());
  CHECK(h.nodes.size() == 5);
  CHECK(CheckOf(h, "clip_spacing")->status == "pass");
  for (const route::Check& c : h.solved->checks)
    if (c.name == "fit")
      CHECK(c.status == "pass");
  CHECK(r.state.assembly->GetOccurrences().size() == occs + 3);
  for (const json& c : out.at("clips")) {
    const uint64_t occ = c.at("occurrence").get<uint64_t>();
    REQUIRE(c.at("mates").size() == 1);
    const Mate* m =
        r.state.assembly->FindMateById(c.at("mates")[0].get<uint64_t>());
    REQUIRE(m != nullptr);
    REQUIRE(m->joint);
    CHECK(m->joint->kind == JointKind::Clip);
    CHECK(m->hold != HoldState::HeldApart);
    CHECK((m->a.occurrenceId == occ || m->b.occurrenceId == occ));
    // the clip's seat on the plate: its bore 20 mm over it
    CHECK_THAT(c.at("position_mm")[1].get<double>(), WithinAbs(0.0, 1e-6));
  }
  // a clip joined to the plate makes the plate an input of the route
  CHECK(ui::RouteInputParts(r.state, *r.state.assembly).contains(r.platePart));
  // one undo takes the clips, their stops and their joints
  REQUIRE(ui::UndoAssembly(r.state));
  CHECK(r.state.assembly->GetOccurrences().size() == occs);
  CHECK(r.state.assembly->GetMates().size() == mates);
  CHECK(r.R().nodes.size() == 2);
}

TEST_CASE("clip_route solves a route keeping a clearance once with its "
          "clips, not first round them",
          "[route][route_sites]") {
  // The clips are placed, then given to the run as stops: a solve between
  // the two built every route near a clip against a run about to change.
  Rig r;
  r.Call("set_route", {{"route", "Hose"}, {"clearance_mm", 2.0}});
  REQUIRE(r.R().error.empty());
  const uint64_t before = route::BuildCount();
  const json out = r.Call(
      "clip_route", {{"route", "Hose"}, {"on", {"Plate"}}, {"clip", r.Clip()}});
  const uint64_t builds = route::BuildCount() - before;
  REQUIRE(out.at("clips").size() == 3);
  REQUIRE(r.R().error.empty());
  REQUIRE(r.R().solved);
  // two builds however many stops the run takes (the check that the run
  // builds with them, then the solve), none ahead of them: one more with the
  // solve that placed the clips
  CHECK(builds == 2);
  // and the run it keeps is the one a solve from nothing builds now
  const json kept =
      RouteSolutionToJson(*r.R().solved, r.R().solvedKey, r.R().solvedFieldKey);
  r.state.assembly->FindRouteById(r.route)->solved = nullptr;
  r.state.assembly->BumpVersion();
  ui::SolveActiveAssembly(r.state);
  REQUIRE(r.R().solved);
  CHECK(RouteSolutionToJson(*r.R().solved, r.R().solvedKey,
                            r.R().solvedFieldKey) == kept);
}

TEST_CASE("A site that stands off is refused with nothing placed, and "
          "placed on a spacer that fills it",
          "[route][route_sites]") {
  Rig r(15.0); // the seat 15 mm under the bore: 5 mm short of the plate
  const uint64_t version = r.state.assembly->Version();
  const size_t occs = r.state.assembly->GetOccurrences().size();
  const size_t undo = r.state.assemblyHistory.undo.size();
  CHECK_THROWS_WITH(
      r.Call("clip_route",
             {{"route", "Hose"}, {"on", {"Plate"}}, {"clip", r.Clip()}}),
      ContainsSubstring("spacer"));
  CHECK(r.state.assembly->Version() == version);
  CHECK(r.state.assembly->GetOccurrences().size() == occs);
  CHECK(r.state.assemblyHistory.undo.size() == undo);
  CHECK(r.R().nodes.size() == 2);
  // dry, with the spacer: where each would go, nothing placed
  const json dry =
      r.Call("clip_route", {{"route", "Hose"},
                            {"on", {"Plate"}},
                            {"clip", r.Clip()},
                            {"spacer", {{"part", "Spacer"}, {"frame", "Foot"}}},
                            {"dry_run", true}});
  CHECK(dry.at("dry_run") == true);
  REQUIRE(dry.at("clips").size() == 3);
  CHECK_THAT(dry.at("clips")[0].at("stand_off_mm").get<double>(),
             WithinAbs(5.0, 1e-6));
  CHECK(r.state.assembly->GetOccurrences().size() == occs);
  const json out = r.Call(
      "clip_route", {{"route", "Hose"},
                     {"on", {"Plate"}},
                     {"clip", r.Clip()},
                     {"spacer", {{"part", "Spacer"}, {"frame", "Foot"}}}});
  REQUIRE(out.at("clips").size() == 3);
  CHECK(r.state.assembly->GetOccurrences().size() == occs + 6);
  for (const json& c : out.at("clips")) {
    CHECK(c.contains("spacer"));
    CHECK(c.at("mates").size() == 2);
  }
  CHECK(CheckOf(r.R(), "clip_spacing")->status == "pass");
}

TEST_CASE("clip_route re-examines the sites it is handed",
          "[route][route_sites]") {
  Rig r;
  const json sites =
      r.Call("route_clip_sites",
             {{"route", "Hose"}, {"on", {"Plate"}}, {"clip", r.Clip()}});
  json given = json::array();
  for (const json& c : sites.at("chosen"))
    given.push_back({{"at_mm", c.at("at_mm")}, {"on", "Plate"}});
  // a site inside the outlet's stub is refused, naming the rule
  json bad = given;
  bad.push_back({{"at_mm", {5.0, 0.0, 0.0}}, {"on", "Plate"}});
  const size_t occs = r.state.assembly->GetOccurrences().size();
  CHECK_THROWS_WITH(
      r.Call("clip_route",
             {{"route", "Hose"}, {"sites", bad}, {"clip", r.Clip()}}),
      ContainsSubstring("stub"));
  CHECK(r.state.assembly->GetOccurrences().size() == occs);
  const json out = r.Call(
      "clip_route", {{"route", "Hose"}, {"sites", given}, {"clip", r.Clip()}});
  CHECK(out.at("clips").size() == 3);
  // a bolt needs the clip's bolt frame
  Rig b;
  CHECK_THROWS_WITH(b.Call("clip_route", {{"route", "Hose"},
                                          {"on", {"Plate"}},
                                          {"clip", b.Clip()},
                                          {"fasten", {{"size", "M5"}}}}),
                    ContainsSubstring("bolt"));
}

TEST_CASE("A hose's clip sits flat on a surface it leans to within its play",
          "[route][route_sites]") {
  Rig r;
  // the plate turned 3 degrees about Z round the run's middle: its top leans
  // along the run, inside the 11 degrees the clip's 12 mm bore leaves the
  // 10 mm hose over its 10 mm width
  const glm::dquat q = glm::angleAxis(3.0 * M_PI / 180.0, glm::dvec3(0, 0, 1));
  const glm::dvec3 c(500.0, -20.0, 0.0);
  Occurrence* plate = r.state.assembly->FindById(r.plateOcc);
  plate->orientation = q;
  plate->position = c - q * c;
  ui::SolveActiveAssembly(r.state);
  const json out =
      r.Call("clip_route",
             {{"route", "Hose"},
              {"clip", r.Clip()},
              {"sites", {{{"at_mm", {500.0, 0.0, 0.0}}, {"on", "Plate"}}}}});
  REQUIRE(out.at("clips").size() == 1);
  const json& placed = out.at("clips")[0];
  // seated on the plate, held by a clip joint where its seat lies on it
  CHECK(placed.at("mates").size() >= 1);
  const Occurrence* clip =
      r.state.assembly->FindById(placed.at("occurrence").get<uint64_t>());
  REQUIRE(clip != nullptr);
  const glm::dvec3 seat = clip->orientation * glm::dvec3(0, -1, 0);
  const glm::dvec3 into = q * glm::dvec3(0, -1, 0);
  CHECK_THAT(glm::dot(seat, into), WithinAbs(1.0, 1e-9));
  // its bore lies in the plate's plane: turned 3 degrees off the run
  const glm::dvec3 bore = clip->orientation * glm::dvec3(1, 0, 0);
  CHECK_THAT(glm::dot(bore, into), WithinAbs(0.0, 1e-9));
}

TEST_CASE("A site given on a part is held by the body of it that holds the "
          "run, not a nearer one that cannot",
          "[route][route_sites]") {
  Rig r(20.0, true);
  // the block's edge is 18 mm from the run's axis, nearer than the clip's
  // 20 mm reach; under it the plate holds the clip as the search finds
  const json out =
      r.Call("clip_route",
             {{"route", "Hose"},
              {"clip", r.Clip()},
              {"sites", {{{"at_mm", {500.0, 0.0, 0.0}}, {"on", "Plate"}}}}});
  REQUIRE(out.at("clips").size() == 1);
  CHECK_THAT(out.at("clips")[0].at("stand_off_mm").get<double>(),
             WithinAbs(0.0, 1e-6));
}

TEST_CASE("A hard line's clip lies along its straight, and its spacer leans "
          "with it",
          "[route][route_sites]") {
  // the seat 15 mm under the bore: a 5 mm spacer fills it; the plate turned
  // 3 degrees about Z, so the straight leans off its top
  Rig r(15.0, false, RouteKind::Rigid);
  const glm::dquat q = glm::angleAxis(3.0 * M_PI / 180.0, glm::dvec3(0, 0, 1));
  const glm::dvec3 c(500.0, -20.0, 0.0);
  Occurrence* plate = r.state.assembly->FindById(r.plateOcc);
  plate->orientation = q;
  plate->position = c - q * c;
  ui::SolveActiveAssembly(r.state);
  const json out =
      r.Call("clip_route",
             {{"route", "Hose"},
              {"clip", r.Clip()},
              {"spacer", {{"part", "Spacer"}, {"frame", "Foot"}}},
              {"sites", {{{"at_mm", {500.0, 0.0, 0.0}}, {"on", "Plate"}}}}});
  REQUIRE(out.at("clips").size() == 1);
  const json& placed = out.at("clips")[0];
  REQUIRE(placed.contains("spacer"));
  const Occurrence* clip =
      r.state.assembly->FindById(placed.at("occurrence").get<uint64_t>());
  const Occurrence* spacer =
      r.state.assembly->FindById(placed.at("spacer").get<uint64_t>());
  REQUIRE(clip != nullptr);
  REQUIRE(spacer != nullptr);
  // the bore along the straight (X), not turned onto the plate
  const glm::dvec3 bore = clip->orientation * glm::dvec3(1, 0, 0);
  CHECK_THAT(bore.x, WithinAbs(1.0, 1e-9));
  // the spacer's Z is the clip seat's normal, so a bolt through the seat
  // runs down the spacer's axis; its foot on the plate
  const glm::dvec3 seat = clip->orientation * glm::dvec3(0, -1, 0);
  const glm::dvec3 up = spacer->orientation * glm::dvec3(0, 0, 1);
  CHECK_THAT(glm::dot(up, -seat), WithinAbs(1.0, 1e-9));
  const glm::dvec3 foot = spacer->position;
  const glm::dvec3 top = q * glm::dvec3(0, 1, 0);
  CHECK_THAT(glm::dot(foot - c, top), WithinAbs(0.0, 0.05));
  CHECK(placed.at("mates").size() == 2);
}

TEST_CASE("A site that stands off a curved surface reports its stand-off to "
          "the exact surface, not the mesh's",
          "[route][route_sites]") {
  Rig r(15.0, false, RouteKind::Rigid, true);
  // the run 40 mm over the tube's axis, 0.3 mm to its side: 21.5 mm off
  // its surface, so the clip whose seat is 15 mm under its bore stands
  // 6.5 mm off; the mesh's facets lie inside the surface
  const glm::dvec3 at(500.0, 0.0, 0.0);
  const double exact = glm::length(at - glm::dvec3(500.0, -40.0, 0.3)) - 18.5;
  const json dry =
      r.Call("clip_route",
             {{"route", "Hose"},
              {"clip", r.Clip()},
              {"spacer", {{"part", "Spacer"}, {"frame", "Foot"}}},
              {"sites", {{{"at_mm", {at.x, at.y, at.z}}, {"on", "Plate"}}}},
              {"dry_run", true}});
  REQUIRE(dry.at("clips").size() == 1);
  CHECK_THAT(dry.at("clips")[0].at("stand_off_mm").get<double>(),
             WithinAbs(exact - 15.0, 1e-6));
}

TEST_CASE("Clips placed by two calls never share a name",
          "[route][route_sites]") {
  Rig r(15.0);
  const auto place = [&](double x) {
    const json out =
        r.Call("clip_route",
               {{"route", "Hose"},
                {"clip", r.Clip()},
                {"spacer", {{"part", "Spacer"}, {"frame", "Foot"}}},
                {"sites", {{{"at_mm", {x, 0.0, 0.0}}, {"on", "Plate"}}}}});
    REQUIRE(out.at("clips").size() == 1);
    const json& c = out.at("clips")[0];
    const auto name = [&](const char* k) {
      return r.state.assembly->FindById(c.at(k).get<uint64_t>())->name;
    };
    return std::pair{name("occurrence"), name("spacer")};
  };
  CHECK(place(200.0) ==
        std::pair<std::string, std::string>{"P-clip 1", "Spacer 1"});
  CHECK(place(500.0) ==
        std::pair<std::string, std::string>{"P-clip 2", "Spacer 2"});
  // numbered on from the highest, not into a gap another call may name
  Occurrence renamed;
  renamed.name = "P-clip 7";
  renamed.partId = r.clipPart;
  renamed.position = {0, 300, 0};
  r.state.assembly->AddOccurrence(renamed);
  CHECK(place(800.0).first == "P-clip 8");
}

TEST_CASE("A spacer that would run through another body is refused, and the "
          "search passes its site over",
          "[route][route_sites]") {
  // the seat 15 mm under the bore, the plate 20: a strip 3 mm thick stands
  // in the 5 mm between them round x 500, clear of the clip
  Rig r(15.0);
  ui::AddPart(r.state, "Strip");
  r.state.document->AddFeature(std::make_unique<BoxFeature>(
      "Strip", glm::dvec3(480, -19, -30), 40.0, 3.0, 60.0));
  r.state.document->Regenerate();
  const uint64_t part = r.state.parts.back().id;
  ui::SetActivePart(r.state, r.asmSlot);
  Occurrence strip;
  strip.name = "Strip";
  strip.partId = part;
  strip.fixed = true;
  r.state.assembly->AddOccurrence(strip);
  ui::SolveActiveAssembly(r.state);
  const size_t occs = r.state.assembly->GetOccurrences().size();
  json ask = {{"route", "Hose"},
              {"clip", r.Clip()},
              {"keep_clear", {"Strip"}},
              {"spacer", {{"part", "Spacer"}, {"frame", "Foot"}}},
              {"sites", {{{"at_mm", {500.0, 0.0, 0.0}}, {"on", "Plate"}}}}};
  for (const bool dry : {true, false}) {
    ask["dry_run"] = dry;
    CHECK_THROWS_WITH(r.Call("clip_route", ask),
                      ContainsSubstring("the spacer under the clip would run "
                                        "into 'Strip"));
  }
  CHECK(r.state.assembly->GetOccurrences().size() == occs);
  // chosen by the search: the support whose middle the strip stands at is
  // held beside it
  ask.erase("sites");
  ask["on"] = {"Plate"};
  ask["spacing_mm"] = 300.0;
  ask["dry_run"] = true;
  const json out = r.Call("clip_route", ask);
  REQUIRE(out.at("clips").size() == 3);
  for (const json& c : out.at("clips"))
    CHECK(std::abs(c.at("at_mm")[0].get<double>() - 500.0) > 20.0);
  // route_clip_sites, told the spacer, lists only sites clip_route takes
  json look = ask;
  look.erase("dry_run");
  look["rejected"] = true;
  const json sites = r.Call("route_clip_sites", look);
  size_t listed = 0, turnedDown = 0;
  for (const json& s : sites.at("supports"))
    for (const json& c : s.at("candidates")) {
      listed++;
      json one = ask;
      one.erase("on");
      one.erase("spacing_mm");
      one["sites"] = {{{"at_mm", c.at("at_mm")}, {"on", "Plate"}}};
      CHECK_NOTHROW(r.Call("clip_route", one));
    }
  for (const json& c : sites.at("rejected"))
    turnedDown += c.at("rule") == "spacer" ? 1 : 0;
  CHECK(listed > 0);
  CHECK(turnedDown > 0);
  // and a spacer that does not fill the stand-off stands nowhere
  Document& spacer = *ui::PartDocById(r.state, r.spacerPart);
  auto* box = dynamic_cast<BoxFeature*>(spacer.GetFeatures().back().get());
  REQUIRE(box != nullptr);
  box->depth = 30.0;
  spacer.Regenerate();
  ui::SolveActiveAssembly(r.state);
  look["max_stand_off_mm"] = 40.0;
  const json none = r.Call("route_clip_sites", look);
  CHECK(none.at("chosen").empty());
  CHECK(none.at("unsupported").size() == 3);
}

TEST_CASE("A spacer leaning with a hard line stands on a tube its foot runs "
          "into",
          "[route][route_sites]") {
  // the foot's edge dips into the round surface: the two cross there, and
  // no face of one lies on one of the other (refused as 0.000 mm apart)
  for (const double yaw : {0.0, 30.0, 45.0, 60.0})
    for (const double deg : {-15.0, -11.0, -9.0, -6.0, 6.0, 9.0, 11.0, 15.0}) {
      if (std::abs(deg) * std::cos(yaw * M_PI / 180.0) > 10.0)
        continue; // more than the clip's bore has play for
      INFO("turned " << yaw << " degrees, leaning " << deg);
      Rig r(15.0, false, RouteKind::Rigid, true, 8.0);
      const glm::dquat q =
          glm::angleAxis(deg * M_PI / 180.0, glm::dvec3(0, 0, 1)) *
          glm::angleAxis(yaw * M_PI / 180.0, glm::dvec3(0, 1, 0));
      const glm::dvec3 c(500.0, -20.0, 0.0);
      Occurrence* tube = r.state.assembly->FindById(r.plateOcc);
      tube->orientation = q;
      tube->position = c - q * c;
      ui::SolveActiveAssembly(r.state);
      const json out = r.Call(
          "clip_route",
          {{"route", "Hose"},
           {"clip", r.Clip()},
           {"spacer", {{"part", "Spacer"}, {"frame", "Foot"}}},
           {"sites", {{{"at_mm", {500.0, 0.0, 0.0}}, {"on", "Plate"}}}}});
      REQUIRE(out.at("clips").size() == 1);
      CHECK(out.at("clips")[0].at("mates").size() == 2);
    }
}

// A part of two bodies that both hold a clip at a site, one under the run
// and one over it: which one the clip is fixed to is the caller's to say,
// `body` (its index, as route_clip_sites lists each candidate's). Unsaid,
// it is refused naming both -- not the nearest taken, which left a
// generator that wanted the other no way to ask for it.
TEST_CASE("A site names the body of its part it sits on, and two that hold "
          "it are refused naming both",
          "[route][route_sites]") {
  const auto rig = [] {
    return std::make_unique<Rig>(20.0, false, RouteKind::Hose, false, 18.5,
                                 true);
  };
  const auto ask = [](Rig& r, const json& site) {
    return r.Call("clip_route",
                  {{"route", "Hose"}, {"clip", r.Clip()}, {"sites", {site}}});
  };
  const json site = {{"at_mm", {500.0, 0.0, 0.0}}, {"on", "Plate"}};
  {
    auto r = rig();
    // the search lists each candidate's body
    const json found =
        r->Call("route_clip_sites",
                {{"route", "Hose"}, {"on", {"Plate"}}, {"clip", r->Clip()}});
    std::set<size_t> bodies;
    for (const json& s : found.at("supports"))
      for (const json& c : s.at("candidates"))
        bodies.insert(c.at("body").get<size_t>());
    CHECK(bodies == std::set<size_t>{0, 1});
    const size_t occs = r->state.assembly->GetOccurrences().size();
    CHECK_THROWS_WITH(ask(*r, site), ContainsSubstring("2 bodies") &&
                                         ContainsSubstring("'Plate' body 0") &&
                                         ContainsSubstring("'Plate' body 1") &&
                                         ContainsSubstring("`body`"));
    CHECK(r->state.assembly->GetOccurrences().size() == occs);
    json none = site;
    none["body"] = 5;
    CHECK_THROWS_WITH(ask(*r, none), ContainsSubstring("no body 5"));
    CHECK(r->state.assembly->GetOccurrences().size() == occs);
  }
  // each body named takes the clip, its seat toward that body
  for (const auto& [body, toward] : {std::pair{0, glm::dvec3(0, -1, 0)},
                                     std::pair{1, glm::dvec3(0, 1, 0)}}) {
    auto r = rig();
    json one = site;
    one["body"] = body;
    const json out = ask(*r, one);
    REQUIRE(out.at("clips").size() == 1);
    const Occurrence* clip = r->state.assembly->FindById(
        out.at("clips")[0].at("occurrence").get<uint64_t>());
    REQUIRE(clip != nullptr);
    CHECK_THAT(glm::dot(clip->orientation * glm::dvec3(0, -1, 0), toward),
               WithinAbs(1.0, 1e-9));
  }
}

// A hose or a cable bends everywhere: it has no bend schedule, and says so
// by having no `bends` (an empty list read as a straight run). Its path is
// route_report's centreline. A hard line lists its bends.
TEST_CASE("list_routes gives bends for a hard line only; the centreline is "
          "route_report's",
          "[route][route_sites]") {
  Rig hose;
  const json listed = hose.Call("list_routes", json::object());
  REQUIRE(listed.at("routes").size() == 1);
  CHECK_FALSE(listed.at("routes")[0].contains("bends"));
  const json report =
      hose.Call("route_report", {{"route", "Hose"}, {"centreline", true}});
  REQUIRE(report.at("routes").size() == 1);
  const json& line = report.at("routes")[0].at("centreline");
  REQUIRE(line.size() == 1);
  CHECK(line[0].at("points_mm").size() > 2);
  CHECK_THAT(line[0].at("points_mm")[0][0].get<double>(), WithinAbs(0, 1e-6));
  CHECK_THAT(line[0].at("points_mm").back()[0].get<double>(),
             WithinAbs(1000, 1e-6));
  Rig rigid(20.0, false, RouteKind::Rigid);
  CHECK(rigid.Call("list_routes", json::object())
            .at("routes")[0]
            .contains("bends"));
}
