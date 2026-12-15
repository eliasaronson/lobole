// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Routes keep clear of each other
// (docs/assemblies/routing.md#routes-keep-clear-of-each-other): two hoses
// crossing in one gap end up at least their clearance apart, the later one
// moved and the earlier one as it was alone; a bundled pair may touch; the
// order is by what steers, priority and id, and one route's edit solves
// only the routes it reaches; a clash no run within reach clears is a
// failing row naming the other route; and the job an open hands the routes
// to lands the runs an in-place solve gives.

#include "core/BentPath.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/InputHash.h"
#include "core/Occurrence.h"
#include "core/RouteField.h"
#include "core/RouteSolve.h"
#include "core/features/FrameFeature.h"
#include "core/io/Serialization.h"
#include "core/io/SerializationInternal.h"
#include "remote/RemoteRouting.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/DocumentSlots.h"
#include "ui/ProjectActions.h"
#include "ui/RouteActions.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <limits>
#include <string>

namespace fs = std::filesystem;
using Catch::Matchers::ContainsSubstring;
using nlohmann::json;

namespace {

void AddPort(Document& d, const std::string& name, glm::dvec3 origin,
             glm::dvec3 z) {
  auto f = std::make_unique<FrameFeature>(name, FrameKind::Explicit);
  for (int i = 0; i < 3; i++)
    f->origin[i] = origin[i];
  f->zAxis = z;
  f->xAxis = std::abs(z.z) < 0.9 ? glm::dvec3(0, 0, 1) : glm::dvec3(1, 0, 0);
  f->route = FrameRoute{ExprValue{6.0}, std::nullopt, std::nullopt};
  d.AddFeature(std::move(f));
}

RouteNode Stop(uint64_t id, uint64_t occ, uint64_t frame) {
  RouteNode n;
  n.id = id;
  n.kind = RouteNodeKind::Stop;
  n.at.occurrenceId = occ;
  n.at.anchor.frameId = frame;
  return n;
}

RouteNode Via(uint64_t id, uint64_t occ, glm::dvec3 p) {
  RouteNode n;
  n.id = id;
  n.kind = RouteNodeKind::Via;
  n.at.occurrenceId = occ;
  n.pointMm = p;
  return n;
}

// A fitting at the origin with two ports pointing +X, a block 400 along X
// with two pointing back, and a slot between them: two posts at X 190-210
// leaving |Y| < 15 open. Hose 1 runs from Y -30 to Y +30 and hose 2 from
// Y +30 to Y -30, 3 mm above it: the two cross in the slot. A third
// fitting and block stand 500 up, for a route nowhere near.
struct Gap {
  ui::AppState state;
  uint64_t fit = 0, blk = 0, fitFar = 0, blkFar = 0;
};

void MakeGap(Gap& g) {
  ui::AppState& s = g.state;
  s.document = std::make_unique<Document>();
  s.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(s);
  s.parts.at(0).name = "Fitting";
  AddPort(*s.document, "Out1", {0, -30, 0}, {1, 0, 0});
  AddPort(*s.document, "Out2", {0, 30, 3}, {1, 0, 0});
  const uint64_t fitting = s.parts.at(0).id;
  ui::AddPart(s, "Block");
  AddPort(*s.document, "In1", {0, -30, 3}, {-1, 0, 0});
  AddPort(*s.document, "In2", {0, 30, 0}, {-1, 0, 0});
  const uint64_t block = s.parts.at(1).id;
  ui::AddPart(s, "Post");
  s.document->AddFeature(std::make_unique<BoxFeature>(
      "Post", glm::dvec3(0, 0, 0), 20.0, 185.0, 200.0));
  s.document->Regenerate();
  const uint64_t post = s.parts.at(2).id;
  ui::AddAssembly(s, "Car");
  AssemblyDocument& a = *s.assembly;
  const auto place = [&](const char* name, uint64_t part, glm::dvec3 at) {
    Occurrence o;
    o.name = name;
    o.partId = part;
    o.fixed = true;
    o.position = at;
    return a.AddOccurrence(o);
  };
  g.fit = place("Fitting", fitting, {0, 0, 0});
  g.blk = place("Block", block, {400, 0, 0});
  place("Post low", post, {190, -200, -100});
  place("Post high", post, {190, 15, -100});
  g.fitFar = place("Fitting far", fitting, {0, 0, 500});
  g.blkFar = place("Block far", block, {400, 0, 500});
  ui::SolveActiveAssembly(s);
}

Route Hose(const std::string& name, uint64_t fromOcc, uint64_t fromFrame,
           uint64_t toOcc, uint64_t toFrame) {
  Route h;
  h.name = name;
  h.kind = RouteKind::Hose;
  h.section.odMm = 5.0;
  h.section.wallMm = 1.0;
  h.section.minBendRadiusMm = 30.0;
  h.clearanceMm = 3.0;
  h.nodes = {Stop(1, fromOcc, fromFrame), Stop(2, toOcc, toFrame)};
  return h;
}

Route One(const Gap& g) { return Hose("Hose 1", g.fit, 1, g.blk, 2); }
Route Two(const Gap& g) { return Hose("Hose 2", g.fit, 2, g.blk, 1); }

uint64_t Add(Gap& g, const Route& r) {
  std::string why;
  const uint64_t id = ui::AddRoute(g.state, r, &why);
  INFO(why);
  REQUIRE(id != 0);
  return id;
}

const Route& R(Gap& g, uint64_t id) {
  const Route* r = g.state.assembly->FindRouteById(id);
  REQUIRE(r != nullptr);
  return *r;
}

const route::Check* Row(const Route& r, const std::string& name) {
  REQUIRE(r.solved);
  for (const route::Check& c : r.solved->checks)
    if (c.name == name)
      return &c;
  return nullptr;
}

uint64_t RunHash(const route::Solved& s) {
  inputhash::Hasher h;
  for (const route::Solved::Branch& b : s.branches)
    for (const glm::dvec3& p : b.samples) {
      h.F64(p.x);
      h.F64(p.y);
      h.F64(p.z);
    }
  h.F64(s.lengthMm);
  return h.Digest();
}

// The least distance between the two runs' centrelines, segment to
// segment: a measure that is not the field's.
double CentreDistance(const route::Solved& a, const route::Solved& b) {
  const auto segSeg = [](glm::dvec3 p1, glm::dvec3 q1, glm::dvec3 p2,
                         glm::dvec3 q2) {
    // sampled finely: plenty for a check to a tenth of a millimetre
    double best = std::numeric_limits<double>::infinity();
    for (int i = 0; i <= 20; i++) {
      const glm::dvec3 p = glm::mix(p1, q1, i / 20.0);
      const glm::dvec3 ab = q2 - p2;
      const double l2 = glm::dot(ab, ab);
      const double t =
          l2 > 0 ? std::clamp(glm::dot(p - p2, ab) / l2, 0.0, 1.0) : 0.0;
      best = std::min(best, glm::length(p - (p2 + t * ab)));
    }
    return best;
  };
  double best = std::numeric_limits<double>::infinity();
  for (const auto& ba : a.branches)
    for (const auto& bb : b.branches)
      for (size_t i = 0; i + 1 < ba.samples.size(); i++)
        for (size_t j = 0; j + 1 < bb.samples.size(); j++)
          best = std::min(best, segSeg(ba.samples[i], ba.samples[i + 1],
                                       bb.samples[j], bb.samples[j + 1]));
  return best;
}

} // namespace

TEST_CASE("Two hoses crossing in one gap end up at least their clearance "
          "apart, the later one moved",
          "[route]") {
  Gap g;
  MakeGap(g);
  const uint64_t one = Add(g, One(g));
  const uint64_t aloneHash = RunHash(*R(g, one).solved);
  CHECK(Row(R(g, one), "route_clearance") == nullptr); // none before it

  // Hose 2 alone, then removed: where it runs when nothing yields.
  std::string why;
  uint64_t twoAloneHash = 0;
  {
    Gap solo;
    MakeGap(solo);
    const uint64_t id = Add(solo, Two(solo));
    twoAloneHash = RunHash(*R(solo, id).solved);
    // alone it passes through hose 1's place
    REQUIRE(CentreDistance(*R(solo, id).solved, *R(g, one).solved) < 5.0);
  }

  const uint64_t two = Add(g, Two(g));
  const Route& r1 = R(g, one);
  const Route& r2 = R(g, two);
  REQUIRE(r2.solved);
  // the earlier one is as it was alone, bit for bit
  CHECK(RunHash(*r1.solved) == aloneHash);
  // the later one moved, and keeps its clearance
  CHECK(RunHash(*r2.solved) != twoAloneHash);
  const route::Check* rc = Row(r2, "route_clearance");
  REQUIRE(rc != nullptr);
  INFO(rc->note);
  CHECK(rc->status == "pass");
  CHECK(rc->value >= 3.0 - 1e-9);
  CHECK_THAT(rc->note, ContainsSubstring("route 'Hose 1'"));
  bool steeredOffOne = false;
  for (const route::Solved::Steered& st : r2.solved->steered)
    steeredOffOne = steeredOffOne || st.body == "route 'Hose 1'";
  CHECK(steeredOffOne);
  // the bodies' row is still the bodies'
  const route::Check* body = Row(r2, "clearance");
  REQUIRE(body != nullptr);
  CHECK_THAT(body->note, !ContainsSubstring("route '"));
  CHECK(body->status == "pass");
  // measured another way: centreline to centreline, both radii and the
  // clearance apart (to the probes' spacing)
  CHECK(CentreDistance(*r1.solved, *r2.solved) >= 2.5 + 2.5 + 3.0 - 0.1);

  // route_report: the pair named, from either side, the solve's own value
  const json rep = remote::RouteReportJson(g.state, json::object());
  REQUIRE(rep.contains("least_route_gap"));
  const json& lg = rep.at("least_route_gap");
  CHECK(lg.at("routes") == json::array({one, two}));
  CHECK(lg.at("names") == json::array({"Hose 1", "Hose 2"}));
  CHECK(lg.at("status") == "pass");
  CHECK(lg.at("limit_mm") == 3.0);
  CHECK(std::abs(lg.at("gap_mm").get<double>() - rc->value) < 1e-9);
  for (const json& row : rep.at("routes")) {
    bool has = false;
    for (const json& c : row.at("checks"))
      if (c.at("name") == "route_clearance") {
        has = true;
        CHECK(std::abs(c.at("value").get<double>() - rc->value) < 1e-9);
      }
    CHECK(has);
  }
}

TEST_CASE("A clash no run within reach clears fails its row, naming the "
          "other route, and is built",
          "[route]") {
  Gap g;
  MakeGap(g);
  const uint64_t one = Add(g, One(g));
  // hose 2 held through a hard via on hose 1's centreline
  const route::Solved& s1 = *R(g, one).solved;
  const glm::dvec3 mid =
      s1.branches.front().samples.at(s1.branches.front().samples.size() / 2);
  Route two = Two(g);
  two.nodes = {two.nodes[0], Via(3, g.fit, mid), two.nodes[1]};
  two.nodes[2].id = 2;
  const uint64_t id = Add(g, two);
  const route::Check* rc = Row(R(g, id), "route_clearance");
  REQUIRE(rc != nullptr);
  INFO(rc->note);
  CHECK(rc->status == "fail");
  CHECK_THAT(rc->note, ContainsSubstring("route 'Hose 1'"));
  CHECK_THAT(rc->note, ContainsSubstring("bundled_with"));
  // in the solve's own answer: failing_routes carries it
  bool failing = false;
  for (const json& f : remote::FailingRoutesJson(g.state))
    failing = failing || f.at("id") == id;
  CHECK(failing);
}

TEST_CASE("A bundled pair may touch: named, or through one stop", "[route]") {
  SECTION("bundled_with") {
    Gap g;
    MakeGap(g);
    uint64_t aloneHash = 0;
    {
      Gap solo;
      MakeGap(solo);
      aloneHash = RunHash(*R(solo, Add(solo, Two(solo))).solved);
    }
    const uint64_t one = Add(g, One(g));
    Route two = Two(g);
    two.bundledWith = {one};
    const uint64_t id = Add(g, two);
    CHECK(Row(R(g, id), "route_clearance") == nullptr);
    CHECK(RunHash(*R(g, id).solved) == aloneHash);
    // either side naming the other is enough; route_report measures no pair
    const json rep = remote::RouteReportJson(g.state, json::object());
    CHECK_FALSE(rep.contains("least_route_gap"));
    // removing the one it names takes the id out of its list
    std::string why;
    REQUIRE(ui::RemoveRoute(g.state, one, &why));
    CHECK(R(g, id).bundledWith.empty());
  }
  SECTION("a shared stop") {
    Gap g;
    MakeGap(g);
    const uint64_t one = Add(g, One(g));
    // from hose 1's own port, to the other inlet
    const uint64_t id = Add(g, Hose("Twin", g.fit, 1, g.blk, 1));
    std::string why;
    const auto sec = route::ResolveSection(R(g, id), {}, &why);
    REQUIRE(sec);
    const route::Resolution res = route::Resolve(
        *g.state.assembly, R(g, id), *sec, ui::PartResolverFor(g.state),
        ui::AssemblyResolverFor(g.state));
    CHECK(route::Bundled(R(g, id), res.nodes,
                         route::MakeTube(R(g, one), R(g, one).solved)));
    CHECK(Row(R(g, id), "route_clearance") == nullptr);
  }
}

TEST_CASE("A rigid run's straight is on its line: its tube is padded by its "
          "arcs' sagitta, not the straight's",
          "[route]") {
  // an 800 mm straight, then a quarter turn on a 15 mm former sampled as a
  // rigid run is (bentpath::kArcSampleRad), then 50 mm on
  const double R = 15.0;
  auto run = std::make_shared<route::Solved>();
  route::Solved::Branch b;
  b.diameterMm = 4.75;
  b.minRadiusMm = R;
  b.samples.push_back({0, 0, 0});
  b.samples.push_back({800, 0, 0});
  const double quarter = 0.5 * 3.14159265358979323846;
  const int steps =
      static_cast<int>(std::ceil(quarter / bentpath::kArcSampleRad));
  for (int k = 1; k <= steps; k++) {
    const double t = quarter * k / steps;
    b.samples.push_back({800 + R * std::sin(t), R - R * std::cos(t), 0});
  }
  b.samples.push_back({800 + R, R + 50, 0});
  run->branches.push_back(b);
  Route r;
  r.id = 7;
  r.kind = RouteKind::Rigid;
  const route::Tube t = route::MakeTube(r, run);
  REQUIRE(t.lines.size() == 1);
  // an arc chord's sagitta: R (1 - cos(step / 2)), a few micrometres
  const double step = quarter / steps;
  CHECK(t.lines[0]->deflectionMm <= R * (1.0 - std::cos(0.5 * step)) + 1e-9);
  CHECK(t.lines[0]->deflectionMm > 0.0);
  // a hose sampled the same way may curve anywhere: its longest chord counts
  r.kind = RouteKind::Hose;
  CHECK(route::MakeTube(r, run).lines[0]->deflectionMm > 1.0);
}

TEST_CASE("Routes solve in order: what does not steer, then priority, then "
          "id; an edit solves only the routes it reaches",
          "[route]") {
  SECTION("the order") {
    std::vector<Route> rs(5);
    rs[0].id = 2;
    rs[0].kind = RouteKind::Hose;
    rs[0].clearanceMm = 3.0;
    rs[1].id = 5;
    rs[1].kind = RouteKind::Rigid;
    rs[1].clearanceMm = 3.0; // measured, never steered
    rs[2].id = 7;
    rs[2].kind = RouteKind::Hose; // no clearance
    rs[3].id = 9;
    rs[3].kind = RouteKind::Cable;
    rs[3].clearanceMm = 3.0;
    rs[3].priority = 1;
    rs[4].id = 4;
    rs[4].kind = RouteKind::Hose;
    rs[4].clearanceMm = 3.0;
    std::vector<uint64_t> ids;
    for (const size_t i : route::SolveOrder(rs))
      ids.push_back(rs[i].id);
    CHECK(ids == std::vector<uint64_t>{5, 7, 9, 2, 4});
    // the same for any order they are listed in
    std::reverse(rs.begin(), rs.end());
    ids.clear();
    for (const size_t i : route::SolveOrder(rs))
      ids.push_back(rs[i].id);
    CHECK(ids == std::vector<uint64_t>{5, 7, 9, 2, 4});
  }
  SECTION("priority decides who yields") {
    Gap g;
    MakeGap(g);
    const uint64_t one = Add(g, One(g));
    Route two = Two(g);
    two.priority = 1;
    const uint64_t id = Add(g, two);
    // hose 2 first now: hose 1 yields to it
    CHECK(Row(R(g, id), "route_clearance") == nullptr);
    const route::Check* rc = Row(R(g, one), "route_clearance");
    REQUIRE(rc != nullptr);
    INFO(rc->note);
    CHECK(rc->status == "pass");
    CHECK_THAT(rc->note, ContainsSubstring("route 'Hose 2'"));
  }
  SECTION("an edit solves the routes it reaches, and no other") {
    Gap g;
    MakeGap(g);
    const uint64_t one = Add(g, One(g));
    const uint64_t two = Add(g, Two(g));
    const uint64_t far = Add(g, Hose("Far", g.fitFar, 1, g.blkFar, 2));
    const auto p1 = R(g, one).solved, p2 = R(g, two).solved,
               p3 = R(g, far).solved;
    // nothing changed: nothing solves
    const uint64_t builds = route::BuildCount();
    ui::SolveActiveAssembly(g.state);
    CHECK(route::BuildCount() == builds);
    // the later route edited: the earlier and the far one keep their runs
    Route e2 = R(g, two);
    e2.slackPct = 2.0;
    std::string why;
    REQUIRE(ui::SetRoute(g.state, two, e2, &why));
    CHECK(R(g, one).solved == p1);
    CHECK(R(g, far).solved == p3);
    CHECK(R(g, two).solved != p2);
    // the earlier one edited: the later one, in its region, solves again
    const auto q2 = R(g, two).solved;
    Route e1 = R(g, one);
    e1.slackPct = 2.0;
    REQUIRE(ui::SetRoute(g.state, one, e1, &why));
    CHECK(R(g, one).solved != p1);
    CHECK(R(g, two).solved != q2);
    CHECK(R(g, far).solved == p3);
    const route::Check* rc = Row(R(g, two), "route_clearance");
    REQUIRE(rc != nullptr);
    CHECK(rc->status == "pass");
  }
}

TEST_CASE("Routes keeping clear of each other land from an open's job as "
          "an in-place solve has them",
          "[route]") {
  const fs::path path = fs::temp_directory_path() / "route_pair_job.lob";
  {
    Gap g;
    MakeGap(g);
    Add(g, One(g));
    Add(g, Two(g));
    Add(g, Hose("Far", g.fitFar, 1, g.blkFar, 2));
    fs::remove_all(path);
    std::string why;
    REQUIRE(ui::SaveProject(g.state, path.string(), &why));
  }
  const auto openAsm = [&](ui::AppState& state, bool offFrame) {
    std::string why;
    if (offFrame) {
      ui::RouteSolvesOffFrame off;
      REQUIRE(ui::OpenProject(state, path.string(), &why));
    } else {
      REQUIRE(ui::OpenProject(state, path.string(), &why));
    }
    INFO(why);
    REQUIRE(state.assembly);
    ui::LandRouteSolves(state);
  };
  // every saved solution gone: the open solves every route
  for (const auto& e : fs::recursive_directory_iterator(path))
    if (e.path().filename().string().find(".solution.") != std::string::npos)
      fs::remove(e.path());
  std::map<std::string, json> inPlace;
  {
    ui::AppState state;
    openAsm(state, false);
    ui::SolveActiveAssembly(state);
    for (const Route& r : state.assembly->GetRoutes()) {
      REQUIRE(r.solved);
      json j = RouteSolutionToJson(*r.solved, r.solvedKey, r.solvedFieldKey);
      j.erase("bin_bytes");
      inPlace[r.name] = j;
    }
  }
  ui::AppState state;
  openAsm(state, true);
  for (const Route& r : state.assembly->GetRoutes()) {
    INFO(r.name);
    REQUIRE(r.solved);
    json j = RouteSolutionToJson(*r.solved, r.solvedKey, r.solvedFieldKey);
    j.erase("bin_bytes");
    CHECK(j == inPlace[r.name]);
  }
  // and landed, nothing is left to solve
  const uint64_t builds = route::BuildCount();
  ui::SolveActiveAssembly(state);
  CHECK(route::BuildCount() == builds);
  fs::remove_all(path);
}
