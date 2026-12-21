// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Routes, R1 (docs/assemblies/routing.md): a rigid line between parts of an
// assembly follows them, says which stop it lost, writes a part of its own
// that takes no mate and asks for no second solve, does no work when
// nothing it reads moved, and checks its bend, its fit and its clips.

#include "TestPaths.h"
#include "core/AssemblySolve.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/Occurrence.h"
#include "core/RouteAsked.h"
#include "core/RouteField.h"
#include "core/RouteHermite.h"
#include "core/RouteSolve.h"
#include "core/features/CurveFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/PipeFeature.h"
#include "core/io/Serialization.h"
#include "remote/RemoteAssembly.h"
#include "remote/RemoteRouting.h"
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/DocumentSlots.h"
#include "ui/RouteActions.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <nlohmann/json.hpp>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
using nlohmann::json;

namespace {

// A part with one Frame, `name`, at `origin` with Z along `z`, and a route
// bore of `bore` (0: no route block).
void AddPort(Document& d, const std::string& name, glm::dvec3 origin,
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

// Two parts, each with a port; an assembly placing the first at the origin
// (its port pointing +X) and the second at (300, 100, 0) (its port pointing
// -X, back toward the first), both fixed.
struct Rig {
  ui::AppState state;
  uint64_t partA = 0, partB = 0;
  uint64_t occA = 0, occB = 0;
  size_t asmSlot = 0;
};

void MakeRig(Rig& r) {
  r.state.document = std::make_unique<Document>();
  r.state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(r.state);
  r.state.parts.at(0).name = "Fitting";
  AddPort(*r.state.document, "Outlet", {0, 0, 0}, {1, 0, 0}, 6.0);
  r.partA = r.state.parts.at(0).id;
  ui::AddPart(r.state, "Block");
  AddPort(*r.state.document, "Inlet", {0, 0, 0}, {-1, 0, 0}, 4.0);
  r.partB = r.state.parts.at(1).id;
  r.asmSlot = ui::AddAssembly(r.state, "Car");
  AssemblyDocument& a = *r.state.assembly;
  Occurrence oa;
  oa.name = "Fitting";
  oa.partId = r.partA;
  oa.fixed = true;
  r.occA = a.AddOccurrence(oa);
  Occurrence ob;
  ob.name = "Block";
  ob.partId = r.partB;
  ob.fixed = true;
  ob.position = {300, 100, 0};
  r.occB = a.AddOccurrence(ob);
  ui::SolveActiveAssembly(r.state);
}

RouteNode Stop(uint64_t id, uint64_t occ, uint64_t frame,
               const std::string& name) {
  RouteNode n;
  n.id = id;
  n.name = name;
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

// A 4.75 x 0.7 line on a 10 mm former, Outlet -> a corner on the fitting's
// part -> Inlet.
Route Line(const Rig& r) {
  Route line;
  line.name = "Brake line";
  line.kind = RouteKind::Rigid;
  line.section.odMm = 4.75;
  line.section.wallMm = 0.7;
  line.section.minBendRadiusMm = 10.0;
  line.nodes = {Stop(1, r.occA, 1, "Outlet"), Via(2, r.occA, {150, 50, 0}),
                Stop(3, r.occB, 1, "Inlet")};
  return line;
}

const route::Check* FindCheck(const Route& r, const std::string& name,
                              uint64_t node = 0) {
  for (const route::Check& c : r.solved->checks)
    if (c.name == name && c.node == node)
      return &c;
  return nullptr;
}

} // namespace

TEST_CASE("A rigid route builds a part of its own and checks itself",
          "[route]") {
  Rig r;
  MakeRig(r);
  std::string why;
  const uint64_t id = ui::AddRoute(r.state, Line(r), &why);
  INFO(why);
  REQUIRE(id != 0);
  const Route& line = *r.state.assembly->FindRouteById(id);
  REQUIRE(line.solved);
  CHECK(line.error.empty());
  // Its part: in the Routes folder, owned, one path and one pipe.
  REQUIRE(ui::IsRoutePart(r.state, line.partId));
  Document* part = ui::PartDocById(r.state, line.partId);
  REQUIRE(part != nullptr);
  CHECK(part->RouteOwnerOf().route == id);
  REQUIRE(part->FeatureCount() == 2);
  CHECK(part->GetBodies().size() == 1);
  CHECK(r.state.parts.back().folder == ui::kRoutesFolder);
  const Occurrence* occ = r.state.assembly->FindById(line.occurrenceId);
  REQUIRE(occ != nullptr);
  CHECK(occ->fixed);
  CHECK(occ->partId == line.partId);
  // The cut length is the bent path's, as the Curve3D built it.
  const auto* cv = dynamic_cast<const CurveFeature*>(part->GetFeature(0));
  REQUIRE(cv != nullptr);
  CHECK_THAT(line.solved->lengthMm, WithinAbs(cv->Length(), 1e-9));
  CHECK(line.solved->lengthMm > glm::length(glm::dvec3(300, 100, 0)));
  // The bend on a 10 mm former passes a 10 mm minimum; the fitting's 6 mm
  // bore passes the 4.75 mm line, the block's 4 mm one does not.
  CHECK(FindCheck(line, "bend_radius")->status == "pass");
  CHECK(FindCheck(line, "fit", 1)->status == "pass");
  CHECK(FindCheck(line, "fit", 3)->status == "fail");
  // The run leaves the outlet along +X: its first straight is the stub.
  REQUIRE(line.solved->corners.size() >= 3);
  CHECK_THAT(line.solved->corners[1].y, WithinAbs(0.0, 1e-9));
  CHECK(line.solved->corners[1].x >= 1.5 * 4.75 - 1e-9);
  // Nothing about the route asks for another solve.
  CHECK_FALSE(ui::AssemblyPartsStale(r.state));
}

TEST_CASE("A route follows a moved occurrence, and an unchanged one does no "
          "work",
          "[route]") {
  Rig r;
  MakeRig(r);
  std::string why;
  const uint64_t id = ui::AddRoute(r.state, Line(r), &why);
  REQUIRE(id != 0);
  const double before = r.state.assembly->FindRouteById(id)->solved->lengthMm;
  const uint64_t partId = r.state.assembly->FindRouteById(id)->partId;
  const uint64_t stamp = ui::PartDocById(r.state, partId)->SaveStamp();

  // A solve that moves nothing: one solve, no route build, no write.
  const uint64_t solves = assembly::SolveCount();
  const uint64_t builds = route::BuildCount();
  ui::SolveActiveAssembly(r.state);
  CHECK(assembly::SolveCount() == solves + 1);
  CHECK(route::BuildCount() == builds);
  CHECK(ui::PartDocById(r.state, partId)->SaveStamp() == stamp);
  CHECK_FALSE(ui::AssemblyPartsStale(r.state));

  // The block moves 100 mm further away: the line follows, its part is
  // rewritten, and the next solve is not asked for.
  r.state.assembly->FindById(r.occB)->position = {400, 100, 0};
  ui::SolveActiveAssembly(r.state);
  const Route& line = *r.state.assembly->FindRouteById(id);
  CHECK(line.error.empty());
  // The last straight runs 100 mm further, less what its corner turns.
  CHECK(line.solved->lengthMm > before + 90.0);
  CHECK(line.solved->lengthMm < before + 100.0);
  CHECK(ui::PartDocById(r.state, partId)->SaveStamp() != stamp);
  CHECK_THAT(line.solved->nodes.back().at.x, WithinAbs(400.0, 1e-9));
  CHECK_FALSE(ui::AssemblyPartsStale(r.state));
}

TEST_CASE("A route whose stop is gone errors, naming the node", "[route]") {
  Rig r;
  MakeRig(r);
  std::string why;
  const uint64_t id = ui::AddRoute(r.state, Line(r), &why);
  REQUIRE(id != 0);
  const uint64_t partId = r.state.assembly->FindRouteById(id)->partId;
  // The block's frame deleted, on its own tab.
  Document* block = ui::PartDocById(r.state, r.partB);
  (void)block->RemoveFeature(0);
  const auto broken = ui::RoutesBrokenBy(r.state, *block);
  REQUIRE(broken.size() == 1);
  CHECK(broken[0].route == id);
  CHECK_THAT(broken[0].error, ContainsSubstring("'Inlet' (node 3)"));
  REQUIRE(ui::AssemblyPartsStale(r.state));
  ui::SolveActiveAssembly(r.state);
  const Route& line = *r.state.assembly->FindRouteById(id);
  CHECK_THAT(line.error, ContainsSubstring("'Inlet' (node 3)"));
  // Its part keeps the last good run.
  CHECK(ui::PartDocById(r.state, partId)->GetBodies().size() == 1);
  const json errored = remote::ErroredRoutesJson(r.state);
  REQUIRE(errored.size() == 1);
  CHECK(errored[0]["id"] == id);
}

TEST_CASE("A route's part takes no mate and no direct edit", "[route]") {
  Rig r;
  MakeRig(r);
  std::string why;
  const uint64_t id = ui::AddRoute(r.state, Line(r), &why);
  REQUIRE(id != 0);
  const Route& line = *r.state.assembly->FindRouteById(id);
  const json mate = {
      {"type", "fastened"},
      {"a", {{"occurrence", r.occA}, {"origin", true}}},
      {"b", {{"occurrence", line.occurrenceId}, {"origin", true}}}};
  remote::RpcParams p{mate};
  try {
    (void)remote::HandleAssemblyRpc(r.state, "add_mate", p);
    FAIL("a mate to a route's part was accepted");
  } catch (const std::runtime_error& e) {
    CHECK_THAT(std::string(e.what()), ContainsSubstring("Brake line"));
  }
  CHECK(r.state.assembly->GetMates().empty());
  // An edit of the part is refused naming the route; the route's own
  // write is not.
  Document* part = ui::PartDocById(r.state, line.partId);
  CHECK(remote::RoutePartEditRefusal(r.state, part, part->SaveStamp()).empty());
  const uint64_t before = part->SaveStamp();
  AddPort(*part, "Stray", {0, 0, 0}, {0, 0, 1}, 0.0);
  CHECK_THAT(remote::RoutePartEditRefusal(r.state, part, before),
             ContainsSubstring("route 'Brake line'"));
}

TEST_CASE("Undoing add_route takes its part away, redo brings it back",
          "[route]") {
  Rig r;
  MakeRig(r);
  const size_t tabs = r.state.parts.size();
  std::string why;
  const uint64_t id = ui::AddRoute(r.state, Line(r), &why);
  REQUIRE(id != 0);
  CHECK(r.state.parts.size() == tabs + 1);
  REQUIRE(ui::UndoAssembly(r.state));
  CHECK(r.state.assembly->GetRoutes().empty());
  CHECK(r.state.parts.size() == tabs);
  REQUIRE(ui::RedoAssembly(r.state));
  REQUIRE(r.state.assembly->GetRoutes().size() == 1);
  CHECK(r.state.parts.size() == tabs + 1);
  const Route& line = r.state.assembly->GetRoutes()[0];
  CHECK(ui::IsRoutePart(r.state, line.partId));
  CHECK(r.state.assembly->FindById(line.occurrenceId)->partId == line.partId);
  // remove_route takes all three, one undo brings them back.
  REQUIRE(ui::RemoveRoute(r.state, line.id, &why));
  CHECK(r.state.parts.size() == tabs);
  REQUIRE(ui::UndoAssembly(r.state));
  CHECK(r.state.parts.size() == tabs + 1);
  CHECK(ui::PartDocById(r.state, r.state.assembly->GetRoutes()[0].partId)
            ->GetBodies()
            .size() == 1);
}

TEST_CASE("A clip on a hard line sits on a straight", "[route]") {
  Rig r;
  MakeRig(r);
  // The block straight ahead of the fitting, and a clip between them.
  r.state.assembly->FindById(r.occB)->position = {300, 0, 0};
  ui::SetActivePart(r.state, 0);
  ui::AddPart(r.state, "Clip");
  AddPort(*r.state.document, "Bore", {0, 0, 0}, {1, 0, 0}, 5.0);
  const uint64_t clipPart = r.state.parts.back().id;
  ui::SetActivePart(r.state, r.asmSlot);
  Occurrence c;
  c.name = "Clip";
  c.partId = clipPart;
  c.fixed = true;
  c.position = {150, 0, 0};
  const uint64_t clip = r.state.assembly->AddOccurrence(c);
  ui::SolveActiveAssembly(r.state);
  Route line = Line(r);
  line.nodes = {Stop(1, r.occA, 1, "Outlet"), Stop(2, clip, 1, "Clip"),
                Stop(3, r.occB, 1, "Inlet")};
  std::string why;
  const uint64_t id = ui::AddRoute(r.state, line, &why);
  INFO(why);
  REQUIRE(id != 0);
  const Route* added = r.state.assembly->FindRouteById(id);
  CHECK(FindCheck(*added, "clip_off_straight", 2)->status == "pass");
  CHECK_THAT(added->solved->lengthMm, WithinAbs(300.0, 1e-6));
  // 3 mm off the line: the clip fails, the line still builds.
  r.state.assembly->FindById(clip)->position = {150, 3, 0};
  ui::SolveActiveAssembly(r.state);
  added = r.state.assembly->FindRouteById(id);
  CHECK(added->error.empty());
  CHECK(FindCheck(*added, "clip_off_straight", 2)->status == "fail");
}

TEST_CASE("A route that cannot build is refused, changing nothing", "[route]") {
  Rig r;
  MakeRig(r);
  const size_t tabs = r.state.parts.size();
  const size_t occs = r.state.assembly->OccurrenceCount();
  std::string why;
  // A former too big for the straight between the corners.
  Route big = Line(r);
  big.section.formerRadiusMm = 400.0;
  CHECK(ui::AddRoute(r.state, big, &why) == 0);
  CHECK_THAT(why, ContainsSubstring("former"));
  // A rigid line takes no length mode: its bends make its length.
  Route slack = Line(r);
  slack.slackPct = 5.0;
  CHECK(ui::AddRoute(r.state, slack, &why) == 0);
  CHECK_THAT(why, ContainsSubstring("slack_pct"));
  // No minimum bend stated: nothing assumes one.
  Route bare = Line(r);
  bare.section.minBendRadiusMm.reset();
  CHECK(ui::AddRoute(r.state, bare, &why) == 0);
  CHECK_THAT(why, ContainsSubstring("min_bend"));
  // An unknown type names the near ones.
  Route typed = Line(r);
  typed.section = {};
  typed.type = "brake_tube_4_75_cunfer";
  CHECK(ui::AddRoute(r.state, typed, &why) == 0);
  CHECK_THAT(why, ContainsSubstring("brake_tube_4_75_cunifer"));
  CHECK(r.state.parts.size() == tabs);
  CHECK(r.state.assembly->OccurrenceCount() == occs);
  CHECK(r.state.assembly->GetRoutes().empty());
  CHECK(r.state.assemblyHistory.undo.size() <= 1);
}

TEST_CASE("A route round-trips through the assembly file", "[route]") {
  Rig r;
  MakeRig(r);
  std::string why;
  Route typed = Line(r);
  typed.section = {};
  typed.type = "brake_tube_4_75_cunifer";
  typed.nodes[1].pointMm = {150, 80, 0};
  const uint64_t id = ui::AddRoute(r.state, typed, &why);
  INFO(why);
  REQUIRE(id != 0);
  const json j = DocumentIO::RouteToJson(*r.state.assembly->FindRouteById(id));
  const Route back = DocumentIO::RouteFromJson(j);
  CHECK(DocumentIO::RouteToJson(back) == j);
  CHECK(back.type == "brake_tube_4_75_cunifer");
  CHECK(back.nodes.size() == 3);
  CHECK(back.nodes[1].kind == RouteNodeKind::Via);
  json bad = j;
  bad["kind"] = "hoze";
  CHECK_THROWS_WITH(DocumentIO::RouteFromJson(bad),
                    ContainsSubstring("hose, cable, rigid"));
  // The library's mass rides on the pipe: kg/m times the cut length.
  const Route& line = *r.state.assembly->FindRouteById(id);
  const auto* pipe = dynamic_cast<const PipeFeature*>(
      ui::PartDocById(r.state, line.partId)->GetFeature(1));
  REQUIRE(pipe != nullptr);
  REQUIRE(pipe->GetMassOverride().massG);
  CHECK_THAT(*pipe->GetMassOverride().massG,
             WithinAbs(*route::FindType({}, typed.type)->kgPerM *
                           line.solved->lengthMm,
                       1e-9));
}

namespace {

// An 8 x 2 hose, 30 mm minimum radius, Outlet -> Inlet.
Route HoseRoute(const Rig& r) {
  Route h;
  h.name = "Hose";
  h.kind = RouteKind::Hose;
  h.section.odMm = 5.0;
  h.section.wallMm = 1.0;
  h.section.minBendRadiusMm = 30.0;
  h.nodes = {Stop(1, r.occA, 1, "Outlet"), Stop(2, r.occB, 1, "Inlet")};
  return h;
}

} // namespace

TEST_CASE("A hose route writes a hermite run and does no work unchanged",
          "[route]") {
  Rig r;
  MakeRig(r);
  Route h = HoseRoute(r);
  h.slackPct = 5.0;
  std::string why;
  const uint64_t id = ui::AddRoute(r.state, h, &why);
  INFO(why);
  REQUIRE(id != 0);
  const Route& hose = *r.state.assembly->FindRouteById(id);
  REQUIRE(hose.solved);
  CHECK(hose.solved->lengthMode == "slack");
  Document* part = ui::PartDocById(r.state, hose.partId);
  REQUIRE(part->FeatureCount() == 2);
  const auto* cv = dynamic_cast<const CurveFeature*>(part->GetFeature(0));
  REQUIRE(cv != nullptr);
  CHECK(cv->kind == Curve3DKind::Hermite);
  CHECK(cv->GetError().empty());
  CHECK(part->GetBodies().size() == 1);
  CHECK_THAT(cv->Length(), WithinAbs(hose.solved->lengthMm, 1e-6));
  CHECK_FALSE(ui::AssemblyPartsStale(r.state));

  const uint64_t builds = route::BuildCount();
  const uint64_t stamp = part->SaveStamp();
  ui::SolveActiveAssembly(r.state);
  CHECK(route::BuildCount() == builds);
  CHECK(part->SaveStamp() == stamp);

  // A curve and its file agree.
  const json j = DocumentIO::RouteToJson(hose);
  CHECK(j.at("slack_pct") == 5.0);
  CHECK(DocumentIO::RouteToJson(DocumentIO::RouteFromJson(j)) == j);
}

TEST_CASE("A route keeping a clearance re-solves when a body near it moves, "
          "and only then",
          "[route]") {
  // The rig's hose, and two posts: one beside the run, inside the box its
  // solve could read, and one far off.
  Rig r;
  r.state.document = std::make_unique<Document>();
  r.state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(r.state);
  r.state.parts.at(0).name = "Fitting";
  AddPort(*r.state.document, "Outlet", {0, 0, 0}, {1, 0, 0}, 6.0);
  r.partA = r.state.parts.at(0).id;
  ui::AddPart(r.state, "Block");
  AddPort(*r.state.document, "Inlet", {0, 0, 0}, {-1, 0, 0}, 4.0);
  r.partB = r.state.parts.at(1).id;
  ui::AddPart(r.state, "Post");
  r.state.document->AddFeature(std::make_unique<BoxFeature>(
      "Post", glm::dvec3(0, 0, 0), 20.0, 20.0, 20.0));
  r.state.document->Regenerate();
  const uint64_t partPost = r.state.parts.at(2).id;
  r.asmSlot = ui::AddAssembly(r.state, "Car");
  AssemblyDocument& a = *r.state.assembly;
  const auto place = [&](const char* name, uint64_t part, glm::dvec3 at) {
    Occurrence o;
    o.name = name;
    o.partId = part;
    o.fixed = true;
    o.position = at;
    return a.AddOccurrence(o);
  };
  r.occA = place("Fitting", r.partA, {0, 0, 0});
  r.occB = place("Block", r.partB, {300, 100, 0});
  const uint64_t near = place("Near post", partPost, {140, 150, -10});
  const uint64_t far = place("Far post", partPost, {140, 3000, -10});
  ui::SolveActiveAssembly(r.state);

  // Without a clearance no solve flattens the assembly.
  const uint64_t flattened = route::Leaves::MadeCount();
  Route plain = HoseRoute(r);
  plain.slackPct = 5.0;
  std::string why;
  const uint64_t plainId = ui::AddRoute(r.state, plain, &why);
  REQUIRE(plainId != 0);
  a.FindById(near)->position = {140, 160, -10};
  ui::SolveActiveAssembly(r.state);
  CHECK(route::Leaves::MadeCount() == flattened);
  REQUIRE(ui::RemoveRoute(r.state, plainId, &why));

  Route h = HoseRoute(r);
  h.slackPct = 5.0;
  h.clearanceMm = 5.0;
  const uint64_t id = ui::AddRoute(r.state, h, &why);
  INFO(why);
  REQUIRE(id != 0);
  const Route& hose = *a.FindRouteById(id);
  REQUIRE(hose.solved);
  const route::Check* row = FindCheck(hose, "clearance");
  REQUIRE(row);
  CHECK(row->status == "pass");
  CHECK(hose.solved->steered.empty());
  CHECK_FALSE(hose.solved->reads.Empty());
  CHECK(hose.solvedFieldKey != 0);
  const Document* part = ui::PartDocById(r.state, hose.partId);
  const uint64_t stamp = part->SaveStamp();

  // The far post moved: nothing it could read moved, no solve.
  const uint64_t builds = route::BuildCount();
  a.FindById(far)->position = {140, 3100, -10};
  ui::SolveActiveAssembly(r.state);
  CHECK(route::BuildCount() == builds);
  // The near one moved where the solve could have read it, but further off
  // than anything it asked reached (Solved::asked): no solve either.
  a.FindById(near)->position = {140, 170, -10};
  ui::SolveActiveAssembly(r.state);
  CHECK(route::BuildCount() == builds);
  CHECK(part->SaveStamp() == stamp);
  // Beside the run, still clear: one solve, to the same run, and the part
  // holds it already, so nothing is written.
  a.FindById(near)->position = {140, 80, -10};
  ui::SolveActiveAssembly(r.state);
  CHECK(route::BuildCount() == builds + 1);
  CHECK(part->SaveStamp() == stamp);
  CHECK(FindCheck(*a.FindRouteById(id), "clearance")->status == "pass");
  // And unchanged again: no solve.
  ui::SolveActiveAssembly(r.state);
  CHECK(route::BuildCount() == builds + 1);
}

TEST_CASE("A hose cut too short does not reach, and is refused", "[route]") {
  Rig r;
  MakeRig(r);
  Route h = HoseRoute(r);
  h.fixedLengthMm = 200.0; // the ports are 316 mm apart
  std::string why;
  CHECK(ui::AddRoute(r.state, h, &why) == 0);
  CHECK_THAT(why, ContainsSubstring("does_not_reach"));
  CHECK(r.state.assembly->GetRoutes().empty());
  // Long enough: it builds, and moving its end away errors it.
  h.fixedLengthMm = 420.0;
  const uint64_t id = ui::AddRoute(r.state, h, &why);
  INFO(why);
  REQUIRE(id != 0);
  CHECK_THAT(r.state.assembly->FindRouteById(id)->solved->lengthMm,
             WithinAbs(420.0, 0.01));
  r.state.assembly->FindById(r.occB)->position = {600, 100, 0};
  ui::SolveActiveAssembly(r.state);
  CHECK_THAT(r.state.assembly->FindRouteById(id)->error,
             ContainsSubstring("does_not_reach"));
}

TEST_CASE("A node inserted into a hose lands where it falls along it, and "
          "clips are spaced",
          "[route]") {
  Rig r;
  MakeRig(r);
  Route h = HoseRoute(r);
  h.maxUnsupportedMm = 100.0;
  std::string why;
  const uint64_t id = ui::AddRoute(r.state, h, &why);
  INFO(why);
  REQUIRE(id != 0);
  const auto spacingOf = [](const Route& rt) -> const route::Check* {
    for (const route::Check& c : rt.solved->checks)
      if (c.name == "clip_spacing")
        return &c;
    return nullptr;
  };
  const route::Check* spacing = spacingOf(*r.state.assembly->FindRouteById(id));
  REQUIRE(spacing != nullptr);
  CHECK(spacing->status == "fail");
  CHECK(spacing->value > 300.0);
  // A clip midway, its bore along the run: dropped on it, it goes between
  // the ends, and splits the unsupported run.
  ui::SetActivePart(r.state, 0);
  ui::AddPart(r.state, "Clip");
  AddPort(*r.state.document, "Bore", {0, 0, 0}, {3, 1, 0}, 6.0);
  const uint64_t clipPart = r.state.parts.back().id;
  ui::SetActivePart(r.state, r.asmSlot);
  Occurrence c;
  c.name = "Clip";
  c.partId = clipPart;
  c.fixed = true;
  c.position = {150, 50, 0};
  const uint64_t clip = r.state.assembly->AddOccurrence(c);
  ui::SolveActiveAssembly(r.state);
  RouteNode n = Stop(0, clip, 1, "Clip");
  const uint64_t nid = ui::InsertRouteNode(r.state, id, n, std::nullopt, &why);
  INFO(why);
  REQUIRE(nid == 3);
  const Route& hose = *r.state.assembly->FindRouteById(id);
  REQUIRE(hose.nodes.size() == 3);
  CHECK(hose.nodes[1].id == 3);
  CHECK(hose.solved->nodes[1].clip);
  CHECK(hose.solved->segments.size() == 2);
  spacing = spacingOf(hose);
  REQUIRE(spacing != nullptr);
  CHECK(spacing->value < 200.0);
  // After a named node; the last is refused.
  CHECK(ui::InsertRouteNode(r.state, id, Via(0, r.occA, {50, 0, 0}), 2u,
                            &why) == 0);
  CHECK_THAT(why, ContainsSubstring("last"));
}

TEST_CASE("A rigid line with no stub turns straight out of its frame",
          "[route]") {
  // A port at the origin along +X with no stub, a via at (10, 100): bent on
  // a 10 mm former the line turns at once, a quarter circle and 90 mm up.
  // (The stub's corner started on the origin, read as no turn, and the line
  // left the port diagonally.)
  Route r;
  r.kind = RouteKind::Rigid;
  route::Section s;
  s.odMm = 4.75;
  s.wallMm = 0.7;
  s.minBendRadiusMm = s.formerRadiusMm = 10.0;
  route::Resolution res;
  route::ResolvedNode port;
  port.id = 1;
  port.stop = true;
  port.z = {1, 0, 0};
  port.stubMm = 0.0;
  route::ResolvedNode end;
  end.id = 2;
  end.at = {10, 100, 0};
  res.nodes = {port, end};
  std::string why;
  const auto solved = route::Build(r, s, res, &why);
  INFO(why);
  REQUIRE(solved);
  REQUIRE(solved->bends.size() == 1);
  CHECK_THAT(solved->bends[0].angleDeg, WithinAbs(90.0, 1e-6));
  CHECK_THAT(solved->bends[0].straightBeforeMm, WithinAbs(0.0, 1e-6));
  CHECK_THAT(solved->lengthMm, WithinAbs(90.0 + M_PI / 2.0 * 10.0, 1e-6));
}

// --- R3: trees, wires, bundles (docs/assemblies/routing.md#branching) ------

namespace {

// A loom on one plate: three connectors and a breakout. ECU at the origin
// along +X (15 mm inside its connector), Pedals at (500, 0) facing back
// along -X, Dash at (200, 200) facing -Y; the breakout a via at (200, 0).
// The trunk ECU -> breakout -> Pedals is one straight line, and the branch
// to the dash leaves the breakout square to it: every segment straight, so
// each length is known by hand.
struct LoomRig {
  ui::AppState state;
  uint64_t plate = 0;
};

void MakeLoomRig(LoomRig& r) {
  r.state.document = std::make_unique<Document>();
  r.state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(r.state);
  r.state.parts.at(0).name = "Plate";
  AddPort(*r.state.document, "ECU", {0, 0, 0}, {1, 0, 0}, 20.0);
  static_cast<FrameFeature*>(r.state.document->GetFeature(0))
      ->route->internalMm = ExprValue{15.0};
  AddPort(*r.state.document, "Pedals", {500, 0, 0}, {-1, 0, 0}, 20.0);
  AddPort(*r.state.document, "Dash", {200, 200, 0}, {0, -1, 0}, 20.0);
  const uint64_t part = r.state.parts.at(0).id;
  ui::AddAssembly(r.state, "Car");
  Occurrence o;
  o.name = "Plate";
  o.partId = part;
  o.fixed = true;
  r.plate = r.state.assembly->AddOccurrence(o);
  ui::SolveActiveAssembly(r.state);
}

RouteWire Wire(const std::string& name, uint64_t from, uint64_t to,
               const std::string& type) {
  RouteWire w;
  w.name = name;
  w.from = from;
  w.to = to;
  w.type = type;
  return w;
}

Route Loom(const LoomRig& r) {
  Route l;
  l.name = "Loom";
  l.kind = RouteKind::Cable;
  l.nodes = {Stop(1, r.plate, 1, "ECU"), Stop(2, r.plate, 2, "Pedals"),
             Stop(3, r.plate, 3, "Dash"), Via(4, r.plate, {200, 0, 0})};
  l.nodes[3].name = "Breakout";
  l.segments = {{1, 4}, {4, 2}, {4, 3}};
  l.wires = {Wire("PWR", 1, 2, "flry_b_1_5"), Wire("CAN_H", 1, 3, "flry_b_0_5"),
             Wire("CAN_L", 1, 3, "flry_b_0_5")};
  RouteWire sig;
  sig.name = "SIG";
  sig.from = 2;
  sig.to = 3;
  sig.odMm = 1.2;
  sig.kgPerM = 0.004;
  sig.colour = "white";
  l.wires.push_back(sig);
  l.sleeve = "dr25_tw_sleeve";
  return l;
}

const route::Solved::Segment* SegmentOf(const Route& r, uint64_t a,
                                        uint64_t b) {
  for (const route::Solved::Segment& g : r.solved->segments)
    if ((g.from == a && g.to == b) || (g.from == b && g.to == a))
      return &g;
  return nullptr;
}

} // namespace

TEST_CASE("A loom's wires are cut to the sum of their path, and each branch "
          "is its own bundle",
          "[route]") {
  LoomRig r;
  MakeLoomRig(r);
  std::string why;
  const uint64_t id = ui::AddRoute(r.state, Loom(r), &why);
  INFO(why);
  REQUIRE(id != 0);
  const Route& loom = *r.state.assembly->FindRouteById(id);
  REQUIRE(loom.solved);
  CHECK(loom.error.empty());
  // Three branches, each straight: ECU -> breakout 200 (its stub counted),
  // breakout -> Pedals 300, breakout -> Dash 200.
  REQUIRE(loom.solved->branches.size() == 3);
  REQUIRE(loom.solved->segments.size() == 3);
  CHECK_THAT(SegmentOf(loom, 1, 4)->lengthMm, WithinAbs(200.0, 0.05));
  CHECK_THAT(SegmentOf(loom, 4, 2)->lengthMm, WithinAbs(300.0, 0.05));
  CHECK_THAT(SegmentOf(loom, 4, 3)->lengthMm, WithinAbs(200.0, 0.05));
  CHECK_THAT(loom.solved->lengthMm, WithinAbs(700.0, 0.1));
  // The wires: each its path's segments, plus the ECU's 15 mm inside its
  // connector at whichever end it is.
  REQUIRE(loom.solved->wireRuns.size() == 4);
  CHECK_THAT(loom.solved->wireRuns[0].cutLengthMm,
             WithinAbs(200 + 300 + 15, 0.1)); // PWR: ECU -> Pedals
  CHECK_THAT(loom.solved->wireRuns[1].cutLengthMm,
             WithinAbs(200 + 200 + 15, 0.1)); // CAN_H: ECU -> Dash
  CHECK_THAT(loom.solved->wireRuns[3].cutLengthMm,
             WithinAbs(300 + 200, 0.1)); // SIG: Pedals -> Dash
  CHECK(loom.solved->wireRuns[3].path == std::vector<uint64_t>{2, 4, 3});
  // Each segment's bundle: sqrt(sum od^2 / 0.75) plus the sleeve's walls.
  const double wall = 2.0 * 1.09;
  const auto bundle = [&](std::initializer_list<double> ods) {
    double s = 0.0;
    for (const double d : ods)
      s += d * d;
    return std::sqrt(s / 0.75) + wall;
  };
  CHECK_THAT(SegmentOf(loom, 1, 4)->diameterMm,
             WithinAbs(bundle({2.4, 1.6, 1.6}), 1e-9));
  CHECK_THAT(SegmentOf(loom, 4, 2)->diameterMm,
             WithinAbs(bundle({2.4, 1.2}), 1e-9));
  CHECK_THAT(SegmentOf(loom, 4, 3)->diameterMm,
             WithinAbs(bundle({1.6, 1.6, 1.2}), 1e-9));
  // Its part: a Pipe per branch, each weighing its wires and sleeve.
  Document* part = ui::PartDocById(r.state, loom.partId);
  REQUIRE(part != nullptr);
  REQUIRE(part->FeatureCount() == 6);
  CHECK(part->GetBodies().size() == 3);
  double grams = 0.0;
  for (const route::Solved::Branch& b : loom.solved->branches) {
    REQUIRE(b.massG);
    grams += *b.massG;
  }
  const double L1 = SegmentOf(loom, 1, 4)->lengthMm;
  const double D1 = SegmentOf(loom, 1, 4)->diameterMm;
  const double sleeveKgM = M_PI * (15.0 + 1.09) * 1.09 * 1.3e-3;
  CHECK_THAT(
      *loom.solved->branches[0].massG,
      WithinAbs((0.016 + 0.007 + 0.007) * L1 + sleeveKgM * D1 / 15.0 * L1,
                1e-6));
  CHECK(grams > 0.0);
  const auto* pipe = dynamic_cast<const PipeFeature*>(part->GetFeature(1));
  REQUIRE(pipe != nullptr);
  CHECK_THAT(*pipe->GetMassOverride().massG,
             WithinAbs(*loom.solved->branches[0].massG, 1e-9));
  // The bundle bends no tighter than the sleeve's 6 x its diameter.
  for (const route::Check& c : loom.solved->checks)
    if (c.name == "bend_radius")
      CHECK(c.status == "pass");
  CHECK_FALSE(ui::AssemblyPartsStale(r.state));

  // The BOM: the route's row carries its length, and the spools sum the
  // wires by type: two 0.5 mm2 pieces of 415 mm.
  const ui::BomTable bom = ui::ComputeBom(r.state);
  bool rowSeen = false;
  for (const ui::BomRow& row : bom.rows)
    if (row.partId == loom.partId) {
      rowSeen = true;
      REQUIRE(row.lengthMm);
      CHECK_THAT(*row.lengthMm, WithinAbs(loom.solved->lengthMm, 1e-9));
    }
  CHECK(rowSeen);
  bool spoolSeen = false;
  for (const ui::BomWireSpool& s : bom.wires)
    if (s.type == "flry_b_0_5") {
      spoolSeen = true;
      CHECK(s.wires == 2);
      CHECK_THAT(s.lengthMm, WithinAbs(2 * 415.0, 0.2));
    }
  CHECK(spoolSeen);

  // Its saved form round-trips, segments and wires with it.
  const json j = DocumentIO::RouteToJson(loom);
  CHECK(j.at("segments").size() == 3);
  CHECK(j.at("wires").size() == 4);
  CHECK(DocumentIO::RouteToJson(DocumentIO::RouteFromJson(j)) == j);

  // A solve that moves nothing does no work.
  const uint64_t builds = route::BuildCount();
  ui::SolveActiveAssembly(r.state);
  CHECK(route::BuildCount() == builds);

  // The cut list.
  const std::string csvPath =
      (std::filesystem::temp_directory_path() / "loom_cut_list_test.csv")
          .string();
  const json cut =
      remote::HandleRoutingRpc(
          r.state, "export_route_cut_list",
          remote::RpcParams(json{{"route", id}, {"path", csvPath}}))
          .value();
  CHECK(cut.at("rows") == 4);
  std::ifstream in(csvPath);
  std::string header, first;
  std::getline(in, header);
  std::getline(in, first);
  CHECK(header == "wire,from,to,type,gauge_mm2,od_mm,colour,part_number,"
                  "cut_length_mm");
  CHECK_THAT(first, ContainsSubstring("PWR,ECU,Pedals,flry_b_1_5,1.5,2.4"));
  std::filesystem::remove(csvPath);
}

TEST_CASE("A loom that is not a tree, or whose wires do not run end to end, "
          "is refused",
          "[route]") {
  LoomRig r;
  MakeLoomRig(r);
  std::string why;
  // A loop: the dash joined to the pedals as well.
  Route l = Loom(r);
  l.segments.push_back({2, 3});
  CHECK(ui::AddRoute(r.state, l, &why) == 0);
  CHECK_THAT(why, ContainsSubstring("closes a loop"));
  // In two pieces.
  l = Loom(r);
  l.segments.pop_back();
  CHECK(ui::AddRoute(r.state, l, &why) == 0);
  CHECK_THAT(why, ContainsSubstring("one piece"));
  // A wire to the breakout.
  l = Loom(r);
  l.wires[0].to = 4;
  CHECK(ui::AddRoute(r.state, l, &why) == 0);
  CHECK_THAT(why, ContainsSubstring("not an end"));
  // No sleeve: nothing says how tight the bundle bends.
  l = Loom(r);
  l.sleeve.clear();
  CHECK(ui::AddRoute(r.state, l, &why) == 0);
  CHECK_THAT(why, ContainsSubstring("sleeve"));
  // A breakout that is a stop.
  l = Loom(r);
  l.segments = {{1, 3}, {3, 2}, {3, 4}};
  l.wires = {Wire("PWR", 1, 2, "flry_b_1_5")};
  CHECK(ui::AddRoute(r.state, l, &why) == 0);
  CHECK_THAT(why, ContainsSubstring("breakout is a via point"));
  // A wire type that is a sleeve.
  l = Loom(r);
  l.wires[0].type = "dr25_tw_sleeve";
  CHECK(ui::AddRoute(r.state, l, &why) == 0);
  CHECK_THAT(why, ContainsSubstring("not a wire type"));
  CHECK(r.state.assembly->GetRoutes().empty());
}

TEST_CASE("A node inserted into a loom splits the segment it falls on",
          "[route]") {
  LoomRig r;
  MakeLoomRig(r);
  std::string why;
  Route l = Loom(r);
  l.maxUnsupportedMm = 250.0;
  const uint64_t id = ui::AddRoute(r.state, l, &why);
  INFO(why);
  REQUIRE(id != 0);
  // ECU to Pedals is 500 mm with nothing between them: too long.
  const auto spacing = [&]() -> const route::Check* {
    for (const route::Check& c :
         r.state.assembly->FindRouteById(id)->solved->checks)
      if (c.name == "clip_spacing")
        return &c;
    return nullptr;
  };
  REQUIRE(spacing() != nullptr);
  CHECK(spacing()->status == "fail");
  CHECK_THAT(spacing()->value, WithinAbs(500.0, 0.2));
  // `after` is a chain's.
  CHECK(ui::InsertRouteNode(r.state, id, Via(0, r.plate, {350, 0, 0}), 4u,
                            &why) == 0);
  CHECK_THAT(why, ContainsSubstring("tree"));
  // A via at 350 lands between the breakout and the pedals.
  const uint64_t nid = ui::InsertRouteNode(
      r.state, id, Via(0, r.plate, {350, 0, 0}), std::nullopt, &why);
  INFO(why);
  REQUIRE(nid == 5);
  const Route& loom = *r.state.assembly->FindRouteById(id);
  CHECK(loom.segments.size() == 4);
  CHECK(SegmentOf(loom, 4, 5) != nullptr);
  CHECK(SegmentOf(loom, 5, 2) != nullptr);
  CHECK(loom.solved->wireRuns[0].path == std::vector<uint64_t>{1, 4, 5, 2});
  CHECK_THAT(loom.solved->wireRuns[0].cutLengthMm, WithinAbs(515.0, 0.2));
}

TEST_CASE("A soft via, a clearance and a verified type are saved and read "
          "back, and a refused one changes nothing",
          "[route]") {
  Rig r;
  MakeRig(r);
  Route h = HoseRoute(r);
  RouteNode corner = Via(3, r.occA, {150, 150, 0});
  corner.radiusMm = 40.0;
  h.nodes = {h.nodes[0], corner, h.nodes[1]};
  h.clearanceMm = 5.0;
  std::string why;
  const uint64_t id = ui::AddRoute(r.state, h, &why);
  INFO(why);
  REQUIRE(id != 0);
  const Route& added = *r.state.assembly->FindRouteById(id);
  REQUIRE(added.solved);
  // the run passed the corner inside its ball, toward the straight line
  const route::SolvedNode& sn = added.solved->nodes[1];
  CHECK(sn.soft);
  CHECK(sn.offsetMm > 1.0);
  CHECK(sn.offsetMm <= 40.0 + 1e-9);
  const json j = DocumentIO::RouteToJson(added);
  CHECK(j["clearance_mm"] == 5.0);
  CHECK(j["nodes"][1]["via"]["radius_mm"] == 40.0);
  const Route back = DocumentIO::RouteFromJson(j);
  CHECK(back.nodes[1].radiusMm == 40.0);
  CHECK(back.clearanceMm == 5.0);
  CHECK(DocumentIO::RouteToJson(back) == j);
  json bad = j;
  bad["nodes"][1]["via"]["radius_mm"] = 0.0;
  CHECK_THROWS_WITH(DocumentIO::RouteFromJson(bad),
                    ContainsSubstring("radius_mm"));

  // route_report measures the clearance it declares, and names what is
  // nearest; a soft via on a stop is refused, changing nothing.
  const json rep = remote::RouteReportJson(r.state, {{"route", id}});
  bool cleared = false;
  for (const json& c : rep["routes"][0]["checks"])
    cleared = cleared || c["name"] == "clearance";
  CHECK(cleared);
  const size_t routes = r.state.assembly->GetRoutes().size();
  const size_t parts = r.state.parts.size();
  json add = {{"kind", "hose"},
              {"od_mm", 5.0},
              {"wall_mm", 1.0},
              {"min_bend_radius_mm", 30.0},
              {"nodes",
               {{{"stop", {{"occurrence", r.occA}, {"frame", "Outlet"}}}},
                {{"stop", {{"occurrence", r.occB}, {"frame", "Inlet"}}}}}}};
  add["nodes"][0]["stop"]["radius_mm"] = 5.0;
  remote::RpcParams p{add};
  CHECK_THROWS_WITH(remote::HandleRoutingRpc(r.state, "add_route", p),
                    ContainsSubstring("radius_mm"));
  CHECK(r.state.assembly->GetRoutes().size() == routes);
  CHECK(r.state.parts.size() == parts);

  // A project type read off its sheet says so; without a sheet it cannot.
  route::RouteType t;
  t.name = "moulded";
  t.kind = RouteKind::Hose;
  t.odMm = 17.5;
  t.wallMm = 4.0;
  t.minBendRadiusMm = 40.0;
  t.verified = true;
  CHECK_THAT(route::TypeRefusal(t, nullptr), ContainsSubstring("source"));
  t.source = "the maker's CLR table";
  CHECK(route::TypeRefusal(t, nullptr).empty());
  const json tj = route::TypeToJson(t);
  CHECK(tj["verified"] == true);
  CHECK(route::TypeFromJson(tj).verified);
}

TEST_CASE("Per-span lengths allocate extra length where asked and refuse "
          "invalid spans",
          "[route]") {
  Rig r;
  r.state.document = std::make_unique<Document>();
  r.state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(r.state);
  r.state.parts.at(0).name = "Fitting";
  r.partA = r.state.parts.at(0).id;
  AddPort(*ui::PartDocById(r.state, r.partA), "Outlet", {0, 0, 0}, {1, 0, 0},
          6.0);

  const size_t clipSlot = ui::AddPart(r.state, "Clip");
  const uint64_t clipPart = r.state.parts.at(clipSlot).id;
  AddPort(*ui::PartDocById(r.state, clipPart), "Hole", {0, 0, 0}, {1, 0, 0},
          6.0);

  const size_t blockSlot = ui::AddPart(r.state, "Block");
  r.partB = r.state.parts.at(blockSlot).id;
  AddPort(*ui::PartDocById(r.state, r.partB), "Inlet", {0, 0, 0}, {0, -1, 0},
          6.0);

  r.asmSlot = ui::AddAssembly(r.state, "Car");
  AssemblyDocument& asmDoc = *r.state.assembly;
  Occurrence a, c1, c2, b;
  a.name = "A";
  a.partId = r.partA;
  a.fixed = true;
  r.occA = asmDoc.AddOccurrence(a);
  c1.name = "C1";
  c1.partId = clipPart;
  c1.position = {120, 0, 0};
  c1.fixed = true;
  const uint64_t occC1 = asmDoc.AddOccurrence(c1);
  c2.name = "C2";
  c2.partId = clipPart;
  c2.position = {240, 0, 0};
  c2.fixed = true;
  const uint64_t occC2 = asmDoc.AddOccurrence(c2);
  b.name = "B";
  b.partId = r.partB;
  b.position = {380, 120, 0};
  b.fixed = true;
  r.occB = asmDoc.AddOccurrence(b);
  ui::SolveActiveAssembly(r.state);

  Route base;
  base.name = "Hose";
  base.kind = RouteKind::Hose;
  base.section.odMm = 5.0;
  base.section.wallMm = 1.0;
  base.section.minBendRadiusMm = 30.0;
  base.nodes = {Stop(1, r.occA, 1, "Outlet"), Stop(2, occC1, 1, "C1"),
                Stop(3, occC2, 1, "C2"), Stop(4, r.occB, 1, "Inlet")};

  // Routes without `spans` solve identically to the legacy un-grouped path.
  Route unstated = base;
  unstated.slackPct = 10.0;
  std::string why;
  const uint64_t idBase = ui::AddRoute(r.state, unstated, &why);
  INFO(why);
  REQUIRE(idBase != 0);
  const route::Solved baseSolved =
      *r.state.assembly->FindRouteById(idBase)->solved;
  CHECK(baseSolved.segments.size() == 3);
  for (size_t i = 0; i < baseSolved.segments.size(); i++) {
    REQUIRE(baseSolved.segments[i].span);
    CHECK(baseSolved.segments[i].span->first == i + 1);
    CHECK(baseSolved.segments[i].span->second == i + 2);
  }
  REQUIRE(ui::RemoveRoute(r.state, idBase, &why));

  // State fixed length 40 mm above taut on the tail span (C2 -> Inlet) only:
  // earlier spans stay taut while the tail carries the entire extra length.
  Route spanFixed = base;
  spanFixed.fixedLengthMm = baseSolved.tautMm; // taut + 40 below -> recalc
  const double tailTaut = baseSolved.segments[2].tautMm;
  const double headTaut = baseSolved.tautMm - tailTaut;
  spanFixed.fixedLengthMm = headTaut + (tailTaut + 40.0);
  spanFixed.spans = {{3, 4, std::nullopt, tailTaut + 40.0}};
  const uint64_t idSpan = ui::AddRoute(r.state, spanFixed, &why);
  INFO(why);
  REQUIRE(idSpan != 0);
  const route::Solved& spanSolved =
      *r.state.assembly->FindRouteById(idSpan)->solved;
  CHECK_THAT(spanSolved.segments[0].lengthMm,
             WithinAbs(spanSolved.segments[0].tautMm, 1e-3));
  CHECK_THAT(spanSolved.segments[1].lengthMm,
             WithinAbs(spanSolved.segments[1].tautMm, 1e-3));
  CHECK_THAT(spanSolved.segments[2].lengthMm, WithinAbs(tailTaut + 40.0, 1e-2));
  const json rep = remote::RouteReportJson(r.state, {{"route", idSpan}});
  REQUIRE(rep["routes"][0]["segments"].size() == 3);
  CHECK(rep["routes"][0]["segments"][2]["span"] == json({3, 4}));
  const remote::RpcParams listParams{json::object()};
  const json listed =
      remote::HandleRoutingRpc(r.state, "list_routes", listParams)
          .value_or(json::object());
  REQUIRE(listed["routes"].size() == 1);
  CHECK(listed["routes"][0]["spans"].size() == 1);
  // A stated span's end is not removed from under it, nor is a stop put
  // inside it: each refused naming the span, the route as it was.
  CHECK_FALSE(ui::RemoveRouteNode(r.state, idSpan, 4, &why));
  CHECK_THAT(why, ContainsSubstring("stated span"));
  CHECK(ui::InsertRouteNode(r.state, idSpan, Stop(0, occC2, 1, "C2 again"), 3,
                            &why) == 0);
  CHECK_THAT(why, ContainsSubstring("stated span"));
  CHECK(r.state.assembly->FindRouteById(idSpan)->nodes.size() == 4);
  CHECK(r.state.assembly->FindRouteById(idSpan)->spans.size() == 1);

  // Refusals: non-consecutive stops, via endpoint, span shorter than reach,
  // fixed length leaving remainder shorter than its reach.
  Route bad = base;
  bad.spans = {{1, 3, 10.0, std::nullopt}};
  CHECK(ui::AddRoute(r.state, bad, &why) == 0);
  CHECK_THAT(why, ContainsSubstring("consecutive"));

  Route withVia = base;
  withVia.nodes.insert(withVia.nodes.begin() + 2, Via(5, occC1, {180, 0, 0}));
  withVia.spans = {{2, 5, 10.0, std::nullopt}};
  CHECK(ui::AddRoute(r.state, withVia, &why) == 0);
  CHECK_THAT(why, ContainsSubstring("via"));

  Route tooShort = base;
  tooShort.spans = {{3, 4, std::nullopt, 20.0}};
  CHECK(ui::AddRoute(r.state, tooShort, &why) == 0);
  CHECK_THAT(why, ContainsSubstring("does_not_reach"));

  Route shortRem = base;
  shortRem.fixedLengthMm = tailTaut + 60.0;
  shortRem.spans = {{3, 4, std::nullopt, tailTaut + 40.0}};
  CHECK(ui::AddRoute(r.state, shortRem, &why) == 0);
  CHECK_THAT(why, ContainsSubstring("does_not_reach"));

  // A tree route refuses a span crossing a breakout node.
  Route tree;
  tree.name = "Tree";
  tree.kind = RouteKind::Hose;
  tree.section = base.section;
  tree.nodes = {Stop(1, r.occA, 1, "Outlet"), Via(2, occC1, {120, 0, 0}),
                Stop(3, occC2, 1, "C2"), Stop(4, r.occB, 1, "Inlet")};
  tree.segments = {{1, 2}, {2, 3}, {2, 4}};
  tree.spans = {{1, 3, 10.0, std::nullopt}};
  CHECK(ui::AddRoute(r.state, tree, &why) == 0);
  CHECK_THAT(why, ContainsSubstring("breakout"));
}

TEST_CASE("directions advice raises tightest bend radius and explains folds",
          "[route]") {
  // Two ports whose run bends sharply (< minBendRadiusMm) so bend_radius fails.
  Rig r;
  r.state.document = std::make_unique<Document>();
  r.state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(r.state);
  r.state.parts.at(0).name = "Fitting";
  r.partA = r.state.parts.at(0).id;
  AddPort(*ui::PartDocById(r.state, r.partA), "Outlet", {0, 0, 0}, {1, 0, 0},
          6.0);
  const size_t blockSlot = ui::AddPart(r.state, "Block");
  r.partB = r.state.parts.at(blockSlot).id;
  AddPort(*ui::PartDocById(r.state, r.partB), "Inlet", {0, 0, 0}, {1, 0, 0},
          6.0);
  r.asmSlot = ui::AddAssembly(r.state, "Car");
  AssemblyDocument& asmDoc = *r.state.assembly;
  Occurrence a, b;
  a.name = "A";
  a.partId = r.partA;
  a.fixed = true;
  r.occA = asmDoc.AddOccurrence(a);
  b.name = "B";
  b.partId = r.partB;
  b.position = {120, 40, 0};
  b.fixed = true;
  r.occB = asmDoc.AddOccurrence(b);
  ui::SolveActiveAssembly(r.state);

  Route h = HoseRoute(r);
  h.section.minBendRadiusMm = 80.0;
  std::string why;
  const uint64_t id = ui::AddRoute(r.state, h, &why);
  INFO(why);
  REQUIRE(id != 0);
  const json rep =
      remote::RouteReportJson(r.state, {{"route", id}, {"directions", true}});
  REQUIRE(rep["routes"][0].contains("directions"));
  const auto& dirs = rep["routes"][0]["directions"];
  REQUIRE_FALSE(dirs.empty());
  const json& first = dirs[0];
  CHECK(first["angle_deg"].get<double>() > 1.0);
  CHECK(first["angle_deg"].get<double>() <= 90.0 + 1e-6);
  const double advisedR = first["radius_mm"].get<double>();
  CHECK(advisedR >
        rep["routes"][0]["segments"][0]["min_radius_mm"].get<double>());

  // Apply the advised direction to that stop's Frame and verify the built
  // tightest radius matches within 5 %.
  const uint64_t stopNodeId = first["node"].get<uint64_t>();
  Document* targetPart =
      ui::PartDocById(r.state, stopNodeId == 1 ? r.partA : r.partB);
  auto* frame = dynamic_cast<FrameFeature*>(targetPart->GetFeature(0));
  REQUIRE(frame != nullptr);
  const glm::dvec3 newZ(first["direction"][0].get<double>(),
                        first["direction"][1].get<double>(),
                        first["direction"][2].get<double>());
  frame->zAxis = newZ;
  frame->xAxis =
      std::abs(newZ.z) < 0.9 ? glm::dvec3(0, 0, 1) : glm::dvec3(1, 0, 0);
  targetPart->Regenerate();
  ui::SolveActiveAssembly(r.state);
  const Route& resolved = *r.state.assembly->FindRouteById(id);
  REQUIRE(resolved.solved);
  CHECK_THAT(resolved.solved->minRadiusMm,
             Catch::Matchers::WithinRel(advisedR, 0.05));

  // Two facing coaxial ports given more slack than a bow takes fold: the
  // error includes the turn advice in words.
  Document* inletPart = ui::PartDocById(r.state, r.partB);
  auto* inletFrame = dynamic_cast<FrameFeature*>(inletPart->GetFeature(0));
  REQUIRE(inletFrame != nullptr);
  inletFrame->zAxis = {-1, 0, 0};
  inletFrame->xAxis = {0, 0, 1};
  inletPart->Regenerate();
  Document* outletPart = ui::PartDocById(r.state, r.partA);
  auto* outletFrame = dynamic_cast<FrameFeature*>(outletPart->GetFeature(0));
  REQUIRE(outletFrame != nullptr);
  outletFrame->zAxis = {1, 0, 0};
  outletFrame->xAxis = {0, 0, 1};
  outletPart->Regenerate();
  asmDoc.FindById(r.occB)->position = {220, 0, 0};
  ui::SolveActiveAssembly(r.state);
  // (Slack a bow does take is swept along it, as the part is written.)
  Route bow = HoseRoute(r);
  bow.name = "Bow";
  bow.fixedLengthMm = 230.0;
  const uint64_t bowId = ui::AddRoute(r.state, bow, &why);
  INFO(why);
  REQUIRE(bowId != 0);
  const Route& bowed = *r.state.assembly->FindRouteById(bowId);
  REQUIRE(bowed.solved);
  CHECK_THAT(bowed.solved->lengthMm, WithinAbs(230.0, 0.01));
  CHECK(bowed.solved->minRadiusMm >= 30.0);
  Document* bowPart = ui::PartDocById(r.state, bowed.partId);
  REQUIRE(bowPart->GetBodies().size() == 1);
  CHECK(bowPart->GetFeature(1)->GetError().empty());
  // the wall's section, all along the cut length
  CHECK_THAT(bowPart->GetBodies()[0].shape.Volume(),
             Catch::Matchers::WithinRel(M_PI * (2.5 * 2.5 - 1.5 * 1.5) * 230.0,
                                        0.002));
  Route fold = HoseRoute(r);
  fold.fixedLengthMm = 400.0;
  CHECK(ui::AddRoute(r.state, fold, &why) == 0);
  CHECK_THAT(why, ContainsSubstring("fold"));
  CHECK_THAT(why, ContainsSubstring("turned"));
  CHECK_THAT(why, ContainsSubstring("degrees toward"));
}

TEST_CASE("Directions tried side by side give the run tried one at a time",
          "[route]") {
  // Each direction a stop is tried at builds the whole branch and settles
  // its soft via again (43 s for one add_route of this hose, from a sample
  // of them): kept clear, several are tried at once, each beside the spans
  // the search has already found (hermite::RememberLanes). The run is the
  // one trying them one at a time gives, to the bit.
  const auto solve = [](const char* threads) {
    setenv("LOBOLE_SWEEP_THREADS", threads, 1);
    route::RunStore::Shared().Clear(); // built again, not handed back
    Rig r;
    r.state.document = std::make_unique<Document>();
    r.state.commands = std::make_unique<CommandStack>();
    ui::EnsureParts(r.state);
    AddPort(*r.state.document, "Outlet", {0, 0, 200},
            {0.8222, -0.4728, -0.3171}, 12.0);
    r.partA = r.state.parts.at(0).id;
    ui::AddPart(r.state, "Block");
    AddPort(*r.state.document, "Inlet", {0, 0, 0}, {-0.9089, -0.3856, 0.1591},
            12.0);
    r.partB = r.state.parts.at(1).id;
    ui::AddPart(r.state, "Post");
    r.state.document->AddFeature(std::make_unique<BoxFeature>(
        "Post", glm::dvec3(0, 0, 0), 30.0, 30.0, 30.0));
    r.state.document->Regenerate();
    const uint64_t partPost = r.state.parts.at(2).id;
    r.asmSlot = ui::AddAssembly(r.state, "Car");
    AssemblyDocument& a = *r.state.assembly;
    const auto place = [&](uint64_t part, glm::dvec3 at) {
      Occurrence o;
      o.name = "Occurrence";
      o.partId = part;
      o.fixed = true;
      o.position = at;
      return a.AddOccurrence(o);
    };
    r.occA = place(r.partA, {0, 0, 0});
    r.occB = place(r.partB, {626.8, 0, 200});
    place(partPost, {324.5, 74.9, 195}); // beside the soft via
    ui::SolveActiveAssembly(r.state);
    Route h = HoseRoute(r);
    h.section.odMm = 14.0;
    h.section.wallMm = 2.0;
    h.section.minBendRadiusMm = 60.0;
    h.clearanceMm = 5.0;
    h.nodes = {
        Stop(1, r.occA, 1, "Outlet"), Via(2, r.occA, {154.5, 0.9, 194.1}),
        Via(3, r.occA, {326.7, 66.8, 210.5}),
        Via(4, r.occA, {477.9, -6.9, 201.9}), Stop(5, r.occB, 1, "Inlet")};
    h.nodes[0].swivelDeg = 45.0;
    h.nodes[4].swivelDeg = 45.0;
    h.nodes[2].radiusMm = 10.0;
    std::string why;
    const uint64_t id = ui::AddRoute(r.state, h, &why);
    unsetenv("LOBOLE_SWEEP_THREADS");
    INFO(why);
    REQUIRE(id != 0);
    const Route& hose = *r.state.assembly->FindRouteById(id);
    REQUIRE(hose.solved);
    return *hose.solved;
  };
  const route::Solved one = solve("1"), several = solve("8");
  REQUIRE(one.branches.size() == several.branches.size());
  for (size_t b = 0; b < one.branches.size(); b++)
    CHECK(one.branches[b].samples == several.branches[b].samples);
  REQUIRE(one.nodes.size() == several.nodes.size());
  for (size_t k = 0; k < one.nodes.size(); k++) {
    CHECK(one.nodes[k].at == several.nodes[k].at);
    CHECK(one.nodes[k].z == several.nodes[k].z);
  }
  CHECK(one.nodes.front().turnedDeg > 0.0); // a stop was turned
}

TEST_CASE("A span asked again in one solve is searched once", "[route]") {
  // A solve asks the same spans again and again: a stop's next direction
  // and a steering try change one span or two of the run's. Remembered for
  // the solve, they are searched once, and answer the same bits.
  const route::hermite::Ends e{{0, 0, 0},
                               glm::normalize(glm::dvec3(1, 0.2, 0)),
                               {80, 60, 10},
                               {1, 0, 0}};
  const route::hermite::Span alone = route::hermite::Taut(e);
  const double radius = route::hermite::MinRadius(alone);
  const route::hermite::Remember remember;
  const uint64_t spans = route::hermite::TautSearches(),
                 radii = route::hermite::RadiusSearches();
  for (int i = 0; i < 3; i++) {
    const route::hermite::Span kept = route::hermite::Taut(e);
    CHECK(kept.m0 == alone.m0);
    CHECK(kept.m1 == alone.m1);
    CHECK(route::hermite::MinRadius(kept) == radius);
  }
  CHECK(route::hermite::TautSearches() - spans == 1);
  CHECK(route::hermite::RadiusSearches() - radii == 1);
}

TEST_CASE("Stop swivel_deg and about turn within cone and round-trip",
          "[route]") {
  Rig r;
  r.state.document = std::make_unique<Document>();
  r.state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(r.state);
  r.state.parts.at(0).name = "Fitting";
  r.partA = r.state.parts.at(0).id;
  AddPort(*ui::PartDocById(r.state, r.partA), "Outlet", {0, 0, 0}, {1, 0, 0},
          6.0);
  const size_t blockSlot = ui::AddPart(r.state, "Block");
  r.partB = r.state.parts.at(blockSlot).id;
  AddPort(*ui::PartDocById(r.state, r.partB), "Inlet", {0, 0, 0}, {-1, 0, 0},
          6.0);
  r.asmSlot = ui::AddAssembly(r.state, "Car");
  AssemblyDocument& asmDoc = *r.state.assembly;
  Occurrence a, b;
  a.name = "A";
  a.partId = r.partA;
  a.fixed = true;
  r.occA = asmDoc.AddOccurrence(a);
  b.name = "B";
  b.partId = r.partB;
  b.position = {220, 0, 0};
  b.fixed = true;
  r.occB = asmDoc.AddOccurrence(b);
  ui::SolveActiveAssembly(r.state);

  // Coaxial facing ports with more slack than a bow takes: held they fold,
  // while swivel_deg = 45 turns out of the line and builds.
  Route h = HoseRoute(r);
  h.fixedLengthMm = 360.0;
  h.nodes[0].swivelDeg = 45.0;
  std::string why;
  const uint64_t id = ui::AddRoute(r.state, h, &why);
  INFO(why);
  REQUIRE(id != 0);
  const Route& built = *r.state.assembly->FindRouteById(id);
  REQUIRE(built.solved);
  CHECK(built.solved->nodes[0].turnedDeg > 1.0);
  CHECK(built.solved->nodes[0].turnedDeg <= 45.0 + 1e-6);

  const json j = DocumentIO::RouteToJson(built);
  CHECK(j["nodes"][0]["swivel_deg"] == 45.0);
  const Route back = DocumentIO::RouteFromJson(j);
  CHECK(back.nodes[0].swivelDeg == 45.0);
  CHECK(DocumentIO::RouteToJson(back) == j);

  // swivel_deg up to 180 with about axis stays orthogonal to that axis.
  Route aboutY = h;
  aboutY.name = "AboutY";
  aboutY.nodes[0].swivelDeg = 135.0;
  aboutY.nodes[0].about = "y";
  const uint64_t idY = ui::AddRoute(r.state, aboutY, &why);
  INFO(why);
  REQUIRE(idY != 0);
  const Route& builtY = *r.state.assembly->FindRouteById(idY);
  REQUIRE(builtY.solved);
  REQUIRE(builtY.solved->nodes[0].z.has_value());
  CHECK_THAT(builtY.solved->nodes[0].z->y, WithinAbs(0.0, 1e-6));

  // Refusals: swivel_deg > 90 without about; invalid about axis; negative.
  Route bad = h;
  bad.nodes[0].swivelDeg = 120.0;
  CHECK(ui::AddRoute(r.state, bad, &why) == 0);
  CHECK_THAT(why, ContainsSubstring("above 90 degrees needs"));

  bad.nodes[0].about = "z";
  CHECK(ui::AddRoute(r.state, bad, &why) == 0);
  CHECK_THAT(why, ContainsSubstring("about"));

  bad.nodes[0].about.clear();
  bad.nodes[0].swivelDeg = -5.0;
  CHECK(ui::AddRoute(r.state, bad, &why) == 0);
  CHECK_THAT(why, ContainsSubstring("swivel_deg"));
}

TEST_CASE(
    "Route spans, swivel and mirror goldens match expect files and round-trip",
    "[route][golden]") {
  namespace fs = std::filesystem;
  const fs::path dir =
      fs::path(TestSourceDir()) / "tests" / "golden" / "assembly";
  for (const char* name : {"v279-route-spans", "v279-route-swivel",
                           "v288-route-mirror", "v293-route-bundle"}) {
    DYNAMIC_SECTION(name) {
      const fs::path golden = dir / (std::string(name) + ".json");
      fs::path expectPath = golden;
      expectPath.replace_extension(".expect.json");
      REQUIRE(fs::exists(golden));
      REQUIRE(fs::exists(expectPath));
      json expect;
      std::ifstream(expectPath) >> expect;

      auto loaded = DocumentIO::LoadAssembly(golden.string());
      REQUIRE(loaded.has_value());
      REQUIRE(*loaded != nullptr);
      REQUIRE((*loaded)->GetRoutes().size() ==
              expect.at("routes").get<size_t>());
      const Route& rt = (*loaded)->GetRoutes()[0];
      if (expect.contains("spans")) {
        REQUIRE(rt.spans.size() == expect.at("spans").size());
        for (size_t i = 0; i < expect.at("spans").size(); i++) {
          const json& es = expect.at("spans").at(i);
          CHECK(rt.spans[i].from == es.at("from").get<uint64_t>());
          CHECK(rt.spans[i].to == es.at("to").get<uint64_t>());
          if (es.contains("slack_pct"))
            CHECK_THAT(*rt.spans[i].slackPct,
                       WithinAbs(es.at("slack_pct").get<double>(), 1e-9));
          if (es.contains("length_mm"))
            CHECK_THAT(*rt.spans[i].lengthMm,
                       WithinAbs(es.at("length_mm").get<double>(), 1e-9));
        }
      }
      if (expect.contains("swivels")) {
        for (const json& sw : expect.at("swivels")) {
          const RouteNode* nd = rt.FindNode(sw.at("node").get<uint64_t>());
          REQUIRE(nd != nullptr);
          CHECK_THAT(nd->swivelDeg,
                     WithinAbs(sw.at("swivel_deg").get<double>(), 1e-9));
          if (sw.contains("about"))
            CHECK(nd->about == sw.at("about").get<std::string>());
        }
      }
      if (expect.contains("mirrors")) {
        for (const json& em : expect.at("mirrors")) {
          const Route* m =
              (*loaded)->FindRouteById(em.at("route").get<uint64_t>());
          REQUIRE(m != nullptr);
          REQUIRE(m->mirrorOf);
          CHECK(m->mirrorOf->route == em.at("of").get<uint64_t>());
          CHECK(m->mirrorOf->normal.x == em.at("normal")[0].get<double>());
        }
      }
      for (const char* key : {"priorities", "bundles"})
        if (expect.contains(key))
          for (const json& e : expect.at(key)) {
            const Route* x =
                (*loaded)->FindRouteById(e.at("route").get<uint64_t>());
            REQUIRE(x != nullptr);
            if (e.contains("priority"))
              CHECK(x->priority == e.at("priority").get<int>());
            if (e.contains("bundled_with"))
              CHECK(x->bundledWith ==
                    e.at("bundled_with").get<std::vector<uint64_t>>());
          }
      // Round-trip Route through RouteToJson / RouteFromJson.
      for (const Route& each : (*loaded)->GetRoutes()) {
        const json rj = DocumentIO::RouteToJson(each);
        CHECK(DocumentIO::RouteToJson(DocumentIO::RouteFromJson(rj)) == rj);
      }
    }
  }
}
