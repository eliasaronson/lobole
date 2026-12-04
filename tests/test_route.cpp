// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Routes, R1 (docs/assemblies/routing.md): a rigid line between parts of an
// assembly follows them, says which stop it lost, writes a part of its own
// that takes no mate and asks for no second solve, does no work when
// nothing it reads moved, and checks its bend, its fit and its clips.

#include "core/AssemblySolve.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/Occurrence.h"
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
