// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Routes at a display pose
// (docs/assemblies/README.md#routes-at-a-display-pose): a hose whose end a pose
// moves is drawn with that end on its stop -- carried by its nodes, or solved
// at the pose off the frame -- while the document, its route and the route's
// run stay as they were; and a solve asked for a pose another has replaced is
// never drawn.

#include "cad/CADMeshConverter.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/Occurrence.h"
#include "core/features/FrameFeature.h"
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/DisplayPose.h"
#include "ui/DocumentSlots.h"
#include "ui/RouteActions.h"
#include "ui/RouteLive.h"
#include "ui/Shutter.h"

#include <catch2/catch_test_macros.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <thread>

namespace {

void AddPort(Document& d, const std::string& name, glm::dvec3 z) {
  auto f = std::make_unique<FrameFeature>(name, FrameKind::Explicit);
  f->zAxis = z;
  f->xAxis = std::abs(z.z) < 0.9 ? glm::dvec3(0, 0, 1) : glm::dvec3(1, 0, 0);
  f->route = FrameRoute{ExprValue{12.0}, std::nullopt, std::nullopt};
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

bool Until(const std::function<bool()>& done) {
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(60);
  while (!done()) {
    if (std::chrono::steady_clock::now() > end)
      return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  return true;
}

// A fitting fixed at the origin and a block, placed and mated to nothing
// (so a display pose may place it), with a hose between their ports.
struct Project {
  ui::AppState state;
  uint64_t fitting = 0, block = 0, occA = 0, occB = 0, route = 0;
  uint64_t carSlot = 0;

  Project() {
    state.document = std::make_unique<Document>();
    state.commands = std::make_unique<CommandStack>();
    ui::EnsureParts(state);
    state.parts.at(0).name = "Fitting";
    AddPort(*state.document, "Outlet", {1, 0, 0});
    fitting = state.parts.at(0).id;
    ui::AddPart(state, "Block");
    AddPort(*state.document, "Inlet", {-1, 0, 0});
    block = state.parts.at(1).id;
    carSlot = state.parts.at(ui::AddAssembly(state, "Car")).id;
    AssemblyDocument& a = *state.assembly;
    Occurrence oa;
    oa.name = "Fitting";
    oa.partId = fitting;
    oa.fixed = true;
    occA = a.AddOccurrence(oa);
    Occurrence ob;
    ob.name = "Block";
    ob.partId = block;
    ob.position = {300, 100, 0};
    occB = a.AddOccurrence(ob);
    ui::SolveActiveAssembly(state);
    Route r;
    r.name = "Hose";
    r.kind = RouteKind::Hose;
    r.section.odMm = 6.0;
    r.section.wallMm = 1.0;
    r.section.minBendRadiusMm = 30.0;
    r.slackPct = 5.0;
    r.nodes = {Stop(1, occA, FrameOf(fitting)), Stop(2, occB, FrameOf(block))};
    std::string why;
    route = ui::AddRoute(state, r, &why);
    INFO(why);
    REQUIRE(route != 0);
  }
  uint64_t FrameOf(uint64_t partSlot) {
    return ui::PartDocById(state, partSlot)->GetFeature(0)->GetId();
  }
  AssemblyDocument& Car() { return *state.assembly; }
  const Route& Hose() {
    const Route* r = Car().FindRouteById(route);
    REQUIRE(r != nullptr);
    return *r;
  }
  // The block placed at `at`, the routes drawn `how`.
  ui::DisplayPoseOutcome Pose(glm::dvec3 at, ui::PoseRoutes how) {
    ui::DisplayPoseRequest req;
    req.places.push_back({{occB}, at, std::nullopt});
    req.routes = how;
    return ui::SetDisplayPose(state, req);
  }
  const ui::DrawnRoute& Drawn() {
    REQUIRE(state.displayPoseRoutes);
    REQUIRE(state.displayPoseRoutes->byLeaf.size() == 1);
    return state.displayPoseRoutes->byLeaf.begin()->second;
  }
  // The route part's tessellation, as the renderer would have it.
  std::shared_ptr<ui::BodyTessellation> Base() {
    const Document* part = ui::PartDocById(state, Hose().partId);
    REQUIRE(part != nullptr);
    REQUIRE(!part->GetBodies().empty());
    CADShape::Mesh m = part->GetBodies()[0].shape.GenerateMesh();
    auto t = std::make_shared<ui::BodyTessellation>();
    t->vertices = CADMeshConverter::ConvertCADMeshToVertices(m);
    t->indices = m.indices;
    t->triangleFaces = m.triangleFaces;
    REQUIRE(!t->vertices.empty());
    return t;
  }
};

// Every vertex of the tube's end at `was` stands as far from `now` once
// drawn as it stood from `was`: the end sits on its stop.
void EndOnStop(Project& p, glm::dvec3 was, glm::dvec3 now) {
  const auto base = p.Base();
  const auto moved =
      ui::DisplayPoseRouteBody(p.state, p.Hose().occurrenceId, {}, 0, base);
  REQUIRE(moved);
  REQUIRE(moved->vertices.size() == base->vertices.size());
  size_t ends = 0;
  for (size_t i = 0; i < base->vertices.size(); i++) {
    const double d = glm::length(glm::dvec3(base->vertices[i].position) - was);
    if (d > 3.01)
      continue;
    ends++;
    CHECK(std::abs(glm::length(glm::dvec3(moved->vertices[i].position) - now) -
                   d) < 1e-3);
  }
  CHECK(ends > 4);
}

} // namespace

TEST_CASE("A display pose draws a route's moved end on its stop",
          "[route][display_pose]") {
  Project p;
  const uint64_t version = p.Car().Version();
  const auto run = p.Hose().solved;
  const bool undo = !p.state.assemblyHistory.undo.empty();
  const glm::dvec3 was{300, 100, 0}, now{300, 160, 40};

  SECTION("kept: the last run, its gap said") {
    const auto out = p.Pose(now, ui::PoseRoutes::Kept);
    REQUIRE(out.staleRoutes.size() == 1);
    CHECK(out.staleRoutes[0].drawn == "kept");
    CHECK(std::abs(out.staleRoutes[0].endGapMm - glm::length(now - was)) <
          1e-6);
    CHECK(ui::DisplayPoseRouteBody(p.state, p.Hose().occurrenceId, {}, 0,
                                   p.Base()) == nullptr);
  }
  SECTION("carried: its ends on their stops") {
    const auto out = p.Pose(now, ui::PoseRoutes::Carried);
    REQUIRE(out.staleRoutes.size() == 1);
    CHECK(out.staleRoutes[0].drawn == "carried");
    CHECK(!out.staleRoutes[0].solving);
    CHECK(out.staleRoutes[0].endGapMm < 1e-6);
    EndOnStop(p, was, now);
  }
  SECTION("solved: the run at the pose, swapped in when it lands") {
    const auto out = p.Pose(now, ui::PoseRoutes::Solving);
    REQUIRE(out.staleRoutes.size() == 1);
    CHECK(out.staleRoutes[0].solving);
    REQUIRE(Until([&] {
      (void)ui::LandDisplayPoseRoutes(p.state);
      return !ui::DisplayPoseRoutesSolving(p.state);
    }));
    CHECK(p.Drawn().drawn == "solved");
    CHECK(p.Drawn().endGapMm < 1e-6);
    EndOnStop(p, was, now);
  }
  // Nothing of the document moved.
  CHECK(p.Car().Version() == version);
  CHECK(p.Hose().solved == run);
  CHECK(!p.state.assemblyHistory.undo.empty() == undo);
  CHECK(p.Car().FindById(p.occB)->position == was);
  ui::ClearDisplayPose(p.state);
  CHECK(p.state.displayPoseRoutes->byLeaf.empty());
}

TEST_CASE("A route solve overtaken by another display pose is dropped",
          "[route][display_pose]") {
  Project p;
  // Each solve held at the worker until let go, in the order asked.
  std::atomic<int> entered{0}, released{0};
  p.state.displayPoseRoutes = std::make_shared<ui::DisplayPoseRoutes>();
  p.state.displayPoseRoutes->solver = std::make_shared<ui::RouteLiveSolver>();
  p.state.displayPoseRoutes->solver->SetBeforeSolve([&](std::stop_token stop) {
    const int me = entered++;
    while (released.load() <= me && !stop.stop_requested())
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
  });
  const glm::dvec3 a{300, 160, 40}, b{260, 40, -30};
  (void)p.Pose(a, ui::PoseRoutes::Solving);
  REQUIRE(Until([&] { return entered.load() == 1; }));
  (void)p.Pose(b, ui::PoseRoutes::Solving); // replaces it, A's in flight
  released = 1;                             // A's run finishes...
  REQUIRE(Until([&] { return entered.load() == 2; }));
  (void)ui::LandDisplayPoseRoutes(p.state);
  // ...and is not drawn: B's is still coming, the run carried meanwhile.
  CHECK(p.Drawn().drawn == "carried");
  CHECK(p.Drawn().solving);
  released = 2;
  REQUIRE(Until([&] {
    (void)ui::LandDisplayPoseRoutes(p.state);
    return !ui::DisplayPoseRoutesSolving(p.state);
  }));
  const ui::DrawnRoute& d = p.Drawn();
  CHECK(d.drawn == "solved");
  CHECK(d.endGapMm < 1e-6);
  // Its far end is where B put the block, not where A did.
  REQUIRE(!d.carry.lines.empty());
  const glm::dvec3 end = d.carry.lines[0].to.back();
  CHECK(glm::length(end - b) < 1e-6);
  CHECK(glm::length(end - a) > 50.0);
}

// A pose that repeats the values the pose shown solved
// (docs/assemblies/README.md#a-pose-that-repeats-a-solve) takes that solve
// and draws the routes as that pose drew them: the same moved tessellation,
// not one carried again.
TEST_CASE("A display pose that repeats a solve keeps its routes as drawn",
          "[route][display_pose]") {
  Project p;
  // The block on a slide along the fitting's outlet: a value to pose.
  Mate m;
  m.name = "slide";
  m.type = MateType::Slider;
  m.a.occurrenceId = p.occA;
  m.a.anchor.frameId = p.FrameOf(p.fitting);
  m.b.occurrenceId = p.occB;
  m.b.anchor.frameId = p.FrameOf(p.block);
  m.offsetRange = MateRange{-400.0, 400.0};
  const uint64_t slide = p.Car().AddMate(m);
  ui::SolveActiveAssembly(p.state);
  const auto pose = [&](double mm) {
    ui::DisplayPoseRequest req;
    req.mates.push_back({{}, slide, MateDof::Offset, mm});
    return ui::SetDisplayPose(p.state, req);
  };
  const ui::DisplayPoseOutcome first =
      pose(p.Car().FindMateById(slide)->offset + 60.0);
  REQUIRE(first.solved.size() == 1);
  CHECK_FALSE(first.solved[0].reused);
  REQUIRE(first.staleRoutes.size() == 1);
  const auto base = p.Base();
  const auto moved =
      ui::DisplayPoseRouteBody(p.state, p.Hose().occurrenceId, {}, 0, base);
  REQUIRE(moved != nullptr);
  const ui::DisplayPoseOutcome again =
      pose(p.Car().FindMateById(slide)->offset + 60.0);
  REQUIRE(again.solved.size() == 1);
  CHECK(again.solved[0].reused);
  REQUIRE(again.staleRoutes.size() == 1);
  CHECK(again.staleRoutes[0].drawn == first.staleRoutes[0].drawn);
  CHECK(ui::DisplayPoseRouteBody(p.state, p.Hose().occurrenceId, {}, 0, base) ==
        moved);
  // Another value: carried anew.
  const ui::DisplayPoseOutcome other =
      pose(p.Car().FindMateById(slide)->offset + 20.0);
  CHECK_FALSE(other.solved[0].reused);
  CHECK(ui::DisplayPoseRouteBody(p.state, p.Hose().occurrenceId, {}, 0, base) !=
        moved);
}

// A blurred still prepares every sub-frame's pose before it draws one
// (docs/rendering/still-render.md#motion-blur): preparing shows nothing, and a
// prepared pose is shown later as if it had just been asked for.
TEST_CASE("A display pose is prepared without being shown",
          "[route][display_pose]") {
  Project p;
  const uint64_t version = p.Car().Version();
  const glm::dvec3 a{300, 160, 40}, b{260, 40, -30};
  (void)p.Pose(a, ui::PoseRoutes::Carried);
  const auto shown = p.state.displayPose;
  ui::DisplayPoseRequest req;
  req.places.push_back({{p.occB}, b, std::nullopt});
  const auto ready = ui::PrepareDisplayPose(p.state, req);
  CHECK(p.state.displayPose == shown);
  EndOnStop(p, {300, 100, 0}, a);
  // A refusal leaves the pose shown too.
  req.places[0].path = {9999};
  CHECK_THROWS(ui::PrepareDisplayPose(p.state, req));
  CHECK(p.state.displayPose == shown);

  (void)ui::ShowDisplayPose(p.state, ready);
  EndOnStop(p, {300, 100, 0}, b);
  // And the first again, the same object.
  (void)ui::ShowDisplayPose(p.state, shown);
  CHECK(p.state.displayPose == shown);
  EndOnStop(p, {300, 100, 0}, a);
  CHECK(p.Car().Version() == version);
}

// However a blurred still ends: a sub-frame whose pose cannot be shown, the
// first or a later one, leaves the pose shown before it drawn as it was.
TEST_CASE("A shutter that fails part way puts the pose before it back",
          "[route][display_pose]") {
  Project p;
  const uint64_t version = p.Car().Version();
  const glm::dvec3 a{300, 160, 40}, b{260, 40, -30};
  (void)p.Pose(a, ui::PoseRoutes::Carried);
  const auto shown = p.state.displayPose;
  ui::DisplayPoseRequest req;
  req.places.push_back({{p.occB}, b, std::nullopt});
  req.routes = ui::PoseRoutes::Carried;
  const auto good = ui::PrepareDisplayPose(p.state, req);
  auto other = std::make_shared<ui::DisplayPose>(*good);
  other->assembly++; // another assembly's: refused as it is shown
  for (const size_t fails : {size_t{0}, size_t{1}}) {
    INFO("sub-frame " << fails << " fails");
    std::vector<ui::SubFrame> frames(2);
    frames[0].pose = frames[1].pose = good;
    frames[fails].pose = other;
    {
      ui::Shutter shutter(p.state, frames);
      for (size_t i = 0; i < fails; i++)
        shutter.Place(i);
      if (fails > 0)
        CHECK(p.state.displayPose == good);
      CHECK_THROWS(shutter.Place(fails));
      CHECK(shutter.Shown().size() == fails);
    }
    CHECK(p.state.displayPose == shown);
    EndOnStop(p, {300, 100, 0}, a);
  }
  CHECK(p.Car().Version() == version);
}
