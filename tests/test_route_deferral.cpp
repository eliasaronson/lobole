// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Routes wait for heavy feature builds (docs/assemblies/routing.md
// #solving-off-the-frame): a route solve asked while a part the routes read
// still builds a heavy feature off the frame solves nothing -- the bodies
// are about to change -- and is solved once the builds land, for whichever
// assembly asked: the one in front, one behind it, or with a part's tab in
// front. A part they read is one a stop sits on, or one tied to it by a
// mate chain or an attachment; a build of any other part holds nothing.

#include "core/Command.h"
#include "core/Document.h"
#include "core/HeavyBuild.h"
#include "core/Measure.h"
#include "core/Occurrence.h"
#include "core/features/BooleanFeature.h"
#include "core/features/DeleteFaceFeature.h"
#include "core/features/FrameFeature.h"
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/DocumentSlots.h"
#include "ui/FeatureBuildJob.h"
#include "ui/RouteActions.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <limits>
#include <memory>
#include <optional>
#include <string>

using Catch::Matchers::WithinAbs;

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

// Every Delete Face builds off the frame (as LOBOLE_TEST_HEAVY_FORCE).
struct Forced {
  Forced() {
    heavy::SetTestOptions({true, 0});
    heavy::ForgetAll();
  }
  ~Forced() {
    heavy::SetTestOptions({});
    heavy::ForgetAll();
  }
};

// A project: a fitting and a block, each with a port; assembly "Car"
// placing them with a hose between; and a part "Heavy", placed in Car apart
// from the hose's parts, with a port and a block whose bore a Delete Face
// fills (built off the frame when asked).
struct Project {
  ui::AppState state;
  uint64_t fitting = 0, block = 0, heavyPart = 0;
  uint64_t occA = 0, occB = 0, occH = 0, route = 0;
  uint64_t carSlot = 0;
  size_t fittingIndex = 0;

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
    ui::AddPart(state, "Heavy");
    heavyPart = state.parts.at(2).id;
    Document& h = *state.document;
    AddPort(h, "Port", {0, 0, 1});
    h.AddFeature(
        std::make_unique<BoxFeature>("Block", glm::dvec3(0.0), 40, 30, 20));
    const uint64_t blk = h.GetFeature(h.FeatureCount() - 1)->GetId();
    h.AddFeature(std::make_unique<CylinderFeature>(
        "Bore", glm::dvec3(20, 15, -1), glm::dvec3(0, 0, 1), 5.0, 22.0));
    const uint64_t tool = h.GetFeature(h.FeatureCount() - 1)->GetId();
    h.AddFeature(
        std::make_unique<BooleanFeature>("Op", blk, tool, BooleanOp::Subtract));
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
    ob.fixed = true;
    ob.position = {300, 100, 0};
    occB = a.AddOccurrence(ob);
    Occurrence oh;
    oh.name = "Heavy";
    oh.partId = heavyPart;
    oh.fixed = true;
    oh.position = {100, -200, 0};
    occH = a.AddOccurrence(oh);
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
  Document& Heavy() { return *ui::PartDocById(state, heavyPart); }
  AssemblyDocument& Car() { return *ui::AssemblyDocById(state, carSlot); }
  double Length() {
    const Route* r = Car().FindRouteById(route);
    REQUIRE(r != nullptr);
    REQUIRE(r->solved);
    return r->solved->lengthMm;
  }

  // Starts the heavy build: the Delete Face filling the bore, pending.
  void StartBuild() {
    Document& h = Heavy();
    h.SetBuildsOffFrame(true);
    const Body* body = nullptr;
    for (const Body& b : h.GetBodies())
      body = &b;
    REQUIRE(body != nullptr);
    std::string face;
    double best = std::numeric_limits<double>::infinity();
    for (const auto& [idx, name] : body->elementMap.names)
      if (const auto d = Measure::DistanceToElementAt(*body, true, idx,
                                                      {25, 15, 10}, 1e-3);
          d && *d < best) {
        best = *d;
        face = name;
      }
    h.AddFeature(std::make_unique<DeleteFaceFeature>(
        "Fill", body->createdBy,
        std::vector<ElementRef>{ElementRef{body->createdBy, face}}));
    REQUIRE(h.PendingBuild() != nullptr);
    REQUIRE(ui::AnyFeatureBuildPending(state));
  }
  // Lands it, as the `feature` job's worker and its poll would.
  void LandBuild() {
    Document& h = Heavy();
    std::shared_ptr<heavy::Request> req = h.PendingBuildShared();
    REQUIRE(req != nullptr);
    heavy::Detach(*req);
    const std::optional<heavy::Result> built =
        heavy::Run(*req, nullptr, nullptr);
    REQUIRE(built.has_value());
    h.AdoptBuilt(*built);
    REQUIRE(h.Regenerate());
    REQUIRE_FALSE(ui::AnyFeatureBuildPending(state));
  }
  // A fastened mate between two occurrences of Car, at their origins (never
  // solved here: what counts is that it ties them).
  void Tie(uint64_t a, uint64_t b) {
    Mate m;
    m.type = MateType::Fastened;
    m.a.occurrenceId = a;
    m.a.anchor.origin = true;
    m.b.occurrenceId = b;
    m.b.anchor.origin = true;
    Car().AddMate(m);
  }
  // Moves the block in Car (not through a solve: the test asks for the
  // route sync itself).
  void MoveBlock(glm::dvec3 to) {
    Car().FindById(occB)->position = to;
    Car().BumpVersion();
  }
};

} // namespace

TEST_CASE("A route solve asked while a heavy feature builds waits for it, "
          "for the assembly in front",
          "[route]") {
  const Forced forced;
  Project p;
  const double before = p.Length();
  p.Tie(p.occH, p.occB); // the block is mated to the part that builds
  p.StartBuild();
  p.MoveBlock({300, 160, 0});
  const ui::RouteSyncReport rep = ui::SyncRoutes(p.state, p.Car(), p.carSlot);
  CHECK(rep.deferred);
  CHECK(ui::RouteSolvesDeferred(p.state));
  CHECK(p.Length() == before); // nothing solved against half-built parts
  // a request reading the routes waits (RemoteUiActions' gate)
  CHECK(ui::ReadsRoutes("list_routes"));
  CHECK(ui::ReadsRoutes("set_route"));
  CHECK_FALSE(ui::ReadsRoutes("ping"));
  CHECK_FALSE(ui::ReadsRoutes("cancel_background_job"));
  // Polled while it builds: still waiting.
  ui::PollDeferredRouteSolves(p.state);
  CHECK(ui::RouteSolvesDeferred(p.state));
  p.LandBuild();
  ui::PollDeferredRouteSolves(p.state);
  CHECK_FALSE(ui::RouteSolvesDeferred(p.state));
  ui::LandRouteSolves(p.state); // the off-frame job the poll started
  CHECK(p.Length() > before + 10.0);
}

TEST_CASE("A deferred route solve lands for an assembly that is not in "
          "front, and with a part's tab in front",
          "[route]") {
  const Forced forced;
  Project p;
  const double before = p.Length();
  // Another assembly in front, then a part's tab: Car is behind both.
  ui::AddAssembly(p.state, "Other");
  REQUIRE(p.state.assembly.get() != &p.Car());
  p.Tie(p.occH, p.occB);
  p.StartBuild();
  p.MoveBlock({300, 160, 0});
  CHECK(ui::SyncRoutes(p.state, p.Car(), p.carSlot).deferred);
  SECTION("another assembly in front") {}
  SECTION("a part's tab in front") {
    ui::SetActivePart(p.state, 0); // the fitting's tab
    REQUIRE(p.state.assembly == nullptr);
  }
  p.LandBuild();
  ui::PollDeferredRouteSolves(p.state);
  CHECK_FALSE(ui::RouteSolvesDeferred(p.state));
  CHECK(p.Length() > before + 10.0);
}

TEST_CASE("A heavy build of a part no route reads holds no route", "[route]") {
  const Forced forced;
  Project p;
  const double before = p.Length();
  // Heavy is placed in Car, but no stop sits on it and nothing ties it to
  // the parts the hose's stops sit on.
  CHECK_FALSE(ui::RouteInputParts(p.state, p.Car()).contains(p.heavyPart));
  p.StartBuild();
  CHECK_FALSE(ui::RouteInputsBuilding(p.state, p.Car()));
  CHECK_FALSE(ui::RoutesPending(p.state, p.carSlot));
  CHECK_FALSE(ui::AnyRoutesPending(p.state));
  p.MoveBlock({300, 160, 0});
  const ui::RouteSyncReport rep = ui::SyncRoutes(p.state, p.Car(), p.carSlot);
  CHECK_FALSE(rep.deferred);
  CHECK_FALSE(ui::RouteSolvesDeferred(p.state));
  ui::LandRouteSolves(p.state);
  CHECK(p.Length() > before + 10.0); // solved at once, the build running
  CHECK(p.Heavy().PendingBuild() != nullptr);
}

TEST_CASE("A heavy build of a part a route's stop sits on, or of one tied "
          "to it by mates or an attachment, holds the routes",
          "[route]") {
  const Forced forced;
  Project p;
  SECTION("a stop on the part") {
    p.Car().FindRouteById(p.route)->nodes[1] =
        Stop(2, p.occH, p.FrameOf(p.heavyPart));
  }
  SECTION("a mate chain to the part a stop sits on") {
    Occurrence spacer;
    spacer.name = "Spacer";
    spacer.partId = p.fitting;
    spacer.position = {200, -100, 0};
    const uint64_t mid = p.Car().AddOccurrence(spacer);
    p.Tie(p.occH, mid);
    p.Tie(mid, p.occB);
  }
  SECTION("the part a stop sits on rides on it") {
    p.Car().FindById(p.occB)->attachedTo = p.occH;
  }
  CHECK(ui::RouteInputParts(p.state, p.Car()).contains(p.heavyPart));
  CHECK_FALSE(ui::RoutesPending(p.state, p.carSlot)); // nothing builds yet
  p.StartBuild();
  CHECK(ui::RouteInputsBuilding(p.state, p.Car()));
  CHECK(ui::RoutesPending(p.state, p.carSlot)); // before any sync asks
  CHECK(ui::AnyRoutesPending(p.state));
  p.Car().BumpVersion();
  CHECK(ui::SyncRoutes(p.state, p.Car(), p.carSlot).deferred);
  CHECK(ui::RouteSolveDeferred(p.state, p.carSlot));
  p.LandBuild();
  ui::PollDeferredRouteSolves(p.state);
  ui::LandRouteSolves(p.state);
  CHECK_FALSE(ui::RoutesPending(p.state, p.carSlot));
  CHECK_FALSE(ui::AnyRoutesPending(p.state));
  const Route* r = p.Car().FindRouteById(p.route);
  REQUIRE(r != nullptr);
  CHECK(r->solved != nullptr);
}

TEST_CASE("A route keeping a clearance reads every part its assembly places",
          "[route]") {
  Project p;
  p.Car().FindRouteById(p.route)->clearanceMm = 2.0;
  CHECK(ui::RouteInputParts(p.state, p.Car()).contains(p.heavyPart));
}
