// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// A route's saved solution (docs/assemblies/routing.md#a-saved-solution):
// a project reopened with nothing changed builds no route, one whose end
// moved on disk builds that route and no other, and a solution file reads
// back to the run it was written from, bit for bit.

#include "core/Command.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/Occurrence.h"
#include "core/RouteAsked.h"
#include "core/RouteField.h"
#include "core/RouteSolve.h"
#include "core/features/CurveFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/PipeFeature.h"
#include "core/io/SerializationInternal.h"
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/BackgroundJobs.h"
#include "ui/DocumentSlots.h"
#include "ui/ProjectActions.h"
#include "ui/RouteActions.h"

#include <catch2/catch_test_macros.hpp>
#include <nlohmann/json.hpp>

#include <filesystem>
#include <fstream>
#include <string>

namespace fs = std::filesystem;
using nlohmann::json;

namespace {

void AddPort(Document& d, const std::string& name, glm::dvec3 z, double bore) {
  auto f = std::make_unique<FrameFeature>(name, FrameKind::Explicit);
  f->zAxis = z;
  f->xAxis = std::abs(z.z) < 0.9 ? glm::dvec3(0, 0, 1) : glm::dvec3(1, 0, 0);
  f->route = FrameRoute{ExprValue{bore}, std::nullopt, std::nullopt};
  d.AddFeature(std::move(f));
}

RouteNode Stop(uint64_t id, uint64_t occ, const std::string& name) {
  RouteNode n;
  n.id = id;
  n.name = name;
  n.kind = RouteNodeKind::Stop;
  n.at.occurrenceId = occ;
  n.at.anchor.frameId = 1;
  return n;
}

Route Hose(const std::string& name, uint64_t from, uint64_t to,
           std::optional<double> clearance) {
  Route h;
  h.name = name;
  h.kind = RouteKind::Hose;
  h.section.odMm = 5.0;
  h.section.wallMm = 1.0;
  h.section.minBendRadiusMm = 30.0;
  h.section.kgPerM = 0.25; // its pipe weighs its length
  h.slackPct = 5.0;
  h.clearanceMm = clearance;
  h.nodes = {Stop(1, from, "Outlet"), Stop(2, to, "Inlet")};
  return h;
}

// Two hoses, each Outlet -> Inlet, one keeping 5 mm clear of a post beside
// it; saved as a project at `path`. Returns the occurrence the second
// hose's Inlet is on.
uint64_t SaveRig(const fs::path& path) {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  state.parts.at(0).name = "Fitting";
  AddPort(*state.document, "Outlet", {1, 0, 0}, 6.0);
  const uint64_t fitting = state.parts.at(0).id;
  ui::AddPart(state, "Block");
  AddPort(*state.document, "Inlet", {-1, 0, 0}, 4.0);
  const uint64_t block = state.parts.at(1).id;
  ui::AddPart(state, "Post");
  state.document->AddFeature(std::make_unique<BoxFeature>(
      "Post", glm::dvec3(0, 0, 0), 20.0, 20.0, 20.0));
  state.document->Regenerate();
  const uint64_t post = state.parts.at(2).id;
  ui::AddAssembly(state, "Car");
  AssemblyDocument& a = *state.assembly;
  const auto place = [&](const char* name, uint64_t part, glm::dvec3 at) {
    Occurrence o;
    o.name = name;
    o.partId = part;
    o.fixed = true;
    o.position = at;
    return a.AddOccurrence(o);
  };
  const uint64_t a1 = place("Fitting 1", fitting, {0, 0, 0});
  const uint64_t b1 = place("Block 1", block, {300, 100, 0});
  const uint64_t a2 = place("Fitting 2", fitting, {0, 0, 500});
  const uint64_t b2 = place("Block 2", block, {300, 100, 500});
  place("Post", post, {140, 150, -10});
  ui::SolveActiveAssembly(state);
  std::string why;
  REQUIRE(ui::AddRoute(state, Hose("Clear", a1, b1, 5.0), &why) != 0);
  INFO(why);
  REQUIRE(ui::AddRoute(state, Hose("Plain", a2, b2, std::nullopt), &why) != 0);
  for (const Route& r : a.GetRoutes()) {
    REQUIRE(r.solved);
    REQUIRE(r.error.empty());
  }
  fs::remove_all(path);
  REQUIRE(ui::SaveProject(state, path.string(), &why));
  INFO(why);
  return b2;
}

// Opens `path` with the assembly in front, as an app just started would (no
// run kept from before); route::BuildCount's rise.
uint64_t OpenAndCount(ui::AppState& state, const fs::path& path) {
  route::RunStore::Shared().Clear();
  const uint64_t before = route::BuildCount();
  std::string why;
  REQUIRE(ui::OpenProject(state, path.string(), &why));
  INFO(why);
  for (size_t i = 0; i < state.parts.size(); i++)
    if (state.parts[i].kind == ui::DocKind::Assembly)
      ui::SetActivePart(state, i);
  REQUIRE(state.assembly);
  ui::SolveActiveAssembly(state);
  return route::BuildCount() - before;
}

json RunOf(const Route& r) {
  REQUIRE(r.solved);
  json j = RouteSolutionToJson(*r.solved, r.solvedKey, r.solvedFieldKey);
  j.erase("bin_bytes");
  return j;
}

} // namespace

TEST_CASE("A project reopened with nothing changed solves no route, and one "
          "whose end moved solves that route alone",
          "[route]") {
  const fs::path path = fs::temp_directory_path() / "route_saved_rig.lob";
  const uint64_t blockOcc = SaveRig(path);

  // Each route keeps its run beside it.
  size_t solutions = 0;
  for (const auto& e : fs::recursive_directory_iterator(path))
    if (e.path().filename().string().ends_with(".solution.json"))
      solutions++;
  CHECK(solutions == 2);

  json saved;
  {
    ui::AppState state;
    CHECK(OpenAndCount(state, path) == 0);
    for (const Route& r : state.assembly->GetRoutes()) {
      INFO(r.name);
      CHECK(r.error.empty());
      REQUIRE(r.solved);
      saved[r.name] = RunOf(r);
    }
    // The clearance route's field key reads the same bodies in a new
    // document as in the one that saved it: its key is the parts' content,
    // not which document instance holds them.
    CHECK(saved["Clear"]["field_key"] != inputhash::Hex(0));
  }
  {
    // Again: a second open (new documents, new instance ids) still builds
    // nothing, and its runs are the first open's, bit for bit.
    ui::AppState state;
    CHECK(OpenAndCount(state, path) == 0);
    for (const Route& r : state.assembly->GetRoutes())
      CHECK(RunOf(r) == saved[r.name]);
  }

  // Block 2 moved on disk, under the saved solution: the plain hose, whose
  // Inlet it carries, is solved again; the clear one is not.
  bool moved = false;
  for (const auto& e : fs::recursive_directory_iterator(path)) {
    const std::string name = e.path().filename().string();
    if (e.path().parent_path().filename() != "occurrences" ||
        !name.starts_with(std::to_string(blockOcc) + "-"))
      continue;
    json o;
    std::ifstream(e.path()) >> o;
    o["transform"]["position"] = {300.0, 140.0, 500.0};
    std::ofstream(e.path()) << o.dump(2) << "\n";
    moved = true;
  }
  REQUIRE(moved);
  {
    ui::AppState state;
    CHECK(OpenAndCount(state, path) == 1);
    const Route* plain = nullptr;
    for (const Route& r : state.assembly->GetRoutes())
      if (r.name == "Plain")
        plain = &r;
    REQUIRE(plain != nullptr);
    REQUIRE(plain->solved);
    // the run moved with it
    CHECK(RunOf(*plain)["key"] != saved["Plain"]["key"]);
    CHECK(plain->solved->nodes.back().at.y > 130.0);
  }
  fs::remove_all(path);
}

TEST_CASE("A datum added to a part a route keeps clear of solves no route; "
          "a body added solves it",
          "[route]") {
  // A body in a route's field is keyed by its part's history; a datum (a
  // Frame: a fitting's port, a marker) changes no body, so it is not part of
  // that key. Keyed by the tip, a Frame added to a part solved every route
  // near it again.
  const fs::path path = fs::temp_directory_path() / "route_datum_rig.lob";
  (void)SaveRig(path);
  ui::AppState state;
  REQUIRE(OpenAndCount(state, path) == 0);
  Document* post = nullptr;
  for (size_t i = 0; i < state.parts.size(); i++)
    if (state.parts[i].name == "Post")
      post = ui::SlotDoc(state, i);
  REQUIRE(post != nullptr);
  const auto solveCount = [&] {
    const uint64_t before = route::BuildCount();
    state.assembly->BumpVersion();
    ui::SolveActiveAssembly(state);
    return route::BuildCount() - before;
  };
  AddPort(*post, "Marker", {0, 0, 1}, 3.0);
  post->Regenerate();
  CHECK(solveCount() == 0);
  for (const Route& r : state.assembly->GetRoutes())
    CHECK(r.error.empty());
  // a body is: the route keeping clear of the post is solved again
  post->AddFeature(
      std::make_unique<BoxFeature>("Lug", glm::dvec3(0, 20, 0), 5.0, 5.0, 5.0));
  post->Regenerate();
  CHECK(solveCount() == 1);
  fs::remove_all(path);
}

TEST_CASE("A route's saved solution reads back bit for bit; a torn or "
          "foreign one is dropped and the route builds",
          "[route]") {
  const fs::path path = fs::temp_directory_path() / "route_saved_torn.lob";
  SaveRig(path);
  json first;
  {
    ui::AppState state;
    REQUIRE(OpenAndCount(state, path) == 0);
    for (const Route& r : state.assembly->GetRoutes()) {
      // json -> Solved -> json is the identity
      json j = RouteSolutionToJson(*r.solved, r.solvedKey, r.solvedFieldKey);
      uint64_t key = 0, fieldKey = 0;
      const auto back = RouteSolutionFromJson(j, "test", &key, &fieldKey);
      REQUIRE(back);
      CHECK(key == r.solvedKey);
      CHECK(fieldKey == r.solvedFieldKey);
      CHECK(RouteSolutionToJson(*back, key, fieldKey) == j);
    }
  }
  // One solution's bin cut short, the other's revision another solver's.
  int touched = 0;
  for (const auto& e : fs::recursive_directory_iterator(path)) {
    const std::string name = e.path().filename().string();
    if (name.ends_with("-clear.solution.bin")) {
      fs::resize_file(e.path(), 3);
      touched++;
    } else if (name.ends_with("-plain.solution.json")) {
      json j;
      std::ifstream(e.path()) >> j;
      // Solver revision 1 (pre-spans/swivel) is rejected as stale.
      uint64_t r1k = 0, r1f = 0;
      j["revision"] = 1;
      CHECK(RouteSolutionFromJson(j, "rev1", &r1k, &r1f) == nullptr);
      j["revision"] = route::kSolverRevision + 1;
      std::ofstream(e.path()) << j.dump() << "\n";
      touched++;
    }
  }
  REQUIRE(touched == 2);
  ui::AppState state;
  CHECK(OpenAndCount(state, path) == 2);
  for (const Route& r : state.assembly->GetRoutes()) {
    CHECK(r.error.empty());
    CHECK(r.solved);
  }
  fs::remove_all(path);
}

namespace {

// Deletes every saved solution of the project at `path`: an open then finds
// every route stale, as the first open of a project saved before solutions
// were kept, or a clone's.
void ForgetSolutions(const fs::path& path) {
  std::vector<fs::path> doomed;
  for (const auto& e : fs::recursive_directory_iterator(path))
    if (e.path().filename().string().find(".solution.") != std::string::npos)
      doomed.push_back(e.path());
  REQUIRE(!doomed.empty());
  for (const fs::path& p : doomed)
    fs::remove(p);
}

// Opens `path` as a person's open does (StartOpenProject's adopt): the
// routes it would build are left to the `route` job.
void OpenOffFrame(ui::AppState& state, const fs::path& path) {
  route::RunStore::Shared().Clear();
  std::string why;
  {
    ui::RouteSolvesOffFrame offFrame;
    REQUIRE(ui::OpenProject(state, path.string(), &why));
  }
  INFO(why);
  REQUIRE(state.assembly);
}

} // namespace

TEST_CASE("Routes an open found stale are solved off the frame, and land "
          "as an in-place solve would have them",
          "[route]") {
  const fs::path path = fs::temp_directory_path() / "route_saved_job.lob";
  SaveRig(path);
  json inPlace;
  {
    ui::AppState state;
    REQUIRE(OpenAndCount(state, path) == 0);
    for (const Route& r : state.assembly->GetRoutes())
      inPlace[r.name] = RunOf(r);
  }
  ForgetSolutions(path);

  ui::AppState state;
  // No route is built on this thread: the frame's (a COST check by count,
  // not by clock).
  const uint64_t onFrame = route::ThreadBuildCount();
  // Held until released, so it is still running when looked at however
  // fast the machine solves (a CI Mac finished it before the check).
  ui::SetTestRouteHold(60000);
  OpenOffFrame(state, path);
  CHECK(route::ThreadBuildCount() == onFrame);
  CHECK(ui::RouteSolvesRunning(state));
  // The saved runs are what is shown meanwhile; here there are none.
  for (const Route& r : state.assembly->GetRoutes())
    CHECK_FALSE(r.solved);

  // Landed (what any RPC does first), every route is current: the runs an
  // in-place solve gives, and nothing is left to build.
  ui::SetTestRouteHold(0);
  ui::LandRouteSolves(state);
  for (const Route& r : state.assembly->GetRoutes()) {
    INFO(r.name);
    CHECK(r.error.empty());
    REQUIRE(r.solved);
    CHECK(RunOf(r) == inPlace[r.name]);
  }
  const uint64_t builds = route::BuildCount();
  ui::SolveActiveAssembly(state);
  CHECK(route::BuildCount() == builds);
  fs::remove_all(path);
}

TEST_CASE("A route solve off the frame that is cancelled keeps the runs the "
          "routes had",
          "[route]") {
  const fs::path path = fs::temp_directory_path() / "route_saved_cancel.lob";
  const uint64_t blockOcc = SaveRig(path);
  json saved;
  {
    ui::AppState state;
    REQUIRE(OpenAndCount(state, path) == 0);
    for (const Route& r : state.assembly->GetRoutes())
      saved[r.name] = RunOf(r);
  }
  // Block 2 moved on disk: the plain hose's saved run is stale.
  for (const auto& e : fs::recursive_directory_iterator(path)) {
    const std::string name = e.path().filename().string();
    if (e.path().parent_path().filename() != "occurrences" ||
        !name.starts_with(std::to_string(blockOcc) + "-"))
      continue;
    json o;
    std::ifstream(e.path()) >> o;
    o["transform"]["position"] = {300.0, 140.0, 500.0};
    std::ofstream(e.path()) << o.dump(2) << "\n";
  }
  // Held until the cancel, so it is running when cancelled however fast
  // the machine solves (a CI Mac finished it before the check).
  ui::SetTestRouteHold(60000);
  ui::AppState state;
  OpenOffFrame(state, path);
  const bool running = ui::RouteSolvesRunning(state);
  CHECK(ui::CancelBackgroundJobs(state, "route") == 1);
  ui::LandRouteSolves(state);
  ui::SetTestRouteHold(0);
  REQUIRE(running);
  CHECK_FALSE(ui::RouteSolvesRunning(state));
  // Both keep the run they were opened with: the plain one its stale one.
  for (const Route& r : state.assembly->GetRoutes()) {
    INFO(r.name);
    CHECK(RunOf(r) == saved[r.name]);
  }
  // The next solve builds the stale one, in place, and only it.
  const uint64_t builds = route::BuildCount();
  ui::SolveActiveAssembly(state);
  CHECK(route::BuildCount() == builds + 1);
  fs::remove_all(path);
}

TEST_CASE("A route part a few ULP off its run is left as it is; one a real "
          "distance off is written again",
          "[route]") {
  // A run solved again from another start (a reopened project whose key
  // moved) can land within a few ULP of the one its part holds: writing it
  // would change the part's input hash and turn every requirement reading
  // the assembly stale on an open that changed nothing.
  const fs::path path = fs::temp_directory_path() / "route_ulp_rig.lob";
  (void)SaveRig(path);
  ui::AppState state;
  REQUIRE(OpenAndCount(state, path) == 0);
  const Route* plain = nullptr;
  for (const Route& r : state.assembly->GetRoutes())
    if (r.name == "Plain")
      plain = &r;
  REQUIRE(plain != nullptr);
  Document* part = ui::PartDocById(state, plain->partId);
  REQUIRE(part != nullptr);
  const auto nudge = [&](double by) {
    const auto* cv = dynamic_cast<const CurveFeature*>(part->GetFeature(0));
    REQUIRE(cv != nullptr);
    std::unique_ptr<Feature> moved = cv->Clone();
    auto* mc = static_cast<CurveFeature*>(moved.get());
    for (glm::dvec3& q : mc->points)
      q.x += by;
    const std::vector<glm::dvec3> pts = mc->points;
    REQUIRE(part->ReplaceFeature(0, std::move(moved)));
    part->Regenerate();
    ui::SolveActiveAssembly(state);
    return pts;
  };
  const auto points = [&] {
    return dynamic_cast<const CurveFeature*>(part->GetFeature(0))->points;
  };
  // A few ULP: kept, and the pipe's mass (its length's) with it.
  const auto mass = [&] {
    return dynamic_cast<const PipeFeature*>(part->GetFeature(1))
        ->GetMassOverride();
  };
  {
    const auto* pipe = dynamic_cast<const PipeFeature*>(part->GetFeature(1));
    REQUIRE(pipe != nullptr);
    std::unique_ptr<Feature> heavier = pipe->Clone();
    MassOverride m = pipe->GetMassOverride();
    REQUIRE(m.massG);
    *m.massG += 1e-12;
    heavier->SetMassOverride(m);
    REQUIRE(part->ReplaceFeature(1, std::move(heavier)));
  }
  const MassOverride kept = mass();
  const std::vector<glm::dvec3> ulp = nudge(1e-12);
  CHECK(points() == ulp);
  CHECK(mass() == kept);
  // A hundredth of a millimetre: the run is written again.
  const std::vector<glm::dvec3> far = nudge(0.01);
  CHECK(points() != far);
  CHECK(points().size() == far.size());
  fs::remove_all(path);
}

TEST_CASE("A route moved away and solved back writes the run its part "
          "saved, bit for bit",
          "[route]") {
  // An end moved and moved back (a motion study left at a sample, then
  // the static pose) solves the run again from another start: within a
  // few ULP of the saved one, which written as it lands would move the
  // part's input hash and turn every requirement reading the assembly
  // stale on a design that is as it was. Here the saved run is 1e-12 off
  // what the solve computes, as a project saved from another start is.
  const fs::path path = fs::temp_directory_path() / "route_settle_rig.lob";
  const uint64_t b2 = SaveRig(path);
  ui::AppState state;
  REQUIRE(OpenAndCount(state, path) == 0);
  const auto plain = [&]() -> Route& {
    for (Route& r : state.assembly->GetRoutes())
      if (r.name == "Plain")
        return r;
    FAIL("no Plain route");
    return state.assembly->GetRoutes().front();
  };
  Document* part = ui::PartDocById(state, plain().partId);
  REQUIRE(part != nullptr);
  const auto points = [&] {
    return dynamic_cast<const CurveFeature*>(part->GetFeature(0))->points;
  };
  {
    const auto* cv = dynamic_cast<const CurveFeature*>(part->GetFeature(0));
    REQUIRE(cv != nullptr);
    std::unique_ptr<Feature> moved = cv->Clone();
    for (glm::dvec3& q : static_cast<CurveFeature*>(moved.get())->points)
      q.x += 1e-12;
    REQUIRE(part->ReplaceFeature(0, std::move(moved)));
    part->Regenerate();
  }
  const std::vector<glm::dvec3> saved = points();
  std::string why;
  REQUIRE(ui::SaveProject(state, path.string(), &why));
  INFO(why);
  ui::MarkProjectSaved(state, path.string());

  Occurrence* end = state.assembly->FindById(b2);
  REQUIRE(end != nullptr);
  const glm::dvec3 at = end->position;
  end->position.y += 40.0;
  ui::SolveActiveAssembly(state);
  REQUIRE(points() != saved);
  end = state.assembly->FindById(b2);
  end->position = at;
  ui::SolveActiveAssembly(state);
  CHECK(points() == saved);
  fs::remove_all(path);
}

TEST_CASE("A pose seen before takes the run its route had there, and its "
          "part the tube it had",
          "[route]") {
  // A mate driven back to a value it had lands its parts within a
  // nanometre of where they stood, not on the same bits: the run store,
  // which keys a run's nodes to the bit, has nothing, and the route was
  // built again and its tube swept again on every pose
  // (docs/assemblies/routing.md#a-pose-seen-before).
  const fs::path path = fs::temp_directory_path() / "route_recent_rig.lob";
  const uint64_t b2 = SaveRig(path);
  ui::AppState state;
  REQUIRE(OpenAndCount(state, path) == 0);
  const auto plain = [&]() -> Route& {
    for (Route& r : state.assembly->GetRoutes())
      if (r.name == "Plain")
        return r;
    FAIL("no Plain route");
    return state.assembly->GetRoutes().front();
  };
  Document* part = ui::PartDocById(state, plain().partId);
  REQUIRE(part != nullptr);
  const auto tube = [&] {
    REQUIRE(part->GetBodies().size() == 1);
    return part->GetBodies()[0].shape.GeometryId();
  };
  Occurrence* end = state.assembly->FindById(b2);
  REQUIRE(end != nullptr);
  const glm::dvec3 start = end->position;
  const auto pose = [&](double dy) {
    end->position = start + glm::dvec3(0, dy, 0);
    const uint64_t before = route::BuildCount();
    ui::SolveActiveAssembly(state);
    REQUIRE(plain().error.empty());
    return route::BuildCount() - before;
  };
  CHECK(pose(20.0) == 1);
  const void* there = tube();
  const auto run = plain().solved;
  CHECK(pose(40.0) == 1);
  CHECK(tube() != there);
  // back, a thousandth of a nanometre off: nothing built, nothing swept
  CHECK(pose(20.0 + 1e-9) == 0);
  CHECK(plain().solved == run);
  CHECK(tube() == there);
  // and the pose it started at, read from the file
  CHECK(pose(0.0) == 0);
  // A new pose after another keeps the part no more evaluations than the
  // runs its route remembers can find: each holds a tube, and 256 of them a
  // part grew the app with every pose.
  for (int i = 1; i <= 8; i++)
    CHECK(pose(100.0 + 10.0 * i) == 1);
  CHECK(part->RegenCacheSize() <= 5 * part->FeatureCount());
  fs::remove_all(path);
}
