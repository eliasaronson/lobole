// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// A routing problem as a file (docs/assemblies/routing.md
// #a-problem-as-a-file): written and read back, it solves to the bits the
// assembly's own solve gives -- steered off a body with planes and round
// faces, off an earlier route, with stated lengths and a stop that turns --
// and a folder that is not one is refused, naming why.

#include "core/Command.h"
#include "core/Document.h"
#include "core/MeshCollide.h"
#include "core/Occurrence.h"
#include "core/RouteProblem.h"
#include "core/features/FrameFeature.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/DocumentSlots.h"
#include "ui/ProjectActions.h"
#include "ui/RouteActions.h"
#include "ui/RouteProblems.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <filesystem>
#include <fstream>
#include <memory>
#include <string>

namespace fs = std::filesystem;
using Catch::Matchers::ContainsSubstring;

namespace {

void AddPort(Document& d, const std::string& name, glm::dvec3 origin,
             glm::dvec3 z) {
  auto f = std::make_unique<FrameFeature>(name, FrameKind::Explicit);
  for (int i = 0; i < 3; i++)
    f->origin[i] = origin[i];
  f->zAxis = z;
  f->xAxis = std::abs(z.z) < 0.9 ? glm::dvec3(0, 0, 1) : glm::dvec3(1, 0, 0);
  f->route = FrameRoute{ExprValue{10.0}, std::nullopt, std::nullopt};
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

// A part of six ports, a post (a round one through a box, turned so that
// its placement is no round number), and two hoses past it that cross.
struct Yard {
  ui::AppState state;
  uint64_t ports = 0, first = 0, second = 0;
};

void MakeYard(Yard& y) {
  ui::AppState& s = y.state;
  s.document = std::make_unique<Document>();
  s.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(s);
  AddPort(*s.document, "a1", {0, 0, 0}, {1, 0, 0});
  AddPort(*s.document, "a2", {400, 4, 0}, {-1, 0, 0});
  AddPort(*s.document, "b1", {60, -200, 6}, {0, 1, 0});
  AddPort(*s.document, "b2", {66, 200, 6}, {0, -1, 0});
  const uint64_t ports = s.parts.at(0).id;
  ui::AddPart(s, "Post");
  s.document->AddFeature(std::make_unique<BoxFeature>(
      "Foot", glm::dvec3(-20, -20, -60), 40.0, 40.0, 50.0));
  s.document->AddFeature(std::make_unique<CylinderFeature>(
      "Post", glm::dvec3(0, 0, -60), glm::dvec3(0, 0, 1), 12.0, 120.0));
  s.document->Regenerate();
  const uint64_t post = s.parts.at(1).id;
  ui::AddAssembly(s, "Yard");
  AssemblyDocument& a = *s.assembly;
  const auto place = [&](const char* name, uint64_t part, glm::dvec3 at,
                         double turn) {
    Occurrence o;
    o.name = name;
    o.partId = part;
    o.fixed = true;
    o.position = at;
    o.orientation = glm::angleAxis(turn, glm::normalize(glm::dvec3(1, 2, 3)));
    return a.AddOccurrence(o);
  };
  y.ports = place("Ports", ports, {0, 0, 0}, 0.0);
  place("Post", post, {210, 3, 0}, 0.3);
  ui::SolveActiveAssembly(s);
  const auto hose = [&](const char* name, uint64_t from, uint64_t to) {
    Route r;
    r.name = name;
    r.kind = RouteKind::Hose;
    r.section.odMm = 10.0;
    r.section.wallMm = 2.0;
    r.section.minBendRadiusMm = 30.0;
    r.clearanceMm = 5.0;
    r.nodes = {Stop(1, y.ports, from), Stop(2, y.ports, to)};
    return r;
  };
  std::string why;
  Route one = hose("One", 1, 2);
  one.slackPct = 2.0;
  y.first = ui::AddRoute(s, one, &why);
  INFO(why);
  REQUIRE(y.first != 0);
  Route two = hose("Two", 3, 4);
  two.nodes[0].swivelDeg = 10.0;
  y.second = ui::AddRoute(s, two, &why);
  INFO(why);
  REQUIRE(y.second != 0);
}

route::Problem Read(Yard& y, const std::vector<uint64_t>& ids) {
  ui::RouteProblemRead read;
  std::string why;
  const bool ok =
      read.Read(y.state, ids, [](const auto&) { return 0.0; }, &why);
  INFO(why);
  REQUIRE(ok);
  return read.Finish();
}

struct Folder {
  fs::path at;
  explicit Folder(const char* name)
      : at(fs::temp_directory_path() /
           (std::string("lobole-route-problem-") + name)) {
    fs::remove_all(at);
  }
  ~Folder() { fs::remove_all(at); }
};

} // namespace

TEST_CASE("A routing problem read back solves to the assembly's bits",
          "[route][route_problem]") {
  Yard y;
  MakeYard(y);
  const auto runOf = [&](uint64_t id) {
    const Route* r = y.state.assembly->FindRouteById(id);
    REQUIRE(r != nullptr);
    REQUIRE(r->solved);
    return r->solved;
  };
  // it is a problem worth keeping: both are steered, the second off a run
  REQUIRE_FALSE(runOf(y.first)->steered.empty());
  REQUIRE_FALSE(runOf(y.second)->steered.empty());

  for (const std::vector<uint64_t>& ids :
       {std::vector<uint64_t>{y.first}, std::vector<uint64_t>{y.second},
        std::vector<uint64_t>{y.second, y.first}}) {
    const route::Problem p = Read(y, ids);
    REQUIRE(p.routes.size() == ids.size());
    Folder f("bits");
    std::string why;
    const bool wrote = DocumentIO::WriteRouteProblem(p, f.at.string(), &why);
    INFO(why);
    REQUIRE(wrote);
    route::Problem back;
    const bool read = DocumentIO::ReadRouteProblem(f.at.string(), back, &why);
    INFO(why);
    REQUIRE(read);
    CHECK(back.bodies.size() == p.bodies.size());
    CHECK(back.others.size() == p.others.size());
    const std::vector<route::ProblemRun> runs = route::SolveProblem(back);
    REQUIRE(runs.size() == ids.size());
    for (size_t i = 0; i < runs.size(); i++) {
      INFO(runs[i].why);
      REQUIRE(runs[i].run);
      const auto own = runOf(back.routes[i].route.id);
      CHECK(route::RunDigest(*runs[i].run) == route::RunDigest(*own));
      // the digest is no blind eye: the samples themselves
      REQUIRE(runs[i].run->samples.size() == own->samples.size());
      for (size_t k = 0; k < own->samples.size(); k++)
        REQUIRE(runs[i].run->samples[k] == own->samples[k]);
    }
    // written again, the same bytes: nothing is lost on the way
    Folder g("again");
    REQUIRE(DocumentIO::WriteRouteProblem(back, g.at.string(), &why));
    for (const char* name : {"problem.json", "problem.bin"}) {
      std::ifstream a(f.at / name, std::ios::binary);
      std::ifstream b(g.at / name, std::ios::binary);
      CHECK(std::string((std::istreambuf_iterator<char>(a)), {}) ==
            std::string((std::istreambuf_iterator<char>(b)), {}));
    }
  }
}

TEST_CASE("A mesh made again from its triangles answers alike",
          "[route][route_problem]") {
  Document d;
  d.AddFeature(std::make_unique<BoxFeature>("Foot", glm::dvec3(-20, -20, -60),
                                            40.0, 40.0, 50.0));
  d.AddFeature(std::make_unique<CylinderFeature>(
      "Post", glm::dvec3(0, 0, -60), glm::dvec3(0, 0, 1), 12.0, 120.0));
  d.Regenerate();
  for (const Body& b : d.GetBodies()) {
    const auto mesh = collide::Mesh::Build(b.shape);
    const auto again = collide::Mesh::FromRaw(mesh->ToRaw());
    CHECK(again->Deflection() == mesh->Deflection());
    CHECK(again->HasPlanes() == mesh->HasPlanes());
    for (int x = -5; x <= 5; x++)
      for (int z = -9; z <= 9; z++) {
        const glm::dvec3 q(7.3 * x, 2.1 * x + 1.7 * z, 8.9 * z);
        const double t = mesh->DistanceTo(q);
        REQUIRE(again->DistanceTo(q) == t);
        REQUIRE(again->DistanceTo(q, 30.0) == mesh->DistanceTo(q, 30.0));
        REQUIRE(again->DistanceLessDeflection(q, t) ==
                mesh->DistanceLessDeflection(q, t));
        REQUIRE(again->Contains(q) == mesh->Contains(q));
        REQUIRE(again->ClosestTo(q).point == mesh->ClosestTo(q).point);
      }
  }
}

TEST_CASE("A folder that is no routing problem is refused",
          "[route][route_problem]") {
  Yard y;
  MakeYard(y);
  const route::Problem p = Read(y, {y.first});
  std::string why;
  route::Problem back;
  Folder f("refused");
  CHECK_FALSE(DocumentIO::ReadRouteProblem(f.at.string(), back, &why));
  CHECK_THAT(why, ContainsSubstring("no problem.json"));
  // a folder of something else is not written into
  fs::create_directories(f.at);
  std::ofstream(f.at / "notes.txt") << "mine\n";
  CHECK_FALSE(DocumentIO::WriteRouteProblem(p, f.at.string(), &why));
  CHECK_THAT(why, ContainsSubstring("notes.txt"));
  CHECK_FALSE(fs::exists(f.at / "problem.json"));
  fs::remove(f.at / "notes.txt");
  REQUIRE(DocumentIO::WriteRouteProblem(p, f.at.string(), &why));
  // its bin cut short
  fs::resize_file(f.at / "problem.bin",
                  fs::file_size(f.at / "problem.bin") - 8);
  CHECK_FALSE(DocumentIO::ReadRouteProblem(f.at.string(), back, &why));
  CHECK_THAT(why, ContainsSubstring("problem.bin"));
  std::ofstream(f.at / "problem.json") << "{\"kind\": \"part\"}\n";
  CHECK_FALSE(DocumentIO::ReadRouteProblem(f.at.string(), back, &why));
  CHECK_THAT(why, ContainsSubstring("not a routing problem"));
  std::ofstream(f.at / "problem.json")
      << "{\"kind\": \"route-problem\", \"format\": 99}\n";
  CHECK_FALSE(DocumentIO::ReadRouteProblem(f.at.string(), back, &why));
  CHECK_THAT(why, ContainsSubstring("format 99"));
}

TEST_CASE("A problem holds only the region it names",
          "[route][route_problem]") {
  Yard y;
  MakeYard(y);
  route::Problem p = Read(y, {y.first});
  // a run that would read past it is refused, not solved against nothing
  p.region.boxes.resize(1);
  p.region.boxes[0].hi = p.region.boxes[0].lo + glm::dvec3(1.0);
  const std::vector<route::ProblemRun> got = route::SolveProblem(p);
  CHECK_FALSE(got[0].run);
  CHECK_THAT(got[0].why, ContainsSubstring("reads outside the region"));
}
