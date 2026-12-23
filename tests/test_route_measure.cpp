// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// What a proposed path is worth on a real assembly
// (docs/assemblies/routing.md#a-proposed-path), measured: hidden, it needs a
// project that is not in the repository.
//
//   LOBOLE_ROUTE_PROBLEMS=FOLDER LOBOLE_ROUTE_PROJECT=PROJECT.lob
//     [LOBOLE_ROUTE_ASM=Car] tests/designer_tests '[.route_problem_export]'
// writes a problem per hose and cable with via points placed by hand
// (branched ones left out), and one of them all together.
//
//   LOBOLE_ROUTE_PROBLEMS=FOLDER [LOBOLE_ROUTE_ONLY=text]
//     [LOBOLE_ROUTE_IDS=7,9] tests/designer_tests '[.route_measure]'
// solves each problem there as it is, with its vias taken out, and with the
// vias proposed, and prints the three side by side.

#include "core/Document.h"
#include "core/RouteProblem.h"
#include "core/RoutePropose.h"
#include "ui/AppState.h"
#include "ui/DocumentSlots.h"
#include "ui/ProjectActions.h"
#include "ui/RouteProblems.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

std::string Env(const char* name, const char* fallback) {
  const char* v = std::getenv(name);
  return v != nullptr && *v != '\0' ? v : fallback;
}

double Since(std::chrono::steady_clock::time_point t) {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - t)
      .count();
}

size_t Vias(const std::vector<RouteNode>& nodes) {
  return static_cast<size_t>(
      std::count_if(nodes.begin(), nodes.end(), [](const RouteNode& n) {
        return n.kind == RouteNodeKind::Via;
      }));
}

// "clear", or each failing row's value of its limit.
std::string Said(const std::shared_ptr<const route::Solved>& s,
                 const std::string& why) {
  if (!s)
    return "no run: " + why.substr(0, 60);
  std::string out;
  for (const route::Check& c : s->checks)
    if (c.status != "pass" &&
        (c.name == "clearance" || c.name == "bend_radius" ||
         c.name == "route_clearance")) {
      char buf[64];
      std::snprintf(buf, sizeof buf, "%s %.1f/%.1f ", c.name.c_str(), c.value,
                    c.limit);
      out += buf;
    }
  return out.empty() ? "clear" : out;
}

// How near the run comes, past its stops' stubs, to the parts its stops are
// in: what the solve does not measure, and a person would see.
double InOwn(const route::Problem& p, const route::ProblemRoute& r,
             const route::Solved& s, std::string* body) {
  const route::Field f(p.bodies);
  const std::vector<char> own = f.Own(r.route);
  std::vector<route::FieldLeaf> parts;
  for (size_t i = 0; i < own.size(); i++)
    if (own[i] == 1)
      parts.push_back(f.Leaves()[i]);
  const route::Field of(parts);
  double least = 1e9;
  const double rad = 0.5 * r.section.odMm;
  for (const glm::dvec3& q : s.samples) {
    bool stub = false;
    for (const route::ResolvedNode& n : r.res.nodes)
      if (n.stop)
        stub = stub ||
               glm::length(q - n.at) < n.stubMm.value_or(1.5 * r.section.odMm) +
                                           2.0 * r.section.odMm;
    if (stub)
      continue;
    const route::FieldGap g = of.Gap(q, rad, 1.0, {});
    if (g.any && g.gapMm < least) {
      least = g.gapMm;
      *body = g.body;
    }
  }
  return least;
}

} // namespace

TEST_CASE("route problems of a project, written", "[.route_problem_export]") {
  const std::string out = Env("LOBOLE_ROUTE_PROBLEMS", "");
  const std::string path = Env("LOBOLE_ROUTE_PROJECT", "");
  if (out.empty() || path.empty())
    SKIP("LOBOLE_ROUTE_PROBLEMS and LOBOLE_ROUTE_PROJECT name none");
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  std::string err;
  REQUIRE(ui::OpenProject(state, path, &err));
  const std::string asmName = Env("LOBOLE_ROUTE_ASM", "Car");
  for (size_t i = 0; i < state.parts.size(); i++)
    if (state.parts[i].name == asmName &&
        state.parts[i].kind == ui::DocKind::Assembly) {
      ui::SetActivePart(state, i);
      break;
    }
  REQUIRE(state.assembly != nullptr);
  std::vector<uint64_t> all;
  for (const Route& r : state.assembly->GetRoutes())
    if (route::ProposeRefusal(r).empty() && Vias(r.nodes) > 0)
      all.push_back(r.id);
  std::vector<std::vector<uint64_t>> sets;
  for (const uint64_t id : all)
    sets.push_back({id});
  sets.push_back(all);
  size_t same = 0;
  for (const std::vector<uint64_t>& ids : sets) {
    std::string why;
    ui::RouteProblemRead read;
    INFO(why);
    REQUIRE(read.Read(state, ids, [](const auto&) { return 0.0; }, &why));
    const route::Problem lean = read.Finish();
    REQUIRE(read.Read(state, ids, route::ProposeMarginMm, &why));
    const route::Problem p = read.Finish();
    const std::string name = ids.size() == 1
                                 ? "route-" + std::to_string(ids.front())
                                 : std::string("all");
    if (!DocumentIO::WriteRouteProblem(p, out + "/" + name, &why))
      FAIL(why);
    // the lean problem, written and read, against the document's own run
    if (ids.size() == 1) {
      const std::string leanTo = out + "/../lean/" + name;
      if (!DocumentIO::WriteRouteProblem(lean, leanTo, &why))
        FAIL(why);
      route::Problem back;
      REQUIRE(DocumentIO::ReadRouteProblem(leanTo, back, &why));
      const auto run = route::SolveProblem(back)[0].run;
      REQUIRE(run);
      const Route& r = *state.assembly->FindRouteById(ids.front());
      const bool eq =
          r.solved && route::RunDigest(*run) == route::RunDigest(*r.solved);
      same += eq ? 1 : 0;
      std::printf("%s %s: %zu bodies (lean %zu), replay %s\n", name.c_str(),
                  r.name.c_str(), p.bodies.size(), lean.bodies.size(),
                  eq ? "the same bits" : "DIFFERS");
    }
  }
  CHECK(same == all.size());
}

TEST_CASE("proposed paths beside the vias placed by hand", "[.route_measure]") {
  const std::string in = Env("LOBOLE_ROUTE_PROBLEMS", "");
  if (in.empty())
    SKIP("LOBOLE_ROUTE_PROBLEMS names no folder");
  const std::string only = Env("LOBOLE_ROUTE_ONLY", "");
  std::vector<std::string> dirs;
  for (const auto& e : fs::directory_iterator(in))
    if (e.path().filename().string().find(only) != std::string::npos)
      dirs.push_back(e.path().string());
  std::sort(dirs.begin(), dirs.end());
  for (const std::string& d : dirs) {
    route::Problem p;
    std::string why;
    INFO(why);
    REQUIRE(DocumentIO::ReadRouteProblem(d, p, &why));
    const auto h0 = std::chrono::steady_clock::now();
    std::vector<route::ProblemRun> hand = route::SolveProblem(p);
    const double handS = Since(h0);
    // only some of its routes: the rest stand as they were laid by hand
    if (const std::string ids = "," + Env("LOBOLE_ROUTE_IDS", "") + ",";
        ids != ",,")
      for (size_t i = p.routes.size(); i-- > 0;)
        if (ids.find("," + std::to_string(p.routes[i].route.id) + ",") ==
            std::string::npos) {
          p.others.push_back({p.routes[i].route, hand[i].run});
          p.routes.erase(p.routes.begin() + static_cast<std::ptrdiff_t>(i));
          hand.erase(hand.begin() + static_cast<std::ptrdiff_t>(i));
        }
    const auto t0 = std::chrono::steady_clock::now();
    const std::vector<route::Proposal> got = route::ProposePaths(p);
    const double took = Since(t0);
    std::printf("== %s: %zu bodies, by hand %.2f s, proposed in %.1f s\n",
                fs::path(d).filename().string().c_str(), p.bodies.size(), handS,
                took);
    for (size_t i = 0; i < got.size(); i++) {
      const route::Proposal& g = got[i];
      std::printf(
          "%-34.34s hand %zu vias %6.0f mm %-24s| local %6.0f mm %-40s| "
          "%s %zu vias %6.0f mm r %.1f %s cell %.1f solves %zu %s\n",
          p.routes[i].route.name.c_str(), Vias(p.routes[i].route.nodes),
          hand[i].run ? hand[i].run->lengthMm : 0.0,
          Said(hand[i].run, hand[i].why).c_str(),
          g.local.run ? g.local.run->lengthMm : 0.0,
          Said(g.local.run, g.local.why).c_str(), g.status.c_str(),
          Vias(g.nodes), g.best.run ? g.best.run->lengthMm : 0.0,
          g.best.run ? g.best.run->minRadiusMm : 0.0,
          Said(g.best.run, g.best.why).c_str(), g.cellMm, g.solves,
          g.stopped.c_str());
      for (const route::ProposedRun::Tight& t : g.best.tight)
        std::printf("    tight %s of %s at (%.0f %.0f %.0f): %.3f of %.3f\n",
                    t.what.c_str(), t.body.c_str(), t.at.x, t.at.y, t.at.z,
                    t.valueMm, t.limitMm);
      for (const auto& [what, run] :
           {std::pair{"hand", hand[i].run}, std::pair{"best", g.best.run}})
        if (run) {
          std::string body;
          const double d = InOwn(p, p.routes[i], *run, &body);
          if (d < 0.0)
            std::printf("    %s: %.1f mm into a stop's own part, %s\n", what,
                        -d, body.c_str());
        }
      for (const route::Proposal::Block& b : g.blocked)
        std::printf("    closed %llu-%llu by %s at (%.0f %.0f %.0f): %.1f of "
                    "%.1f\n",
                    static_cast<unsigned long long>(b.from),
                    static_cast<unsigned long long>(b.to), b.body.c_str(),
                    b.at.x, b.at.y, b.at.z, b.gapMm, b.needMm);
    }
    std::fflush(stdout);
  }
}
