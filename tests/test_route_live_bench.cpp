// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// The live re-route's cost on a real assembly
// (docs/assemblies/routing.md#in-the-gui): a drag of one occurrence, frame
// by frame, solved as ui::UpdateLiveRoutes and a live worker solve it --
// the bodies flattened once and placed again each frame (Leaves::Repose),
// each route's field taken over the region its document run read, Build on
// one thread. Hidden: it needs a project that is not in the repository.
//
//   LOBOLE_ROUTE_BENCH=PROJECT.lob [LOBOLE_ROUTE_BENCH_ASM=Car]
//   [LOBOLE_ROUTE_BENCH_OCC=8] [LOBOLE_ROUTE_BENCH_CLEARANCE=10]
//   [LOBOLE_ROUTE_BENCH_STEPS=12] [LOBOLE_ROUTE_BENCH_ONLY=name part]
//   [LOBOLE_ROUTE_BENCH_DUMP=out.txt]
//   tests/designer_tests '[.route_live_bench]'
//
// It prints the solves' wall and thread-CPU times (median, 95th percentile)
// and each route's median; with _DUMP it writes every run it built (each
// branch's samples, the checks and the steering count, at full precision)
// so two builds can be compared run for run with `cmp`.

#include "core/Document.h"
#include "core/Occurrence.h"
#include "core/Parallel.h"
#include "core/RouteField.h"
#include "core/RouteSolve.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/DocumentSlots.h"
#include "ui/ProjectActions.h"
#include "ui/RouteActions.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include <time.h>

namespace {

std::string Env(const char* name, const char* fallback) {
  const char* v = std::getenv(name);
  return v != nullptr && *v != '\0' ? v : fallback;
}

double CpuMs() {
  timespec ts{};
  clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
  return static_cast<double>(ts.tv_sec) * 1e3 +
         static_cast<double>(ts.tv_nsec) * 1e-6;
}

double Pct(std::vector<double> v, double p) {
  if (v.empty())
    return 0.0;
  std::sort(v.begin(), v.end());
  const size_t i = std::min(
      v.size() - 1, static_cast<size_t>(p * static_cast<double>(v.size())));
  return v[i];
}

} // namespace

TEST_CASE("live route re-solves on a dragged assembly, timed",
          "[.route_live_bench]") {
  const std::string path = Env("LOBOLE_ROUTE_BENCH", "");
  if (path.empty())
    SKIP("LOBOLE_ROUTE_BENCH names no project");
  const std::string asmName = Env("LOBOLE_ROUTE_BENCH_ASM", "Car");
  const uint64_t occId = std::stoull(Env("LOBOLE_ROUTE_BENCH_OCC", "8"));
  const double clearance = std::stod(Env("LOBOLE_ROUTE_BENCH_CLEARANCE", "10"));
  const int steps = std::stoi(Env("LOBOLE_ROUTE_BENCH_STEPS", "12"));
  const std::string only = Env("LOBOLE_ROUTE_BENCH_ONLY", "");
  const std::string dump = Env("LOBOLE_ROUTE_BENCH_DUMP", "");

  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  std::string err;
  REQUIRE(ui::OpenProject(state, path, &err));
  int slot = -1;
  for (size_t i = 0; i < state.parts.size(); i++)
    if (state.parts[i].name == asmName &&
        state.parts[i].kind == ui::DocKind::Assembly)
      slot = static_cast<int>(i);
  REQUIRE(slot >= 0);
  ui::SetActivePart(state, static_cast<size_t>(slot));
  REQUIRE(state.assembly != nullptr);

  // every hose and cable keeps the clearance, as the release solves it
  std::vector<uint64_t> ids;
  for (const Route& r0 : state.assembly->GetRoutes())
    if (r0.kind != RouteKind::Rigid)
      ids.push_back(r0.id);
  const auto t0 = std::chrono::steady_clock::now();
  for (const uint64_t id : ids) {
    Route r = *state.assembly->FindRouteById(id);
    r.clearanceMm = clearance;
    std::string why;
    REQUIRE(ui::SetRoute(state, id, r, &why));
  }
  std::printf(
      "%zu flexible routes set to %.3g mm clearance in %.2f s\n", ids.size(),
      clearance,
      std::chrono::duration<double>(std::chrono::steady_clock::now() - t0)
          .count());

  const assembly::PartResolver parts = ui::PartResolverFor(state);
  const assembly::AssemblyResolver assemblies = ui::AssemblyResolverFor(state);
  route::Leaves leaves(*state.assembly, parts, assemblies);
  REQUIRE(leaves.Error().empty());
  Occurrence* occ = state.assembly->FindById(occId);
  REQUIRE(occ != nullptr);

  std::ofstream out;
  if (!dump.empty())
    out.open(dump);
  // a live worker steers a loom's branches one by one
  const size_t wasShare = parallel::detail::tlShare;
  parallel::detail::tlShare = 1;
  std::vector<double> wall, cpu;
  std::map<std::string, std::vector<double>> per;
  for (int step = 1; step <= steps; step++) {
    // a drag along Y, 1.5 mm a frame
    occ->position.y += 1.5;
    leaves.Repose(*state.assembly);
    for (const uint64_t id : ids) {
      const Route& r = *state.assembly->FindRouteById(id);
      if (!only.empty() && r.name.find(only) == std::string::npos)
        continue;
      std::string why;
      const auto section =
          route::ResolveSection(r, state.projectRouteTypes, &why);
      REQUIRE(section);
      const route::Resolution res =
          route::Resolve(*state.assembly, r, *section, parts, assemblies);
      REQUIRE(res.error.empty());
      REQUIRE(r.solved);
      const auto field = leaves.Take(r.solved->reads);
      const auto w0 = std::chrono::steady_clock::now();
      const double c0 = CpuMs();
      const auto built = route::Build(r, *section, res, &why, field.get());
      cpu.push_back(CpuMs() - c0);
      wall.push_back(std::chrono::duration<double, std::milli>(
                         std::chrono::steady_clock::now() - w0)
                         .count());
      per[r.name].push_back(cpu.back());
      if (!out.is_open())
        continue;
      out << "step " << step << " route " << id << " " << r.name << "\n";
      if (!built) {
        out << "  error " << why << "\n";
        continue;
      }
      char buf[160];
      for (const route::Solved::Branch& b : built->branches) {
        out << "  branch " << b.samples.size() << "\n";
        for (const glm::dvec3& p : b.samples) {
          std::snprintf(buf, sizeof buf, "  %.17g %.17g %.17g\n", p.x, p.y,
                        p.z);
          out << buf;
        }
      }
      for (const route::Check& c : built->checks) {
        std::snprintf(buf, sizeof buf, "  check %s %s %.17g\n", c.name.c_str(),
                      c.status.c_str(), c.value);
        out << buf;
      }
      out << "  steered " << built->steered.size() << "\n";
    }
  }
  parallel::detail::tlShare = wasShare;
  double total = 0.0;
  for (const double c : cpu)
    total += c;
  std::printf("solves %zu: wall median %.1f ms, p95 %.1f ms; cpu median %.1f "
              "ms, p95 %.1f ms, max %.1f ms, total %.0f ms\n",
              cpu.size(), Pct(wall, 0.5), Pct(wall, 0.95), Pct(cpu, 0.5),
              Pct(cpu, 0.95), Pct(cpu, 1.0), total);
  std::vector<std::pair<double, std::string>> rows;
  for (const auto& [name, v] : per)
    rows.push_back({Pct(v, 0.5), name});
  std::sort(rows.rbegin(), rows.rend());
  for (size_t i = 0; i < rows.size() && i < 12; i++)
    std::printf("  cpu median %.1f ms, max %.1f  %s\n", rows[i].first,
                Pct(per[rows[i].second], 1.0), rows[i].second.c_str());
}
