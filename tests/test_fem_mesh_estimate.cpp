// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// The mesh estimate (docs/simulation/README.md#the-mesh-estimate): a mesh
// the instance cannot hold is refused before Netgen is handed the shape,
// naming the wall that makes it so; one that fits is made; the estimate
// holds against what Netgen makes; and the memory the instance has is its
// cgroup's when it runs under one.

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "CostCheck.h"
#include "MemoryRefusal.h"
#include "cad/CADKernel.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/Measure.h"
#include "core/fem/Calculix.h"
#include "core/fem/FemCheck.h"
#include "core/fem/FemMeshEstimate.h"
#include "core/fem/FemMesher.h"
#include "core/fem/FemSolver.h"
#include "core/fem/FemStudy.h"
#include "study_fixtures.h"

#include <BRepTools.hxx>
#include <BRep_Builder.hxx>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <unistd.h>

#if defined(__GLIBC__)
#include <malloc.h>
#endif

using Catch::Matchers::ContainsSubstring;

namespace {

// A flat plate, a tube and a sealed skin (a box with a box-shaped void):
// the walls the estimate was fitted on, each `t` thick.
CADShape Plate(double t) { return CADKernel::Instance().CreateBox(60, 60, t); }
CADShape Tube(double t) {
  CADShape outer = CADKernel::Instance().CreateCylinder(
      glm::vec3(0, 0, 0), glm::vec3(0, 0, 1), 15, 80);
  CADShape bore = CADKernel::Instance().CreateCylinder(
      glm::vec3(0, 0, -1), glm::vec3(0, 0, 1), static_cast<float>(15 - t), 82);
  return outer.Difference(bore);
}
CADShape Skin(double t) {
  CADShape outer = CADKernel::Instance().CreateBox(80, 40, 20);
  CADShape inner = CADKernel::Instance().CreateBox(
      glm::dvec3(t, t, t), glm::dvec3(80 - t, 40 - t, 20 - t));
  return outer.Difference(inner);
}

// The process's resident and peak resident bytes (VmRSS, VmHWM).
std::pair<uint64_t, uint64_t> Resident() {
  std::ifstream in("/proc/self/status");
  std::string key;
  uint64_t rss = 0, hwm = 0, v = 0;
  std::string unit;
  while (in >> key) {
    if (key == "VmRSS:" && in >> v >> unit)
      rss = v * 1024;
    else if (key == "VmHWM:" && in >> v >> unit)
      hwm = v * 1024;
    else
      std::getline(in, unit);
  }
  return {rss, hwm};
}

// Peak bytes over one mesh: the peak reset to what is resident now
// (/proc/self/clear_refs, "5"), malloc trimmed first.
struct Measured {
  std::optional<fem::FemMesh> mesh;
  uint64_t peakBytes = 0;
  double seconds = 0.0;
  std::string error;
};
Measured MeshMeasured(const TopoDS_Shape& shape, const fem::MeshSettings& ms) {
#if defined(__GLIBC__)
  malloc_trim(0);
#endif
  {
    std::ofstream("/proc/self/clear_refs") << "5";
  }
  const uint64_t before = Resident().first;
  const auto t0 = std::chrono::steady_clock::now();
  Measured m;
  m.mesh = fem::MeshWithinMemory(shape, ms, &m.error);
  m.seconds =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - t0)
          .count();
  const uint64_t hwm = Resident().second;
  m.peakBytes = hwm > before ? hwm - before : 0;
  return m;
}

} // namespace

namespace {

// A plate `w` x `l` x `t` clamped along x = 0 and pushed down at x = w.
fem::Study SkinStudy(Document& doc, double w, double l, double t,
                     double meshSize) {
  auto skin = std::make_unique<BoxFeature>("Skin", glm::dvec3(0), w, l, t);
  skin->SetMaterial("aluminum_6061_t6");
  doc.AddFeature(std::move(skin));
  const Body& body = doc.GetBodies()[0];
  fem::Study s = NewStudy(doc);
  s.meshSize = meshSize;
  for (const auto& [index, name] : body.elementMap.names) {
    const auto info = Measure::DescribeFaceAt(body, index);
    if (!info || info->kind != "plane")
      continue;
    fem::Load l;
    l.id = doc.AllocateId();
    if (std::abs(info->centroid.x) < 1e-6)
      l.type = fem::LoadType::Fixed;
    else if (std::abs(info->centroid.x - w) < 1e-6) {
      l.type = fem::LoadType::Force;
      l.magnitude = 100.0;
      l.direction = glm::dvec3(0, 0, -1);
    } else
      continue;
    l.face = {body.createdBy, name};
    s.loads.push_back(l);
  }
  return s;
}

double SecondsSince(std::chrono::steady_clock::time_point t0) {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0)
      .count();
}

} // namespace

TEST_CASE("A thin skin is refused before Netgen starts, naming the wall",
          "[fem][meshestimate]") {
  // A 1.2 mm skin over half a square metre. Netgen meshes it one element
  // through, so its count goes as its area over the size squared, and a
  // static solve takes kStaticSolveBytesPerTet an element.
  SECTION("a run: the solve's assembly does not fit") {
    Document doc;
    fem::Study s = SkinStudy(doc, 1000.0, 500.0, 1.2, 5.0);
    fem::StudyPlan plan;
    std::string err;
    REQUIRE(fem::PlanStudy(doc, s, plan, &err));
    REQUIRE(plan.bodies.size() == 1);
    // ~140 k tets: ~0.4 GB to mesh, which fits, and ~1.2 GB to solve.
    plan.bodies[0].settings.availableBytes = 1'000'000'000ull; // 1 GB
    const std::size_t runs = fem::NetgenRuns();
    const auto t0 = std::chrono::steady_clock::now();
    fem::StudyJobInput input;
    CHECK_FALSE_RUN(fem::MeshPlannedStudy(plan, input, &err));
    INFO(err);
    CHECK(fem::NetgenRuns() == runs); // Netgen was never handed the shape
    CHECK(SecondsSince(t0) < 1.0);
    CHECK_THAT(err, ContainsSubstring("body 'Skin'"));
    CHECK_THAT(err, ContainsSubstring("for the static solve to assemble"));
    CHECK_THAT(err, ContainsSubstring("this instance has 1.0 GB"));
    CHECK_THAT(err, ContainsSubstring("its walls are 1.20 mm"));
    CHECK_THAT(err, ContainsSubstring("over 0.50 m2"));
    CHECK_THAT(err, ContainsSubstring("1.20 mm at the thinnest"));
    CHECK_THAT(err, ContainsSubstring("one element through"));
    // It names the shell model that solves such a wall.
    CHECK_THAT(err, ContainsSubstring("set_sim_geometry {shells"));
  }
  SECTION("a mesh alone: the mesh does not fit") {
    Document doc;
    fem::Study s = SkinStudy(doc, 1000.0, 500.0, 1.2, 2.0);
    fem::MeshPlan plan;
    std::string err;
    REQUIRE(fem::PlanStudyMesh(doc, s, plan, &err));
    REQUIRE(plan.bodies.size() == 1);
    plan.bodies[0].settings.availableBytes = 2'000'000'000ull; // 2 GB
    const std::size_t runs = fem::NetgenRuns();
    const auto t0 = std::chrono::steady_clock::now();
    std::vector<fem::StudyBodyMesh> meshes;
    CHECK_FALSE_RUN(fem::MeshPlanned(plan, meshes, &err));
    INFO(err);
    CHECK(fem::NetgenRuns() == runs);
    CHECK(SecondsSince(t0) < 1.0);
    CHECK_THAT(err, ContainsSubstring("GB to mesh, and this instance has "
                                      "2.0 GB"));
    CHECK_THAT(err, ContainsSubstring("its walls are 1.20 mm"));
    CHECK_THAT(err, ContainsSubstring("the mesh size (2 mm) sets the count"));
    // The estimate's own numbers: the wall under the size, a million tets.
    const fem::MeshEstimate e =
        fem::EstimateMesh(plan.bodies[0].shape, plan.bodies[0].settings);
    CHECK(e.tets > 5e5);
    CHECK(std::abs(e.meanWallMm - 1.2) < 0.01);
    CHECK(std::abs(e.thinnestMm - 1.2) < 1e-6);
    CHECK(e.wallSizeMm > 0.0);
  }
}

TEST_CASE("check_study lists a mesh the instance cannot hold",
          "[fem][meshestimate][check]") {
  // Ten square metres of 1.2 mm skin at 2 mm: no machine holds it,
  // whatever this one has. Nothing is meshed.
  const MemoryRefusalExpected expected;
  Document doc;
  fem::Study s = SkinStudy(doc, 4000.0, 2500.0, 1.2, 2.0);
  const std::size_t runs = fem::NetgenRuns();
  const std::vector<fem::StudyProblem> problems = fem::CheckStudy(doc, s);
  CHECK(fem::NetgenRuns() == runs);
  REQUIRE(problems.size() == 1);
  CHECK(problems[0].code == "mesh_memory");
  CHECK(problems[0].body == "Skin");
  CHECK_THAT(problems[0].message, ContainsSubstring("its walls are 1.20 mm"));
}

TEST_CASE("A static solve that will not fit is refused before it assembles",
          "[fem][meshestimate]") {
  MEMORY_CEILING(0.15, 6800, 1100);
#ifndef HAVE_NETGEN
  SKIP("built without Netgen: no study mesh");
#endif
  Document doc;
  fem::Study s = SkinStudy(doc, 60.0, 20.0, 5.0, 4.0);
  fem::StudyJobInput input;
  std::string err;
  REQUIRE_RUN(fem::PrepareStudy(doc, s, input, &err));
  const std::size_t tets = input.bodies[0].mesh.tets.size();
  fem::SolveOptions options;
  // Under what its assembly needs, over what its mesh took.
  options.availableBytes = fem::kStaticSolveBytesPerTet * tets / 2;
  fem::StudyRuntime rt;
  CHECK_FALSE_RUN(fem::SolvePreparedStudy(input, rt, &err, options));
  INFO(err);
  CHECK_THAT(err, ContainsSubstring("a static solve of " +
                                    std::to_string(tets) + " elements"));
  CHECK_THAT(err, ContainsSubstring("to assemble its stiffness"));
  // And with room, it solves.
  options.availableBytes = 4'000'000'000ull;
  err.clear();
  const bool solved = fem::SolvePreparedStudy(input, rt, &err, options);
  INFO(err);
  CHECK(solved);
}

TEST_CASE("A part that fits is meshed, with its estimate beside its counts",
          "[fem][meshestimate]") {
#ifndef HAVE_NETGEN
  SKIP("built without Netgen: no study mesh");
#endif
  CADShape box = CADKernel::Instance().CreateBox(40, 20, 10);
  fem::MeshSettings ms;
  ms.maxSize = 3.0;
  ms.availableBytes = 4'000'000'000ull;
  const std::size_t runs = fem::NetgenRuns();
  std::string err;
  auto mesh = fem::MeshWithinMemory(box.GetShape(), ms, &err);
  INFO(err);
  REQUIRE(mesh.has_value());
  CHECK(fem::NetgenRuns() == runs + 1);
  const double made = static_cast<double>(mesh->stats.tetCount);
  CHECK(mesh->stats.estimate.tets > made / 1.5);
  CHECK(mesh->stats.estimate.tets < made * 1.5);
  CHECK(mesh->stats.surfaceEstimate.fromSurface);
  CHECK(mesh->stats.surfaceEstimate.tets > made / 1.5);
  CHECK(mesh->stats.surfaceEstimate.tets < made * 1.5);
  CHECK(mesh->stats.availableBytes == ms.availableBytes);
}

TEST_CASE("The volume phase is not started past the limit the surface "
          "mesh gives",
          "[fem][meshestimate]") {
#ifndef HAVE_NETGEN
  SKIP("built without Netgen: no study mesh");
#endif
  // Mesh() itself, handed the walls and a limit the surface estimate is
  // past: Netgen meshes the surface, and stops there.
  CADShape skin = Skin(1.0);
  fem::MeshSettings ms;
  ms.maxSize = 5.0;
  ms.walls = std::make_shared<const fem::MeshWalls>(
      fem::MeasureWalls(skin.GetShape()));
  ms.availableBytes = 10'000'000ull; // 10 MB
  std::string err;
  const std::size_t runs = fem::NetgenRuns();
  auto mesh = fem::Mesh(skin.GetShape(), ms, &err);
  INFO(err);
  CHECK_FALSE(mesh.has_value());
  CHECK(fem::NetgenRuns() == runs + 1);
  CHECK_THAT(err, ContainsSubstring("surface triangles Netgen made"));
  CHECK_THAT(err, ContainsSubstring("its walls are 1.0"));
}

TEST_CASE("The estimate holds against Netgen on walls it was fitted on",
          "[fem][meshestimate]") {
#ifndef HAVE_NETGEN
  SKIP("built without Netgen: no study mesh");
#endif
  // A few of the calibration set, small enough for the suite: every
  // predicted tet count within a factor of 1.5 of Netgen's, before the
  // surface phase and after it, and the peak bytes within 2.
  struct Case {
    const char* what;
    CADShape shape;
    double size;
  };
  const Case cases[] = {
      {"plate 1 mm at 3 mm", Plate(1), 3},
      {"plate 2 mm at 2 mm", Plate(2), 2},
      {"tube 1 mm at 3 mm", Tube(1), 3},
      {"tube 1 mm at 10 mm (its curvature sets the size)", Tube(1), 10},
      {"skin 1 mm at 3 mm", Skin(1), 3},
      {"skin 2 mm at 2 mm", Skin(2), 2},
  };
  for (const Case& c : cases) {
    fem::MeshSettings ms;
    ms.maxSize = c.size;
    ms.availableBytes = 8'000'000'000ull;
    const Measured m = MeshMeasured(c.shape.GetShape(), ms);
    INFO(c.what << ": " << m.error);
    REQUIRE(m.mesh.has_value());
    const fem::FemMesh::Stats& st = m.mesh->stats;
    const double made = static_cast<double>(st.tetCount);
    INFO("made " << made << ", estimated " << st.estimate.tets
                 << ", from the surface " << st.surfaceEstimate.tets
                 << "; peak " << m.peakBytes << " B, estimated "
                 << st.estimate.bytes);
    CHECK(st.estimate.tets > made / 1.5);
    CHECK(st.estimate.tets < made * 1.5);
    CHECK(st.surfaceEstimate.tets > made / 1.5);
    CHECK(st.surfaceEstimate.tets < made * 1.5);
    // The peak bytes within a factor of two, where the mesh and not the
    // process's base sets them. A budget of the build that ships: ASan's
    // redzones and quarantine double a sanitized one's peak. Read from
    // /proc (VmHWM, reset through clear_refs), so only Linux measures it.
#if defined(__linux__)
    if (made > 6000) {
      CHECK_COST(static_cast<double>(st.estimate.bytes) > m.peakBytes / 2.0);
      CHECK_COST(static_cast<double>(st.estimate.bytes) < m.peakBytes * 2.0);
    }
#endif
  }
}

TEST_CASE("The instance's memory is its cgroup's when it runs under one",
          "[fem][meshestimate]") {
  namespace fs = std::filesystem;
  const fs::path root = fs::temp_directory_path() /
                        ("lobole-cgroup-" + std::to_string(::getpid()));
  fs::remove_all(root);
  const fs::path proc = root / "proc", cg = root / "cgroup";
  fs::create_directories(proc / "self");
  const fs::path scope = cg / "user.slice" / "user-1000.slice" / "run-r1.scope";
  fs::create_directories(scope);
  const auto write = [](const fs::path& p, const std::string& text) {
    std::ofstream(p) << text;
  };
  write(proc / "meminfo", "MemTotal:       32000000 kB\n"
                          "MemFree:         9000000 kB\n"
                          "MemAvailable:   16000000 kB\n");
  write(proc / "self" / "cgroup",
        "0::/user.slice/user-1000.slice/run-r1.scope\n");
  // No cgroup limit anywhere: the machine's MemAvailable.
  CHECK(fem::AvailableMemoryBytesUnder(proc.string(), cg.string()) ==
        16000000ull * 1024);
  // systemd-run -p MemoryMax=8G: 8 GB less what the scope uses, its
  // inactive file cache given back.
  write(scope / "memory.max", "8589934592\n");
  write(scope / "memory.current", "1500000000\n");
  write(scope / "memory.stat", "anon 900000000\nfile 600000000\n"
                               "inactive_file 500000000\n");
  CHECK(fem::AvailableMemoryBytesUnder(proc.string(), cg.string()) ==
        8589934592ull - 1000000000ull);
  // A tighter limit further up is the one that binds; "max" is none.
  write(cg / "user.slice" / "memory.max", "max\n");
  write(cg / "user.slice" / "user-1000.slice" / "memory.max", "3000000000\n");
  write(cg / "user.slice" / "user-1000.slice" / "memory.current",
        "2000000000\n");
  CHECK(fem::AvailableMemoryBytesUnder(proc.string(), cg.string()) ==
        1000000000ull);
  // The most it may ever use: the tightest limit, whatever is used of it.
  CHECK(fem::MemoryCeilingBytesUnder(proc.string(), cg.string()) ==
        3000000000ull);
  CHECK(fem::MemoryCeilingBytesUnder(proc.string(), root.string()) ==
        32000000ull * 1024);
  // And the machine's when it has less than any cgroup leaves.
  write(proc / "meminfo", "MemAvailable:     500000 kB\n");
  CHECK(fem::AvailableMemoryBytesUnder(proc.string(), cg.string()) ==
        500000ull * 1024);
  fs::remove_all(root);
  // This process's own: a number, whatever it runs under.
  CHECK(fem::AvailableMemoryBytes() > 0);
}

TEST_CASE("calibrate the mesh estimate on a BREP file",
          "[.][mesh-calibrate-brep]") {
  // LOBOLE_CALIBRATE_BREP=<file> LOBOLE_CALIBRATE_SIZES=20,10: the walls,
  // the estimate, and the surface Netgen makes at each size (the volume
  // phase is not started: LOBOLE_CALIBRATE_VOLUME=1 runs it too). Run under
  // a MemoryMax scope.
  const char* path = std::getenv("LOBOLE_CALIBRATE_BREP");
  if (path == nullptr)
    SKIP("LOBOLE_CALIBRATE_BREP is not set");
  TopoDS_Shape shape;
  BRep_Builder builder;
  REQUIRE(BRepTools::Read(shape, path, builder));
  const auto walls =
      std::make_shared<const fem::MeshWalls>(fem::MeasureWalls(shape));
  std::printf("V %.0f mm3, S %.0f mm2, 2V/S %.3f mm, thinnest %.3f mm at %s, "
              "%zu faces\n",
              walls->volumeMm3, walls->areaMm2, walls->MeanWallMm(),
              walls->thinnestMm, walls->thinnestAt.c_str(),
              walls->faceAreaMm2.size());
  const bool volume = std::getenv("LOBOLE_CALIBRATE_VOLUME") != nullptr;
  std::string sizes = std::getenv("LOBOLE_CALIBRATE_SIZES")
                          ? std::getenv("LOBOLE_CALIBRATE_SIZES")
                          : "20";
  for (size_t at = 0; at < sizes.size();) {
    size_t comma = sizes.find(',', at);
    if (comma == std::string::npos)
      comma = sizes.size();
    const double size = std::stod(sizes.substr(at, comma - at));
    at = comma + 1;
    fem::MeshSettings ms;
    ms.maxSize = size;
    ms.walls = walls;
    const fem::MeshEstimate e = fem::EstimateFromWalls(*walls, size);
    ms.availableBytes = volume ? 1'000'000'000'000ull : 1;
    const Measured m = [&] {
#if defined(__GLIBC__)
      malloc_trim(0);
#endif
      {
        std::ofstream("/proc/self/clear_refs") << "5";
      }
      const uint64_t before = Resident().first;
      const auto t0 = std::chrono::steady_clock::now();
      Measured r;
      r.mesh = fem::Mesh(shape, ms, &r.error);
      r.seconds =
          std::chrono::duration<double>(std::chrono::steady_clock::now() - t0)
              .count();
      const uint64_t hwm = Resident().second;
      r.peakBytes = hwm > before ? hwm - before : 0;
      return r;
    }();
    std::printf(
        "size %.1f: estimate %.0f tets; peak %.1f MB in %.1f s; %s\n", size,
        e.tets, m.peakBytes / 1e6, m.seconds,
        m.mesh
            ? ("made " + std::to_string(m.mesh->stats.tetCount) +
               " tets, from the surface " +
               std::to_string(m.mesh->stats.surfaceEstimate.tets) + " (" +
               std::to_string(m.mesh->stats.surfaceEstimate.surfaceTriangles) +
               " triangles)")
                  .c_str()
            : m.error.c_str());
    std::fflush(stdout);
  }
}

TEST_CASE("calibrate the mesh estimate", "[.][mesh-calibrate]") {
  // One row a wall and a size: the table at the estimate's constants
  // (FemMesher.cpp). Run under a MemoryMax scope; a case the estimate puts
  // past 1.5M tets is skipped rather than risked.
  std::printf("%-6s %5s %6s %10s %10s %10s %9s %9s %7s\n", "shape", "t", "h",
              "est", "surf_est", "tets", "nodes", "peak_MB", "secs");
  const char* only = std::getenv("LOBOLE_CALIBRATE_KIND");
  for (const char* kind : {"plate", "tube", "skin", "block"})
    for (double t : {0.5, 1.0, 2.0, 5.0, 10.0}) {
      if (only != nullptr && std::string(only) != kind)
        continue;
      // A block: the plate 10 mm thick, meshed finer than its wall.
      if (std::string(kind) == "block") {
        if (t != 10.0)
          continue;
        for (double k : {0.5, 0.3, 0.2, 0.12}) {
          fem::MeshSettings ms;
          ms.maxSize = k * t;
          ms.availableBytes = 8'000'000'000ull;
          const Measured m = MeshMeasured(Plate(t).GetShape(), ms);
          if (!m.mesh)
            continue;
          std::printf("%-6s %5.1f %6.1f %10.0f %10.0f %10zu %9zu %9.1f %7.2f\n",
                      kind, t, k * t, m.mesh->stats.estimate.tets,
                      m.mesh->stats.surfaceEstimate.tets,
                      m.mesh->stats.tetCount, m.mesh->stats.nodeCount,
                      m.peakBytes / 1e6, m.seconds);
          std::fflush(stdout);
        }
        continue;
      }
      if (std::string(kind) != "plate" && t > 5.0)
        continue; // a 15 mm tube cannot have a 10 mm wall and a bore worth it
      const CADShape shape = std::string(kind) == "plate"  ? Plate(t)
                             : std::string(kind) == "tube" ? Tube(t)
                                                           : Skin(t);
      for (double k : {1.0, 3.0, 10.0, 20.0}) {
        fem::MeshSettings ms;
        ms.maxSize = k * t;
        ms.availableBytes = 8'000'000'000ull;
        const fem::MeshEstimate e = fem::EstimateMesh(shape.GetShape(), ms);
        if (e.tets > 1.5e6) {
          std::printf("%-6s %5.1f %6.1f %10.0f skipped\n", kind, t, k * t,
                      e.tets);
          continue;
        }
        const Measured m = MeshMeasured(shape.GetShape(), ms);
        if (!m.mesh) {
          std::printf("%-6s %5.1f %6.1f failed: %s\n", kind, t, k * t,
                      m.error.c_str());
          continue;
        }
        std::printf("%-6s %5.1f %6.1f %10.0f %10.0f %10zu %9zu %9.1f %7.2f\n",
                    kind, t, k * t, m.mesh->stats.estimate.tets,
                    m.mesh->stats.surfaceEstimate.tets, m.mesh->stats.tetCount,
                    m.mesh->stats.nodeCount, m.peakBytes / 1e6, m.seconds);
        std::fflush(stdout);
      }
    }
}

TEST_CASE("calibrate the static solve's memory", "[.][solve-calibrate]") {
  // A plate clamped along one edge and pushed at the other, meshed at
  // sizes from coarse to fine: the static solve's peak over its tet count
  // (the solve alone; the mesh is made first). Run under a MemoryMax scope.
  std::printf("%6s %10s %10s %9s %9s %7s %s\n", "h", "tets", "nodes", "peak_MB",
              "B/tet", "secs", "solver");
  const char* env = std::getenv("LOBOLE_CALIBRATE_SIZES");
  std::string sizes = env ? env : "4,2,1.2";
  for (size_t at = 0; at < sizes.size();) {
    size_t comma = sizes.find(',', at);
    if (comma == std::string::npos)
      comma = sizes.size();
    const double size = std::stod(sizes.substr(at, comma - at));
    at = comma + 1;
    Document doc;
    auto plate =
        std::make_unique<BoxFeature>("Plate", glm::dvec3(0), 60.0, 60.0, 4.0);
    plate->SetMaterial("steel");
    doc.AddFeature(std::move(plate));
    const Body& body = doc.GetBodies()[0];
    fem::Study s = NewStudy(doc);
    s.meshSize = size;
    for (const auto& [index, name] : body.elementMap.names) {
      const auto info = Measure::DescribeFaceAt(body, index);
      if (!info || info->kind != "plane")
        continue;
      fem::Load l;
      l.id = doc.AllocateId();
      if (std::abs(info->centroid.x) < 1e-6)
        l.type = fem::LoadType::Fixed;
      else if (std::abs(info->centroid.x - 60.0) < 1e-6) {
        l.type = fem::LoadType::Force;
        l.magnitude = 100.0;
        l.direction = glm::dvec3(0, 0, -1);
      } else
        continue;
      l.face = {body.createdBy, name};
      s.loads.push_back(l);
    }
    fem::StudyJobInput input;
    std::string err;
    REQUIRE_RUN(fem::PrepareStudy(doc, s, input, &err));
    const size_t tets = input.bodies[0].mesh.tets.size();
    const size_t nodes = input.bodies[0].mesh.nodes.size();
#if defined(__GLIBC__)
    malloc_trim(0);
#endif
    {
      std::ofstream("/proc/self/clear_refs") << "5";
    }
    const uint64_t before = Resident().first;
    const auto t0 = std::chrono::steady_clock::now();
    fem::StudyRuntime rt;
    const bool ok = fem::SolvePreparedStudy(input, rt, &err);
    const double secs =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - t0)
            .count();
    const uint64_t hwm = Resident().second;
    const uint64_t peak = hwm > before ? hwm - before : 0;
    std::printf("%6.2f %10zu %10zu %9.1f %9.0f %7.1f %s\n", size, tets, nodes,
                peak / 1e6, static_cast<double>(peak) / tets, secs,
                ok ? rt.solver.c_str() : err.c_str());
    std::fflush(stdout);
  }
}
