// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#ifdef HAVE_CAM

// CAM on a mesh body (docs/cam/setup.md#mesh-bodies): the surface passes cut
// a part that is only triangles -- a relief, a sculpt, a scan -- and every
// op that follows a face or an edge refuses it by name.

#include "cad/CADKernel.h"
#include "cam_fixtures.h"
#include "core/cam/CamNames.h"
#include "core/cam/CamPost.h"
#include "core/cam/CamSurfaceStore.h"
#include "core/cam/CamToolpath.h"
#include "core/cam/CamVerify.h"
#include "core/mesh/TriMesh.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;

namespace {

constexpr double kR = 18.0; // the dome's radius

CADShape DomeShape() {
  CADShape s = CADKernel::Instance().CreateSphere(glm::vec3(0.0f), kR);
  const CADShape below = CADKernel::Instance().CreateBox(
      glm::vec3(-kR - 1.0f, -kR - 1.0f, -kR - 1.0f),
      glm::vec3(kR + 1.0f, kR + 1.0f, 0.0f));
  return s.Difference(below);
}

// The shape's own triangles, welded into a mesh body: what an STL export of
// it would import as.
std::shared_ptr<const mesh::TriMesh> MeshOf(const CADShape& shape,
                                            double deflection) {
  const CADShape::Mesh m = shape.GenerateMeshDetached(deflection);
  std::vector<glm::dvec3> soup;
  soup.reserve(m.indices.size());
  for (const uint32_t i : m.indices)
    soup.emplace_back(m.vertices[i].position);
  return std::make_shared<const mesh::TriMesh>(mesh::FromSoup(soup, 1e-6));
}

Body MeshBody(std::shared_ptr<const mesh::TriMesh> m, const char* name,
              uint64_t createdBy = 1) {
  Body b;
  b.name = name;
  b.createdBy = createdBy;
  b.mesh = std::move(m);
  return b;
}

cam::Tool Ball(double d, int number) {
  cam::Tool t;
  t.number = number;
  t.diameter = d;
  t.type = cam::ToolType::Ball;
  t.feedCut = 600.0;
  t.feedPlunge = 200.0;
  t.spindleRpm = 12000.0;
  return t;
}

cam::Setup DomeSetup() {
  cam::Setup setup = BasicSetup();
  setup.safeZ = kR + 6.0;
  setup.tools[0] = Ball(6.0, 1);
  setup.stock.margin = {1.0, 1.0, 0.0};
  setup.stock.bottomMargin = 0.0;
  return setup;
}

cam::Operation Finish(double top) {
  cam::Operation op;
  op.id = 1;
  op.type = cam::OpType::SurfaceParallel;
  op.toolNumber = 1;
  op.topZ = top;
  op.bottomZ = 0.0;
  op.stepover = 0.12;
  op.sampleStep = 0.4;
  return op;
}

struct Cut {
  std::vector<cam::Toolpath> paths;
  std::string gcode;
};

Cut Generate(const cam::Setup& setup, const std::vector<Body>& bodies) {
  Cut c;
  c.paths = cam::GenerateAll(setup, bodies);
  REQUIRE(c.paths.size() == setup.operations.size());
  for (const cam::Toolpath& p : c.paths) {
    INFO(p.error);
    REQUIRE(p.error.empty());
    REQUIRE(p.moves.size() > 100);
  }
  std::string error;
  INFO(error);
  REQUIRE(cam::PostProcess("mach3", setup, c.paths, {}, c.gcode, &error));
  return c;
}

double CutLength(const std::vector<cam::Toolpath>& paths) {
  double sum = 0.0;
  for (const cam::Toolpath& p : paths)
    for (size_t i = 1; i < p.moves.size(); i++)
      if (p.moves[i].kind != cam::Move::Kind::Rapid)
        sum += glm::distance(p.moves[i - 1].to, p.moves[i].to);
  return sum;
}

} // namespace

TEST_CASE("a dome as a mesh body is cut as the B-Rep dome is",
          "[cam][surface][mesh_body]") {
  // The same part twice, as faces and as its own triangles. The passes run
  // over the same silhouette and drop onto the same surface to within the
  // facets' chord, and the program the mesh made does not gouge the TRUE
  // dome: the triangles are inside the sphere they were cut from.
  const CADShape dome = DomeShape();
  REQUIRE(dome.IsValid());
  std::vector<Body> brep(1);
  brep[0].name = "Dome";
  brep[0].shape = dome;
  const auto m = MeshOf(dome, 0.01);
  REQUIRE(m->Closed());
  const std::vector<Body> meshed{MeshBody(m, "Dome mesh")};

  cam::Setup setup = DomeSetup();
  setup.operations.push_back(Finish(kR));
  const Cut a = Generate(setup, brep);
  const Cut b = Generate(setup, meshed);

  const double la = CutLength(a.paths), lb = CutLength(b.paths);
  INFO("cut length " << la << " (B-Rep) vs " << lb << " (mesh)");
  CHECK(std::abs(la - lb) < 0.03 * la);

  const cam::Verdict own = cam::VerifyGcode(b.gcode, setup, meshed, 0.5);
  INFO("gouge on its own surface " << own.maxGouge);
  CHECK_THAT(own.maxGouge, WithinAbs(0.0, 1e-9));
  const cam::Verdict truth = cam::VerifyGcode(b.gcode, setup, brep, 0.5);
  INFO("gouge on the true dome " << truth.maxGouge << " at " << truth.gougeAt.x
                                 << ", " << truth.gougeAt.y);
  CHECK(truth.maxGouge < 0.02);
}

TEST_CASE("a mesh body roughs in layers and keeps its skin",
          "[cam][surface][mesh_body]") {
  const auto m = MeshOf(DomeShape(), 0.01);
  const std::vector<Body> meshed{MeshBody(m, "Dome mesh")};
  cam::Setup setup = DomeSetup();
  setup.tools[0].type = cam::ToolType::Flat;
  setup.stock.margin = {1.0, 1.0, 2.0};
  cam::Operation rough = Finish(kR + 2.0);
  rough.stepdown = 4.0;
  rough.stepover = 0.45;
  rough.stockToLeave = 0.5;
  setup.operations.push_back(rough);
  const Cut c = Generate(setup, meshed);
  const cam::Verdict v = cam::VerifyGcode(c.gcode, setup, meshed, 0.5);
  INFO("gouge " << v.maxGouge << ", leftover " << v.maxLeftover);
  CHECK_THAT(v.maxGouge, WithinAbs(0.0, 1e-9));
  // A rough leaves stock: its skin, and the steps between its layers.
  CHECK(v.maxLeftover >= 0.5 - 1e-6);
}

TEST_CASE("two mesh parts never share a cache entry",
          "[cam][surface][mesh_body]") {
  // Every shapeless body used to hash 0 into the surface store's key and
  // match every other one in the section memo: the second mesh part would
  // have been handed the first one's cutter-location surface.
  const auto small = MeshOf(DomeShape(), 0.05);
  const auto box = MeshOf(
      CADKernel::Instance().CreateBox(glm::vec3(0.0f), glm::vec3(30.0f)), 0.05);
  const std::vector<Body> a{MeshBody(small, "a")}, b{MeshBody(box, "a")};
  CHECK(cam::BodiesContentKey(a) != cam::BodiesContentKey(b));
  CHECK(cam::BodiesContentKey(a) ==
        cam::BodiesContentKey({MeshBody(small, "a")}));

  cam::SectionMemoScope memo;
  const std::vector<cam::Loop> la = cam::SectionLoops(a, 5.0);
  const std::vector<cam::Loop> lb = cam::SectionLoops(b, 5.0);
  REQUIRE(la.size() == 1);
  REQUIRE(lb.size() == 1);
  // A circle round the origin and a square from it: different loops.
  CHECK(la[0].pts.size() != lb[0].pts.size());
  CHECK_FALSE(la[0].hole);
}

TEST_CASE("a mesh body's silhouette covers the part and not much more",
          "[cam][surface][mesh_body]") {
  const CADShape dome = DomeShape();
  std::vector<Body> brep(1);
  brep[0].shape = dome;
  const std::vector<Body> meshed{MeshBody(MeshOf(dome, 0.01), "m")};
  const cam::SurfaceRegion exact = cam::WholePartSilhouette(brep);
  const cam::SurfaceRegion mask = cam::WholePartSilhouette(meshed);
  REQUIRE(exact.ok);
  REQUIRE(mask.ok);
  const auto box = [](const cam::SurfaceRegion& r, glm::dvec2& lo,
                      glm::dvec2& hi) {
    lo = glm::dvec2(1e9);
    hi = glm::dvec2(-1e9);
    for (const cam::Loop& l : r.loops)
      for (const glm::dvec2& p : l.pts) {
        lo = glm::min(lo, p);
        hi = glm::max(hi, p);
      }
  };
  glm::dvec2 elo, ehi, mlo, mhi;
  box(exact, elo, ehi);
  box(mask, mlo, mhi);
  // Never short of the part; at most a couple of mask cells past it (the
  // box's diagonal / 2000 a cell: 0.025 mm here).
  const double cell = glm::length(glm::dvec2(2.0 * kR)) / 2000.0;
  for (int k = 0; k < 2; k++) {
    CHECK(mlo[k] <= elo[k] + 1e-6);
    CHECK(mhi[k] >= ehi[k] - 1e-6);
    CHECK(elo[k] - mlo[k] <= 3.0 * cell);
    CHECK(mhi[k] - ehi[k] <= 3.0 * cell);
  }
}

TEST_CASE("a mesh body is refused by every op that follows a face",
          "[cam][mesh_body]") {
  const auto m = MeshOf(DomeShape(), 0.05);
  const std::vector<Body> meshed{MeshBody(m, "Relief", 7)};
  for (const cam::OpTypeRow& row : cam::OpTypes()) {
    INFO(row.name);
    const std::string why = cam::MeshOpRefusal(meshed, row.type, {});
    if (cam::OpTypeHas(row.type, cam::OpField::TakesMesh)) {
      CHECK(why.empty());
    } else {
      CHECK_THAT(why, ContainsSubstring("'Relief' is a mesh"));
      CHECK_THAT(why, ContainsSubstring("surface_parallel"));
    }
  }
  // A pick on it is refused even for a surface pass: there is no face.
  cam::Target pick;
  pick.ref.featureId = 7;
  pick.ref.name = "7/b0/mesh";
  CHECK_THAT(cam::MeshOpRefusal(meshed, cam::OpType::SurfaceParallel, {pick}),
             ContainsSubstring("Leave the target out"));

  // And derivation says so in its own answer, before the stock.
  cam::Setup setup = DomeSetup();
  const cam::DerivedOp d =
      cam::DeriveOperation(setup, meshed, cam::OpType::Pocket, {}, 1);
  CHECK_THAT(d.why, ContainsSubstring("is a mesh"));
}

TEST_CASE("an open mesh cannot be a job's part, a closed one can",
          "[cam][mesh_body]") {
  const auto closed = MeshOf(DomeShape(), 0.05);
  CHECK(cam::OpenMeshRefusal({MeshBody(closed, "Closed")}).empty());
  // The dome's cap without its floor: one boundary loop round the rim.
  mesh::TriMesh open;
  open.positions = closed->positions;
  for (const auto& t : closed->triangles) {
    const double z = closed->positions[t[0]].z + closed->positions[t[1]].z +
                     closed->positions[t[2]].z;
    if (z > 1e-6)
      open.triangles.push_back(t);
  }
  const auto openMesh = std::make_shared<const mesh::TriMesh>(mesh::FromSoup(
      [&] {
        std::vector<glm::dvec3> soup;
        for (const auto& t : open.triangles)
          for (int c = 0; c < 3; c++)
            soup.push_back(open.positions[t[c]]);
        return soup;
      }(),
      1e-6));
  REQUIRE_FALSE(openMesh->Closed());
  const std::string why = cam::OpenMeshRefusal({MeshBody(openMesh, "Scan")});
  CHECK_THAT(why, ContainsSubstring("'Scan' is open (1 boundary loop"));
  CHECK_THAT(why, ContainsSubstring("Close it"));
}

namespace {
// A closed relief block: a grid of heights over nx by ny cells of `cell` mm,
// four walls down to Z=0 and a floor fanned from its centre, so the floor
// shares the walls' vertices. Hills from a sum of Gaussians and one flat
// pocket sunk 3 mm, as a relief map's lake is.
std::shared_ptr<const mesh::TriMesh> Relief(int nx, int ny, double cell) {
  const auto height = [&](int i, int j) {
    const double x = i * cell, y = j * cell;
    const double w = nx * cell, h = ny * cell;
    double z = 8.0;
    const double hills[][4] = {{0.3, 0.6, 22.0, 0.12},
                               {0.7, 0.3, 15.0, 0.08},
                               {0.55, 0.75, 9.0, 0.05}};
    for (const auto& g : hills) {
      const double dx = (x - g[0] * w) / (g[3] * w);
      const double dy = (y - g[1] * h) / (g[3] * w);
      z += g[2] * std::exp(-0.5 * (dx * dx + dy * dy));
    }
    const double lx = (x - 0.25 * w) / (0.08 * w),
                 ly = (y - 0.25 * h) / (0.05 * w);
    if (lx * lx + ly * ly < 1.0)
      z = 8.0 - 3.0 + 0.5; // a flat pocket below the shore
    return z;
  };
  std::vector<glm::dvec3> soup;
  const auto top = [&](int i, int j) {
    return glm::dvec3(i * cell, j * cell, height(i, j));
  };
  for (int j = 0; j < ny; j++)
    for (int i = 0; i < nx; i++) {
      const glm::dvec3 a = top(i, j), b = top(i + 1, j), c = top(i + 1, j + 1),
                       d = top(i, j + 1);
      soup.insert(soup.end(), {a, b, c, a, c, d});
    }
  std::vector<glm::dvec3> ring; // the rim, anticlockwise from (0,0)
  for (int i = 0; i < nx; i++)
    ring.push_back(top(i, 0));
  for (int j = 0; j < ny; j++)
    ring.push_back(top(nx, j));
  for (int i = nx; i > 0; i--)
    ring.push_back(top(i, ny));
  for (int j = ny; j > 0; j--)
    ring.push_back(top(0, j));
  const glm::dvec3 centre(nx * cell / 2.0, ny * cell / 2.0, 0.0);
  for (size_t k = 0; k < ring.size(); k++) {
    const glm::dvec3 p = ring[k], q = ring[(k + 1) % ring.size()];
    const glm::dvec3 p0(p.x, p.y, 0.0), q0(q.x, q.y, 0.0);
    soup.insert(soup.end(), {p0, q0, q, p0, q, p}); // the wall, outward
    soup.insert(soup.end(), {centre, q0, p0});      // the floor, down
  }
  return std::make_shared<const mesh::TriMesh>(mesh::FromSoup(soup, 1e-6));
}
} // namespace

TEST_CASE("a 200k-triangle relief is roughed, finished and verified",
          "[cam][surface][mesh_body]") {
  // The size the work is for: a relief map's terrain is a mesh of a few
  // hundred thousand triangles, read in under a second, which a face per
  // triangle could not import at all. The whole job goes through the real
  // passes, the real post and the real verifier.
  const auto relief = Relief(300, 330, 0.5); // 150 x 165 mm, ~200k triangles
  REQUIRE(relief->Closed());
  INFO(relief->triangles.size() << " triangles");
  REQUIRE(relief->triangles.size() > 195000);
  const std::vector<Body> bodies{MeshBody(relief, "Relief")};

  cam::Setup setup = BasicSetup();
  cam::Tool flat = Ball(6.0, 1);
  flat.type = cam::ToolType::Flat;
  flat.feedCut = 1500.0;
  setup.tools[0] = flat;
  setup.tools.push_back(Ball(3.0, 2));
  setup.stock.margin = {5.0, 5.0, 1.0};
  setup.stock.bottomMargin = 0.0;
  setup.safeZ = 45.0;
  cam::Operation rough;
  rough.id = 1;
  rough.type = cam::OpType::SurfaceParallel;
  rough.toolNumber = 1;
  rough.topZ = 40.0;
  rough.bottomZ = 2.0; // above the floor: the relief stays in its frame
  rough.stepdown = 4.0;
  rough.stepover = 0.45;
  rough.stockToLeave = 0.4;
  rough.sampleStep = 0.5;
  cam::Operation finish = rough;
  finish.id = 2;
  finish.toolNumber = 2;
  finish.stepdown = 0.0;
  finish.stockToLeave = 0.0;
  finish.stepover = 0.15;
  finish.sampleStep = 0.3;
  setup.operations = {rough, finish};

  const auto t0 = std::chrono::steady_clock::now();
  const Cut c = Generate(setup, bodies);
  const auto t1 = std::chrono::steady_clock::now();
  const cam::Verdict v = cam::VerifyGcode(c.gcode, setup, bodies, 0.25);
  const auto t2 = std::chrono::steady_clock::now();
  std::printf("relief %zu triangles: generate+post %.1f s, verify %.1f s\n",
              relief->triangles.size(),
              std::chrono::duration<double>(t1 - t0).count(),
              std::chrono::duration<double>(t2 - t1).count());
  INFO("gouge " << v.maxGouge << " at " << v.gougeAt.x << ", " << v.gougeAt.y
                << "; leftover " << v.maxLeftover);
  // The tolerance `cam_verify` judges by: a cell and a half of the grid that
  // measured it. A few microns at a vertical wall is the grid, not the cut.
  CHECK(v.maxGouge <= 0.25 * 1.5);
}

TEST_CASE("a relief cut from a blank its own size is not gouged at its edge",
          "[cam][surface][mesh_body]") {
  // A relief is glued up to its own size and held from below, so the stock
  // is the part's footprint and nothing round it: the rough's ring one
  // cutter wide runs outside the blank, and must still not cut the part.
  const auto relief = Relief(120, 100, 0.5); // 60 x 50 mm
  const std::vector<Body> bodies{MeshBody(relief, "Relief")};
  cam::Setup setup = BasicSetup();
  cam::Tool flat = Ball(6.0, 1);
  flat.type = cam::ToolType::Flat;
  setup.tools[0] = flat;
  setup.tools.push_back(Ball(3.0, 2));
  setup.stock.margin = {0.0, 0.0, 1.0};
  setup.stock.bottomMargin = 0.0;
  setup.safeZ = 45.0;
  cam::Operation rough;
  rough.id = 1;
  rough.type = cam::OpType::SurfaceParallel;
  rough.toolNumber = 1;
  rough.topZ = 40.0;
  rough.bottomZ = 0.0;
  rough.stepdown = 4.0;
  rough.stepover = 0.45;
  rough.stockToLeave = 0.4;
  cam::Operation finish = rough;
  finish.id = 2;
  finish.toolNumber = 2;
  finish.stepdown = 0.0;
  finish.stockToLeave = 0.0;
  finish.stepover = 0.15;
  SECTION("rough") { setup.operations = {rough}; }
  SECTION("finish") { setup.operations = {finish}; }
  const Cut c = Generate(setup, bodies);
  const cam::Verdict v = cam::VerifyGcode(c.gcode, setup, bodies, 0.25);
  INFO("gouge " << v.maxGouge << " at " << v.gougeAt.x << ", " << v.gougeAt.y);
  CHECK(v.maxGouge <= 0.25 * 1.5);
}

TEST_CASE("a rough's link between passes does not cut a corner off the part",
          "[cam][surface]") {
  // A blank its own size puts every pass end out in the ring round the
  // part, and the straight cut linking one pass to the next ran past the
  // part's corner at the layer's depth: a sliver off the corner, the full
  // height of the part. Several stepovers and angles, so some link passes
  // within a cutter's radius of a corner whatever the rounding.
  std::vector<Body> bodies(1);
  bodies[0].name = "Block";
  bodies[0].shape = CADKernel::Instance().CreateBox(
      glm::vec3(0.0f), glm::vec3(40.0f, 30.0f, 20.0f));
  for (const double stepover : {0.3, 0.37, 0.45, 0.52})
    for (const double angle : {0.0, 30.0}) {
      cam::Setup setup = BasicSetup();
      cam::Tool flat = Ball(6.0, 1);
      flat.type = cam::ToolType::Flat;
      setup.tools[0] = flat;
      setup.stock.margin = {0.0, 0.0, 1.0};
      setup.stock.bottomMargin = 0.0;
      setup.safeZ = 30.0;
      cam::Operation rough;
      rough.id = 1;
      rough.type = cam::OpType::SurfaceParallel;
      rough.toolNumber = 1;
      rough.topZ = 21.0;
      rough.bottomZ = 0.0;
      rough.stepdown = 7.0;
      rough.stepover = stepover;
      rough.cutAngleDeg = angle;
      setup.operations = {rough};
      const Cut c = Generate(setup, bodies);
      const cam::Verdict v = cam::VerifyGcode(c.gcode, setup, bodies, 0.25);
      INFO("stepover " << stepover << ", angle " << angle << ": gouge "
                       << v.maxGouge << " at " << v.gougeAt.x << ", "
                       << v.gougeAt.y);
      CHECK(v.maxGouge <= 0.25 * 1.5);
    }
}

#endif // HAVE_CAM
