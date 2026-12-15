// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// What a blend, a shell or a direct edit may leave: no tolerance reaching a
// face or edge it does not bound, and no gap its tolerances close that it
// opened (docs/modeling/README.md#a-blend-that-leaves-a-gap-is-refused).
// Each case is an action-matrix row whose result was measured defective:
// the body it acted on is the fixture, and the test holds the feature to
// refusing it and, where a size fits, to that size's result being sound.
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "TestPaths.h"
#include "core/ElementHistory.h"
#include "core/Feature.h"
#include "core/Measure.h"
#include "core/features/DeleteFaceFeature.h"
#include "core/features/FilletFeature.h"
#include "core/features/OffsetFaceFeature.h"
#include "core/features/ShellFeature.h"

#include <BRepTools.hxx>
#include <BRep_Builder.hxx>

#include <filesystem>
#include <memory>
#include <vector>

namespace fs = std::filesystem;
using Catch::Matchers::ContainsSubstring;

namespace {

Body Fixture(const char* file) {
  TopoDS_Shape shape;
  BRep_Builder b;
  REQUIRE(
      BRepTools::Read(shape,
                      (fs::path(TestSourceDir()) / "tests/fixtures/occ" / file)
                          .string()
                          .c_str(),
                      b));
  Body body;
  body.name = "Body";
  body.createdBy = 1;
  body.shape = CADShape(shape);
  topo::NamePrimitiveElements(body.shape, "1", body.elementMap);
  return body;
}

std::string FaceName(const Body& body, int index) {
  const std::string* name = body.elementMap.NameOf(index);
  REQUIRE(name != nullptr);
  return *name;
}

std::string EdgeName(const Body& body, int index) {
  const std::string* name = body.elementMap.EdgeNameOf(index);
  REQUIRE(name != nullptr);
  return *name;
}

// The feature run on `base`: whether it built, and the body after.
struct Ran {
  bool built = false;
  Body body;
};

Ran Run(const Body& base, Feature& feature) {
  std::vector<Body> bodies{base};
  std::vector<std::unique_ptr<Feature>> none;
  RegenContext ctx{bodies, none, 0};
  Ran out;
  out.built = feature.Execute(ctx);
  REQUIRE(bodies.size() == 1);
  out.body = bodies[0];
  return out;
}

// A result to keep: valid, touching nothing it does not bound, and no gap
// opened past the floor.
void CheckSound(const Body& before, const Body& after) {
  CHECK(Measure::InvalidReasons(after.shape).empty());
  CHECK(Measure::LooseGap(after.shape).empty());
  CHECK(Measure::ToleranceGrowth({before.shape}, {after.shape}).empty());
}

} // namespace

TEST_CASE("A shell that keeps an opened floor as a lid of no thickness is "
          "refused",
          "[shell][builder_gap]") {
  // reference/19-shell-box, its inner floor opened by a 0.2 mm wall: the
  // offset builder kept the floor and put the hollow's ceiling on it, two
  // faces on one plane (the floor's corners lie on the ceiling, reach 0). A
  // STEP round trip and a box cut through the corner kept it
  // self-intersecting.
  const Body box = Fixture("shell-floor-between-walls.brep");
  ShellFeature shell("Sh", 1, {ElementRef{1, FaceName(box, 10)}}, 0.2);
  const Ran ran = Run(box, shell);
  CHECK_FALSE(ran.built);
  CHECK_THAT(shell.GetError(), ContainsSubstring("crosses itself"));
  CHECK(ran.body.shape.Volume() == box.shape.Volume());
}

TEST_CASE("An offset face that leaves an edge a micrometre long is refused",
          "[direct_edit][builder_gap]") {
  // fuzz/19's face moved 1 mm out: two edges 0.000255 mm long, each on a
  // face it does not bound; a box cut through them and the STEP round trip
  // were self-intersecting.
  const Body body = Fixture("offset-face-sliver.brep");
  OffsetFaceFeature offset("Off", 1, {ElementRef{1, FaceName(body, 5)}}, 1.0);
  const Ran ran = Run(body, offset);
  CHECK_FALSE(ran.built);
  CHECK_THAT(offset.GetError(), ContainsSubstring("crosses itself"));
}

TEST_CASE("A deleted face that leaves an edge a micrometre long is refused",
          "[direct_edit][builder_gap]") {
  // fuzz/37's face deleted: an edge 0.00027 mm long, two vertices that far
  // apart within each other's tolerance; a box cut there was
  // self-intersecting.
  const Body body = Fixture("delete-face-sliver.brep");
  DeleteFaceFeature del("Del", 1, {ElementRef{1, FaceName(body, 2)}});
  const Ran ran = Run(body, del);
  CHECK_FALSE(ran.built);
  CHECK_THAT(del.GetError(), ContainsSubstring("crosses itself"));
}

TEST_CASE("A round of a twisted extrude that leaves an edge under a "
          "micrometre is refused, and the size that fits is sound",
          "[fillet][builder_gap]") {
  // golden v168-twist-extrude's herringbone, an edge rounded 0.4: an edge
  // 6e-7 mm long whose vertices' 5e-4 mm tolerance reach a face they do not
  // bound; the STEP round trip was self-intersecting.
  const Body body = Fixture("fillet-twist-micro-edge.brep");
  FilletFeature fillet("F", {ElementRef{1, EdgeName(body, 6)}}, 0.4);
  const Ran ran = Run(body, fillet);
  REQUIRE_FALSE(ran.built);
  CHECK_THAT(fillet.GetError(), ContainsSubstring("crosses itself"));
  const std::optional<FitHint>& fit = fillet.GetFitHint();
  REQUIRE(fit);
  if (fit->fitsMm) {
    FilletFeature fits("F", {ElementRef{1, EdgeName(body, 6)}}, *fit->fitsMm);
    const Ran ok = Run(body, fits);
    REQUIRE(ok.built);
    CheckSound(body, ok.body);
  }
}

TEST_CASE("A round that leaves its end open by a gap is refused, and the "
          "size that fits is sound",
          "[fillet][builder_gap]") {
  // fuzz/31, an edge rounded 1.118: the builder left four vertices whose
  // edges miss each other by 0.44 mm, covered by a 0.88 mm tolerance; the
  // body re-read from its STEP export had lost 57 % of its volume, its mesh
  // 2 %.
  const Body body = Fixture("fillet-open-end.brep");
  FilletFeature fillet("F", {ElementRef{1, EdgeName(body, 15)}}, 1.118034);
  const Ran ran = Run(body, fillet);
  REQUIRE_FALSE(ran.built);
  CHECK_THAT(fillet.GetError(), ContainsSubstring("close a gap of 0.44"));
  // No smaller radius builds there; a larger one does, and is sound.
  const std::optional<FitHint>& fit = fillet.GetFitHint();
  REQUIRE(fit);
  REQUIRE(fit->fitsMm);
  FilletFeature fits("F", {ElementRef{1, EdgeName(body, 15)}}, *fit->fitsMm);
  const Ran ok = Run(body, fits);
  REQUIRE(ok.built);
  CheckSound(body, ok.body);
  CHECK(Measure::RealGapMm(ok.body.shape) < Measure::kGrowthWarnMm);
}

TEST_CASE("A chamfer that leaves its end open by a gap is refused",
          "[fillet][builder_gap]") {
  // fuzz/38, an edge chamfered 0.4355: a gap of 0.159 mm; a box cut through
  // it built an invalid solid.
  const Body body = Fixture("chamfer-open-end.brep");
  FilletFeature chamfer("C", {ElementRef{1, EdgeName(body, 50)}}, 0.435503,
                        EdgeBlendOp::Chamfer);
  const Ran ran = Run(body, chamfer);
  REQUIRE_FALSE(ran.built);
  CHECK_THAT(chamfer.GetError(), ContainsSubstring("close a gap of 0.159"));
  const std::optional<FitHint>& fit = chamfer.GetFitHint();
  REQUIRE(fit);
  REQUIRE(fit->fitsMm);
  CHECK(*fit->fitsMm < 0.435503);
  {
    FilletFeature fits("C", {ElementRef{1, EdgeName(body, 50)}}, *fit->fitsMm,
                       EdgeBlendOp::Chamfer);
    const Ran ok = Run(body, fits);
    REQUIRE(ok.built);
    CheckSound(body, ok.body);
  }
}
