// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "TestIO.h"
#include "core/BlendFit.h"
#include "core/BodyMode.h"
#include "core/Document.h"
#include "core/ElementHistory.h"
#include "core/Feature.h"
#include "core/Measure.h"
#include "core/features/BooleanFeature.h"
#include "core/features/DraftFeature.h"
#include "core/features/FilletFeature.h"
#include "core/features/PatternFeature.h"
#include "core/features/ShellFeature.h"
#include "core/features/SplitFeature.h"
#include "core/io/Serialization.h"

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <Standard_Version.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>

#include <cmath>
#include <filesystem>
#include <set>
#include <vector>

using Catch::Matchers::WithinRel;

namespace {
// Name of the box face whose outward normal is +Z (the "top"): the box spans
// [0,s] on each axis, so the +Z face is the one whose centroid has max z.
// We just enumerate names and pick by resolving — but the test only needs
// *a* face to open, so grab the first.
std::string AnyFace(const Body& b) {
  return b.elementMap.names.begin()->second;
}
} // namespace

TEST_CASE("Shell with an open face hollows a box into a bin", "[shell]") {
  Document doc;
  doc.AddFeature(
      std::make_unique<BoxFeature>("B", glm::vec3(0), 10.0, 10.0, 10.0));
  const uint64_t id = doc.GetFeature(0)->GetId();
  const std::string face = AnyFace(doc.GetBodies()[0]);

  // Open one face of a 10^3 cube, wall 1: cavity is 8x8x9, so the solid is
  // 1000 - 576 = 424 (the same for any single face of a cube, by symmetry).
  doc.AddFeature(std::make_unique<ShellFeature>(
      "Bin", id, std::vector<ElementRef>{ElementRef{id, face}}, 1.0));
  REQUIRE(doc.GetBodies().size() == 1);
  CHECK_THAT(doc.GetBodies()[0].shape.Volume(), WithinRel(424.0, 1e-2));
}

TEST_CASE("Shell without an open face errors", "[shell]") {
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("B", glm::vec3(0), 6, 6, 6));
  const uint64_t id = doc.GetFeature(0)->GetId();
  doc.AddFeature(std::make_unique<ShellFeature>(
      "Sealed", id, std::vector<ElementRef>{}, 1.0));
  CHECK_FALSE(doc.Regenerate());
  CHECK(!doc.GetFeature(1)->GetError().empty());
}

// OCC reports success and hands back the input solid when the wall is too
// thick for the geometry; the feature used to commit that as a silent no-op.
// (Found by the 2026-08-13 clicks-only dogfood, where a shell of a slab with
// a through hole "succeeded" and changed nothing.)
// U10: inputs that are not there yet are refused at COMMIT time, on both
// surfaces — the GUI disables Accept, the RPC throws. Regeneration itself
// stays permissive so an empty tool can still open.
// A draft that reshapes half the body is valid geometry and almost always a
// mistake: 25 degrees sounds modest, but on a 2-unit wall it travels 0.93 —
// four times the 0.25 wall it is tapering, so it cuts through into the shell
// cavity. Found in a real model (scratch/shell_draft.lob), which looked like
// a loft passing through the cut-out.
TEST_CASE("A draft that reshapes the body warns with the numbers",
          "[draft][warning]") {
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("B", glm::vec3(0), 2, 2, 2));
  const uint64_t boxId = doc.GetFeature(0)->GetId();
  const std::string face = AnyFace(doc.GetBodies()[0]);
  doc.AddFeature(std::make_unique<ShellFeature>(
      "S", boxId, std::vector<ElementRef>{ElementRef{boxId, face}}, 0.25));

  // A side face of the shelled body, tapered hard.
  std::string side;
  for (const auto& [index, name] : doc.GetBodies()[0].elementMap.names) {
    glm::dvec3 c, n, u;
    if (doc.GetBodies()[0].shape.FacePlane(index, c, n, u) &&
        std::abs(n.z) < 0.1f) {
      side = name;
      break;
    }
  }
  REQUIRE(!side.empty());
  auto steep = std::make_unique<DraftFeature>(
      "Steep", boxId, std::vector<ElementRef>{ElementRef{boxId, side}}, 25.0);
  DraftFeature* draft = steep.get();
  doc.AddFeature(std::move(steep));
#if OCC_VERSION_HEX < 0x070700
  // Its draft crosses the shell's inner wall here, and is refused for it.
  if (!doc.GetFeature(2)->GetError().empty())
    SKIP("OpenCASCADE 7.6 does not build this draft "
         "(docs/packaging/README.md#opencascade-76)");
#endif
  REQUIRE(doc.GetFeature(2)->GetError().empty()); // valid, just drastic
  CHECK(draft->GetWarning().find("check the angle") != std::string::npos);
  CHECK(draft->GetWarning().find("25") != std::string::npos);

  // A sane angle on the same face says nothing.
  draft->angleDeg = 3.0;
  doc.Regenerate();
  CHECK(draft->GetWarning().empty());
}

TEST_CASE("WhyIncomplete names the missing input", "[u10][incomplete]") {
  FilletFeature blend("F", {}, 0.5);
  CHECK(blend.WhyIncomplete().find("edge") != std::string::npos);
  FilletFeature ready("F", {ElementRef{1, "1/face0;U0"}}, 0.5);
  CHECK(ready.WhyIncomplete().empty());

  DraftFeature draft("D", 1, {}, 5.0);
  CHECK(draft.WhyIncomplete().find("face") != std::string::npos);

  SplitFeature split("S", 0);
  CHECK(split.WhyIncomplete().find("body") != std::string::npos);
  SplitFeature knife("S", 7);
  knife.knife = SplitKnifeKind::Face;
  CHECK(knife.WhyIncomplete().find("face") != std::string::npos);

  BooleanFeature boo("B", 0, 0, BooleanOp::Union);
  CHECK(!boo.WhyIncomplete().empty());
  PatternFeature pat("P", PatternKind::Linear, 0);
  CHECK(!pat.WhyIncomplete().empty());

  // A healthy feature says nothing, and the base class default is silence.
  BoxFeature box("B", glm::vec3(0), 1, 1, 1);
  CHECK(box.WhyIncomplete().empty());
}

TEST_CASE("Shell that removes no material errors", "[shell]") {
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("B", glm::vec3(0), 4, 4, 4));
  const uint64_t id = doc.GetFeature(0)->GetId();
  const std::string face = AnyFace(doc.GetBodies()[0]);
  doc.AddFeature(std::make_unique<ShellFeature>(
      "TooThick", id, std::vector<ElementRef>{ElementRef{id, face}}, 2.5));
  CHECK_FALSE(doc.Regenerate());
  // Refused before the offset builder runs: a wall of half the thinnest
  // extent or more leaves no cavity.
  CHECK(doc.GetFeature(1)->GetError().find("no cavity") != std::string::npos);
  CHECK_THAT(doc.GetBodies()[0].shape.Volume(), WithinRel(64.0, 1e-9));
}

TEST_CASE("Shell errors on a missing body and round-trips (v20)", "[shell]") {
  Document doc;
  doc.AddFeature(std::make_unique<ShellFeature>(
      "Bad", 999, std::vector<ElementRef>{}, 1.0));
  CHECK_FALSE(doc.Regenerate());
  CHECK(!doc.GetFeature(0)->GetError().empty());

  Document doc2;
  doc2.AddFeature(std::make_unique<BoxFeature>("B", glm::vec3(0), 6, 6, 6));
  const uint64_t id = doc2.GetFeature(0)->GetId();
  const std::string f = AnyFace(doc2.GetBodies()[0]);
  auto sh = std::make_unique<ShellFeature>(
      "H", id, std::vector<ElementRef>{ElementRef{id, f}}, 1.0);
  doc2.AddFeature(std::move(sh));
  const double v = doc2.GetBodies()[0].shape.Volume();

  const auto path = std::filesystem::temp_directory_path() / "shell_rt.json";
  std::string error;
  REQUIRE(testio::Save(doc2, path.string()));
  auto loaded = testio::Load(path.string());
  REQUIRE(loaded != nullptr);
  auto* rt = dynamic_cast<ShellFeature*>(loaded->GetFeature(1));
  REQUIRE(rt != nullptr);
  CHECK(rt->bodyId == id);
  CHECK_THAT(loaded->GetBodies()[0].shape.Volume(), WithinRel(v, 1e-9));
  std::filesystem::remove(path);
}

// The offset builder's answer depends on WHERE its input lives in memory: it
// walks maps hashed by shape address, so the same solid at other addresses (a
// copy, or the same document built in another process) can come back a valid
// cavity or an invalid solid of five times the volume. A drilled box shelled
// through one bore's floor (tests/fuzz/cases/rebuild-139.jsonl) did the second
// about one build in seven, which made that case fail at random in a fresh
// instance (fuzz_corpus_smoke). Every copy must shell alike.
TEST_CASE("A shell builds the same wherever its input lives in memory",
          "[shell][determinism]") {
  // 57.5 x 40 x 27.5 on the XY plane, two d1.5 blind bores 40 deep from the
  // -X face, the second's flat floor opened.
  TopoDS_Shape box =
      BRepPrimAPI_MakeBox(gp_Pnt(-28.75, -20.0, 0.0), 57.5, 40.0, 27.5).Shape();
  for (const auto& [y, z] : {std::pair{5.0, 16.25}, std::pair{10.0, 21.25}})
    box =
        BRepAlgoAPI_Cut(
            box, BRepPrimAPI_MakeCylinder(
                     gp_Ax2(gp_Pnt(-28.75, y, z), gp_Dir(1, 0, 0)), 0.75, 40.0)
                     .Shape())
            .Shape();
  Body base;
  base.name = "Base";
  base.createdBy = 1;
  base.shape = CADShape(box);
  topo::NamePrimitiveElements(base.shape, "1", base.elementMap);
  // The floor: the planar face 40 in, about the second bore's axis.
  std::string floor;
  int k = 0;
  for (TopExp_Explorer ex(box, TopAbs_FACE); ex.More(); ex.Next(), k++) {
    GProp_GProps p;
    BRepGProp::SurfaceProperties(ex.Current(), p);
    if (p.CentreOfMass().Distance(gp_Pnt(11.25, 10.0, 21.25)) < 1e-6)
      floor = base.elementMap.names.at(k);
  }
  REQUIRE(!floor.empty());

  std::vector<std::unique_ptr<Feature>> none;
  std::vector<double> volumes;
  std::vector<std::set<std::string>> names;
  int failed = 0;
  std::string why;
  for (int i = 0; i < 60; i++) {
    // The same solid at new addresses; the explorer order, and so every
    // index-keyed name, is the copy's too.
    std::vector<Body> bodies{base};
    bodies[0].shape = CADShape(BRepBuilderAPI_Copy(box, false).Shape());
    ShellFeature shell("Sh", 1, {ElementRef{1, floor}}, 1.95);
    RegenContext ctx{bodies, none, 0};
    if (!shell.Execute(ctx)) {
      failed++;
      why = shell.GetError();
      continue;
    }
    volumes.push_back(bodies[0].shape.Volume());
    // Named through the history, however many draws it took: a retry on a
    // copy names the result through the copy as well.
    std::set<std::string> n;
    for (const auto& [idx, name] : bodies[0].elementMap.names)
      n.insert(name);
    names.push_back(std::move(n));
  }
  INFO(failed << " of 60 copies failed: " << why);
  CHECK(failed == 0);
  REQUIRE(!volumes.empty());
  for (double v : volumes)
    CHECK_THAT(v, WithinRel(volumes.front(), 1e-9));
  for (const auto& n : names)
    CHECK(n == names.front());
  CHECK(names.front().count(floor) == 0); // the opened floor is gone
}

// The floor of a blind hole 40 deep in a box 57.5 long, opened by a shell
// of 2: the floor lies where the cavity's wall ends, and the offset builder
// kept it on the outer shell with the cavity a closed shell of its own
// lying on it. BRepCheck passed that; the self-interference check did not,
// and every boolean on the body was refused as bad shell nesting (random
// design 139, A n A'). The cavity is cut open into the hole: one shell, the
// same volume (docs/modeling/README.md#a-shell-opened-where-its-cavity-ends).
TEST_CASE("A shell opened at the floor of a blind hole opens into the cavity",
          "[shell]") {
  const TopoDS_Shape box =
      BRepAlgoAPI_Cut(
          BRepPrimAPI_MakeBox(gp_Pnt(-28.75, -20.0, 0.0), 57.5, 40.0, 27.5)
              .Shape(),
          BRepPrimAPI_MakeCylinder(
              gp_Ax2(gp_Pnt(-28.75, 5.0, 16.25), gp_Dir(1, 0, 0)), 0.75, 40.0)
              .Shape())
          .Shape();
  Body base;
  base.name = "Base";
  base.createdBy = 1;
  base.shape = CADShape(box);
  topo::NamePrimitiveElements(base.shape, "1", base.elementMap);
  std::string floor;
  int k = 0;
  for (TopExp_Explorer ex(box, TopAbs_FACE); ex.More(); ex.Next(), k++) {
    GProp_GProps p;
    BRepGProp::SurfaceProperties(ex.Current(), p);
    if (p.CentreOfMass().Distance(gp_Pnt(11.25, 5.0, 16.25)) < 1e-6)
      floor = base.elementMap.names.at(k);
  }
  REQUIRE(!floor.empty());

  std::vector<std::unique_ptr<Feature>> none;
  std::vector<Body> bodies{base};
  ShellFeature shell("Sh", 1, {ElementRef{1, floor}}, 2.0);
  RegenContext ctx{bodies, none, 0};
  REQUIRE(shell.Execute(ctx));
  const CADShape& out = bodies[0].shape;
  int shells = 0;
  for (TopExp_Explorer ex(out.GetShape(), TopAbs_SHELL); ex.More(); ex.Next())
    shells++;
  CHECK(shells == 1);
  // The box less the bore, less the cavity 53.5 x 36 x 23.5 less the bore's
  // wall, r 2.75 and 38 long.
  const double expected = 57.5 * 40.0 * 27.5 - M_PI * 0.75 * 0.75 * 40.0 -
                          (53.5 * 36.0 * 23.5 - M_PI * 2.75 * 2.75 * 38.0);
  CHECK_THAT(out.Volume(), WithinRel(expected, 1e-5));
  Measure::GeometryChecks deep;
  deep.deep = true;
  const Measure::GeometryReport report = Measure::CheckGeometry(out, deep);
  CHECK(report.valid);
  REQUIRE(report.deep.has_value());
  CHECK(report.deep->checked);
  CHECK(report.deep->reasons.empty());
  // Named through the cut as through the offset: the floor is gone, the
  // box's faces the shell left alone keep their names.
  std::set<std::string> names;
  for (const auto& [idx, name] : bodies[0].elementMap.names)
    names.insert(name);
  CHECK(names.count(floor) == 0);
  CHECK(names.size() == static_cast<size_t>(out.FaceCount()));
  // A boolean on it is no longer refused: A n A', two exact copies.
  const CheckedBoolean both =
      CheckedBooleanNamed("Self", BooleanOp::Intersect, "Base", out,
                          bodies[0].elementMap, out, bodies[0].elementMap, 9);
  INFO(both.refusal << both.error);
  REQUIRE(both.shape.IsValid());
  CHECK_THAT(both.shape.Volume(), WithinRel(out.Volume(), 1e-6));
}

// A shell opened at one wall of a pocket, or at the floor of one of two
// blind holes that overlap: the offset builder forgets the pocket's other
// walls and makes the cavity the whole box's, running out through them, or
// makes only crumbs round a floor's rim. Cut open like a cavity that lies on
// the outside, the first is a valid solid of 701 mm3 with the pocket's floor
// and walls gone; both are refused instead
// (docs/modeling/README.md#a-shell-opened-where-its-cavity-ends).
TEST_CASE("A shell whose cavity runs out through a kept face is refused",
          "[shell]") {
  const auto faceAt = [](const Body& body, const gp_Pnt& at) {
    int k = 0;
    for (TopExp_Explorer ex(body.shape.GetShape(), TopAbs_FACE); ex.More();
         ex.Next(), k++) {
      GProp_GProps p;
      BRepGProp::SurfaceProperties(ex.Current(), p);
      if (p.CentreOfMass().Distance(at) < 1e-6)
        return body.elementMap.names.at(k);
    }
    return std::string();
  };
  const auto bodyOf = [](const TopoDS_Shape& shape) {
    Body b;
    b.name = "Base";
    b.createdBy = 1;
    b.shape = CADShape(shape);
    topo::NamePrimitiveElements(b.shape, "1", b.elementMap);
    return b;
  };
  // Built, it holds a volume in [low, high]; refused, the body is as it was.
  const auto check = [&](const Body& base, const gp_Pnt& at, double wall,
                         double low, double high, bool mustBuild) {
    const std::string face = faceAt(base, at);
    REQUIRE(!face.empty());
    std::vector<std::unique_ptr<Feature>> none;
    std::vector<Body> bodies{base};
    ShellFeature shell("Sh", 1, {ElementRef{1, face}}, wall);
    RegenContext ctx{bodies, none, 0};
    const bool built = shell.Execute(ctx);
    INFO(face << ": " << shell.GetError());
    const double v = bodies[0].shape.Volume();
    if (built) {
      CHECK(v > low);
      CHECK(v < high);
    } else {
      CHECK(!mustBuild);
      CHECK_THAT(v, WithinRel(base.shape.Volume(), 1e-12));
    }
  };
  // 20 x 20 x 10 with a pocket 10 x 10 x 3 in its top, wall 0.5: 451 mm3 of
  // outer wall, less the pocket's mouth, plus the walls round the pocket.
  const Body pocketed =
      bodyOf(BRepAlgoAPI_Cut(
                 BRepPrimAPI_MakeBox(20.0, 20.0, 10.0).Shape(),
                 BRepPrimAPI_MakeBox(gp_Pnt(5, 5, 7), 10.0, 10.0, 3.0).Shape())
                 .Shape());
  check(pocketed, gp_Pnt(10, 10, 7), 0.5, 752.9, 753.0, true);
  for (const gp_Pnt& side : {gp_Pnt(5, 10, 8.5), gp_Pnt(15, 10, 8.5),
                             gp_Pnt(10, 5, 8.5), gp_Pnt(10, 15, 8.5)})
    check(pocketed, side, 0.5, 780.0, 800.0, false);
  // Two blind holes that overlap, opened at one's floor: the cavity is two
  // crumbs of 1.4 mm3 round the other's rim, and the block stayed solid.
  // Hollowed, 0.2 mm of wall leaves well under half of its 3390 mm3.
  TopoDS_Shape block =
      BRepPrimAPI_MakeBox(gp_Pnt(-11.25, -6.25, 0), 22.5, 12.5, 12.5).Shape();
  for (const double z : {3.75, 1.25})
    block = BRepAlgoAPI_Cut(
                block,
                BRepPrimAPI_MakeCylinder(
                    gp_Ax2(gp_Pnt(-2.5, -1.25, z), gp_Dir(0, 1, 0)), 1.75, 7.5)
                    .Shape())
                .Shape();
  const Body drilled = bodyOf(block);
  for (TopExp_Explorer ex(block, TopAbs_FACE); ex.More(); ex.Next()) {
    GProp_GProps p;
    BRepGProp::SurfaceProperties(ex.Current(), p);
    const gp_Pnt c = p.CentreOfMass();
    if (std::abs(c.Y() + 1.25) < 1e-6)
      check(drilled, c, 0.2, 100.0, 1600.0, false);
  }
}

// The offset builder writes to its input: apt's OpenCASCADE 7.6 raised every
// edge of a revolve to the builder's own 1e-3 tolerance, on a shell it then
// refused. The input is the previous feature's cached body, so the part no
// longer matched a rebuild from nothing (fuzz_seeds_smoke, seed 27, on CI's
// Ubuntu 24.04 job). Whatever the shell answers, the body it was handed is
// left as it was.
TEST_CASE("A shell leaves the body it was handed as it found it", "[shell]") {
  const auto tolerances = [](const TopoDS_Shape& s) {
    std::vector<double> t;
    for (TopExp_Explorer ex(s, TopAbs_EDGE); ex.More(); ex.Next())
      t.push_back(BRep_Tool::Tolerance(TopoDS::Edge(ex.Current())));
    for (TopExp_Explorer ex(s, TopAbs_VERTEX); ex.More(); ex.Next())
      t.push_back(BRep_Tool::Tolerance(TopoDS::Vertex(ex.Current())));
    return t;
  };
  // A 2.5..25 x 15 section revolved 270 degrees about Z, opened at the
  // bottom: seed 27's base and its shell.
  BRepBuilderAPI_MakePolygon outline(gp_Pnt(2.5, 0, 0), gp_Pnt(25, 0, 0),
                                     gp_Pnt(25, 0, 15), gp_Pnt(2.5, 0, 15),
                                     /*Close=*/true);
  const TopoDS_Face section = BRepBuilderAPI_MakeFace(outline.Wire()).Face();
  const TopoDS_Shape revolve =
      BRepPrimAPI_MakeRevol(section, gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)),
                            270.0 * M_PI / 180.0)
          .Shape();
  Body base;
  base.name = "Base";
  base.createdBy = 1;
  base.shape = CADShape(revolve);
  topo::NamePrimitiveElements(base.shape, "1", base.elementMap);
  std::string bottom;
  int k = 0;
  for (TopExp_Explorer ex(revolve, TopAbs_FACE); ex.More(); ex.Next(), k++) {
    GProp_GProps p;
    BRepGProp::SurfaceProperties(ex.Current(), p);
    if (std::abs(p.CentreOfMass().Z()) < 1e-9)
      bottom = base.elementMap.names.at(k);
  }
  REQUIRE(!bottom.empty());
  const std::vector<double> before = tolerances(revolve);

  std::vector<std::unique_ptr<Feature>> none;
  for (const double wall : {1.0, 2.12, 4.0, 6.0, 7.4}) {
    INFO("wall " << wall);
    std::vector<Body> bodies{base};
    ShellFeature shell("Sh", 1, {ElementRef{1, bottom}}, wall);
    RegenContext ctx{bodies, none, 0};
    shell.Execute(ctx);
    CHECK(tolerances(revolve) == before);
  }
}

// A wall the offset builder refuses after WallObjection passed it says the
// wall that does build (docs/modeling/README.md#the-size-that-fits): a box
// whose bottom edges are rounded 1.5, shelled 2 from the top, cannot offset
// its rounds inward by more than their radius.
TEST_CASE("A shell wall past an inner round says the wall that fits",
          "[shell][fit]") {
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("B", glm::vec3(0), 40, 30, 10));
  REQUIRE(doc.Regenerate());
  const uint64_t id = doc.GetFeature(0)->GetId();
  // The four bottom edges, and the top face.
  {
    const Body& b = doc.GetBodies().at(0);
    const auto polylines = b.shape.GenerateEdgePolylines();
    std::vector<ElementRef> bottom;
    for (size_t e = 0; e < polylines.size(); e++) {
      bool low = !polylines[e].empty();
      for (const auto& q : polylines[e])
        low = low && std::abs(q.z) < 1e-3f;
      if (low)
        bottom.push_back({id, *b.elementMap.EdgeNameOf(static_cast<int>(e))});
    }
    REQUIRE(bottom.size() == 4);
    doc.AddFeature(std::make_unique<FilletFeature>("Round", bottom, 1.5));
    REQUIRE(doc.Regenerate());
  }
  const Body& rounded = doc.GetBodies().at(0);
  std::string top;
  {
    int i = 0;
    for (TopExp_Explorer ex(rounded.shape.GetShape(), TopAbs_FACE); ex.More();
         ex.Next(), i++) {
      GProp_GProps g;
      BRepGProp::SurfaceProperties(ex.Current(), g);
      if (std::abs(g.CentreOfMass().Z() - 10.0) < 1e-6)
        top = *rounded.elementMap.NameOf(i);
    }
  }
  REQUIRE_FALSE(top.empty());
  const double before = rounded.shape.Volume();
  doc.AddFeature(std::make_unique<ShellFeature>(
      "Bin", id, std::vector<ElementRef>{ElementRef{id, top}}, 2.0));
  auto* sh = dynamic_cast<ShellFeature*>(doc.GetFeature(2));
  CHECK_FALSE(doc.Regenerate());
  INFO(sh->GetError());
  REQUIRE(sh->GetFitHint().has_value());
  const FitHint h = *sh->GetFitHint();
  CHECK(h.param == "thickness");
  CHECK(h.askedMm == 2.0);
  REQUIRE(h.fitsMm.has_value());
  CHECK(*h.fitsMm < 2.0);
  CHECK(sh->GetError().find("; the largest wall that fits is " +
                            fit::Mm(*h.fitsMm) + " mm") != std::string::npos);
  // The least size the search saw fail does not build.
  REQUIRE(h.failsMm.has_value());
  sh->thickness = *h.failsMm;
  CHECK_FALSE(doc.Regenerate());
  // The wall reported builds a valid shell that hollowed the body.
  sh->thickness = *h.fitsMm;
  REQUIRE(doc.Regenerate());
  CHECK(sh->GetError().empty());
  CHECK_FALSE(sh->GetFitHint().has_value());
  const CADShape& shelled = doc.GetBodies().at(0).shape;
  CHECK(Measure::InvalidReasons(shelled).empty());
  CHECK(shelled.Volume() < 0.5 * before);
}

TEST_CASE("A Shell's open face named by another feature says the id to use",
          "[shell]") {
  Document doc;
  doc.AddFeature(
      std::make_unique<BoxFeature>("B", glm::vec3(0), 10.0, 10.0, 10.0));
  const uint64_t id = doc.GetFeature(0)->GetId();
  const std::string face = AnyFace(doc.GetBodies()[0]);
  // the face's name, with an id that is not its body's creator (a later
  // feature's, as list_elements' made_by gives after a fillet or a cut)
  doc.AddFeature(std::make_unique<ShellFeature>(
      "Bin", id, std::vector<ElementRef>{ElementRef{id + 40, face}}, 1.0));
  const std::string err = doc.GetFeature(1)->GetError();
  INFO(err);
  CHECK(err.find("reference it as {feature_id: " + std::to_string(id) + "}") !=
        std::string::npos);
}
