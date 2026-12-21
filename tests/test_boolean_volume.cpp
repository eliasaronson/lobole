// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include "CostCheck.h"
#include "cad/CADKernel.h"
#include "core/BodyMode.h"
#include "core/Document.h"
#include "core/ElementHistory.h"
#include "core/Feature.h"
#include "core/io/Serialization.h"

#include "core/Measure.h"

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRep_Builder.hxx>
#include <BRep_TEdge.hxx>
#include <GeomConvert.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_Plane.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS_Compound.hxx>
#include <gp_Ax2.hxx>

#include <nlohmann/json.hpp>

#include <unistd.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <functional>
#include <map>
#include <set>
#include <string>
#include <vector>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

// docs/modeling/README.md#a-boolean-is-checked-before-it-is-kept

namespace {

// The dogfood case, reduced (the PES-on-OM615 intake flange): a block, two
// bores swept round elbows as the manifold's branches are, and a slot whose
// round ends are the bores' own cylinders, run on 13 mm INTO the bores. The
// numbers are the generator's, float32 plane origin and all, because the
// kernel's mistake depends on them: at z = 0 the same cut comes out right.
// The features are written as the SDK sends them, so this is the document
// the dogfood built and not a C++ approximation of it.
const char* kBlock = R"({"type": "Sketch", "id": 1, "name": "Block",
  "plane": {"normal": [-1, 0, 0], "origin": [-100, -97, 283.3999938964844],
            "uAxis": [0, 1, 0]},
  "entities": [{"a": [-40, -25], "b": [40, -25], "id": 2, "type": "line"},
               {"a": [40, -25], "b": [40, 25], "id": 3, "type": "line"},
               {"a": [40, 25], "b": [-40, 25], "id": 4, "type": "line"},
               {"a": [-40, 25], "b": [-40, -25], "id": 5, "type": "line"}]})";
const char* kBlockExtrude = R"({"type": "Extrude", "id": 2, "name": "Block",
  "sketch_id": 1, "distance": 20.0, "mode": "new_body"})";

std::string BoreArc(int id, double y) {
  return R"({"type": "Sketch", "id": )" + std::to_string(id) +
         R"(, "name": "Bore arc",
    "plane": {"normal": [0, -1, 0], "origin": [0, )" +
         std::to_string(y) + R"(, 0], "uAxis": [1, 0, 0]},
    "entities": [{"type": "arc", "id": 1, "center": [-100, 341.9468688964844],
                  "radius": 58.546875, "start_angle": 2.4474694465108136,
                  "end_angle": -1.5707963267948986}]})";
}
std::string BorePipe(int id, int path) {
  return R"({"type": "Pipe", "id": )" + std::to_string(id) +
         R"(, "name": "Bore", "path_id": )" + std::to_string(path) +
         R"(, "outer_diameter": 26.0, "mode": "cut"})";
}

// A slot across both bores, `width` wide, from `x0` running `depth` in -X.
std::string Slot(double x0, double width) {
  const std::string r = std::to_string(width / 2.0);
  return R"({"type": "Sketch", "id": 7, "name": "Slot",
    "plane": {"normal": [-1, 0, 0], "origin": [)" +
         std::to_string(x0) + R"(, -97, 283.3999938964844],
              "uAxis": [0, 1, 0]},
    "entities": [
      {"type": "line", "id": 1, "a": [-15, )" +
         r + R"(], "b": [15, )" + r + R"(]},
      {"type": "line", "id": 2, "a": [-15, -)" +
         r + R"(], "b": [15, -)" + r + R"(]},
      {"type": "arc", "id": 3, "center": [15, 0], "radius": )" +
         r + R"(,
       "start_angle": -1.5707963267948966, "end_angle": 1.5707963267948966},
      {"type": "arc", "id": 4, "center": [-15, 0], "radius": )" +
         r + R"(,
       "start_angle": 1.5707963267948966, "end_angle": 4.71238898038469}]})";
}
const char* kSlotCut = R"({"type": "Extrude", "id": 8, "name": "Slot",
  "sketch_id": 7, "distance": 14.0, "mode": "cut"})";

void Add(Document& doc, const std::string& json) {
  doc.AddFeature(DocumentIO::FeatureFromJson(nlohmann::json::parse(json)));
}

// The block with its two bores, and the volume it has before any slot.
double Bored(Document& doc) {
  Add(doc, kBlock);
  Add(doc, kBlockExtrude);
  Add(doc, BoreArc(3, -112.0));
  Add(doc, BorePipe(4, 3));
  Add(doc, BoreArc(5, -82.0));
  Add(doc, BorePipe(6, 5));
  REQUIRE(doc.Regenerate());
  REQUIRE(doc.GetBodies().size() == 1);
  return doc.GetBodies().front().shape.Volume();
}

CADShape Box(double x, double y, double z, double dx, double dy, double dz) {
  return CADShape(BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), dx, dy, dz).Shape());
}

// The chassis jig's rear plate, reduced (scratch/kernel-repros/jig_repro.py):
// a 5 mm plate, a round seat for a lower rail notched through it, and a slot
// from the seat's axis up past the top edge so the rail drops in. With the
// slot `halfWidth` = the seat's radius its walls are tangent to the seat
// along the edge its floor sits on, and the exact cut came back UNCUT. The
// numbers are the generator's, rail direction and all.
constexpr double kJigX = 1550.0, kJigY = -230.025, kJigZ = 128.797;
constexpr double kSeatR = 13.0;

void JigPlate(Document& doc, double halfWidth) {
  const double u[3] = {1.0, -0.0025, 0.0001};
  const nlohmann::json plate = {
      {"type", "Box"},   {"id", 1},
      {"name", "Plate"}, {"position", {kJigX, -330.0, 0.0}},
      {"width", 5.0},    {"height", 660.0},
      {"depth", 380.0}};
  const nlohmann::json seat = {
      {"type", "Cylinder"},
      {"id", 2},
      {"name", "Seat"},
      {"center", {kJigX - 200 * u[0], kJigY - 200 * u[1], kJigZ - 200 * u[2]}},
      {"direction", {u[0], u[1], u[2]}},
      {"radius", kSeatR},
      {"height", 400.0}};
  const nlohmann::json notch = {{"type", "Boolean"}, {"id", 3},
                                {"name", "Notch"},   {"op", "subtract"},
                                {"target_id", 1},    {"tool_id", 2}};
  const nlohmann::json slot = {
      {"type", "Box"},
      {"id", 4},
      {"name", "Slot"},
      {"position", {kJigX - 50.0, kJigY - halfWidth, kJigZ}},
      {"width", 100.0},
      {"height", 2 * halfWidth},
      {"depth", 380.0 - kJigZ + 20}};
  const nlohmann::json open = {{"type", "Boolean"}, {"id", 5},
                               {"name", "Open"},    {"op", "subtract"},
                               {"target_id", 3},    {"tool_id", 4}};
  for (const nlohmann::json& f : {plate, seat, notch, slot, open})
    doc.AddFeature(DocumentIO::FeatureFromJson(f));
}

// What the notched and slotted plate must weigh: the plate less its section
// (the seat's disc and the slot above the axis, less the half disc they
// share, for a slot at least as wide as the seat) through 5 mm. The rail's
// tilt moves this by well under a cubic millimetre.
double JigPlateVolume(double halfWidth) {
  REQUIRE(halfWidth >= kSeatR);
  const double pi = 3.14159265358979323846;
  const double disc = pi * kSeatR * kSeatR;
  const double slot = 2 * halfWidth * (380.0 - kJigZ);
  return 5.0 * 660.0 * 380.0 - 5.0 * (disc + slot - disc / 2.0);
}

// The bicycle's rear wheel, reduced (scratch/kernel-repros/spoke_repro2.py):
// one 70 mm flange and two 2 mm spokes, a leading and a trailing one, laced
// from the flange's mid-plane to the rim. Their axes cross 8 um apart —
// equal cylinders on all but intersecting axes — and the exact union kept
// one spoke's skin inside the other, counting the overlap twice. The
// planes are the SDK's, float32 as the document stores them.
std::string SpokePath(int id, const char* name, const char* normal,
                      const std::string& origin, const char* uAxis) {
  return std::string(R"({"type": "Sketch", "id": )") + std::to_string(id) +
         R"(, "name": ")" + name + R"(",
    "plane": {"normal": )" +
         normal + R"(, "origin": )" + origin + R"(, "uAxis": )" + uAxis + R"(},
    "entities": [{"type": "line", "id": 1, "a": [0, 0],
                  "b": [286.1747741699219, 0]}]})";
}
std::string SpokePipe(int id, int path, const char* name, const char* mode) {
  return R"({"type": "Pipe", "id": )" + std::to_string(id) + R"(, "name": ")" +
         name + R"(", "path_id": )" + std::to_string(path) +
         R"(, "outer_diameter": 2.0, "mode": ")" + mode + R"("})";
}

// Flange (id 1), spoke 3 (id 3) and spoke 5 (id 5), each spoke a Pipe in
// `mode`. `spoke5z` is where spoke 5 leaves the flange: -37 is as drawn.
void FlangeAndSpokes(Document& doc, const char* spoke5z, const char* mode) {
  Add(doc, R"({"type": "Cylinder", "id": 1, "name": "flange",
    "center": [0, 0, -39], "direction": [0, 0, 1], "radius": 35.0,
    "height": 4.0})");
  Add(doc, SpokePath(2, "spoke 3 path",
                     "[0.4081619679927826, -0.9110320806503296, "
                     "0.05851771682500839]",
                     "[1.8982025288627816e-15, 31.0, -37.0]",
                     "[0.9018110632896423, 0.41233545541763306, "
                     "0.1292916238307953]"));
  Add(doc, SpokePipe(3, 2, "spoke 3", mode));
  Add(doc, SpokePath(4, "spoke 5 path",
                     "[0.795771062374115, -0.5773323774337769, "
                     "0.18285444378852844]",
                     "[30.529041290283203, -5.383093357086182, " +
                         std::string(spoke5z) + "]",
                     "[0.5626689791679382, 0.8165091872215271, "
                     "0.1292916238307953]"));
  Add(doc, SpokePipe(5, 4, "spoke 5", mode));
}

} // namespace

TEST_CASE("A slot exactly as wide as its seat is cut by the fuzzy retry",
          "[boolean]") {
  // The exact cut came back UNCUT (1251345.3 mm3, the notched plate) with a
  // face left inside the slot, and was refused. The retry cuts it, to the
  // volume the section says, and the feature says it needed the retry.
  Document doc;
  JigPlate(doc, kSeatR);
  REQUIRE(doc.Regenerate());
  const Feature* open = doc.GetFeature(doc.FeatureCount() - 1);
  INFO(open->GetError() << " / " << open->GetWarning());
  CHECK(open->GetError().empty());
  CHECK(open->GetWarning().find("needed OpenCASCADE's fuzzy option at") !=
        std::string::npos);
  CHECK(open->GetWarning().find("What the exact one got wrong: cut 'Open'") !=
        std::string::npos);
  REQUIRE(doc.GetBodies().size() == 1);
  const CADShape& plate = doc.GetBodies().front().shape;
  CHECK_THAT(plate.Volume(), WithinRel(JigPlateVolume(kSeatR), 1e-5));
  CHECK(Measure::CheckGeometry(plate).valid);
}

TEST_CASE("Two spokes crossing 8 um apart are united by the fuzzy retry",
          "[boolean]") {
  // The same wheel section built twice: once as drawn, where the exact union
  // of the second spoke is refused and the retry makes it, and once with
  // that spoke moved 0.01 mm off the crossing, which the exact boolean gets
  // right. The two must weigh the same. Both ways of adding a body are
  // covered: a Boolean feature, and a Pipe in "add" mode (ApplyBodyMode).
  const auto wheel = [](const char* spoke5z, bool asFeature) {
    Document doc;
    FlangeAndSpokes(doc, spoke5z, asFeature ? "new_body" : "add");
    if (asFeature) {
      Add(doc, R"({"type": "Boolean", "id": 6, "name": "u1", "op": "union",
                   "target_id": 1, "tool_id": 3})");
      Add(doc, R"({"type": "Boolean", "id": 7, "name": "u2", "op": "union",
                   "target_id": 6, "tool_id": 5})");
    }
    REQUIRE(doc.Regenerate());
    REQUIRE(doc.GetBodies().size() == 1);
    const Feature* last = doc.GetFeature(doc.FeatureCount() - 1);
    return std::pair{doc.GetBodies().front().shape.Volume(),
                     last->GetWarning()};
  };
  for (const bool asFeature : {true, false}) {
    INFO((asFeature ? "Boolean feature" : "Pipe mode add"));
    const auto [nudged, clean] = wheel("-36.99", asFeature);
    CHECK(clean.empty());
    const auto [drawn, warning] = wheel("-37.0", asFeature);
    INFO(warning);
    CHECK(warning.find("needed OpenCASCADE's fuzzy option at 0.00") !=
          std::string::npos);
    CHECK_THAT(drawn, WithinRel(nudged, 1e-5));
  }
}

TEST_CASE("A boolean leaves its operands as it found them", "[boolean]") {
  // An OpenCASCADE boolean writes the p-curves it computes onto its
  // arguments' edges unless it is built non-destructively, and both the
  // exact boolean and its fuzzy retry run on the document's own bodies: the
  // previous feature's cached results, whose next feature then built on
  // what this one had written (a split of random design 33, test_split).
  // Counted here as the curve representations on the operands' edges, which
  // a plain destructive union is seen to add to -- so the count can see a
  // write.
  const auto reps = [](const CADShape& s) {
    int n = 0;
    TopTools_IndexedMapOfShape edges;
    TopExp::MapShapes(s.GetShape(), TopAbs_EDGE, edges);
    for (int i = 1; i <= edges.Extent(); i++)
      n += Handle(BRep_TEdge)::DownCast(edges(i).TShape())->Curves().Extent();
    return n;
  };
  // Two blocks sharing a face: the union computes where each one's edges
  // lie on the other's face.
  const CADShape a = Box(0, 0, 0, 10, 10, 10);
  const CADShape b = Box(10, 2, 2, 10, 6, 6);
  const int before = reps(a) + reps(b);

  ElementMap map;
  const CADShape fuzzy = topo::BooleanNamed(BooleanOp::Union, a, {}, b, {}, 9,
                                            map, nullptr, FuzzyTolerance(a, b));
  REQUIRE(fuzzy.IsValid());
  CHECK(reps(a) + reps(b) == before);

  const CADShape exact =
      topo::BooleanNamed(BooleanOp::Union, a, {}, b, {}, 9, map);
  REQUIRE(exact.IsValid());
  CHECK(reps(a) + reps(b) == before);

  const CADShape c = Box(0, 0, 0, 10, 10, 10);
  const CADShape d = Box(10, 2, 2, 10, 6, 6);
  const int plain = reps(c) + reps(d);
  BRepAlgoAPI_Fuse destructive(c.GetShape(), d.GetShape());
  REQUIRE(destructive.IsDone());
  CHECK(reps(c) + reps(d) > plain);
}

TEST_CASE("A cut that shares a bore's cylinder is refused, not kept wrong",
          "[boolean][extrude]") {
  // Before this, OpenCASCADE's answer was accepted: a valid B-Rep (BRepCheck
  // passes) in which the bores' floors stood inside the slot and the slot's
  // far end stood in the empty bores. In the full manifold that read as the
  // bores turned INSIDE OUT — a section solid where the holes are, and the
  // part 13,800 mm3 lighter than any cut could have made it; here the same
  // mistake removes nothing where it should have taken the web between the
  // bores.
  Document doc;
  const double bored = Bored(doc);
  Add(doc, Slot(-99.0, 26.0)); // 1 mm into the block, 13 on into the bores
  Add(doc, kSlotCut);
  CHECK_FALSE(doc.Regenerate());

  const Feature* slot = doc.GetFeature(doc.FeatureCount() - 1);
  const std::string& why = slot->GetError();
  INFO(why);
  // It names the feature, the operation, the body and both volumes...
  CHECK(why.find("cut 'Slot'") != std::string::npos);
  CHECK(why.find("body 'Block'") != std::string::npos);
  CHECK(why.find("mm3 before") != std::string::npos);
  CHECK(why.find("mm3 after") != std::string::npos);
  // ...and says what to do about it.
  CHECK(why.find("shares a surface") != std::string::npos);
  // It is a case the fuzzy retry cannot save, and the refusal says the retry
  // was made and at what tolerance
  // (docs/modeling/README.md#a-refused-boolean-gets-one-fuzzy-retry).
  CHECK(why.find("Retried with OpenCASCADE's fuzzy option at 0.000") !=
        std::string::npos);
  CHECK(why.find("1e-05 of the smaller operand's size), and that was "
                 "refused too: cut 'Slot'") != std::string::npos);
  // A refused feature contributes nothing: the block is the bored block.
  REQUIRE(doc.GetBodies().size() == 1);
  CHECK_THAT(doc.GetBodies().front().shape.Volume(), WithinRel(bored, 1e-9));
}

TEST_CASE("The same slot clear of the bores' cylinders is kept",
          "[boolean][extrude]") {
  // The control: 1 mm narrower, the slot's round ends are no longer the
  // bores' surfaces, and the kernel gets it right — the check must not be
  // what stands in the way of a sound cut.
  Document doc;
  const double bored = Bored(doc);
  Add(doc, Slot(-99.0, 25.0));
  Add(doc, kSlotCut);
  REQUIRE(doc.Regenerate());
  const Feature* slot = doc.GetFeature(doc.FeatureCount() - 1);
  INFO(slot->GetError() << " / " << slot->GetWarning());
  CHECK(slot->GetError().empty());
  CHECK(slot->GetWarning().empty());
  // It took the web between the bores, and no more than its own volume.
  const double after = doc.GetBodies().front().shape.Volume();
  CHECK(after < bored);
}

TEST_CASE("A boolean result the wrong size or the wrong way out is refused",
          "[boolean]") {
  // The volume half of the check, on shapes built to break it: a kernel that
  // returned these would be wrong, and the refusal names what is wrong in
  // numbers.
  const CADShape block = Box(0, 0, 0, 10, 10, 10);  // 1000
  const CADShape tool = Box(5, 0, 0, 10, 10, 10);   // 1000, half inside
  const CADShape bigger = Box(0, 0, 0, 10, 10, 12); // 1200

  const std::string added = BooleanRefusal("Pocket", BooleanOp::Subtract,
                                           "Block", block, tool, bigger);
  INFO(added);
  CHECK(added.find("cut 'Pocket' ADDED material") != std::string::npos);
  CHECK(added.find("1000.0 mm3 before, 1200.0 mm3 after") != std::string::npos);

  const std::string lost = BooleanRefusal("Boss", BooleanOp::Union, "Block",
                                          block, tool, Box(0, 0, 0, 5, 5, 5));
  CHECK(lost.find("add LOST material") != std::string::npos);

  const std::string large = BooleanRefusal("Common", BooleanOp::Intersect,
                                           "Block", block, tool, bigger);
  CHECK(large.find("intersect 'Common' came out LARGER") != std::string::npos);

  // Inside out: the same block with its only shell reversed.
  const CADShape inverted(block.GetShape().Reversed());
  REQUIRE(inverted.Volume() < 0.0);
  const std::string inside = BooleanRefusal("Pocket", BooleanOp::Subtract,
                                            "Block", block, tool, inverted);
  CHECK(inside.find("INSIDE OUT") != std::string::npos);

  // Two solids, one of them reversed: the total is still positive (1200 -
  // 125), so only the per-shell check sees it.
  TopoDS_Compound pair;
  BRep_Builder builder;
  builder.MakeCompound(pair);
  builder.Add(pair, Box(20, 0, 0, 10, 10, 12).GetShape());
  builder.Add(pair, Box(40, 0, 0, 5, 5, 5).GetShape().Reversed());
  const std::string shell = BooleanRefusal("Pocket", BooleanOp::Union, "Block",
                                           block, tool, CADShape(pair));
  INFO(shell);
  CHECK(shell.find("oriented INWARD") != std::string::npos);

  // And a sound cut says nothing.
  const TopoDS_Shape drill =
      BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(5, 5, -1), gp_Dir(0, 0, 1)), 2.0,
                               12.0)
          .Shape();
  const CADShape drilled(BRepAlgoAPI_Cut(block.GetShape(), drill).Shape());
  CHECK(BooleanRefusal("Drill", BooleanOp::Subtract, "Block", block,
                       CADShape(drill), drilled)
            .empty());
}

// A Boolean feature's well-formedness check runs BRepCheck over the whole
// result, so its refusal check skips the per-face BRepCheck
// (docs/modeling/README.md#a-boolean-is-checked-before-it-is-kept). One more
// hole in a plate of 400: the faces the cut made are the plate's two faces,
// each bounded by 401 wires, and checking them again was nearly all of the
// refusal's time here (0.34 s against 0.005 s). The verdict is the same
// either way.
TEST_CASE("A refusal check told the whole result was checked skips the faces",
          "[boolean]") {
  const CADShape blank = Box(0, 0, 0, 210, 210, 5);
  TopoDS_Compound holes;
  BRep_Builder builder;
  builder.MakeCompound(holes);
  for (int i = 0; i < 20; i++)
    for (int j = 0; j < 20; j++)
      builder.Add(holes,
                  BRepPrimAPI_MakeCylinder(
                      gp_Ax2(gp_Pnt(10.0 + 10.0 * i, 10.0 + 10.0 * j, -1),
                             gp_Dir(0, 0, 1)),
                      3.0, 7.0)
                      .Shape());
  const CADShape plate(BRepAlgoAPI_Cut(blank.GetShape(), holes).Shape());
  REQUIRE(plate.IsValid());
  const CADShape drill(
      BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(205, 205, -1), gp_Dir(0, 0, 1)),
                               2.0, 7.0)
          .Shape());
  const CADShape drilled(
      BRepAlgoAPI_Cut(plate.GetShape(), drill.GetShape()).Shape());
  REQUIRE(drilled.IsValid());
  drilled.Volume(); // the cached integrals both runs read
  plate.Volume();

  const auto cpu = [&](bool wholeChecked, std::string& verdict) {
    const std::clock_t start = std::clock();
    verdict = BooleanRefusal("Drill", BooleanOp::Subtract, "Plate", plate,
                             drill, drilled, wholeChecked);
    return static_cast<double>(std::clock() - start) / CLOCKS_PER_SEC;
  };
  std::string full, skipped;
  const double fullCpu = cpu(false, full);
  const double skippedCpu = cpu(true, skipped);
  INFO("per-face BRepCheck " << fullCpu << " s, skipped " << skippedCpu
                             << " s");
  CHECK(full.empty());
  CHECK(skipped.empty());
  CHECK_COST(skippedCpu < 0.5 * fullCpu);
}

// An added solid that bridges two bodies makes ONE of them. It used to fuse
// into the last body its bounding box overlapped and leave the other as a
// separate solid the new one overlapped: the chess blanks' necks strung four
// pawns together and the part came out as four pawns plus a fifth body
// running through three of them, weighing the overlap twice.
TEST_CASE("An add that bridges two bodies joins both, and only those",
          "[boolean][body-mode]") {
  const auto box = [](double x0, double y0, double z0, double dx, double dy,
                      double dz) {
    return CADShape(
        BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, z0), dx, dy, dz).Shape());
  };
  std::vector<Body> bodies;
  bodies.push_back({"Left", box(0, 0, 0, 10, 10, 10), "", 1});
  bodies.push_back({"Right", box(20, 0, 0, 10, 10, 10), "", 2});
  bodies.push_back({"Apart", box(0, 40, 0, 10, 10, 10), "", 3});
  std::string warning, error;
  REQUIRE(ApplyBodyMode(bodies, box(5, 4, 4, 20, 2, 2), ElementMap{},
                        ExtrudeMode::Add, "Bridge", "", 9, &warning, &error));
  CHECK(error.empty());
  REQUIRE(bodies.size() == 2);
  // The joined body: both blocks and the 10 mm of bar between them, once.
  const Body& joined = bodies[0].name == "Apart" ? bodies[1] : bodies[0];
  CHECK(joined.shape.SolidCount() == 1);
  CHECK_THAT(joined.shape.Volume(),
             WithinRel(2 * 1000.0 + 10.0 * 2.0 * 2.0, 1e-6));
  const Body& apart = bodies[0].name == "Apart" ? bodies[0] : bodies[1];
  CHECK(apart.name == "Apart");
  CHECK_THAT(apart.shape.Volume(), WithinRel(1000.0, 1e-9));
}

// Two bodies that ALREADY overlap were made separate on purpose -- a cavity
// drawn as its own body inside a shell, to be subtracted from it later -- and
// an add that grows one of them must not merge them. The bridging rule above
// swallowed the cam cover's shell into the cavity a loft extended, and the
// cavity's end face, now inside the shell, was gone.
TEST_CASE("An add that grows one of two overlapping bodies leaves the other",
          "[boolean][body-mode]") {
  const auto box = [](double x0, double y0, double z0, double dx, double dy,
                      double dz) {
    return CADShape(
        BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, z0), dx, dy, dz).Shape());
  };
  std::vector<Body> bodies;
  bodies.push_back({"Shell", box(0, 0, 0, 40, 10, 10), "", 1});
  bodies.push_back({"Cavity", box(2, 2, 2, 10, 6, 6), "", 2});
  std::string warning, error;
  // Extends the cavity along x, still inside the shell.
  REQUIRE(ApplyBodyMode(bodies, box(12, 2, 2, 20, 6, 6), ElementMap{},
                        ExtrudeMode::Add, "Grow", "", 9, &warning, &error));
  CHECK(error.empty());
  REQUIRE(bodies.size() == 2);
  CHECK(bodies[0].name == "Shell");
  CHECK_THAT(bodies[0].shape.Volume(), WithinRel(4000.0, 1e-9));
  CHECK(bodies[1].name == "Cavity");
  CHECK_THAT(bodies[1].shape.Volume(), WithinRel(30.0 * 36.0, 1e-6));
}

TEST_CASE("A cut that leaves a sliver of a corner keeps it as a solid",
          "[boolean]") {
  // tools/fuzz.py (tests/fuzz/cases/boolean_failed-772.jsonl): a d30
  // cylinder through a 55 x 57.5 block passes 0.08 mm inside its corner, so
  // the corner comes off as a tiny solid of its own. Its volume is under the
  // check's tolerance, and the check read "not more than the tolerance" as
  // "turned inside out" and refused an ordinary cut.
  const CADShape block = Box(-27.5, -28.75, 0, 55, 57.5, 17.5);
  const CADShape tool(
      BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(17.5, 17.5, -1), gp_Dir(0, 0, 1)),
                               15.0, 20.0)
          .Shape());
  const CADShape cut(
      BRepAlgoAPI_Cut(block.GetShape(), tool.GetShape()).Shape());
  REQUIRE(cut.SolidCount() == 2); // the block and the corner's sliver
  const std::string why =
      BooleanRefusal("P1", BooleanOp::Subtract, "Base", block, tool, cut);
  INFO(why);
  CHECK(why.empty());
}

// The fuzzy retry's tolerance is the operand's SIZE
// (docs/modeling/README.md#a-refused-boolean-gets-one-fuzzy-retry), read off
// the tight box. The conservative box bounds a B-spline face by every pole
// of its surface: a 10 mm square cut from a 2000 mm B-spline surface, as
// some exporters write a face, and pushed 10 mm, read 2828 mm across where
// it is 17, and the retry ran at 0.028 mm -- past where the measured window
// starts merging geometry.
TEST_CASE("The fuzzy tolerance reads an operand's tight size",
          "[boolean][fuzzy]") {
  Handle(Geom_Plane) plane = new Geom_Plane(gp::XOY());
  Handle(Geom_RectangularTrimmedSurface) big =
      new Geom_RectangularTrimmedSurface(plane, -1000.0, 1000.0, -1000.0,
                                         1000.0);
  Handle(Geom_BSplineSurface) spline =
      GeomConvert::SurfaceToBSplineSurface(big);
  const TopoDS_Face face =
      BRepBuilderAPI_MakeFace(spline, 0.0, 10.0, 0.0, 10.0, 1e-7);
  const CADShape block(BRepPrimAPI_MakePrism(face, gp_Vec(0, 0, 10)).Shape());
  const double diag = std::sqrt(300.0); // 10 x 10 x 10
  CHECK_THAT(FuzzyTolerance(block, block), WithinRel(1e-5 * diag, 1e-6));
}

// tools/fuzz.py --metamorphic: a body united with itself moved 1e-6 mm. The
// exact boolean breaks down on faces that nearly coincide; the fuzzy retry
// builds the solid, and was refused for a face "INSIDE" the tool that lies
// 3e-7 mm under it, on its boundary at the check's own tolerance
// (docs/modeling/README.md#a-face-on-the-tools-boundary).
TEST_CASE("A body united with itself moved a nanometre keeps its volume",
          "[boolean][fuzzy]") {
  // Three quarters of a ring, r 2.5 to 27.5, 15 high.
  const gp_Ax2 up(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
  const double turn = 1.5 * M_PI;
  const CADShape ring(
      BRepAlgoAPI_Cut(BRepPrimAPI_MakeCylinder(up, 27.5, 15.0, turn).Shape(),
                      BRepPrimAPI_MakeCylinder(up, 2.5, 15.0).Shape())
          .Shape());
  const double section = 0.75 * M_PI * (27.5 * 27.5 - 2.5 * 2.5);
  const double volume = section * 15.0;
  const double area =
      2 * section + 0.75 * 2 * M_PI * (27.5 + 2.5) * 15.0 + 2 * 25.0 * 15.0;
  REQUIRE_THAT(ring.Volume(), WithinRel(volume, 1e-9));
  int retried = 0;
  for (const glm::dvec3& way :
       {glm::dvec3(1, 0, 0), glm::dvec3(0, 0, 1), glm::dvec3(1, 1, 1),
        glm::dvec3(-0.6, 0.5, 0.62), glm::dvec3(0.3, -0.9, 0.2),
        glm::dvec3(-0.26, -0.85, 0.45)}) {
    const glm::dvec3 nudge = glm::normalize(way) * 1e-6;
    INFO("nudge " << nudge.x << " " << nudge.y << " " << nudge.z);
    const CADShape moved =
        ring.Transformed(glm::translate(glm::dmat4(1.0), nudge));
    // The check alone: the ring itself is their union, to the nudge.
    CHECK(BooleanRefusal("Self", BooleanOp::Union, "Ring", ring, moved, ring)
              .empty());
    const CheckedBoolean both =
        CheckedBooleanNamed("Self", BooleanOp::Union, "Ring", ring,
                            ElementMap{}, moved, ElementMap{}, 9);
    INFO(both.refusal << both.error);
    REQUIRE(both.shape.IsValid());
    retried += both.fuzzy > 0.0;
    CHECK(both.shape.SolidCount() == 1);
    CHECK(both.shape.Volume() > volume * (1 - 1e-9));
    CHECK(both.shape.Volume() < volume * (1 + 1e-9) + area * 1e-6);
    Measure::GeometryChecks checks;
    checks.tolerances = true; // what check_geometry asks
    CHECK(Measure::CheckGeometry(both.shape, checks).valid);
  }
  CHECK(retried > 0); // the case is still one the exact boolean fails
}

// The face that lies on the tool is told from one that is inside it: the
// same ring, a tool 0.01 mm larger all round.
TEST_CASE("A face a hundredth inside the tool is still refused",
          "[boolean][fuzzy]") {
  const auto disc = [](double grow) {
    return CADShape(
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -grow), gp_Dir(0, 0, 1)),
                                 10.0 + grow, 15.0 + 2 * grow)
            .Shape());
  };
  CHECK_FALSE(BooleanRefusal("Self", BooleanOp::Union, "Disc", disc(0.0),
                             disc(0.01), disc(0.0))
                  .empty());
}

// A retry's fuzzy value is wider than a gap a model may have: 0.0002 mm
// between two blocks is closed by a retry at 0.0008. A tool of two solids, one
// the target a nanometre off (which the exact boolean fails on) and one
// standing that far clear of it, must not come back as one solid.
TEST_CASE("A retried union does not close a gap between two solids",
          "[boolean][fuzzy]") {
  const gp_Ax2 up(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
  const CADShape ring(
      BRepAlgoAPI_Cut(
          BRepPrimAPI_MakeCylinder(up, 27.5, 15.0, 1.5 * M_PI).Shape(),
          BRepPrimAPI_MakeCylinder(up, 2.5, 15.0).Shape())
          .Shape());
  const double gap = 2e-4;
  int refused = 0;
  const CADShape lid(
      BRepPrimAPI_MakeBox(gp_Pnt(5, 5, 15.0 + gap), 10, 10, 3).Shape());
  for (const glm::dvec3& way :
       {glm::dvec3(1, 1, 1), glm::dvec3(-0.6, 0.5, 0.62),
        glm::dvec3(0.3, -0.9, 0.2), glm::dvec3(-0.26, -0.85, 0.45)}) {
    const CADShape moved = ring.Transformed(
        glm::translate(glm::dmat4(1.0), glm::normalize(way) * 1e-6));
    TopoDS_Compound two;
    BRep_Builder builder;
    builder.MakeCompound(two);
    builder.Add(two, moved.GetShape());
    builder.Add(two, lid.GetShape());
    const CheckedBoolean out =
        CheckedBooleanNamed("Lid", BooleanOp::Union, "Ring", ring, ElementMap{},
                            CADShape(two), ElementMap{}, 9);
    INFO("fuzzy " << out.fuzzy << " " << out.refusal << out.error);
    // Refused, or both solids whole.
    if (out.shape.IsValid()) {
      CHECK(out.shape.SolidCount() == 2);
      continue;
    }
    refused++;
    CHECK_THAT(out.refusal, ContainsSubstring("closed a gap of 0.0002 mm"));
  }
  CHECK(refused > 0); // a retry still runs into the gap
}

namespace {
CADShape Ball(double x, double y, double z, double r) {
  return CADShape(BRepPrimAPI_MakeSphere(gp_Pnt(x, y, z), r).Shape());
}

// What `op` kept on `a` and `b`, judged by volume alone: nothing (it was
// refused), or a result of `want` mm3. Either is right, and which one it is
// follows the kernel's version. Returns whether it was refused.
bool RefusedOrRight(BooleanOp op, const CADShape& a, const CADShape& b,
                    double want) {
  const CheckedBoolean out = CheckedBooleanNamed(
      "Op", op, "Body", a, ElementMap{}, b, ElementMap{}, 9);
  INFO("op " << static_cast<int>(op) << ": " << out.refusal << out.error);
  CHECK(out.error.empty());
  if (!out.refusal.empty())
    return true;
  CHECK_THAT(out.shape.Volume(), WithinAbs(want, 1e-3));
  return false;
}
} // namespace

// OpenCASCADE 7.9.3 does not see that a ball and the same ball with a hole
// beside its middle share their surface: the cut takes nothing, the union is
// both of them, the intersection is empty. All three are valid solids whose
// faces lie ON the tool, and all three were kept.
TEST_CASE("Two balls that share their surface are not kept as if apart",
          "[boolean]") {
  const CADShape ball = Ball(10, 0, 15, 10);
  const CADShape bored(
      BRepAlgoAPI_Cut(Ball(10, 0, 15, 10).GetShape(),
                      BRepPrimAPI_MakeCylinder(
                          gp_Ax2(gp_Pnt(10, 5, 0), gp_Dir(0, 0, 1)), 5.0, 10.0)
                          .Shape())
          .Shape());
  const double whole = 4.0 / 3.0 * M_PI * 1000.0;
  CHECK_THAT(ball.Volume(), WithinRel(whole, 1e-9));
  REQUIRE(bored.Volume() < whole - 100.0);
  REQUIRE(Measure::CheckGeometry(bored).valid);
  RefusedOrRight(BooleanOp::Subtract, ball, bored, whole - bored.Volume());
  RefusedOrRight(BooleanOp::Union, ball, bored, whole);
  RefusedOrRight(BooleanOp::Intersect, ball, bored, bored.Volume());
  // The same question of one shape: solids that overlap, touch, lie apart.
  CHECK(SolidsOverlapAt(CADShape::CompoundOf({ball, bored})).has_value());
  const CADShape a = Box(0, 0, 0, 10, 10, 10);
  CHECK_FALSE(SolidsOverlapAt(CADShape::CompoundOf(
      {a, Box(10, 0, 0, 5, 5, 5), Box(50, 0, 0, 5, 5, 5)})));
  CHECK(SolidsOverlapAt(CADShape::CompoundOf({a, Box(9, 0, 0, 5, 5, 5)})));
}

// Parts that stand side by side: a plate's pieces, each inside the box of the
// next, all apart. What asking them costs is the kernel's classifier, a
// millisecond a point on a gear or a thread, and an export of nine pieces
// spent five minutes there hearing OUT. Triangles say OUT for them, so the
// classifier is asked of none, and a union asks only the solids it made.
TEST_CASE("Solids that stand apart cost the overlap check no classification",
          "[boolean][export]") {
  // Rings round one axis, 0.5 mm of air between one and the next.
  const auto ring = [](int k) {
    const gp_Ax2 up(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
    return CADShape(
        BRepAlgoAPI_Cut(
            BRepPrimAPI_MakeCylinder(up, 5.0 + k, 4.0 + 0.1 * k).Shape(),
            BRepPrimAPI_MakeCylinder(up, 4.5 + k, 4.0 + 0.1 * k).Shape())
            .Shape());
  };
  constexpr size_t kRings = 12;
  std::vector<CADShape> rings;
  double sum = 0.0;
  for (size_t k = 0; k < kRings; k++) {
    rings.push_back(ring(static_cast<int>(k)));
    sum += rings.back().Volume();
  }
  OverlapWork was = OverlapWorkOnThisThread();
  const auto spent = [&was] {
    const OverlapWork now = OverlapWorkOnThisThread();
    const OverlapWork cost{now.pairs - was.pairs,
                           now.classified - was.classified};
    was = now;
    return cost;
  };
  const CADShape plate = CADShape::CompoundOf(rings);
  CHECK_FALSE(SolidsOverlapAt(plate));
  OverlapWork cost = spent();
  CHECK(cost.pairs == kRings * (kRings - 1) / 2);
  CHECK(cost.classified == 0);

  // One more, added to the body of them all: asked against each of them, and
  // they not against each other.
  const CADShape next = ring(static_cast<int>(kRings));
  CHECK_FALSE(
      RefusedOrRight(BooleanOp::Union, plate, next, sum + next.Volume()));
  cost = spent();
  CHECK(cost.pairs == kRings);
  CHECK(cost.classified == 0);

  // And it still sees one laid across them.
  rings.push_back(Box(4, -0.2, 1, 13, 0.4, 1));
  CHECK(SolidsOverlapAt(CADShape::CompoundOf(rings)));
  CHECK(spent().classified > 0);
}

// Two balls that cross, fused: the smaller was swallowed whole, half of it
// outside the larger. And a ball centred on a cylinder's rim, cut by it: the
// cut took nothing, and the ball came back whole.
TEST_CASE("A boolean of a ball loses nothing and leaves nothing", "[boolean]") {
  const CADShape small = Ball(0, 0, 10, 5), large = Ball(0, 10, 5, 10);
  const double d = std::sqrt(125.0), sum = 15.0, diff = 5.0;
  const double lens = M_PI * (sum - d) * (sum - d) *
                      (d * d + 2.0 * d * sum - 3.0 * diff * diff) / (12.0 * d);
  const double fused = 4.0 / 3.0 * M_PI * (1000.0 + 125.0) - lens;
  RefusedOrRight(BooleanOp::Union, small, large, fused);
  RefusedOrRight(BooleanOp::Union, large, small, fused);
  RefusedOrRight(BooleanOp::Intersect, small, large, lens);

  const CADShape ball = Ball(15, 0, 0, 2.5);
  const CADShape cylinder(
      BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(15, 5, 0), gp_Dir(0, 0, 1)), 5, 5)
          .Shape());
  const CheckedBoolean cut =
      CheckedBooleanNamed("Op", BooleanOp::Subtract, "Body", ball, ElementMap{},
                          cylinder, ElementMap{}, 9);
  INFO(cut.refusal << cut.error);
  // A quarter of the ball, less what the rim curves away from it.
  if (cut.refusal.empty()) {
    CHECK(cut.shape.Volume() < 0.85 * ball.Volume());
    CHECK(cut.shape.Volume() > 0.75 * ball.Volume());
  }
}

// A ball standing on a block at one point, and an exact copy of the pair:
// the intersection came back as the block alone.
TEST_CASE("An intersection does not lose one of its solids", "[boolean]") {
  const auto pair = [] {
    return CADShape(BRepAlgoAPI_Fuse(Ball(0, 0, 0, 5).GetShape(),
                                     Box(-10, -10, -15, 20, 20, 10).GetShape())
                        .Shape());
  };
  const double want = 4000.0 + 4.0 / 3.0 * M_PI * 125.0;
  const CADShape a = pair(), b = pair();
  REQUIRE(a.SolidCount() == 2);
  CHECK_THAT(a.Volume(), WithinRel(want, 1e-9));
  RefusedOrRight(BooleanOp::Intersect, a, b, want);
  RefusedOrRight(BooleanOp::Union, a, b, want);
  RefusedOrRight(BooleanOp::Subtract, a, b, 0.0);
}

// The same pair made as a body is, by a union: the block's face under the
// ball's pole kept the point of touch as an INTERNAL vertex, and with it
// every boolean of the pair with an exact copy lost the ball or kept both
// copies of it, and was refused. The union leaves no such point
// (docs/modeling/README.md#two-shells-that-touch-keep-nothing-of-each-other),
// and each is built, and right.
TEST_CASE("A ball standing on a block is cut by its own copy", "[boolean]") {
  const auto pair = [] {
    const CheckedBoolean made = CheckedBooleanNamed(
        "Pair", BooleanOp::Union, "Ball", Ball(0, 0, 0, 5), ElementMap{},
        Box(-10, -10, -15, 20, 20, 10), ElementMap{}, 9);
    INFO(made.refusal << made.error);
    REQUIRE(made.shape.IsValid());
    return made.shape;
  };
  const double want = 4000.0 + 4.0 / 3.0 * M_PI * 125.0;
  const CADShape a = pair(), b = pair();
  REQUIRE(a.SolidCount() == 2);
  CHECK_THAT(a.Volume(), WithinRel(want, 1e-9));
  CHECK_FALSE(RefusedOrRight(BooleanOp::Intersect, a, b, want));
  CHECK_FALSE(RefusedOrRight(BooleanOp::Union, a, b, want));
  CHECK_FALSE(RefusedOrRight(BooleanOp::Subtract, a, b, 0.0));
}

// A cone, two blocks and a bar that share edges and faces, less an exact
// copy: 2668 of its 4364 mm3 stayed, one valid solid with every face ON the
// tool, so no face of it lay inside.
TEST_CASE("A cut leaves no solid that lies inside its tool", "[boolean]") {
  const auto build = [] {
    const auto add = [](const TopoDS_Shape& a, const CADShape& b) {
      return BRepAlgoAPI_Fuse(a, b.GetShape()).Shape();
    };
    TopoDS_Shape s = BRepPrimAPI_MakeCone(
                         gp_Ax2(gp_Pnt(15, 0, 10), gp_Dir(0, 1, 0)), 10, 5, 15)
                         .Shape();
    s = add(s, Box(10, 15, 0, 15, 10, 5));
    s = add(s, Box(5, 10, 15, 10, 5, 2.5));
    return CADShape(add(s, Box(0, 5, 0, 5, 10, 15)));
  };
  const CADShape a = build(), b = build();
  REQUIRE(Measure::CheckGeometry(a).valid);
  RefusedOrRight(BooleanOp::Subtract, a, b, 0.0);
  RefusedOrRight(BooleanOp::Union, a, b, a.Volume());
  RefusedOrRight(BooleanOp::Intersect, a, b, a.Volume());

  // Any copy left whole is refused, and the plug a hollow tool leaves -- all
  // its faces on the tool too, and outside it -- is kept.
  const CADShape block = Box(0, 0, 0, 20, 20, 20), core = Box(5, 5, 5, 9, 9, 9);
  const std::string why =
      BooleanRefusal("Cut", BooleanOp::Subtract, "Block", block, block, block);
  CHECK(why.find("INSIDE the tool") != std::string::npos);
  const CADShape hollow(
      BRepAlgoAPI_Cut(block.GetShape(), core.GetShape()).Shape());
  CHECK_FALSE(
      RefusedOrRight(BooleanOp::Subtract, block, hollow, 9.0 * 9.0 * 9.0));
  CHECK_FALSE(RefusedOrRight(BooleanOp::Intersect, block, hollow,
                             8000.0 - 9.0 * 9.0 * 9.0));
}

// A cut asks only the bodies its box reaches: one far from the tool keeps
// its shape and its names exactly (the same TShape), as one the boolean
// found untouched always did.
TEST_CASE("A cut leaves a body out of its reach exactly as it was",
          "[boolean][body-mode]") {
  std::vector<Body> bodies;
  bodies.push_back(
      {"Near",
       CADShape(BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 0), 20, 20, 5).Shape()), "",
       1});
  bodies.push_back(
      {"Far",
       CADShape(BRepPrimAPI_MakeBox(gp_Pnt(100, 0, 0), 20, 20, 5).Shape()), "",
       2});
  bodies[1].elementMap.names[0] = "far-face";
  const TopoDS_Shape farBefore = bodies[1].shape.GetShape();
  const double nearBefore = bodies[0].shape.Volume();
  const CADShape tool(BRepPrimAPI_MakeCylinder(
                          gp_Ax2(gp_Pnt(10, 10, -1), gp_Dir(0, 0, 1)), 2.5, 7.0)
                          .Shape());
  std::string warning, error;
  REQUIRE(ApplyBodyMode(bodies, tool, ElementMap{}, ExtrudeMode::Cut, "Hole",
                        "", 9, &warning, &error));
  CHECK(error.empty());
  CHECK(warning.empty());
  REQUIRE(bodies.size() == 2);
  CHECK(bodies[1].shape.GetShape().IsEqual(farBefore));
  CHECK(bodies[1].elementMap.names.at(0) == "far-face");
  CHECK_THAT(bodies[0].shape.Volume(),
             WithinRel(nearBefore - M_PI * 2.5 * 2.5 * 5.0, 1e-9));
}

// docs/modeling/kernel-cases.md: a cylinder of radius 10 along X dipping
// 0.001 mm into the top of a 60 x 40 x 20 block leaves a groove of 0.0113
// mm3, 2.4e-7 of the block. The cut was judged by volume alone, under a 1e-6
// floor, and dropped as "removed no material". A cylinder resting ON the top
// along a line removes nothing, and must still leave the block as it was.
// A cone's base rim touching a ball from inside, at one point: the union
// leaves a vertex there with a tolerance of 3.3 mm. The union is right, but
// the checks of anything built on it reach as far as that tolerance and pass
// over the place: the intersection of the union with the cone-and-box it
// holds lost 65 mm3 there, with no warning (random boolean pairs, seed
// 8439).
TEST_CASE("A loose vertex does not hide a wrong boolean", "[boolean]") {
  const CADShape cone(
      BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(5, 0, 0), gp_Dir(0, 0, 1)), 5.0, 2.5,
                           15.0)
          .Shape());
  const CheckedBoolean a =
      CheckedBooleanNamed("A", BooleanOp::Union, "Cone", cone, ElementMap{},
                          Box(0, 5, 0, 2.5, 10, 2.5), ElementMap{}, 9);
  INFO("A: " << a.refusal << a.error);
  REQUIRE(a.shape.IsValid());
  const double whole = a.shape.Volume();
  CHECK_THAT(whole, WithinAbs(749.7, 0.1));
  const CheckedBoolean b =
      CheckedBooleanNamed("B", BooleanOp::Union, "A", a.shape, ElementMap{},
                          Ball(5, 5, 0, 10), ElementMap{}, 9);
  INFO("B: " << b.refusal << b.error << " " << b.warning);
  if (!b.shape.IsValid()) {
    CHECK_FALSE(b.refusal.empty()); // refused, saying why
    return;
  }
  // Kept: then right (4405.4 +- 1.5 mm3 by 2e7 points sampled from the
  // primitives' own equations), and A lies inside it.
  CHECK_THAT(b.shape.Volume(), WithinAbs(4405.4, 4.0));
  RefusedOrRight(BooleanOp::Intersect, a.shape, b.shape, whole);
  RefusedOrRight(BooleanOp::Intersect, b.shape, a.shape, whole);
}

TEST_CASE("A cut 0.001 mm deep is kept and one that only touches is not",
          "[boolean][body-mode]") {
  const auto groove = [](double dip) {
    std::vector<Body> bodies;
    bodies.push_back(
        {"Block",
         CADShape(BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 0), 60, 40, 20).Shape()), "",
         1});
    const CADShape tool(
        BRepPrimAPI_MakeCylinder(
            gp_Ax2(gp_Pnt(-5, 20, 30 - dip), gp_Dir(1, 0, 0)), 10.0, 70.0)
            .Shape());
    std::string warning, error;
    REQUIRE(ApplyBodyMode(bodies, tool, ElementMap{}, ExtrudeMode::Cut,
                          "Groove", "", 9, &warning, &error));
    CHECK(error.empty());
    REQUIRE(bodies.size() == 1);
    return std::pair{bodies[0], warning};
  };
  {
    const auto [body, warning] = groove(1e-3);
    // A circular segment of depth h in r: r^2 acos((r-h)/r) - (r-h)
    // sqrt(2rh - h^2), times the block's 60.
    const double r = 10, h = 1e-3;
    const double segment =
        r * r * std::acos((r - h) / r) - (r - h) * std::sqrt(2 * r * h - h * h);
    CHECK_THAT(body.shape.Volume(), WithinRel(48000.0 - 60 * segment, 1e-12));
    CHECK(warning.find("removed no material") == std::string::npos);
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(body.shape.GetShape(), TopAbs_FACE, faces);
    CHECK(faces.Extent() == 8); // the top split in two, and the groove
  }
  {
    const auto [body, warning] = groove(0.0);
    CHECK_THAT(body.shape.Volume(), WithinRel(48000.0, 1e-12));
    CHECK(warning.find("removed no material") != std::string::npos);
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(body.shape.GetShape(), TopAbs_FACE, faces);
    CHECK(faces.Extent() == 6);
  }
}

// The add side of the same floor (the action matrix's fuzz/13 face.extrude_add
// on a 0.11 mm sliver of a face): a pin 0.1 mm across standing 1 mm proud of
// a 60 x 40 x 20 block adds 0.00785 mm3, 1.6e-7 of the block, and was
// dropped as "add merged no new material -- the tool lies entirely inside
// the target body". One that does lie inside still merges nothing.
TEST_CASE("A tiny add is kept and one inside the body is not",
          "[boolean][body-mode]") {
  const auto pin = [](double z0) {
    std::vector<Body> bodies;
    bodies.push_back(
        {"Block",
         CADShape(BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 0), 60, 40, 20).Shape()), "",
         1});
    const CADShape tool(
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(30, 20, z0), gp_Dir(0, 0, 1)),
                                 0.05, 1.0)
            .Shape());
    std::string warning, error;
    REQUIRE(ApplyBodyMode(bodies, tool, ElementMap{}, ExtrudeMode::Add, "Pin",
                          "", 9, &warning, &error));
    CHECK(error.empty());
    REQUIRE(bodies.size() == 1);
    return std::pair{bodies[0], warning};
  };
  {
    const auto [body, warning] = pin(20.0); // on the top, standing out
    CHECK_THAT(body.shape.Volume(),
               WithinRel(48000.0 + M_PI * 0.05 * 0.05 * 1.0, 1e-12));
    CHECK(warning.find("merged no new material") == std::string::npos);
  }
  {
    const auto [body, warning] = pin(10.0); // buried
    CHECK_THAT(body.shape.Volume(), WithinRel(48000.0, 1e-12));
    CHECK(warning.find("merged no new material") != std::string::npos);
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(body.shape.GetShape(), TopAbs_FACE, faces);
    CHECK(faces.Extent() == 6);
  }
}

// Two cylinders on one axis united with a third across them: the exact
// union is refused and the fuzzy retry's was kept 75 mm3 short, its checks'
// samples passing over the place (random boolean pairs, seed 966). The right
// volume is 1988.3 +- 0.6 mm3, by 4e7 points sampled from the cylinders' own
// equations.
TEST_CASE("A union kept through the fuzzy retry is not short", "[boolean]") {
  const gp_Dir x(1, 0, 0);
  const CADShape pair(
      BRepAlgoAPI_Fuse(
          BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 5, 5), x), 5.0, 10.0)
              .Shape(),
          BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(5, 5, 5), x), 2.5, 10.0)
              .Shape())
          .Shape());
  const CADShape upright(
      BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 5), gp_Dir(0, 0, 1)), 5.0,
                               15.0)
          .Shape());
  const CheckedBoolean out =
      CheckedBooleanNamed("Up", BooleanOp::Union, "Pair", pair, ElementMap{},
                          upright, ElementMap{}, 9);
  INFO(out.refusal << out.error << " / " << out.warning << " / fuzzy "
                   << out.fuzzy << " / tolerance "
                   << Measure::MaxToleranceMm(out.shape));
  CHECK(out.error.empty());
  if (out.shape.IsValid())
    CHECK_THAT(out.shape.Volume(), WithinAbs(1988.3, 2.0));
  else
    CHECK_FALSE(out.refusal.empty());
}

namespace {

// The pieces of a binary STL connected through its edges, its vertices
// within 1e-4 mm taken as one: what tools/kernel_cases.py counts as shells.
int StlPieces(const std::string& path) {
  std::FILE* f = std::fopen(path.c_str(), "rb");
  REQUIRE(f != nullptr);
  char header[80];
  uint32_t n = 0;
  REQUIRE(std::fread(header, 1, 80, f) == 80);
  REQUIRE(std::fread(&n, 4, 1, f) == 1);
  std::vector<std::array<float, 3>> points;
  std::map<std::array<long long, 3>, std::vector<int>> cells;
  const double weld = 1e-4;
  const auto vertex = [&](const float* p) {
    std::array<long long, 3> key;
    for (int k = 0; k < 3; k++)
      key[k] = static_cast<long long>(std::floor(p[k] / weld));
    for (int dx = -1; dx <= 1; dx++)
      for (int dy = -1; dy <= 1; dy++)
        for (int dz = -1; dz <= 1; dz++) {
          const auto it = cells.find({key[0] + dx, key[1] + dy, key[2] + dz});
          if (it == cells.end())
            continue;
          for (const int i : it->second)
            if (std::hypot(points[i][0] - p[0], points[i][1] - p[1],
                           points[i][2] - p[2]) <= weld)
              return i;
        }
    points.push_back({p[0], p[1], p[2]});
    cells[key].push_back(static_cast<int>(points.size()) - 1);
    return static_cast<int>(points.size()) - 1;
  };
  std::vector<int> parent;
  const std::function<int(int)> find = [&](int a) {
    return parent[a] == a ? a : parent[a] = find(parent[a]);
  };
  std::map<std::pair<int, int>, int> firstOf; // edge -> a triangle on it
  uint32_t read = 0;
  for (; read < n; read++) {
    float data[12];
    uint16_t attr = 0;
    if (std::fread(data, 4, 12, f) != 12 || std::fread(&attr, 2, 1, f) != 1)
      break;
    const int tri[3] = {vertex(data + 3), vertex(data + 6), vertex(data + 9)};
    if (tri[0] == tri[1] || tri[1] == tri[2] || tri[0] == tri[2])
      continue;
    const int me = static_cast<int>(parent.size());
    parent.push_back(me);
    for (int k = 0; k < 3; k++) {
      const std::pair<int, int> edge = std::minmax(tri[k], tri[(k + 1) % 3]);
      const auto [it, fresh] = firstOf.emplace(edge, me);
      if (!fresh)
        parent[find(me)] = find(it->second);
    }
  }
  std::fclose(f);
  REQUIRE(read == n);
  std::set<int> roots;
  for (int i = 0; i < static_cast<int>(parent.size()); i++)
    roots.insert(find(i));
  return static_cast<int>(roots.size());
}

} // namespace

// A box 20 x 30 x 22.5 less a whole cylinder r 2.5, 10 long, lying inside it
// against a wall (and against two, and lying along X on the floor): the
// cavity is a shell of its own, and the boolean left its line of touch in
// the wall's face, where the wall's triangles ended on it as the cavity's
// did, so the exported mesh was one piece
// (solidcore/booleans/17439-cylinder-cavity-*, the kernel cases).
TEST_CASE("A cavity touching the outer skin along a line meshes apart from it",
          "[boolean][mesh]") {
  const CADShape box = Box(25, 5, 12.5, 20, 30, 22.5);
  const auto cylinder = [](gp_Pnt base, gp_Dir axis) {
    return CADShape(
        BRepPrimAPI_MakeCylinder(gp_Ax2(base, axis), 2.5, 10.0).Shape());
  };
  const double volume = 13500.0 - M_PI * 2.5 * 2.5 * 10.0;
  const std::string path =
      (std::filesystem::temp_directory_path() /
       ("cavity-touch-" + std::to_string(::getpid()) + ".stl"))
          .string();
  for (const auto& [what, tool] :
       {std::pair{"against a wall",
                  cylinder(gp_Pnt(30, 7.5, 22.5), gp_Dir(0, 0, 1))},
        std::pair{"along X on the floor",
                  cylinder(gp_Pnt(30, 20, 15), gp_Dir(1, 0, 0))},
        std::pair{"against two walls",
                  cylinder(gp_Pnt(27.5, 7.5, 22.5), gp_Dir(0, 0, 1))}}) {
    INFO(what);
    const CheckedBoolean cut =
        CheckedBooleanNamed("Cavity", BooleanOp::Subtract, "Box", box,
                            ElementMap{}, tool, ElementMap{}, 9);
    INFO(cut.refusal << cut.error);
    REQUIRE(cut.shape.IsValid());
    CHECK_THAT(cut.shape.Volume(), WithinRel(volume, 1e-9));
    int shells = 0;
    for (TopExp_Explorer ex(cut.shape.GetShape(), TopAbs_SHELL); ex.More();
         ex.Next())
      shells++;
    CHECK(shells == 2);
    CHECK(Measure::CheckGeometry(cut.shape).valid);
    REQUIRE(CADKernel::Instance().SaveSTL(path, cut.shape, 0.01, 0.5));
    CHECK(StlPieces(path) == 2);
  }
  std::filesystem::remove(path);
}
