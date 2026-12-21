// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "TestPaths.h"
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "common/RuntimePaths.h"
#include "core/Document.h"
#include "core/features/FastenerFeature.h"
#include "core/io/Serialization.h"
#include "core/parts/AxisStack.h"
#include "core/parts/FastenerProfile.h"
#include "core/parts/FastenerTable.h"

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBndLib.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <Bnd_Box.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS_Compound.hxx>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
namespace fs = std::filesystem;

TEST_CASE("Axis traversal keeps material when the ray has one crossing",
          "[parts][axis]") {
  Body body;
  body.shape = CADShape(BRepPrimAPI_MakeBox(gp_Pnt(-5, -5, 20), 10, 10, 20));
  const std::vector<parts::PlacedBody> placed{{&body, glm::mat4(1), "plate"}};
  SECTION("The search limit is inside material") {
    const auto spans = parts::TraverseAxis(placed, {0, 0, 0}, {0, 0, 1}, 0, 30);
    REQUIRE(spans.size() == 1);
    CHECK_THAT(spans[0].enter, WithinAbs(20, 1e-6));
    CHECK_THAT(spans[0].exit, WithinAbs(30, 1e-6));
    CHECK(parts::JointEnd(spans, spans, 0).blind);
  }
  SECTION("A joint that ends before the obstruction is not blind") {
    // The far-end pick says where the joint stops. Reading `blind` off the
    // axis alone refused a nut on every through-bolt whose line happened to
    // carry on into another part — a quad's arm bolt with its nyloc on the
    // mid plate, refused because the top plate is 15 mm further up.
    const auto spans = parts::TraverseAxis(placed, {0, 0, 0}, {0, 0, 1}, 0, 30);
    REQUIRE(spans.size() == 1);
    const parts::JointExtent stops = parts::JointEnd(spans, spans, 12.0);
    CHECK_FALSE(stops.blind);
    CHECK_THAT(stops.end, WithinAbs(12.0, 1e-6));
    // ... but a bound PAST it does not reach past the material either.
    const parts::JointExtent past = parts::JointEnd(spans, spans, 40.0);
    CHECK(past.blind);
    CHECK_THAT(past.end, WithinAbs(20.0, 1e-6));
  }
  SECTION("A gap no screw of the size spans ends the joint") {
    // A plate and a block 200 mm further along the axis (a yoke's base and
    // the camera above it): no M4 is longer than 40, so the joint is the
    // plate alone, and it is not blind -- a nut goes on its far face.
    const std::vector<parts::StackSegment> stack{{"base", 1, 1, 0.0, 12.8},
                                                 {"camera", 2, 2, 212.8, 300}};
    const std::vector<parts::StackSegment> onAxis{{"camera", 2, 2, 212.8, 300}};
    const parts::JointExtent unbounded = parts::JointEnd(stack, onAxis, 0.0);
    CHECK(unbounded.blind); // what it said: a blind hole in the camera
    const parts::JointExtent bounded =
        parts::JointEnd(stack, onAxis, 0.0, 0.0, 40.0);
    CHECK_FALSE(bounded.blind);
    CHECK_THAT(bounded.end, WithinAbs(12.8, 1e-9));
    // A gap a screw CAN span is still spanned (and named by the caller).
    const std::vector<parts::StackSegment> near{{"a", 1, 1, 0.0, 5.0},
                                                {"b", 2, 2, 8.0, 13.0}};
    CHECK_THAT(parts::JointEnd(near, {}, 0.0, 0.0, 40.0).end,
               WithinAbs(13.0, 1e-9));
  }
  SECTION("The ray starts inside material") {
    const auto spans =
        parts::TraverseAxis(placed, {0, 0, 25}, {0, 0, 1}, 0, 50);
    REQUIRE(spans.size() == 1);
    CHECK_THAT(spans[0].enter, WithinAbs(0, 1e-6));
    CHECK_THAT(spans[0].exit, WithinAbs(15, 1e-6));
  }
}

TEST_CASE("Axis traversal casts its bodies side by side and answers as one "
          "thread does",
          "[parts][axis]") {
  // Twelve plates down one axis, every third with a hole the bundle runs
  // round and some turned: enough bodies that the rays go to workers.
  std::vector<Body> bodies(12);
  std::vector<parts::PlacedBody> placed;
  for (size_t i = 0; i < bodies.size(); i++) {
    TopoDS_Shape plate = BRepPrimAPI_MakeBox(gp_Pnt(-20, -20, 0), 40, 40,
                                             1.0 + 0.5 * static_cast<double>(i))
                             .Shape();
    if (i % 3 == 0)
      plate = CADShape(plate)
                  .Difference(CADShape(
                      BRepPrimAPI_MakeCylinder(
                          gp_Ax2(gp_Pnt(0, 0, -1), gp_Dir(0, 0, 1)), 3.0, 50.0)
                          .Shape()))
                  .GetShape();
    bodies[i].shape = CADShape(plate);
    const glm::dmat4 world =
        glm::translate(glm::dmat4(1), glm::dvec3(0, 0, 10.0 * i)) *
        glm::rotate(glm::dmat4(1), 0.3 * static_cast<double>(i),
                    glm::dvec3(0, 0, 1));
    placed.push_back({&bodies[i], world, "plate " + std::to_string(i), i, i});
  }
  struct Threads {
    explicit Threads(const char* n) {
      if (const char* was = std::getenv("LOBOLE_SWEEP_THREADS"))
        m_was = was;
      setenv("LOBOLE_SWEEP_THREADS", n, 1);
    }
    ~Threads() {
      if (m_was.empty())
        unsetenv("LOBOLE_SWEEP_THREADS");
      else
        setenv("LOBOLE_SWEEP_THREADS", m_was.c_str(), 1);
    }
    std::string m_was;
  };
  for (const double probe : {0.0, 3.0}) {
    const auto traverse = [&](const char* n) {
      Threads pin(n);
      return parts::TraverseAxis(placed, {0, 0, -5}, {0, 0, 1}, probe, 10000);
    };
    const auto serial = traverse("1");
    INFO("probe " << probe);
    // On the axis the holed plates are not crossed; round it, every one is.
    CHECK(serial.size() == (probe > 0.0 ? 12u : 8u));
    for (const char* n : {"3", "8"}) {
      const auto side = traverse(n);
      REQUIRE(side.size() == serial.size());
      for (size_t k = 0; k < serial.size(); k++) {
        CHECK(side[k].part == serial[k].part);
        CHECK(side[k].occurrence == serial[k].occurrence);
        CHECK(side[k].enter == serial[k].enter);
        CHECK(side[k].exit == serial[k].exit);
      }
    }
  }
}

TEST_CASE("Axis traversal finds a drill point's apex on the axis",
          "[parts][axis]") {
  // The gas grill's burner (tests/fixtures/grill_burner.brep, exported from
  // the generator's part): a tube with a blind tapped hole in its tail that
  // ends in a 118 degree drill point, its apex on the axis -- every tapped
  // Hole since v148. The fit of the M5 that holds it to the firebox was
  // refused as "the end of a SOLID, not a hole": the material from the apex
  // to the far end read as starting at the mouth of the hole.
  Body body;
  {
    TopoDS_Shape shape;
    BRep_Builder builder;
    const fs::path brep =
        fs::path(TestSourceDir()) / "tests/fixtures/grill_burner.brep";
    REQUIRE(BRepTools::Read(shape, brep.string().c_str(), builder));
    body.shape = CADShape(shape);
  }
  const double len = 508.5, apex = 495.238192700042;
  // Burner 1's placement in the grill: its +Z turned to +Y, the tail flush
  // with the inside of the firebox's back wall. The turn is what matters:
  // through it the ray reaches the part's frame 1e-13 off the axis.
  const glm::dvec3 at(-206.66666666666666, -238.0, 706.5);
  const glm::dquat turn(0.7071067811865476, -0.7071067811865475, 0, 0);
  const glm::dmat4 world =
      glm::translate(glm::dmat4(1), at) * glm::mat4_cast(turn);
  const std::vector<parts::PlacedBody> placed{{&body, world, "burner"}};
  // From the centre of the clearance hole's outer rim, 1.5 mm out.
  const glm::dvec3 rim(at.x, at.y + len + 1.5, at.z);
  const auto spans = parts::TraverseAxis(placed, rim, {0, -1, 0}, 0, 10000);
  REQUIRE(spans.size() == 1);
  CHECK_THAT(spans[0].enter, WithinAbs(1.5 + len - apex, 1e-3));
  CHECK_THAT(spans[0].exit, WithinAbs(1.5 + len, 1e-6));
}

// The vendored standard-parts tables (docs/parts/README.md#the-data).
//
// What these check is not the parser. It is that the DATA says what ISO says,
// because the vendored row is the specification a generated screw will be
// built from and checked against — the geometry is a means to it. A parser
// that reads a table with the wrong numbers in it passes every structural
// test and produces a screw that cannot be bought.
namespace {

// A table written to a temp dir, for the malformed cases. Real files cannot
// exercise them, and hand-editing the vendored ones would defeat the point of
// vendoring them unmodified.
struct TempTables {
  fs::path dir;
  TempTables() {
    // Unique per instance: two cases in one binary must not share a dir, and
    // `this` is the handiest unique number that needs no header.
    dir =
        fs::temp_directory_path() /
        ("designer_parts_" + std::to_string(reinterpret_cast<uintptr_t>(this)));
    fs::create_directories(dir);
    parts::SetDataDirForTesting(dir.string());
  }
  ~TempTables() {
    parts::SetDataDirForTesting("");
    std::error_code ec;
    fs::remove_all(dir, ec);
  }
  void Write(const std::string& name, const std::string& text) const {
    std::ofstream(dir / (name + ".csv")) << text;
  }
};

// The vendored tables, read from the SOURCE tree.
//
// `RuntimePaths::DataDir()` looks beside the running executable, and this
// binary lives in build/tests/ rather than beside `designer` — so it would
// resolve to build/share/lobole/parts and find nothing. test_ibl.cpp reaches
// the HDRI the same way, for the same reason. Staging is checked separately
// below, because "the content is right" and "the build put it where the app
// looks" are different claims and only one of them is about the data.
struct SourceTables {
  SourceTables() {
    parts::SetDataDirForTesting(std::string(TestSourceDir()) + "/assets/parts");
  }
  ~SourceTables() { parts::SetDataDirForTesting(""); }
};

} // namespace

TEST_CASE("parts: the vendored table is the specification", "[parts]") {
  const SourceTables tables;
  // ISO 4762 M6, read off the standard: 10 mm head diameter, 6 mm head
  // height, 5 mm hex socket, 1 mm pitch. If a future re-vendor moves a column
  // or shifts a row, this is what says so — and every generated screw is only
  // as right as these numbers.
  std::string error;
  const auto m6 = parts::Dimensions("iso4762def", "M6", &error);
  INFO(error);
  REQUIRE(m6.has_value());
  CHECK_THAT(m6->at("P"), WithinAbs(1.0, 1e-9));       // coarse pitch
  CHECK_THAT(m6->at("dk_max"), WithinAbs(10.0, 1e-9)); // head diameter
  CHECK_THAT(m6->at("k"), WithinAbs(6.0, 1e-9));       // head height
  // s_MEAN, not the nominal: ISO 4762 gives the socket a tolerance band and
  // this column is its middle, so an M6's 5 mm hex reads 5.06. Asserting 5.0
  // here failed, correctly — the column means what it says and the test did
  // not. Pinned at the real value so a re-vendor that shifts the column shows.
  CHECK_THAT(m6->at("s_mean"), WithinAbs(5.06, 1e-9));

  // And a second size, because one row agreeing could be luck: M10 is 16 mm
  // across the head, 10 high, an 8 mm socket, 1.5 mm pitch.
  const auto m10 = parts::Dimensions("iso4762def", "M10", &error);
  REQUIRE(m10.has_value());
  CHECK_THAT(m10->at("P"), WithinAbs(1.5, 1e-9));
  CHECK_THAT(m10->at("dk_max"), WithinAbs(16.0, 1e-9));
  CHECK_THAT(m10->at("k"), WithinAbs(10.0, 1e-9));
  CHECK_THAT(m10->at("s_mean"), WithinAbs(8.07, 1e-9)); // 8 mm hex, mean

  // A nut and a washer from their own standards, so the three shipped tables
  // are each pinned: ISO 4032 M6 is 5.2 thick across 10 mm flats; ISO 7089 M6
  // is 12 mm across and 1.6 thick.
  const auto nut = parts::Dimensions("iso4032def", "M6", &error);
  REQUIRE(nut.has_value());
  CHECK_THAT(nut->at("m"), WithinAbs(5.2, 1e-9));
  CHECK_THAT(nut->at("s_nom"), WithinAbs(10.0, 1e-9));

  const auto washer = parts::Dimensions("iso7089def", "M6", &error);
  REQUIRE(washer.has_value());
  CHECK_THAT(washer->at("d2_max"), WithinAbs(12.0, 1e-9));
  CHECK_THAT(washer->at("h"), WithinAbs(1.6, 1e-9));
}

TEST_CASE("parts: an unstocked size is refused, naming what is stocked",
          "[parts]") {
  const SourceTables tables;
  // The rule the whole interface rests on. M7 exists as a thread and is not
  // in ISO 4762; interpolating one from M6 and M8 would produce a screw that
  // looks perfect in the viewport and cannot be bought, which is the
  // plausible-and-wrong answer this codebase refuses everywhere.
  std::string error;
  const auto m7 = parts::Dimensions("iso4762def", "M7", &error);
  CHECK_FALSE(m7.has_value());
  INFO(error);
  CHECK_THAT(error, ContainsSubstring("M7"));
  CHECK_THAT(error, ContainsSubstring("does not stock"));
  // The refusal has to say what TO ask for, not just what failed.
  CHECK_THAT(error, ContainsSubstring("M6"));
  CHECK_THAT(error, ContainsSubstring("M8"));

  // An unknown standard names the path, so a build whose data did not stage
  // is distinguishable from a typo.
  error.clear();
  CHECK_FALSE(parts::Dimensions("iso9999def", "M6", &error).has_value());
  INFO(error);
  CHECK_THAT(error, ContainsSubstring("iso9999def"));
  CHECK_THAT(error, ContainsSubstring("LOBOLE_DATA_DIR"));
}

TEST_CASE("parts: a derived length snaps to a size that is made", "[parts]") {
  const SourceTables tables;
  // A derived grip is not a screw. 22.7 mm of stack needs the next nominal
  // length up, because 20, 25 and 30 are what exist — a part list asking for
  // 22.7 cannot be ordered, and a screw drawn at 22.7 looks right.
  std::string error;
  auto snapped = parts::SnapLength("iso4762def", "M6", 22.7, &error);
  INFO(error);
  REQUIRE(snapped.has_value());
  CHECK_THAT(*snapped, WithinAbs(25.0, 1e-9));

  // Exactly on a nominal length stays there rather than jumping up.
  snapped = parts::SnapLength("iso4762def", "M6", 20.0, &error);
  REQUIRE(snapped.has_value());
  CHECK_THAT(*snapped, WithinAbs(20.0, 1e-9));

  // Past the end of the series is a refusal naming the range, not the longest
  // one available — silently handing back a screw 200 mm shorter than asked
  // is the substitution, and it would assemble.
  error.clear();
  CHECK_FALSE(
      parts::SnapLength("iso4762def", "M6", 5000.0, &error).has_value());
  INFO(error);
  CHECK_THAT(error, ContainsSubstring("no nominal length"));
}

TEST_CASE("parts: a malformed table refuses rather than half-loading",
          "[parts]") {
  // A table that half loads is worse than one that refuses: the sizes it did
  // not read look exactly like sizes the standard does not define, so the
  // refusal above would start lying about what is stocked.
  const TempTables tables;
  std::string error;

  tables.Write("ragged", "\"Ragged\"\n\"Dia\",\"P\",\"k\"\n\"M6\",1.0\n");
  CHECK(parts::Load("ragged", &error) == nullptr);
  INFO(error);
  CHECK_THAT(error, ContainsSubstring("2 fields against 3 columns"));

  error.clear();
  tables.Write("dup", "\"Dup\"\n\"Dia\",\"k\"\n\"M6\",6.0\n\"M6\",7.0\n");
  CHECK(parts::Load("dup", &error) == nullptr);
  INFO(error);
  CHECK_THAT(error, ContainsSubstring("twice"));

  // A field that is a NAME rather than a dimension is not malformed, and this
  // is a deliberate loosening (phase 4): iso14579def.csv names the driver each
  // size takes ("M6","T30",2.3) in the middle of a dimension table, and
  // refusing that file would have meant no hexalobular drive at all. The
  // guarantee that matters is kept — the field is ABSENT from the numbers, so
  // nothing reads a driver name as a millimetre — and it is readable as text.
  error.clear();
  tables.Write("named", "\"Named\"\n\"Dia\",\"k\",\"Drive\"\n\"M6\",6.0,T30\n");
  REQUIRE(parts::Load("named", &error) != nullptr);
  const auto named = parts::Dimensions("named", "M6", &error);
  REQUIRE(named.has_value());
  CHECK(named->at("k") == 6.0);
  CHECK(named->count("Drive") == 0);
  CHECK(parts::TextField("named", "M6", "Drive", &error) == "T30");

  error.clear();
  tables.Write("empty", "\"Empty\"\n\"Dia\",\"k\"\n");
  CHECK(parts::Load("empty", &error) == nullptr);
  INFO(error);
  CHECK_THAT(error, ContainsSubstring("no table with any rows"));

  // A blank cell is ABSENT, not zero — zero is a real dimension and "this
  // standard does not define that here" is not the same statement.
  error.clear();
  tables.Write("sparse", "\"Sparse\"\n\"Dia\",\"k\",\"t\"\n\"M6\",6.0,\n");
  const parts::TableFile* sparse = parts::Load("sparse", &error);
  INFO(error);
  REQUIRE(sparse != nullptr);
  const auto& row = sparse->tables.front().rows.at("M6");
  CHECK(row.count("k") == 1);
  CHECK(row.count("t") == 0);
}

TEST_CASE("parts: sizes read back in the order a person expects", "[parts]") {
  const SourceTables tables;
  // M10 sorts before M2 lexicographically, so a std::map's own order would
  // make every refusal message read as though the table were shuffled.
  std::string error;
  const parts::TableFile* file = parts::Load("iso4762def", &error);
  INFO(error);
  REQUIRE(file != nullptr);
  const std::vector<std::string> sizes = file->tables.front().order;
  REQUIRE(sizes.size() > 10);
  CHECK(sizes.front() == "M1.6");
  const auto m2 = std::find(sizes.begin(), sizes.end(), "M2");
  const auto m10 = std::find(sizes.begin(), sizes.end(), "M10");
  REQUIRE(m2 != sizes.end());
  REQUIRE(m10 != sizes.end());
  CHECK(m2 < m10);
}

TEST_CASE("parts: the shipped tables all load", "[parts]") {
  const SourceTables tables;
  // Cheap, and it is the check that fails when a re-vendor drops a file or a
  // packaging change forgets to stage the directory.
  std::string error;
  for (const char* standard :
       {"iso4762def", "iso4032def", "iso7089def", "iso888length", "iso4757def",
        "iso10664def", "iso14579def", "iso4017head", "iso10642def",
        "iso7380def", "asmeb18_3def", "asmeb18_2_2def", "asmeb18_16_6def",
        "iso7040def", "iso7042def", "clearance_hole_sizes",
        "clearance_hole_sizes_inch", "tap_hole_sizes"}) {
    INFO(standard << ": " << error);
    CHECK(parts::Load(standard, &error) != nullptr);
  }
}

TEST_CASE("parts: the build stages the tables where the app looks", "[parts]") {
  // The other cases read the source tree, so none of them would notice a
  // packaging change that stopped copying assets/parts. This is the one that
  // does: the app resolves DataDir() beside its own executable, and the tables
  // have to be there or every fastener refuses at runtime with a message about
  // a path nobody edited.
  const fs::path staged =
      RuntimePaths::ExecutableDir().parent_path() / "assets" / "parts";
  INFO("expected the build to stage " << staged);
  REQUIRE(fs::is_directory(staged));
  for (const char* standard :
       {"iso4762def", "iso4032def", "iso7089def", "iso888length", "iso4757def",
        "iso10664def", "iso14579def", "iso4017head", "iso10642def",
        "iso7380def", "asmeb18_3def", "asmeb18_2_2def", "asmeb18_16_6def",
        "iso7040def", "iso7042def", "clearance_hole_sizes",
        "clearance_hole_sizes_inch", "tap_hole_sizes"}) {
    INFO(standard);
    CHECK(fs::exists(staged / (std::string(standard) + ".csv")));
  }
}

// --- the generated body ------------------------------------------------------

TEST_CASE("parts: a generated screw measures what the standard says",
          "[parts]") {
  // The check that matters, and the reason the tables are vendored at all: the
  // body is compared against the ROW it was built from, so this is a test
  // against ISO 4762 rather than against itself. Every number below is read
  // out of the table at runtime — hard-coding them here would test that the
  // generator agrees with a copy of the data, which is a weaker claim.
  const SourceTables tables;
  std::string error;
  const auto dims = parts::Dimensions("iso4762def", "M6", &error);
  INFO(error);
  REQUIRE(dims.has_value());
  const double dk = dims->at("dk_max"), k = dims->at("k");
  const double s = dims->at("s_mean"), t = dims->at("t");
  const double length = 20.0, nominal = 6.0;

  Document doc;
  doc.AddFeature(
      std::make_unique<FastenerFeature>("Screw", "iso4762def", "M6", length));
  REQUIRE(doc.GetBodies().size() == 1);
  const Body& screw = doc.GetBodies()[0];
  REQUIRE(screw.shape.IsValid());

  // The head is dk across and k tall, and the shank runs `length` from under
  // it: a body that is the right volume but the wrong shape would pass a mass
  // check and fail this.
  glm::dvec3 lo(0.0), hi(0.0);
  screw.shape.GetBoundingBox(lo, hi);
  CHECK_THAT(hi.x - lo.x, WithinAbs(dk, 1e-3));
  CHECK_THAT(hi.y - lo.y, WithinAbs(dk, 1e-3));
  CHECK_THAT(hi.z - lo.z, WithinAbs(length + k, 1e-3));
  // Built head-down: the rim of the head is z = 0, which is the face that
  // lands on a picked rim in phase 3.
  CHECK_THAT(lo.z, WithinAbs(-k, 1e-3));

  // And the volume, analytically: a head cylinder plus a shank cylinder minus
  // a hexagonal socket of `t` deep. A half-scale profile, a radius used as a
  // diameter or a socket cut to the wrong depth each move this.
  constexpr double kPi = 3.14159265358979323846;
  const double head = kPi * (dk / 2) * (dk / 2) * k;
  const double shank = kPi * (nominal / 2) * (nominal / 2) * length;
  const double socket = s * s * std::sqrt(3.0) / 2.0 * t; // regular hexagon
  CHECK_THAT(screw.shape.Volume(), WithinAbs(head + shank - socket, 0.5));

  // The designation is what the BOM and a purchase order say.
  const auto* feature = dynamic_cast<const FastenerFeature*>(doc.GetFeature(0));
  REQUIRE(feature != nullptr);
  CHECK(feature->Designation() == "ISO 4762 M6x20");
}

TEST_CASE("parts: a screw the standard does not stock builds nothing, loudly",
          "[parts]") {
  // The refusal reaching a feature. A fastener that quietly came back empty
  // would leave an assembly a screw short with nothing to read, which is the
  // shape of every bug this project's conventions exist to prevent.
  const SourceTables tables;
  Document doc;
  doc.AddFeature(
      std::make_unique<FastenerFeature>("Screw", "iso4762def", "M7", 20.0));
  CHECK(doc.GetBodies().empty());
  REQUIRE(doc.FeatureCount() == 1);
  INFO(doc.GetFeature(0)->GetError());
  CHECK_THAT(doc.GetFeature(0)->GetError(),
             ContainsSubstring("nearest stocked are M6 and M8"));

  // A length nobody would make, and a drive this build does not generate:
  // each refuses by name rather than producing something plausible.
  Document zero;
  zero.AddFeature(
      std::make_unique<FastenerFeature>("Screw", "iso4762def", "M6", 0.0));
  CHECK(zero.GetBodies().empty());
  CHECK_THAT(zero.GetFeature(0)->GetError(), ContainsSubstring("needs a "
                                                               "length"));

  Document drive;
  auto phillips =
      std::make_unique<FastenerFeature>("Screw", "iso4762def", "M6", 20.0);
  phillips->drive = "ph2";
  drive.AddFeature(std::move(phillips));
  CHECK(drive.GetBodies().empty());
  INFO(drive.GetFeature(0)->GetError());
  CHECK_THAT(drive.GetFeature(0)->GetError(),
             ContainsSubstring("is not one this build cuts"));

  // A drive this build DOES cut, on a standard that is not made with it. The
  // refusal names the standard that is, because a torx socket cap screw is an
  // ISO 14579 — it is a different catalogue item, not a configuration of this
  // one, and that is the correction the caller needs.
  Document wrongDrive;
  auto torx = std::make_unique<FastenerFeature>("Screw", "iso4762", "M6", 20.0);
  torx->drive = "torx";
  wrongDrive.AddFeature(std::move(torx));
  CHECK(wrongDrive.GetBodies().empty());
  INFO(wrongDrive.GetFeature(0)->GetError());
  CHECK_THAT(wrongDrive.GetFeature(0)->GetError(),
             ContainsSubstring("iso14579"));

  // A standard nothing in this build makes.
  Document unknown;
  unknown.AddFeature(
      std::make_unique<FastenerFeature>("Screw", "din912", "M6", 20.0));
  CHECK(unknown.GetBodies().empty());
  INFO(unknown.GetFeature(0)->GetError());
  CHECK_THAT(unknown.GetFeature(0)->GetError(),
             ContainsSubstring("socket head cap screw"));

  // A standard that describes something else entirely: ISO 7089 is a washer
  // and has no length to be 20 mm of.
  Document washer;
  washer.AddFeature(
      std::make_unique<FastenerFeature>("Screw", "iso7089def", "M6", 20.0));
  CHECK(washer.GetBodies().empty());
  INFO(washer.GetFeature(0)->GetError());
  CHECK_THAT(washer.GetFeature(0)->GetError(),
             ContainsSubstring("has no length"));
}

namespace {

// The volume of a solid built from one FastenerFeature, or 0 with the refusal
// in `error`. Every case below measures the body rather than trusting that it
// was built, because a feature that refuses returns no body at all.
double BuildVolume(const char* standard, const char* size, double length,
                   Document& doc) {
  doc.AddFeature(
      std::make_unique<FastenerFeature>("F", standard, size, length));
  if (doc.GetBodies().empty())
    return 0.0;
  return doc.GetBodies()[0].shape.Volume();
}

constexpr double kPi = 3.14159265358979323846;

double HexArea(double acrossFlats) {
  return acrossFlats * acrossFlats * std::sqrt(3.0) / 2.0;
}

// How much of a disc of radius `rho` a regular hexagon of that width covers,
// both centred on the axis. Whole disc while it fits inside the flats, whole
// hexagon once the disc clears the corners, and in between the disc less the
// six circular segments that stick out past the flats.
double DiscInsideHex(double rho, double acrossFlats) {
  const double flat = acrossFlats * 0.5;
  const double corner = acrossFlats / std::sqrt(3.0);
  if (rho <= flat)
    return kPi * rho * rho;
  if (rho >= corner)
    return HexArea(acrossFlats);
  return kPi * rho * rho - 6.0 * (rho * rho * std::acos(flat / rho) -
                                  flat * std::sqrt(rho * rho - flat * flat));
}

// A button head with its socket, by integrating the dome's cross-section and
// taking the hexagon out of the slices the socket reaches.
//
// Needed because the socket is WIDER than the dome near the crown, so it does
// not remove a clean prism: it opens through the top of the dome, which is
// what a real button head cap screw looks like from above and is why this
// head is the one that cannot be checked with area x depth.
double ButtonHeadVolume(double dk, double k, double s, double t) {
  const double r = dk * 0.5;
  const double sphere = (r * r + k * k) / (2.0 * k);
  const double centre = -k + sphere;
  constexpr int kSlices = 20000;
  const double dz = k / kSlices;
  double volume = 0.0;
  for (int i = 0; i < kSlices; i++) {
    const double z = -k + (i + 0.5) * dz;
    const double rho =
        std::sqrt(std::max(0.0, sphere * sphere - (z - centre) * (z - centre)));
    double area = kPi * rho * rho;
    if (z <= -k + t)
      area -= DiscInsideHex(rho, s);
    volume += area * dz;
  }
  return volume;
}

// The cross-sectional area of a hexalobular recess, by counting: a central
// disc of diameter B unioned with six discs of radius Re on a circle of radius
// A/2 - Re. Integrated numerically rather than derived, because the closed
// form is six circle-circle lens areas and getting THAT wrong would make this
// test agree with a bug in the generator for the same reason.
double TorxArea(double A, double B, double Re) {
  const double ring = A * 0.5 - Re;
  const double half = A * 0.5 + 1e-9;
  constexpr int kSteps = 1200;
  const double step = 2.0 * half / kSteps;
  double inside = 0.0;
  for (int ix = 0; ix < kSteps; ix++) {
    const double x = -half + (ix + 0.5) * step;
    for (int iy = 0; iy < kSteps; iy++) {
      const double y = -half + (iy + 0.5) * step;
      bool in = x * x + y * y <= (B * 0.5) * (B * 0.5);
      for (int i = 0; i < 6 && !in; i++) {
        const double a = i * kPi / 3.0;
        const double dx = x - ring * std::cos(a), dy = y - ring * std::sin(a);
        in = dx * dx + dy * dy <= Re * Re;
      }
      if (in)
        inside += step * step;
    }
  }
  return inside;
}

} // namespace

TEST_CASE("parts: a lock nut is as tall as its insert", "[parts]") {
  // ISO 7040's table gives the nylon-insert nut's height as h_max and its
  // flats as s_max (no m, no s_nom); built from the plain nut's columns it
  // refused, and as a plain nut it would be 2 mm short at M8 -- the two
  // threads that must project past it (FS T 10.2.4) would be counted on a
  // nut that is not there. ISO 7042's all-metal one is typed from the
  // standard with the plain nut's columns.
  const SourceTables tables;
  std::string error;
  for (const char* standard : {"iso7040", "iso7042"}) {
    INFO(standard << ": " << error);
    const auto dims = parts::Dimensions(standard, "M8", &error);
    REQUIRE(dims.has_value());
    const double height =
        dims->count("h_max") ? dims->at("h_max") : dims->at("m");
    const double flats =
        dims->count("s_max") ? dims->at("s_max") : dims->at("s_nom");
    Document doc;
    BuildVolume(standard, "M8", 0.0, doc);
    REQUIRE(doc.GetBodies().size() == 1);
    glm::dvec3 lo(0.0), hi(0.0);
    doc.GetBodies()[0].shape.GetBoundingBox(lo, hi);
    CHECK_THAT(hi.z - lo.z, WithinAbs(height, 1e-3));
    CHECK_THAT(std::min(hi.x - lo.x, hi.y - lo.y), WithinAbs(flats, 1e-3));
  }
  // and the plain nut's is shorter than the lock nut's: the reason to
  // name the standard
  const auto plain = parts::Dimensions("iso4032", "M8", &error);
  const auto lock = parts::Dimensions("iso7040", "M8", &error);
  REQUIRE(plain.has_value());
  REQUIRE(lock.has_value());
  CHECK(lock->at("h_max") > plain->at("m") + 2.0);
}

TEST_CASE("parts: a nut and a washer are their standards' own numbers",
          "[parts]") {
  // Phase 4's first claim: the joint can be completed. A nut and a washer are
  // the two things every assembly we have built is missing on the far side of
  // its holes, and both are checked against the row they were built from.
  const SourceTables tables;
  std::string error;

  const auto nutDims = parts::Dimensions("iso4032", "M6", &error);
  INFO(error);
  REQUIRE(nutDims.has_value());
  const double acrossFlats = nutDims->at("s_nom"), m = nutDims->at("m");

  Document nutDoc;
  const double nut = BuildVolume("iso4032", "M6", 0.0, nutDoc);
  REQUIRE(nutDoc.GetBodies().size() == 1);
  glm::dvec3 lo(0.0), hi(0.0);
  nutDoc.GetBodies()[0].shape.GetBoundingBox(lo, hi);
  // A hexagon measures `s` across the flats and 2/sqrt(3) times that across
  // the corners, so its bounding box has one of each — which of the two lands
  // on X depends on the prism's phase and is not a promise worth making.
  // Checking BOTH is the stronger statement anyway: a nut built to the wrong
  // one of those two numbers does not fit the spanner it is named for, and it
  // would pass a check against either alone.
  CHECK_THAT(std::min(hi.x - lo.x, hi.y - lo.y), WithinAbs(acrossFlats, 1e-3));
  CHECK_THAT(std::max(hi.x - lo.x, hi.y - lo.y),
             WithinAbs(acrossFlats * 2.0 / std::sqrt(3.0), 1e-3));
  CHECK_THAT(hi.z - lo.z, WithinAbs(m, 1e-3));
  // Bearing face on z = 0, body below — the convention every fastener shares,
  // so the placement layer can point one down an axis without knowing which
  // of the three shapes it is holding.
  CHECK_THAT(hi.z, WithinAbs(0.0, 1e-6));
  CHECK_THAT(nut, WithinAbs(HexArea(acrossFlats) * m - kPi * 9.0 * m, 0.5));

  const auto washerDims = parts::Dimensions("iso7089", "M6", &error);
  REQUIRE(washerDims.has_value());
  const double outer = washerDims->at("d2_max");
  const double bore = washerDims->at("d1_min"), h = washerDims->at("h");

  Document washerDoc;
  const double washer = BuildVolume("iso7089", "M6", 0.0, washerDoc);
  REQUIRE(washerDoc.GetBodies().size() == 1);
  washerDoc.GetBodies()[0].shape.GetBoundingBox(lo, hi);
  CHECK_THAT(hi.x - lo.x, WithinAbs(outer, 1e-3));
  CHECK_THAT(hi.z - lo.z, WithinAbs(h, 1e-3));
  CHECK_THAT(hi.z, WithinAbs(0.0, 1e-6));
  CHECK_THAT(washer,
             WithinAbs(kPi * (outer * outer - bore * bore) / 4.0 * h, 0.5));

  // Neither carries a designation with a length in it: "ISO 4032 M6x0" is not
  // a thing to order, and a BOM line reading it would be nonsense.
  CHECK(dynamic_cast<const FastenerFeature*>(nutDoc.GetFeature(0))
            ->Designation() == "ISO 4032 M6");
  CHECK(dynamic_cast<const FastenerFeature*>(washerDoc.GetFeature(0))
            ->Designation() == "ISO 7089 M6");
}

TEST_CASE("parts: the four head shapes each measure their standard",
          "[parts]") {
  // One case per head, each against its own table's spelling of the same
  // dimension — `dk_max` in ISO 4762, `dk` in ISO 7380, `csh_diam` in
  // ISO 10642, `s` in ISO 4017. Normalising those away would have ended the
  // ability to diff the vendored files against upstream, so they are listed.
  const SourceTables tables;
  std::string error;
  const double length = 20.0, shank = kPi * 9.0 * length;
  glm::dvec3 lo(0.0), hi(0.0);

  SECTION("a hex head is turned from the outside and has no recess") {
    const auto dims = parts::Dimensions("iso4017", "M6", &error);
    INFO(error);
    REQUIRE(dims.has_value());
    const double acrossFlats = dims->at("s"), k = dims->at("k");
    Document doc;
    const double volume = BuildVolume("iso4017", "M6", length, doc);
    REQUIRE(doc.GetBodies().size() == 1);
    doc.GetBodies()[0].shape.GetBoundingBox(lo, hi);
    CHECK_THAT(std::min(hi.x - lo.x, hi.y - lo.y),
               WithinAbs(acrossFlats, 1e-3));
    CHECK_THAT(std::max(hi.x - lo.x, hi.y - lo.y),
               WithinAbs(acrossFlats * 2.0 / std::sqrt(3.0), 1e-3));
    CHECK_THAT(lo.z, WithinAbs(-k, 1e-3));
    CHECK_THAT(hi.z - lo.z, WithinAbs(length + k, 1e-3));
    // No socket subtracted, because there is nothing to put a driver in: the
    // whole point of a hex head is that it is turned by a spanner.
    CHECK_THAT(volume, WithinAbs(HexArea(acrossFlats) * k + shank, 0.5));
  }

  SECTION("a button head is a spherical cap of the standard's height") {
    const auto dims = parts::Dimensions("iso7380", "M6", &error);
    INFO(error);
    REQUIRE(dims.has_value());
    const double dk = dims->at("dk"), k = dims->at("k");
    const double s = dims->at("s_mean"), t = dims->at("t_min");
    Document doc;
    const double volume = BuildVolume("iso7380", "M6", length, doc);
    REQUIRE(doc.GetBodies().size() == 1);
    doc.GetBodies()[0].shape.GetBoundingBox(lo, hi);
    CHECK_THAT(hi.x - lo.x, WithinAbs(dk, 1e-3));
    CHECK_THAT(hi.z, WithinAbs(length, 1e-3));
    // NOT -k, and this is the finding rather than a tolerance: the socket is
    // wider than the dome near the crown, so it opens THROUGH the top and the
    // apex is not there to measure. What is left is the dome down to where it
    // is as wide as the socket is across its flats — which is what a button
    // head cap screw looks like from above, and is 0.36 mm short of the
    // standard's head height for reasons that are geometry, not error.
    // A cap k tall on a base dk across is a sphere of (r^2 + k^2) / 2k; a
    // hemisphere, which is what a domed head is easy to draw as, would be
    // 5.25 mm tall here against the standard's 3.3.
    const double r = dk * 0.5;
    const double sphere = (r * r + k * k) / (2.0 * k);
    const double crown =
        (-k + sphere) - std::sqrt(sphere * sphere - s * s / 4.0);
    CHECK(crown > -k);
    CHECK_THAT(lo.z, WithinAbs(crown, 1e-3));
    CHECK_THAT(volume, WithinAbs(ButtonHeadVolume(dk, k, s, t) + shank, 0.5));
  }

  SECTION("a countersunk head is a cone, and the length is OVER it") {
    const auto dims = parts::Dimensions("iso10642", "M6", &error);
    INFO(error);
    REQUIRE(dims.has_value());
    const double dk = dims->at("csh_diam"), k = dims->at("csh_height");
    const double s = dims->at("s_mean"), t = dims->at("t");
    Document doc;
    const double volume = BuildVolume("iso10642", "M6", length, doc);
    REQUIRE(doc.GetBodies().size() == 1);
    doc.GetBodies()[0].shape.GetBoundingBox(lo, hi);
    CHECK_THAT(hi.x - lo.x, WithinAbs(dk, 1e-3));
    // The one head of the four that does NOT stand proud: it is sunk into the
    // part, so the whole screw lies at +z and an M6x20 is 20 mm OVERALL. Read
    // as 20 mm under the head it would be one head-height too long, which
    // looks perfectly right in a viewport.
    CHECK_THAT(lo.z, WithinAbs(0.0, 1e-6));
    CHECK_THAT(hi.z - lo.z, WithinAbs(length, 1e-3));
    const double cone = kPi * k / 3.0 * (dk * dk / 4.0 + dk * 3.0 / 2.0 + 9.0);
    CHECK_THAT(
        volume,
        WithinAbs(cone + kPi * 9.0 * (length - k) - HexArea(s) * t, 0.5));
  }

  SECTION("a hexalobular screw borrows ISO 4762's head, by name") {
    // ISO 14579 IS ISO 4762 with a different recess, and its vendored file
    // says so by carrying only the recess — no dk, no k. The borrowing is
    // declared in the profile table rather than inferred, and this is what
    // checks the declaration against the two files.
    const auto head = parts::Dimensions("iso4762", "M6", &error);
    const auto socket = parts::Dimensions("iso14579", "M6", &error);
    INFO(error);
    REQUIRE(head.has_value());
    REQUIRE(socket.has_value());
    CHECK(socket->count("dk_max") == 0);
    const double dk = head->at("dk_max"), k = head->at("k");
    const double A = socket->at("A"), depth = socket->at("t_mean");

    const auto driver =
        parts::TextField("iso14579def", "M6", "DriveSize", &error);
    REQUIRE(driver.has_value());
    CHECK(*driver == "T30");
    const auto lobe = parts::Dimensions("iso10664def", *driver, &error);
    REQUIRE(lobe.has_value());

    Document doc;
    const double volume = BuildVolume("iso14579", "M6", length, doc);
    REQUIRE(doc.GetBodies().size() == 1);
    doc.GetBodies()[0].shape.GetBoundingBox(lo, hi);
    CHECK_THAT(hi.x - lo.x, WithinAbs(dk, 1e-3));
    CHECK_THAT(lo.z, WithinAbs(-k, 1e-3));
    // And the recess is the lobed one, not a hexagon: an M6's torx socket is
    // 5.6 across the lobes against a 5.06 hexagon, so a substituted hex would
    // land within a few percent on volume and be the wrong shape entirely.
    const double lobed = TorxArea(A, lobe->at("B"), lobe->at("Re")) * depth;
    CHECK_THAT(volume, WithinAbs(kPi * dk * dk / 4.0 * k + shank - lobed, 0.6));
    CHECK(dynamic_cast<const FastenerFeature*>(doc.GetFeature(0))
              ->Designation() == "ISO 14579 M6x20");
  }
}

TEST_CASE("parts: an ISO 4014 bolt is threaded over its last b only",
          "[parts]") {
  // ISO 4017's head on a plain shank, the thread over the last b
  // (docs/parts/README.md#partly-threaded-bolts): b = 2d + 6 to l 125,
  // 2d + 12 to 200, 2d + 25 past it.
  const SourceTables tables;
  std::string error;
  CHECK(parts::ThreadLengthB(8.0, 60.0) == 22.0);
  CHECK(parts::ThreadLengthB(8.0, 125.0) == 22.0);
  CHECK(parts::ThreadLengthB(8.0, 140.0) == 28.0);
  CHECK(parts::ThreadLengthB(8.0, 200.0) == 28.0);
  CHECK(parts::ThreadLengthB(8.0, 220.0) == 41.0);
  // The head is ISO 4017's table, read under ISO 4014's own name.
  const auto head = parts::Dimensions("iso4014", "M8", &error);
  const auto fully = parts::Dimensions("iso4017", "M8", &error);
  INFO(error);
  REQUIRE(head.has_value());
  REQUIRE(fully.has_value());
  CHECK(*head == *fully);

  // The thread region's face spans [l - b, l] along the shank.
  const auto threadSpan = [](const Document& doc) {
    REQUIRE(doc.GetBodies().size() == 1);
    const Body& body = doc.GetBodies()[0];
    REQUIRE(body.threadRegions.size() == 1);
    CHECK(body.threadRegions[0].designation == "M8");
    CHECK(body.threadRegions[0].external);
    const auto index = body.elementMap.Resolve(body.threadRegions[0].face.name);
    REQUIRE(index.has_value());
    int i = 0;
    for (TopExp_Explorer ex(body.shape.GetShape(), TopAbs_FACE); ex.More();
         ex.Next(), i++)
      if (i == *index) {
        Bnd_Box box;
        BRepBndLib::AddOptimal(ex.Current(), box, false, false);
        double x0, y0, z0, x1, y1, z1;
        box.Get(x0, y0, z0, x1, y1, z1);
        return std::pair{z0, z1};
      }
    FAIL("the thread's face is not in the body");
    return std::pair{0.0, 0.0};
  };
  for (const double length : {60.0, 140.0}) {
    CAPTURE(length);
    Document doc;
    const double volume = BuildVolume("iso4014", "M8", length, doc);
    const double b = parts::ThreadLengthB(8.0, length);
    const auto [lo, hi] = threadSpan(doc);
    CHECK_THAT(lo, WithinAbs(length - b, 1e-6));
    CHECK_THAT(hi, WithinAbs(length, 1e-6));
    // The same matter as the fully threaded bolt: only the faces differ.
    Document same;
    CHECK_THAT(volume,
               WithinAbs(BuildVolume("iso4017", "M8", length, same), 1e-6));
    CHECK(dynamic_cast<const FastenerFeature*>(doc.GetFeature(0))
              ->Designation() ==
          "ISO 4014 M8x" + std::to_string(static_cast<int>(length)));
  }
  // ISO 4017 stays threaded over its whole shank.
  {
    Document doc;
    BuildVolume("iso4017", "M8", 60.0, doc);
    const auto [lo, hi] = threadSpan(doc);
    CHECK_THAT(lo, WithinAbs(0.0, 1e-6));
    CHECK_THAT(hi, WithinAbs(60.0, 1e-6));
  }

  // A bolt no longer than b would be threaded to the head: refused, naming
  // the fully threaded standard.
  for (const double length : {20.0, 22.0}) {
    CAPTURE(length);
    Document doc;
    CHECK(BuildVolume("iso4014", "M8", length, doc) == 0.0);
    REQUIRE(doc.FeatureCount() == 1);
    CHECK_THAT(doc.GetFeature(0)->GetError(), ContainsSubstring("b = 22"));
    CHECK_THAT(doc.GetFeature(0)->GetError(), ContainsSubstring("ISO 4017"));
  }
}

TEST_CASE("parts: a grip a hair over a nominal length snaps to it", "[parts]") {
  // Found on a real model: two 10 mm bars, an M8 through both, and the answer
  // was an M8x25. A grip is a sum of boolean intersection distances, so the
  // stack measured 20.0000005 and a bare `<` rejected the 20 mm screw for
  // half a micron — five millimetres of error out of numeric noise, on the
  // most ordinary joint there is.
  const SourceTables tables;
  std::string error;
  CHECK(parts::SnapLength("iso4762", "M8", 20.0000005, &error) == 20.0);
  CHECK(parts::SnapLength("iso4762", "M8", 20.0, &error) == 20.0);
  // And a grip that is genuinely longer still goes up: the tolerance absorbs
  // noise, not a millimetre of real material.
  CHECK(parts::SnapLength("iso4762", "M8", 20.5, &error) == 25.0);

  // The blind-hole direction is bounded from ABOVE and gets the same
  // treatment, for the same reason and with the same limit.
  CHECK(parts::SnapLengthDown("iso4762", "M8", 19.9999995, &error) == 20.0);
  CHECK(parts::SnapLengthDown("iso4762", "M8", 19.5, &error) == 16.0);
}

TEST_CASE("parts: an ambiguous clearance diameter is refused, not guessed",
          "[parts]") {
  // Found building the single-cylinder engine
  // (generators/README.md#single-cylinder-and-air-cooled-engines). 35 of
  // the clearance table's 112 diameters are a clearance for two different
  // threads, and the backward lookup returned whichever came first in table
  // order — always the SMALLER thread on the LOOSER fit.
  const SourceTables tables;
  std::string error;

  // Unambiguous: 6.6 is an M6 Normal and nothing else.
  const auto six = parts::ThreadForClearance(6.6, &error);
  REQUIRE(six);
  CHECK(six->first == "M6");
  CHECK(six->second == "Normal");

  // 24.0 is an M20 Loose AND an M22 Normal.
  error.clear();
  CHECK_FALSE(parts::ThreadForClearance(24.0, &error).has_value());
  INFO(error);
  CHECK(error.find("M20") != std::string::npos);
  CHECK(error.find("M22") != std::string::npos);
  // And it says the way through rather than just saying no.
  CHECK(error.find("size") != std::string::npos);

  // 11.0 was an M9 Loose as well as an M10 Normal while the table carried
  // an M9 ISO 273 does not list; it is an M10 Normal and nothing else.
  error.clear();
  const auto ten = parts::ThreadForClearance(11.0, &error);
  INFO(error);
  REQUIRE(ten);
  CHECK(ten->first == "M10");

  // A diameter that is nobody's clearance is still refused, with the older
  // message — the two refusals are for different reasons and say so.
  error.clear();
  CHECK_FALSE(parts::ThreadForClearance(6.5, &error).has_value());
  INFO(error);
  CHECK(error.find("more than one") == std::string::npos);
}

TEST_CASE("parts: the clearance table is ISO 273's", "[parts][fastener]") {
  // ISO 273:1979 clause 2 (identical in IS 1821:1987): fine, medium and
  // coarse, which the table calls Close, Normal and Loose. The rows the
  // vendored table had wrong first: an M12 was 13 / 14 / 15, so a 13.5 mm
  // hole -- the standard's M12 medium -- was no clearance at all.
  const SourceTables tables;
  struct Row {
    const char* size;
    double close, normal, loose;
  };
  for (const Row& r : std::initializer_list<Row>{{"M12", 13, 13.5, 14.5},
                                                 {"M14", 15, 15.5, 16.5},
                                                 {"M16", 17, 17.5, 18.5},
                                                 {"M4.5", 4.8, 5, 5.3},
                                                 {"M6", 6.4, 6.6, 7},
                                                 {"M8", 8.4, 9, 10},
                                                 {"M150", 155, 158, 165}}) {
    INFO(r.size);
    std::string error;
    const auto row = parts::Dimensions("clearance_hole_sizes", r.size, &error);
    INFO(error);
    REQUIRE(row);
    CHECK(row->at("Close") == r.close);
    CHECK(row->at("Normal") == r.normal);
    CHECK(row->at("Loose") == r.loose);
  }
  std::string error;
  const auto twelve = parts::ThreadForClearance(13.5, &error);
  INFO(error);
  REQUIRE(twelve);
  CHECK(twelve->first == "M12");
  CHECK(twelve->second == "Normal");
  // Sizes ISO 273 does not list are not clearances of anything.
  for (const char* none : {"M9", "M15", "M17", "M25", "M28", "M32"})
    CHECK_FALSE(
        parts::Dimensions("clearance_hole_sizes", none, nullptr).has_value());
  // 51 sizes, M1 to M150, every one the standard lists.
  CHECK(parts::ClearanceSizes(nullptr).size() == 51);
}

TEST_CASE("parts: an ISO 4014 bolt is made in ISO 4014's lengths",
          "[parts][fastener]") {
  // ISO 4014:2011 Tables 1 and 2: the preferred lengths per size. Its head
  // is ISO 4017's table, and so were its lengths until it had its own: an
  // M20 partly threaded bolt stopped at ISO 4017's 160, where 4014 makes it
  // to 200, and an M12 started at 4017's 25, where 4014 starts at 50 (a
  // shorter one is ISO 4017's job).
  const SourceTables tables;
  std::string error;
  const auto m12 = parts::LengthRange("iso4014", "M12", &error);
  REQUIRE(m12);
  CHECK(m12->first == 50.0);
  CHECK(m12->second == 120.0);
  const auto m24 = parts::LengthRange("iso4014", "M24", &error);
  REQUIRE(m24);
  CHECK(m24->first == 90.0);
  CHECK(m24->second == 240.0);
  // A non-preferred size keeps its parentheses in the table and is found.
  const auto m14 = parts::LengthRange("iso4014", "M14", &error);
  REQUIRE(m14);
  CHECK(m14->second == 140.0);
  CHECK(parts::SnapLength("iso4014", "M20", 168.0, &error) == 180.0);
  CHECK(parts::SnapLength("iso4014", "M24", 225.0, &error) == 240.0);
  // ISO 4017's own range is untouched: its M20 still stops at 160.
  CHECK_FALSE(parts::SnapLength("iso4017", "M20", 168.0, nullptr).has_value());
  // The series is the standard's, to 500 mm.
  const std::vector<double> series = parts::NominalLengths("iso4014", &error);
  REQUIRE_FALSE(series.empty());
  CHECK(series.front() == 12.0);
  CHECK(series.back() == 500.0);
}

TEST_CASE("parts: an inch hole names its inch size", "[parts][fastener]") {
  // ASME B18.2.8's drills (clearance_hole_sizes_inch.csv). Keizer's rim
  // drawing writes its bolt holes 0.281 in -- the 9/32 drill, a 1/4 in
  // normal clearance -- which no metric clearance is.
  const SourceTables tables;
  std::string error;
  const auto quarter = parts::InchSizeForClearance(0.281 * 25.4, &error);
  INFO(error);
  REQUIRE(quarter);
  CHECK(quarter->first == "1/4");
  CHECK(quarter->second == "Normal");
  CHECK_FALSE(parts::ThreadForClearance(0.281 * 25.4, nullptr).has_value());
  // Three decimals of an inch, not more: 0.285 in is no drill here.
  CHECK_FALSE(parts::InchSizeForClearance(0.285 * 25.4, nullptr).has_value());
  // A unified size reads the inch table by its nominal size.
  CHECK(parts::InchNominal("1/4-20") == std::optional<std::string>("1/4"));
  CHECK(parts::InchNominal("#10-24") == std::optional<std::string>("#10"));
  CHECK_FALSE(parts::InchNominal("M6").has_value());
  const auto fits = parts::ClearanceFits("1/4-20", &error);
  REQUIRE(fits);
  CHECK_THAT(fits->at("Normal"), WithinAbs(9.0 / 32.0 * 25.4, 1e-9));
  CHECK_THAT(*parts::WidestClearance("1/4-20", &error),
             WithinAbs(19.0 / 64.0 * 25.4, 1e-9));
  // The ASME B18.2.2 hex nut that goes on it: 7/16 across flats, 7/32
  // thick, in millimetres.
  const auto nut = parts::Dimensions("asme_b18_2_2", "1/4-20", &error);
  INFO(error);
  REQUIRE(nut);
  CHECK_THAT(nut->at("s_nom"), WithinAbs(0.4375 * 25.4, 1e-9));
  CHECK_THAT(nut->at("m"), WithinAbs(0.21875 * 25.4, 1e-9));
}

TEST_CASE("parts: a hole knows what it is for", "[parts]") {
  // docs/modeling/holes-and-threads.md#hole. The other direction from
  // ThreadForClearance: given the intent, the number — so "a clearance hole
  // for an M6, normal fit" stops being 6.6 that somebody had to know, look up
  // and type.
  const SourceTables tables;
  std::string error;

  CHECK(parts::HoleDiameter("M6", parts::Fit::Close, 0.0, &error) == 6.4);
  CHECK(parts::HoleDiameter("M6", parts::Fit::Normal, 0.0, &error) == 6.6);
  CHECK(parts::HoleDiameter("M6", parts::Fit::Loose, 0.0, &error) == 7.0);

  // Tapped is a different table and a different question: the drill depends
  // on the PITCH as well as the size, and the two are one key ("M6-1").
  CHECK(parts::HoleDiameter("M6", parts::Fit::Tapped, 0.0, &error) == 5.0);
  CHECK(parts::HoleDiameter("M6", parts::Fit::Tapped, 0.75, &error) == 5.25);
  // Which is why the pitch is not assumed: a fine M6 taps to a quarter of a
  // millimetre bigger, and getting it wrong taps BADLY rather than looking
  // wrong.
  CHECK(parts::HoleDiameter("M6", parts::Fit::Tapped, 0.0, &error) !=
        parts::HoleDiameter("M6", parts::Fit::Tapped, 0.75, &error));

  // The coarse pitch comes from the standard already vendored, not from a
  // second table of the same numbers that could disagree with it.
  CHECK(parts::CoarsePitch("M6", &error) == 1.0);
  CHECK(parts::CoarsePitch("M8", &error) == 1.25);

  // And a tapped hole is nothing like the clearance hole for the same thread
  // — 5.0 against 6.4/6.6/7.0 — which is what lets a check tell a tapped
  // blind hole from a clearance one drilled to the same depth.
  CHECK(*parts::HoleDiameter("M6", parts::Fit::Tapped, 0.0, &error) <
        *parts::HoleDiameter("M6", parts::Fit::Close, 0.0, &error) - 1.0);

  // Refused, never rounded to a neighbour.
  error.clear();
  CHECK_FALSE(
      parts::HoleDiameter("M7.3", parts::Fit::Normal, 0.0, &error).has_value());
  INFO(error);
  CHECK_THAT(error, ContainsSubstring("nearest stocked"));
  error.clear();
  CHECK_FALSE(
      parts::HoleDiameter("M6", parts::Fit::Tapped, 0.9, &error).has_value());
  INFO(error);
  CHECK_THAT(error, ContainsSubstring("M6-0.9"));

  CHECK(parts::FitFromName("tapped") == parts::Fit::Tapped);
  CHECK_FALSE(parts::FitFromName("snug").has_value());
  CHECK(parts::FitName(parts::Fit::Loose) == "loose");
}

TEST_CASE("parts: a non-preferred size is a size, not a refusal", "[parts]") {
  // ISO marks the sizes it would rather you avoided with parentheses —
  // "(M3.5)" — and that is a recommendation about which sizes to design
  // around, not a different part number. Asking for M3.5 used to be refused
  // with "the nearest stocked are M3 and M4", which is a lie about a size
  // sitting in the table.
  const SourceTables tables;
  std::string error;
  const auto dims = parts::Dimensions("iso4032", "M3.5", &error);
  INFO(error);
  REQUIRE(dims.has_value());
  CHECK(dims->at("s_nom") == 6.0);
  // Quoted the way the file quotes it, too, so echoing a key back out of a
  // listing is not refused for carrying the marker it was given.
  CHECK(parts::Dimensions("iso4032", "(M3.5)", &error).has_value());
  // And it is offered as a neighbour, which is the reason this matters: the
  // refusal for a size that really is absent has to name the one next to it.
  CHECK_FALSE(parts::Dimensions("iso4032", "M3.6", &error).has_value());
  INFO(error);
  CHECK_THAT(error, ContainsSubstring("(M3.5)"));
}

TEST_CASE("parts: a fastener round-trips through the document format",
          "[parts][serialization]") {
  const SourceTables tables;
  Document doc;
  auto screw =
      std::make_unique<FastenerFeature>("Screw", "iso4762def", "M8", 30.0);
  screw->length.expr = "plate * 2";
  doc.AddFeature(std::move(screw));
  REQUIRE(doc.GetBodies().size() == 1);
  const double volume = doc.GetBodies()[0].shape.Volume();

  const nlohmann::json j = DocumentIO::FeatureToJson(*doc.GetFeature(0));
  CHECK(j.at("type") == "Fastener");
  CHECK(j.at("standard") == "iso4762def");
  CHECK(j.at("size") == "M8");
  CHECK(j.at("length_expr") == "plate * 2");
  // The default drive is omitted rather than written, like every other
  // defaulted field in this format.
  CHECK_FALSE(j.contains("drive"));

  Document reloaded;
  reloaded.AddFeature(DocumentIO::FeatureFromJson(j));
  REQUIRE(reloaded.GetBodies().size() == 1);
  CHECK_THAT(reloaded.GetBodies()[0].shape.Volume(), WithinAbs(volume, 1e-6));
}

TEST_CASE("Axis traversal ignores the bodies its ray cannot reach",
          "[parts][axis]") {
  // `placed` is every body of every leaf in the assembly — 300-odd on the
  // OM615 — and a bolt's axis crosses three or four. Without a box test each
  // fit paid four ray casts AND a solid classifier for every body in the
  // model: measured A/B on that engine's build, the prune is 82.1 s -> 74.9
  // and fit_fastener 528 ms a call -> 369
  // (docs/parts/README.md#fitting-a-fastener-what-the-axis-crosses).
  //
  // What must not change is the ANSWER.
  Body plate;
  plate.shape = CADShape(BRepPrimAPI_MakeBox(gp_Pnt(-5, -5, 20), 10, 10, 20));
  std::vector<parts::PlacedBody> placed{{&plate, glm::mat4(1), "plate"}};
  const auto alone = parts::TraverseAxis(placed, {0, 0, 0}, {0, 0, 1}, 0, 60);
  REQUIRE(alone.size() == 1);

  // Thirty bodies the axis comes nowhere near, on both sides and beyond the
  // reach, plus one squarely ON the axis past the plate — that one MUST
  // still be found.
  std::vector<Body> far;
  far.reserve(32);
  for (int i = 0; i < 30; ++i) {
    Body b;
    const double x = 100.0 + 20.0 * i;
    b.shape = CADShape(BRepPrimAPI_MakeBox(gp_Pnt(x, -5, 0), 10, 10, 10));
    far.push_back(std::move(b));
  }
  Body beyond;
  beyond.shape = CADShape(BRepPrimAPI_MakeBox(gp_Pnt(-5, -5, 45), 10, 10, 10));
  for (Body& b : far)
    placed.push_back({&b, glm::mat4(1), "far"});
  placed.push_back({&beyond, glm::mat4(1), "beyond"});

  const auto crowded = parts::TraverseAxis(placed, {0, 0, 0}, {0, 0, 1}, 0, 60);
  // The plate reads exactly as it did alone, and the body ON the axis is
  // found: a prune that loses it would silently shorten every bolt.
  REQUIRE(crowded.size() == 2);
  CHECK(crowded[0].part == "plate");
  CHECK_THAT(crowded[0].enter, WithinAbs(alone[0].enter, 1e-9));
  CHECK_THAT(crowded[0].exit, WithinAbs(alone[0].exit, 1e-9));
  CHECK(crowded[1].part == "beyond");
  CHECK_THAT(crowded[1].enter, WithinAbs(45.0, 1e-6));
  CHECK_THAT(crowded[1].exit, WithinAbs(55.0, 1e-6));
}

TEST_CASE("Axis traversal casts at the faces its line passes",
          "[parts][axis]") {
  // A screw run into a vendor import -- one body, 71,000 faces -- cast its
  // rays at every face and built a solid classifier over all of them, on
  // the main thread: 160 s to refuse "no hole on this axis". The rays are
  // cast at the faces their line passes, and the material is read off the
  // line's own crossings where they alternate cleanly; a classifier is built
  // only where they do not, over the solids the line passes
  // (docs/parts/README.md#fitting-a-fastener-what-the-axis-crosses). The
  // answer must not change.
  const TopoDS_Shape plate = BRepAlgoAPI_Cut(
      BRepPrimAPI_MakeBox(gp_Pnt(-50, -50, 0), 100, 100, 4).Shape(),
      BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -1), gp_Dir(0, 0, 1)), 2.75,
                               6)
          .Shape());
  // A block built of two, its top and bottom each two faces meeting on a
  // line: the line down that seam crosses two faces at once going in and
  // again going out, which says nothing about what lies between.
  const TopoDS_Shape seamed = BRepAlgoAPI_Fuse(
      BRepPrimAPI_MakeBox(gp_Pnt(300, -40, -20), 10, 10, 30).Shape(),
      BRepPrimAPI_MakeBox(gp_Pnt(310, -40, -20), 10, 10, 30).Shape());
  // Beside them, in the SAME body, two hundred blocks the axis never meets.
  BRep_Builder builder;
  TopoDS_Compound heavy;
  builder.MakeCompound(heavy);
  builder.Add(heavy, plate);
  builder.Add(heavy, seamed);
  // And two blocks stacked, touching: a vendor import is full of them.
  builder.Add(heavy,
              BRepPrimAPI_MakeBox(gp_Pnt(400, 0, -20), 10, 10, 20).Shape());
  builder.Add(heavy,
              BRepPrimAPI_MakeBox(gp_Pnt(400, 0, 0), 10, 10, 10).Shape());
  for (int i = 0; i < 200; ++i)
    builder.Add(heavy, BRepPrimAPI_MakeBox(
                           gp_Pnt(60.0 + 12.0 * (i % 20), 12.0 * (i / 20), -20),
                           10, 10, 30)
                           .Shape());
  size_t faces = 0;
  for (TopExp_Explorer e(heavy, TopAbs_FACE); e.More(); e.Next())
    faces++;
  REQUIRE(faces > 1200);

  Body body;
  body.shape = CADShape(heavy);
  const std::vector<parts::PlacedBody> placed{{&body, glm::mat4(1), "heavy"}};

  SECTION("A clean line is read off its crossings: no classifier") {
    const parts::AxisWork before = parts::AxisWorkSoFar();
    const auto spans =
        parts::TraverseAxis(placed, {0, 0, 10}, {0, 0, -1}, 2.75, 100);
    const parts::AxisWork after = parts::AxisWorkSoFar();
    REQUIRE(spans.size() == 1);
    CHECK_THAT(spans[0].enter, WithinAbs(6.0, 1e-6));
    CHECK_THAT(spans[0].exit, WithinAbs(10.0, 1e-6));
    // Four rays, each at the plate's top and bottom: not the blocks.
    CHECK(after.facesCast - before.facesCast <= 16);
    CHECK(after.facesClassified == before.facesClassified);
  }
  SECTION("Starting inside, the line still says where the material ends") {
    const auto spans =
        parts::TraverseAxis(placed, {20, 0, 2}, {0, 0, -1}, 0.0, 100);
    REQUIRE(spans.size() == 1);
    CHECK_THAT(spans[0].enter, WithinAbs(0.0, 1e-6));
    CHECK_THAT(spans[0].exit, WithinAbs(2.0, 1e-6));
  }
  SECTION("A bore no Hole drilled is judged along its own axis") {
    // Its centre must be air, not metal: read along the bore's line, not by
    // a classifier over the body.
    const parts::AxisWork before = parts::AxisWorkSoFar();
    const auto bores =
        parts::BoresOnAxis(placed, {0, 0, 10}, {0, 0, -1}, 100, 2.5);
    const parts::AxisWork after = parts::AxisWorkSoFar();
    REQUIRE(bores.size() == 1);
    CHECK_THAT(bores[0].diameter, WithinAbs(5.5, 1e-6));
    CHECK_THAT(bores[0].enter, WithinAbs(6.0, 1e-6));
    CHECK_THAT(bores[0].exit, WithinAbs(10.0, 1e-6));
    CHECK(after.facesCast - before.facesCast <= 4);
    CHECK(after.facesClassified == before.facesClassified);
    // The same in a body that is the plate alone.
    Body alone;
    alone.shape = CADShape(plate);
    const std::vector<parts::PlacedBody> one{{&alone, glm::mat4(1), "plate"}};
    CHECK(parts::BoresOnAxis(one, {0, 0, 10}, {0, 0, -1}, 100, 2.5).size() ==
          1);
    CHECK(parts::AxisWorkSoFar().facesClassified == before.facesClassified);
  }
  SECTION("Through two solids that touch, the material carries on") {
    const parts::AxisWork before = parts::AxisWorkSoFar();
    const auto spans =
        parts::TraverseAxis(placed, {405, 5, 30}, {0, 0, -1}, 0.0, 100);
    const parts::AxisWork after = parts::AxisWorkSoFar();
    REQUIRE(spans.size() == 1);
    CHECK_THAT(spans[0].enter, WithinAbs(20.0, 1e-6));
    CHECK_THAT(spans[0].exit, WithinAbs(50.0, 1e-6));
    CHECK(after.facesClassified == before.facesClassified);
  }
  SECTION("An unsettled line classifies only the solids it passes") {
    const parts::AxisWork before = parts::AxisWorkSoFar();
    const auto spans =
        parts::TraverseAxis(placed, {310, -35, 30}, {0, 0, -1}, 0.0, 100);
    const parts::AxisWork after = parts::AxisWorkSoFar();
    REQUIRE(spans.size() == 1);
    CHECK_THAT(spans[0].enter, WithinAbs(20.0, 1e-6));
    CHECK_THAT(spans[0].exit, WithinAbs(50.0, 1e-6));
    // The seamed block's ten faces, not the body's twelve hundred.
    CHECK(after.facesClassified - before.facesClassified > 0);
    CHECK(after.facesClassified - before.facesClassified < 30);
  }
}

// --- ASME B18.3: the inch socket head cap screw ------------------------------

TEST_CASE("parts: an ASME B18.3 screw is the standard's inches, in mm",
          "[parts]") {
  const SourceTables tables;
  std::string error;
  // Table 1's 1/4-20 row: A 0.375, H 0.250, J 3/16, T 0.120 -- scaled once
  // on load, so nothing past the loader sees an inch.
  const auto dims = parts::Dimensions("asme_b18_3", "1/4-20", &error);
  INFO(error);
  REQUIRE(dims.has_value());
  CHECK_THAT(dims->at("dk_max"), WithinAbs(0.375 * 25.4, 1e-9));
  CHECK_THAT(dims->at("k"), WithinAbs(0.250 * 25.4, 1e-9));
  CHECK_THAT(dims->at("s_mean"), WithinAbs(0.1875 * 25.4, 1e-9));
  CHECK_THAT(dims->at("t"), WithinAbs(0.120 * 25.4, 1e-9));
  // 3/8-16, the tripod thread's size, is carried too.
  const auto tripod = parts::Dimensions("asme_b18_3", "3/8-16", &error);
  REQUIRE(tripod.has_value());
  CHECK_THAT(tripod->at("dk_max"), WithinAbs(0.562 * 25.4, 1e-9));
  CHECK_THAT(*parts::NominalDiameter("1/4-20"), WithinAbs(6.35, 1e-9));
  CHECK_THAT(*parts::NominalDiameter("#10-24"), WithinAbs(0.19 * 25.4, 1e-9));

  // A size the table does not carry is refused naming what it does.
  CHECK_FALSE(parts::Dimensions("asme_b18_3", "1/4-28", &error).has_value());
  CHECK_THAT(error, ContainsSubstring("does not stock 1/4-28"));
  CHECK_THAT(error, ContainsSubstring("#4-40"));
  CHECK_THAT(error, ContainsSubstring("3/4-10"));

  // Lengths snap to the inch series, inside the size's range.
  const auto snapped = parts::SnapLength("asme_b18_3", "1/4-20", 15.0, &error);
  REQUIRE(snapped.has_value());
  CHECK_THAT(*snapped, WithinAbs(0.625 * 25.4, 1e-9)); // 5/8
  CHECK_FALSE(
      parts::SnapLength("asme_b18_3", "#4-40", 60.0, &error).has_value());
}

TEST_CASE("parts: a 1/4-20 cap screw measures Table 1 and says its inches",
          "[parts]") {
  const SourceTables tables;
  std::string error;
  const auto dims = parts::Dimensions("asme_b18_3", "1/4-20", &error);
  REQUIRE(dims.has_value());
  const double dk = dims->at("dk_max"), k = dims->at("k");
  const double s = dims->at("s_mean"), t = dims->at("t");
  const double length = 0.75 * 25.4, nominal = 6.35;
  Document doc;
  doc.AddFeature(std::make_unique<FastenerFeature>("Screw", "asme_b18_3",
                                                   "1/4-20", length));
  REQUIRE(doc.GetBodies().size() == 1);
  const Body& screw = doc.GetBodies()[0];
  glm::dvec3 lo(0.0), hi(0.0);
  screw.shape.GetBoundingBox(lo, hi);
  CHECK_THAT(hi.x - lo.x, WithinAbs(dk, 1e-3));
  CHECK_THAT(hi.z - lo.z, WithinAbs(length + k, 1e-3));
  const double head = kPi * (dk / 2) * (dk / 2) * k;
  const double shank = kPi * (nominal / 2) * (nominal / 2) * length;
  CHECK_THAT(screw.shape.Volume(),
             WithinAbs(head + shank - HexArea(s) * t, 0.5));
  // Steel, and threaded where a 1/4-20 tapped hole can engage it.
  CHECK(screw.material == "steel");
  REQUIRE(screw.threadRegions.size() == 1);
  CHECK(screw.threadRegions[0].designation == "1/4-20 UNC");
  const auto* f = dynamic_cast<const FastenerFeature*>(doc.GetFeature(0));
  REQUIRE(f != nullptr);
  CHECK(f->Designation() == "ASME B18.3 1/4-20 x 3/4");
  CHECK(InchLength(1.25) == "1-1/4");
  CHECK(InchLength(0.5) == "1/2");
  CHECK(InchLength(2.0) == "2");
  CHECK(InchLength(0.3) == "0.300");
}

// --- ASME B18.16.6: inch prevailing-torque nylon-insert hex lock nuts --------

TEST_CASE("parts: ASME B18.16.6 inch lock nut profile and dimensions",
          "[parts]") {
  const SourceTables tables;
  const parts::Profile* byName = parts::ProfileFor("asme_b18_16_6");
  const parts::Profile* byStem = parts::ProfileFor("asmeb18_16_6def");
  REQUIRE(byName != nullptr);
  REQUIRE(byStem == byName);
  CHECK(byName->name == "asme_b18_16_6");
  CHECK(byName->stem == "asmeb18_16_6def");
  CHECK(byName->designation == "ASME B18.16.6");
  CHECK(byName->kind == parts::Kind::Nut);
  CHECK(byName->head == parts::Head::None);
  CHECK(byName->drive == parts::Drive::None);
  CHECK(byName->inch);

  // Every UNC screw size in ASME B18.3 (including #4-40 through #10-24, where
  // plain B18.2.2 has no entry) has a matching nylon-insert lock nut.
  std::string error;
  const parts::TableFile* screws = parts::Load("asmeb18_3def", &error);
  INFO(error);
  REQUIRE(screws != nullptr);
  for (const std::string& screwSize : screws->tables.front().order) {
    INFO("screwSize=" << screwSize);
    CHECK(parts::Dimensions("asme_b18_16_6", screwSize, &error).has_value());
  }

  // Spot-check Type NM (#4-40, #10-24) and Type NE (1/4-20, 3/8-16, 7/16-14,
  // 1-8) in mm against ASME B18.16.6 Tables 7 and 3 (inches * 25.4).
  struct Expected {
    const char* size;
    double sMax, sMin, hMax, hMin, mMin;
  };
  for (const Expected& e : {
           Expected{"#4-40", 0.251, 0.243, 0.153, 0.133, 0.081},
           Expected{"#10-24", 0.376, 0.367, 0.249, 0.229, 0.140},
           Expected{"1/4-20", 0.439, 0.430, 0.328, 0.298, 0.225},
           Expected{"3/8-16", 0.564, 0.551, 0.468, 0.438, 0.335},
           Expected{"7/16-14", 0.627, 0.616, 0.468, 0.438, 0.324},
           Expected{"1-8", 1.440, 1.427, 1.078, 1.016, 0.825},
       }) {
    INFO(e.size);
    const auto dims = parts::Dimensions("asme_b18_16_6", e.size, &error);
    INFO(error);
    REQUIRE(dims.has_value());
    CHECK_THAT(dims->at("s_max"), WithinAbs(e.sMax * 25.4, 1e-9));
    CHECK_THAT(dims->at("s_min"), WithinAbs(e.sMin * 25.4, 1e-9));
    CHECK_THAT(dims->at("h_max"), WithinAbs(e.hMax * 25.4, 1e-9));
    CHECK_THAT(dims->at("h_min"), WithinAbs(e.hMin * 25.4, 1e-9));
    CHECK_THAT(dims->at("m_min"), WithinAbs(e.mMin * 25.4, 1e-9));
  }

  // Unstocked sizes and non-zero lengths are refused, naming what is stocked.
  CHECK_FALSE(parts::Dimensions("asme_b18_16_6", "1/4-28", &error).has_value());
  CHECK_THAT(error, ContainsSubstring("does not stock 1/4-28"));
  CHECK_THAT(error, ContainsSubstring("#2-56"));
  CHECK_THAT(error, ContainsSubstring("1-8"));

  Document withLen;
  withLen.AddFeature(
      std::make_unique<FastenerFeature>("Nut", "asme_b18_16_6", "1/4-20", 10));
  CHECK(withLen.GetBodies().empty());
  CHECK_THAT(withLen.GetFeature(0)->GetError(),
             ContainsSubstring("has no length"));
}

TEST_CASE(
    "parts: every ASME B18.16.6 lock nut builds in mm and is taller than plain",
    "[parts]") {
  const SourceTables tables;
  std::string error;
  const parts::TableFile* lockFile = parts::Load("asmeb18_16_6def", &error);
  INFO(error);
  REQUIRE(lockFile != nullptr);
  const parts::TableFile* plainFile = parts::Load("asmeb18_2_2def", &error);
  INFO(error);
  REQUIRE(plainFile != nullptr);

  const std::vector<std::string>& sizes = lockFile->tables.front().order;
  REQUIRE(sizes.size() == 16);
  size_t plainMatched = 0;

  for (const std::string& size : sizes) {
    CAPTURE(size);
    const auto dims = parts::Dimensions("asme_b18_16_6", size, &error);
    INFO(error);
    REQUIRE(dims.has_value());
    const std::optional<double> nominal = parts::NominalDiameter(size);
    REQUIRE(nominal.has_value());
    CHECK(parts::InchNominal(size).has_value());

    const double sMax = dims->at("s_max");
    const double sMin = dims->at("s_min");
    const double hMax = dims->at("h_max");
    const double hMin = dims->at("h_min");
    const double mMin = dims->at("m_min");
    CHECK(sMax > sMin);
    CHECK(sMin > *nominal);
    CHECK(hMax > hMin);
    CHECK(hMin > mMin);
    CHECK(mMin > 0.0);

    Document doc;
    doc.AddFeature(std::make_unique<FastenerFeature>("LockNut", "asme_b18_16_6",
                                                     size, 0.0));
    REQUIRE(doc.GetBodies().size() == 1);
    const Body& body = doc.GetBodies()[0];
    REQUIRE(body.shape.IsValid());
    CHECK(body.material == "steel");
    CHECK(body.threadRegions.empty());

    const auto* feat = dynamic_cast<const FastenerFeature*>(doc.GetFeature(0));
    REQUIRE(feat != nullptr);
    CHECK(feat->Designation() == "ASME B18.16.6 " + size);
    const auto bearing = BearingOf(*feat);
    REQUIRE(bearing.has_value());
    CHECK_THAT(bearing->radius, WithinAbs(sMax * 0.5, 1e-9));

    glm::dvec3 lo(0.0), hi(0.0);
    body.shape.GetBoundingBox(lo, hi);
    CHECK_THAT(std::min(hi.x - lo.x, hi.y - lo.y), WithinAbs(sMax, 1e-3));
    CHECK_THAT(std::max(hi.x - lo.x, hi.y - lo.y),
               WithinAbs(sMax * 2.0 / std::sqrt(3.0), 1e-3));
    CHECK_THAT(hi.z - lo.z, WithinAbs(hMax, 1e-3));
    CHECK_THAT(hi.z, WithinAbs(0.0, 1e-6));
    CHECK_THAT(lo.z, WithinAbs(-hMax, 1e-3));

    const double expectedVol =
        HexArea(sMax) * hMax - kPi * (*nominal * 0.5) * (*nominal * 0.5) * hMax;
    CHECK_THAT(body.shape.Volume(), WithinAbs(expectedVol, 0.5));

    if (const auto plainDims =
            parts::Dimensions("asme_b18_2_2", size, nullptr)) {
      plainMatched++;
      CHECK(hMax > plainDims->at("m"));
      Document plainDoc;
      plainDoc.AddFeature(std::make_unique<FastenerFeature>(
          "Plain", "asme_b18_2_2", size, 0.0));
      REQUIRE(plainDoc.GetBodies().size() == 1);
      glm::dvec3 pLo(0.0), pHi(0.0);
      plainDoc.GetBodies()[0].shape.GetBoundingBox(pLo, pHi);
      CHECK((hi.z - lo.z) > (pHi.z - pLo.z) + 0.5);
    }
  }
  // Every size in ASME B18.2.2 (1/4-20 through 1-8) was compared above.
  CHECK(plainMatched == plainFile->tables.front().order.size());
}

TEST_CASE("parts: an ASME B18.16.6 lock nut round-trips through serialization",
          "[parts][serialization]") {
  const SourceTables tables;
  Document doc;
  doc.AddFeature(std::make_unique<FastenerFeature>("LockNut", "asme_b18_16_6",
                                                   "1/4-20", 0.0));
  REQUIRE(doc.GetBodies().size() == 1);
  const double volume = doc.GetBodies()[0].shape.Volume();

  const nlohmann::json j = DocumentIO::FeatureToJson(*doc.GetFeature(0));
  CHECK(j.at("type") == "Fastener");
  CHECK(j.at("standard") == "asme_b18_16_6");
  CHECK(j.at("size") == "1/4-20");
  CHECK_FALSE(j.contains("length"));
  CHECK_FALSE(j.contains("drive"));

  Document reloaded;
  reloaded.AddFeature(DocumentIO::FeatureFromJson(j));
  REQUIRE(reloaded.GetBodies().size() == 1);
  CHECK_THAT(reloaded.GetBodies()[0].shape.Volume(), WithinAbs(volume, 1e-6));
  const auto* feat =
      dynamic_cast<const FastenerFeature*>(reloaded.GetFeature(0));
  REQUIRE(feat != nullptr);
  CHECK(feat->Designation() == "ASME B18.16.6 1/4-20");
}
