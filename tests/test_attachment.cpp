// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "CostCheck.h"
#include "TestIO.h"
#include "TestPaths.h"
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "cad/CADKernel.h"
#include "core/AssemblySolve.h"
#include "core/Attachment.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/MeshCollide.h"
#include "core/Occurrence.h"
#include "core/features/CopeFeature.h"
#include "core/features/CurveFeature.h"
#include "core/features/FastenerFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/HoleFeature.h"
#include "core/features/ImportFeature.h"
#include "core/features/PipeFeature.h"
#include "core/features/SketchFeature.h"
#include "core/features/SphericalFeatures.h"
#include "core/io/Serialization.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/DocumentSlots.h"
#include "ui/JointTool.h"

#include <glm/gtc/quaternion.hpp>

#include <ctime>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>

using Catch::Matchers::WithinAbs;

// What holds each part to the ground
// (docs/assemblies/README.md#joints-and-attachment): a joint whose faces
// touch, a screw through what it passes through, a seat part in what it
// touches -- and nothing else. A mate places; touching is not holding.
namespace {

struct World {
  std::map<uint64_t, std::unique_ptr<Document>> parts;
  std::map<uint64_t, std::unique_ptr<AssemblyDocument>> assemblies;

  uint64_t Add(std::unique_ptr<Feature> f) {
    auto doc = std::make_unique<Document>();
    doc->AddFeature(std::move(f));
    doc->Regenerate();
    const uint64_t id = 100 + parts.size();
    parts[id] = std::move(doc);
    return id;
  }
  uint64_t Box(glm::dvec3 size) {
    return Add(std::make_unique<BoxFeature>("B", glm::dvec3(0.0), size.x,
                                            size.y, size.z));
  }
  std::vector<assembly::FlatInstance> Flat(const AssemblyDocument& top) {
    auto flat = assembly::Flatten(
        top,
        [this](uint64_t id, uint64_t) -> const Document* {
          const auto it = parts.find(id);
          return it == parts.end() ? nullptr : it->second.get();
        },
        Asm());
    REQUIRE(flat);
    return *flat;
  }
  assembly::AssemblyResolver Asm() {
    return [this](uint64_t id) -> const AssemblyDocument* {
      const auto it = assemblies.find(id);
      return it == assemblies.end() ? nullptr : it->second.get();
    };
  }
  attach::Report Check(const AssemblyDocument& top,
                       std::vector<attach::LeafRef> ground = {},
                       std::vector<attach::LeafRef> only = {},
                       std::shared_ptr<attach::Cache> cache = nullptr) {
    return attach::Check(top, Flat(top), Asm(), ground, only, std::move(cache));
  }
};

uint64_t Place(AssemblyDocument& a, const std::string& name, uint64_t part,
               glm::dvec3 at, bool fixed = false,
               glm::dquat q = glm::dquat(1, 0, 0, 0)) {
  Occurrence o;
  o.name = name;
  o.partId = part;
  o.position = at;
  o.orientation = q;
  o.fixed = fixed;
  return a.AddOccurrence(o);
}

// The planar face of a part's one body whose outward normal is `dir`.
ElementRef Facing(const Document& doc, const glm::dvec3& dir) {
  const Body& b = doc.GetBodies().front();
  for (const auto& [index, name] : b.elementMap.names) {
    glm::dvec3 c(0.0), n(0.0), u(0.0);
    if (b.shape.FacePlane(index, c, n, u) && glm::dot(n, dir) > 0.999)
      return ElementRef{b.createdBy, name};
  }
  return {};
}

// A joint mate (docs/assemblies/README.md#joints-and-attachment).
Mate Weld(uint64_t occA, ElementRef faceA, uint64_t occB, ElementRef faceB,
          JointKind kind = JointKind::Weld) {
  Mate j;
  j.name = "Weld";
  j.joint = MateJoint{kind, std::nullopt};
  j.a.occurrenceId = occA;
  j.a.anchor.face = faceA;
  j.b.occurrenceId = occB;
  j.b.anchor.face = faceB;
  return j;
}

// A screw pointing down -Z: its local +Z (the shank) turned onto world -Z.
const glm::dquat kDown = glm::angleAxis(glm::pi<double>(), glm::dvec3(1, 0, 0));

// A document's joint mates.
std::vector<const Mate*> JointsOf(const AssemblyDocument& a) {
  std::vector<const Mate*> out;
  for (const Mate& m : a.GetMates())
    if (m.joint)
      out.push_back(&m);
  return out;
}

bool Floats(const attach::Report& r, const std::string& path) {
  for (const auto& piece : r.floating)
    for (size_t i : piece)
      if (r.paths[i] == path)
        return true;
  return false;
}

} // namespace

TEST_CASE("A bolted bracket is held, and floats without its bolt",
          "[assembly][attachment]") {
  World w;
  const uint64_t plate = w.Box({40, 40, 10});
  const uint64_t screw =
      w.Add(std::make_unique<FastenerFeature>("S", "iso4762def", "M6", 30.0));
  AssemblyDocument a;
  Place(a, "Plate", plate, {0, 0, 0}, true);
  Place(a, "Bracket", plate, {0, 0, 10});
  const uint64_t bolt = Place(a, "Bolt", screw, {20, 20, 20}, false, kDown);

  const attach::Report held = w.Check(a);
  CHECK(held.Ok());
  CHECK(held.refused.empty());

  a.RemoveOccurrence(bolt);
  const attach::Report loose = w.Check(a);
  REQUIRE_FALSE(loose.Ok());
  CHECK(Floats(loose, "Bracket"));
  CHECK_FALSE(Floats(loose, "Plate"));
  // What it has instead: it touches the plate, and that is not a hold.
  const std::string line = loose.pieceLines.front();
  CHECK(line.find("touches held 'Plate'") != std::string::npos);
}

TEST_CASE("A bolt that misses a plate is refused with the gap",
          "[assembly][attachment]") {
  World w;
  const uint64_t plate = w.Box({40, 40, 10});
  const uint64_t screw =
      w.Add(std::make_unique<FastenerFeature>("S", "iso4762def", "M6", 10.0));
  AssemblyDocument a;
  Place(a, "Plate", plate, {0, 0, 0}, true);
  Place(a, "Bracket", plate, {0, 0, 15}); // 5 mm above the plate
  Place(a, "Bolt", screw, {20, 20, 25}, false, kDown);

  const attach::Report r = w.Check(a);
  CHECK(Floats(r, "Bracket"));
  REQUIRE(r.refused.size() == 1);
  CHECK(r.refused[0].kind == "fastener");
  CHECK(r.refused[0].why.find("reaches only 'Bracket'") != std::string::npos);
  REQUIRE(r.refused[0].gapMm);
  CHECK_THAT(*r.refused[0].gapMm, WithinAbs(5.0, 1e-3));
}

TEST_CASE("A welded tab is held while its faces touch",
          "[assembly][attachment]") {
  World w;
  const uint64_t tube = w.Box({100, 20, 20});
  const uint64_t tab = w.Box({20, 20, 5});
  AssemblyDocument a;
  const uint64_t t = Place(a, "Tube", tube, {0, 0, 0}, true);
  const uint64_t b = Place(a, "Tab", tab, {40, 0, 20}, true);
  a.AddMate(Weld(t, Facing(*w.parts[tube], {0, 0, 1}), b,
                 Facing(*w.parts[tab], {0, 0, -1})));

  // Both are fixed, and the weld makes them one piece: the default ground
  // is unambiguous.
  const attach::Report held = w.Check(a);
  CHECK(held.Ok());
  CHECK(held.edges.size() == 1);
  CHECK(held.edges[0].kind == "weld");

  // A millimetre off the tube, the weld holds nothing -- and with both
  // fixed, which of them is the ground is now the question fixed cannot
  // answer.
  a.FindById(b)->position.z = 21.0;
  CHECK_THROWS_WITH(w.Check(a), Catch::Matchers::ContainsSubstring(
                                    "pieces nothing holds together"));
  const attach::Report off = w.Check(a, {{t, ""}});
  CHECK(Floats(off, "Tab"));
  REQUIRE(off.refused.size() == 1);
  CHECK(off.refused[0].kind == "weld");
  REQUIRE(off.refused[0].gapMm);
  CHECK_THAT(*off.refused[0].gapMm, WithinAbs(1.0, 1e-6));
  CHECK(off.refused[0].why.find("1.00 mm apart") != std::string::npos);
}

TEST_CASE("A wishbone through a spherical bearing on a bolt in a welded tab "
          "reaches the frame",
          "[assembly][attachment]") {
  World w;
  // GE 12 E: d 12, D 22, outer ring 7 wide, inner ring 10 wide, both on the
  // sphere's centre at the origin, bore along Z.
  const uint64_t outer =
      w.Add(std::make_unique<SphericalBearingFeature>("O", "GE 12 E"));
  const uint64_t inner =
      w.Add(std::make_unique<SphericalInnerRingFeature>("I", "GE 12 E"));
  const uint64_t tabPart = w.Box({30, 30, 10});
  const uint64_t framePart = w.Box({25, 30, 10});
  const uint64_t armPart = w.Box({29, 20, 7});
  const uint64_t screw =
      w.Add(std::make_unique<FastenerFeature>("S", "iso4017", "M12", 40.0));
  AssemblyDocument a;
  const uint64_t frame = Place(a, "Frame", framePart, {15, -15, 5}, true);
  const uint64_t tab = Place(a, "Tab", tabPart, {-15, -15, 5});
  const uint64_t ring = Place(a, "Ring", inner, {0, 0, 0});
  const uint64_t seat = Place(a, "Bearing", outer, {0, 0, 0});
  Place(a, "Wishbone", armPart, {11, -10, -3.5}); // touches the outer ring
  Place(a, "Bolt", screw, {0, 0, 15}, false, kDown);
  // The ball mate between the two rings is how the swivel is placed.
  Mate swivel;
  swivel.name = "Swivel";
  swivel.type = MateType::Ball;
  swivel.a.occurrenceId = ring;
  swivel.a.anchor.origin = true;
  swivel.b.occurrenceId = seat;
  swivel.b.anchor.origin = true;
  a.AddMate(swivel);
  // A fastened mate is NOT a hold: the frame and the wishbone mated
  // directly changes nothing.
  Mate placed;
  placed.type = MateType::Fastened;
  placed.a.occurrenceId = frame;
  placed.a.anchor.origin = true;
  placed.b.occurrenceId = ring;
  placed.b.anchor.origin = true;
  a.AddMate(placed);

  const ElementRef tabSide = Facing(*w.parts[tabPart], {1, 0, 0});
  const ElementRef frameSide = Facing(*w.parts[framePart], {-1, 0, 0});
  const uint64_t weld = a.AddMate(Weld(tab, tabSide, frame, frameSide));

  const attach::Report r = w.Check(a);
  INFO((r.floating.empty() ? std::string() : r.pieceLines.front()));
  CHECK(r.Ok());
  std::map<std::string, int> kinds;
  for (const attach::Edge& e : r.edges)
    kinds[e.kind]++;
  CHECK(kinds["weld"] == 1);
  CHECK(kinds["fastener"] >= 2); // the tab and the ring
  CHECK(kinds["seat"] >= 2);     // ring in bearing, bearing in wishbone

  // Without the weld the tab, the bolt, the bearing and the wishbone are
  // one piece held to nothing.
  a.RemoveMate(weld);
  const attach::Report loose = w.Check(a);
  REQUIRE(loose.floating.size() == 1);
  CHECK(Floats(loose, "Wishbone"));
  CHECK(Floats(loose, "Tab"));
  CHECK(loose.pieceLines.front().find("held together, not to ground") !=
        std::string::npos);
  // ...and the fastened mate to the frame is listed as what the ring has.
  CHECK(loose.pieceLines.front().find("fastened") != std::string::npos);
}

TEST_CASE("Ground and the parts that must reach it are named by id or path",
          "[assembly][attachment]") {
  World w;
  const uint64_t tube = w.Box({100, 20, 20});
  const uint64_t tab = w.Box({20, 20, 5});

  // The tab is welded to the tube INSIDE the sub-assembly.
  auto sub = std::make_unique<AssemblyDocument>();
  const uint64_t t = Place(*sub, "Tube", tube, {0, 0, 0}, true);
  const uint64_t b = Place(*sub, "Tab", tab, {40, 0, 20}, true);
  sub->AddMate(Weld(t, Facing(*w.parts[tube], {0, 0, 1}), b,
                    Facing(*w.parts[tab], {0, 0, -1})));
  w.assemblies[7] = std::move(sub);

  AssemblyDocument top;
  Occurrence frame;
  frame.name = "Frame";
  frame.partId = 7;
  frame.refKind = OccurrenceRef::Assembly;
  frame.fixed = true;
  top.AddOccurrence(frame);
  Place(top, "Seat", tab, {0, 0, 100}, true); // fixed, and held by nothing

  // Default ground: two fixed pieces, refused naming them.
  CHECK_THROWS_WITH(w.Check(top),
                    Catch::Matchers::ContainsSubstring("'Seat'") &&
                        Catch::Matchers::ContainsSubstring("Name the ground"));
  // The tube named: the tab is held through the sub-assembly's weld.
  const attach::Report r = w.Check(top, {{0, "Frame/Tube"}});
  CHECK_FALSE(Floats(r, "Frame/Tab"));
  CHECK(Floats(r, "Seat"));
  // Only the tab must reach it.
  CHECK(w.Check(top, {{0, "Frame/Tube"}}, {{0, "Frame/Tab"}}).Ok());
  // An unknown path is refused naming what there is.
  CHECK_THROWS_WITH(
      w.Check(top, {{0, "Frame/Tub"}}),
      Catch::Matchers::ContainsSubstring("Top-level occurrences"));
}

TEST_CASE("Joint mates round-trip and refuse what they cannot be",
          "[assembly][attachment][io]") {
  Mate j = Weld(1, ElementRef{1, "1/face5"}, 2, ElementRef{1, "1/face4"},
                JointKind::Clamp);
  j.id = 9;
  j.b.innerPath = {4, 5};
  const nlohmann::json json = DocumentIO::MateToJson(j);
  CHECK(json.at("joint").at("kind") == "clamp");
  const Mate back = DocumentIO::MateFromJson(json);
  REQUIRE(back.joint);
  CHECK(back.joint->kind == JointKind::Clamp);
  CHECK(back.b.innerPath == std::vector<uint64_t>{4, 5});
  CHECK(back.a.anchor.face.name == "1/face5");

  nlohmann::json bad = json;
  bad["joint"]["kind"] = "glue";
  CHECK_THROWS_WITH(DocumentIO::MateFromJson(bad),
                    Catch::Matchers::ContainsSubstring(
                        "weld, braze, bond, press, clamp, clip"));
  bad = json;
  bad["a"]["anchor"] = {{"origin", true}};
  CHECK_THROWS_WITH(DocumentIO::MateFromJson(bad),
                    Catch::Matchers::ContainsSubstring("names a FACE"));
  // A weld does not turn; a press fit may.
  bad = json;
  bad["joint"]["kind"] = "weld";
  bad["mate_type"] = "revolute";
  CHECK_THROWS_WITH(DocumentIO::MateFromJson(bad),
                    Catch::Matchers::ContainsSubstring("does not move"));
  bad["joint"]["kind"] = "press";
  CHECK(DocumentIO::MateFromJson(bad).type == MateType::Revolute);

  // A joint as files before joint mates held it reads as a joint mate,
  // its id kept, its pose to be read at the first solve.
  const nlohmann::json old{{"type", "Joint"},   {"id", 12},
                           {"name", "Old"},     {"kind", "bond"},
                           {"a", json.at("a")}, {"b", json.at("b")}};
  const Mate migrated = DocumentIO::JointMateFromOldJson(old);
  CHECK(migrated.id == 12);
  REQUIRE(migrated.joint);
  CHECK(migrated.joint->kind == JointKind::Bond);
  CHECK(migrated.type == MateType::Fastened);
  CHECK(migrated.derivePose);

  // The golden carries both kinds of side.
  const std::filesystem::path golden = std::filesystem::path(TestSourceDir()) /
                                       "tests" / "golden" / "assembly" /
                                       "v250-joints.json";
  auto doc = testio::LoadAssembly(golden.string());
  REQUIRE(doc);
  const std::vector<const Mate*> joints = JointsOf(*doc);
  REQUIRE(joints.size() == 2);
  CHECK(joints[0]->joint->kind == JointKind::Weld);
  CHECK(joints[1]->joint->kind == JointKind::Bond);
  CHECK(joints[1]->b.innerPath == std::vector<uint64_t>{7});
  // A later id is never reused.
  CHECK(doc->AllocateId() >= 5);
}

TEST_CASE("A weld joint's weld round-trips, and a bad one is refused",
          "[attachment][io]") {
  // v254 (docs/assemblies/README.md#a-welds-size).
  Mate j = Weld(1, ElementRef{1, "1/face5"}, 2, ElementRef{1, "1/face4"});
  j.id = 3;
  CHECK_FALSE(DocumentIO::MateToJson(j).at("joint").contains("weld"));
  WeldSpec w;
  w.form = WeldForm::Fillet;
  w.aMm = 4.0;
  w.lengthMm = 60.0;
  w.bothSides = true;
  j.joint->weld = w;
  const nlohmann::json json = DocumentIO::MateToJson(j);
  CHECK(json.at("joint").at("weld") == nlohmann::json{{"form", "fillet"},
                                                      {"a_mm", 4.0},
                                                      {"length_mm", 60.0},
                                                      {"both_sides", true}});
  const Mate back = DocumentIO::MateFromJson(json);
  REQUIRE(back.joint);
  REQUIRE(back.joint->weld);
  CHECK(back.joint->weld->form == WeldForm::Fillet);
  CHECK(*back.joint->weld->aMm == 4.0);
  CHECK(*back.joint->weld->lengthMm == 60.0);
  CHECK(back.joint->weld->bothSides);

  const auto refused = [&](nlohmann::json bad, const char* needle) {
    CHECK_THROWS_WITH(DocumentIO::MateFromJson(bad),
                      Catch::Matchers::ContainsSubstring(needle));
  };
  nlohmann::json bad = json;
  bad["joint"]["kind"] = "bond";
  refused(bad, "only a weld carries");
  bad = json;
  bad["joint"]["weld"]["form"] = "u"; // ISO 2553's U butt is not built
  refused(bad, "fillet, butt, v, bevel, plug, spot");
  bad = json;
  bad["joint"]["weld"]["form"] = "plug"; // a plug has no throat
  refused(bad, "plug weld has none");
  bad = json;
  bad["joint"]["weld"]["a_mm"] = 0.0;
  refused(bad, "positive");
  bad = json;
  bad["joint"]["weld"]["throat"] = 4.0;
  refused(bad, "throat");
  bad = json;
  bad["joint"]["weld"]["form"] = "butt";
  refused(bad, "butt weld has none");

  const std::filesystem::path golden = std::filesystem::path(TestSourceDir()) /
                                       "tests" / "golden" / "assembly" /
                                       "v254-joint-weld.json";
  auto doc = testio::LoadAssembly(golden.string());
  REQUIRE(doc);
  const std::vector<const Mate*> joints = JointsOf(*doc);
  REQUIRE(joints.size() == 2);
  REQUIRE(joints[0]->joint->weld);
  CHECK(joints[0]->joint->weld->bothSides);
  CHECK_FALSE(joints[1]->joint->weld);
}

TEST_CASE("Joint mates golden (v269) round-trips, and `joints` is refused",
          "[attachment][io][golden]") {
  const std::filesystem::path golden = std::filesystem::path(TestSourceDir()) /
                                       "tests" / "golden" / "assembly" /
                                       "v269-joint-mates.json";
  auto doc = testio::LoadAssembly(golden.string());
  REQUIRE(doc);
  REQUIRE(doc->GetMates().size() == 3);
  const std::vector<const Mate*> joints = JointsOf(*doc);
  REQUIRE(joints.size() == 2);
  CHECK(joints[0]->joint->kind == JointKind::Weld);
  REQUIRE(joints[0]->joint->weld);
  CHECK(joints[0]->joint->weld->form == WeldForm::Fillet);
  CHECK(*joints[0]->joint->weld->aMm == 3.0);
  CHECK(joints[1]->joint->kind == JointKind::Clamp);
  CHECK(joints[1]->b.innerPath == std::vector<uint64_t>{7});
  CHECK_FALSE(joints[0]->derivePose); // a joint mate keeps its own pose
  CHECK_FALSE(doc->GetMates()[2].joint);
  const std::filesystem::path tmp =
      std::filesystem::temp_directory_path() / "joint_mates_rt.json";
  REQUIRE(testio::SaveAssembly(*doc, tmp.string()));
  auto back = testio::LoadAssembly(tmp.string());
  REQUIRE(back);
  CHECK(back->GetMates()[0].joint == doc->GetMates()[0].joint);
  CHECK(back->GetMates()[1].joint == doc->GetMates()[1].joint);
  std::filesystem::remove(tmp);

  // A file of this version with a `joints` list: refused, not read.
  std::ifstream in(golden);
  nlohmann::json j;
  in >> j;
  j["joints"] = nlohmann::json::array();
  const std::filesystem::path bad =
      std::filesystem::temp_directory_path() / "joint_mates_bad.json";
  std::ofstream(bad) << j.dump(2);
  CHECK_FALSE(testio::LoadAssembly(bad.string()));
  std::filesystem::remove(bad);
}

namespace {

// A 40 x 40 x 10 floor, and a hole drilled down through its top at (30, 30)
// when `drilled`: the hole a generator cuts after the welds.
std::unique_ptr<Document> Floor(bool drilled) {
  auto doc = std::make_unique<Document>();
  doc->AddFeature(
      std::make_unique<BoxFeature>("Floor", glm::dvec3(0.0), 40.0, 40.0, 10.0));
  if (drilled) {
    auto at = std::make_unique<SketchFeature>(
        "At", SketchPlane(glm::vec3(0, 0, 10), glm::vec3(0, 0, 1),
                          glm::vec3(1, 0, 0)));
    at->AddEntity(sketch::Point{{30, 30}, 1});
    doc->AddFeature(std::move(at));
    auto hole = std::make_unique<HoleFeature>(
        "Drill", doc->GetFeature(1)->GetId(), HoleKind::Simple, 6.0, 10.0);
    hole->through = true;
    doc->AddFeature(std::move(hole));
  }
  doc->Regenerate();
  return doc;
}

bool Same(const ElementRef& a, const ElementRef& b) {
  return a.featureId == b.featureId && a.name == b.name;
}

const attach::Edge* EdgeOf(const attach::Report& r, const std::string& kind) {
  for (const attach::Edge& e : r.edges)
    if (e.kind == kind)
      return &e;
  return nullptr;
}

} // namespace

TEST_CASE("A weld's face survives a hole drilled through it afterwards",
          "[assembly][attachment]") {
  World w;
  w.parts[1] = Floor(false);
  const uint64_t tab = w.Box({10, 10, 10});
  AssemblyDocument a;
  const uint64_t f = Place(a, "Floor", 1, {0, 0, 0}, true);
  const uint64_t t = Place(a, "Wall", tab, {5, 5, 10});
  const ElementRef top = Facing(*w.parts[1], {0, 0, 1});
  REQUIRE(top.IsSet());
  a.AddMate(Weld(f, top, t, Facing(*w.parts[tab], {0, 0, -1})));
  REQUIRE(w.Check(a).Ok());

  // The hole renames the top it goes through: the name the weld holds no
  // longer resolves as it is, and the face it became is followed.
  w.parts[1] = Floor(true);
  const Body& floor = w.parts[1]->GetBodies().front();
  INFO(top.name);
  CHECK_FALSE(floor.elementMap.Resolve(top.name).has_value());
  REQUIRE(assembly::FollowedFace(floor.elementMap, top.name).has_value());
  const attach::Report r = w.Check(a);
  INFO((r.refused.empty() ? std::string() : r.refused.front().why));
  CHECK(r.Ok());
  CHECK(r.refused.empty());
  CHECK(EdgeOf(r, "weld") != nullptr);
  const attach::FaceGap g = attach::JointGap(*JointsOf(a).front(), w.Flat(a));
  REQUIRE(g.mm);
  CHECK_THAT(*g.mm, WithinAbs(0.0, 1e-6));
}

TEST_CASE("A face is followed past a wall a later cut generated from it",
          "[assembly][attachment]") {
  // An opening cut through a plate names its wall by the faces it runs
  // between, so the wall's name begins with the cap's: the cap is still
  // one face, modified (here twice, by the two openings of one feature).
  ElementMap map;
  const std::string cap = "2/cap0;M4;M39";
  map.names[0] = cap + ";M42;M47;M47";
  map.names[1] = cap + ";M42;G47,2/cap1;M4;M39;M42;G47;L";
  map.names[2] = "2/cap1;M4;M39;M42;M47;M47";
  const auto followed = assembly::FollowedFace(map, cap);
  REQUIRE(followed.has_value());
  CHECK(*followed == 0);
  // Two pieces of it are still no one face.
  map.names[3] = cap + ";M42;M47.1";
  map.names[0] = cap + ";M42;M47.0";
  CHECK_FALSE(assembly::FollowedFace(map, cap).has_value());
}

TEST_CASE("A fastener mate's face survives a hole drilled through it "
          "afterwards; an unmarked mate's does not",
          "[assembly][attachment]") {
  World w;
  w.parts[1] = Floor(false);
  const uint64_t tab = w.Box({10, 10, 10});
  AssemblyDocument a;
  const uint64_t f = Place(a, "Floor", 1, {0, 0, 0}, true);
  const uint64_t t = Place(a, "Plate", tab, {5, 5, 10});
  const ElementRef top = Facing(*w.parts[1], {0, 0, 1});
  REQUIRE(top.IsSet());
  Mate m;
  m.name = "Bolted";
  m.type = MateType::Fastened;
  m.a.occurrenceId = f;
  m.a.anchor.face = top;
  m.b.occurrenceId = t;
  m.b.anchor.face = Facing(*w.parts[tab], {0, 0, -1});
  const assembly::PartResolver parts = [&w](uint64_t id,
                                            uint64_t) -> const Document* {
    const auto it = w.parts.find(id);
    return it == w.parts.end() ? nullptr : it->second.get();
  };
  m.bolted = true;
  REQUIRE(assembly::MateConnectorFrame(m, false, a, parts).has_value());

  // The hole renames the top: the screw's mate follows it, as a seat or a
  // joint does; a plain mate still names the one face it meant.
  w.parts[1] = Floor(true);
  std::string why;
  CHECK(assembly::MateConnectorFrame(m, false, a, parts, &why).has_value());
  INFO(why);
  m.bolted = false;
  why.clear();
  CHECK_FALSE(
      assembly::MateConnectorFrame(m, false, a, parts, &why).has_value());
  CHECK(why.find("modified by a later feature") != std::string::npos);
}

TEST_CASE("Two parts are joined where they touch", "[assembly][attachment]") {
  World w;
  const uint64_t floor = w.Box({40, 40, 10});
  const uint64_t tab = w.Box({10, 10, 10});
  const uint64_t bar = w.Box({30, 10, 10});
  // Two floors side by side, a bar bridging both: the same contact on each.
  auto twin = std::make_unique<Document>();
  twin->AddFeature(
      std::make_unique<BoxFeature>("L", glm::dvec3(0.0), 20.0, 10.0, 10.0));
  twin->AddFeature(std::make_unique<BoxFeature>("R", glm::dvec3(25, 0, 0), 20.0,
                                                10.0, 10.0));
  twin->Regenerate();
  REQUIRE(twin->GetBodies().size() == 2);
  w.parts[2] = std::move(twin);
  AssemblyDocument a;
  Place(a, "Floor", floor, {0, 0, 0}, true);
  Place(a, "Tab", tab, {5, 5, 10});       // on the floor: one face pair
  Place(a, "Loose", tab, {25, 25, 11.5}); // 1.5 mm above it
  Place(a, "Twin", 2, {0, 100, 0}, true);
  Place(a, "Bar", bar, {7.5, 100, 10}); // across both of the twin's tops
  const std::vector<assembly::FlatInstance> flat = w.Flat(a);
  const auto leaf = [&](const std::string& path) {
    for (const assembly::FlatInstance& f : flat)
      if (f.path == path)
        return f;
    FAIL("no leaf " << path);
    return assembly::FlatInstance{};
  };

  // Found: the floor's top and the tab's bottom, and not the tab's sides,
  // which meet the floor only along their bottom edges.
  const attach::Touching on = attach::TouchingFaces(leaf("Floor"), leaf("Tab"));
  REQUIRE(on.pairs.size() == 1);
  CHECK(Same(on.pairs[0].a, Facing(*w.parts[floor], {0, 0, 1})));
  CHECK(Same(on.pairs[0].b, Facing(*w.parts[tab], {0, 0, -1})));
  CHECK_THAT(on.pairs[0].contactMm2, WithinAbs(100.0, 1.0));

  // Apart: nothing found, and how far.
  const attach::Touching off =
      attach::TouchingFaces(leaf("Floor"), leaf("Loose"));
  CHECK(off.pairs.empty());
  REQUIRE(off.gapMm);
  CHECK_THAT(*off.gapMm, WithinAbs(1.5, 1e-6));

  // Two pairs alike: the bar on each of the twin's tops, the same contact.
  const attach::Touching two = attach::TouchingFaces(leaf("Twin"), leaf("Bar"));
  REQUIRE(two.pairs.size() == 2);
  CHECK(two.pairs[0].a.featureId != two.pairs[1].a.featureId);
  CHECK_THAT(two.pairs[0].contactMm2, WithinAbs(two.pairs[1].contactMm2, 5.0));

  // Asked again with a cache, the bodies are derived once: placing a clip
  // asks it of a frame of many bodies (0.6 s a call on a car), and the same
  // answer.
  const std::shared_ptr<attach::Cache> cache = attach::NewCache();
  size_t before = attach::BodiesDerivedOnThisThread();
  const attach::Touching first =
      attach::TouchingFaces(leaf("Twin"), leaf("Bar"), cache.get());
  CHECK(attach::BodiesDerivedOnThisThread() - before == 3);
  before = attach::BodiesDerivedOnThisThread();
  const attach::Touching again =
      attach::TouchingFaces(leaf("Twin"), leaf("Bar"), cache.get());
  CHECK(attach::BodiesDerivedOnThisThread() == before);
  for (const attach::Touching* t : {&first, &again}) {
    REQUIRE(t->pairs.size() == two.pairs.size());
    for (size_t k = 0; k < t->pairs.size(); k++) {
      CHECK(Same(t->pairs[k].a, two.pairs[k].a));
      CHECK(Same(t->pairs[k].b, two.pairs[k].b));
      CHECK(t->pairs[k].contactMm2 == two.pairs[k].contactMm2);
    }
  }
  // a part changed is derived again, the other is not
  (void)attach::TouchingFaces(leaf("Floor"), leaf("Tab"), cache.get());
  before = attach::BodiesDerivedOnThisThread();
  const uint64_t thicker = w.Box({40, 40, 12});
  w.parts[floor] = std::move(w.parts[thicker]);
  const std::vector<assembly::FlatInstance> again2 = w.Flat(a);
  for (const assembly::FlatInstance& f : again2)
    if (f.path == "Floor")
      (void)attach::TouchingFaces(f, leaf("Tab"), cache.get());
  CHECK(attach::BodiesDerivedOnThisThread() - before == 1);
}

// A weldment of many bodies against a tab on one of them: once an exact
// distance is in hand, a body pair whose meshes are further than it by both
// deflections is passed over at the top of its walk. A frame of 82 tubes
// against a tab walked every tube to its nearest point and collected every
// face pair of the far ones (2-4 s a joint added in the car's weld step).
TEST_CASE("A tab on one body of many is joined without walking the far ones",
          "[assembly][attachment]") {
  World w;
  const uint64_t tab = w.Box({10, 10, 10});
  const auto frame = [](int n) {
    auto doc = std::make_unique<Document>();
    for (int k = 0; k < n; k++)
      doc->AddFeature(std::make_unique<BoxFeature>("Tube " + std::to_string(k),
                                                   glm::dvec3(60.0 * k, 0, 0),
                                                   20.0, 20.0, 20.0));
    doc->Regenerate();
    return doc;
  };
  w.parts[2] = frame(1);
  w.parts[3] = frame(24);
  REQUIRE(w.parts[3]->GetBodies().size() == 24);
  AssemblyDocument a;
  Place(a, "One", 2, {0, 0, 0}, true);
  Place(a, "Many", 3, {0, 200, 0}, true);
  Place(a, "TabOne", tab, {5, 5, 20});
  Place(a, "TabMany", tab, {5, 205, 20});
  const std::vector<assembly::FlatInstance> flat = w.Flat(a);
  const auto leaf = [&](const std::string& path) {
    for (const assembly::FlatInstance& f : flat)
      if (f.path == path)
        return f;
    FAIL("no leaf " << path);
    return assembly::FlatInstance{};
  };
  // Meshes built first, so the counts below are the walks alone.
  (void)attach::TouchingFaces(leaf("One"), leaf("TabOne"));
  (void)attach::TouchingFaces(leaf("Many"), leaf("TabMany"));
  uint64_t before = collide::testing::TriangleTests();
  const attach::Touching one =
      attach::TouchingFaces(leaf("One"), leaf("TabOne"));
  const uint64_t oneTests = collide::testing::TriangleTests() - before;
  before = collide::testing::TriangleTests();
  const attach::Touching many =
      attach::TouchingFaces(leaf("Many"), leaf("TabMany"));
  const uint64_t manyTests = collide::testing::TriangleTests() - before;
  // The same face pair, the same contact.
  REQUIRE(one.pairs.size() == 1);
  REQUIRE(many.pairs.size() == 1);
  CHECK(Same(many.pairs[0].a, Facing(*w.parts[3], {0, 0, 1})));
  CHECK(Same(many.pairs[0].b, Facing(*w.parts[tab], {0, 0, -1})));
  CHECK(many.pairs[0].gapMm == one.pairs[0].gapMm);
  CHECK(many.pairs[0].contactMm2 == one.pairs[0].contactMm2);
  // And about the work of one: 23 far tubes cost no more than the near one.
  INFO(manyTests << " triangle pairs measured against " << oneTests);
  CHECK(manyTests <= 2 * oneTests + 64);
}

// The same frame, asked with a cache as a clip's spacer asks it: only the
// tube whose box comes within the touch of the tab's is meshed, with the
// tab, and the same pair is found. Every tube was meshed, and each walked
// to its nearest faces and measured exactly there: a spacer against the
// FS car's 99 frame tubes took 2.3 s of a clip placement, each time. Asked
// where nothing touches, the gap is still the nearest of all.
TEST_CASE("A tab on one body of many meshes only the bodies near it",
          "[assembly][attachment]") {
  World w;
  const uint64_t tab = w.Box({10, 10, 10});
  auto doc = std::make_unique<Document>();
  for (int k = 0; k < 24; k++)
    doc->AddFeature(std::make_unique<BoxFeature>("Tube " + std::to_string(k),
                                                 glm::dvec3(60.0 * k, 0, 0),
                                                 20.0, 20.0, 20.0));
  doc->Regenerate();
  w.parts[3] = std::move(doc);
  AssemblyDocument a;
  Place(a, "Many", 3, {0, 0, 0}, true);
  Place(a, "Tab", tab, {5, 5, 20});
  Place(a, "Above", tab, {65, 5, 21.5}); // 1.5 mm over the second tube
  const std::vector<assembly::FlatInstance> flat = w.Flat(a);
  const auto leaf = [&](const std::string& path) {
    for (const assembly::FlatInstance& f : flat)
      if (f.path == path)
        return f;
    FAIL("no leaf " << path);
    return assembly::FlatInstance{};
  };
  const attach::Touching alone =
      attach::TouchingFaces(leaf("Many"), leaf("Tab"));
  const std::shared_ptr<attach::Cache> cache = attach::NewCache();
  const size_t before = attach::BodiesDerivedOnThisThread();
  const attach::Touching t =
      attach::TouchingFaces(leaf("Many"), leaf("Tab"), cache.get());
  CHECK(attach::BodiesDerivedOnThisThread() - before == 2);
  REQUIRE(t.pairs.size() == 1);
  REQUIRE(alone.pairs.size() == 1);
  CHECK(Same(t.pairs[0].a, Facing(*w.parts[3], {0, 0, 1})));
  CHECK(Same(t.pairs[0].a, alone.pairs[0].a));
  CHECK(Same(t.pairs[0].b, alone.pairs[0].b));
  CHECK(t.pairs[0].gapMm == alone.pairs[0].gapMm);
  CHECK(t.pairs[0].contactMm2 == alone.pairs[0].contactMm2);

  const attach::Touching off =
      attach::TouchingFaces(leaf("Many"), leaf("Above"), cache.get());
  CHECK(off.pairs.empty());
  REQUIRE(off.gapMm);
  CHECK_THAT(*off.gapMm, WithinAbs(1.5, 1e-6));
}

namespace {

// `n` brackets bolted to one plate, each with its own screw, in a row; and
// the same again on a second plate held to nothing.
struct Bolted {
  World w;
  AssemblyDocument a;
};
std::unique_ptr<Bolted> BoltedRow(int n) {
  auto b = std::make_unique<Bolted>();
  World& w = b->w;
  const uint64_t plate = w.Box({20.0 * n, 20, 10});
  const uint64_t bracket = w.Box({16, 16, 6});
  const uint64_t screw =
      w.Add(std::make_unique<FastenerFeature>("S", "iso4762def", "M6", 16.0));
  Place(b->a, "Plate", plate, {0, 0, 0}, true);
  Place(b->a, "Other plate", plate, {0, 200, 0});
  for (int i = 0; i < n; i++)
    for (double y : {0.0, 200.0}) {
      const std::string side = y > 0.0 ? "far " : "";
      Place(b->a, side + "Bracket " + std::to_string(i), bracket,
            {20.0 * i + 2, y + 2, 10});
      Place(b->a, side + "Bolt " + std::to_string(i), screw,
            {20.0 * i + 10, y + 10, 16}, false, kDown);
    }
  return b;
}

} // namespace

TEST_CASE("occurrences limits the work to what those parts reach",
          "[assembly][attachment]") {
  auto b = BoltedRow(12);
  World& w = b->w;
  const attach::Report all = w.Check(b->a, {{0, "Plate"}});
  CHECK_FALSE(all.Ok()); // the far row is held to its plate, not to ground
  CHECK(all.work.screws == 24);
  CHECK(all.work.explored == 50);

  // One bracket: its bolt, the plate (ground) -- not the other 23 screws.
  const attach::Report one = w.Check(b->a, {{0, "Plate"}}, {{0, "Bracket 3"}});
  CHECK(one.Ok());
  CHECK(one.limited);
  CHECK(one.checked == 1);
  CHECK(one.work.screws <= 2);
  CHECK(one.work.explored <= 3);

  // One bracket on the far plate: its piece is explored whole (the plate,
  // every bracket and bolt on it) and nothing on the near one.
  const attach::Report far =
      w.Check(b->a, {{0, "Plate"}}, {{0, "far Bracket 3"}});
  REQUIRE(far.floating.size() == 1);
  CHECK(far.floating[0].size() == 1);
  CHECK(far.work.screws == 12);
  CHECK(far.work.explored <= 26);
}

TEST_CASE("A second check reuses what the first measured",
          "[assembly][attachment]") {
  auto b = BoltedRow(6);
  World& w = b->w;
  const std::shared_ptr<attach::Cache> cache = attach::NewCache();
  const attach::Report first = w.Check(b->a, {{0, "Plate"}}, {}, cache);
  CHECK(first.work.reused == 0);
  // Move one bracket's bolt: only its screw is traversed again.
  for (const Occurrence& o : b->a.GetOccurrences())
    if (o.name == "Bolt 2")
      b->a.FindById(o.id)->position.z += 0.5;
  const attach::Report second = w.Check(b->a, {{0, "Plate"}}, {}, cache);
  CHECK(first.work.screws == 12);
  CHECK(second.work.reused >= 11);
  CHECK(second.work.screws == 1); // the moved one, traversed again
  // ...and the same verdict, edge for edge.
  CHECK(second.edges.size() == first.edges.size());
  CHECK(second.refused.size() == first.refused.size());
}

TEST_CASE("The check on a few hundred bolted parts costs seconds of CPU",
          "[assembly][attachment]") {
  // 100 brackets and 100 bolts on each of two plates, the far ones held to
  // nothing so the report on what floats is paid for too: 402 leaves.
  auto b = BoltedRow(100);
  World& w = b->w;
  const std::clock_t start = std::clock();
  const attach::Report r = w.Check(b->a, {{0, "Plate"}});
  const double cpu = static_cast<double>(std::clock() - start) / CLOCKS_PER_SEC;
  INFO("CPU " << cpu << " s");
  CHECK(r.work.screws == 200);
  REQUIRE(r.floating.size() == 1);
  CHECK(r.floating[0].size() == 201);
  // Measured 0.0 s on a P-core (2026-12); the old check (extrema between
  // whole bodies, a face-pair net two deflections wide) took minutes.
  CHECK_COST(cpu < 60.0);
}

TEST_CASE("The check gives the same answer on one thread as on many",
          "[assembly][attachment]") {
  auto b = BoltedRow(20);
  World& w = b->w;
  const attach::Report one = attach::Check(b->a, w.Flat(b->a), w.Asm(),
                                           {{0, "Plate"}}, {}, nullptr, 1);
  const attach::Report many = attach::Check(b->a, w.Flat(b->a), w.Asm(),
                                            {{0, "Plate"}}, {}, nullptr, 8);
  REQUIRE(one.edges.size() == many.edges.size());
  for (size_t k = 0; k < one.edges.size(); k++) {
    CHECK(one.edges[k].a == many.edges[k].a);
    CHECK(one.edges[k].b == many.edges[k].b);
    CHECK(one.edges[k].kind == many.edges[k].kind);
  }
  CHECK(one.pieceLines == many.pieceLines);
}

TEST_CASE("A route holds the parts its stops are on, through its part",
          "[assembly][attachment][route]") {
  // A hose between a fixed radiator and a tee that nothing else holds: the
  // tee hangs on the hose (docs/assemblies/routing.md), and the hose's part
  // is held by its stops. Its via points hold nothing.
  World w;
  const uint64_t box = w.Box({20, 20, 20});
  AssemblyDocument a;
  const uint64_t rad = Place(a, "Radiator", box, {0, 0, 0}, true);
  const uint64_t tee = Place(a, "Tee", box, {200, 0, 0});
  const uint64_t hosePart = Place(a, "Hose", box, {100, 100, 0}, true);
  const uint64_t loose = Place(a, "Bracket", box, {100, -100, 0});
  Route r;
  r.kind = RouteKind::Hose;
  r.name = "Hose";
  r.occurrenceId = hosePart;
  RouteNode s1, v, s2;
  s1.id = 1;
  s1.at.occurrenceId = rad;
  v.id = 2;
  v.kind = RouteNodeKind::Via;
  v.at.occurrenceId = loose;
  s2.id = 3;
  s2.at.occurrenceId = tee;
  r.nodes = {s1, v, s2};
  const uint64_t rid = a.AddRoute(r);

  const attach::Report held = w.Check(a, {{rad, ""}});
  CHECK_FALSE(Floats(held, "Tee"));
  CHECK_FALSE(Floats(held, "Hose"));
  CHECK(Floats(held, "Bracket")); // a via point holds nothing

  // A route that does not build holds nothing.
  a.FindRouteById(rid)->error = "its frame is gone";
  const attach::Report broken = w.Check(a, {{rad, ""}});
  CHECK(Floats(broken, "Tee"));
}

TEST_CASE("A spring's part is held by the parts its ends are on",
          "[assembly][attachment][spring]") {
  // A coil between a fixed body and a shaft held to it by nothing else:
  // the spring writes its part where its ends stand
  // (docs/assemblies/README.md#springs), so the part is held through them.
  World w;
  const uint64_t box = w.Box({20, 20, 20});
  AssemblyDocument a;
  const uint64_t body = Place(a, "Body", box, {0, 0, 0}, true);
  const uint64_t shaft = Place(a, "Shaft", box, {200, 0, 0});
  const uint64_t coil = Place(a, "Coil", box, {100, 100, 0});
  Spring sp;
  sp.kind = SpringKind::Spring;
  sp.name = "Coil";
  sp.occurrenceId = coil;
  sp.a.at.occurrenceId = body;
  sp.b.at.occurrenceId = shaft;
  const uint64_t sid = a.AddSpring(sp);

  const attach::Report held = w.Check(a, {{body, ""}});
  CHECK_FALSE(Floats(held, "Coil"));
  CHECK_FALSE(Floats(held, "Shaft"));

  // A spring that does not stand holds nothing.
  for (Spring& s : a.GetSprings())
    if (s.id == sid)
      s.error = "an end is gone";
  const attach::Report broken = w.Check(a, {{body, ""}});
  CHECK(Floats(broken, "Coil"));
}

TEST_CASE("A joint face named by another feature's id says the id to use",
          "[assembly][attachment]") {
  World w;
  const uint64_t tube = w.Box({100, 20, 20});
  const uint64_t tab = w.Box({20, 20, 5});
  AssemblyDocument a;
  const uint64_t t = Place(a, "Tube", tube, {0, 0, 0}, true);
  const uint64_t b = Place(a, "Tab", tab, {40, 0, 20}, true);
  ElementRef top = Facing(*w.parts[tube], {0, 0, 1});
  const uint64_t creator = top.featureId;
  top.featureId = creator + 77; // a face's maker, not its body's creator
  a.AddMate(Weld(t, top, b, Facing(*w.parts[tab], {0, 0, -1})));
  const attach::Report r = w.Check(a, {{t, ""}});
  REQUIRE(r.refused.size() == 1);
  INFO(r.refused[0].why);
  CHECK(r.refused[0].why.find(
            "reference it as {feature_id: " + std::to_string(creator) + "}") !=
        std::string::npos);
}

TEST_CASE("Reference parts (0-body and N-body skeletons) are omitted from "
          "attachment checks",
          "[assembly][attachment]") {
  World w;
  const uint64_t chassis = w.Box({100, 100, 10});
  const uint64_t tab = w.Box({20, 20, 10});
  const uint64_t solidSkel = w.Box({200, 200, 50});
  w.parts[solidSkel]->SetReference(true);
  const uint64_t zeroSkel =
      w.Add(std::make_unique<FrameFeature>("Hardpoint", FrameKind::Explicit));
  w.parts[zeroSkel]->SetReference(true);

  AssemblyDocument a;
  const uint64_t c = Place(a, "Chassis", chassis, {0, 0, 0}, true);
  const uint64_t tb = Place(a, "Tab", tab, {0, 0, 10});
  // Unmated fixed/unfixed reference parts must neither float nor split ground.
  Place(a, "SolidSkel", solidSkel, {500, 0, 0}, true);
  Place(a, "ZeroSkel", zeroSkel, {-500, 0, 0}, false);
  a.AddMate(Weld(c, Facing(*w.parts[chassis], {0, 0, 1}), tb,
                 Facing(*w.parts[tab], {0, 0, -1})));

  const attach::Report ok = w.Check(a);
  CHECK(ok.floating.empty());
  CHECK(ok.refused.empty());
  CHECK(ok.hidden == 0);
  CHECK(ok.leaves.size() == 2); // only Chassis and Tab

  // A genuinely loose real part is still caught while skeletons stay excluded.
  Place(a, "Loose", tab, {300, 0, 0}, false);
  const attach::Report caught = w.Check(a);
  CHECK(Floats(caught, "Loose"));
  CHECK_FALSE(Floats(caught, "ZeroSkel"));
  CHECK_FALSE(Floats(caught, "SolidSkel"));

  // Assembly containing ONLY reference parts completes cleanly without
  // falsely complaining "nothing is fixed here".
  AssemblyDocument refOnly;
  Place(refOnly, "OnlySkel", zeroSkel, {0, 0, 0}, true);
  const attach::Report emptyReal = w.Check(refOnly);
  CHECK(emptyReal.floating.empty());
  CHECK(emptyReal.refused.empty());
  CHECK(emptyReal.leaves.empty());
}

TEST_CASE("A connector by assembly point resolves face, edge, import print, "
          "and cope-split tube",
          "[assembly][attachment]") {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state, "Box");
  const uint64_t boxPart = state.parts[0].id;
  state.document->AddFeature(
      std::make_unique<BoxFeature>("Block", glm::vec3(0, 0, 0), 40, 20, 10));
  REQUIRE(state.document->Regenerate());

  // Imported STEP box: should pick up an ElementPrint alongside the face ref.
  CADShape stepBox =
      CADKernel::Instance().CreateBox(glm::dvec3(0), glm::dvec3(20, 20, 5));
  const std::filesystem::path stepPath =
      std::filesystem::temp_directory_path() /
      "designer_test_attach_at_mm.step";
  REQUIRE(CADKernel::Instance().SaveSTEP(stepPath.string(), {stepBox}));
  const uint64_t stepPart = state.parts[ui::AddPart(state, "Imported")].id;
  state.document->AddFeature(
      std::make_unique<ImportFeature>("StepBlock", stepPath.string()));
  REQUIRE(state.document->Regenerate());
  const uint64_t impId = state.document->GetBodies().front().createdBy;

  // Cope-split tube part: body creator is PipeFeature (not CopeFeature).
  const uint64_t tubePart = state.parts[ui::AddPart(state, "CopedTube")].id;
  auto line1 = std::make_unique<CurveFeature>("C1", Curve3DKind::FitSpline);
  line1->points = {{-60.0, 0.0, 0.0}, {60.0, 0.0, 0.0}};
  state.document->AddFeature(std::move(line1));
  const uint64_t c1Id = state.document->GetFeature(0)->GetId();
  state.document->AddFeature(std::make_unique<PipeFeature>(
      "P1", c1Id, 25.4, 2.0, ExtrudeMode::NewBody));
  const uint64_t p1Id = state.document->GetFeature(1)->GetId();
  auto line2 = std::make_unique<CurveFeature>("C2", Curve3DKind::FitSpline);
  line2->points = {{0.0, 0.0, 0.0}, {0.0, 60.0, 0.0}};
  state.document->AddFeature(std::move(line2));
  const uint64_t c2Id = state.document->GetFeature(2)->GetId();
  state.document->AddFeature(std::make_unique<PipeFeature>(
      "P2", c2Id, 25.4, 2.0, ExtrudeMode::NewBody));
  const uint64_t p2Id = state.document->GetFeature(3)->GetId();
  auto cope =
      std::make_unique<CopeFeature>("Cope", p2Id, std::vector<uint64_t>{p1Id});
  cope->gap = 0.05;
  state.document->AddFeature(std::move(cope));
  REQUIRE(state.document->Regenerate());

  ui::AddAssembly(state, "Rig");
  Occurrence oBox;
  oBox.name = "Box";
  oBox.partId = boxPart;
  oBox.fixed = true;
  const uint64_t idBox = state.assembly->AddOccurrence(oBox);

  Occurrence oImp;
  oImp.name = "Step";
  oImp.partId = stepPart;
  oImp.position = glm::dvec3(20.0, 10.0, 12.5); // bottom at z=10, x=10..30
  const uint64_t idImp = state.assembly->AddOccurrence(oImp);

  Occurrence oTube;
  oTube.name = "Tube";
  oTube.partId = tubePart;
  oTube.position = glm::dvec3(0.0, 100.0, 0.0);
  const uint64_t idTube = state.assembly->AddOccurrence(oTube);

  Connector cBox;
  cBox.occurrenceId = idBox;
  const ui::FaceAtPointResult topHit =
      ui::FaceAtPoint(state, cBox, glm::dvec3(20.0, 10.0, 10.0));
  REQUIRE(topHit.face.IsSet());
  CHECK(topHit.why.empty());

  // Off-part refusal names nearest named face and distance.
  const ui::FaceAtPointResult miss =
      ui::FaceAtPoint(state, cBox, glm::dvec3(60.0, 10.0, 5.0));
  CHECK_FALSE(miss.face.IsSet());
  CHECK(miss.why.find("nearest is") != std::string::npos);
  CHECK(miss.why.find("20.000 mm") != std::string::npos);

  // Edge hit refuses without `toward` naming multiple faces, resolves with it.
  const ui::FaceAtPointResult edgeAmb =
      ui::FaceAtPoint(state, cBox, glm::dvec3(40.0, 10.0, 10.0));
  CHECK_FALSE(edgeAmb.face.IsSet());
  CHECK(edgeAmb.candidates.size() >= 2);
  CHECK(edgeAmb.why.find("toward") != std::string::npos);

  const ui::FaceAtPointResult edgeTop = ui::FaceAtPoint(
      state, cBox, glm::dvec3(40.0, 10.0, 10.0), glm::dvec3(0.0, 0.0, 1.0));
  REQUIRE(edgeTop.face.IsSet());
  CHECK(edgeTop.face.name == topHit.face.name);

  // Joint mate auto-breaks an edge hit by facing the other side's leaf.
  Mate jm;
  jm.type = MateType::Fastened;
  jm.joint = MateJoint{JointKind::Weld, std::nullopt};
  jm.a.occurrenceId = idBox;
  jm.b.occurrenceId = idImp;
  ui::ResolveJointPointConnectors(state, jm, glm::dvec3(40.0, 10.0, 10.0),
                                  std::nullopt, glm::dvec3(20.0, 10.0, 10.0),
                                  std::nullopt);
  CHECK(jm.a.anchor.face.name == topHit.face.name);
  CHECK(jm.b.anchor.face.featureId == impId);
  REQUIRE(jm.b.anchor.facePrint.has_value());
  CHECK(jm.b.anchor.facePrint->shape == "plane");
  CHECK(jm.b.anchor.facePrint->element == jm.b.anchor.face.name);
  const attach::FaceGap g =
      attach::JointGap(jm, ui::FlattenActiveAssembly(state));
  REQUIRE(g.mm.has_value());
  CHECK_THAT(*g.mm, WithinAbs(0.0, 1e-4));

  // Cope-split tube face resolves through PipeFeature's createdBy id.
  Connector cTube;
  cTube.occurrenceId = idTube;
  const ui::FaceAtPointResult tubeHit =
      ui::FaceAtPoint(state, cTube, glm::dvec3(0.0, 140.0, 12.7));
  REQUIRE(tubeHit.face.IsSet());
  CHECK(tubeHit.face.featureId == p2Id);

  std::filesystem::remove(stepPath);
}

// An imported file of several solids is one feature's several bodies, their
// faces named by body ("12/b2/..."). A joint `add_mate` found touching on
// the second of them was refused as it was added -- "a side's face does not
// resolve to a connector frame" -- because the connector looked for the face
// on the FIRST body its feature made, and stopped there.
TEST_CASE("A joint on an imported part's second solid is added where the "
          "plan found it",
          "[assembly][attachment]") {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state, "Block");
  const uint64_t blockPart = state.parts[0].id;
  state.document->AddFeature(
      std::make_unique<BoxFeature>("Block", glm::vec3(0, 0, 0), 10, 10, 5));
  REQUIRE(state.document->Regenerate());

  // Two solids apart in one file: two bodies of one Import.
  const CADShape s1 =
      CADKernel::Instance().CreateBox(glm::dvec3(0), glm::dvec3(20, 20, 5));
  const CADShape s2 = CADKernel::Instance().CreateBox(glm::dvec3(50, 0, 0),
                                                      glm::dvec3(20, 20, 5));
  const std::filesystem::path stepPath =
      std::filesystem::temp_directory_path() /
      "designer_test_joint_second_solid.step";
  REQUIRE(CADKernel::Instance().SaveSTEP(stepPath.string(), {s1, s2}));
  const uint64_t stepPart = state.parts[ui::AddPart(state, "Imported")].id;
  state.document->AddFeature(
      std::make_unique<ImportFeature>("Kit", stepPath.string()));
  REQUIRE(state.document->Regenerate());
  std::filesystem::remove(stepPath);
  REQUIRE(state.document->GetBodies().size() == 2);
  // The second body's top, in the part's frame: where the block goes.
  const Body& second = state.document->GetBodies()[1];
  REQUIRE(second.createdBy == state.document->GetBodies()[0].createdBy);
  glm::dvec3 lo, hi;
  second.shape.GetBoundingBox(lo, hi);

  ui::AddAssembly(state, "Rig");
  Occurrence oKit;
  oKit.name = "Kit";
  oKit.partId = stepPart;
  oKit.fixed = true;
  const uint64_t idKit = state.assembly->AddOccurrence(oKit);
  Occurrence oBlock;
  oBlock.name = "Block";
  oBlock.partId = blockPart;
  oBlock.position =
      glm::dvec3(0.5 * (lo.x + hi.x) - 5.0, 0.5 * (lo.y + hi.y) - 5.0, hi.z);
  const uint64_t idBlock = state.assembly->AddOccurrence(oBlock);

  Mate asked;
  asked.type = MateType::Fastened;
  asked.joint = MateJoint{JointKind::Weld, std::nullopt};
  asked.a.occurrenceId = idKit;
  asked.b.occurrenceId = idBlock;
  const ui::TouchingPlan plan = ui::PlanJointWhereTouching(state, asked, false);
  INFO(plan.why);
  REQUIRE(plan.chosen.size() == 1);
  // Found on the second solid...
  REQUIRE(second.elementMap.Resolve(plan.chosen[0].a.name).has_value());
  // ...and added there, holding the block where it stands.
  std::string why;
  const std::vector<uint64_t> ids =
      ui::AddJointsWhereTouching(state, asked, plan, &why);
  INFO(why);
  REQUIRE(ids.size() == 1);
  const Mate* made = state.assembly->FindMateById(ids[0]);
  REQUIRE(made != nullptr);
  CHECK(made->error.empty());
  CHECK(glm::length(glm::dvec3(state.assembly->FindById(idBlock)->position) -
                    glm::dvec3(oBlock.position)) < 1e-6);

  // A face no body of the import has is still refused, naming it.
  Mate gone = asked;
  gone.a.anchor.face = ElementRef{second.createdBy, "999/b7/face0"};
  gone.b.anchor.face = plan.chosen[0].b;
  why.clear();
  CHECK(ui::AddJointMates(state, {gone}, &why).empty());
  CHECK_THAT(why, Catch::Matchers::ContainsSubstring("999/b7/face0"));
  CHECK_THAT(why, Catch::Matchers::ContainsSubstring("not found"));
}

TEST_CASE("Joining sets pairs leaves, enforces per_body, refuses same "
          "placement, and adds in one undo",
          "[assembly][attachment]") {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state, "Tube");
  const uint64_t tubePart = state.parts[0].id;
  state.document->AddFeature(
      std::make_unique<BoxFeature>("Tube", glm::vec3(0, 0, 0), 120, 20, 20));
  REQUIRE(state.document->Regenerate());

  const uint64_t tabPart = state.parts[ui::AddPart(state, "Tab")].id;
  state.document->AddFeature(
      std::make_unique<BoxFeature>("Tab", glm::vec3(0, 0, 0), 20, 20, 5));
  REQUIRE(state.document->Regenerate());

  // Two-body tab: EarA (x=0..15) and EarB (x=30..45) in the same part.
  const uint64_t twoBodyPart = state.parts[ui::AddPart(state, "TwoEars")].id;
  state.document->AddFeature(
      std::make_unique<BoxFeature>("EarA", glm::vec3(0, 0, 0), 15, 20, 5));
  state.document->AddFeature(
      std::make_unique<BoxFeature>("EarB", glm::vec3(30, 0, 0), 15, 20, 5));
  REQUIRE(state.document->Regenerate());

  const uint64_t railsPart = state.parts[ui::AddPart(state, "Rails")].id;
  state.document->AddFeature(
      std::make_unique<BoxFeature>("RailL", glm::vec3(0, 0, 0), 20, 20, 20));
  state.document->AddFeature(
      std::make_unique<BoxFeature>("RailR", glm::vec3(30, 0, 0), 20, 20, 20));
  REQUIRE(state.document->Regenerate());

  const uint64_t barPart = state.parts[ui::AddPart(state, "Bar")].id;
  state.document->AddFeature(
      std::make_unique<BoxFeature>("Bar", glm::vec3(0, 0, 0), 40, 20, 5));
  REQUIRE(state.document->Regenerate());

  // Sub-assembly holding two touching parts inside one placement.
  const uint64_t subAsm = state.parts[ui::AddAssembly(state, "SubUnit")].id;
  Occurrence st;
  st.name = "SubTube";
  st.partId = tubePart;
  st.fixed = true;
  state.assembly->AddOccurrence(st);
  Occurrence sb;
  sb.name = "SubTab";
  sb.partId = tabPart;
  sb.position = glm::dvec3(20, 0, 20);
  state.assembly->AddOccurrence(sb);

  ui::AddAssembly(state, "Main");
  const auto place = [&](const std::string& name, uint64_t docId,
                         glm::dvec3 pos, bool fixed = false,
                         OccurrenceRef refKind = OccurrenceRef::Part) {
    Occurrence o;
    o.name = name;
    o.partId = docId;
    o.refKind = refKind;
    o.position = pos;
    o.fixed = fixed;
    return state.assembly->AddOccurrence(o);
  };
  const uint64_t idTube = place("Tube", tubePart, {0, 0, 0}, true);
  const uint64_t idTab1 = place("Tab1", tabPart, {10, 0, 20});
  const uint64_t idTab2 = place("Tab2", tabPart, {50, 0, 20});
  const uint64_t idTabOff = place("TabOff", tabPart, {80, 0, 20.2});
  const uint64_t idEars = place("Ears", twoBodyPart, {105, 0, 20});
  const uint64_t idRails = place("Rails", railsPart, {0, 100, 0}, true);
  const uint64_t idBar = place("Bar", barPart, {5, 100, 20});
  const uint64_t idUnit =
      place("Unit", subAsm, {0, -100, 0}, true, OccurrenceRef::Assembly);

  const auto leaves = ui::FlattenActiveAssembly(state);
  const std::vector<attach::LeafRef> tubes{{idTube, {}}};
  const std::vector<attach::LeafRef> tabs{
      {idTab1, {}}, {idTab2, {}}, {idTabOff, {}}};

  // Tabs onto tubes: two touch, one is 0.2 mm apart.
  const attach::JoinPlan setPlan = attach::PlanJoinSets(
      *state.assembly, leaves, tabs, tubes, /*all=*/false, /*perBody=*/false);
  CHECK(setPlan.mates.size() == 2);
  REQUIRE(setPlan.apart.size() == 1);
  CHECK(setPlan.apart[0].path == "TabOff");
  CHECK(setPlan.apart[0].nearestPath == "Tube");
  REQUIRE(setPlan.apart[0].gapMm.has_value());
  CHECK_THAT(*setPlan.apart[0].gapMm, WithinAbs(0.2, 1e-3));

  // Two-body tab: EarA touches Tube, EarB misses Tube.
  const attach::JoinPlan noPerBody =
      attach::PlanJoinSets(*state.assembly, leaves, {{idEars, {}}}, tubes,
                           /*all=*/false, /*perBody=*/false);
  CHECK(noPerBody.mates.size() == 1);
  CHECK(noPerBody.apart.empty());

  const attach::JoinPlan perBody =
      attach::PlanJoinSets(*state.assembly, leaves, {{idEars, {}}}, tubes,
                           /*all=*/false, /*perBody=*/true);
  CHECK(perBody.mates.size() == 1);
  REQUIRE(perBody.apart.size() == 1);
  CHECK(perBody.apart[0].body == "EarB");
  CHECK(perBody.apart[0].nearestPath == "Tube");

  // b omitted pairs a with itself; alike stays unjoined until all=true.
  const attach::JoinPlan selfPlan = attach::PlanJoinSets(
      *state.assembly, leaves, {{idTube, {}}, {idTab1, {}}, {idTab2, {}}}, {},
      /*all=*/false, /*perBody=*/false);
  CHECK(selfPlan.mates.size() == 2);

  const attach::JoinPlan barPlan = attach::PlanJoinSets(
      *state.assembly, leaves, {{idBar, {}}}, {{idRails, {}}},
      /*all=*/false, /*perBody=*/false);
  CHECK(barPlan.mates.empty());
  REQUIRE(barPlan.alike.size() == 1);
  CHECK(barPlan.alike[0].pairs.size() == 2);

  Mate tmpl;
  tmpl.type = MateType::Fastened;
  tmpl.joint = MateJoint{JointKind::Weld, std::nullopt};
  std::string why;
  const std::vector<uint64_t> added =
      ui::AddJointsFromPlan(state, tmpl, barPlan, /*includeAlike=*/true, &why);
  CHECK(why.empty());
  CHECK(added.size() == 2);
  CHECK(state.assembly->GetMates().size() == 2);
  REQUIRE(ui::UndoAssembly(state));
  CHECK(state.assembly->GetMates().empty());

  // Two touching parts inside one top-level placement: reported in
  // samePlacement (dry_run leaves document clean) and refused naming SubUnit.
  const attach::JoinPlan samePlan = attach::PlanJoinSets(
      *state.assembly, leaves, {{idUnit, {}}}, {}, /*all=*/false,
      /*perBody=*/false);
  REQUIRE(samePlan.samePlacement.size() == 1);
  CHECK(samePlan.samePlacement[0].documentId == subAsm);
  const std::string sameWhy =
      ui::SamePlacementSetRefusal(state, samePlan.samePlacement);
  CHECK(sameWhy.find("SubUnit") != std::string::npos);
  CHECK(state.assembly->GetMates().empty());
}
