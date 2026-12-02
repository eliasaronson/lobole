// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "TestIO.h"
#include "TestPaths.h"
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "core/AssemblySolve.h"
#include "core/Attachment.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/Occurrence.h"
#include "core/features/FastenerFeature.h"
#include "core/features/SphericalFeatures.h"
#include "core/io/Serialization.h"

#include <glm/gtc/quaternion.hpp>

#include <filesystem>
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
                       std::vector<attach::LeafRef> only = {}) {
    return attach::Check(top, Flat(top), Asm(), ground, only);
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

Joint Weld(uint64_t occA, ElementRef faceA, uint64_t occB, ElementRef faceB,
           JointKind kind = JointKind::Weld) {
  Joint j;
  j.name = "Weld";
  j.kind = kind;
  j.a.occurrenceId = occA;
  j.a.anchor.face = faceA;
  j.b.occurrenceId = occB;
  j.b.anchor.face = faceB;
  return j;
}

// A screw pointing down -Z: its local +Z (the shank) turned onto world -Z.
const glm::dquat kDown = glm::angleAxis(glm::pi<double>(), glm::dvec3(1, 0, 0));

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
  a.AddJoint(Weld(t, Facing(*w.parts[tube], {0, 0, 1}), b,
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
  const uint64_t weld = a.AddJoint(Weld(tab, tabSide, frame, frameSide));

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
  a.RemoveJoint(weld);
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
  sub->AddJoint(Weld(t, Facing(*w.parts[tube], {0, 0, 1}), b,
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

TEST_CASE("Joints round-trip and refuse what they cannot be",
          "[assembly][attachment][io]") {
  Joint j = Weld(1, ElementRef{1, "1/face5"}, 2, ElementRef{1, "1/face4"},
                 JointKind::Clamp);
  j.id = 9;
  j.b.innerPath = {4, 5};
  const nlohmann::json json = DocumentIO::JointToJson(j);
  CHECK(json.at("kind") == "clamp");
  const Joint back = DocumentIO::JointFromJson(json);
  CHECK(back.kind == JointKind::Clamp);
  CHECK(back.b.innerPath == std::vector<uint64_t>{4, 5});
  CHECK(back.a.anchor.face.name == "1/face5");

  nlohmann::json bad = json;
  bad["kind"] = "glue";
  CHECK_THROWS_WITH(DocumentIO::JointFromJson(bad),
                    Catch::Matchers::ContainsSubstring(
                        "weld, braze, bond, press, clamp, clip"));
  bad = json;
  bad["a"]["anchor"] = {{"origin", true}};
  CHECK_THROWS_WITH(DocumentIO::JointFromJson(bad),
                    Catch::Matchers::ContainsSubstring("names a FACE"));

  // The golden carries both kinds of side.
  const std::filesystem::path golden = std::filesystem::path(TestSourceDir()) /
                                       "tests" / "golden" / "assembly" /
                                       "vNEXT-joints.json";
  auto doc = testio::LoadAssembly(golden.string());
  REQUIRE(doc);
  REQUIRE(doc->GetJoints().size() == 2);
  CHECK(doc->GetJoints()[0].kind == JointKind::Weld);
  CHECK(doc->GetJoints()[1].kind == JointKind::Bond);
  CHECK(doc->GetJoints()[1].b.innerPath == std::vector<uint64_t>{7});
  // A later id is never reused.
  CHECK(doc->AllocateId() >= 5);
}
