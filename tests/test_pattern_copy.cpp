// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// A copy of another part's hole pattern
// (docs/modeling/holes-and-threads.md#a-copy-from-another-part): the copy
// lines up with its source by construction, regenerates with the source
// absent, and keeps up at the gates as a Derived copy does. Every alignment
// check measures the bores the regenerated parts have, placed as the pattern
// mate would place them -- never the pattern's own numbers.

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "core/Command.h"
#include "core/Document.h"
#include "core/ElementOrigin.h"
#include "core/Feature.h"
#include "core/features/DerivedFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/HoleFeature.h"
#include "core/features/HolePatternFeature.h"
#include "core/io/Serialization.h"
#include "ui/AppState.h"
#include "ui/DerivedActions.h"
#include "ui/DocumentSlots.h"

#include "TestIO.h"

#include <glm/gtc/matrix_transform.hpp>

#include <cstdlib>
#include <filesystem>
#include <map>
#include <memory>
#include <string>
#include <vector>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
namespace fs = std::filesystem;

namespace {

std::string FaceFacing(const Body& body, const glm::dvec3& n) {
  for (const auto& [idx, name] : body.elementMap.names) {
    glm::dvec3 c, nrm, u;
    if (body.shape.FacePlane(idx, c, nrm, u) && glm::dot(nrm, n) > 1 - 1e-9)
      return name;
  }
  return {};
}

struct Bore {
  glm::dvec3 point;
  glm::dvec3 axis;
};

// Every bore Hole `holeId` cut, by the pattern hole id in its name, as the
// kernel finds it, moved by `place`.
std::map<uint32_t, Bore> BoresOf(const Document& doc, uint64_t holeId,
                                 const glm::dmat4& place = glm::dmat4(1.0)) {
  std::map<uint32_t, Bore> out;
  for (const Body& b : doc.GetBodies())
    for (const auto& [idx, name] : b.elementMap.names) {
      const topo::ElementOrigin o = topo::DecodeElementName(name);
      if (!o.ok || o.madeBy != holeId || o.role != topo::ElementRole::Bore)
        continue;
      glm::dvec3 origin, axis, x;
      REQUIRE(b.shape.FaceAxis(idx, origin, axis, x));
      out[o.entity] = {glm::dvec3(place * glm::dvec4(origin, 1.0)),
                       glm::normalize(glm::dmat3(place) * axis)};
    }
  return out;
}

double FromLine(const glm::dvec3& p, const Bore& b) {
  const glm::dvec3 v = p - b.point;
  return glm::length(v - glm::dot(v, b.axis) * b.axis);
}

uint64_t LastId(const Document& doc) {
  return doc.GetFeature(doc.FeatureCount() - 1)->GetId();
}

std::unique_ptr<HoleFeature> ThroughHoleOn(uint64_t pattern) {
  auto ho = std::make_unique<HoleFeature>("Holes", 0, HoleKind::Simple, 1, 1);
  ho->patternId = pattern;
  ho->fitKind = "normal";
  ho->through = true;
  return ho;
}

const glm::dmat4 kFlip = glm::scale(glm::dmat4(1.0), glm::dvec3(1, -1, -1));

// The placement of the copy's part that a fastened, flipped mate of the two
// joint frames gives, the source's part standing at `sourceAt`.
glm::dmat4 MatedPlacement(const glm::dmat4& sourceAt,
                          const HolePatternFeature& source,
                          const HolePatternFeature& copy) {
  return sourceAt * source.JointFrame() * kFlip *
         glm::inverse(copy.JointFrame());
}

// Every bore of the copy's Hole lies on its bore of the source's, the two
// parts placed as the mate places them.
void CheckAligned(const Document& a, uint64_t holeA, const Document& b,
                  uint64_t holeB, const glm::dmat4& placeB) {
  const auto ba = BoresOf(a, holeA);
  const auto bb = BoresOf(b, holeB, placeB);
  REQUIRE(!ba.empty());
  REQUIRE(ba.size() == bb.size());
  for (const auto& [id, bore] : ba) {
    INFO("hole " << id);
    REQUIRE(bb.count(id) == 1);
    CHECK_THAT(std::abs(glm::dot(bore.axis, bb.at(id).axis)),
               WithinAbs(1.0, 1e-9));
    CHECK_THAT(FromLine(bb.at(id).point, bore), WithinAbs(0.0, 1e-6));
  }
}

ui::AppState MakeState() {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state, "Tab");
  return state;
}

// A 60 x 40 x 6 plate in the active part with a pattern on its top face
// and a Hole on it. Returns {pattern id, hole id}.
std::pair<uint64_t, uint64_t> TabWithPattern(Document& doc) {
  doc.AddFeature(
      std::make_unique<BoxFeature>("Tab", glm::vec3(-30, -20, 0), 60, 40, 6));
  const uint64_t box = LastId(doc);
  auto hp = std::make_unique<HolePatternFeature>("Tab holes");
  hp->face = {box, FaceFacing(doc.GetBodies()[0], {0, 0, 1})};
  hp->points = {{-12, 4}, {12, 4}, {0, -9}};
  hp->pointExprs.assign(3, Vec2Exprs{});
  hp->origin[0] = 5;
  hp->origin[1] = -2;
  hp->rotationDeg = ExprValue(30.0);
  hp->thread = "M5";
  doc.AddFeature(std::move(hp));
  const uint64_t pat = LastId(doc);
  doc.AddFeature(ThroughHoleOn(pat));
  REQUIRE(doc.Regenerate());
  return {pat, LastId(doc)};
}

// A copy of `pattern` of part `source` on the BOTTOM face of a plate in the
// active part, with a Hole on it. Returns {copy id, hole id}.
std::pair<uint64_t, uint64_t> PanelWithCopy(ui::AppState& state,
                                            uint64_t source, uint64_t pattern,
                                            bool follow = true) {
  Document& doc = *state.document;
  doc.AddFeature(
      std::make_unique<BoxFeature>("Panel", glm::vec3(-40, -30, 0), 80, 60, 2));
  const uint64_t box = LastId(doc);
  auto hp = std::make_unique<HolePatternFeature>("Panel holes");
  hp->face = {box, FaceFacing(doc.GetBodies()[0], {0, 0, -1})};
  hp->origin[0] = -7;
  hp->origin[1] = 4;
  hp->rotationDeg = ExprValue(70.0);
  hp->facing = HolePatternFeature::Facing::Opposed;
  hp->follow = follow;
  REQUIRE(ui::PointPatternAt(state, *hp, source, pattern).empty());
  REQUIRE(state.commands->Execute(
      std::make_unique<AddFeatureCommand>(std::move(hp)), doc));
  const uint64_t copy = LastId(doc);
  REQUIRE(state.commands->Execute(
      std::make_unique<AddFeatureCommand>(ThroughHoleOn(copy)), doc));
  REQUIRE(doc.FindFeatureById(LastId(doc))->GetError().empty());
  return {copy, LastId(doc)};
}

const HolePatternFeature* PatternIn(const Document& doc, uint64_t id) {
  return dynamic_cast<const HolePatternFeature*>(doc.FindFeatureById(id));
}

// Moves point `i` of the active part's pattern `id` by `du` along u, as an
// edit does: one command, no gate.
void MovePoint(ui::AppState& state, uint64_t id, size_t i, double du) {
  size_t index = 0;
  auto* hp = dynamic_cast<HolePatternFeature*>(
      state.document->FindFeatureById(id, &index));
  REQUIRE(hp != nullptr);
  const nlohmann::json before = DocumentIO::FeatureToJson(*hp);
  HolePatternFeature changed = *hp;
  changed.points.at(i).x += du;
  REQUIRE(state.commands->Execute(
      std::make_unique<ModifyFeatureCommand>(
          index, before, DocumentIO::FeatureToJson(changed)),
      *state.document));
}

void MoveOrigin(ui::AppState& state, uint64_t id, double du) {
  size_t index = 0;
  auto* hp = dynamic_cast<HolePatternFeature*>(
      state.document->FindFeatureById(id, &index));
  REQUIRE(hp != nullptr);
  const nlohmann::json before = DocumentIO::FeatureToJson(*hp);
  HolePatternFeature changed = *hp;
  changed.origin[0] += du;
  REQUIRE(state.commands->Execute(
      std::make_unique<ModifyFeatureCommand>(
          index, before, DocumentIO::FeatureToJson(changed)),
      *state.document));
}

} // namespace

TEST_CASE("A pattern copy lines up with its source by construction",
          "[hole][pattern][links]") {
  ui::AppState state = MakeState();
  const uint64_t tab = state.parts[0].id;
  const auto [pat, holeA] = TabWithPattern(*state.document);
  ui::AddPart(state, "Panel");
  const auto [copy, holeB] = PanelWithCopy(state, tab, pat);
  const Document& tabDoc = *state.parts[0].doc;
  const Document& panel = *state.document;
  const auto* src = PatternIn(tabDoc, pat);
  const auto* cp = PatternIn(panel, copy);
  REQUIRE(cp->GetError().empty());
  CHECK(cp->thread == "M5");
  CHECK(cp->Holes().size() == 3);

  // Placed by the flipped, fastened mate of the two joint frames, with the
  // tab anywhere: every bore of the panel is on its bore of the tab.
  const glm::dmat4 tabAt =
      glm::rotate(glm::translate(glm::dmat4(1.0), glm::dvec3(10, -40, 300)),
                  0.7, glm::normalize(glm::dvec3(1, 2, 3)));
  const glm::dmat4 panelAt = MatedPlacement(tabAt, *src, *cp);
  const auto ba = BoresOf(tabDoc, holeA, tabAt);
  const auto bb = BoresOf(panel, holeB, panelAt);
  REQUIRE(ba.size() == 3);
  REQUIRE(bb.size() == 3);
  for (const auto& [id, bore] : ba) {
    INFO("hole " << id);
    CHECK_THAT(std::abs(glm::dot(bore.axis, bb.at(id).axis)),
               WithinAbs(1.0, 1e-9));
    CHECK_THAT(FromLine(bb.at(id).point, bore), WithinAbs(0.0, 1e-6));
  }
  // ...and the panel's face lies on the tab's: the bottom face of the panel
  // and the top face of the tab are one plane, facing each other.
  const glm::dvec3 tabZ = glm::dmat3(tabAt * src->JointFrame())[2];
  const glm::dvec3 panelZ = glm::dmat3(panelAt * cp->JointFrame())[2];
  CHECK_THAT(glm::dot(tabZ, panelZ), WithinAbs(-1.0, 1e-12));
}

TEST_CASE("A pattern copy on a Frame both parts carry lines up (facing same)",
          "[hole][pattern][links]") {
  ui::AppState state = MakeState();
  const uint64_t tab = state.parts[0].id;
  Document& a = *state.document;
  a.AddFeature(
      std::make_unique<BoxFeature>("Tab", glm::vec3(-30, -20, 0), 60, 40, 6));
  auto fa = std::make_unique<FrameFeature>("Joint", FrameKind::Explicit);
  fa->origin[0] = 0;
  fa->origin[1] = 0;
  fa->origin[2] = 6;
  fa->zAxis = {0, 0, 1};
  fa->xAxis = {1, 0, 0};
  a.AddFeature(std::move(fa));
  auto hp = std::make_unique<HolePatternFeature>("Tab holes");
  hp->frameId = LastId(a);
  hp->points = {{-10, 0}, {10, 3}};
  hp->pointExprs.assign(2, Vec2Exprs{});
  hp->origin[0] = 2;
  hp->rotationDeg = ExprValue(15.0);
  hp->thread = "M4";
  a.AddFeature(std::move(hp));
  const uint64_t pat = LastId(a);
  a.AddFeature(ThroughHoleOn(pat));
  const uint64_t holeA = LastId(a);
  REQUIRE(a.FindFeatureById(holeA)->GetError().empty());

  // The panel carries the SAME frame -- in the assembly they are one -- in
  // its own coordinates: here its frame stands at z = 6 too, so the panel
  // is modelled in place above the tab, at no placement.
  ui::AddPart(state, "Panel");
  Document& b = *state.document;
  b.AddFeature(
      std::make_unique<BoxFeature>("Panel", glm::vec3(-40, -30, 6), 80, 60, 2));
  auto fb = std::make_unique<FrameFeature>("Joint", FrameKind::Explicit);
  fb->origin[0] = 0;
  fb->origin[1] = 0;
  fb->origin[2] = 6;
  fb->zAxis = {0, 0, 1};
  fb->xAxis = {1, 0, 0};
  b.AddFeature(std::move(fb));
  auto cp = std::make_unique<HolePatternFeature>("Panel holes");
  cp->frameId = LastId(b);
  cp->origin[0] = 2;
  cp->rotationDeg = ExprValue(15.0);
  cp->facing = HolePatternFeature::Facing::Same;
  REQUIRE(ui::PointPatternAt(state, *cp, tab, pat).empty());
  b.AddFeature(std::move(cp));
  const uint64_t copy = LastId(b);
  b.AddFeature(ThroughHoleOn(copy));
  const uint64_t holeB = LastId(b);
  REQUIRE(b.FindFeatureById(holeB)->GetError().empty());
  // The copy's joint frame points out of the panel, down, toward the tab.
  CHECK_THAT(glm::dvec3(PatternIn(b, copy)->JointFrame()[2]).z,
             WithinAbs(-1.0, 1e-12));
  // The mate's placement is identity here, and the bores coincide there.
  const glm::dmat4 at =
      MatedPlacement(glm::dmat4(1.0), *PatternIn(a, pat), *PatternIn(b, copy));
  for (int c = 0; c < 4; c++)
    for (int r = 0; r < 4; r++)
      CHECK_THAT(at[c][r], WithinAbs(c == r ? 1.0 : 0.0, 1e-9));
  CheckAligned(a, holeA, b, holeB, at);
}

TEST_CASE("A pattern copy regenerates with its source absent and round-trips",
          "[hole][pattern][links]") {
  ui::AppState state = MakeState();
  const uint64_t tab = state.parts[0].id;
  const auto [pat, holeA] = TabWithPattern(*state.document);
  ui::AddPart(state, "Panel");
  const auto [copy, holeB] = PanelWithCopy(state, tab, pat);
  const nlohmann::json cj =
      DocumentIO::FeatureToJson(*state.document->FindFeatureById(copy));
  CHECK(cj.at("source") == nlohmann::json{{"part", tab}, {"pattern", pat}});
  CHECK(cj.at("facing") == "opposed");
  CHECK(cj.at("snapshot").at("thread") == "M5");
  CHECK(cj.at("snapshot").at("holes").size() == 3);
  CHECK_FALSE(cj.contains("points_mm"));
  CHECK_FALSE(cj.contains("thread"));
  CHECK(DocumentIO::FeatureToJson(*DocumentIO::FeatureFromJson(cj)) == cj);

  // The panel alone, read back from its own file: no tab anywhere. Written
  // as the golden vNEXT-hole-pattern-copy with LOBOLE_WRITE_GOLDEN set.
  const char* out = std::getenv("LOBOLE_WRITE_GOLDEN");
  const fs::path path =
      out ? fs::path(out) : fs::temp_directory_path() / "pattern-copy.json";
  REQUIRE(testio::Save(*state.document, path.string()));
  auto alone = testio::Load(path.string());
  REQUIRE(alone);
  for (const auto& f : alone->GetFeatures()) {
    INFO(f->GetName() << ": " << f->GetError());
    CHECK(f->GetError().empty());
  }
  if (!out) {
    std::error_code ec;
    fs::remove(path, ec);
  }
  const auto before = BoresOf(*state.document, holeB);
  const auto after = BoresOf(*alone, holeB);
  REQUIRE(after.size() == 3);
  for (const auto& [id, b] : before)
    CHECK_THAT(FromLine(after.at(id).point, b), WithinAbs(0.0, 1e-9));
}

TEST_CASE("A pattern copy refuses what it cannot be", "[hole][pattern]") {
  const nlohmann::json face = {{"face", {{"feature_id", 1}, {"element", "F"}}}};
  nlohmann::json j = {
      {"type", "HolePattern"}, {"name", "C"},
      {"anchor", face},        {"origin_mm", {0, 0}},
      {"rotation_deg", 0},     {"source", {{"part", 2}, {"pattern", 3}}}};
  SECTION("a layout beside a source") {
    for (const char* k : {"points_mm", "sketch_id", "thread"}) {
      nlohmann::json bad = j;
      bad[k] = std::string(k) == "points_mm" ? nlohmann::json::array({{0, 0}})
               : std::string(k) == "thread"  ? nlohmann::json("M5")
                                             : nlohmann::json(4);
      CHECK_THROWS_WITH(DocumentIO::FeatureFromJson(bad),
                        ContainsSubstring("refused beside source"));
    }
  }
  SECTION("an unknown facing, named with the two it takes") {
    nlohmann::json bad = j;
    bad["facing"] = "sideways";
    CHECK_THROWS_WITH(DocumentIO::FeatureFromJson(bad),
                      ContainsSubstring("accepted: opposed, same"));
  }
  SECTION("a face anchor with no origin_mm or rotation_deg") {
    for (const char* k : {"origin_mm", "rotation_deg"}) {
      nlohmann::json bad = j;
      bad.erase(k);
      CHECK_THROWS_WITH(DocumentIO::FeatureFromJson(bad),
                        ContainsSubstring(std::string("needs ") + k));
    }
  }
  SECTION("a Frame anchor with no facing") {
    nlohmann::json bad = j;
    bad["anchor"] = {{"frame", 5}};
    CHECK_THROWS_WITH(DocumentIO::FeatureFromJson(bad),
                      ContainsSubstring("needs facing"));
  }
  SECTION("a copy's keys on a pattern with no source") {
    nlohmann::json bad = j;
    bad.erase("source");
    bad["points_mm"] = {{0, 0}};
    bad["facing"] = "opposed";
    CHECK_THROWS_WITH(DocumentIO::FeatureFromJson(bad),
                      ContainsSubstring("belongs to a copy"));
  }
  SECTION("a source part without that pattern, and a cycle") {
    ui::AppState state = MakeState();
    const uint64_t tab = state.parts[0].id;
    const auto [pat, holeA] = TabWithPattern(*state.document);
    ui::AddPart(state, "Panel");
    HolePatternFeature hp("C");
    CHECK_THAT(ui::PointPatternAt(state, hp, tab, pat + 100),
               ContainsSubstring("it has: Tab holes"));
    const auto [copy, holeB] = PanelWithCopy(state, tab, pat);
    const uint64_t panel = state.parts[1].id;
    // The tab copying the panel's copy back closes a cycle.
    ui::SetActivePart(state, 0);
    HolePatternFeature back("Back");
    CHECK_THAT(ui::PointPatternAt(state, back, panel, copy),
               ContainsSubstring("would derive from"));
  }
}

TEST_CASE("A pattern copy keeps up at the gates; its source's origin is not a "
          "change",
          "[hole][pattern][links]") {
  ui::AppState state = MakeState();
  const uint64_t tab = state.parts[0].id;
  const auto [pat, holeA] = TabWithPattern(*state.document);
  ui::AddPart(state, "Panel");
  const auto [copy, holeB] = PanelWithCopy(state, tab, pat);
  const uint64_t panelId = state.parts[1].id;
  CHECK(ui::DerivedStale(state, *PatternIn(*state.document, copy)) ==
        std::optional<bool>{false});
  const auto before = BoresOf(*state.document, holeB);

  SECTION("a moved hole is retaken and the panel's bore follows") {
    ui::SetActivePart(state, 0);
    MovePoint(state, pat, 0, 3.0);
    const std::vector<ui::LinkUpdate> updates = ui::RefreshLinks(state, false);
    REQUIRE(updates.size() == 1);
    CHECK(updates[0].partId == panelId);
    CHECK(updates[0].features == std::vector<uint64_t>{copy});
    CHECK(updates[0].broken.empty());
    const Document& panel = *state.parts[1].doc;
    const auto after = BoresOf(panel, holeB);
    // Hole 0 moved 3 mm along the copy's joint X (the tab's u is the
    // copy's u); the others stayed.
    const glm::dvec3 x(PatternIn(panel, copy)->JointFrame()[0]);
    CHECK_THAT(FromLine(before.at(0).point + 3.0 * x, after.at(0)),
               WithinAbs(0.0, 1e-6));
    CHECK_THAT(FromLine(before.at(1).point, after.at(1)), WithinAbs(0.0, 1e-9));
    // Still lined up with the tab, placed by the mate.
    CheckAligned(*state.document, holeA, panel, holeB,
                 MatedPlacement(glm::dmat4(1.0),
                                *PatternIn(*state.document, pat),
                                *PatternIn(panel, copy)));
    // Taken: the next gate has nothing to take.
    CHECK(ui::RefreshLinks(state, false).empty());
  }
  SECTION("moving the source's origin is no change to the copy") {
    ui::SetActivePart(state, 0);
    MoveOrigin(state, pat, 6.0);
    CHECK(ui::RefreshLinks(state, false).empty());
    CHECK(ui::DerivedStale(state, *PatternIn(*state.parts[1].doc, copy),
                           state.parts[1].doc.get()) ==
          std::optional<bool>{false});
  }
  SECTION("follow off: stale with a reason, until update_derived") {
    REQUIRE(ui::SetDerivedFollow(state, copy, false).empty());
    ui::SetActivePart(state, 0);
    MovePoint(state, pat, 1, -2.0);
    CHECK(ui::RefreshLinks(state, false).empty());
    std::string why;
    const Document& panel = *state.parts[1].doc;
    CHECK(ui::DerivedStale(state, *PatternIn(panel, copy), &panel, &why) ==
          std::optional<bool>{true});
    CHECK_THAT(why, ContainsSubstring("has changed since it was taken"));
    CHECK(ui::StaleDerived(state, panel).size() == 1);
    ui::SetActivePart(state, 1);
    REQUIRE(ui::UpdateDerived(state, copy).empty());
    CHECK(ui::DerivedStale(state, *PatternIn(*state.document, copy)) ==
          std::optional<bool>{false});
    // Broken, it is a frozen copy: never stale, holes kept.
    ui::SetActivePart(state, 0);
    MovePoint(state, pat, 1, 5.0);
    ui::SetActivePart(state, 1);
    REQUIRE(ui::BreakDerivedLink(state, copy).empty());
    CHECK(ui::DerivedStale(state, *PatternIn(*state.document, copy)) ==
          std::optional<bool>{false});
    CHECK(PatternIn(*state.document, copy)->Holes().size() == 3);
  }
}

TEST_CASE("A copy of a copy reads stale while its source is behind",
          "[hole][pattern][links]") {
  ui::AppState state = MakeState();
  const uint64_t tab = state.parts[0].id;
  const auto [pat, holeA] = TabWithPattern(*state.document);
  ui::AddPart(state, "Spacer");
  const auto [mid, holeM] = PanelWithCopy(state, tab, pat, /*follow=*/false);
  const uint64_t spacer = state.parts[1].id;
  ui::AddPart(state, "Panel");
  const auto [end, holeE] = PanelWithCopy(state, spacer, mid);
  // The spacer's copy is (u, -v) of the tab's; the panel's, of the
  // spacer's, is the tab's own layout again.
  const auto* e = PatternIn(*state.document, end);
  const auto* a = PatternIn(*state.parts[0].doc, pat);
  for (size_t i = 0; i < a->Holes().size(); i++)
    CHECK_THAT(glm::distance(e->Holes()[i].uv, a->Holes()[i].uv),
               WithinAbs(0.0, 1e-12));

  ui::SetActivePart(state, 0);
  MovePoint(state, pat, 2, 1.0);
  ui::RefreshLinks(state, false); // the spacer does not follow
  std::string why;
  const Document& panel = *state.parts[2].doc;
  CHECK(ui::DerivedStale(state, *PatternIn(panel, end), &panel, &why) ==
        std::optional<bool>{true});
  CHECK_THAT(why, ContainsSubstring("is itself behind"));
}
