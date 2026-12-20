// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "TestIO.h"
#include "TestPaths.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/Measure.h"
#include "core/features/DraftFeature.h"
#include "core/features/ShellFeature.h" // ThinnestWall
#include "core/io/Serialization.h"
#include "remote/RemoteModeling.h"
#include "ui/AppState.h"
#include "ui/DocumentSlots.h"

#include <nlohmann/json.hpp>

#include <ShapeAnalysis_ShapeTolerance.hxx>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <numbers>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinRel;

namespace {
// The four vertical side faces of a box (normal in the XY plane, i.e. not a
// top/bottom cap) — those are the ones a +Z draft can taper.
std::vector<std::string> SideFaces(const Body& b) {
  std::vector<std::string> out;
  for (const auto& [idx, name] : b.elementMap.names) {
    glm::dvec3 c, n, u;
    if (b.shape.FacePlane(idx, c, n, u) && std::abs(n.z) < 0.5)
      out.push_back(name);
  }
  std::sort(out.begin(), out.end());
  return out;
}
} // namespace

TEST_CASE("Draft tapers a box's side faces (volume drops)", "[draft]") {
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("B", glm::vec3(0), 10, 10, 10));
  const uint64_t id = doc.GetFeature(0)->GetId();
  const double before = doc.GetBodies()[0].shape.Volume();

  std::vector<ElementRef> refs;
  for (const std::string& f : SideFaces(doc.GetBodies()[0]))
    refs.push_back(ElementRef{id, f});
  REQUIRE(refs.size() == 4);
  doc.AddFeature(
      std::make_unique<DraftFeature>("Taper", id, refs, 5.0, PlaneType::XY));
  REQUIRE(doc.GetBodies().size() == 1);
  const double after = doc.GetBodies()[0].shape.Volume();
  CHECK(after < before);       // tapered inward going up
  CHECK(after > before * 0.6); // 5-degree taper, not collapsed
}

// The angle is the contract, so it is measured, not inferred from a volume
// that merely went down: every drafted face stands at 90 - 5 degrees to the
// top cap, by the measure tool, leaning in (its normal has a +Z component,
// so the part narrows going up the pull), and the solid is exactly the
// frustum a 5-degree taper from a 10 mm square at the neutral plane makes.
TEST_CASE("Draft turns each face by its angle as measured", "[draft]") {
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("B", glm::vec3(0), 10, 10, 10));
  const uint64_t id = doc.GetFeature(0)->GetId();
  std::vector<ElementRef> refs;
  for (const std::string& f : SideFaces(doc.GetBodies()[0]))
    refs.push_back(ElementRef{id, f});
  REQUIRE(refs.size() == 4);
  doc.AddFeature(
      std::make_unique<DraftFeature>("Taper", id, refs, 5.0, PlaneType::XY));
  REQUIRE(doc.Regenerate());
  const Body& b = doc.GetBodies()[0];

  ElementRef top;
  std::vector<ElementRef> sides;
  for (const auto& [idx, name] : b.elementMap.names) {
    glm::dvec3 c, n, u;
    if (!b.shape.FacePlane(idx, c, n, u))
      continue;
    if (n.z > 0.99f)
      top = ElementRef{b.createdBy, name};
    else if (std::abs(n.z) < 0.5f) {
      sides.push_back(ElementRef{b.createdBy, name});
      INFO("side normal " << n.x << " " << n.y << " " << n.z);
      CHECK(n.z > 0.0f); // leaning in: the part narrows going up
    }
  }
  REQUIRE(top.IsSet());
  REQUIRE(sides.size() == 4);
  for (const ElementRef& s : sides) {
    const auto a = Measure::Angle(doc.GetBodies(), s, top);
    REQUIRE(a.has_value());
    CHECK_THAT(a->degrees, Catch::Matchers::WithinAbs(85.0, 1e-6));
  }
  const double inset = 10.0 * std::tan(5.0 * std::numbers::pi / 180.0);
  const double a1 = 100.0, a2 = (10.0 - 2.0 * inset) * (10.0 - 2.0 * inset);
  const double frustum = 10.0 / 3.0 * (a1 + a2 + std::sqrt(a1 * a2));
  CHECK_THAT(b.shape.Volume(), WithinRel(frustum, 1e-6));
}

TEST_CASE("Draft rejects a cap face perpendicular to the pull", "[draft]") {
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("B", glm::vec3(0), 10, 10, 10));
  const uint64_t id = doc.GetFeature(0)->GetId();
  // Find the +Z top cap.
  std::string cap;
  for (const auto& [idx, name] : doc.GetBodies()[0].elementMap.names) {
    glm::dvec3 c, n, u;
    if (doc.GetBodies()[0].shape.FacePlane(idx, c, n, u) && n.z > 0.9)
      cap = name;
  }
  doc.AddFeature(std::make_unique<DraftFeature>(
      "Bad", id, std::vector<ElementRef>{ElementRef{id, cap}}, 5.0,
      PlaneType::XY));
  CHECK_FALSE(doc.Regenerate());
  CHECK(!doc.GetFeature(1)->GetError().empty());
}

TEST_CASE("Draft errors on a missing body and round-trips (v22)", "[draft]") {
  Document doc;
  doc.AddFeature(std::make_unique<DraftFeature>(
      "Bad", 999, std::vector<ElementRef>{ElementRef{999, "x"}}, 5.0,
      PlaneType::XY));
  CHECK_FALSE(doc.Regenerate());
  CHECK(!doc.GetFeature(0)->GetError().empty());

  Document doc2;
  doc2.AddFeature(std::make_unique<BoxFeature>("B", glm::vec3(0), 8, 8, 8));
  const uint64_t id = doc2.GetFeature(0)->GetId();
  const std::string f = SideFaces(doc2.GetBodies()[0]).front();
  doc2.AddFeature(std::make_unique<DraftFeature>(
      "D", id, std::vector<ElementRef>{ElementRef{id, f}}, 3.0, PlaneType::XY));
  const double v = doc2.GetBodies()[0].shape.Volume();

  const auto path = std::filesystem::temp_directory_path() / "draft_rt.json";
  std::string error;
  REQUIRE(testio::Save(doc2, path.string()));
  auto loaded = testio::Load(path.string());
  REQUIRE(loaded != nullptr);
  auto* rt = dynamic_cast<DraftFeature*>(loaded->GetFeature(1));
  REQUIRE(rt != nullptr);
  CHECK(rt->bodyId == id);
  CHECK_THAT(loaded->GetBodies()[0].shape.Volume(), WithinRel(v, 1e-9));
  std::filesystem::remove(path);
}

// golden/v116-hem-inset: the wall's end face and the blank's end face below
// it are one plane, split by the bend's tangent line. Drafted alone about
// the YZ plane, the wall's end tilts and the blank's does not, and the edge
// between them is where the two planes meet, 99 mm away at the neutral
// plane: the builder put its vertices there and covered the distance with a
// tolerance of 1.3e154 mm, and BRepCheck passed the solid. Refused, naming
// the face it goes on into; the body is left as it was.
TEST_CASE("A draft of a face that goes on into an undrafted one is refused",
          "[draft]") {
  auto doc = testio::Load(std::string(TestSourceDir()) +
                          "/tests/golden/v116-hem-inset.json");
  REQUIRE(doc != nullptr);
  REQUIRE(doc->Regenerate());
  const double before = doc->GetBodies().at(0).shape.Volume();
  const std::vector<ElementRef> faces{{2, "3/f1/face1;M3"}, {2, "3/f1/face5"}};
  {
    const DraftFeature draft("Taper", 2, faces, 2.0, PlaneType::YZ);
    CHECK_THAT(draft.WhyRefusedOn(doc->GetBodies(), *doc),
               ContainsSubstring("into face '2/g2;M3;M3', which is not "
                                 "drafted"));
  }
  doc->AddFeature(
      std::make_unique<DraftFeature>("Taper", 2, faces, 2.0, PlaneType::YZ));
  CHECK_FALSE(doc->Regenerate());
  CHECK_THAT(doc->GetFeature(doc->FeatureCount() - 1)->GetError(),
             ContainsSubstring("goes on, on its own plane"));
  const Body& b = doc->GetBodies().at(0);
  CHECK(b.shape.Volume() == before);
  CHECK(ShapeAnalysis_ShapeTolerance().Tolerance(b.shape.GetShape(), 1) < 1e-6);
}

// A taper the builder leaves an invalid solid is refused by add_feature with
// the document unchanged, as a Fillet or Shell that does not build is
// (trial::TriedOnACopy, core/FeatureTrial.h). It was committed as a broken
// feature: the action matrix counted 424 such fails. The case is its own row:
// the hole-pattern golden's plate, four faces about the YZ plane, which the
// builder answers with intersecting wires.
TEST_CASE("add_feature refuses a Draft that leaves an invalid solid",
          "[draft]") {
  using nlohmann::json;
  auto loaded = DocumentIO::Load((std::filesystem::path(TestSourceDir()) /
                                  "tests" / "golden" / "v270-hole-pattern.json")
                                     .string());
  REQUIRE(loaded.has_value());
  ui::AppState state;
  state.document = std::move(*loaded);
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  Document& doc = *state.document;
  const size_t before = doc.FeatureCount();
  const uint64_t revision = doc.Revision();
  json faces = json::array();
  for (const char* e :
       {"2/cap0;M4", "2/cap1;M4", "2/g107674794;M7", "2/g3917612184"})
    faces.push_back({{"feature_id", 2}, {"element", e}});
  json params;
  params["feature"] = {{"type", "Draft"},       {"name", "Taper"},
                       {"body_id", 2},          {"angle_deg", 2.0},
                       {"neutral_plane", "yz"}, {"faces", faces}};
  remote::RpcParams p{params};
  std::string why;
  try {
    remote::HandleModelingRpc(state, doc, "add_feature", p);
  } catch (const std::exception& e) {
    why = e.what();
  }
  INFO(why);
  CHECK_THAT(why, ContainsSubstring("Draft refused: draft angle 2\u00b0 does "
                                    "not build: draft produced an invalid "
                                    "solid (intersecting wires)"));
  // With the angle that builds (docs/modeling/README.md#a-drafts-angle).
  CHECK_THAT(why, ContainsSubstring("the largest angle that builds is "));
  CHECK_THAT(why, ContainsSubstring("The document is unchanged"));
  CHECK(doc.FeatureCount() == before);
  CHECK(doc.Revision() == revision);
}

// A drafted face is the face it was, tilted: one input face that became one
// face keeps its name. The builder reports such a face both modified and
// generated, and read the second way every drafted face was renamed
// "<face>;G<draft>" -- a face appearance on it named no face any more (the
// action matrix's 2 deg drafts of the painted v164 golden's walls), as did
// anything else that follows a face through a modification. Faces the draft
// leaves alone keep their names too.
TEST_CASE("A drafted face keeps its name and its face appearance", "[draft]") {
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("B", glm::vec3(0), 10, 10, 10));
  Feature& box = *doc.GetFeature(0);
  const uint64_t id = box.GetId();
  const std::vector<std::string> sides = SideFaces(doc.GetBodies()[0]);
  REQUIRE(sides.size() == 4);
  FaceAppearance paint;
  paint.element = sides[0];
  paint.look.color = glm::vec3(0.6f, 0.1f, 0.1f);
  box.SetFaceAppearances({paint});
  doc.Regenerate();
  std::vector<std::string> before;
  for (const auto& [i, n] : doc.GetBodies()[0].elementMap.names)
    before.push_back(n);
  std::sort(before.begin(), before.end());

  std::vector<ElementRef> refs;
  for (const std::string& f : sides)
    refs.push_back(ElementRef{id, f});
  doc.AddFeature(
      std::make_unique<DraftFeature>("Taper", id, refs, 2.0, PlaneType::XY));
  REQUIRE(doc.GetFeature(1)->GetError().empty());
  std::vector<std::string> after;
  for (const auto& [i, n] : doc.GetBodies()[0].elementMap.names)
    after.push_back(n);
  std::sort(after.begin(), after.end());
  CHECK(after == before);
  CHECK(doc.GetFeature(0)->UnresolvedFaceLooks().empty());
  CHECK(doc.GetBodies()[0].faceAppearances.size() == 1);
}

// The Draft tool's default is derived from the body it tapers
// (docs/modeling/README.md#draft-default): a literal 5 deg moved a 100 mm
// bar's far face 8.7 mm, nearly its whole 10 mm wall.
TEST_CASE("The Draft default angle keeps the far face within a tenth of the "
          "wall",
          "[draft]") {
  Document doc;
  doc.AddFeature(
      std::make_unique<BoxFeature>("Bar", glm::dvec3(0), 10, 10, 100));
  const uint64_t id = doc.GetFeature(0)->GetId();
  const Body& bar = doc.GetBodies()[0];
  glm::dvec3 lo, hi;
  bar.shape.GetBoundingBox(lo, hi);
  REQUIRE_THAT(hi.z - lo.z, WithinRel(100.0, 1e-6));
  const auto wall = ThinnestWall(bar);
  REQUIRE(wall);
  CHECK_THAT(*wall, WithinRel(10.0, 1e-6));

  // Along the bar (pull +Z, reach 100): atan(1 / 100) = 0.57 deg -> 0.5.
  const auto along = DefaultDraftAngleDeg(bar, PlaneType::XY, wall);
  REQUIRE(along);
  CHECK_THAT(*along, WithinRel(0.5, 1e-12));
  // Across it (reach 10): atan(1 / 10) = 5.7 deg, capped at 2.
  const auto across = DefaultDraftAngleDeg(bar, PlaneType::XZ, wall);
  REQUIRE(across);
  CHECK(*across == kDraftDefaultMaxDeg);
  // No wall measured: its least extent stands in.
  const auto guessed = DefaultDraftAngleDeg(bar, PlaneType::XY, std::nullopt);
  REQUIRE(guessed);
  CHECK(*guessed == *along);

  // The default builds and moves the far face at most a tenth of the wall.
  std::vector<ElementRef> refs;
  for (const std::string& f : SideFaces(bar))
    refs.push_back(ElementRef{id, f});
  REQUIRE(refs.size() == 4);
  const double before = bar.shape.Volume();
  doc.AddFeature(
      std::make_unique<DraftFeature>("Taper", id, refs, *along, PlaneType::XY));
  const Feature* taper = doc.GetFeature(1);
  CHECK(taper->GetError().empty());
  CHECK(taper->GetWarning().empty());
  const double moved = 100.0 * std::tan(*along * std::numbers::pi / 180.0);
  CHECK(moved <= 0.1 * *wall);
  CHECK(doc.GetBodies()[0].shape.Volume() < before);
}
