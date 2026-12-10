// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Datums on datums (docs/modeling/README.md#datums-on-datums): a Frame
// through other Frames, and a DatumAxis, DatumPlane or Curve3D point on a
// Frame. Each case checks what the datum is FOR, through the pipeline: the
// sketch standing on the frame, the pipe along the curve, after a variable
// moved the Frame it stands on.

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "core/Document.h"
#include "core/features/CurveFeature.h"
#include "core/features/DatumAxisFeature.h"
#include "core/features/DatumPlaneFeature.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/PipeFeature.h"
#include "core/features/SketchFeature.h"
#include "core/io/Serialization.h"

#include <glm/glm.hpp>

#include <cmath>
#include <set>
#include <tuple>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
using nlohmann::json;

namespace {

// Adds a feature from its document JSON (the format under test) and returns
// its id.
uint64_t Add(Document& doc, json j) {
  if (!j.contains("name"))
    j["name"] = j.at("type").get<std::string>();
  doc.AddFeature(DocumentIO::FeatureFromJson(j));
  return doc.GetFeature(doc.FeatureCount() - 1)->GetId();
}

// A Frame whose origin is three expressions of the part's variables.
uint64_t AddPointFrame(Document& doc, const std::string& name,
                       const std::string& x, const std::string& y,
                       const std::string& z) {
  return Add(doc, {{"type", "Frame"},
                   {"name", name},
                   {"kind", "explicit"},
                   {"origin", {0.0, 0.0, 0.0}},
                   {"origin_expr", {x, y, z}}});
}

const FrameFeature& FrameOf(Document& doc, uint64_t id) {
  const auto* fr = dynamic_cast<const FrameFeature*>(doc.FindFeatureById(id));
  REQUIRE(fr != nullptr);
  return *fr;
}

void CheckVec(const glm::dvec3& got, const glm::dvec3& want,
              double tol = 1e-9) {
  CHECK_THAT(got.x, WithinAbs(want.x, tol));
  CHECK_THAT(got.y, WithinAbs(want.y, tol));
  CHECK_THAT(got.z, WithinAbs(want.z, tol));
}

std::pair<glm::dvec3, glm::dvec3> BoxOf(const Document& doc) {
  REQUIRE(doc.GetBodies().size() == 1);
  glm::dvec3 lo(0.0), hi(0.0);
  doc.GetBodies()[0].shape.GetBoundingBox(lo, hi, /*tight=*/true);
  return {lo, hi};
}

} // namespace

TEST_CASE("A Frame through two Frames follows either, and so does what "
          "stands on it",
          "[datum][datum_points]") {
  Document doc;
  doc.SetParameter("ax", "10");
  doc.SetParameter("bz", "0");
  const uint64_t a = AddPointFrame(doc, "hp_a", "ax", "0", "0");
  const uint64_t b = AddPointFrame(doc, "hp_b", "ax + 100", "0", "bz");
  const uint64_t axis = Add(doc, {{"type", "Frame"},
                                  {"name", "pivot"},
                                  {"kind", "through"},
                                  {"origin", {{"frame", a}}},
                                  {"toward", {{"frame", b}}},
                                  {"beside", {0.0, 50.0, 0.0}}});
  // A 4 x 4 square on the pivot frame's XY, extruded 2 along its Z: the
  // housing a wishbone's pivot axis carries.
  auto sk =
      std::make_unique<SketchFeature>("Housing", SketchPlane(PlaneType::XY));
  sk->planeRef = axis;
  sk->AddRectangle({-2.0, -2.0}, {2.0, 2.0});
  doc.AddFeature(std::move(sk));
  const uint64_t skId = doc.GetFeature(doc.FeatureCount() - 1)->GetId();
  doc.AddFeature(std::make_unique<ExtrudeFeature>("Boss", skId, 2.0,
                                                  ExtrudeMode::NewBody));
  REQUIRE(doc.Regenerate());

  const FrameFeature& pivot = FrameOf(doc, axis);
  CheckVec(pivot.Origin(), {10, 0, 0});
  CheckVec(pivot.ZAxis(), {1, 0, 0});
  CheckVec(pivot.XAxis(), {0, 1, 0}); // toward beside's side
  // The boss stands at hp_a, 2 along the axis.
  auto [lo, hi] = BoxOf(doc);
  CHECK_THAT(lo.x, WithinAbs(10.0, 1e-6));
  CHECK_THAT(hi.x, WithinAbs(12.0, 1e-6));

  // The first Frame moves: the origin goes with it.
  REQUIRE(doc.SetParameter("ax", "25"));
  CheckVec(FrameOf(doc, axis).Origin(), {25, 0, 0});
  std::tie(lo, hi) = BoxOf(doc);
  CHECK_THAT(lo.x, WithinAbs(25.0, 1e-6));

  // The second moves up: the axis tilts by atan(bz / 100), and the boss
  // with it -- what a 5 mm move at a pickup did not do before.
  REQUIRE(doc.SetParameter("bz", "5"));
  const glm::dvec3 want = glm::normalize(glm::dvec3(100, 0, 5));
  CheckVec(FrameOf(doc, axis).ZAxis(), want);
  // The boss is the 4 x 4 x 2 block on the tilted frame: its highest
  // corner, from the frame's own axes.
  const FrameFeature& tilted = FrameOf(doc, axis);
  std::tie(lo, hi) = BoxOf(doc);
  CHECK_THAT(hi.z,
             WithinAbs(tilted.Origin().z + 2.0 * std::abs(tilted.XAxis().z) +
                           2.0 * std::abs(tilted.YAxis().z) +
                           2.0 * std::max(0.0, tilted.ZAxis().z),
                       1e-6));
  CHECK(hi.z > 0.05); // and it is not where it was
  const double tiltDeg = glm::degrees(
      std::acos(glm::dot(FrameOf(doc, axis).ZAxis(), glm::dvec3(1, 0, 0))));
  CHECK_THAT(tiltDeg, WithinAbs(glm::degrees(std::atan(0.05)), 1e-9));
}

TEST_CASE("A Through frame's typed points take expressions",
          "[datum][datum_points]") {
  Document doc;
  doc.SetParameter("h", "30");
  const uint64_t f = Add(doc, {{"type", "Frame"},
                               {"kind", "through"},
                               {"origin", {1.0, 2.0, 3.0}},
                               {"toward", {1.0, 2.0, 0.0}},
                               {"toward_expr", {"", "", "h"}}});
  CheckVec(FrameOf(doc, f).ZAxis(), {0, 0, 1});
  // A refusal reads the points' values, not the numbers written beside
  // their texts: points typed wholly as expressions are not "coincident".
  const auto typed =
      DocumentIO::FeatureFromJson({{"type", "Frame"},
                                   {"name", "typed"},
                                   {"kind", "through"},
                                   {"origin", {0.0, 0.0, 0.0}},
                                   {"toward", {0.0, 0.0, 0.0}},
                                   {"toward_expr", {"", "", "h"}},
                                   {"beside", {0.0, 0.0, 0.0}},
                                   {"beside_expr", {"h", "", ""}}});
  CHECK(typed->WhyRefusedOn(doc.GetBodies(), doc).empty());
  REQUIRE(doc.SetParameter("h", "-30"));
  CheckVec(FrameOf(doc, f).ZAxis(), {0, 0, -1});
  CheckVec(FrameOf(doc, f).Origin(), {1, 2, 3});
}

TEST_CASE("A DatumAxis through two Frames follows them",
          "[datum][datum_points]") {
  Document doc;
  doc.SetParameter("lift", "0");
  const uint64_t a = AddPointFrame(doc, "inboard", "0", "0", "0");
  const uint64_t b = AddPointFrame(doc, "outboard", "0", "200", "lift");
  const uint64_t ax = Add(doc, {{"type", "DatumAxis"},
                                {"kind", "two_points"},
                                {"points", {{{"frame", a}}, {{"frame", b}}}}});
  const auto* da =
      dynamic_cast<const DatumAxisFeature*>(doc.FindFeatureById(ax));
  REQUIRE(da != nullptr);
  CheckVec(da->Direction(), {0, 1, 0});
  REQUIRE(doc.SetParameter("lift", "200"));
  CheckVec(da->Direction(), glm::normalize(glm::dvec3(0, 1, 1)));
  CheckVec(da->p1, {0, 200, 200}); // where it resolved, for the editor

  // A plane through three, one typed: it tilts with the Frame.
  const uint64_t pl = Add(
      doc, {{"type", "DatumPlane"},
            {"kind", "through_points"},
            {"points", {{{"frame", a}}, {{"frame", b}}, {100.0, 0.0, 0.0}}}});
  const auto* dp =
      dynamic_cast<const DatumPlaneFeature*>(doc.FindFeatureById(pl));
  REQUIRE(dp != nullptr);
  REQUIRE(dp->GetError().empty());
  CheckVec(glm::abs(dp->OutputPlane().GetNormal()),
           {0.0, std::sqrt(0.5), std::sqrt(0.5)});
}

TEST_CASE("A Curve3D point on a Frame moves the pipe along it",
          "[datum][datum_points][curve3d]") {
  Document doc;
  doc.SetParameter("node_z", "0");
  const uint64_t node = AddPointFrame(doc, "node", "100", "0", "node_z");
  const uint64_t path = Add(
      doc,
      {{"type", "Curve3D"},
       {"kind", "bent_path"},
       {"radius", 20.0},
       {"points", {{0.0, 0.0, 0.0}, {{"frame", node}}, {100.0, 100.0, 0.0}}}});
  doc.AddFeature(std::make_unique<PipeFeature>("Member", path, 10.0, 1.0));
  REQUIRE(doc.Regenerate());
  auto [lo, hi] = BoxOf(doc);
  CHECK_THAT(hi.z, WithinAbs(5.0, 1e-3)); // flat in z = 0, radius 5

  REQUIRE(doc.SetParameter("node_z", "40"));
  std::tie(lo, hi) = BoxOf(doc);
  CHECK(hi.z > 35.0); // the corner rose with its node (the bend rounds it)
  const auto* cv = dynamic_cast<const CurveFeature*>(doc.FindFeatureById(path));
  REQUIRE(cv != nullptr);
  CheckVec(cv->points[1], {100, 0, 40});
  CHECK(cv->Bends().size() == 1);
}

TEST_CASE("Points that do not span are refused, naming them",
          "[datum][datum_points]") {
  Document doc;
  const uint64_t a = AddPointFrame(doc, "hp_a", "0", "0", "0");
  const uint64_t b = AddPointFrame(doc, "hp_b", "10", "0", "0");

  SECTION("collinear") {
    auto f = DocumentIO::FeatureFromJson({{"type", "Frame"},
                                          {"name", "pivot"},
                                          {"kind", "through"},
                                          {"origin", {{"frame", a}}},
                                          {"toward", {{"frame", b}}},
                                          {"beside", {30.0, 0.0, 0.0}}});
    const std::string why = f->WhyRefusedOn(doc.GetBodies(), doc);
    CHECK_THAT(why, ContainsSubstring("one line") &&
                        ContainsSubstring("'hp_a'") &&
                        ContainsSubstring("'hp_b'") &&
                        ContainsSubstring("beside (30, 0, 0)"));
    // Committed anyway (a script's batch), regeneration says the same.
    doc.AddFeature(std::move(f));
    const Feature* added = doc.GetFeature(doc.FeatureCount() - 1);
    CHECK_THAT(added->GetError(), ContainsSubstring("one line"));
  }
  SECTION("coincident") {
    auto f = DocumentIO::FeatureFromJson(
        {{"type", "DatumAxis"},
         {"name", "axis"},
         {"kind", "two_points"},
         {"points", {{{"frame", a}}, {0.0, 0.0, 0.0}}}});
    CHECK_THAT(f->WhyRefusedOn(doc.GetBodies(), doc),
               ContainsSubstring("coincide") &&
                   ContainsSubstring("point 1 (frame 'hp_a'"));
  }
  SECTION("a Frame that comes later") {
    // A plane through hp_a, hp_b and a Frame added after it.
    const uint64_t plane = Add(
        doc, {{"type", "DatumPlane"},
              {"kind", "through_points"},
              {"points", {{{"frame", a}}, {{"frame", b}}, {0.0, 10.0, 0.0}}}});
    const uint64_t later = AddPointFrame(doc, "later", "0", "0", "10");
    size_t at = 0;
    const Feature* pl = doc.FindFeatureById(plane, &at);
    REQUIRE(pl != nullptr);
    json j = DocumentIO::FeatureToJson(*pl);
    j["points"][2] = {{"frame", later}};
    auto edit = DocumentIO::FeatureFromJson(j);
    edit->SetId(plane);
    CHECK_THAT(edit->WhyRefusedOn(doc.GetBodies(), doc),
               ContainsSubstring("'later' comes after this feature") &&
                   ContainsSubstring("hp_a") && ContainsSubstring("hp_b"));
    // And the regeneration, should it get in.
    doc.ReplaceFeature(at, std::move(edit));
    CHECK_THAT(doc.FindFeatureById(plane)->GetError(),
               ContainsSubstring("not an earlier Frame"));
  }
  SECTION("a feature that is no Frame") {
    const uint64_t ax = Add(doc, {{"type", "DatumAxis"}, {"kind", "global_z"}});
    auto f = DocumentIO::FeatureFromJson({{"type", "Frame"},
                                          {"name", "f"},
                                          {"kind", "through"},
                                          {"origin", {{"frame", ax}}},
                                          {"toward", {{"frame", b}}}});
    CHECK_THAT(f->WhyRefusedOn(doc.GetBodies(), doc),
               ContainsSubstring("is a DatumAxis, not a Frame"));
  }
}

TEST_CASE("Deleting a Frame a datum stands on stops it, naming the Frame",
          "[datum][datum_points]") {
  Document doc;
  const uint64_t a = AddPointFrame(doc, "hp_a", "0", "0", "0");
  const uint64_t b = AddPointFrame(doc, "hp_b", "0", "0", "10");
  const uint64_t f = Add(doc, {{"type", "Frame"},
                               {"name", "pivot"},
                               {"kind", "through"},
                               {"origin", {{"frame", a}}},
                               {"toward", {{"frame", b}}}});
  // The dependency graph has the edge: hp_b's first consumer is the pivot.
  size_t pivotAt = 0;
  REQUIRE(doc.FindFeatureById(f, &pivotAt) != nullptr);
  CHECK(doc.FirstConsumerIndex(b) == static_cast<int>(pivotAt));
  size_t at = 0;
  REQUIRE(doc.FindFeatureById(b, &at) != nullptr);
  doc.RemoveFeature(at);
  CHECK_FALSE(doc.Regenerate());
  CHECK_THAT(doc.FindFeatureById(f)->GetError(),
             ContainsSubstring("toward: frame " + std::to_string(b)) &&
                 ContainsSubstring("hp_a"));
}

TEST_CASE("Datum points round-trip, and the reader refuses what it would "
          "drop",
          "[datum][datum_points][serialization]") {
  const json through = {
      {"type", "Frame"},           {"name", "pivot"},
      {"kind", "through"},         {"origin", {{"frame", 3}}},
      {"toward", {1.0, 2.0, 3.0}}, {"toward_expr", {"a", "", ""}},
      {"beside", {{"frame", 4}}}};
  auto f = DocumentIO::FeatureFromJson(through);
  const json back = DocumentIO::FeatureToJson(*f);
  CHECK(back.at("origin") == json{{"frame", 3}});
  CHECK(back.at("beside") == json{{"frame", 4}});
  CHECK(back.at("toward_expr") == json{"a", "", ""});
  CHECK_FALSE(back.contains("origin_expr"));
  CHECK_FALSE(back.contains("z_axis"));
  std::set<uint64_t> refs;
  f->VisitFeatureRefs([&](uint64_t id) {
    if (id != 0)
      refs.insert(id);
  });
  CHECK(refs == std::set<uint64_t>{3, 4});

  const json curve = {{"type", "Curve3D"},
                      {"name", "path"},
                      {"kind", "fit_spline"},
                      {"points", {{0.0, 0.0, 0.0}, {{"frame", 7}}}},
                      {"points_expr", {{"w", "", ""}, {"", "", ""}}}};
  const json cback =
      DocumentIO::FeatureToJson(*DocumentIO::FeatureFromJson(curve));
  CHECK(cback.at("points")[1] == json{{"frame", 7}});
  CHECK(cback.at("points_expr")[0][0] == "w");

  const auto refusedWith = [](json j, const std::string& needle) {
    CHECK_THROWS_WITH(DocumentIO::FeatureFromJson(j),
                      ContainsSubstring(needle));
  };
  json j = through;
  j["origin_expr"] = {"x", "", ""};
  refusedWith(j, "takes no origin_expr");
  j = through;
  j["origin"] = {{"frame", "hp_a"}};
  refusedWith(j, "is a name");
  j = through;
  j["origin"] = {{"frame", 0}};
  refusedWith(j, "frame 0 is no frame");
  j = through;
  j["origin"] = {{"frame", 3}, {"at", 1}};
  refusedWith(j, "at");
  j = through;
  j["z_axis"] = {0.0, 0.0, 1.0};
  refusedWith(j, "takes no `z_axis`");
  j = through;
  j.erase("toward");
  refusedWith(j, "needs toward");
  j = curve;
  j["points_expr"][1] = {"q", "", ""};
  refusedWith(j, "stands on a frame");
  j = {{"type", "Frame"}, {"name", "f"}, {"kind", "sideways"}};
  refusedWith(j, "through");
}
