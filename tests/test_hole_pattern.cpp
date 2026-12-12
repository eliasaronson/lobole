// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// A joint's hole pattern and a Hole on it
// (docs/modeling/holes-and-threads.md#hole-patterns): every check reads the
// bores the regenerated part actually has, never the pattern's own numbers.

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "core/AssemblySolve.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/ElementOrigin.h"
#include "core/Feature.h"
#include "core/Occurrence.h"
#include "core/features/FrameFeature.h"
#include "core/features/HoleFeature.h"
#include "core/features/HolePatternFeature.h"
#include "core/features/PatternFeature.h"
#include "core/features/SketchFeature.h"
#include "core/io/Serialization.h"

#include <glm/gtc/matrix_transform.hpp>

#include <map>
#include <string>
#include <vector>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;

namespace {

// The name of `body`'s planar face whose outward normal is `n`.
std::string FaceFacing(const Body& body, const glm::dvec3& n) {
  for (const auto& [idx, name] : body.elementMap.names) {
    glm::dvec3 c, nrm, u;
    if (body.shape.FacePlane(idx, c, nrm, u) && glm::dot(nrm, n) > 1 - 1e-9)
      return name;
  }
  return {};
}

// A cylindrical face's name, any.
std::string CurvedFace(const Body& body) {
  for (const auto& [idx, name] : body.elementMap.names)
    if (body.shape.FaceIsCylinder(idx))
      return name;
  return {};
}

struct Bore {
  glm::dvec3 axisPoint; // where the axis meets z = 0 of `frame`
  glm::dvec3 axis;
  double radius = 0.0;
};

// Every bore `holeId` cut, by the pattern hole id in its name, as the
// kernel finds it: the cylinder's axis, measured.
std::map<uint32_t, Bore> BoresOf(const Document& doc, uint64_t holeId) {
  std::map<uint32_t, Bore> out;
  for (const Body& b : doc.GetBodies())
    for (const auto& [idx, name] : b.elementMap.names) {
      const topo::ElementOrigin o = topo::DecodeElementName(name);
      if (!o.ok || o.madeBy != holeId || o.role != topo::ElementRole::Bore)
        continue;
      glm::dvec3 origin, axis, x;
      REQUIRE(b.shape.FaceAxis(idx, origin, axis, x));
      Bore bore;
      bore.axis = glm::normalize(axis);
      bore.axisPoint = origin;
      out[o.entity] = bore;
    }
  return out;
}

// The distance from point `p` to the line through `a` along `d`.
double FromLine(const glm::dvec3& p, const glm::dvec3& a, const glm::dvec3& d) {
  const glm::dvec3 v = p - a;
  return glm::length(v - glm::dot(v, d) * d);
}

// A 60 x 40 x 6 plate centred on `at` in x and y, its top 6 above it, and
// its top face.
struct Plate {
  std::unique_ptr<Document> doc = std::make_unique<Document>();
  uint64_t box = 0;
  std::string top;
};
Plate MakePlate(glm::vec3 at = glm::vec3(0)) {
  Plate p;
  p.doc->AddFeature(std::make_unique<BoxFeature>(
      "Plate", at + glm::vec3(-30, -20, 0), 60, 40, 6));
  p.box = p.doc->GetFeature(0)->GetId();
  REQUIRE(p.doc->GetBodies().size() == 1);
  p.top = FaceFacing(p.doc->GetBodies()[0], {0, 0, 1});
  REQUIRE(!p.top.empty());
  return p;
}

std::unique_ptr<HolePatternFeature>
PointsPattern(const ElementRef& face, std::vector<glm::dvec2> pts,
              const std::string& thread = "M5") {
  auto hp = std::make_unique<HolePatternFeature>("Joint");
  hp->face = face;
  hp->points = std::move(pts);
  hp->pointExprs.assign(hp->points.size(), Vec2Exprs{});
  hp->thread = thread;
  return hp;
}

// A through Hole on pattern `pattern`, drilled for its thread at `kind`.
std::unique_ptr<HoleFeature> HoleOn(uint64_t pattern,
                                    const std::string& kind = "normal") {
  auto ho = std::make_unique<HoleFeature>("Holes", 0, HoleKind::Simple, 1, 1);
  ho->patternId = pattern;
  ho->fitKind = kind;
  ho->through = true;
  return ho;
}

uint64_t LastId(const Document& doc) {
  return doc.GetFeature(doc.FeatureCount() - 1)->GetId();
}

} // namespace

TEST_CASE("A Hole on a pattern cuts where the bores are measured",
          "[hole][pattern]") {
  Plate p = MakePlate();
  const std::vector<glm::dvec2> pts = {{-10, 5}, {10, 5}, {0, -8}};
  p.doc->AddFeature(PointsPattern({p.box, p.top}, pts));
  const uint64_t pat = LastId(*p.doc);
  const auto* hp =
      dynamic_cast<const HolePatternFeature*>(p.doc->FindFeatureById(pat));
  REQUIRE(hp != nullptr);
  REQUIRE(hp->GetError().empty());
  p.doc->AddFeature(HoleOn(pat));
  const uint64_t hole = LastId(*p.doc);
  const auto* ho =
      dynamic_cast<const HoleFeature*>(p.doc->FindFeatureById(hole));
  REQUIRE(ho->GetError().empty());

  // The joint frame of the top face: the part origin projected onto it, Z
  // out of the part, X the face's in-plane axis.
  const glm::dmat4& jf = hp->JointFrame();
  CHECK_THAT(glm::distance(glm::dvec3(jf[3]), glm::dvec3(0, 0, 6)),
             WithinAbs(0.0, 1e-9));
  CHECK_THAT(glm::dot(glm::dvec3(jf[2]), glm::dvec3(0, 0, 1)),
             WithinAbs(1.0, 1e-12));
  // The fit took the pattern's thread: an M5 normal clearance.
  CHECK(ho->FitThread() == "M5");
  CHECK_THAT(ho->diameter.value, WithinAbs(5.5, 1e-9));

  const auto bores = BoresOf(*p.doc, hole);
  REQUIRE(bores.size() == pts.size());
  for (size_t i = 0; i < pts.size(); i++) {
    INFO("hole " << i);
    REQUIRE(bores.count(static_cast<uint32_t>(i)) == 1);
    const Bore& b = bores.at(static_cast<uint32_t>(i));
    const glm::dvec3 want =
        glm::dvec3(jf * glm::dvec4(pts[i].x, pts[i].y, 0.0, 1.0));
    CHECK_THAT(FromLine(want, b.axisPoint, b.axis), WithinAbs(0.0, 1e-6));
    CHECK_THAT(std::abs(glm::dot(b.axis, glm::dvec3(0, 0, 1))),
               WithinAbs(1.0, 1e-9));
    // ... and it is the pattern's hole, as get_state reports it.
    CHECK_THAT(glm::distance(hp->Holes()[i].position, want),
               WithinAbs(0.0, 1e-9));
  }
  // Through the plate: three Ø5.5 bores 6 deep.
  CHECK_THAT(p.doc->GetBodies()[0].shape.Volume(),
             WithinAbs(60.0 * 40.0 * 6.0 - 3 * M_PI * 2.75 * 2.75 * 6.0, 1e-3));
}

TEST_CASE("A pattern's origin on a variable moves its holes",
          "[hole][pattern][variables]") {
  Plate p = MakePlate();
  p.doc->SetParameter("joint_u", "4");
  auto hp = PointsPattern({p.box, p.top}, {{0, 0}, {12, 0}});
  hp->originExpr[0] = "joint_u";
  hp->rotationDeg.expr = "90";
  p.doc->AddFeature(std::move(hp));
  const uint64_t pat = LastId(*p.doc);
  p.doc->AddFeature(HoleOn(pat));
  const uint64_t hole = LastId(*p.doc);
  const auto before = BoresOf(*p.doc, hole);
  REQUIRE(before.size() == 2);

  p.doc->SetParameter("joint_u", "9");
  REQUIRE(p.doc->Regenerate());
  const auto after = BoresOf(*p.doc, hole);
  REQUIRE(after.size() == 2);
  const auto* pf =
      dynamic_cast<const HolePatternFeature*>(p.doc->FindFeatureById(pat));
  const glm::dvec3 x(pf->AnchorFrame()[0]);
  const glm::dvec3 y(pf->AnchorFrame()[1]);
  for (uint32_t id : {0u, 1u}) {
    // Both holes moved 5 mm along the anchor's X; the second, turned 90
    // degrees, lies 12 mm along its Y.
    const glm::dvec3 moved = before.at(id).axisPoint + 5.0 * x;
    CHECK_THAT(FromLine(moved, after.at(id).axisPoint, after.at(id).axis),
               WithinAbs(0.0, 1e-6));
  }
  const glm::dvec3 d = after.at(1).axisPoint - after.at(0).axisPoint;
  CHECK_THAT(std::abs(glm::dot(d, y)), WithinAbs(12.0, 1e-6));
}

TEST_CASE("A pattern on the face its own holes pierce regenerates to the "
          "same holes, in the frame a joint mate stands on",
          "[hole][pattern][assembly]") {
  Plate p = MakePlate(glm::vec3(5, -3, 2));
  p.doc->AddFeature(PointsPattern({p.box, p.top}, {{-7, 3}, {8, -4}}));
  const uint64_t pat = LastId(*p.doc);
  p.doc->AddFeature(HoleOn(pat));
  const uint64_t hole = LastId(*p.doc);
  const auto first = BoresOf(*p.doc, hole);
  REQUIRE(first.size() == 2);
  REQUIRE(p.doc->Regenerate());
  const auto second = BoresOf(*p.doc, hole);
  REQUIRE(second.size() == 2);
  for (uint32_t id : {0u, 1u})
    CHECK_THAT(FromLine(first.at(id).axisPoint, second.at(id).axisPoint,
                        second.at(id).axis),
               WithinAbs(0.0, 1e-9));

  // The face the holes went through, mated as a joint: the connector's
  // frame is the pattern's anchor frame, though the face now has holes in
  // it (its name modified by the Hole, followed).
  const auto* hp =
      dynamic_cast<const HolePatternFeature*>(p.doc->FindFeatureById(pat));
  AssemblyDocument asmDoc;
  Occurrence occ;
  occ.name = "plate";
  occ.partId = 7;
  const uint64_t occId = asmDoc.AddOccurrence(occ);
  const assembly::PartResolver parts = [&](uint64_t id,
                                           uint64_t) -> const Document* {
    return id == 7 ? p.doc.get() : nullptr;
  };
  Mate mate;
  mate.joint.emplace();
  mate.a.occurrenceId = occId;
  mate.a.anchor.face = ElementRef{p.box, p.top};
  std::string why;
  const auto joint =
      assembly::MateConnectorFrame(mate, false, asmDoc, parts, &why);
  INFO(why);
  REQUIRE(joint.has_value());
  for (int c = 0; c < 4; c++)
    CHECK_THAT(glm::distance(glm::dvec3((*joint)[c]),
                             glm::dvec3(hp->AnchorFrame()[c])),
               WithinAbs(0.0, 1e-9));
}

TEST_CASE("A pattern's sketch layout is read in the anchor's frame",
          "[hole][pattern]") {
  Plate p = MakePlate();
  // A sketch on the top face, its own origin off the part origin.
  SketchPlane plane(glm::dvec3(5, 5, 6), glm::dvec3(0, 0, 1),
                    glm::dvec3(1, 0, 0));
  auto sk = std::make_unique<SketchFeature>("Centres", plane);
  sk->AddEntity(sketch::Point{glm::dvec2(-20, 0)});
  sk->AddEntity(sketch::Circle{glm::dvec2(15, 10), 2.0});
  p.doc->AddFeature(std::move(sk));
  const uint64_t skId = LastId(*p.doc);
  const auto* skf =
      dynamic_cast<const SketchFeature*>(p.doc->FindFeatureById(skId));
  const uint32_t pointId = sketch::EntityId(skf->entities[0]);
  const uint32_t circleId = sketch::EntityId(skf->entities[1]);
  auto hp = std::make_unique<HolePatternFeature>("Joint");
  hp->face = {p.box, p.top};
  hp->sketchId = skId;
  p.doc->AddFeature(std::move(hp));
  const uint64_t pat = LastId(*p.doc);
  const auto* pf =
      dynamic_cast<const HolePatternFeature*>(p.doc->FindFeatureById(pat));
  REQUIRE(pf->GetError().empty());
  REQUIRE(pf->Holes().size() == 2);
  // Ids are the sketch entities'; positions are where the sketch drew them.
  CHECK(pf->Holes()[0].id == pointId);
  CHECK(pf->Holes()[1].id == circleId);
  CHECK_THAT(glm::distance(pf->Holes()[0].position, glm::dvec3(-15, 5, 6)),
             WithinAbs(0.0, 1e-9));
  CHECK_THAT(glm::distance(pf->Holes()[1].position, glm::dvec3(20, 15, 6)),
             WithinAbs(0.0, 1e-9));

  auto ho = HoleOn(pat, "");
  ho->diameter = 3.0;
  p.doc->AddFeature(std::move(ho));
  const auto bores = BoresOf(*p.doc, LastId(*p.doc));
  CHECK(bores.count(pointId) == 1);
  CHECK(bores.count(circleId) == 1);
}

TEST_CASE("A pattern on a Frame drills along the frame's -Z",
          "[hole][pattern]") {
  Plate p = MakePlate();
  // A frame on the plate's side face at x = 30, Z out of the part.
  auto fr = std::make_unique<FrameFeature>("Side", FrameKind::Explicit);
  fr->origin[0] = 30;
  fr->origin[1] = 0;
  fr->origin[2] = 3;
  fr->zAxis = {1, 0, 0};
  fr->xAxis = {0, 1, 0};
  p.doc->AddFeature(std::move(fr));
  const uint64_t frame = LastId(*p.doc);
  auto hp = std::make_unique<HolePatternFeature>("Side joint");
  hp->frameId = frame;
  hp->points = {{-8, 0}, {8, 0}};
  hp->pointExprs.assign(2, Vec2Exprs{});
  p.doc->AddFeature(std::move(hp));
  const uint64_t pat = LastId(*p.doc);
  auto ho = HoleOn(pat, "");
  ho->through = false;
  ho->diameter = 2.0;
  ho->depth = 10.0;
  p.doc->AddFeature(std::move(ho));
  const uint64_t hole = LastId(*p.doc);
  REQUIRE(p.doc->FindFeatureById(hole)->GetError().empty());
  const auto bores = BoresOf(*p.doc, hole);
  REQUIRE(bores.size() == 2);
  for (const auto& [id, b] : bores) {
    CHECK_THAT(std::abs(b.axis.x), WithinAbs(1.0, 1e-9));
    const glm::dvec3 want(30, id == 0 ? -8 : 8, 3);
    CHECK_THAT(FromLine(want, b.axisPoint, b.axis), WithinAbs(0.0, 1e-6));
  }
}

TEST_CASE("A hole pattern refuses what it cannot stand on or name",
          "[hole][pattern]") {
  SECTION("a curved face") {
    Document doc;
    doc.AddFeature(std::make_unique<CylinderFeature>(
        "Rod", glm::dvec3(0), glm::dvec3(0, 0, 1), 5.0, 20.0));
    REQUIRE(doc.GetBodies().size() == 1);
    const std::string side = CurvedFace(doc.GetBodies()[0]);
    REQUIRE(!side.empty());
    doc.AddFeature(PointsPattern({doc.GetFeature(0)->GetId(), side}, {{0, 0}}));
    CHECK_THAT(doc.GetFeature(1)->GetError(),
               ContainsSubstring("is cylindrical"));
  }
  SECTION("both a sketch and points, or neither") {
    nlohmann::json j = {{"type", "HolePattern"},
                        {"name", "P"},
                        {"anchor", {{"frame", 3}}},
                        {"sketch_id", 4},
                        {"points_mm", {{0, 0}}}};
    CHECK_THROWS_WITH(DocumentIO::FeatureFromJson(j),
                      ContainsSubstring("not both"));
    j.erase("sketch_id");
    j.erase("points_mm");
    CHECK_THROWS_WITH(DocumentIO::FeatureFromJson(j),
                      ContainsSubstring("names its holes"));
  }
  SECTION("two holes on one centre, and a thread the table lacks") {
    Plate p = MakePlate();
    p.doc->AddFeature(PointsPattern({p.box, p.top}, {{1, 1}, {1, 1}}));
    CHECK_THAT(p.doc->GetFeature(1)->GetError(),
               ContainsSubstring("same centre"));
    Plate q = MakePlate();
    q.doc->AddFeature(PointsPattern({q.box, q.top}, {{1, 1}}, "M7.3"));
    CHECK_THAT(q.doc->GetFeature(1)->GetError(), ContainsSubstring("M7.3"));
  }
  SECTION("a hole's fit.thread against the pattern's") {
    Plate p = MakePlate();
    p.doc->AddFeature(PointsPattern({p.box, p.top}, {{0, 0}}, "M5"));
    auto ho = HoleOn(LastId(*p.doc));
    ho->fitThread = "M6";
    p.doc->AddFeature(std::move(ho));
    CHECK_THAT(p.doc->GetFeature(2)->GetError(),
               ContainsSubstring("which is M5"));
  }
  SECTION("a Pattern or a Mirror of it") {
    Plate p = MakePlate();
    p.doc->AddFeature(PointsPattern({p.box, p.top}, {{0, 0}}));
    const uint64_t pat = LastId(*p.doc);
    auto rep =
        std::make_unique<PatternFeature>("Rep", PatternKind::Linear, pat);
    rep->count = 2;
    rep->spacing = 10.0;
    const std::string why = rep->WhyRefusedOn(p.doc->GetBodies(), *p.doc);
    CHECK_THAT(why, ContainsSubstring("its layout is its own points"));
    p.doc->AddFeature(std::move(rep));
    CHECK_THAT(p.doc->GetFeature(2)->GetError(),
               ContainsSubstring("its layout is its own points"));
  }
}

TEST_CASE("A hole pattern and a hole on it round-trip", "[hole][pattern]") {
  Plate p = MakePlate();
  p.doc->SetParameter("pitch", "14");
  auto hp = PointsPattern({p.box, p.top}, {{0, 0}, {14, 0}});
  hp->pointExprs[1][0] = "pitch";
  hp->origin[1] = 3.0;
  hp->rotationDeg = 30.0;
  p.doc->AddFeature(std::move(hp));
  const uint64_t pat = LastId(*p.doc);
  p.doc->AddFeature(HoleOn(pat, "close"));
  const nlohmann::json pj = DocumentIO::FeatureToJson(*p.doc->GetFeature(1));
  const nlohmann::json hj = DocumentIO::FeatureToJson(*p.doc->GetFeature(2));
  CHECK(pj.at("points_mm_expr")[1][0] == "pitch");
  CHECK(pj.at("thread") == "M5");
  CHECK(hj.at("pattern") == pat);
  CHECK_FALSE(hj.contains("sketch_id"));
  CHECK(hj.at("fit") == nlohmann::json{{"kind", "close"}});
  CHECK(DocumentIO::FeatureToJson(*DocumentIO::FeatureFromJson(pj)) == pj);
  CHECK(DocumentIO::FeatureToJson(*DocumentIO::FeatureFromJson(hj)) == hj);
}

// A fitted hole's bore is an output of its thread (Document.cpp's KeyOf
// leaves the written-back diameter out of the key): a thread changed on a
// warm cache, the hole's own or its pattern's, cuts the new bore, as a cold
// rebuild of the same features does.
TEST_CASE("A fitted hole follows its thread on a warm cache",
          "[hole][pattern]") {
  const auto coldVolume = [](const Document& doc) {
    Document cold(doc);
    cold.ClearRegenCache();
    REQUIRE(cold.Regenerate());
    return cold.GetBodies()[0].shape.Volume();
  };
  SECTION("the hole's own thread, M6 to M8") {
    Plate p = MakePlate();
    SketchPlane top(glm::vec3(0, 0, 6), glm::vec3(0, 0, 1), glm::vec3(1, 0, 0));
    auto sk = std::make_unique<SketchFeature>("Centre", top);
    sk->AddEntity(sketch::Point{{0.0f, 0.0f}});
    p.doc->AddFeature(std::move(sk));
    auto ho = std::make_unique<HoleFeature>("Clearance", LastId(*p.doc),
                                            HoleKind::Simple, 1.0, 1.0);
    ho->fitThread = "M6";
    ho->fitKind = "normal";
    ho->through = true;
    p.doc->AddFeature(std::move(ho));
    const uint64_t hole = LastId(*p.doc);
    REQUIRE(p.doc->Regenerate());
    size_t index = 0;
    const auto* h =
        dynamic_cast<const HoleFeature*>(p.doc->FindFeatureById(hole, &index));
    REQUIRE(h != nullptr);
    const double m6 = h->diameter.value;
    const double m6Volume = p.doc->GetBodies()[0].shape.Volume();
    HoleFeature edit = *h;
    edit.fitThread = "M8";
    REQUIRE(p.doc->ReplaceFeature(index, edit.Clone()));
    h = dynamic_cast<const HoleFeature*>(p.doc->FindFeatureById(hole));
    CHECK(h->GetError().empty());
    CHECK(h->diameter.value > m6 + 1.0);
    const double m8Volume = p.doc->GetBodies()[0].shape.Volume();
    CHECK_THAT(m6Volume - m8Volume,
               WithinAbs(M_PI / 4.0 *
                             (h->diameter.value * h->diameter.value - m6 * m6) *
                             6.0,
                         1e-3));
    CHECK_THAT(m8Volume, WithinAbs(coldVolume(*p.doc), 1e-6));
    // ...and back, which the cache holds.
    edit.fitThread = "M6";
    REQUIRE(p.doc->ReplaceFeature(index, edit.Clone()));
    CHECK_THAT(p.doc->GetBodies()[0].shape.Volume(), WithinAbs(m6Volume, 1e-6));
  }
  SECTION("the pattern's thread, M5 to M8") {
    Plate p = MakePlate();
    p.doc->AddFeature(PointsPattern({p.box, p.top}, {{-10, 5}, {10, 5}}));
    const uint64_t pat = LastId(*p.doc);
    p.doc->AddFeature(HoleOn(pat));
    const uint64_t hole = LastId(*p.doc);
    REQUIRE(p.doc->Regenerate());
    const auto* h =
        dynamic_cast<const HoleFeature*>(p.doc->FindFeatureById(hole));
    const double m5 = h->diameter.value;
    size_t index = 0;
    const auto* hp = dynamic_cast<const HolePatternFeature*>(
        p.doc->FindFeatureById(pat, &index));
    REQUIRE(hp != nullptr);
    HolePatternFeature edit = *hp;
    edit.thread = "M8";
    REQUIRE(p.doc->ReplaceFeature(index, edit.Clone()));
    h = dynamic_cast<const HoleFeature*>(p.doc->FindFeatureById(hole));
    CHECK(h->GetError().empty());
    CHECK(h->FitThread() == "M8");
    CHECK(h->diameter.value > m5 + 2.0);
    const auto bores = BoresOf(*p.doc, hole);
    REQUIRE(bores.size() == 2);
    CHECK_THAT(
        p.doc->GetBodies()[0].shape.Volume(),
        WithinAbs(60.0 * 40.0 * 6.0 - 2 * M_PI / 4.0 * h->diameter.value *
                                          h->diameter.value * 6.0,
                  1e-3));
    CHECK_THAT(p.doc->GetBodies()[0].shape.Volume(),
               WithinAbs(coldVolume(*p.doc), 1e-6));
  }
}
