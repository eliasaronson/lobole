// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "TestIO.h"
#include "core/Angles.h"
#include "core/Document.h"
#include "core/InputHash.h"
#include "core/features/CopeFeature.h"
#include "core/features/CurveFeature.h"
#include "core/features/PipeFeature.h"

#include <BinTools.hxx>
#include <TopoDS_Shape.hxx>

#include <cmath>
#include <filesystem>
#include <sstream>
#include <string>

using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

// A straight member from `a` to `b`, as a bent path of two corners — which is
// what a straight tube IS to a bender, and what puts it in the cut list.
uint64_t AddTube(Document& doc, const std::string& name, glm::vec3 a,
                 glm::vec3 b, double od, double wall) {
  auto path =
      std::make_unique<CurveFeature>(name + " CL", Curve3DKind::BentPath);
  path->points = {a, b};
  path->radius = 60.0;
  doc.AddFeature(std::move(path));
  const uint64_t pathId = doc.GetFeature(doc.FeatureCount() - 1)->GetId();
  doc.AddFeature(std::make_unique<PipeFeature>(name, pathId, od, wall));
  return doc.GetFeature(doc.FeatureCount() - 1)->GetId();
}

double VolumeOf(const Document& doc, uint64_t createdBy) {
  for (const Body& b : doc.GetBodies()) {
    if (b.createdBy == createdBy)
      return b.shape.Volume();
  }
  return -1.0;
}

} // namespace

TEST_CASE("A cope cuts the member and leaves the neighbour standing",
          "[tube][cope]") {
  // The thing a Boolean cannot do. At a node every member is coped to every
  // other and they all survive; a subtract consumes both, so coping with one
  // needs a throwaway copy of the neighbour per joint — and every throwaway
  // is a tube in the cut list nobody ordered.
  for (const double angleDeg : {90.0, 60.0, 45.0, 30.0}) {
    DYNAMIC_SECTION("joint at " << angleDeg << " degrees") {
      Document doc;
      const uint64_t run =
          AddTube(doc, "Run", {0, -300, 0}, {0, 300, 0}, 25.4, 2.4);
      const double t = angles::ToRadians(angleDeg);
      const uint64_t brace =
          AddTube(doc, "Brace",
                  {static_cast<float>(400.0 * std::cos(t)), 0.0f,
                   static_cast<float>(400.0 * std::sin(t))},
                  {0, 0, 0}, 19.05, 1.65);
      REQUIRE(doc.Regenerate());
      const double runBefore = VolumeOf(doc, run);
      const double braceBefore = VolumeOf(doc, brace);
      REQUIRE(runBefore > 0.0);
      REQUIRE(braceBefore > 0.0);

      doc.AddFeature(std::make_unique<CopeFeature>("Cope", brace,
                                                   std::vector<uint64_t>{run}));
      REQUIRE(doc.Regenerate());

      // Three things, and the first is the whole point.
      CHECK_THAT(VolumeOf(doc, run), WithinRel(runBefore, 1e-12));
      CHECK(VolumeOf(doc, brace) < braceBefore);
      CHECK(doc.GetBodies().size() == 2);
      // The member is still the member: a cope replaces it in place rather
      // than consuming it into a new body, so the cut list goes on seeing one
      // member where there is one member.
      CHECK(VolumeOf(doc, brace) > 0.0);
    }
  }
}

TEST_CASE("A cope cuts to the OUTSIDE of a hollow neighbour", "[tube][cope]") {
  // Subtract the tube itself and the member is left filling its bore — a
  // plug of metal where the run's air is, which welds to nothing and weighs
  // what it should not.
  Document doc;
  const uint64_t run =
      AddTube(doc, "Run", {0, -300, 0}, {0, 300, 0}, 25.4, 2.4);
  const uint64_t brace =
      AddTube(doc, "Brace", {400, 0, 0}, {0, 0, 0}, 19.05, 1.65);
  REQUIRE(doc.Regenerate());
  doc.AddFeature(
      std::make_unique<CopeFeature>("Cope", brace, std::vector<uint64_t>{run}));
  REQUIRE(doc.Regenerate());

  // Nothing of the brace may remain within the run's OUTER radius. The run's
  // axis is Y at x=0, so the brace (running along +X to the origin) must stop
  // at x >= the outer radius somewhere on its own axis.
  const Body* braceBody = nullptr;
  for (const Body& b : doc.GetBodies()) {
    if (b.createdBy == brace)
      braceBody = &b;
  }
  REQUIRE(braceBody != nullptr);
  glm::dvec3 lo{0.0}, hi{0.0};
  braceBody->shape.GetBoundingBox(lo, hi, /*tight=*/true);
  // The deepest the brace reaches toward the run's axis: with equal-radius
  // tubes this would be 0, and with a smaller brace into a bigger run it
  // stops short of the axis. Either way it may not pass THROUGH.
  CHECK(lo.x > -1e-3f);
}

TEST_CASE("A cope that meets nothing says so", "[tube][cope]") {
  Document doc;
  const uint64_t run =
      AddTube(doc, "Run", {0, -300, 0}, {0, 300, 0}, 25.4, 2.4);
  // A brace 2 metres away, which the run cannot possibly touch.
  const uint64_t brace =
      AddTube(doc, "Brace", {2400, 0, 0}, {2000, 0, 0}, 19.05, 1.65);
  REQUIRE(doc.Regenerate());
  doc.AddFeature(
      std::make_unique<CopeFeature>("Cope", brace, std::vector<uint64_t>{run}));
  doc.Regenerate();
  // The feature carries the reason. A cope that removed nothing is a joint
  // that does not exist, and saying "done" would put an uncoped tube in the
  // order and a gap in the frame — both found at the welding table.
  const Feature* cope = doc.GetFeature(doc.FeatureCount() - 1);
  REQUIRE(cope != nullptr);
  CHECK(cope->GetError().find("removed nothing") != std::string::npos);
  CHECK(VolumeOf(doc, brace) > 0.0);
}

TEST_CASE("A gap is a tube's, and is refused on anything else",
          "[tube][cope]") {
  Document doc;
  const uint64_t run =
      AddTube(doc, "Run", {0, -300, 0}, {0, 300, 0}, 25.4, 2.4);
  const uint64_t brace =
      AddTube(doc, "Brace", {400, 0, 0}, {0, 0, 0}, 19.05, 1.65);
  REQUIRE(doc.Regenerate());
  auto cope =
      std::make_unique<CopeFeature>("Cope", brace, std::vector<uint64_t>{run});
  cope->gap = 0.8;
  doc.AddFeature(std::move(cope));
  REQUIRE(doc.Regenerate());
  const double withGap = VolumeOf(doc, brace);

  Document tight;
  const uint64_t run2 =
      AddTube(tight, "Run", {0, -300, 0}, {0, 300, 0}, 25.4, 2.4);
  const uint64_t brace2 =
      AddTube(tight, "Brace", {400, 0, 0}, {0, 0, 0}, 19.05, 1.65);
  tight.AddFeature(std::make_unique<CopeFeature>("Cope", brace2,
                                                 std::vector<uint64_t>{run2}));
  REQUIRE(tight.Regenerate());
  // A gap opens the cut, so it takes MORE metal away.
  CHECK(withGap < VolumeOf(tight, brace2));
}

TEST_CASE("A cope onto a BEND says so, not 'tangent'", "[tube][cope]") {
  // The chassis put a nose ring exactly where the lower rail kinks. The cope
  // refused, which was right, and blamed tangency, which was not: the reader
  // then opens a `gap` that cannot help. A joint does not belong on a bend —
  // the tube is a torus there, thinned by the bending, with no straight to
  // fit a cope against. This is that rail and that ring.
  const auto frame = [](double footX, double footY) {
    auto doc = std::make_unique<Document>();
    auto rail =
        std::make_unique<CurveFeature>("Rail CL", Curve3DKind::BentPath);
    rail->points = {{0, 150, 60},
                    {380, 195, 60},
                    {950, 230, 60},
                    {1720, 260, 60},
                    {2620, 230, 60}};
    rail->radius = 101.6;
    doc->AddFeature(std::move(rail));
    const uint64_t path = doc->GetFeature(doc->FeatureCount() - 1)->GetId();
    doc->AddFeature(
        std::make_unique<PipeFeature>("Lower rail", path, 25.4, 1.65));
    const uint64_t run = doc->GetFeature(doc->FeatureCount() - 1)->GetId();
    const uint64_t post =
        AddTube(*doc, "Post",
                {static_cast<float>(footX), static_cast<float>(footY), 60.0f},
                {static_cast<float>(footX), static_cast<float>(footY), 420.0f},
                19.05, 1.65);
    REQUIRE(doc->Regenerate());
    doc->AddFeature(std::make_unique<CopeFeature>("Cope", post,
                                                  std::vector<uint64_t>{run}));
    doc->Regenerate();
    return doc;
  };

  SECTION("on the kink") {
    auto doc = frame(380.0, 195.0);
    const std::string why =
        doc->GetFeature(doc->FeatureCount() - 1)->GetError();
    INFO(why);
    CHECK(why.find("lands on a BEND") != std::string::npos);
    // And it says how far clear is clear, which is the number to act on.
    CHECK(why.find("either side of that corner") != std::string::npos);
    CHECK(why.find("TANGENT") == std::string::npos);
  }

  SECTION("clear of it, the same joint cuts") {
    auto doc = frame(410.0, 197.0);
    CHECK(doc->GetFeature(doc->FeatureCount() - 1)->GetError().empty());
  }
}

// A cope cuts with the neighbour's OUTSIDE grown by the gap, rebuilt from
// its path. The run's last leg climbs from (100, 200, 0) to (100, -100, 30)
// and passes over its first leg (along X at the origin's height), nearest
// it 30 x 200 / hypot(300, 30) = 19.90 mm away: a 19.05 mm tube clears
// itself there, and the run builds. Opened by a 1 mm gap the cutter is a 21.05
// mm tube, which runs through itself; cutting with that solid is not a cope.
// Refused, naming the gap and the place; without the gap the same cope
// cuts.
TEST_CASE("A cope whose gap makes the neighbour's cutter cross itself is "
          "refused",
          "[tube][cope]") {
  const auto frame = [](double gap) {
    auto doc = std::make_unique<Document>();
    auto path = std::make_unique<CurveFeature>("Run CL", Curve3DKind::BentPath);
    path->points = {
        {0, 0, 0}, {200, 0, 0}, {200, 200, 0}, {100, 200, 0}, {100, -100, 30}};
    path->radius = 30.0;
    doc->AddFeature(std::move(path));
    const uint64_t pathId = doc->GetFeature(doc->FeatureCount() - 1)->GetId();
    doc->AddFeature(std::make_unique<PipeFeature>("Run", pathId, 19.05, 1.65));
    const uint64_t run = doc->GetFeature(doc->FeatureCount() - 1)->GetId();
    const uint64_t brace =
        AddTube(*doc, "Brace", {50, 0, -300}, {50, 0, 0}, 12.7, 1.65);
    REQUIRE(doc->Regenerate());
    auto cope = std::make_unique<CopeFeature>("Cope", brace,
                                              std::vector<uint64_t>{run});
    cope->gap = gap;
    doc->AddFeature(std::move(cope));
    doc->Regenerate();
    return doc;
  };
  {
    auto doc = frame(0.0);
    CHECK(doc->GetFeature(doc->FeatureCount() - 1)->GetError().empty());
  }
  {
    auto doc = frame(1.0);
    const std::string why =
        doc->GetFeature(doc->FeatureCount() - 1)->GetError();
    INFO(why);
    CHECK(why.find("passes 19.9") != std::string::npos);
    CHECK(why.find("with the 1 mm gap the cut is a 21.05 mm tube") !=
          std::string::npos);
  }
}

// ---- mitres: the cut a CORNER needs ---------------------------------------

namespace {

// A member drawn LONG: its metal reaches a diameter past each node, as a
// frame's does, so a plane through the node has material to cut.
uint64_t AddLongTube(Document& doc, const std::string& name, glm::vec3 a,
                     glm::vec3 b, double od, double wall) {
  const glm::vec3 u = glm::normalize(b - a);
  auto path =
      std::make_unique<CurveFeature>(name + " CL", Curve3DKind::BentPath);
  path->points = {a - u * static_cast<float>(od),
                  b + u * static_cast<float>(od)};
  path->radius = 60.0;
  doc.AddFeature(std::move(path));
  const uint64_t pathId = doc.GetFeature(doc.FeatureCount() - 1)->GetId();
  doc.AddFeature(std::make_unique<PipeFeature>(name, pathId, od, wall));
  return doc.GetFeature(doc.FeatureCount() - 1)->GetId();
}

} // namespace

TEST_CASE("A corner is MITRED, and the member stops at its node",
          "[tube][cope]") {
  // Two tubes meeting end to end have no round side to fishmouth against.
  // Both are cut on the plane that bisects them — and the member has to be
  // drawn PAST the node for that plane to have anything to cut: through the
  // very end of a tube it only shaves a wedge off it.
  Document doc;
  const uint64_t a = AddLongTube(doc, "A", {400, 0, 0}, {0, 0, 0}, 25.4, 1.65);
  const uint64_t b = AddLongTube(doc, "B", {0, 0, 0}, {0, 0, 400}, 25.4, 1.65);
  REQUIRE(doc.Regenerate());
  const double before = VolumeOf(doc, a);
  const double bNeighbour = VolumeOf(doc, b);

  auto cope = std::make_unique<CopeFeature>("Fit", a, std::vector<uint64_t>{},
                                            std::vector<uint64_t>{b});
  doc.AddFeature(std::move(cope));
  REQUIRE(doc.Regenerate());

  CHECK(VolumeOf(doc, a) < before);
  CHECK_THAT(VolumeOf(doc, b), WithinRel(bNeighbour, 1e-12)); // B survives

  // A ran to x = -25.4 before the cut. The mitre at 45 degrees through the
  // origin leaves nothing at negative x on the far side of the plane, so the
  // metal stops at the node.
  const Body* body = nullptr;
  for (const Body& x : doc.GetBodies()) {
    if (x.createdBy == a)
      body = &x;
  }
  REQUIRE(body != nullptr);
  glm::dvec3 lo{0.0}, hi{0.0};
  body->shape.GetBoundingBox(lo, hi, /*tight=*/true);
  CHECK(lo.x > -13.0f); // was -25.4 drawn long; the wall half-width is 12.7
}

TEST_CASE("A mitre's angle follows the corner", "[tube][cope]") {
  // The cut is the plane that BISECTS the two members, so the sharper the
  // corner the further the heel of the cut reaches past the node. Two tubes
  // in line are cut square and stop exactly at it.
  //
  // (Volume is the wrong measure here and the first version of this test
  // used it: a straight butt cuts square through the whole overhang and so
  // removes MORE than a 45-degree mitre takes as a wedge. That says
  // something about how long the tube was drawn, not about the cut. And
  // EXACTLY collinear is refused, not measured: drawn long the two overlap,
  // and every point of the overlap is equally the joint.)
  const auto heel = [](glm::vec3 other) {
    Document doc;
    const uint64_t a =
        AddLongTube(doc, "A", {400, 0, 0}, {0, 0, 0}, 25.4, 1.65);
    const uint64_t b = AddLongTube(doc, "B", {0, 0, 0}, other, 25.4, 1.65);
    REQUIRE(doc.Regenerate());
    doc.AddFeature(std::make_unique<CopeFeature>(
        "Fit", a, std::vector<uint64_t>{}, std::vector<uint64_t>{b}));
    REQUIRE(doc.Regenerate());
    const Body* body = nullptr;
    for (const Body& x : doc.GetBodies()) {
      if (x.createdBy == a)
        body = &x;
    }
    REQUIRE(body != nullptr);
    glm::dvec3 lo{0.0}, hi{0.0};
    body->shape.GetBoundingBox(lo, hi, /*tight=*/true);
    return static_cast<double>(lo.x); // how far past the node it still runs
  };
  const double shallow = heel({-394, 0, 69}); // 170 degrees: nearly in line
  const double right = heel({0, 0, 400});
  const double sharp = heel({346, 0, 200}); // 30 degrees apart

  CHECK(shallow > -3.0);        // nearly square, stopping about at the node
  CHECK(right < shallow - 1.0); // a right angle reaches past it
  CHECK(sharp < right - 1.0);   // a sharp corner reaches further
}

TEST_CASE("A cope whose overlap an earlier cut already took is accepted",
          "[tube][cope]") {
  // A crowded node: the member is coped to the tube the node is capped on
  // first, and that cut can take everything a later neighbour would have.
  // It reached that neighbour, so it is not a gap in the frame; a cope that
  // never reached its neighbour is still refused.
  Document doc;
  const uint64_t cap = AddTube(doc, "Cap", {0, -300, 0}, {0, 300, 0}, 50, 3);
  const uint64_t inner = AddTube(doc, "Inner", {0, 0, 0}, {0, 0, 20}, 10, 1);
  const uint64_t member =
      AddTube(doc, "Member", {300, 0, 0}, {0, 0, 0}, 19.05, 1.65);
  const uint64_t far =
      AddTube(doc, "Far", {0, 0, 500}, {0, 100, 500}, 19.05, 1.65);
  REQUIRE(doc.Regenerate());
  const double before = VolumeOf(doc, member);

  SECTION("taken by the cut before it") {
    auto cope = std::make_unique<CopeFeature>(
        "Cope", member, std::vector<uint64_t>{cap, inner});
    cope->gap = 0.25;
    doc.AddFeature(std::move(cope));
    REQUIRE(doc.Regenerate());
    CHECK(VolumeOf(doc, member) < before);
  }
  SECTION("never reached") {
    auto cope = std::make_unique<CopeFeature>("Cope", member,
                                              std::vector<uint64_t>{cap, far});
    cope->gap = 0.25;
    doc.AddFeature(std::move(cope));
    CHECK_FALSE(doc.Regenerate());
  }
}

// Reading a B-Rep back is not idempotent: each read rebuilds a curve's or a
// surface's frame from its normal and X direction, and for some frames the
// X walks a last place per read without repeating for a long time. This
// straight tube, drawn at 5 degrees, is one: its digest taken from the
// bytes (a read-back cycle, inputhash::ShapeDigestOf) is not the one it was
// built with once it has been read from baked geometry, and an FS frame of
// such members opened every requirement over it stale. The save writes the
// digest as built beside the bytes, and the body read back carries it.
TEST_CASE("a tube whose read-back drifts hashes the same after save and reopen",
          "[tube][cope][hash]") {
  namespace fs = std::filesystem;
  const double t = angles::ToRadians(5.0);
  Document doc;
  AddLongTube(doc, "Brace",
              {static_cast<float>(400.0 * std::cos(t)), 0.0f,
               static_cast<float>(400.0 * std::sin(t))},
              {0, 0, 0}, 25.9, 1.6);
  REQUIRE(doc.Regenerate());
  REQUIRE(doc.GetBodies().size() == 1);
  const CADShape& built = doc.GetBodies()[0].shape;
  inputhash::Hasher before;
  before.Bodies(doc.GetBodies());

  // The mechanism, where this OCC shows it: the bytes the save writes, read
  // back, digest otherwise than the shape built.
  {
    std::stringstream bytes;
    BinTools::Write(built.GetShape(), bytes);
    TopoDS_Shape back;
    BinTools::Read(back, bytes);
    if (inputhash::ShapeDigestOf(back) == inputhash::DigestOf(built))
      WARN("this OCC reads the tube back to the same digest: the case no "
           "longer reproduces the drift it was written for");
  }

  const fs::path dir = fs::temp_directory_path() / "lobole_drifting_tube.lob";
  const fs::path again =
      fs::temp_directory_path() / "lobole_drifting_tube2.lob";
  fs::remove_all(dir);
  fs::remove_all(again);
  REQUIRE(testio::Save(doc, dir.string()));
  auto reopened = testio::Load(dir.string());
  REQUIRE(reopened != nullptr);
  REQUIRE(reopened->GetBodies().size() == 1);
  CHECK(reopened->GetBodies()[0].shape.BuiltDigest() ==
        inputhash::DigestOf(built));
  inputhash::Hasher after;
  after.Bodies(reopened->GetBodies());
  CHECK(after.Digest() == before.Digest());

  // Saved again from what was read back (another file, so the blob is
  // written), it keeps the digest it was built with.
  REQUIRE(testio::Save(*reopened, again.string()));
  auto twice = testio::Load(again.string());
  REQUIRE(twice != nullptr);
  inputhash::Hasher third;
  third.Bodies(twice->GetBodies());
  CHECK(third.Digest() == before.Digest());
  fs::remove_all(dir);
  fs::remove_all(again);
}
