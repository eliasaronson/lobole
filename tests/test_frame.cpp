// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include <catch2/catch_test_macros.hpp>

#include "core/tube/Frame.h"

#include <algorithm>
#include <string>

namespace {

// A straight member between two points, sampled as the metal runs.
tube::FrameMember Bar(const std::string& name, glm::dvec3 a, glm::dvec3 b,
                      double od = 25.4) {
  tube::FrameMember m;
  m.name = name;
  m.outerDiameter = od;
  for (int i = 0; i <= 8; i++)
    m.centreline.push_back(a + (b - a) * (i / 8.0));
  return m;
}

int Count(const tube::CheckResult& r, const std::string& kind) {
  return static_cast<int>(
      std::count_if(r.violations.begin(), r.violations.end(),
                    [&](const tube::Violation& v) { return v.kind == kind; }));
}

} // namespace

TEST_CASE("A square bay with no diagonal is found", "[tube][frame]") {
  // Four bars round a square. In a pin-jointed frame that is a mechanism;
  // welded, it carries its load by bending its welds, which is the one thing
  // a space frame exists not to do.
  const glm::dvec3 a{0, 0, 0}, b{500, 0, 0}, c{500, 0, 500}, d{0, 0, 500};
  std::vector<tube::FrameMember> frame = {Bar("Bottom", a, b),
                                          Bar("Right", b, c), Bar("Top", c, d),
                                          Bar("Left", d, a)};
  const tube::CheckResult open = tube::CheckFrame(frame);
  CHECK(Count(open, "bay_not_triangulated") == 1);
  CHECK(Count(open, "member_end_unattached") == 0);

  // Put a diagonal in and it is a truss. Its ends make two corners of
  // three ends each, so as built one side runs through each corner and the
  // rest are coped to it (otherwise the corner is a node with nothing
  // through, which is the check below being right).
  frame.push_back(Bar("Diagonal", a, c));
  frame[0].copedTo = {"Left"};  // Bottom onto Left at a
  frame[2].copedTo = {"Right"}; // Top onto Right at c
  frame[4].copedTo = {"Left", "Right"};
  const tube::CheckResult braced = tube::CheckFrame(frame);
  CHECK(Count(braced, "bay_not_triangulated") == 0);

  // And it never claims more than it knows.
  CHECK(braced.violations.empty());
  CHECK(braced.notChecked.size() >= 2);
}

TEST_CASE("A member welded at one end only is found", "[tube][frame]") {
  // A closed triangle, so the only loose end in the frame is the one the
  // test is about. (A two-bar frame has free ends by construction, which is
  // the check being right and the test being wrong.)
  const glm::dvec3 a{0, 0, 0}, b{500, 0, 0}, c{250, 0, 400};
  std::vector<tube::FrameMember> frame = {
      Bar("Bottom", a, b), Bar("Right", b, c), Bar("Left", c, a),
      Bar("Post", {250, 0, 0}, {250, -400, 0})}; // free at its far end
  const tube::CheckResult r = tube::CheckFrame(frame);
  CHECK(Count(r, "member_end_unattached") == 1);
  const auto it = std::find_if(r.violations.begin(), r.violations.end(),
                               [](const tube::Violation& v) {
                                 return v.kind == "member_end_unattached";
                               });
  REQUIRE(it != r.violations.end());
  CHECK(it->member == "Post");
}

TEST_CASE("A joint landing on a bend is found", "[tube][frame]") {
  // The rail kinks, and a post stands exactly on the kink. A bend is a torus
  // there, thinned by the bending, with no straight to fit a cope against.
  tube::FrameMember rail = Bar("Rail", {0, -400, 0}, {0, 400, 0});
  rail.bends.push_back({12.0, 101.6, 400.0, 0.0});
  rail.corners.push_back({0, 0, 0});
  std::vector<tube::FrameMember> frame = {
      rail, Bar("Post", {0, 0, 0}, {0, 0, 400}, 19.05)};
  const tube::CheckResult on = tube::CheckFrame(frame);
  CHECK(Count(on, "joint_on_a_bend") == 1);
  const auto it = std::find_if(
      on.violations.begin(), on.violations.end(),
      [](const tube::Violation& v) { return v.kind == "joint_on_a_bend"; });
  REQUIRE(it != on.violations.end());
  CHECK(it->message.find("either side of that corner") != std::string::npos);

  // The same post a comfortable distance along the rail is fine.
  std::vector<tube::FrameMember> clear = {
      rail, Bar("Post", {0, 200, 0}, {0, 200, 400}, 19.05)};
  CHECK(Count(tube::CheckFrame(clear), "joint_on_a_bend") == 0);
}

TEST_CASE("A skew four-bar loop is not called a bay", "[tube][frame]") {
  // A bay is a FACE — four members round a roughly flat loop, which a
  // diagonal or a panel would close. A dense frame has combinatorially many
  // skew four-cycles, and reporting them teaches nothing.
  const glm::dvec3 a{0, 0, 0}, b{500, 0, 0}, c{500, 500, 400}, d{0, 500, 0};
  const std::vector<tube::FrameMember> frame = {
      Bar("One", a, b), Bar("Two", b, c), Bar("Three", c, d),
      Bar("Four", d, a)};
  CHECK(Count(tube::CheckFrame(frame), "bay_not_triangulated") == 0);
}

TEST_CASE("A node where three ends meet with nothing through is found",
          "[tube][frame]") {
  // A box corner: an upright, a rail and a cross all END at one point. Each
  // pair mitred is a plane per pair, and the part of a cross-section none of
  // them reaches is left past the node as a fin; the fix is one member run
  // through and the others coped to it.
  const glm::dvec3 corner{0, 0, 300};
  const tube::FrameMember upright = Bar("Upright", {0, 0, 0}, corner);
  const tube::FrameMember rail = Bar("Rail", {-500, 0, 300}, corner);
  const tube::FrameMember cross = Bar("Cross", {0, -400, 300}, corner);
  // The floor's corner below is built right — the two floor members coped
  // to the upright — so the corner at the top is the only finding.
  std::vector<tube::FrameMember> frame = {
      upright, rail, cross, Bar("Floor rail", {-500, 0, 0}, {0, 0, 0}),
      Bar("Floor cross", {0, -400, 0}, {0, 0, 0})};
  frame[3].copedTo = {"Upright"};
  frame[4].copedTo = {"Upright"};
  const tube::CheckResult open = tube::CheckFrame(frame);
  REQUIRE(Count(open, "node_without_through_member") == 1);
  const auto it = std::find_if(open.violations.begin(), open.violations.end(),
                               [](const tube::Violation& v) {
                                 return v.kind == "node_without_through_member";
                               });
  CHECK(it->message.find("Upright") != std::string::npos);
  CHECK(it->message.find("Rail") != std::string::npos);
  CHECK(it->message.find("Cross") != std::string::npos);
  CHECK(it->message.find("cope the others to it") != std::string::npos);

  SECTION("mitred to two of them at one end is a fin") {
    // With a member running through, so the node itself is buildable.
    frame.push_back(Bar("Through", {-300, 300, 300}, {300, -300, 300}));
    frame[1].mitredTo = {"Upright", "Cross"};
    const tube::CheckResult r = tube::CheckFrame(frame);
    CHECK(Count(r, "node_without_through_member") == 0);
    CHECK(Count(r, "mitre_at_crowded_node") == 1);
  }

  SECTION("the upright capped across it, the others coped to it") {
    // Capped: drawn past the node by the others' radius, flush with their
    // outsides; the rail and the cross end on its side.
    frame[0] = Bar("Upright", {0, 0, 0}, {0, 0, 312.7});
    frame[1] = Bar("Rail", {-500, 0, 300}, {-12.7, 0, 300});
    frame[1].copedTo = {"Upright"};
    frame[2] = Bar("Cross", {0, -400, 300}, {0, -12.7, 300});
    frame[2].copedTo = {"Upright", "Rail"};
    const tube::CheckResult r = tube::CheckFrame(frame);
    CHECK(Count(r, "node_without_through_member") == 0);
    CHECK(Count(r, "mitre_at_crowded_node") == 0);
    CHECK(Count(r, "metal_past_node") == 0);
  }

  SECTION("a member running on past the node is a through member") {
    frame[0] = Bar("Upright", {0, 0, 0}, {0, 0, 600});
    frame.push_back(Bar("Rail back", {500, 0, 300}, corner));
    CHECK(Count(tube::CheckFrame(frame), "node_without_through_member") == 0);
  }
}

TEST_CASE("A coped end drawn past its neighbour is found", "[tube][frame]") {
  // A post coped onto a rail's side but drawn 30 mm past the rail's axis:
  // the saddle cuts only to the node, so 17 mm of tube stands proud.
  const glm::dvec3 a{0, 0, 0}, b{500, 0, 0}, c{250, 0, 400};
  std::vector<tube::FrameMember> frame = {
      Bar("Bottom", a, b), Bar("Right", b, c), Bar("Left", c, a),
      Bar("Post", {250, 0, 400}, {250, 0, -30})};
  frame[3].copedTo = {"Bottom"};
  const tube::CheckResult r = tube::CheckFrame(frame);
  REQUIRE(Count(r, "metal_past_node") == 1);
  const auto it = std::find_if(
      r.violations.begin(), r.violations.end(),
      [](const tube::Violation& v) { return v.kind == "metal_past_node"; });
  CHECK(it->member == "Post");
  CHECK(it->actual > 16.0);

  // Ended at the node, it is clean.
  frame[3] = Bar("Post", {250, 0, 400}, {250, 0, 0});
  frame[3].copedTo = {"Bottom"};
  CHECK(Count(tube::CheckFrame(frame), "metal_past_node") == 0);
}

TEST_CASE("A shallow coped diagonal triangulates its bay", "[tube][frame]") {
  // A floor rectangle 1200 x 780 with a diagonal coped onto the two rails at
  // 33 degrees. A cope at that angle leaves the diagonal's METAL far short of
  // its node (the centreline, clipped to the metal, stops ~43 mm out), so a
  // graph built from the metal left it hanging and the bay a mechanism. The
  // joints are found on the PATHS, as the Copes state them.
  const glm::dvec3 a{0, 0, 0}, b{1200, 0, 0}, c{1200, 780, 0}, d{0, 780, 0};
  std::vector<tube::FrameMember> frame = {
      Bar("Rail L", a, b), Bar("Rail R", d, c), Bar("Front", a, d),
      Bar("Rear", b, c), Bar("Diagonal", a, c, 19.05)};
  frame[2].copedTo = {"Rail L", "Rail R"};
  frame[3].copedTo = {"Rail L", "Rail R"};
  // The diagonal's design path runs corner to corner; its metal is clipped
  // 43 mm short at each end.
  frame[4].path = frame[4].centreline;
  const glm::dvec3 along = glm::normalize(c - a);
  frame[4].centreline = {a + along * 43.0, c - along * 43.0};
  frame[4].copedTo = {"Rail L", "Rail R"};
  const tube::FrameMember diag = frame[4];
  const tube::CheckResult r = tube::CheckFrame(frame);
  CHECK(Count(r, "bay_not_triangulated") == 0);
  CHECK(Count(r, "member_end_unattached") == 0);

  // Without it, the same rectangle is a bay.
  frame.pop_back();
  CHECK(Count(tube::CheckFrame(frame), "bay_not_triangulated") == 1);

  // The joints it is found on: the diagonal's two ends, at the corners.
  frame.push_back(diag);
  const tube::FrameJoints g = tube::FindJoints(frame);
  int diagonal = 0;
  for (const tube::FrameJoint& j : g.joints)
    if (j.a == 4) {
      diagonal++;
      CHECK(j.kind == tube::FrameJoint::Kind::Cope);
      CHECK(j.eccentricity < 1e-6);
    }
  CHECK(diagonal == 2);
  CHECK(g.unattached.empty());
}
