// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "core/AssemblyQueries.h"
#include "core/AssemblySolve.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/Measure.h"
#include "core/Occurrence.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>

using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

// docs/inspect/README.md#leaf-pairs-of-two-named-sides: the parts of one
// named side against the parts of another, wherever in the tree they sit.
namespace {

// A tree of 10 mm blocks, every one a placement of one part:
//
//   Left  = Outer at x 0:   Inner at 0 (P at 0, Q at 30), R at 60
//   Right = Other at x 0:   S at 37, T at 50
//
// Q (30..40) and S (37..47) are sunk 3 mm into each other; T (50..60)
// meets R (60..70) face to face; nothing else is within 3 mm.
struct Tree {
  Document block;
  AssemblyDocument inner, outer, other, top;
  uint64_t left = 0, right = 0, innerId = 0, sId = 0, tId = 0, qId = 0;
  std::vector<assembly::FlatInstance> flat;

  static Occurrence Place(const std::string& name, uint64_t ref,
                          OccurrenceRef kind, double x) {
    Occurrence o;
    o.name = name;
    o.partId = ref;
    o.refKind = kind;
    o.position = {x, 0, 0};
    return o;
  }

  Tree() {
    block.AddFeature(
        std::make_unique<BoxFeature>("B", glm::dvec3(0.0), 10, 10, 10));
    block.Regenerate();
    // Part slot 1; assemblies 2 (Inner), 3 (Outer), 4 (Other).
    inner.AddOccurrence(Place("P", 1, OccurrenceRef::Part, 0));
    qId = inner.AddOccurrence(Place("Q", 1, OccurrenceRef::Part, 30));
    innerId =
        outer.AddOccurrence(Place("Inner", 2, OccurrenceRef::Assembly, 0));
    outer.AddOccurrence(Place("R", 1, OccurrenceRef::Part, 60));
    sId = other.AddOccurrence(Place("S", 1, OccurrenceRef::Part, 37));
    tId = other.AddOccurrence(Place("T", 1, OccurrenceRef::Part, 50));
    left = top.AddOccurrence(Place("Left", 3, OccurrenceRef::Assembly, 0));
    right = top.AddOccurrence(Place("Right", 4, OccurrenceRef::Assembly, 0));
    const assembly::PartResolver parts = [this](uint64_t id,
                                                uint64_t) -> const Document* {
      return id == 1 ? &block : nullptr;
    };
    const assembly::AssemblyResolver asms =
        [this](uint64_t id) -> const AssemblyDocument* {
      return id == 2 ? &inner : id == 3 ? &outer : id == 4 ? &other : nullptr;
    };
    auto f = assembly::Flatten(top, parts, asms);
    REQUIRE(f);
    flat = *f;
  }
};

size_t Named(const std::vector<asmquery::Leaf>& leaves,
             const std::string& label) {
  for (size_t i = 0; i < leaves.size(); ++i)
    if (leaves[i].label == label)
      return i;
  FAIL("no leaf " << label);
  return 0;
}

} // namespace

TEST_CASE("A named pair of sub-assemblies is resolved to its leaf pairs",
          "[measure][assembly]") {
  const Tree t;
  const std::vector<asmquery::Leaf> leaves = asmquery::Leaves(t.flat);
  REQUIRE(leaves.size() == 5);
  // labelled and keyed as the interference sweep labels its units
  const size_t q = Named(leaves, "Left/Inner/Q");
  const size_t s = Named(leaves, "Right/S");
  const size_t r = Named(leaves, "Left/R");
  const size_t tt = Named(leaves, "Right/T");
  CHECK(leaves[q].chain == std::vector<uint64_t>{t.left, t.innerId, t.qId});

  const std::vector<size_t> la = asmquery::Under(leaves, {t.left});
  const std::vector<size_t> lb = asmquery::Under(leaves, {t.right});
  CHECK(la.size() == 3); // P, Q under Inner, and R: every depth
  CHECK(lb.size() == 2);
  CHECK(asmquery::Under(leaves, {t.left, t.innerId}).size() == 2);

  // The boxes leave two pairs: Q x S overlapping, R x T meeting.
  size_t cleared = 0;
  const auto pairs = asmquery::PairsWithin(leaves, la, lb, 0.0, cleared);
  REQUIRE(pairs.size() == 2);
  CHECK(cleared == 3 * 2 - 2);
  // Asked exactly, one clashes, by the volume and depth worked by hand.
  std::vector<std::pair<size_t, size_t>> clashing;
  for (const asmquery::Pair& p : pairs) {
    const auto c = Measure::ContactBetween(leaves[p.a].bodies, glm::dmat4(1.0),
                                           leaves[p.b].bodies, glm::dmat4(1.0),
                                           false, true);
    REQUIRE(c.has_value());
    if (c->volume > 1e-9) {
      clashing.emplace_back(p.a, p.b);
      CHECK_THAT(c->volume, WithinRel(3.0 * 10.0 * 10.0, 1e-6));
      CHECK_THAT(c->depth, WithinAbs(3.0, 1e-6));
      CHECK_THAT(std::abs(c->depthDir.x), WithinAbs(1.0, 1e-9));
    }
  }
  REQUIRE(clashing.size() == 1);
  CHECK(clashing[0] == std::pair<size_t, size_t>{q, s});
  // and the other is the seat, which is touching, not a clash
  CHECK(std::any_of(pairs.begin(), pairs.end(), [&](const asmquery::Pair& p) {
    return p.a == r && p.b == tt;
  }));
}

// docs/inspect/README.md#near
TEST_CASE("Near lists the parts within a distance of an occurrence",
          "[measure][assembly]") {
  const Tree t;
  const std::vector<asmquery::Leaf> leaves = asmquery::Leaves(t.flat);
  // S (37..47) is sunk into Q (30..40), 3 mm short of T (50..60), 13 short
  // of R (60..70) and 27 of P (0..10).
  const std::vector<size_t> of = asmquery::Under(leaves, {t.right, t.sId});
  REQUIRE(of.size() == 1);
  std::vector<size_t> others;
  for (size_t i = 0; i < leaves.size(); ++i)
    if (i != of[0])
      others.push_back(i);
  const auto within = [&](double mm, bool exact) {
    size_t cleared = 0;
    std::map<std::string, double> got;
    for (const asmquery::Pair& p :
         asmquery::PairsWithin(leaves, of, others, mm, cleared)) {
      const asmquery::Reach r =
          asmquery::Distance(leaves[p.a], leaves[p.b], exact);
      REQUIRE(r.known);
      if (exact)
        CHECK(r.tolerance == 0.0);
      if (r.distance - r.tolerance <= mm)
        got[leaves[p.b].label] = r.distance;
    }
    return got;
  };
  for (const bool exact : {true, false}) {
    INFO((exact ? "exact" : "mesh"));
    const double tol = exact ? 1e-9 : 1e-6;
    auto got = within(10.0, exact);
    REQUIRE(got.size() == 2);
    CHECK_THAT(got.at("Left/Inner/Q"), WithinAbs(0.0, tol));
    CHECK_THAT(got.at("Right/T"), WithinAbs(3.0, tol));
    got = within(15.0, exact);
    REQUIRE(got.size() == 3);
    CHECK_THAT(got.at("Left/R"), WithinAbs(13.0, tol));
  }
  // Past a cut-off only "further" is wanted: P, 27 mm off, answers no
  // number under 10 in either mode, and its distance without one.
  const size_t p = Named(leaves, "Left/Inner/P");
  CHECK_THAT(asmquery::Distance(leaves[of[0]], leaves[p], false).distance,
             WithinAbs(27.0, 1e-6));
  for (const bool exact : {true, false}) {
    const asmquery::Reach far =
        asmquery::Distance(leaves[of[0]], leaves[p], exact, 10.0);
    CHECK(far.known);
    CHECK_FALSE(std::isfinite(far.distance));
  }
  const asmquery::Reach near = asmquery::Distance(
      leaves[of[0]], leaves[Named(leaves, "Right/T")], true, 10.0);
  CHECK_THAT(near.distance, WithinAbs(3.0, 1e-9));
}
