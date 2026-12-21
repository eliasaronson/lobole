// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/Command.h"
#include "core/Document.h"
#include "core/FitStandards.h"
#include "core/Measure.h"
#include "core/ToleranceStack.h"
#include "core/io/Serialization.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <nlohmann/json.hpp>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <numbers>

using Catch::Approx;

namespace {

// A Ø20 shaft, so the element the tolerances hang off is a real round face.
std::unique_ptr<Document> ShaftDoc() {
  auto doc = std::make_unique<Document>();
  doc->AddFeature(std::make_unique<CylinderFeature>(
      "Shaft", glm::vec3(0.0f), glm::vec3(0.0f, 0.0f, 1.0f), 10.0, 40.0));
  return doc;
}

// The two flat ends of the shaft, found by KIND rather than by a guessed
// toponame — a stack needs a nominal it can actually measure, so a name that
// does not resolve fails the arithmetic rather than the storage.
std::pair<std::string, std::string> EndFaces(const Document& doc) {
  std::vector<std::string> flat;
  const Body& body = doc.GetBodies().at(0);
  for (const auto& [index, name] : body.elementMap.names) {
    const auto f = Measure::DescribeFaceAt(body, index);
    if (f && f->kind == "plane")
      flat.push_back(name);
  }
  REQUIRE(flat.size() >= 2);
  return {flat[0], flat[1]};
}

std::string RoundFace(const Document& doc) {
  const Body& body = doc.GetBodies().at(0);
  for (const auto& [index, name] : body.elementMap.names) {
    const auto f = Measure::DescribeFaceAt(body, index);
    if (f && f->kind == "cylinder")
      return name;
  }
  return {};
}

Tolerance G6(uint64_t featureId) {
  Tolerance t;
  t.ref = ElementRef{featureId, "1/face0"};
  t.isoClass = "g6";
  return t;
}

} // namespace

TEST_CASE("A tolerance is stored per element and replaces in place",
          "[tolerances]") {
  auto doc = ShaftDoc();
  const uint64_t id = doc->GetFeature(0)->GetId();

  const uint64_t firstId = doc->SetTolerance(G6(id)).id;
  CHECK(firstId != 0);
  CHECK(doc->GetTolerances().size() == 1);

  // The same face cannot be two sizes at once, so a second set REPLACES the
  // first rather than stacking a contradiction the checker would have to
  // pick between.
  Tolerance tighter = G6(id);
  tighter.isoClass = "h6";
  const uint64_t replacedId = doc->SetTolerance(tighter).id;
  REQUIRE(doc->GetTolerances().size() == 1);
  CHECK(doc->GetTolerances()[0].isoClass == "h6");
  // ...and it is the same tolerance, edited: a stack naming it follows.
  CHECK(replacedId == firstId);

  // A different face is a different tolerance.
  Tolerance other = G6(id);
  other.ref.name = "1/cap0";
  doc->SetTolerance(other);
  CHECK(doc->GetTolerances().size() == 2);

  CHECK(doc->ToleranceFor(ElementRef{id, "1/face0"}) != nullptr);
  CHECK(doc->ToleranceFor(ElementRef{id, "nope"}) == nullptr);
  CHECK(doc->ToleranceFor(ElementRef{}) == nullptr);
}

// The claim the whole design rests on: a size tolerance moves no surface, so
// recording one must rebuild nothing. If this ever fails, tolerances have
// leaked into the regen chain and every tolerance edit costs a regeneration.
TEST_CASE("A tolerance edit rebuilds zero features", "[tolerances]") {
  auto doc = ShaftDoc();
  const uint64_t id = doc->GetFeature(0)->GetId();
  const uint64_t versionBefore = doc->Version();
  const double volumeBefore = doc->GetBodies().at(0).shape.Volume();

  const uint64_t tolId = doc->SetTolerance(G6(id)).id;
  CHECK(doc->Version() == versionBefore);

  doc->RemoveTolerance(tolId);
  CHECK(doc->Version() == versionBefore);
  CHECK(doc->GetBodies().at(0).shape.Volume() == Approx(volumeBefore));
}

TEST_CASE("Tolerance commands undo and redo to the same ids", "[tolerances]") {
  auto doc = ShaftDoc();
  const uint64_t id = doc->GetFeature(0)->GetId();
  CommandStack stack;

  auto set = std::make_unique<SetToleranceCommand>(G6(id));
  SetToleranceCommand* raw = set.get();
  stack.Execute(std::move(set), *doc);
  const uint64_t assigned = raw->ToleranceId();
  REQUIRE(assigned != 0);
  REQUIRE(doc->GetTolerances().size() == 1);

  stack.Undo(*doc);
  CHECK(doc->GetTolerances().empty());
  stack.Redo(*doc);
  REQUIRE(doc->GetTolerances().size() == 1);
  // Redo must land the SAME id: anything holding one would otherwise be
  // pointing at a tolerance that no longer exists.
  CHECK(doc->GetTolerances()[0].id == assigned);

  // Replacing and undoing restores the tolerance that was there before,
  // not merely "no tolerance".
  Tolerance tighter = G6(id);
  tighter.isoClass = "h6";
  stack.Execute(std::make_unique<SetToleranceCommand>(tighter), *doc);
  REQUIRE(doc->GetTolerances().size() == 1);
  CHECK(doc->GetTolerances()[0].isoClass == "h6");
  stack.Undo(*doc);
  REQUIRE(doc->GetTolerances().size() == 1);
  CHECK(doc->GetTolerances()[0].isoClass == "g6");

  stack.Execute(std::make_unique<ClearToleranceCommand>(assigned), *doc);
  CHECK(doc->GetTolerances().empty());
  stack.Undo(*doc);
  REQUIRE(doc->GetTolerances().size() == 1);
  CHECK(doc->GetTolerances()[0].id == assigned);
  CHECK(doc->GetTolerances()[0].isoClass == "g6");
}

TEST_CASE("Tolerances round-trip through a save", "[tolerances]") {
  auto doc = ShaftDoc();
  const uint64_t id = doc->GetFeature(0)->GetId();
  doc->SetTolerance(G6(id));
  Tolerance explicitPair;
  explicitPair.ref = ElementRef{id, "1/cap0"};
  explicitPair.lower = -0.02;
  explicitPair.upper = 0.05;
  explicitPair.comment = "off the drawing";
  doc->SetTolerance(explicitPair);

  const std::filesystem::path path = std::filesystem::temp_directory_path() /
                                     "designer_tolerance_roundtrip.json";
  REQUIRE(DocumentIO::Save(*doc, path.string()).has_value());
  auto loaded = DocumentIO::Load(path.string());
  REQUIRE(loaded.has_value());
  Document& reloaded = **loaded;
  REQUIRE(reloaded.GetTolerances().size() == 2);

  const Tolerance* a = reloaded.ToleranceFor(ElementRef{id, "1/face0"});
  REQUIRE(a != nullptr);
  CHECK(a->isoClass == "g6");
  const Tolerance* b = reloaded.ToleranceFor(ElementRef{id, "1/cap0"});
  REQUIRE(b != nullptr);
  CHECK(b->isoClass.empty());
  CHECK(b->lower == Approx(-0.02));
  CHECK(b->upper == Approx(0.05));
  CHECK(b->comment == "off the drawing");
  // The id counter must clear the loaded tolerances, or the next feature
  // added collides with one.
  CHECK(reloaded.GetTolerances()[0].id != 0);
  std::filesystem::remove(path);
}

// A document without tolerances must serialize exactly as it did before v98,
// which is what keeps every existing golden valid.
TEST_CASE("No tolerances writes no key", "[tolerances]") {
  auto doc = ShaftDoc();
  const std::filesystem::path path =
      std::filesystem::temp_directory_path() / "designer_tolerance_absent.json";
  REQUIRE(DocumentIO::Save(*doc, path.string()).has_value());
  std::ifstream in(path);
  const std::string text((std::istreambuf_iterator<char>(in)),
                         std::istreambuf_iterator<char>());
  CHECK(text.find("tolerances") == std::string::npos);
  std::filesystem::remove(path);
}

TEST_CASE("A copied document carries its tolerances", "[tolerances]") {
  auto doc = ShaftDoc();
  const uint64_t id = doc->GetFeature(0)->GetId();
  doc->SetTolerance(G6(id));
  Document copy(*doc);
  REQUIRE(copy.GetTolerances().size() == 1);
  CHECK(copy.GetTolerances()[0].isoClass == "g6");
  CHECK(copy.ToleranceFor(ElementRef{id, "1/face0"}) != nullptr);
}

// A distance tolerance is a different SUBJECT from a size on the same face,
// so the two coexist — and the size lookup must not hand check_fits a
// statement about a gap when it asked how big a bore is.
TEST_CASE("A size and a distance from the same face coexist", "[tolerances]") {
  auto doc = ShaftDoc();
  const uint64_t id = doc->GetFeature(0)->GetId();

  doc->SetTolerance(G6(id));
  Tolerance span;
  span.ref = ElementRef{id, "1/face0"};
  span.ref2 = ElementRef{id, "1/cap0"};
  span.lower = -0.05;
  span.upper = 0.05;
  doc->SetTolerance(span);
  REQUIRE(doc->GetTolerances().size() == 2);

  // The size lookup answers with the SIZE, not the distance that happens to
  // start on the same face.
  const Tolerance* size = doc->ToleranceFor(ElementRef{id, "1/face0"});
  REQUIRE(size != nullptr);
  CHECK(size->isoClass == "g6");
  CHECK_FALSE(size->IsDistance());

  // A second distance between the SAME ordered pair replaces; the reverse
  // pair is a different subject and does not.
  Tolerance again = span;
  again.lower = -0.02;
  again.upper = 0.02;
  doc->SetTolerance(again);
  CHECK(doc->GetTolerances().size() == 2);
  Tolerance reversed;
  reversed.ref = ElementRef{id, "1/cap0"};
  reversed.ref2 = ElementRef{id, "1/face0"};
  reversed.lower = -0.05;
  reversed.upper = 0.05;
  doc->SetTolerance(reversed);
  CHECK(doc->GetTolerances().size() == 3);
}

TEST_CASE("A distance tolerance round-trips with both refs", "[tolerances]") {
  auto doc = ShaftDoc();
  const uint64_t id = doc->GetFeature(0)->GetId();
  Tolerance span;
  span.ref = ElementRef{id, "1/face0"};
  span.ref2 = ElementRef{id, "1/cap0"};
  span.lower = -0.05;
  span.upper = 0.05;
  doc->SetTolerance(span);

  const std::filesystem::path path = std::filesystem::temp_directory_path() /
                                     "designer_tolerance_distance.json";
  REQUIRE(DocumentIO::Save(*doc, path.string()).has_value());
  auto loaded = DocumentIO::Load(path.string());
  REQUIRE(loaded.has_value());
  Document& reloaded = **loaded;
  REQUIRE(reloaded.GetTolerances().size() == 1);
  const Tolerance& got = reloaded.GetTolerances()[0];
  CHECK(got.IsDistance());
  CHECK(got.ref.name == "1/face0");
  CHECK(got.ref2.name == "1/cap0");
  CHECK(got.lower == Approx(-0.05));
  // A distance must NOT come back as a size tolerance on its first face.
  CHECK(reloaded.ToleranceFor(ElementRef{id, "1/face0"}) == nullptr);
  std::filesystem::remove(path);
}

// Regression: SetToleranceCommand snapshotted its previous value with
// ToleranceFor, which answers about a face's SIZE. Replacing a DISTANCE
// tolerance then either found nothing (and undo deleted the band instead of
// restoring it) or found the face's unrelated size tolerance (and undo
// restored THAT, leaving the edit standing). Both look like a working undo
// until you check what came back.
TEST_CASE("Undo restores a replaced DISTANCE tolerance", "[tolerances]") {
  auto doc = ShaftDoc();
  const uint64_t id = doc->GetFeature(0)->GetId();
  CommandStack stack;

  Tolerance span;
  span.ref = ElementRef{id, "1/face0"};
  span.ref2 = ElementRef{id, "1/cap0"};
  span.lower = -0.05;
  span.upper = 0.05;
  stack.Execute(std::make_unique<SetToleranceCommand>(span), *doc);
  REQUIRE(doc->GetTolerances().size() == 1);

  Tolerance tighter = span;
  tighter.lower = -0.01;
  tighter.upper = 0.01;
  stack.Execute(std::make_unique<SetToleranceCommand>(tighter), *doc);
  REQUIRE(doc->GetTolerances().size() == 1);
  CHECK(doc->GetTolerances()[0].upper == Approx(0.01));

  stack.Undo(*doc);
  REQUIRE(doc->GetTolerances().size() == 1);
  CHECK(doc->GetTolerances()[0].upper == Approx(0.05));
  CHECK(doc->GetTolerances()[0].IsDistance());
}

// The nastier half of the same bug: a face carrying BOTH a size and a
// distance. Replacing the distance must not snapshot the size.
TEST_CASE("Undo of a distance edit leaves a coexisting size alone",
          "[tolerances]") {
  auto doc = ShaftDoc();
  const uint64_t id = doc->GetFeature(0)->GetId();
  CommandStack stack;
  doc->SetTolerance(G6(id)); // a SIZE on 1/face0

  Tolerance span;
  span.ref = ElementRef{id, "1/face0"};
  span.ref2 = ElementRef{id, "1/cap0"};
  span.lower = -0.05;
  span.upper = 0.05;
  stack.Execute(std::make_unique<SetToleranceCommand>(span), *doc);
  Tolerance tighter = span;
  tighter.upper = 0.01;
  stack.Execute(std::make_unique<SetToleranceCommand>(tighter), *doc);
  REQUIRE(doc->GetTolerances().size() == 2);

  stack.Undo(*doc);
  REQUIRE(doc->GetTolerances().size() == 2);
  // The distance came back to its old band...
  const Tolerance* dist = doc->ToleranceForSubject(span.ref, span.ref2);
  REQUIRE(dist != nullptr);
  CHECK(dist->upper == Approx(0.05));
  // ...and the size on the same face was never touched.
  const Tolerance* size = doc->ToleranceFor(ElementRef{id, "1/face0"});
  REQUIRE(size != nullptr);
  CHECK(size->isoClass == "g6");
}

// The stack-up arithmetic. Signs are the whole of it: a term that SUBTRACTS
// contributes its UPPER deviation to the minimum, and getting that backwards
// produces a stack wrong by twice the band that looks entirely reasonable.
TEST_CASE("A stack sums worst case, with signs", "[tolerances]") {
  auto doc = ShaftDoc();
  const uint64_t id = doc->GetFeature(0)->GetId();

  // Two explicit bands on the same body, so the nominals are known exactly:
  // the Ø20 face, and its 40 mm length between the two caps.
  const auto ends = EndFaces(*doc);
  Tolerance dia;
  dia.ref = ElementRef{id, RoundFace(*doc)};
  dia.lower = -0.10;
  dia.upper = 0.20;
  const uint64_t diaId = doc->SetTolerance(dia).id;

  Tolerance len;
  len.ref = ElementRef{id, ends.first};
  len.ref2 = ElementRef{id, ends.second};
  len.lower = -0.01;
  len.upper = 0.05;
  const uint64_t lenId = doc->SetTolerance(len).id;

  std::string why;
  auto sum = tolstack::Sum(*doc, {{diaId, false}, {lenId, false}}, &why);
  INFO(why);
  REQUIRE(sum.has_value());
  REQUIRE(sum->terms.size() == 2);
  CHECK(sum->nominal == Approx(60.0));           // 20 + 40
  CHECK(sum->min == Approx(60.0 - 0.10 - 0.01)); // both at their lowest
  CHECK(sum->max == Approx(60.0 + 0.20 + 0.05));

  // Subtracting flips which deviation lands on which end.
  sum = tolstack::Sum(*doc, {{lenId, false}, {diaId, true}}, &why);
  INFO(why);
  REQUIRE(sum.has_value());
  CHECK(sum->nominal == Approx(20.0)); // 40 - 20
  // min = (40 - 0.01) - (20 + 0.20); max = (40 + 0.05) - (20 - 0.10)
  CHECK(sum->min == Approx(19.79));
  CHECK(sum->max == Approx(20.15));
}

TEST_CASE("A stack refuses rather than guessing", "[tolerances]") {
  auto doc = ShaftDoc();
  const uint64_t id = doc->GetFeature(0)->GetId();
  const uint64_t only = doc->SetTolerance(G6(id)).id;
  std::string why;

  // One term is a tolerance, not a stack.
  CHECK_FALSE(tolstack::Sum(*doc, {{only, false}}, &why).has_value());
  CHECK(why.find("at least two") != std::string::npos);
  CHECK_FALSE(tolstack::Sum(*doc, {}, &why).has_value());

  // An id nobody set.
  CHECK_FALSE(
      tolstack::Sum(*doc, {{only, false}, {9999, false}}, &why).has_value());
  CHECK(why.find("9999") != std::string::npos);

  // A term whose geometry is gone has no nominal to add, and is refused
  // rather than counted as zero — which would silently shorten the stack.
  Tolerance dangling;
  dangling.ref = ElementRef{id, "no-such-face"};
  dangling.lower = -0.1;
  dangling.upper = 0.1;
  const uint64_t bad = doc->SetTolerance(dangling).id;
  CHECK_FALSE(
      tolstack::Sum(*doc, {{only, false}, {bad, false}}, &why).has_value());
  CHECK(why.find("no longer resolves") != std::string::npos);
}

// A class-based term contributes the band its class implies AT ITS OWN SIZE,
// not a band copied from somewhere else in the chain.
TEST_CASE("A stack reads each class at its own size", "[tolerances]") {
  auto doc = ShaftDoc();
  const uint64_t id = doc->GetFeature(0)->GetId();
  Tolerance round;
  round.ref = ElementRef{id, RoundFace(*doc)};
  round.isoClass = "g6"; // Ø20 g6: -7/-20 um
  const uint64_t g6 = doc->SetTolerance(round).id;
  const auto ends = EndFaces(*doc);
  Tolerance len;
  len.ref = ElementRef{id, ends.first};
  len.ref2 = ElementRef{id, ends.second};
  len.lower = 0.0;
  len.upper = 0.0;
  const uint64_t lenId = doc->SetTolerance(len).id;

  std::string why;
  const auto sum = tolstack::Sum(*doc, {{g6, false}, {lenId, false}}, &why);
  INFO(why);
  REQUIRE(sum.has_value());
  CHECK(sum->terms[0].upper == Approx(-0.007));
  CHECK(sum->terms[0].lower == Approx(-0.020));
  CHECK(sum->nominal == Approx(60.0));
  CHECK(sum->max == Approx(60.0 - 0.007));
  CHECK(sum->min == Approx(60.0 - 0.020));
}

// ---- Statistical stack-ups (docs/tolerances/README.md#statistical-stack-ups)
namespace {

// The shaft's Ø20 face and its 40 mm length, each with its own band: the
// nominals are exact, so every number below is worked by hand.
struct TwoTerms {
  std::unique_ptr<Document> doc;
  uint64_t dia = 0, len = 0;
};

TwoTerms ShaftTerms(double diaLower, double diaUpper, double lenLower,
                    double lenUpper) {
  TwoTerms t{ShaftDoc()};
  const uint64_t id = t.doc->GetFeature(0)->GetId();
  Tolerance dia;
  dia.ref = ElementRef{id, RoundFace(*t.doc)};
  dia.lower = diaLower;
  dia.upper = diaUpper;
  t.dia = t.doc->SetTolerance(dia).id;
  const auto ends = EndFaces(*t.doc);
  Tolerance len;
  len.ref = ElementRef{id, ends.first};
  len.ref2 = ElementRef{id, ends.second};
  len.lower = lenLower;
  len.upper = lenUpper;
  t.len = t.doc->SetTolerance(len).id;
  return t;
}

tolstack::Result SumOf(const TwoTerms& t,
                       const std::vector<tolstack::Term>& terms) {
  std::string why;
  auto sum = tolstack::Sum(*t.doc, terms, &why);
  INFO(why);
  REQUIRE(sum.has_value());
  return *sum;
}

tolstack::MonteCarlo Run(const tolstack::Result& sum, int64_t trials,
                         uint64_t seed, const tolstack::Limits& limits = {}) {
  std::string why;
  const auto mc = tolstack::Simulate(sum, {trials, seed}, limits, &why);
  INFO(why);
  REQUIRE(mc.has_value());
  return *mc;
}

constexpr auto kNormal = tolstack::Distribution::Normal;
constexpr auto kUniform = tolstack::Distribution::Uniform;

} // namespace

TEST_CASE("RSS adds the bands' sigmas in quadrature", "[tolerances]") {
  // ±0.1 and ±0.2, both normal: ±√(0.1² + 0.2²) = ±√0.05 about 60.
  {
    const TwoTerms t = ShaftTerms(-0.1, 0.1, -0.2, 0.2);
    const auto sum = SumOf(t, {{t.dia, false}, {t.len, false}});
    CHECK(sum.rss.mean == Approx(60.0));
    CHECK(sum.rss.sigma == Approx(std::sqrt(0.05) / 3.0));
    CHECK(sum.rss.max - sum.rss.mean == Approx(0.2236068).epsilon(1e-6));
    CHECK(sum.rss.mean - sum.rss.min == Approx(0.2236068).epsilon(1e-6));
    // Worst case is unchanged: the bands simply add.
    CHECK(sum.max == Approx(60.3));
    CHECK(sum.min == Approx(59.7));
  }
  // An asymmetric band shifts the mean to its centre, and a subtracted term
  // shifts it the other way.
  {
    const TwoTerms t = ShaftTerms(-0.1, 0.2, 0.0, 0.0);
    auto sum = SumOf(t, {{t.dia, false}, {t.len, false}});
    CHECK(sum.terms[0].mean == Approx(20.05));
    CHECK(sum.rss.mean == Approx(60.05));
    CHECK(sum.rss.max - sum.rss.mean == Approx(0.15));
    sum = SumOf(t, {{t.len, false}, {t.dia, true}});
    CHECK(sum.rss.mean == Approx(40.0 - 20.05)); // 19.95
    CHECK(sum.rss.max - sum.rss.mean == Approx(0.15));
  }
  // Two uniform ±0.1: σ = 0.1/√3 each, ±3·√(2·0.01/3).
  {
    const TwoTerms t = ShaftTerms(-0.1, 0.1, -0.1, 0.1);
    const auto sum =
        SumOf(t, {{t.dia, false, kUniform}, {t.len, false, kUniform}});
    CHECK(sum.terms[0].sigma == Approx(0.1 / std::sqrt(3.0)));
    CHECK(sum.rss.max - sum.rss.mean ==
          Approx(3.0 * std::sqrt(2.0 * 0.01 / 3.0)));
    CHECK(sum.rss.max - sum.rss.mean == Approx(0.244949).epsilon(1e-5));
  }
}

TEST_CASE("Monte Carlo matches the closed forms", "[tolerances]") {
  // Two uniform ±h sum to a triangle on [-2h, 2h]: the fraction above +h is
  // exactly 1/8. The standard error at 10^5 trials is √(1/8·7/8/10^5) =
  // 0.00105; allow four.
  {
    const double h = 0.1;
    const TwoTerms t = ShaftTerms(-h, h, -h, h);
    const auto sum =
        SumOf(t, {{t.dia, false, kUniform}, {t.len, false, kUniform}});
    tolstack::Limits above;
    above.max = 60.0 + h;
    const auto mc = Run(sum, 100000, 1, above);
    const double fraction = static_cast<double>(mc.outside) / 100000.0;
    CHECK(std::abs(fraction - 0.125) < 0.0042);
    CHECK(mc.mean == Approx(60.0).margin(0.002));
  }
  // A normal term truncated at its band (±3σ) has σ = 0.98658·h/3
  // (1 − 6φ(3)/(2Φ(3) − 1) under the root); the stack's sampled σ is within
  // 1 % of the root sum of those.
  {
    const TwoTerms t = ShaftTerms(-0.1, 0.1, -0.2, 0.2);
    const auto sum = SumOf(t, {{t.dia, false}, {t.len, false}});
    const auto mc = Run(sum, 100000, 1);
    const double phi3 = std::exp(-4.5) / std::sqrt(2.0 * std::numbers::pi);
    const double bigPhi3 = 0.5 * std::erfc(-3.0 / std::sqrt(2.0));
    const double shrink = std::sqrt(1.0 - 6.0 * phi3 / (2.0 * bigPhi3 - 1.0));
    CHECK(shrink == Approx(0.98658).epsilon(1e-5));
    const double expected = shrink * std::sqrt(0.05) / 3.0;
    CHECK(std::abs(mc.sigma - expected) < 0.01 * expected);
    // No sample lies outside worst case: a part outside its band is
    // rejected, not assembled.
    CHECK(mc.sampledMin >= sum.min - 1e-12);
    CHECK(mc.sampledMax <= sum.max + 1e-12);
    CHECK(mc.low < mc.mean);
    CHECK(mc.high > mc.mean);
    CHECK(mc.low >= mc.sampledMin);
    CHECK(mc.high <= mc.sampledMax);
    // Without limits nothing is judged.
    CHECK(mc.outside == 0);
  }
}

TEST_CASE("A Monte Carlo run replays from its seed", "[tolerances]") {
  const TwoTerms t = ShaftTerms(-0.1, 0.2, -0.05, 0.05);
  const auto sum = SumOf(
      t, {{t.len, false}, {t.dia, true, tolstack::Distribution::Uniform}});
  const auto a = Run(sum, 20000, 7);
  const auto b = Run(sum, 20000, 7);
  CHECK(a.mean == b.mean);
  CHECK(a.sigma == b.sigma);
  CHECK(a.low == b.low);
  CHECK(a.high == b.high);
  CHECK(a.sampledMin == b.sampledMin);
  CHECK(a.sampledMax == b.sampledMax);
  CHECK(a.seed == 7);
  const auto c = Run(sum, 20000, 8);
  CHECK(c.mean != a.mean);
  // Another seed, another sample of the same stack: inside the error.
  CHECK(std::abs(c.mean - a.mean) < 8.0 * a.sigma / std::sqrt(20000.0));
  CHECK(c.mean ==
        Approx(sum.rss.mean).margin(5.0 * a.sigma / std::sqrt(20000.0)));
}

TEST_CASE("A statistical stack refuses rather than guessing", "[tolerances]") {
  tolstack::Distribution d = kNormal;
  std::string why;
  CHECK_FALSE(tolstack::ParseDistribution("gaussian", d, &why));
  CHECK(why.find("normal, uniform") != std::string::npos);
  CHECK(d == kNormal);
  CHECK(tolstack::ParseDistribution("uniform", d, &why));
  CHECK(d == kUniform);

  const TwoTerms t = ShaftTerms(-0.1, 0.1, -0.2, 0.2);
  const auto sum = SumOf(t, {{t.dia, false}, {t.len, false}});
  CHECK_FALSE(tolstack::Simulate(sum, {0, 1}, {}, &why).has_value());
  CHECK(why.find("trials") != std::string::npos);
  CHECK_FALSE(tolstack::Simulate(sum, {tolstack::kMaxTrials + 1, 1}, {}, &why)
                  .has_value());
  tolstack::Limits backwards;
  backwards.min = 61.0;
  backwards.max = 59.0;
  CHECK_FALSE(tolstack::Simulate(sum, {100, 1}, backwards, &why).has_value());
  CHECK(why.find("wrong way round") != std::string::npos);
}

// ---- Geometric tolerances on the part
// (docs/tolerances/README.md#geometric-tolerances)
namespace {

GeometricTolerance Frame(GeoSymbol symbol, double zone, ElementRef on,
                         std::vector<std::string> datums = {}) {
  GeometricTolerance g;
  g.refs = {std::move(on)};
  g.fcf.symbol = symbol;
  g.fcf.tolerance = zone;
  g.fcf.datums = std::move(datums);
  return g;
}

} // namespace

TEST_CASE("Datum features and frames are stored, replaced and undone",
          "[tolerances][gdt]") {
  auto doc = ShaftDoc();
  const uint64_t id = doc->GetFeature(0)->GetId();
  const auto ends = EndFaces(*doc);
  const ElementRef a{id, ends.first}, b{id, ends.second};
  const ElementRef round{id, RoundFace(*doc)};
  const uint64_t version = doc->Version();
  CommandStack stack;

  auto setA = std::make_unique<SetDatumFeatureCommand>(DatumFeature{0, "A", a});
  SetDatumFeatureCommand* rawA = setA.get();
  stack.Execute(std::move(setA), *doc);
  const uint64_t aId = rawA->DatumId();
  REQUIRE(doc->GetDatumFeatures().size() == 1);
  CHECK(doc->DatumFeatureWithLetter("A")->ref.name == a.name);
  stack.Execute(
      std::make_unique<SetDatumFeatureCommand>(DatumFeature{0, "B", b}), *doc);

  auto pos = Frame(GeoSymbol::Position, 0.1, round, {"A", "B"});
  pos.fcf.diameterZone = true;
  pos.fcf.modifier = MaterialModifier::Mmc;
  REQUIRE(doc->CheckGeometricTolerance(pos).empty());
  auto setPos = std::make_unique<SetGeometricToleranceCommand>(pos);
  SetGeometricToleranceCommand* rawPos = setPos.get();
  stack.Execute(std::move(setPos), *doc);
  const uint64_t posId = rawPos->FrameId();
  REQUIRE(doc->GetGeometricTolerances().size() == 1);

  // A GD&T edit is design intent: it rebuilds nothing.
  CHECK(doc->Version() == version);

  // The face that carries A takes another letter: the same datum feature,
  // its id kept -- refused while a frame names A.
  CHECK(doc->CheckDatumFeature({0, "C", a})
            .find("named by the position "
                  "frame") != std::string::npos);

  // A frame replaced by its id, then undone back.
  GeometricTolerance wider = *doc->FindGeometricTolerance(posId);
  wider.fcf.tolerance = 0.2;
  stack.Execute(std::make_unique<SetGeometricToleranceCommand>(wider), *doc);
  REQUIRE(doc->GetGeometricTolerances().size() == 1);
  CHECK(doc->FindGeometricTolerance(posId)->fcf.tolerance.value == Approx(0.2));
  stack.Undo(*doc);
  CHECK(doc->FindGeometricTolerance(posId)->fcf.tolerance.value == Approx(0.1));

  // Cleared and restored with their ids.
  stack.Execute(std::make_unique<ClearToleranceCommand>(posId), *doc);
  CHECK(doc->GetGeometricTolerances().empty());
  REQUIRE(doc->CheckRemoveGdt(aId).empty()); // no frame names A now
  stack.Execute(std::make_unique<ClearToleranceCommand>(aId), *doc);
  CHECK(doc->FindDatumFeature(aId) == nullptr);
  stack.Undo(*doc);
  stack.Undo(*doc);
  CHECK(doc->FindDatumFeature(aId) != nullptr);
  REQUIRE(doc->FindGeometricTolerance(posId) != nullptr);
  CHECK(doc->FindGeometricTolerance(posId)->fcf.datums ==
        std::vector<std::string>{"A", "B"});
  CHECK(doc->Version() == version);
}

TEST_CASE("Datum features and frames refuse rather than guess",
          "[tolerances][gdt]") {
  auto doc = ShaftDoc();
  const uint64_t id = doc->GetFeature(0)->GetId();
  const auto ends = EndFaces(*doc);
  const ElementRef a{id, ends.first}, b{id, ends.second};
  const ElementRef round{id, RoundFace(*doc)};
  doc->SetDatumFeature({0, "A", a});

  // A letter once per part, and one ISO 5459 allows.
  CHECK(doc->CheckDatumFeature({0, "A", b}).find("already on face") !=
        std::string::npos);
  CHECK(doc->CheckDatumFeature({0, "O", b}).find("I, O and Q") !=
        std::string::npos);
  CHECK(doc->CheckDatumFeature({0, "AB", b}).find("one capital letter") !=
        std::string::npos);
  // A frame naming a letter the part has no datum feature for, naming the
  // ones it has.
  CHECK(doc->CheckGeometricTolerance(
               Frame(GeoSymbol::Perpendicularity, 0.02, round, {"B"}))
            .find("no datum B (its datum features: A") != std::string::npos);
  // The drawing's rules, from the same function: a form tolerance takes no
  // datum, an orientation one needs one, a zone is wider than zero.
  CHECK(doc->CheckGeometricTolerance(Frame(GeoSymbol::Flatness, 0.05, a, {"A"}))
            .find("form tolerance") != std::string::npos);
  CHECK(doc->CheckGeometricTolerance(Frame(GeoSymbol::Parallelism, 0.05, b))
            .find("measured from a datum") != std::string::npos);
  CHECK(doc->CheckGeometricTolerance(Frame(GeoSymbol::Flatness, 0.0, a))
            .find("wider than zero") != std::string::npos);
  GeometricTolerance none = Frame(GeoSymbol::Flatness, 0.05, a);
  none.refs.clear();
  CHECK(doc->CheckGeometricTolerance(none).find("one or more faces") !=
        std::string::npos);

  // A datum feature a frame names cannot be cleared out from under it.
  const uint64_t frame =
      doc->SetGeometricTolerance(Frame(GeoSymbol::Parallelism, 0.05, b, {"A"}))
          .id;
  const uint64_t aId = doc->DatumFeatureWithLetter("A")->id;
  CHECK(doc->CheckRemoveGdt(aId).find("frame " + std::to_string(frame)) !=
        std::string::npos);
  CHECK(doc->CheckRemoveGdt(frame).empty());
}

TEST_CASE("Datum features and frames round-trip through a save",
          "[tolerances][gdt]") {
  auto doc = ShaftDoc();
  const uint64_t id = doc->GetFeature(0)->GetId();
  const auto ends = EndFaces(*doc);
  const ElementRef a{id, ends.first};
  const ElementRef round{id, RoundFace(*doc)};
  doc->SetDatumFeature({0, "A", a});
  auto pos = Frame(GeoSymbol::Position, 0.1, round, {"A"});
  pos.fcf.diameterZone = true;
  pos.fcf.modifier = MaterialModifier::Lmc;
  doc->SetGeometricTolerance(pos);

  const auto path =
      std::filesystem::temp_directory_path() / "designer_gdt_roundtrip.json";
  REQUIRE(DocumentIO::Save(*doc, path.string()).has_value());
  auto back = DocumentIO::Load(path.string());
  REQUIRE(back.has_value());
  const Document& got = **back;
  REQUIRE(got.GetDatumFeatures().size() == 1);
  CHECK(got.GetDatumFeatures()[0].letter == "A");
  CHECK(got.GetDatumFeatures()[0].ref.name == a.name);
  REQUIRE(got.GetGeometricTolerances().size() == 1);
  const GeometricTolerance& g = got.GetGeometricTolerances()[0];
  CHECK(g.fcf.symbol == GeoSymbol::Position);
  CHECK(g.fcf.tolerance.value == Approx(0.1));
  CHECK(g.fcf.diameterZone);
  CHECK(g.fcf.modifier == MaterialModifier::Lmc);
  CHECK(g.fcf.datums == std::vector<std::string>{"A"});
  REQUIRE(g.refs.size() == 1);
  CHECK(g.refs[0].name == round.name);

  // A file whose frame names a letter the part lacks is refused, naming it.
  std::ifstream in(path);
  nlohmann::json j;
  in >> j;
  in.close();
  j["geometric_tolerances"][0]["datums"] = {"B"};
  std::ofstream(path) << j.dump();
  const auto refused = DocumentIO::Load(path.string());
  REQUIRE_FALSE(refused.has_value());
  CHECK(refused.error().find("no datum B") != std::string::npos);
  std::filesystem::remove(path);
}
