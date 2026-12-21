// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Heavy features off the frame, the core half
// (docs/ui/long-operations.md#heavy-features): a document that builds them
// so stops its regeneration at one, the job regenerates the part from it to
// the end on its own copy, on deep copies of what it reads, the landing
// adopts that and executes nothing, a heavy evaluation is found by every
// document of the session, and a cancel keeps nothing and leaves the
// evaluation marked not built.

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "core/Document.h"
#include "core/HeavyBuild.h"
#include "core/Measure.h"
#include "core/features/BooleanFeature.h"
#include "core/features/DeleteFaceFeature.h"
#include "core/features/FilletFeature.h"
#include "core/io/Serialization.h"

#include <TopExp_Explorer.hxx>

#include <atomic>
#include <chrono>
#include <limits>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <vector>

using Catch::Matchers::WithinRel;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kBlock = 40.0 * 30.0 * 20.0;

const Body* BodyOf(const Document& doc, uint64_t createdBy) {
  for (const Body& b : doc.GetBodies())
    if (b.createdBy == createdBy)
      return &b;
  return nullptr;
}

ElementRef FaceAt(const Body& body, const glm::dvec3& p) {
  std::string best;
  double bestD = std::numeric_limits<double>::infinity();
  for (const auto& [idx, name] : body.elementMap.names) {
    const auto d = Measure::DistanceToElementAt(body, true, idx, p, 1e-3);
    if (d && *d < bestD) {
      bestD = *d;
      best = name;
    }
  }
  REQUIRE_FALSE(best.empty());
  return ElementRef{body.createdBy, best};
}

// The 40x30x20 block with a D10 through bore; the body's createdBy.
uint64_t BlockWithBore(Document& doc) {
  doc.AddFeature(
      std::make_unique<BoxFeature>("Block", glm::dvec3(0.0), 40, 30, 20));
  const uint64_t block = doc.GetFeature(doc.FeatureCount() - 1)->GetId();
  doc.AddFeature(std::make_unique<CylinderFeature>(
      "Bore", glm::dvec3(20, 15, -1), glm::dvec3(0, 0, 1), 5.0, 22.0));
  const uint64_t tool = doc.GetFeature(doc.FeatureCount() - 1)->GetId();
  doc.AddFeature(
      std::make_unique<BooleanFeature>("Op", block, tool, BooleanOp::Subtract));
  return doc.GetFeature(doc.FeatureCount() - 1)->GetId();
}

std::unique_ptr<Feature> FillBore(const Document& doc, uint64_t body) {
  return std::make_unique<DeleteFaceFeature>(
      "Fill", body,
      std::vector<ElementRef>{FaceAt(*BodyOf(doc, body), {25, 15, 10})});
}

// Every Delete Face builds off the frame, whatever it is estimated at, and
// nothing a previous case built is found.
struct Forced {
  Forced() {
    heavy::SetTestOptions({true, 0});
    heavy::ForgetAll();
  }
  ~Forced() {
    heavy::SetTestOptions({});
    heavy::ForgetAll();
  }
};

// What the job does: its copy of the part's tail (Start, on the main
// thread), regenerated on the worker -- here the test's thread.
std::shared_ptr<heavy::Request> Build(const Document& doc) {
  std::shared_ptr<heavy::Request> job = doc.SnapshotRest();
  REQUIRE(job != nullptr);
  REQUIRE(heavy::Run(*job, nullptr, nullptr));
  return job;
}

// ...and its landing (Finish): what it filed into the store, its
// evaluations into the part.
bool Land(Document& doc, heavy::Request& job) {
  for (heavy::Built& b : job.filed)
    heavy::Put(std::move(b));
  job.filed.clear();
  return doc.LandBuild(job);
}

ElementRef EdgeAt(const Body& body, const glm::dvec3& p) {
  std::string best;
  double bestD = std::numeric_limits<double>::infinity();
  for (const auto& [idx, name] : body.elementMap.edgeNames) {
    const auto d = Measure::DistanceToElementAt(body, false, idx, p, 1e-3);
    if (d && *d < bestD) {
      bestD = *d;
      best = name;
    }
  }
  REQUIRE_FALSE(best.empty());
  return ElementRef{body.createdBy, best};
}

// The block with its bore filled, then what follows it: a spare body made
// before the fill that nothing touches, a notch cut out of a corner, a boss
// joined on top, and a round on the edge the notch made. Built inline (a
// document that does not build off the frame); the features are what a
// test clones into one that does.
struct Tail {
  Document doc;
  uint64_t fill = 0, boss = 0, joined = 0, spare = 0;
  explicit Tail(double bossRadius = 3.0) {
    const uint64_t body = BlockWithBore(doc);
    doc.AddFeature(
        std::make_unique<BoxFeature>("Spare", glm::dvec3(60, 0, 0), 5, 5, 5));
    spare = doc.GetFeature(doc.FeatureCount() - 1)->GetId();
    doc.AddFeature(FillBore(doc, body));
    fill = doc.GetFeature(doc.FeatureCount() - 1)->GetId();
    doc.AddFeature(std::make_unique<BoxFeature>("Notch", glm::dvec3(-1, -1, 15),
                                                11, 11, 10));
    const uint64_t notch = doc.GetFeature(doc.FeatureCount() - 1)->GetId();
    doc.AddFeature(std::make_unique<BooleanFeature>("Cut", body, notch,
                                                    BooleanOp::Subtract));
    const uint64_t cut = doc.GetFeature(doc.FeatureCount() - 1)->GetId();
    doc.AddFeature(std::make_unique<CylinderFeature>(
        "Boss", glm::dvec3(30, 20, 19), glm::dvec3(0, 0, 1), bossRadius, 6.0));
    boss = doc.GetFeature(doc.FeatureCount() - 1)->GetId();
    doc.AddFeature(
        std::make_unique<BooleanFeature>("Join", cut, boss, BooleanOp::Union));
    joined = doc.GetFeature(doc.FeatureCount() - 1)->GetId();
    const Body* b = BodyOf(doc, joined);
    REQUIRE(b != nullptr);
    doc.AddFeature(std::make_unique<FilletFeature>(
        "Round", std::vector{EdgeAt(*b, {10, 10, 17.5})}, 1.0));
    REQUIRE(doc.Regenerate());
    REQUIRE_FALSE(doc.HasUnbuilt());
    // What it built inline is not what the tests below may find.
    heavy::ForgetAll();
  }
  // The same features in a document that builds off the frame: stopped at
  // the fill.
  void CopyInto(Document& into) const {
    into.SetBuildsOffFrame(true);
    {
      const Document::BulkEdit bulk(into);
      for (const auto& f : doc.GetFeatures())
        into.AddFeature(f->Clone());
    }
    REQUIRE(into.PendingBuild() != nullptr);
    REQUIRE(into.PendingBuild()->featureId == fill);
  }
};

// Every body of `a` has a body in `b` by the same feature, of the same
// volume.
void SameVolumes(const Document& a, const Document& b) {
  REQUIRE(a.GetBodies().size() == b.GetBodies().size());
  for (const Body& x : a.GetBodies()) {
    const Body* y = BodyOf(b, x.createdBy);
    REQUIRE(y != nullptr);
    CHECK_THAT(x.shape.Volume(), WithinRel(y->shape.Volume(), 1e-9));
  }
}

// Whether two shapes share a TShape anywhere in them.
bool ShareTShape(const CADShape& a, const CADShape& b) {
  std::set<const void*> seen;
  for (TopExp_Explorer e(a.GetShape(), TopAbs_FACE); e.More(); e.Next())
    seen.insert(e.Current().TShape().get());
  for (TopExp_Explorer e(a.GetShape(), TopAbs_EDGE); e.More(); e.Next())
    seen.insert(e.Current().TShape().get());
  for (TopExp_Explorer e(b.GetShape(), TopAbs_FACE); e.More(); e.Next())
    if (seen.count(e.Current().TShape().get()) != 0)
      return true;
  for (TopExp_Explorer e(b.GetShape(), TopAbs_EDGE); e.More(); e.Next())
    if (seen.count(e.Current().TShape().get()) != 0)
      return true;
  return false;
}

} // namespace

TEST_CASE("A heavy feature's estimate is derived from what it would act on",
          "[heavy]") {
  heavy::SetTestOptions({});
  Document doc;
  const uint64_t body = BlockWithBore(doc);
  const auto one = FillBore(doc, body);
  CHECK(one->MayBuildOffFrame());
  CHECK_FALSE(heavy::BuildsOffFrame(*one, doc.GetBodies()));
  // The grill's four holes, 916 faces: well past a frame.
  auto many = std::make_unique<DeleteFaceFeature>(
      "Many", body, std::vector<ElementRef>(916, ElementRef{body, "x"}));
  CHECK(many->BuildCostS(doc.GetBodies(), nullptr) > 10.0);
  CHECK(heavy::BuildsOffFrame(*many, doc.GetBodies()));
  // A feature that does not declare itself heavy never is.
  CHECK_FALSE(doc.GetFeature(0)->MayBuildOffFrame());
}

TEST_CASE("A document that builds off the frame stops at a heavy feature and "
          "lands its build through the regen cache",
          "[heavy]") {
  const Forced forced;
  Document doc;
  doc.SetBuildsOffFrame(true);
  const uint64_t body = BlockWithBore(doc);
  const double before = BodyOf(doc, body)->shape.Volume();
  REQUIRE_THAT(before, WithinRel(kBlock - kPi * 25 * 20, 1e-9));
  doc.AddFeature(FillBore(doc, body));
  const uint64_t fill = doc.GetFeature(doc.FeatureCount() - 1)->GetId();
  // Stopped: building, the bodies those before it, no tip to bake.
  CHECK(doc.BuildStateOf(fill) == Document::BuildState::Building);
  REQUIRE(doc.PendingBuild() != nullptr);
  CHECK(doc.PendingBuild()->featureId == fill);
  CHECK(doc.TipChainHash() == 0);
  CHECK_THAT(BodyOf(doc, body)->shape.Volume(), WithinRel(before, 1e-12));
  // The bodies it reads are the request's.
  CHECK(doc.PendingBuild()->input.size() == doc.GetBodies().size());

  // A feature after it waits.
  doc.AddFeature(std::make_unique<CylinderFeature>(
      "Later", glm::dvec3(5, 5, -1), glm::dvec3(0, 0, 1), 1.0, 22.0));
  const uint64_t later = doc.GetFeature(doc.FeatureCount() - 1)->GetId();
  CHECK(doc.BuildStateOf(later) == Document::BuildState::Waiting);

  // The build, on the part's tail.
  const size_t key = doc.PendingBuild()->hash;
  const std::shared_ptr<heavy::Request> job = Build(doc);
  CHECK(job->hash == key);
  REQUIRE(job->filed.size() == 1); // the fill, for the store
  CHECK(job->filed[0].hash == key);
  REQUIRE(Land(doc, *job));
  CHECK(doc.LastRegenStats().executed == 0);
  CHECK(doc.PendingBuild() == nullptr);
  CHECK_FALSE(doc.HasUnbuilt());
  CHECK(doc.TipChainHash() != 0);
  CHECK_THAT(BodyOf(doc, body)->shape.Volume(), WithinRel(kBlock, 1e-9));
  CHECK(doc.GetFeature(doc.FeatureCount() - 1)->GetError().empty());

  // The same as a build inline, on a document that does not opt in.
  Document inlineDoc;
  const uint64_t b2 = BlockWithBore(inlineDoc);
  heavy::SetTestOptions({});
  inlineDoc.AddFeature(FillBore(inlineDoc, b2));
  CHECK_THAT(BodyOf(inlineDoc, b2)->shape.Volume(), WithinRel(kBlock, 1e-12));
}

TEST_CASE("A finished build is found by every document of the session",
          "[heavy]") {
  const Forced forced;
  Document doc;
  doc.SetBuildsOffFrame(true);
  const uint64_t body = BlockWithBore(doc);
  doc.AddFeature(FillBore(doc, body));
  // Named: the range of `Build(doc)->filed` would die before the loop where
  // the compiler does not extend it (P2718, GCC 15).
  const std::shared_ptr<heavy::Request> job = Build(doc);
  for (heavy::Built& b : job->filed)
    heavy::Put(std::move(b));
  REQUIRE(heavy::StoreSize() == 1);

  // A second part with the same recipe -- a reopen, a copy -- is built at
  // once, executing nothing for it.
  Document again;
  again.SetBuildsOffFrame(true);
  const uint64_t b2 = BlockWithBore(again);
  again.AddFeature(FillBore(again, b2));
  CHECK(again.PendingBuild() == nullptr);
  CHECK_FALSE(again.HasUnbuilt());
  CHECK(again.LastRegenStats().executed == 0);
  CHECK_THAT(BodyOf(again, b2)->shape.Volume(), WithinRel(kBlock, 1e-9));
}

TEST_CASE("An edit before a building feature asks for a new build; one after "
          "it keeps the request",
          "[heavy]") {
  const Forced forced;
  Document doc;
  doc.SetBuildsOffFrame(true);
  const uint64_t body = BlockWithBore(doc);
  doc.AddFeature(FillBore(doc, body));
  const uint64_t serial = doc.PendingSerial();
  const size_t key = doc.PendingBuild()->hash;
  // Downstream: the same evaluation is still what is asked for.
  doc.AddFeature(std::make_unique<CylinderFeature>(
      "Later", glm::dvec3(5, 5, -1), glm::dvec3(0, 0, 1), 1.0, 22.0));
  CHECK(doc.PendingSerial() == serial);
  CHECK(doc.PendingBuild()->hash == key);
  // Upstream: the bore moves, so the fill builds from another body.
  auto* bore = dynamic_cast<CylinderFeature*>(doc.GetFeature(1));
  REQUIRE(bore != nullptr);
  auto moved = std::make_unique<CylinderFeature>(*bore);
  moved->radius = 4.0;
  doc.ReplaceFeature(1, std::move(moved));
  REQUIRE(doc.PendingBuild() != nullptr);
  CHECK(doc.PendingSerial() != serial);
  CHECK(doc.PendingBuild()->hash != key);
}

TEST_CASE("A cancelled build leaves the feature not built until it is asked "
          "for, and an edit to its inputs builds it again",
          "[heavy]") {
  const Forced forced;
  Document doc;
  doc.SetBuildsOffFrame(true);
  const uint64_t body = BlockWithBore(doc);
  doc.AddFeature(FillBore(doc, body));
  const uint64_t fill = doc.GetFeature(doc.FeatureCount() - 1)->GetId();
  doc.CancelBuild(doc.PendingBuild()->hash);
  CHECK(doc.BuildStateOf(fill) == Document::BuildState::Cancelled);
  CHECK(doc.PendingBuild() == nullptr);
  CHECK(doc.TipChainHash() == 0); // never baked as the recipe's answer
  // Again and again: a regeneration does not ask for it on its own.
  REQUIRE(doc.Regenerate());
  CHECK(doc.BuildStateOf(fill) == Document::BuildState::Cancelled);
  // Asked for.
  CHECK(doc.RequestBuild(fill));
  CHECK(doc.BuildStateOf(fill) == Document::BuildState::Building);
  CHECK(doc.PendingBuild() != nullptr);
  CHECK_FALSE(doc.RequestBuild(fill)); // not cancelled now

  // Cancelled again, then an upstream edit: another evaluation, built.
  doc.CancelBuild(doc.PendingBuild()->hash);
  auto* bore = dynamic_cast<CylinderFeature*>(doc.GetFeature(1));
  auto moved = std::make_unique<CylinderFeature>(*bore);
  moved->radius = 4.0;
  doc.ReplaceFeature(1, std::move(moved));
  CHECK(doc.BuildStateOf(fill) == Document::BuildState::Building);
}

TEST_CASE("A build stops on its cancel and keeps nothing", "[heavy]") {
  const Forced forced;
  Document doc;
  doc.SetBuildsOffFrame(true);
  const uint64_t body = BlockWithBore(doc);
  doc.AddFeature(FillBore(doc, body));
  std::shared_ptr<heavy::Request> req = doc.SnapshotRest();
  const std::atomic<bool> cancel{true};
  CHECK_FALSE(heavy::Run(*req, &cancel, nullptr));
  CHECK(req->filed.empty());
  // Slowed by the knob, the cancel is seen while it waits.
  heavy::SetTestOptions({true, 60000});
  std::atomic<bool> later{false};
  std::thread stopper([&] {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    later.store(true);
  });
  const auto t0 = std::chrono::steady_clock::now();
  CHECK_FALSE(heavy::Run(*req, &later, nullptr));
  stopper.join();
  CHECK(std::chrono::steady_clock::now() - t0 < std::chrono::seconds(10));
}

TEST_CASE("A copy of a document builds its heavy features inline", "[heavy]") {
  const Forced forced;
  Document doc;
  doc.SetBuildsOffFrame(true);
  const uint64_t body = BlockWithBore(doc);
  doc.AddFeature(FillBore(doc, body));
  REQUIRE(doc.PendingBuild() != nullptr);
  const Document copy(doc);
  CHECK_FALSE(copy.BuildsOffFrame());
  CHECK_FALSE(copy.HasUnbuilt());
  CHECK_THAT(BodyOf(copy, body)->shape.Volume(), WithinRel(kBlock, 1e-9));
  // ...and files what it built, which the document then finds.
  REQUIRE(doc.Regenerate());
  CHECK_FALSE(doc.HasUnbuilt());
}

TEST_CASE("A job builds what follows its heavy feature, and the landing "
          "executes nothing",
          "[heavy]") {
  const Forced forced;
  const Tail inlineBuilt;
  Document doc;
  inlineBuilt.CopyInto(doc);
  CHECK(doc.BuildStateOf(inlineBuilt.joined) == Document::BuildState::Waiting);
  const Body* spare = BodyOf(doc, inlineBuilt.spare);
  REQUIRE(spare != nullptr);
  const CADShape spareShape = spare->shape;

  std::shared_ptr<heavy::Request> job = doc.SnapshotRest();
  REQUIRE(job != nullptr);
  // The copies are the job's own: no face or edge of a body it reads is
  // the part's.
  REQUIRE(job->original.size() == job->detached.size());
  REQUIRE_FALSE(job->detached.empty());
  for (size_t k = 0; k < job->detached.size(); k++) {
    CHECK_FALSE(job->detached[k].SameGeometryAs(job->original[k]));
    for (const Body& b : doc.GetBodies())
      CHECK_FALSE(ShareTShape(job->detached[k], b.shape));
  }
  // Built on another thread, as the worker does.
  bool built = false;
  std::thread worker([&] { built = heavy::Run(*job, nullptr, nullptr); });
  worker.join();
  REQUIRE(built);
  // The fill and the round, each a heavy evaluation, for the store.
  CHECK(job->filed.size() == 2);
  REQUIRE(Land(doc, *job));
  CHECK(doc.LastRegenStats().executed == 0);
  CHECK(doc.PendingBuild() == nullptr);
  CHECK_FALSE(doc.HasUnbuilt());
  CHECK(doc.TipChainHash() == inlineBuilt.doc.TipChainHash());
  SameVolumes(doc, inlineBuilt.doc);
  // A body the job left alone is the part's own shape again.
  spare = BodyOf(doc, inlineBuilt.spare);
  REQUIRE(spare != nullptr);
  CHECK(spare->shape.SameGeometryAs(spareShape));
}

TEST_CASE("A landing stops at a feature an edit changed while it built, and "
          "a second job builds it",
          "[heavy]") {
  const Forced forced;
  const Tail inlineBuilt;
  Document doc;
  inlineBuilt.CopyInto(doc);
  std::shared_ptr<heavy::Request> job = doc.SnapshotRest();
  REQUIRE(job != nullptr);

  // While it builds, the boss grows: an edit after the fill, so the part
  // keeps asking for the same build.
  size_t at = 0;
  REQUIRE(doc.FindFeatureById(inlineBuilt.boss, &at) != nullptr);
  auto grown = std::make_unique<CylinderFeature>(
      *dynamic_cast<const CylinderFeature*>(doc.GetFeature(at)));
  grown->radius = 4.0;
  const uint64_t serial = doc.PendingSerial();
  doc.ReplaceFeature(at, std::move(grown));
  REQUIRE(doc.PendingBuild() != nullptr);
  CHECK(doc.PendingSerial() == serial);
  CHECK(doc.LastRegenStats().executed == 0);

  REQUIRE(heavy::Run(*job, nullptr, nullptr));
  (void)Land(doc, *job);
  // Not executed here: asked for.
  CHECK(doc.LastRegenStats().executed == 0);
  REQUIRE(doc.PendingBuild() != nullptr);
  CHECK(doc.PendingBuild()->featureId == inlineBuilt.boss);
  CHECK(doc.BuildStateOf(inlineBuilt.boss) == Document::BuildState::Building);
  CHECK(doc.BuildStateOf(inlineBuilt.joined) == Document::BuildState::Waiting);
  CHECK(doc.BuildStateOf(inlineBuilt.fill) == Document::BuildState::Built);
  // ...and a regeneration before its job starts does not build it either.
  REQUIRE(doc.Regenerate());
  CHECK(doc.LastRegenStats().executed == 0);
  REQUIRE(doc.PendingBuild() != nullptr);
  CHECK(doc.PendingBuild()->featureId == inlineBuilt.boss);

  // The second job, from the boss on.
  const std::shared_ptr<heavy::Request> second = Build(doc);
  REQUIRE(Land(doc, *second));
  CHECK(doc.LastRegenStats().executed == 0);
  CHECK_FALSE(doc.HasUnbuilt());
  const Tail grownInline(4.0);
  SameVolumes(doc, grownInline.doc);
}

TEST_CASE("A cancel while a job builds what follows keeps nothing", "[heavy]") {
  const Forced forced;
  const Tail inlineBuilt;
  Document doc;
  inlineBuilt.CopyInto(doc);
  const uint64_t version = doc.Version();
  const size_t stored = heavy::StoreSize();
  // Held before each feature after the fill, so the cancel lands in the
  // tail, with the fill built: the fill is the first of the six features
  // the job executes, so the fraction reaches a sixth when it is done.
  heavy::SetTestOptions({true, 0, 60000});
  std::shared_ptr<heavy::Request> job = doc.SnapshotRest();
  std::atomic<bool> cancel{false};
  std::atomic<double> fraction{-1.0};
  std::thread stopper([&] {
    while (fraction.load() < 1.0 / 6.0 - 1e-9)
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    cancel.store(true);
  });
  const auto t0 = std::chrono::steady_clock::now();
  CHECK_FALSE(heavy::Run(*job, &cancel, &fraction));
  stopper.join();
  CHECK(std::chrono::steady_clock::now() - t0 < std::chrono::seconds(30));
  // Nothing for the store, nothing for the part.
  CHECK(job->filed.empty());
  CHECK(heavy::StoreSize() == stored);
  CHECK(doc.Version() == version);
  CHECK(doc.PendingBuild() != nullptr);
  // The cancel's document side: the fill is left not built.
  doc.CancelBuild(job->hash);
  CHECK(doc.BuildStateOf(inlineBuilt.fill) == Document::BuildState::Cancelled);
  CHECK(doc.PendingBuild() == nullptr);
}

TEST_CASE("A cancelled feature asked for again is built by a job, not on the "
          "frame",
          "[heavy]") {
  const Forced forced;
  const Tail inlineBuilt;
  // A landing stopped at the boss, an edit made while it built having
  // changed it; then its build is cancelled.
  Document stopped;
  inlineBuilt.CopyInto(stopped);
  std::shared_ptr<heavy::Request> job = stopped.SnapshotRest();
  size_t at = 0;
  REQUIRE(stopped.FindFeatureById(inlineBuilt.boss, &at) != nullptr);
  auto grown = std::make_unique<CylinderFeature>(
      *dynamic_cast<const CylinderFeature*>(stopped.GetFeature(at)));
  grown->radius = 4.0;
  stopped.ReplaceFeature(at, std::move(grown));
  REQUIRE(heavy::Run(*job, nullptr, nullptr));
  (void)Land(stopped, *job);
  REQUIRE(stopped.PendingBuild() != nullptr);
  stopped.CancelBuild(stopped.PendingBuild()->hash);
  CHECK(stopped.BuildStateOf(inlineBuilt.boss) ==
        Document::BuildState::Cancelled);
  // Asked for: a request, not an execution.
  CHECK(stopped.RequestBuild(inlineBuilt.boss));
  CHECK(stopped.LastRegenStats().executed == 0);
  REQUIRE(stopped.PendingBuild() != nullptr);
  CHECK(stopped.PendingBuild()->featureId == inlineBuilt.boss);
  REQUIRE(Land(stopped, *Build(stopped)));
  CHECK_FALSE(stopped.HasUnbuilt());
  const Tail grownInline(4.0);
  SameVolumes(stopped, grownInline.doc);
}
