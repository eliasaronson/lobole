// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/BodyMeasures.h"

#include "cad/CADKernel.h"
#include "cad/Integrate.h"
#include "common/Logger.h"
#include "core/Document.h"
#include "core/InputHash.h"
#include "core/Parallel.h"
#include "ui/AppState.h"
#include "ui/BackgroundJobs.h"
#include "ui/FeatureBuildJob.h"

#include <glm/glm.hpp>

#include <algorithm>
#include <chrono>
#include <map>
#include <set>
#include <thread>
#include <utility>

namespace ui {

namespace {

constexpr const char* kKind = "body-measures";

std::atomic<size_t> g_filed{0};

unsigned Missing(const CADShape& s, unsigned what) {
  unsigned out = 0;
  if ((what & kMeasureTightBox) && !s.HasTightBox())
    out |= kMeasureTightBox;
  if ((what & kMeasureVolume) && !s.HasVolume())
    out |= kMeasureVolume;
  if ((what & kMeasureDigest) && !s.ReadBack() &&
      !inputhash::KnowsShapeDigest(s))
    out |= kMeasureDigest;
  return out;
}

struct Item {
  CADShape shape; // a handle on the document's shape: keeps it alive
  unsigned what = 0;
  glm::dvec3 lo{0.0}, hi{0.0};
  cad::Integral own;
  uint64_t digest = 0;
  unsigned ok = 0; // which of `what` the worker has
};

// Half the cores: the frame needs one, and an open starts the tessellation
// job beside this one.
size_t Threads() {
  return std::max<size_t>(1, std::thread::hardware_concurrency() / 2);
}

} // namespace

std::vector<CADShape> BodiesMissingMeasures(const Document& doc,
                                            unsigned what) {
  std::vector<CADShape> out;
  std::set<std::pair<const void*, uint64_t>> seen;
  for (const Body& b : doc.GetBodies())
    if (!b.IsMesh() && b.shape.IsValid() &&
        seen.insert({b.shape.GeometryId(), b.shape.PlacementId()}).second &&
        Missing(b.shape, what) != 0)
      out.push_back(b.shape);
  return out;
}

std::shared_ptr<const std::atomic<bool>> StartBodyMeasures(AppState& state,
                                                           const Document& doc,
                                                           unsigned what,
                                                           size_t minMissing) {
  std::vector<CADShape> missing = BodiesMissingMeasures(doc, what);
  if (missing.empty() || missing.size() < minMissing)
    return nullptr;
  auto items = std::make_shared<std::vector<Item>>();
  items->reserve(missing.size());
  for (CADShape& s : missing) {
    const unsigned m = Missing(s, what);
    items->push_back({std::move(s), m});
  }
  const uint64_t slot = FeatureBuildSlotOf(state, &doc);
  auto landed = std::make_shared<std::atomic<bool>>(false);
  auto job = std::make_unique<BackgroundJob>();
  job->kind = kKind;
  job->label = "Measuring the bodies";
  job->cancellable = false;
  BackgroundJob* raw = job.get();
  job->thread = std::thread([items, raw] {
    std::atomic<size_t> done{0};
    parallel::For(
        items->size(),
        [&](size_t k) {
          ArmOccSignalHandlers();
          Item& it = (*items)[k];
          try {
            // A deep copy: the frame may mesh the document's shape, which
            // writes to it
            // (docs/inspect/README.md#query-booleans-are-non-destructive).
            const CADShape copy =
                it.shape.DetachedUnlocated().LocatedLike(it.shape);
            if (copy.IsValid()) {
              if (it.what & kMeasureTightBox) {
                copy.ExactBoxUnmemoized(it.lo, it.hi);
                it.ok |= kMeasureTightBox;
              }
              if (it.what & kMeasureVolume) {
                copy.OwnIntegralUnmemoized(it.own);
                it.ok |= kMeasureVolume;
              }
              if (it.what & kMeasureDigest) {
                it.digest = inputhash::ShapeDigestOf(copy.GetShape());
                it.ok |= kMeasureDigest;
              }
            }
          } catch (...) {
            it.ok = 0; // left to where it is next asked
          }
          raw->fraction.store(static_cast<double>(done.fetch_add(1) + 1) /
                              static_cast<double>(items->size()));
        },
        Threads());
    raw->done.store(true); // last
  });
  job->finish = [items, raw, landed, slot](AppState& st) -> bool {
    size_t n = 0;
    std::map<std::pair<const void*, uint64_t>, const Item*> byShape;
    for (const Item& it : *items) {
      if (it.ok != 0)
        byShape[{it.shape.GeometryId(), it.shape.PlacementId()}] = &it;
      if (it.ok & kMeasureTightBox)
        CADShape::RememberTightBox(it.shape, it.lo, it.hi);
      if (it.ok & kMeasureVolume)
        CADShape::RememberOwnIntegral(it.shape, it.own);
      if (it.ok & kMeasureDigest)
        inputhash::RememberShapeDigest(it.shape, it.digest);
      n += it.ok != 0 ? 1 : 0;
    }
    // The boxes onto the DOCUMENT'S shapes too: remembered only on the
    // job's handles they reach it through the shared memo, which keeps
    // 1024, and a 4096-body part was bounded again on the frame (the
    // fit-warm landing found the same,
    // docs/assemblies/README.md#opening-a-big-assembly).
    if (const Document* doc = FeatureBuildDoc(st, slot))
      for (const Body& b : doc->GetBodies()) {
        if (b.IsMesh() || !b.shape.IsValid() || b.shape.HasTightBox())
          continue;
        const auto it =
            byShape.find({b.shape.GeometryId(), b.shape.PlacementId()});
        if (it != byShape.end() && (it->second->ok & kMeasureTightBox) &&
            b.shape.SameGeometryAs(it->second->shape))
          CADShape::RememberTightBox(b.shape, it->second->lo, it->second->hi);
      }
    g_filed.fetch_add(n);
    LOG_INFO("Body measures off the frame: {} bodies in {:.2f} s", n,
             std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                           raw->started)
                 .count());
    landed->store(true);
    return true;
  };
  StartBackgroundJob(state, std::move(job));
  return landed;
}

size_t BodyMeasuresFiled() { return g_filed.load(); }

} // namespace ui
