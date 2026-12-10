// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RemoteScanCompare.h"

#include "core/Document.h"
#include "core/ScanCompare.h"
#include "remote/RemoteHelpers.h"
#include "remote/results/MeasureResults.h"
#include "ui/AppState.h"
#include "ui/BackgroundJobs.h"
#include "ui/ScanCompareTool.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <functional>
#include <stdexcept>
#include <thread>

using nlohmann::json;

namespace remote {

namespace {

// What answers on the frame when a comparison lands: its answer, shown
// first when the call shows it.
using CompareCommit = std::function<ScanComparison(
    ui::AppState&, const std::shared_ptr<const scancompare::Outcome>&)>;

// A comparison packed by the handler for ParkScanCompareRequest instead of
// run: what the job computes, and what answers on the frame when it lands.
struct OffFrameCompare {
  std::shared_ptr<const scancompare::Input> input;
  CompareCommit commit;
  std::string label;
  bool show = false; // set_scan_deviation's: answered with `shown`
};
thread_local OffFrameCompare* g_offFrameCompare = nullptr;

uint64_t FeatureId(const json& v, const char* key, const char* what) {
  if (!v.is_number_unsigned())
    throw std::runtime_error(std::string(key) +
                             " is the feature_id (an "
                             "integer) of " +
                             what + ", not " + v.dump() +
                             " -- get_state lists every body with the "
                             "feature that made it (created_by)");
  return v.get<uint64_t>();
}

// compare_scan's answer: scancompare::ReplyJson's keys, key for key (keep
// the two together), and the receipt.
ScanComparison ScanComparisonOf(const scancompare::Input& in,
                                const scancompare::Outcome& outcome) {
  const mesh::Deviation& d = outcome.deviation;
  ScanComparison out;
  out.scan = {in.request.scanId, in.scanName, in.scan->positions.size()};
  out.body = {in.request.bodyId, in.bodyName};
  out.tolerance_mm = d.toleranceMm;
  out.tolerance_from = d.toleranceFrom;
  out.noise_mm = d.noiseMm;
  out.floor_mm = d.chordMm;
  out.within = d.within;
  out.mean_mm = d.meanMm;
  out.rms_mm = d.rmsMm;
  out.p95_mm = d.p95Mm;
  out.min_mm = d.minMm;
  out.max_mm = d.maxMm;
  out.no_scan = d.noScan;
  out.unmatched = d.unmatched;
  out.opposed = d.opposed;
  out.reach_mm = d.reachMm;
  if (in.request.box) {
    out.box_mm = ScanBox{Xyz(in.request.box->lo), Xyz(in.request.box->hi)};
    out.box_share = d.regionShare;
  }
  size_t features = 0;
  for (const mesh::DeviationHotspot& h : d.hotspots)
    features += h.feature ? 1 : 0;
  out.hotspot_count = d.hotspots.size();
  out.feature_count = features;
  for (size_t i = 0; i < d.hotspots.size() && i < scancompare::kReplyHotspots;
       i++) {
    const mesh::DeviationHotspot& h = d.hotspots[i];
    ScanHotspot& j = out.hotspots.emplace_back();
    j.at_mm = Xyz(h.atMm);
    j.depth_mm = h.depthMm;
    j.area_mm2 = h.areaMm2;
    j.kind = h.feature ? "feature" : "texture";
    j.vertices = h.vertices;
    j.box_mm = {Xyz(h.lo), Xyz(h.hi)};
    if (h.face != mesh::kNone && h.face < in.faces.size()) {
      const scancompare::FaceRef& f = in.faces[h.face];
      j.body_index = f.body;
      if (f.face >= 0) {
        j.face = f.face;
        if (!f.element.empty())
          j.element = ScanHotspotElement{in.request.bodyId, f.element};
      }
    }
  }
  out.receipt = ReceiptOf(outcome.receipt);
  return out;
}

// set_scan_deviation's answer when it shows the map: compare_scan's, with
// `shown`.
ScanDeviationShown ShownOf(const ScanComparison& c) {
  ScanDeviationShown out;
  out.shown = true;
  out.scan = c.scan;
  out.body = c.body;
  out.tolerance_mm = c.tolerance_mm;
  out.tolerance_from = c.tolerance_from;
  out.noise_mm = c.noise_mm;
  out.floor_mm = c.floor_mm;
  out.within = c.within;
  out.mean_mm = c.mean_mm;
  out.rms_mm = c.rms_mm;
  out.p95_mm = c.p95_mm;
  out.min_mm = c.min_mm;
  out.max_mm = c.max_mm;
  out.no_scan = c.no_scan;
  out.unmatched = c.unmatched;
  out.opposed = c.opposed;
  out.reach_mm = c.reach_mm;
  out.hotspot_count = c.hotspot_count;
  out.feature_count = c.feature_count;
  out.hotspots = c.hotspots;
  out.box_mm = c.box_mm;
  out.box_share = c.box_share;
  out.receipt = c.receipt;
  return out;
}

} // namespace

namespace {

// Either method's comparison: the pair read and gathered here, the run
// packed for the job when one parks it (answering an empty comparison,
// which nothing reads), else run on this thread.
ScanComparison CompareScanOrPark(ui::AppState& state, Document* doc,
                                 const std::string& m, const RpcParams& p,
                                 bool show) {
  if (doc == nullptr)
    throw std::runtime_error(m + ": no active part document; a scan is "
                                 "compared on the part tab that holds it");
  scancompare::Request rq;
  rq.scanId =
      FeatureId(p.at("scan"), "scan", "the scan's Import (a mesh body)");
  rq.bodyId = FeatureId(p.at("body"), "body", "the body to compare it with");
  if (p.contains("tolerance_mm")) {
    const json& t = p.at("tolerance_mm");
    if (!t.is_number())
      throw std::runtime_error("tolerance_mm is a number of mm more than 0, "
                               "not " +
                               t.dump());
    rq.toleranceMm = t.get<double>();
  }
  if (p.contains("box_mm")) {
    // A region of the scan: only its vertices inside are measured and
    // totalled (docs/inspect/README.md#a-region-of-the-scan). Its shape is
    // checked here, and against the scan in Gather, before any job starts.
    const json& b = p.at("box_mm");
    const auto corner = [&](const char* key) {
      if (!b.is_object() || !b.contains(key) || !b.at(key).is_array() ||
          b.at(key).size() != 3 ||
          !std::all_of(b.at(key).begin(), b.at(key).end(),
                       [](const json& x) { return x.is_number(); }))
        throw std::runtime_error(
            m +
            ": box_mm is {min: [x, y, z], max: [x, y, z]} in world mm, "
            "not " +
            b.dump());
      const json& c = b.at(key);
      return glm::dvec3(c[0].get<double>(), c[1].get<double>(),
                        c[2].get<double>());
    };
    const glm::dvec3 lo = corner("min"), hi = corner("max");
    for (auto it = b.begin(); it != b.end(); ++it)
      if (it.key() != "min" && it.key() != "max")
        throw std::runtime_error(m + ": box_mm takes min and max, not '" +
                                 it.key() + "'");
    rq.box = mesh::RegionBox{lo, hi};
  }
  auto input = std::make_shared<scancompare::Input>();
  if (const std::string why = scancompare::Gather(*doc, rq, *input);
      !why.empty())
    throw std::runtime_error(m + ": " + why);
  const Document* target = doc;
  const uint64_t version = doc->Version();
  const auto commit =
      [m, show, target, version,
       input](ui::AppState& s,
              const std::shared_ptr<const scancompare::Outcome>& outcome) {
        if (outcome->deviation.cancelled)
          throw std::runtime_error(m + ": cancelled; nothing was shown");
        ScanComparison reply = ScanComparisonOf(*input, *outcome);
        if (show) {
          if (s.document.get() != target || target->Version() != version)
            throw std::runtime_error(
                m + ": the part changed or its tab closed while it compared; "
                    "nothing is shown -- ask again");
          ui::ShowScanDeviation(s, input, outcome);
        }
        return reply;
      };
  if (g_offFrameCompare != nullptr) {
    g_offFrameCompare->input = input;
    g_offFrameCompare->commit = commit;
    g_offFrameCompare->label =
        "Compare '" + input->scanName + "' to '" + input->bodyName + "'";
    g_offFrameCompare->show = show;
    return ScanComparison{};
  }
  // In a batch, or wherever nothing parks: on this thread.
  auto outcome = std::make_shared<const scancompare::Outcome>(
      scancompare::Run(*input, nullptr, nullptr));
  return commit(state, outcome);
}

} // namespace

std::optional<json> HandleScanCompareRpc(ui::AppState& state, Document* doc,
                                         const std::string& m,
                                         const RpcParams& p) {
  if (m == "set_scan_deviation") {
    if (p.contains("clear")) {
      const json& c = p.at("clear");
      if (!c.is_boolean() || !c.get<bool>())
        throw std::runtime_error("clear is true, to remove the deviation "
                                 "map; to show one pass {scan, body}");
      if (p.contains("scan") || p.contains("body") ||
          p.contains("tolerance_mm") || p.contains("box_mm"))
        throw std::runtime_error("clear takes nothing else: scan, body, "
                                 "tolerance_mm and box_mm are for showing "
                                 "a map");
      ScanDeviationShown answer;
      answer.cleared = state.scanDeviation.outcome != nullptr;
      if (g_offFrameCompare == nullptr) // parked: answered when dispatched
        ui::ClearScanDeviation(state);
      return remote::Answer(answer);
    }
    // rpc-params: scan, body, tolerance_mm, box_mm
    return remote::Answer(
        ShownOf(CompareScanOrPark(state, doc, m, p, /*show=*/true)));
  }
  if (m == "compare_scan") {
    // rpc-params: scan, body, tolerance_mm, box_mm
    return remote::Answer(CompareScanOrPark(state, doc, m, p, /*show=*/false));
  }
  return std::nullopt;
}

namespace {

class CompareWait : public Parking {
public:
  struct Run {
    CompareCommit commit;
    bool show = false;
    std::shared_ptr<const scancompare::Outcome> outcome;
    std::string error;
    std::atomic<bool> done{false};
  };
  explicit CompareWait(std::shared_ptr<Run> run) : m_run(std::move(run)) {}
  Next Poll(ui::AppState& state, const RpcParams&, json& answer) override {
    if (!m_run->done.load(std::memory_order_acquire))
      return Next::Wait;
    if (!m_run->error.empty())
      throw std::runtime_error(m_run->error);
    const ScanComparison reply = m_run->commit(state, m_run->outcome);
    answer = m_run->show ? Answer(ShownOf(reply)) : Answer(reply);
    return Next::Answer;
  }

private:
  std::shared_ptr<Run> m_run;
};

} // namespace

std::unique_ptr<Parking> ParkScanCompareRequest(ui::AppState& state,
                                                const std::string& m,
                                                const RpcParams& p) {
  if (m != "compare_scan" && m != "set_scan_deviation")
    return nullptr;
  OffFrameCompare slot;
  g_offFrameCompare = &slot;
  try {
    (void)HandleScanCompareRpc(state, state.document.get(), m, p);
  } catch (...) {
    g_offFrameCompare = nullptr;
    return nullptr; // the handler refuses it again, in its own words
  }
  g_offFrameCompare = nullptr;
  // A clear (answered as it is dispatched), or a key no handler read: the
  // server refuses that before anything starts.
  if (!slot.commit || !p.UnknownKeys().empty())
    return nullptr;
  auto run = std::make_shared<CompareWait::Run>();
  run->commit = std::move(slot.commit);
  run->show = slot.show;
  auto bg = std::make_unique<ui::BackgroundJob>();
  bg->kind = "deviation";
  bg->label = slot.label;
  bg->cancellable = true;
  bg->fraction.store(0.0);
  ui::BackgroundJob* raw = bg.get();
  // Holds the job before it computes (tests only), so a smoke can cancel it
  // while it runs.
  int holdMs = 0;
  if (const char* ms = std::getenv("LOBOLE_TEST_DEVIATION_MS"))
    holdMs = std::max(0, std::atoi(ms));
  bg->thread = std::thread([run, raw, holdMs, input = slot.input]() {
    for (int waited = 0; waited < holdMs && !raw->cancel.load(); waited += 10)
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    try {
      run->outcome = std::make_shared<const scancompare::Outcome>(
          scancompare::Run(*input, &raw->cancel, &raw->fraction));
    } catch (const std::exception& e) {
      run->error = e.what();
    }
    run->done.store(true, std::memory_order_release);
    raw->done.store(true); // last
  });
  bg->finish = [](ui::AppState&) { return true; };
  ui::StartBackgroundJob(state, std::move(bg));
  return std::make_unique<CompareWait>(std::move(run));
}

} // namespace remote
