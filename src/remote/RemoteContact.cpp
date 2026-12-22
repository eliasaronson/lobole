// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RemoteContact.h"
#include "remote/InspectionContracts.h"

#include "cad/CADKernel.h"
#include "cad/KernelThreads.h"
#include "core/AssemblyQueries.h"
#include "core/AssemblySolve.h"
#include "core/Command.h"
#include "core/Configuration.h"
#include "core/Document.h"
#include "core/InputHash.h"
#include "core/MassProps.h"
#include "core/Measure.h"
#include "core/MeasureContainment.h"
#include "core/MeasureSeal.h"
#include "core/MeasureSections.h"
#include "core/MeasureSight.h"
#include "core/MeshCollide.h"
#include "core/MeshMeasure.h"
#include "core/Occurrence.h"
#include "core/Parallel.h"
#include "core/Requirements.h" // OccurrenceChainText
#include "core/ThreadStandards.h"
#include "core/features/FrameFeature.h"
#include "core/tube/Rules.h"
#include "remote/RemoteHelpers.h"
#include "remote/RemoteInspectionInternal.h"
#include "remote/RemoteRequirements.h"
#include "remote/RemoteScanCompare.h"
#include "remote/results/ContactResults.h"
#include "render/ClipPlanes.h"
#include "ui/AppState.h"
#include "ui/SceneOverlays.h"

#include "ui/AssemblyActions.h"
#include "ui/BackgroundJobs.h"
#include "ui/PrintCheckActions.h"
#include <BRepAdaptor_Surface.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Trsf.hxx>

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <set>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

using nlohmann::json;

namespace {
std::string ChainText(const std::vector<uint64_t>& chain) {
  return req::OccurrenceChainText(chain);
}

// One side of a pairwise check (check_insertion, check_seal,
// check_containment): a top-level occurrence id or name, or a path into a
// sub-assembly -- an id chain "2/17" or names "Unit/Pod", as interference
// reads one (docs/requirements/README.md#pairs-of-occurrences). Answers the
// id chain it names; one id for a top-level occurrence. CheckSideValue
// reads one value, `what` naming it in a refusal ("near: against[2]");
// CheckSide one key of the params.
std::vector<uint64_t> CheckSideValue(ui::AppState& state, const json& v,
                                     const std::string& what) {
  if (v.is_number_integer()) {
    if (v.get<int64_t>() < 0 ||
        state.assembly->FindById(v.get<uint64_t>()) == nullptr)
      throw std::runtime_error(what + ": occurrence id " + v.dump() +
                               " not found (see list_occurrences)");
    return {v.get<uint64_t>()};
  }
  if (!v.is_string())
    throw std::runtime_error(what +
                             " is an occurrence id or name, or a path into a "
                             "sub-assembly (\"2/17\" or \"Unit/Pod\"), not " +
                             v.dump());
  const std::string name = v.get<std::string>();
  if (const Occurrence* o = remote::UniqueNamed(
          state.assembly->GetOccurrences(), name, what,
          [](const Occurrence& x) -> const std::string& { return x.name; },
          [](const Occurrence& x) { return x.id; }))
    return {o->id};
  if (name.find('/') == std::string::npos)
    throw std::runtime_error(what + ": no top-level occurrence is called " +
                             v.dump() +
                             " (see list_occurrences; one inside a "
                             "sub-assembly is named by its path, \"2/17\")");
  auto hit =
      assembly::ResolvePath(*state.assembly, name, ui::PartResolverFor(state),
                            ui::AssemblyResolverFor(state));
  if (!hit)
    throw std::runtime_error(what + ": " + hit.error());
  std::vector<uint64_t> chain;
  size_t at = 0;
  while (true) {
    const size_t slash = hit->path.find('/', at);
    chain.push_back(std::stoull(hit->path.substr(
        at, slash == std::string::npos ? std::string::npos : slash - at)));
    if (slash == std::string::npos)
      break;
    at = slash + 1;
  }
  return chain;
}
template <class Params>
std::vector<uint64_t> CheckSide(ui::AppState& state, const Params& p,
                                const char* key, const char* method) {
  const std::string what = std::string(method) + ": " + key;
  if (!p.contains(key))
    throw std::runtime_error(what + " is missing: an occurrence id, name, "
                                    "or a path into a sub-assembly");
  return CheckSideValue(state, p.at(key), what);
}
// One body of the part a side places (`a_body`/`b_body` of a named
// interference pair, docs/inspect/README.md#one-body-of-a-part): by its
// name or the id of the feature that created it, the vocabulary
// section_area's `bodies` reads. Refused: a side that is a sub-assembly, a
// body the part does not have (its bodies listed), a name or id two bodies
// share, a reference body (a ghost, not matter).
struct SideBodyPick {
  std::string name;
  uint64_t createdBy = 0;
};
SideBodyPick SideBody(ui::AppState& state, const std::vector<uint64_t>& chain,
                      const json& v, const std::string& what) {
  if (!v.is_string() && !v.is_number_unsigned())
    throw std::runtime_error(what +
                             " is a body's name or the id of the feature "
                             "that created it, not " +
                             v.dump());
  const Document* part = nullptr;
  bool under = false;
  for (const assembly::FlatInstance& inst : ui::FlattenActiveAssembly(state)) {
    std::vector<uint64_t> c{inst.rootOccurrenceId};
    c.insert(c.end(), inst.innerIds.begin(), inst.innerIds.end());
    if (c == chain) {
      part = inst.part;
      break;
    }
    under = under || (c.size() > chain.size() &&
                      std::equal(chain.begin(), chain.end(), c.begin()));
  }
  if (part == nullptr)
    throw std::runtime_error(
        what + ": '" + ChainText(chain) + "' " +
        (under ? "is a sub-assembly, and a body belongs to a part: name the "
                 "part inside it by path (\"Unit/Pod\")"
               : "places no part"));
  std::vector<const Body*> hits;
  std::vector<std::string> known;
  for (const Body& b : part->GetBodies()) {
    if (!b.reference)
      known.push_back("'" + b.name + "' (" + std::to_string(b.createdBy) + ")");
    if (v.is_string() ? b.name == v.get<std::string>()
                      : b.createdBy == v.get<uint64_t>())
      hits.push_back(&b);
  }
  if (hits.empty())
    throw std::runtime_error(what + ": no body " + v.dump() + " on '" +
                             ChainText(chain) +
                             "'; its bodies (name and feature id): " +
                             remote::KnownList(known, known.size()));
  if (hits.size() > 1) {
    std::vector<std::string> named;
    for (const Body* b : hits)
      named.push_back("'" + b->name + "' (" + std::to_string(b->createdBy) +
                      ")");
    throw std::runtime_error(what + ": " + std::to_string(hits.size()) +
                             " bodies on '" + ChainText(chain) +
                             "' answer to " + v.dump() + " (" +
                             remote::KnownList(named, named.size()) +
                             "), so it does not say which: pass " +
                             (v.is_string() ? "the feature id" : "the name"));
  }
  if (hits.front()->reference)
    throw std::runtime_error(what + ": '" + hits.front()->name +
                             "' is a reference body, a ghost drawn on and "
                             "not matter, so nothing touches or clashes "
                             "with it; its bodies: " +
                             remote::KnownList(known, known.size()));
  return {hits.front()->name, hits.front()->createdBy};
}

// A pair of sides that are one thing: the same occurrence, or one inside
// the other (a part and the sub-assembly that holds it).
void RefuseSameSide(const std::vector<uint64_t>& a,
                    const std::vector<uint64_t>& b) {
  if (a == b)
    throw std::runtime_error("a and b are the same occurrence");
  const auto& shorter = a.size() < b.size() ? a : b;
  const auto& longer = a.size() < b.size() ? b : a;
  if (std::equal(shorter.begin(), shorter.end(), longer.begin()))
    throw std::runtime_error("a and b overlap: " + ChainText(longer) +
                             " is inside " + ChainText(shorter));
}
} // namespace

namespace remote {

namespace {

// V1 contact classification: a pair either overlaps (clash), sits within the
// touch tolerance (touching — a boltable joint), or is clear by `distance`.
// An assembly-wide pairwise sweep, bounded.
//
// Both sweeps below are O(occurrences^2) in EXACT geometry checks, and an
// exact check is an OpenCASCADE boolean or extrema. On the SO-101 arm (253
// occurrences, 31,878 pairs — a hundred of them PCB parts sharing one 25 mm
// board) `interference` with no pair named ran for 48 minutes without
// answering and blocked every other RPC, `ping` included, because it did a
// boolean for every pair and reported all of them.
//
// Two rules make it bounded. A pair whose world boxes are further apart
// than the tolerance cannot touch, so one box test settles it. What is left
// is checked CLOSEST FIRST — the pairs most likely to clash — until the
// budget is spent, and whatever is left over is REPORTED rather than
// quietly dropped.
//
// A pair cap alone is NOT a time bound: an exact check between two large
// solids is an OpenCASCADE boolean, and 4000 of them on this arm still ran
// past ten minutes. The sweep therefore also stops at a deadline, and says
// how far it got. An answer that arrives with its coverage stated is worth
// more than one that never arrives.
struct SweepPlan {
  std::vector<std::pair<size_t, size_t>> exact; // closest box gap first
  std::vector<double> gap;                      // box gap, same order
  size_t boxCleared = 0;                        // settled by the box test alone
  size_t overBudget = 0;      // needed an exact check, did not get one
  double overBudgetGap = 0.0; // the smallest box gap left unchecked
  double elapsed = 0.0;       // seconds spent on the exact checks
};

// Runs the plan's exact pairs, IN PARALLEL, then hands each result to
// `record(i, j, result)` on the calling thread in PLAN ORDER.
//
// The split into `compute` and `record` is not a style choice. `record`
// touches shared json, a union-find and a set; `compute` touches nothing but
// its own two shapes. Only the second of those can run on twenty-two threads
// at once, and a contact check is 161 ms of OpenCASCADE boolean — a
// 49-sample motion study on this engine is 20,403 of them, 3292 s on one
// core. Recording in plan order is what keeps the response byte-identical to
// a serial sweep, so the two can be diffed (`sweep_parallel_smoke.py`).
//
// Pairs are DISPATCHED in plan order — closest box gap first — and the
// deadline stops new dispatches rather than cancelling running ones, so the
// set that gets checked is still a PREFIX of the plan and `truncation` still
// means "the closest N". A boolean already running cannot be preempted; the
// reported `elapsed_s` is the honest number either way.
//
// OpenCASCADE fills caches lazily ON the shape, and one body appears in many
// pairs, so shapes must be warm before the workers start. They are:
// `Measure::WorldBounds` runs over every entity, single-threaded, while the
// plan is being built.
//
// `cancel` (an async contact_report's job) stops new dispatches the way the
// deadline does, and `fraction` is written with the share of pairs done.
//
// The workers run under parallel::For, so a pair whose own check is
// parallel inside (ExactDistance's face pairs) gets this worker's share of
// the machine rather than a machine's worth of threads per worker.
//
// `booleans` says the pairs are exact checks, OpenCASCADE booleans, which a
// kernel with a shared error-handler stack makes slower the more threads
// run them (cad/KernelThreads.h).
template <typename C, typename R>
size_t RunSweep(SweepPlan& plan, double deadlineSeconds, C&& compute,
                R&& record, const std::atomic<bool>* cancel = nullptr,
                std::atomic<double>* fraction = nullptr, bool booleans = true) {
  using Result = decltype(compute(size_t{0}, size_t{0}));
  const auto start = std::chrono::steady_clock::now();
  const bool timed = deadlineSeconds > 0.0;
  const size_t n = plan.exact.size();
  const auto elapsedNow = [&start] {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                         start)
        .count();
  };

  std::vector<Result> results(n);
  std::atomic<size_t> next{0};
  std::atomic<size_t> stopAt{n}; // first pair the deadline turned away
  std::atomic<size_t> done{0};
  const auto worker = [&] {
    for (;;) {
      const size_t k = next.fetch_add(1, std::memory_order_relaxed);
      if (k >= stopAt.load(std::memory_order_relaxed))
        return;
      // Every pair, not every eighth: one contact check between two imported
      // servos is seconds, so sampling the clock in batches overran a 20 s
      // deadline by 100 s. Reading a steady_clock is nanoseconds.
      if ((timed && elapsedNow() > deadlineSeconds) ||
          (cancel != nullptr && cancel->load(std::memory_order_relaxed))) {
        size_t seen = stopAt.load(std::memory_order_relaxed);
        while (k < seen && !stopAt.compare_exchange_weak(
                               seen, k, std::memory_order_relaxed))
          ;
        return;
      }
      results[k] = compute(plan.exact[k].first, plan.exact[k].second);
      const size_t finished = done.fetch_add(1) + 1;
      if (fraction != nullptr)
        fraction->store(static_cast<double>(finished) / static_cast<double>(n));
    }
  };

  // One slot per worker thread, each pulling from the shared counter.
  //
  // Each worker hands a check that is parallel inside (ExactDistance's face
  // pairs) the WHOLE machine, not parallel::For's even share of it. A
  // sweep's pairs are uneven: in a planetary gear set the sun against the
  // ring it sits inside asks 2000 face pairs while every meshing pair asks
  // about 100, so a share of 22 / 7 left the long one on three threads for a
  // minute while the rest sat idle. Oversubscribing while several long ones
  // overlap is the cheaper error; the scheduler time-slices them.
  const size_t whole = parallel::Workers();
  const size_t threads =
      std::min<size_t>(n, booleans ? cad::BooleanWorkers(whole) : whole);
  parallel::For(threads, [&](size_t) {
    const size_t was = parallel::detail::tlShare;
    parallel::detail::tlShare = whole;
    worker();
    parallel::detail::tlShare = was;
  });

  const size_t checked = std::min(stopAt.load(), n);
  for (size_t k = 0; k < checked; ++k)
    record(plan.exact[k].first, plan.exact[k].second, results[k]);

  plan.elapsed = elapsedNow();
  if (checked < n) {
    plan.overBudgetGap = plan.gap[checked];
    plan.overBudget += n - checked;
    plan.exact.resize(checked);
    plan.gap.resize(checked);
  }
  return checked;
}

// `group`, when given, pairs only entities of the same group: a sweep over
// a tree pairs the units of one level (one assembly's occurrences), not a
// unit with what is inside it.
SweepPlan PlanSweep(const std::vector<glm::dvec3>& mins,
                    const std::vector<glm::dvec3>& maxs, double gapTol,
                    size_t maxPairs,
                    const std::vector<size_t>* group = nullptr) {
  struct Cand {
    double gap;
    size_t i, j;
  };
  std::vector<Cand> cands;
  SweepPlan plan;
  for (size_t i = 0; i < mins.size(); ++i)
    for (size_t j = i + 1; j < mins.size(); ++j) {
      if (group != nullptr && (*group)[i] != (*group)[j])
        continue;
      const glm::dvec3 d = glm::max(
          glm::max(mins[i] - maxs[j], mins[j] - maxs[i]), glm::dvec3(0.0));
      const double gap = static_cast<double>(glm::length(d));
      if (gap > gapTol) {
        plan.boxCleared++;
        continue;
      }
      cands.push_back({gap, i, j});
    }
  std::stable_sort(cands.begin(), cands.end(),
                   [](const Cand& a, const Cand& b) { return a.gap < b.gap; });
  for (size_t k = 0; k < cands.size(); ++k) {
    if (plan.exact.size() >= maxPairs) {
      plan.overBudget = cands.size() - k;
      plan.overBudgetGap = cands[k].gap;
      break;
    }
    plan.exact.push_back({cands[k].i, cands[k].j});
    plan.gap.push_back(cands[k].gap);
  }
  return plan;
}

// What the sweep did, always in the response: a bounded answer that does
// not say it was bounded is the "correct-looking wrong answer" again.
// `notChecked` is the pairs the sweep DECLINED to start — since the face-budget
// fix, a pair of imported meshes whose exact boolean would be unbounded. It has
// to reach the receipt: a sweep that skipped two 54k-face bodies and reports
// `verified` is the false pass this receipt exists to make impossible, and the
// list is built by the caller AFTER this function used to run.
std::string SweepTruncation(const SweepPlan& plan, size_t maxPairs,
                            double deadlineSeconds, size_t notChecked) {
  std::string truncation;
  if (notChecked != 0)
    truncation = std::to_string(notChecked) +
                 " pair(s) were too heavy to check exactly and were NOT "
                 "started (see not_checked). ";
  if (plan.overBudget != 0)
    truncation +=
        "checked the " + std::to_string(plan.exact.size()) +
        " closest pairs, then stopped (max_pairs " + std::to_string(maxPairs) +
        ", deadline_s " + std::to_string(deadlineSeconds) + "); " +
        std::to_string(plan.overBudget) +
        " more have overlapping or near boxes and were NOT checked exactly, "
        "the closest of them " +
        std::to_string(plan.overBudgetGap) +
        " mm apart. Raise the limits, name a pair {a, b}, or sweep a smaller "
        "assembly.";
  return truncation;
}

// The same facts as a RECEIPT (core/Receipt.h). The coverage fields have
// been honest for a long time, but a caller has to know to read `truncated`
// before believing `clash: false` — and the drone round's "EMPTY exact
// clash sweep" is what that costs. `standing` makes it unmissable: a
// truncated sweep is UNVERIFIED, not clean.
receipt::Receipt SweepReceipt(const SweepPlan& plan, size_t notChecked,
                              const std::string& truncation, bool foundClash) {
  receipt::Receipt r;
  const receipt::Oracle oracle{"designer/exact-clash", "1"};
  if (plan.overBudget != 0 || notChecked != 0) {
    r.Unverifiable(foundClash ? "no pair interferes (a clash was already "
                                "found, and the sweep did not finish)"
                              : "no pair interferes",
                   oracle, truncation);
  } else {
    receipt::Claim c("no pair interferes", oracle,
                     foundClash ? receipt::Verdict::Fail
                                : receipt::Verdict::Pass);
    c.basis = receipt::Basis::Verified; // a real boolean on the real B-Rep
    c.value = static_cast<double>(plan.exact.size());
    c.unit = "pairs";
    c.note = "every candidate pair was checked exactly; " +
             std::to_string(plan.boxCleared) +
             " more were cleared by bounding box";
    r.Add(std::move(c));
  }
  return r;
}

// What a sweep checked, box-cleared and left unchecked, and its receipt,
// onto contact_report's or interference's struct, its `clash` already set.
template <class T>
void FillSweepCoverage(T& out, const SweepPlan& plan, size_t entities,
                       size_t maxPairs, double deadlineSeconds,
                       size_t notChecked) {
  out.occurrences = entities;
  out.pairs_checked = plan.exact.size();
  out.pairs_box_cleared = plan.boxCleared;
  out.elapsed_s = plan.elapsed;
  const std::string truncation =
      SweepTruncation(plan, maxPairs, deadlineSeconds, notChecked);
  if (plan.overBudget != 0) {
    out.truncated = true;
    out.pairs_unchecked = plan.overBudget;
    out.truncation = truncation;
  }
  out.receipt =
      ReceiptOf(SweepReceipt(plan, notChecked, truncation, out.clash));
}

// WHERE an overlap is, for anything that reports one. A pair name and a
// volume identify the two parts and nothing about which of their features
// are in each other; on two plates carrying three bosses and a pin apiece
// that is a guessing game, and it cost four build-and-look cycles on the
// carburettor round. Omitted entirely when the pair merely touches or is
// clear, so its presence means "there is solid in solid, here".
// What a MESH check relieves of a designed overlap: nothing. Triangles carry
// no threads, grips or bands, so an engaged thread, a ring in its groove and
// a press fit all read as the overlap they are, and only the exact check
// tells them from a clash.
constexpr const char* kMeshRelievesNothing =
    "nothing: an engaged thread, a ring in its groove, a press fit and a "
    "snap hook's nose read as the overlap they are; mode exact relieves "
    "them";

// The press fits a contact check relieved, and the round overlaps it would
// not (docs/tolerances/README.md#press-fits): a fit is not a clash, and a
// clash next to a banded face says why it is not a fit.
std::vector<ContactPressFit> PressFitsOf(const Measure::SetContact& c) {
  std::vector<ContactPressFit> out;
  for (const Measure::SetContact::PressFit& f : c.pressFits)
    out.push_back({.fit = f.fit,
                   .diameter_mm = f.diameter,
                   .interference_mm = f.interference,
                   .max_interference_mm = f.maxInterference,
                   .engaged_length_mm = f.length,
                   .volume_mm3 = f.volume});
  return out;
}
std::vector<ContactFitRefused> FitsRefusedOf(const Measure::SetContact& c) {
  std::vector<ContactFitRefused> out;
  for (const Measure::SetContact::FitRefused& f : c.fitsRefused) {
    ContactFitRefused& r = out.emplace_back();
    r.fit = f.fit;
    r.reason = f.reason;
    if (f.maxInterference != 0.0 || f.interference != 0.0) {
      r.interference_mm = f.interference;
      r.max_interference_mm = f.maxInterference;
    }
    if (f.excess > 0.0)
      r.excess_mm = f.excess;
  }
  return out;
}

// A snap hook's nose through the other part
// (docs/inspect/README.md#designed-overlaps): relieved and listed, and why
// an overlap left beside one is not. Omitted when there is neither. Onto
// any answer struct carrying the snap fields.
template <class T> void FillSnapHooks(T& j, const Measure::SetContact& c) {
  if (!c.snapEngagements.empty()) {
    auto& snaps = j.snap_engagements.emplace();
    for (const Measure::SetContact::SnapEngagement& e : c.snapEngagements)
      snaps.push_back({.hook = e.hook,
                       .hook_id = e.hookId,
                       .depth_mm = e.depth,
                       .undercut_mm = e.undercut,
                       .volume_mm3 = e.volume,
                       .at_mm = Xyz(e.at)});
    j.snap_volume_mm3 = c.snapVolume;
  }
  if (!c.snapsRefused.empty()) {
    auto& refused = j.snap_refused.emplace();
    for (const Measure::SetContact::SnapRefused& r : c.snapsRefused)
      refused.push_back({.hook = r.hook,
                         .hook_id = r.hookId,
                         .reason = r.reason,
                         .volume_mm3 = r.volume});
  }
}

// Onto a pair's entry: what was relieved as a press fit, and why a round
// overlap was not. Omitted when there is neither.
template <class T> void FillPressFits(T& j, const Measure::SetContact& c) {
  if (!c.pressFits.empty()) {
    j.press_fits = PressFitsOf(c);
    j.press_fit_volume_mm3 = c.pressFitVolume;
  }
  if (!c.fitsRefused.empty())
    j.press_fit_refused = FitsRefusedOf(c);
  FillSnapHooks(j, c);
}

// The overlap's pieces, largest first, when there is more than one: the
// centroid over pieces apart lies between them.
template <class T> void FillOverlapPieces(T& j, const Measure::SetContact& c) {
  if (c.siteCount < 2)
    return;
  auto& sites = j.sites.emplace();
  for (const Measure::SetContact::Site& st : c.sites)
    sites.push_back({.volume_mm3 = st.volume,
                     .centroid_mm = Xyz(st.centroid),
                     .bbox_min_mm = Xyz(st.lo),
                     .bbox_max_mm = Xyz(st.hi),
                     .depth_mm = c.depthKnown ? std::optional<double>(st.depth)
                                              : std::nullopt,
                     .depth_dir = c.depthKnown
                                      ? std::optional<std::array<double, 3>>(
                                            Xyz(st.depthDir))
                                      : std::nullopt});
  j.site_count = c.siteCount;
}

// How far, and which way, side a has to move to come free
// (docs/inspect/README.md#how-far-it-has-to-move).
ContactSeparation SeparationOf(const Measure::SetContact::Separation& s) {
  using State = Measure::SetContact::Separation::State;
  ContactSeparation out{};
  out.state = s.state == State::Free      ? "free"
              : s.state == State::Captive ? "captive"
                                          : "unknown";
  if (s.state == State::Free) {
    out.distance_mm = s.distance;
    out.dir = Xyz(s.direction);
  }
  out.exact = s.exact;
  out.lower_mm = s.lower;
  out.tolerance_mm = s.tolerance;
  out.directions = s.directions;
  out.checks = s.checks;
  return out;
}

// An overlap's centre and bounds, as remote::AddOverlapSite says them, and
// how deep it goes (docs/inspect/README.md#how-deep-a-clash-goes).
// A mesh body's pair holds to its tessellation tolerance, and an open
// mesh's crossing has no volume
// (docs/inspect/README.md#mesh-bodies-in-the-contact-checks).
template <class T> void FillMeshTolerance(T& j, const Measure::SetContact& c) {
  if (c.mesh)
    j.tolerance_mm = c.meshToleranceMm;
  if (!c.volumeRefused.empty())
    j.volume_refused = c.volumeRefused;
}

template <class T> void FillOverlapCentre(T& j, const Measure::SetContact& c) {
  FillMeshTolerance(j, c);
  j.centroid_mm = Xyz(c.centroid);
  j.bbox_min_mm = Xyz(c.overlapMin);
  j.bbox_max_mm = Xyz(c.overlapMax);
  if (c.depthKnown) {
    j.depth_mm = c.depth;
    j.depth_dir = Xyz(c.depthDir);
  }
  if (c.separation)
    j.separation = SeparationOf(*c.separation);
}

template <class T> void FillOverlapSite(T& j, const Measure::SetContact& c) {
  j.engaged_thread_pairs = c.engagedThreadPairs;
  j.thread_engagement_volume_mm3 = c.threadEngagementVolume;
  j.ring_grip_pairs = c.ringGripPairs;
  j.ring_grip_volume_mm3 = c.ringGripVolume;
  j.press_fit_pairs = c.pressFits.size();
  FillPressFits(j, c);
  if (!c.overlaps)
    return;
  // WHERE, in the vocabulary remote::AddOverlapSite speaks.
  FillOverlapCentre(j, c);
  FillOverlapPieces(j, c);
}

// Where a MESH check knows an overlap is: the box region the two sides'
// world boxes share (remote::AddOverlapBound's vocabulary).
template <class T>
void FillOverlapBound(T& j, const glm::dvec3& lo, const glm::dvec3& hi) {
  j.within_min_mm = Xyz(lo);
  j.within_max_mm = Xyz(hi);
}
const char* ContactState(const Measure::SetContact& c, double touchTol) {
  if (c.Clashes())
    return "clash";
  return c.distance <= touchTol ? "touching" : "clear";
}

} // namespace

// describe: one row per `m ==` branch in HandleContactRpc below --
// extend together.
static constexpr MethodDoc ContactMethods[] = {
    {"check_insertion",
     "Whether occurrence `a` can be slid onto occurrence `b` to where it is "
     "placed (docs/inspect/README.md#insertion) {a, b: occurrence ids or "
     "names, or paths into a sub-assembly (\"2/17\", \"Unit/Pod\"); entry: "
     "positive|negative|either, the side "
     "of the axis `a` goes on from (positive: from the axis direction's "
     "side); mate?: the mate whose frame's Z is the axis (id or name; "
     "revolute, cylindrical, slider or fastened), else axis?: {origin_mm, "
     "direction} in the assembly's frame, else the one mate joining a and "
     "b; allowance_mm?: how much nearer the faces come as made -- a "
     "printed bore prints under its model, print_allowance's hole "
     "allowance a side -- a gap under it counts as interference (default "
     "0, the model as modelled); samples?: the travel's resolution, "
     "travel over samples is step_mm (default 64); rotations?: "
     "orientations about the axis tried when the "
     "placed one fails (default 12); lead_in_mm?: the excess allowed "
     "(default one step)}. Read by SECTIONS: each side cut into bands "
     "along the axis over which its cross-section does not change (sliced "
     "slice_mm thick where a face is not along the axis), two bands' "
     "outlines tested once in 2D (with an allowance, nearer than it "
     "counts), the slides at which their spans overlap an interval from "
     "the band ends -- exact for prismatic matter, no step; faces meeting "
     "end to end are a contact, not a press. One exact boolean at the "
     "worst offset (the seat when nothing interferes on the way) confirms "
     "it: `confirm` {at_mm, expected_overlap, expected_gap, overlaps, "
     "volume_mm3, gap_mm, agrees}; a pass it contradicts (matter where "
     "the sections read none) is not a pass. FAILS when the "
     "travel spent interfering is longer than the press at the seat (the "
     "axial length the seated pair interferes over) plus the lead-in: "
     "something forced through on the way, a round pivot through a D "
     "bore -- and fails travel spent interfering deeper than the seat "
     "does (by more than half the allowance) past the lead-in too: forced "
     "harder than its own press. Answers {pass, entry, rotation_deg (the "
     "orientation reported, "
     "from the placed one), travel_mm, interfering_mm, press_mm, "
     "excess_mm, deeper_mm, lead_in_mm, from_mm (where interference "
     "begins, from the "
     "seat), worst_depth_mm (the most the faces must give, allowance "
     "included), worst_volume_mm3, step_mm, samples, allowance_mm, "
     "axis_point_mm, axis_dir, axis_from, tries[]{entry, rotation_deg, "
     "seats, complete, pass, interfering_mm, excess_mm, deeper_mm}}. An "
     "orientation "
     "either side is symmetric under is skipped; one that does not seat "
     "is reported, never chosen. Refused when both sides carry modelled "
     "threads: a screw goes on by turning. Runs as a job, off the frame "
     "(seconds even on a herringbone pair); the requirement kind "
     "`insertion` states it once.",
     "a:int|string, b:int|string, entry:'positive'|'negative'|'either', "
     "mate?:int|string, axis?:object, allowance_mm?:number, samples?:int, "
     "rotations?:int, lead_in_mm?:number",
     remote::ReadOnly, remote::Returns<InsertionAnswer>()},
    {"check_assembly_sequence",
     "Check the active assembly's sequence "
     "(docs/assemblies/README.md#assembly-sequences; set_assembly_sequence "
     "states it): each step's occurrence (or group, as one) slid home "
     "along its path -- a "
     "step's `direction`, else the axis of its own cylinder that its mate "
     "seats, both ways -- against EVERY occurrence placed before it, not "
     "only its mate partner, as check_insertion slides one pair (by "
     "sections, one exact boolean confirming each step), at the pose the "
     "pose steps before it set (a step's `at_pose`; a pose step's row says "
     "what it `moved`). The first placing step is "
     "the base. A step that cannot be checked (gone, no matter, no mate to "
     "a placed part and no direction, no cylinder at its mate, a group "
     "with no common seat axis, a pose that does not solve) is refused "
     "naming it; an occurrence with matter that no step places is listed "
     "in `missing` and fails the sequence. A placed part's sections are cut "
     "once per direction and moved to each later step's path (`sections`: "
     "{reused, cut, evicted} solids; a step's `solids`). The answer is "
     "kept under everything it reads -- the assembly, every placed part's "
     "bodies and threads and tolerances, the sequence and its allowance -- "
     "and a check of the same again (this RPC, the assembly_sequence "
     "requirement, Play) is answered from it, `reused: true` and the "
     "timings those of the run it kept. Runs as an assembly_sequence job, "
     "off the frame.",
     "", remote::ReadOnly, remote::Returns<SequenceAnswer>()},
    {"check_seal",
     "Whether two occurrences' contact SEALS (docs/inspect/README.md#seals) "
     "{a, b: occurrence ids or names, or paths into a sub-assembly "
     "(\"2/17\", \"Unit/Pod\")}: where they overlap (a "
     "gasket pressed) and where analytic faces lie on each other within "
     "1 µm (a skirt on a shoulder), cut by a half-plane through the "
     "contact's axis every half degree; a RING is a path of those traces, "
     "each touching the next, that comes back to the trace it left -- a "
     "thread's flanks go round but come back a pitch along, and are no "
     "ring. Answers {sealed, least_width_mm (the widest closed ring's "
     "narrowest trace, mm; 0 when none closes), rings[]{least_width_mm, "
     "at_deg, least_interference_mm (0 = touching), radius_mm, centre_mm "
     "(on the axis, level with it)}, angles about the axis from world X "
     "(world Y for an axis near X), "
     "open[]{from_deg, to_deg} (arcs with no contact at all: a notch), "
     "axis_point_mm, axis_dir, axis_from, samples, touch_tol_mm, "
     "contact_area_mm2, overlap_volume_mm3, note?}. Refused when the two "
     "do not touch. Runs on the frame: seconds on modelled threads. The "
     "requirement kind `seal` bounds least_width_mm.",
     "a:int|string, b:int|string", remote::ReadOnly,
     remote::Returns<SealAnswer>()},
    {"check_containment",
     "Whether occurrence a lies inside occurrence b, an ALLOWED volume "
     "(docs/inspect/README.md#containment) {a, b: occurrence ids or names, "
     "or paths into a sub-assembly (\"2/17\", \"Unit/Pod\")}: an aero package "
     "inside the box the rules allow it. What "
     "lies outside is the cut a - b (non-destructive); answers {inside, "
     "protrusion_mm (how far the outside piece reaches from b: the largest "
     "distance over its vertices and samples along its edges and inside its "
     "faces, exact where that is a vertex; 0 inside), outside_volume_mm3, "
     "worst_at_mm (where), points (how many were measured)}. Flush with a "
     "wall is inside. A mesh body (a swept volume) is read by its "
     "triangles: mode mesh, tolerance_mm. Refused when b has no solid or "
     "closed mesh. A cancellable job off the frame. The "
     "requirement kind `contained_in` bounds protrusion_mm.",
     "a:int|string, b:int|string", remote::ReadOnly,
     remote::Returns<ContainmentAnswer>()},
    {"ray_cast",
     "Cast one or more straight rays against the visible placed bodies of the "
     "active assembly (docs/inspect/README.md#line-of-sight), in millimetres: "
     "{origin_mm, direction | to_mm, max_mm?, all?, ignore?}, or `rays` (a "
     "list of ray objects), or `origins_mm` with `directions: {sphere: n}` "
     "(n directions evenly over the unit sphere). Tests each ray against the "
     "cached triangle trees in parallel, settling any graze within a body's "
     "tessellation deflection on the B-Rep. Single-ray answers {hit, "
     "occurrence? (path), body?, element? (face name), point_mm?, "
     "distance_mm?, hits? (all crossings in order when `all`)}; batch/sphere "
     "answers `rays` [{origin_mm, direction, hit, occurrence?, body?, "
     "element?, point_mm?, distance_mm?, hits?}]. Refuses both `direction` "
     "and `to_mm`, non-positive `max_mm`, empty lists, or unknown `ignore` "
     "references before casting.",
     "origin_mm?:number[3], direction?:number[3], to_mm?:number[3], "
     "max_mm?:number>0, all?:bool, ignore?:any[], rays?:object[], "
     "origins_mm?:any[], directions?:object",
     remote::ReadOnly, remote::Returns<RayCastAnswer>()},
    {"line_of_sight",
     "Check straight-line visibility between two regions `from` and `to` of "
     "the active assembly (docs/inspect/README.md#line-of-sight), in "
     "millimetres: `expect` is 'clear' (nothing may stand on a line) or "
     "'blocked' (every line must cross one of `by`, occurrences or "
     "{occurrence, bodies, clip?}: a `by` target's `clip`, one "
     "{origin_mm, normal} or a list, counts only its matter on the kept "
     "side of every plane, on its mesh). Each region is {points_mm: [...]}, "
     "{occurrence}, "
     "{occurrence, bodies}, or {occurrence, faces: [{feature_id, element}]}, "
     "with optional `clip: {origin_mm, normal}`, or a list of regions (their "
     "union). `from` may also be {groups: [{name?, points_mm, ignore?}]}; a "
     "group holds when any of its points holds against all of `to`. Geometry "
     "regions are sampled on their surface at `spacing_mm` (defaulting from "
     "the region's box), facing samples only, ending one deflection short of "
     "the target; grazes within deflection are settled on the B-Rep. Answers "
     "{pass, lines, failing (failing lines, or failing groups with `groups`), "
     "refined, spacing_mm, samples: {from, to}, deflection_mm, sampled: true, "
     "points? / groups? [{holds, fraction, blocked_by}], blocked_by, "
     "worst[]{from_mm, to_mm, blocked, occurrence?, body?, hit_mm?}}. Refused "
     "before casting when any reference resolves to no surface.",
     "from:object|any[], to:object|any[], expect:'clear'|'blocked', "
     "by?:any[], ignore?:any[], spacing_mm?:number>0",
     remote::ReadOnly, remote::Returns<LineOfSightAnswer>()},
    {"interference",
     "Pairwise check between bodies or occurrences: {clash, volume_mm3, "
     "distance, "
     "state: clash|touching|clear}. touch_tol (mm, default 0.001) splits "
     "touching from clear; the no-pair assembly sweep stays clash-only — use "
     "contact_report for the full picture. `pairs` [{a, b}] checks many "
     "named pairs in one call (with mode, touch_tol, separate; each side "
     "placed once, side by side): `answers`, in their order, each what "
     "naming that pair alone answers, and `clash` when any does. The "
     "no-pair sweep lists its clashes under both `pairs` and `clashes`. "
     "That sweep is BOUNDED: pairs whose "
     "boxes do not overlap cannot clash and cost one box test, the rest are "
     "checked closest-first up to max_pairs (4000) or deadline_s (20 s, "
     "checked between pairs — a single boolean can overrun it) and the "
     "response "
     "says what it checked, box-cleared and left unchecked. It sweeps every "
     "level of the tree: the top-level occurrences against each other (a "
     "sub-assembly as one unit), and inside each placed sub-assembly its "
     "own occurrences against each other, named by path (\"Box/Lid\"), so "
     "every two parts are paired once, where their branches part; "
     "`occurrences` counts the units swept. A clashing pair of units of "
     "which one is a sub-assembly is resolved to its LEAVES: every leaf "
     "pair under it whose boxes meet is checked the same way (on the "
     "sweep's workers) and the entry lists the ones that clash as "
     "`leaf_pairs` [{a, b (path labels), a_ref, b_ref (what a named "
     "{a, b} call takes: a top-level occurrence's id, or the id chain "
     "\"2/17\" into a sub-assembly), and the mode's site}] with "
     "`leaf_pairs_checked`; every entry carries `a_ref`/`b_ref` too, and "
     "the top-level `leaf_clashes` [{a, b, a_ref, b_ref}] is every clashing "
     "leaf pair of the sweep in one list (a flagged pair of two parts as "
     "it is, a sub-assembly's as its leaf_pairs), so confirming a mesh "
     "sweep exactly is one named exact call per entry -- or none: with "
     "mode mesh, confirm: 'exact' checks every leaf_clashes entry exactly "
     "on the sweep's workers (meshes built first, the booleans "
     "non-destructive) and puts the named exact pair's answer under its "
     "`exact` {clash, volume_mm3, distance, state, site; error on a failed "
     "boolean}, with `confirm` {pairs, checked, states, elapsed_s, "
     "unchecked? (past deadline_s, which this pass gets afresh)}; touch_tol "
     "splits its touching from clear. leaves: false skips the resolution. "
     "A NAMED pair with leaves: true is resolved the same way "
     "(docs/inspect/README.md#leaf-pairs-of-two-named-sides): every part "
     "under a against every part under b whose boxes meet, the clashing "
     "ones under `leaf_clashes` (confirm 'exact' too), with the sweep's "
     "bounds, coverage and receipt; a side inside the other is refused. "
     "a_body/b_body narrow a named pair's side to one body of its part, "
     "by name or creating feature id, answered as `a_body`/`b_body` "
     "(docs/inspect/README.md#one-body-of-a-part). "
     "A part "
     "INSIDE a "
     "sub-assembly is "
     "addressed by path — \"Gangway/Board 19\", or the id chain \"2/17\" "
     "when a name repeats — which is the only way to ask a question that "
     "spans the boundary (read-only; a sub-assembly is edited on its tab). "
     "mode: exact (default — a real boolean, and the clash VOLUME) or "
     "mesh (triangles + an AABB tree: ~10x faster, a yes/no and no "
     "volume, decided to the reported deflection_mm; re-run exact on "
     "anything that must be certain). Mesh mode calls a pair that meets "
     "only on a surface -- a face seated on a face, no triangle piercing "
     "another -- `touching`, not a clash, as exact mode does; its sweep "
     "lists clashes only. An EXACT named pair waits off the frame: its "
     "boolean and distance run on an `interference` background job on "
     "copies of the two sides, and the call answers when it lands, so a "
     "pair of modelled threads (seconds of helicoids) holds neither the "
     "window nor other clients; a pair whose surfaces the meshes prove "
     "apart is weighed with no boolean. On an assembly every pair names its "
     "sides `a_name`/`b_name` (and `a`/`b`, the same labels) plus "
     "`a_id`/`b_id` when both are occurrences of this assembly — the "
     "vocabulary run_motion_study and contact_report use. WHERE: an exact "
     "clash (named pair or sweep) carries `centroid_mm` and "
     "`bbox_min_mm`/`bbox_max_mm`, the overlap solid's centre and world "
     "bounds in millimetres, and where it is several pieces apart `sites` "
     "[{volume_mm3, centroid_mm, bbox_min_mm, bbox_max_mm}] (largest first, "
     "at most 16 of `site_count`): the centroid of pieces apart lies "
     "between them; each exact clash and site also carries `depth_mm` "
     "and `depth_dir`, the overlap's thinnest width and its direction "
     "(docs/inspect/README.md#how-deep-a-clash-goes: a lower bound of the "
     "separating shift for convex parts, less where one is inside the "
     "other); with separate: true each exact clash (named pair, sweep, "
     "leaf pairs, confirm) also carries `separation` {state: free | "
     "captive | unknown, distance_mm, dir (a's move; b's the opposite), "
     "exact, lower_mm, tolerance_mm, directions, checks}: the least "
     "straight move found that frees the pair without driving it deeper, "
     "`captive` when none does (#how-far-it-has-to-move) -- tens of "
     "booleans a clash, so off by default; a named mesh pair that is apart "
     "gives the meshes' "
     "`distance_mm`, good to `tolerance_mm` (both deflections), as a "
     "mesh-mode clearance requirement reads it; a mesh check knows only "
     "THAT they overlap, so "
     "its sweep entries carry `within_min_mm`/`within_max_mm` instead — the "
     "region the two sides' boxes share, which holds the overlap somewhere. "
     "DESIGNED overlaps are relieved by the exact check and reported apart "
     "(docs/inspect/README.md#designed-overlaps): an engaged thread "
     "(`engaged_thread_pairs`), a ring in its groove (`ring_grip_pairs`) "
     "and a PRESS FIT — two coaxial round faces, one inside the other, whose "
     "size bands (a tolerance, a bearing's ISO 492 band, read at the printed "
     "size on a printed part) allow the interference: a named pair gives "
     "`press_fit_pairs` and `press_fits` [{fit, diameter_mm, "
     "interference_mm, max_interference_mm, engaged_length_mm, "
     "volume_mm3}], the exact sweep a top-level `press_fits` [{a, b, fits, "
     "volume_mm3}]. A round overlap beside a banded face that is NOT a fit "
     "(past the band, a clearance fit, no band on one side, off-axis) stays "
     "a clash with `press_fit_refused` [{fit, reason, excess_mm?}]. A SNAP "
     "HOOK's nose (a SnapHook feature's) through the other part is relieved "
     "too, since the hook bends out of the way by exactly its depth: "
     "`snap_engagements` [{hook, hook_id, depth_mm (how far the other part "
     "reaches into the nose, at most undercut_mm), volume_mm3, at_mm}] and "
     "`snap_volume_mm3`; what is left past the nose, deeper than the hook "
     "bends or on its beam, stays a clash with `snap_refused` [{hook, "
     "reason, volume_mm3}]. Mesh "
     "mode relieves none of these, and says so in `relieves`. A MESH "
     "body's pair (docs/inspect/README.md#mesh-bodies-in-the-contact-checks) "
     "is read off the triangles, its overlap by manifold, so its numbers "
     "hold to `tolerance_mm` (the B-Rep side's tessellation, 0 between "
     "meshes), not exactly; an open mesh that crosses is a clash with no "
     "volume, `volume_refused` saying why.",
     "a?:string|int, b?:string|int, a_body?:string|int, b_body?:string|int, "
     "pairs?:object[], mode?:'exact'|'mesh', max_pairs?:int>=0, "
     "deadline_s?:number, touch_tol?:number, leaves?:bool, "
     "confirm?:'exact', separate?:bool",
     remote::ReadOnly, remote::Returns<InterferenceAnswer>()},
    {"near",
     "What stands within a distance of one occurrence "
     "(docs/inspect/README.md#near) {of: an occurrence id, name or path "
     "(\"2/17\", \"Unit/Pod\"), a sub-assembly included; within_mm: how "
     "near, 0 or more; against?: a list of occurrences to look among "
     "(default every visible part not under `of`); mode?: mesh (default, "
     "off the cached triangles, good to tolerance_mm) | exact; limit?: rows "
     "(default 20); deadline_s?: 20}. Every PART (leaf) whose box comes "
     "within within_mm of a part of `of` is measured on the sweep's "
     "workers, and those within it are listed nearest first: parts "
     "[{occurrence, ref, distance_mm, tolerance_mm (mesh), from, from_ref "
     "(the part of `of` it is nearest)}], up to limit of `count`; a mesh "
     "row is listed when it MAY be within (distance less tolerance). A "
     "distance of 0 is touching or overlapping (interference says which). "
     "Also leaves (the parts looked among), pairs_checked, "
     "pairs_box_cleared, elapsed_s, and pairs_unchecked + truncation when "
     "deadline_s stopped it. Refused before measuring: a missing or "
     "negative within_mm, a side that names nothing or no matter, an "
     "against side inside `of` or holding it, a part tab.",
     "of:int|string, within_mm:number, against?:any[], "
     "mode?:'mesh'|'exact', limit?:int, deadline_s?:number",
     remote::ReadOnly, remote::Returns<NearAnswer>()},
    {"contact_report",
     "Contact graph: connected components (len 1 = one connected "
     "structure), per-pair state/distance, near_misses (gap <= near_tol, "
     "default 1.0 mm), clashes. near_tol and touch_tol are both MILLIMETRES "
     "(touch_tol defaults to 0.001, and splits touching from clear). Bounded "
     "like the interference sweep "
     "(closest-first up to max_pairs 4000 / deadline_s 20 s, with the coverage "
     "in the "
     "response). Assembly tab: over occurrences, plus "
     "intended-vs-realized mate diffs when mates exist. Part tab: over the "
     "part's BODIES — catches a bracket floating inside one part, which "
     "the occurrence-level sweep cannot see. Each CLASH also carries "
     "`centroid_mm` and `bbox_min_mm`/`bbox_max_mm` (world millimetres): "
     "WHERE the solid-in-solid is, so a pair of names and a volume is not "
     "the whole answer; an overlap in several pieces apart also carries "
     "`sites` [{volume_mm3, centroid_mm, bbox_min_mm, bbox_max_mm}] "
     "(largest first, at most 16 of `site_count`), and how deep: "
     "`depth_mm`, `depth_dir` (docs/inspect/README.md#how-deep-a-clash-goes), "
     "and with separate: true `separation`, the move that frees it "
     "(#how-far-it-has-to-move; tens of booleans a clash). "
     "A pair whose "
     "two shapes carry more than `exact_face_budget` faces between them "
     "(default 20000 — an imported mesh is one face per TRIANGLE) is NOT "
     "checked and is listed in `not_checked` with its face count: the "
     "deadline stops new dispatches and cannot preempt a boolean already "
     "running, so one such pair does not slow the sweep down, it hangs it. "
     "A PRESS FIT the bands allow is relieved, not a clash: its pair is "
     "`touching` and carries `press_fits`, and `press_fits` lists every one "
     "(docs/tolerances/README.md#press-fits); a clash beside a banded round "
     "face carries `press_fit_refused` saying why it is not a fit. "
     "mode 'mesh' screens every pair on the tessellation first: a pair "
     "whose triangles cross goes to the exact boolean, and one whose "
     "triangles do not has its exact distance measured, which settles it "
     "without a boolean when it is positive and neither side is inside "
     "the other (`checked`: distance | boolean per pair, `mesh_cleared` "
     "the count settled by distance). The answer is the exact one either "
     "way: same states, distances, clashes and press fits. A mesh body's "
     "pair is read as interference reads it (`tolerance_mm`, "
     "`volume_refused`). {async: true} runs "
     "it as a background job (`contact` in "
     "background_jobs, one at a time) and answers `job`: contact_status "
     "{job} reports progress and then the report, cancel_background_job "
     "{kind: 'contact'} stops it. The job is cancelled when the connection "
     "that started it closes, unless `outlive_client: true`.",
     "async?:bool, deadline_s?:number, exact_face_budget?:int>=0, "
     "max_pairs?:int>=0, mode?:string, near_tol?:number, "
     "outlive_client?:bool, touch_tol?:number, separate?:bool",
     remote::ReadOnly, remote::Returns<ContactReportAnswer>()},
    {"contact_status",
     "An async contact_report by its `job` id, from any tab: {job, kind, "
     "label, running: true, fraction, elapsed_seconds, cancellable, "
     "cancel_requested, outlives_client} while it runs; {running: false, "
     "outcome (done|cancelled|failed), seconds, error?, cancel_reason?, "
     "report?} once it has ended, `report` being exactly what the "
     "synchronous call would have answered (a cancelled run keeps none; "
     "its distance, near_tol and touch_tol in millimetres). "
     "An id that names no contact job is refused, naming those there are.",
     "job:int", remote::ReadOnly | remote::BuildAware,
     remote::Returns<ContactStatus>()},
};
std::span<const MethodDoc> ContactMethodDocs() { return ContactMethods; }

namespace {

// --- contact_report
// (docs/inspect/README.md#clashes-contact-and-floating-parts)
//
// Two halves, so the second can run as a job: GATHER (main thread: the
// tab's bodies, placed in world space, their boxes, the mates) and SWEEP
// (pure: the pairs, the union-find, the response). An async report gathers
// DEEP COPIES (CADShape::DetachedUnlocated), because the frame may mesh the
// document's own shapes while the worker reads them
// (docs/ui/long-operations.md).

// One node of the contact graph: a body on a part tab, a top-level
// occurrence's whole flattened subtree on an assembly tab.
struct ContactEnt {
  std::string name;
  uint64_t id = 0;          // the occurrence's; 0 on the bodies scope
  std::vector<Body> bodies; // placed in world space
  glm::dvec3 min{0.0}, max{0.0};
  size_t faces = 0; // how heavy an exact boolean against it would be
};

struct ContactSweep {
  bool bodiesScope = false;
  bool mesh = false; // mode: "mesh" — screen on triangles first
  std::vector<ContactEnt> ents;
  std::vector<std::string> skipped;
  double touchTol = 1e-3, nearTol = 1.0, deadline = 20.0;
  size_t maxPairs = 4000, faceBudget = 20000;
  // Each clash's separating translation too (separate: true).
  bool separate = false;
  // For the intended-vs-realized diff (assembly scope, mates present).
  struct MateRef {
    std::string name;
    uint64_t id = 0, a = 0, b = 0;
  };
  std::vector<MateRef> mates;
  std::map<uint64_t, std::string> occNames;
  bool copies = false; // the bodies are this sweep's own (an async run)
  // Tests only: how long each pair of an ASYNC run waits before it is
  // checked (LOBOLE_TEST_CONTACT_PAIR_MS), so a smoke can watch a run in
  // progress and cancel it before it ends, on any machine. A cancel ends
  // the wait.
  int pairDelayMs = 0;
};

// The parameters, read and checked before anything is gathered or started:
// a refused call changes nothing
// (docs/scripting/rpc.md#a-refused-call-changes-nothing).
ContactSweep ContactParams(const RpcParams& p) {
  ContactSweep sw;
  sw.touchTol = p.value("touch_tol", 1e-3);
  sw.nearTol = p.value("near_tol", 1.0);
  sw.maxPairs = p.value("max_pairs", size_t{4000});
  sw.deadline = p.value("deadline_s", 20.0);
  sw.faceBudget = p.value("exact_face_budget", size_t{20000});
  const std::string mode = p.value("mode", std::string("exact"));
  if (mode != "exact" && mode != "mesh")
    throw std::runtime_error("contact_report mode '" + mode +
                             "' is not one of: exact, mesh");
  sw.mesh = mode == "mesh";
  sw.separate = p.value("separate", false);
  return sw;
}

// What the gather keeps of a body: the body itself on the synchronous path,
// a deep copy at the same placement on an async one.
// A mesh body's triangles are immutable and shared, so a worker reads them
// as they are; on an assembly they are placed (PlacedBody), not its shape.
Body ContactBody(const Body& b, const CADShape& placed, bool copy) {
  Body nb = b;
  if (!b.IsMesh())
    nb.shape = copy ? placed.DetachedUnlocated().LocatedLike(placed) : placed;
  return nb;
}

// An exact interference of two named sides, handed off the frame
// (ParkInspectionRequest): set around the parking call into the handler,
// which then resolves the pair and deep-copies its bodies (ContactBody) on
// the main thread, leaves the boolean and the distance in `compute` for a
// worker, and answers nothing itself.
struct OffFrameInterference {
  std::function<json()> compute;
  std::string label;
  // Answered on the frame (MeshesProveApart): no job is started.
  std::optional<json> answered;
};
thread_local OffFrameInterference* g_offFrame = nullptr;

// check_insertion, read and checked on the frame and parked on a job
// (ParkInspectionRequest): what the job runs, on copies of both sides.
struct OffFrameInsertion {
  std::function<json(const std::atomic<bool>&, std::atomic<double>&)> compute;
  std::string label;
  std::string kind = "insertion"; // the job's
};
thread_local OffFrameInsertion* g_offFrameInsertion = nullptr;

// The named-pair exact answer, from the pair's bodies: `base` carries what
// the handler already knows (the mode, the sides' names). Pure, so a worker
// may run it on deep copies; it forgets their meshes after.
InterferenceExact ExactPairAnswer(const std::vector<Body>& a,
                                  const std::vector<Body>& b, double touchTol,
                                  bool copies, bool separate = false) {
  const auto c =
      Measure::ContactBetween(a, glm::dmat4(1.0), b, glm::dmat4(1.0), true,
                              /*wantDepth=*/true, separate);
  if (copies)
    for (const std::vector<Body>* side : {&a, &b})
      for (const Body& x : *side)
        if (!x.IsMesh())
          collide::Forget(x.shape);
  if (!c)
    throw std::runtime_error(
        "interference check failed — an OpenCASCADE boolean/extrema "
        "threw, usually on an invalid or empty body; run "
        "check_geometry on both sides");
  InterferenceExact out{};
  out.clash = c->Clashes();
  out.volume_mm3 = c->volume;
  out.distance = c->distance;
  out.state = ContactState(*c, touchTol);
  FillOverlapSite(out, *c);
  FillMeshTolerance(out, *c);
  return out;
}

// A named pair's answer: what the handler knows of it (`base`: the mode,
// the sides' names) and its exact check.
InterferenceAnswer WithExact(InterferenceAnswer out,
                             const InterferenceExact& e) {
  out.clash = e.clash;
  out.volume_mm3 = e.volume_mm3;
  out.distance = e.distance;
  out.state = e.state;
  if (e.press_fits)
    out.press_fits = *e.press_fits;
  out.engaged_thread_pairs = e.engaged_thread_pairs;
  out.thread_engagement_volume_mm3 = e.thread_engagement_volume_mm3;
  out.ring_grip_pairs = e.ring_grip_pairs;
  out.ring_grip_volume_mm3 = e.ring_grip_volume_mm3;
  out.press_fit_pairs = e.press_fit_pairs;
  out.press_fit_volume_mm3 = e.press_fit_volume_mm3;
  out.press_fit_refused = e.press_fit_refused;
  out.snap_engagements = e.snap_engagements;
  out.snap_volume_mm3 = e.snap_volume_mm3;
  out.snap_refused = e.snap_refused;
  out.centroid_mm = e.centroid_mm;
  out.bbox_min_mm = e.bbox_min_mm;
  out.bbox_max_mm = e.bbox_max_mm;
  out.depth_mm = e.depth_mm;
  out.depth_dir = e.depth_dir;
  out.separation = e.separation;
  out.sites = e.sites;
  out.site_count = e.site_count;
  out.tolerance_mm = e.tolerance_mm;
  out.volume_refused = e.volume_refused;
  return out;
}

// The handler's exact named pair: computed here, or -- parked -- packed for a
// worker on deep copies, the request answered when it lands.
// Do the sides' cached meshes prove every body pair apart -- each pair's
// tessellations further apart than both deflections and the contact fuzz?
// Then no boolean runs (ContactBetween skips it on the same proof), and the
// exact answer is the distance pass on the meshes already cached, which the
// worker would have to build again on its copies.
bool MeshesProveApart(const std::vector<Body>& a, const std::vector<Body>& b,
                      double touchTol) {
  constexpr double kFuzz = 1.0e-3; // Measure.cpp's kContactFuzz
  const double margin = std::max(kFuzz, touchTol);
  for (const Body& x : a)
    for (const Body& y : b) {
      // A mesh body's pair is read off its triangles on the worker.
      if (x.IsMesh() || y.IsMesh())
        return false;
      if (x.shape.GetShape().IsNull() || y.shape.GetShape().IsNull())
        continue;
      // Stops at the first triangle pair within reach: a pair that is not
      // apart (most named pairs a caller still asks exactly) costs little.
      if (collide::WithinTolerance(x.shape, glm::dmat4(1.0), y.shape,
                                   glm::dmat4(1.0), margin))
        return false;
    }
  return true;
}

InterferenceAnswer ExactPair(const std::vector<Body>& a,
                             const std::vector<Body>& b, double touchTol,
                             InterferenceAnswer base, const std::string& label,
                             bool separate) {
  // Proven apart by the meshes, answered here: a job on deep copies costs
  // their tessellation and a frame's round trip, 0.15 s a pair, for a
  // boolean nobody runs (docs/inspect/README.md#a-pair-the-meshes-prove-apart).
  if (g_offFrame == nullptr)
    return WithExact(std::move(base),
                     ExactPairAnswer(a, b, touchTol, false, separate));
  if (MeshesProveApart(a, b, touchTol)) {
    g_offFrame->answered = Answer(WithExact(
        std::move(base), ExactPairAnswer(a, b, touchTol, false, separate)));
    return InterferenceAnswer{}; // the parked request answers instead
  }
  std::vector<Body> ca, cb;
  for (const Body& x : a)
    ca.push_back(ContactBody(x, x.shape, true));
  for (const Body& x : b)
    cb.push_back(ContactBody(x, x.shape, true));
  g_offFrame->label = label;
  g_offFrame->compute = [ca = std::move(ca), cb = std::move(cb), touchTol,
                         separate, base = std::move(base)]() {
    return Answer(
        WithExact(base, ExactPairAnswer(ca, cb, touchTol, true, separate)));
  };
  return InterferenceAnswer{}; // the parked request answers instead
}

void GatherContactBodies(ContactSweep& sw, const Document& doc) {
  sw.bodiesScope = true;
  for (const Body& b : doc.GetBodies()) {
    if (b.reference)
      continue; // a derived ghost is not this part's matter
    ContactEnt e;
    e.name = b.name;
    e.bodies.push_back(ContactBody(b, b.shape, sw.copies));
    if (!Measure::WorldBounds(e.bodies, glm::dmat4(1.0), e.min, e.max)) {
      sw.skipped.push_back(b.name);
      continue;
    }
    e.faces = static_cast<size_t>(e.bodies.front().shape.FaceCount());
    sw.ents.push_back(std::move(e));
  }
}

// A5: one node per TOP-LEVEL occurrence, whose geometry is its whole
// flattened subtree in world space. That is what makes "is the gangway
// attached to the dock" a question about two nodes and the hinges between
// them, instead of thirty parts — and the reason a clash BETWEEN two parts
// inside one sub-assembly does not appear here: it belongs to that
// assembly's own report, on its own tab.
void GatherContactOccurrences(ContactSweep& sw, ui::AppState& state) {
  std::map<uint64_t, std::vector<Body>> byRoot;
  std::set<uint64_t> hasRealLeaf, hasRefLeaf;
  for (const assembly::FlatInstance& inst : ui::FlattenActiveAssembly(state)) {
    if (!inst.visible)
      continue;
    if (inst.part != nullptr && inst.part->IsReference()) {
      hasRefLeaf.insert(inst.rootOccurrenceId);
      continue;
    }
    hasRealLeaf.insert(inst.rootOccurrenceId);
    for (const Body& b : inst.part->GetBodies()) {
      // A derived ghost is not the occurrence's matter: the gripper body
      // carrying a copy of the servo it was drawn on reported a 15 cm3
      // clash with that servo — its own ghost.
      if (b.reference)
        continue;
      byRoot[inst.rootOccurrenceId].push_back(
          b.IsMesh()
              ? PlacedBody(b, inst.world)
              : ContactBody(b, b.shape.Transformed(inst.world), sw.copies));
    }
  }
  for (const Occurrence& o : state.assembly->GetOccurrences()) {
    sw.occNames[o.id] = o.name;
    if (!o.visible || state.assembly->OccurrenceSuppressed(o.id))
      continue;
    if (o.refKind == OccurrenceRef::Part) {
      const Document* pd = ui::OccurrencePartDoc(state, o);
      if (pd != nullptr && pd->IsReference())
        continue;
    } else if (hasRefLeaf.count(o.id) != 0 && hasRealLeaf.count(o.id) == 0) {
      continue; // sub-assembly holding only reference parts
    }
    const auto it = byRoot.find(o.id);
    ContactEnt e;
    e.name = o.name;
    e.id = o.id;
    if (it != byRoot.end())
      e.bodies = it->second;
    if (e.bodies.empty() ||
        !Measure::WorldBounds(e.bodies, glm::dmat4(1.0), e.min, e.max)) {
      sw.skipped.push_back(o.name); // nothing resolvable under it
      continue;
    }
    for (const Body& b : e.bodies)
      e.faces += static_cast<size_t>(b.shape.FaceCount());
    sw.ents.push_back(std::move(e));
  }
  for (const Mate& mt : state.assembly->GetMates())
    sw.mates.push_back({mt.name, mt.id, mt.a.occurrenceId, mt.b.occurrenceId});
}

// A body as a side of a mesh query: its shape, or a mesh body's triangles.
collide::Side SideOf(const Body& b) {
  return b.IsMesh() ? collide::Side{nullptr, b.mesh}
                    : collide::Side{&b.shape, nullptr};
}

// The mesh screen: whether the tessellations of the two sides cross, or one
// lies inside the other (collide::Overlap). A pair whose triangles cross is
// overlapping to within the deflection and goes straight to the boolean,
// which weighs it; one whose triangles do not is asked for its exact
// distance first (Measure::ClearanceBetween), and needs no boolean when
// that proves it apart.
bool MeshCrosses(const std::vector<Body>& a, const std::vector<Body>& b,
                 double& deflection) {
  for (const Body& x : a) {
    if (!x.IsMesh() && !x.shape.IsValid())
      continue;
    for (const Body& y : b) {
      if (!y.IsMesh() && !y.shape.IsValid())
        continue;
      // A mesh body by its own triangles (collide::MeshOf).
      const collide::Result r =
          x.IsMesh() || y.IsMesh()
              ? collide::Overlap(SideOf(x), glm::dmat4(1.0), SideOf(y),
                                 glm::dmat4(1.0))
              : collide::Overlap(x.shape, glm::dmat4(1.0), y.shape,
                                 glm::dmat4(1.0));
      deflection = std::max(deflection, r.deflection);
      // Touching too: a seated pair is in contact, and the boolean is
      // what says so exactly.
      if (r.intersects || r.touching)
        return true;
    }
  }
  return false;
}

ContactReport RunContactSweep(ContactSweep& sw, const std::atomic<bool>* cancel,
                              std::atomic<double>* fraction) {
  std::vector<ContactEnt>& ents = sw.ents;
  // Every mesh built HERE, one thread, before the workers start: building
  // one writes a triangulation onto the shape, and the workers' extrema read
  // those shapes (core/Parallel.h). ExactDistance asks for them in both
  // modes.
  // (Side by side where they share no topology: collide::WarmAll.)
  {
    std::vector<const CADShape*> shapes;
    for (const ContactEnt& e : ents)
      for (const Body& b : e.bodies)
        if (b.shape.IsValid())
          shapes.push_back(&b.shape);
    collide::WarmAll(shapes);
  }

  std::vector<size_t> parent(ents.size());
  for (size_t i = 0; i < parent.size(); ++i)
    parent[i] = i;
  const std::function<size_t(size_t)> find = [&](size_t i) -> size_t {
    return parent[i] == i ? i : parent[i] = find(parent[i]);
  };
  ContactReport out{};
  std::set<std::pair<uint64_t, uint64_t>> touchingIds;
  // Closest first, and bounded: on a 253-occurrence arm this is 31,878
  // pairs, and the ones sharing a PCB all pass the box test.
  std::vector<glm::dvec3> mins, maxs;
  for (const ContactEnt& e : ents) {
    mins.push_back(e.min);
    maxs.push_back(e.max);
  }
  // The deadline stops new DISPATCHES; a boolean already running cannot be
  // preempted. That is fine between parts and useless against a mesh
  // import, where one pair is not slow but effectively unbounded: an STL
  // arrives as one planar face per triangle, and two 54k-face bodies took a
  // documented sweep past ten minutes with a deadline_s of 20 set. So the
  // heavy pairs are not started, and the report says which -- a sweep that
  // quietly never returns is worse than one that says what it did not check.
  std::vector<ContactNotChecked> tooHeavy;
  const auto heavy = [&](size_t i, size_t j) {
    return sw.faceBudget > 0 && ents[i].faces + ents[j].faces > sw.faceBudget;
  };
  struct PairResult {
    std::optional<Measure::SetContact> contact;
    bool screened = false; // the mesh proved it clear: no boolean ran
    bool apart = false;    // the oriented boxes proved it out of range
  };
  std::atomic<double> deflection{0.0};
  std::atomic<size_t> screened{0};
  SweepPlan plan = PlanSweep(mins, maxs, sw.nearTol, sw.maxPairs);
  RunSweep(
      plan, sw.deadline,
      [&](size_t i, size_t j) -> PairResult {
        PairResult r;
        for (int waited = 0; waited < sw.pairDelayMs; waited += 10) {
          if (cancel != nullptr && cancel->load())
            break;
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        if (heavy(i, j))
          return r;
        // The bodies scope's second prefilter, for what the first cannot
        // reject: a long slanted member's axis-aligned box is mostly air,
        // so on a space frame nearly every pair survives it and pays for an
        // exact boolean. An oriented box follows the member.
        if (sw.bodiesScope &&
            Measure::SeparatedByOBB(ents[i].bodies, glm::dmat4(1.0),
                                    ents[j].bodies, glm::dmat4(1.0),
                                    sw.nearTol)) {
          r.apart = true;
          return r;
        }
        if (sw.mesh) {
          double d = 0.0;
          const bool crosses = MeshCrosses(ents[i].bodies, ents[j].bodies, d);
          double seen = deflection.load(std::memory_order_relaxed);
          while (d > seen && !deflection.compare_exchange_weak(
                                 seen, d, std::memory_order_relaxed))
            ;
          if (!crosses) {
            r.contact =
                Measure::ClearanceBetween(ents[i].bodies, glm::dmat4(1.0),
                                          ents[j].bodies, glm::dmat4(1.0));
            if (r.contact) {
              r.screened = true;
              screened.fetch_add(1, std::memory_order_relaxed);
              return r;
            }
          }
        }
        r.contact = Measure::ContactBetween(
            ents[i].bodies, glm::dmat4(1.0), ents[j].bodies, glm::dmat4(1.0),
            true, /*wantDepth=*/true, sw.separate);
        return r;
      },
      [&](size_t i, size_t j, const PairResult& r) {
        // The ids as well as the names: sixteen occurrences answer to
        // "ISO 4762 M3x10", and a reported pair that cannot say WHICH one
        // sends a caller hunting through list_occurrences.
        const auto sides = [&](auto& o) {
          o.a = ents[i].name;
          o.b = ents[j].name;
          if (!sw.bodiesScope) {
            o.a_id = ents[i].id;
            o.b_id = ents[j].id;
          }
        };
        if (r.apart)
          return;
        if (!r.contact) {
          if (heavy(i, j)) {
            ContactNotChecked h{};
            sides(h);
            h.faces = ents[i].faces + ents[j].faces;
            h.why = "an exact boolean between these two would not finish "
                    "inside any deadline; measure them with mode 'mesh', or "
                    "raise exact_face_budget";
            tooHeavy.push_back(std::move(h));
          }
          return;
        }
        const Measure::SetContact& c = *r.contact;
        const char* st = ContactState(c, sw.touchTol);
        ContactPair pair{};
        sides(pair);
        pair.state = st;
        pair.distance = c.distance;
        pair.volume_mm3 = c.volume;
        if (sw.mesh)
          pair.checked = r.screened ? "distance" : "boolean";
        FillPressFits(pair, c);
        FillMeshTolerance(pair, c);
        out.pairs.push_back(std::move(pair));
        if (!c.pressFits.empty()) {
          ContactFitPair fit{};
          sides(fit);
          fit.fits = PressFitsOf(c);
          fit.volume_mm3 = c.pressFitVolume;
          out.press_fits.push_back(std::move(fit));
        }
        if (std::string_view(st) != "clear") {
          parent[find(i)] = find(j);
          touchingIds.insert({std::min(ents[i].id, ents[j].id),
                              std::max(ents[i].id, ents[j].id)});
        }
        if (std::string_view(st) == "clash") {
          ContactClash clash{};
          sides(clash);
          clash.volume_mm3 = c.volume;
          FillOverlapSite(clash, c);
          out.clashes.push_back(std::move(clash));
        } else if (c.distance > sw.touchTol && c.distance <= sw.nearTol) {
          ContactNearMiss miss{};
          sides(miss);
          miss.distance = c.distance;
          out.near_misses.push_back(std::move(miss));
        }
      },
      cancel, fraction, /*booleans=*/!sw.mesh);

  std::map<size_t, std::vector<std::string>> comps;
  for (size_t i = 0; i < ents.size(); ++i)
    comps[find(i)].push_back(ents[i].name);
  std::vector<std::vector<std::string>> componentList;
  for (auto& [root, names] : comps)
    componentList.push_back(std::move(names));
  std::sort(componentList.begin(), componentList.end(),
            [](const auto& a, const auto& b) { return a.size() > b.size(); });
  out.connected = componentList.size() <= 1;
  out.components = std::move(componentList);
  out.clash = !out.clashes.empty();
  out.touch_tol = sw.touchTol;
  out.near_tol = sw.nearTol;
  out.mode = sw.mesh ? "mesh" : "exact";
  if (sw.mesh) {
    out.mesh_cleared = screened.load();
    out.deflection_mm = deflection.load();
  }
  FillSweepCoverage(out, plan, ents.size(), sw.maxPairs, sw.deadline,
                    tooHeavy.size());
  if (sw.bodiesScope) {
    out.occurrences.reset();
    out.scope = "bodies";
    out.bodies = ents.size();
  }
  if (!sw.skipped.empty())
    out.skipped = sw.skipped;
  if (!tooHeavy.empty())
    out.not_checked = std::move(tooHeavy);
  // Intended vs realized: only meaningful when the assembly HAS mates — in
  // a fixed-occurrence assembly every touching pair is "unmated".
  if (!sw.bodiesScope && !sw.mates.empty()) {
    auto& unrealized = out.unrealized_mates.emplace();
    auto& unmated = out.unmated_contacts.emplace();
    std::set<std::pair<uint64_t, uint64_t>> mated;
    for (const ContactSweep::MateRef& mt : sw.mates) {
      const auto key =
          std::make_pair(std::min(mt.a, mt.b), std::max(mt.a, mt.b));
      mated.insert(key);
      if (touchingIds.find(key) == touchingIds.end())
        unrealized.push_back({.id = mt.id, .mate = mt.name});
    }
    for (const auto& [ia, ib] : touchingIds)
      if (mated.find({ia, ib}) == mated.end()) {
        const auto a = sw.occNames.find(ia), b = sw.occNames.find(ib);
        if (a != sw.occNames.end() && b != sw.occNames.end())
          unmated.push_back({.a = a->second, .b = b->second});
      }
  }
  // An async run meshed its own copies; their cache entries go with them
  // (collide::Forget says why).
  if (sw.copies)
    for (const ContactEnt& e : ents)
      for (const Body& b : e.bodies)
        collide::Forget(b.shape);
  return out;
}

} // namespace

LeafContact SweepLeaves(const std::vector<asmquery::Leaf>& leaves,
                        double nearMm, double deadlineS,
                        const std::atomic<bool>* cancel,
                        std::atomic<double>* fraction) {
  constexpr double kTouchMm = 1e-3;
  constexpr size_t kFaceBudget = 20000; // contact_report's exact_face_budget
  std::vector<const asmquery::Leaf*> ents;
  std::vector<size_t> index, faces;
  std::vector<bool> scans;
  std::vector<glm::dvec3> mins, maxs;
  std::vector<const CADShape*> shapes;
  for (size_t i = 0; i < leaves.size(); ++i) {
    if (!leaves[i].bounded)
      continue;
    ents.push_back(&leaves[i]);
    index.push_back(i);
    mins.push_back(leaves[i].lo);
    maxs.push_back(leaves[i].hi);
    size_t n = 0;
    scans.push_back(std::any_of(leaves[i].bodies.begin(),
                                leaves[i].bodies.end(),
                                [](const Body& b) { return b.IsMesh(); }));
    for (const Body& b : leaves[i].bodies) {
      n += static_cast<size_t>(b.shape.FaceCount());
      if (b.shape.IsValid())
        shapes.push_back(&b.shape);
    }
    faces.push_back(n);
  }
  // Before the workers, as RunContactSweep warms them.
  collide::WarmAll(shapes);
  struct Result {
    enum class State { Clear, Near, Touching, Clash, Unknown } state;
    LeafContact::Pair pair;
    bool weighed = false;
  };
  LeafContact out;
  SweepPlan plan =
      PlanSweep(mins, maxs, nearMm, std::numeric_limits<size_t>::max());
  RunSweep(
      plan, deadlineS,
      [&](size_t i, size_t j) -> Result {
        using State = Result::State;
        Result r{State::Clear, {}, false};
        double deflection = 0.0;
        // A mesh body has no B-Rep whose mesh is cached: its pair is weighed.
        const bool scan = scans[i] || scans[j];
        if (!MeshCrosses(ents[i]->bodies, ents[j]->bodies, deflection)) {
          const asmquery::Reach g =
              asmquery::Distance(*ents[i], *ents[j], /*exact=*/false, nearMm);
          if (g.known && !scan && g.distance > g.tolerance + kTouchMm) {
            r.pair.gapMm = g.distance;
            r.state = g.distance <= nearMm ? State::Near : State::Clear;
            return r;
          }
          // Within both deflections: the meshes cannot tell a hair of air
          // from a seated face, and nothing here needs it told.
          if (g.known && !scan) {
            r.state = State::Touching;
            return r;
          }
        }
        if (faces[i] + faces[j] > kFaceBudget) {
          r.state = State::Unknown;
          r.pair.note = "their faces are too many for an exact boolean";
          return r;
        }
        const auto c = Measure::ContactBetween(
            ents[i]->bodies, glm::dmat4(1.0), ents[j]->bodies, glm::dmat4(1.0),
            /*wantDistance=*/scan, /*wantDepth=*/true);
        r.weighed = true;
        if (!c) {
          r.state = State::Unknown;
          r.pair.note = "the boolean failed on them";
          return r;
        }
        r.state = c->Clashes() ? State::Clash : State::Touching;
        if (scan && !c->Clashes() &&
            c->distance > c->meshToleranceMm + kTouchMm) {
          r.pair.gapMm = c->distance;
          r.state = c->distance <= nearMm ? State::Near : State::Clear;
          return r;
        }
        r.pair.volumeMm3 = c->volume;
        r.pair.depthMm = c->depthKnown ? c->depth : 0.0;
        r.pair.atMm = c->sites.empty() ? c->centroid : c->sites[0].centroid;
        r.pair.loMm = c->overlapMin;
        r.pair.hiMm = c->overlapMax;
        if (!c->fitsRefused.empty())
          r.pair.note =
              c->fitsRefused.front().fit + ": " + c->fitsRefused.front().reason;
        else if (!c->snapsRefused.empty())
          r.pair.note = c->snapsRefused.front().hook + ": " +
                        c->snapsRefused.front().reason;
        return r;
      },
      [&](size_t i, size_t j, const Result& r) {
        using State = Result::State;
        LeafContact::Pair p = r.pair;
        p.a = index[i];
        p.b = index[j];
        out.weighed += r.weighed ? 1 : 0;
        if (r.state == State::Clash)
          out.clashes.push_back(std::move(p));
        else if (r.state == State::Touching)
          out.touching.push_back(std::move(p));
        else if (r.state == State::Near)
          out.close.push_back(std::move(p));
        else if (r.state == State::Unknown)
          out.refused.push_back(std::move(p));
      },
      cancel, fraction);
  out.pairs = plan.exact.size();
  out.unchecked = plan.overBudget;
  return out;
}

namespace {

// contact_report's answer for a finished report: the same keys, each one
// the row's optional.
ContactReportAnswer ContactAnswerOf(const ContactReport& r) {
  ContactReportAnswer a;
  a.clash = r.clash;
  a.clashes = r.clashes;
  a.components = r.components;
  a.connected = r.connected;
  a.elapsed_s = r.elapsed_s;
  a.mode = r.mode;
  a.near_misses = r.near_misses;
  a.near_tol = r.near_tol;
  a.occurrences = r.occurrences;
  a.pairs = r.pairs;
  a.pairs_box_cleared = r.pairs_box_cleared;
  a.pairs_checked = r.pairs_checked;
  a.press_fits = r.press_fits;
  a.receipt = r.receipt;
  a.touch_tol = r.touch_tol;
  a.unmated_contacts = r.unmated_contacts;
  a.unrealized_mates = r.unrealized_mates;
  a.bodies = r.bodies;
  a.scope = r.scope;
  a.pairs_unchecked = r.pairs_unchecked;
  a.truncated = r.truncated;
  a.truncation = r.truncation;
  a.deflection_mm = r.deflection_mm;
  a.mesh_cleared = r.mesh_cleared;
  a.not_checked = r.not_checked;
  a.skipped = r.skipped;
  return a;
}

// An async contact_report: the sweep on a `contact` job. The report lands in
// AppState::contactReports by job id for contact_status to hand back.
uint64_t StartContactJob(ui::AppState& state, std::shared_ptr<ContactSweep> sw,
                         uint64_t owner) {
  struct Run {
    std::shared_ptr<ContactSweep> sweep;
    std::optional<ContactReport> report;
  };
  auto run = std::make_shared<Run>();
  run->sweep = std::move(sw);
  auto bg = std::make_unique<ui::BackgroundJob>();
  bg->kind = "contact";
  bg->label = std::string("Contact report (") +
              (run->sweep->bodiesScope ? "bodies" : "occurrences") + ", " +
              std::to_string(run->sweep->ents.size()) + ")";
  bg->cancellable = true;
  bg->owner = owner;
  bg->fraction.store(0.0); // the share of pairs checked: determinate
  ui::BackgroundJob* raw = bg.get();
  bg->thread = std::thread([run, raw]() {
    ArmOccSignalHandlers();
    try {
      run->report = RunContactSweep(*run->sweep, &raw->cancel, &raw->fraction);
    } catch (const Standard_Failure& e) {
      raw->error =
          e.GetMessageString() ? e.GetMessageString() : "OpenCASCADE failure";
    } catch (const std::exception& e) {
      raw->error = e.what();
    }
    run->sweep.reset();    // the copies go on the worker, not on the frame
    raw->done.store(true); // last
  });
  bg->finish = [run, raw](ui::AppState& s) {
    // A cancelled run's report is a prefix nobody asked for: it ends as
    // `cancelled` (the registry records it) and keeps nothing.
    // Kept as its JSON (contact_status reads it back into the struct).
    if (!raw->cancel.load() && run->report) {
      s.contactReports[raw->id] = Answer(*run->report);
      run->report.reset();
      // The last few, as finishedJobs keeps: a status asked just after the
      // end answers, and a session of async reports does not grow forever.
      while (s.contactReports.size() > 8)
        s.contactReports.erase(s.contactReports.begin());
    }
    return true;
  };
  return ui::StartBackgroundJob(state, std::move(bg)).id;
}

} // namespace

namespace {

// A parked exact interference: answered when its job lands.
class InterferenceWait : public Parking {
public:
  struct Run {
    std::function<json()> compute;
    json answer;
    std::string error;
    std::atomic<bool> done{false};
  };
  explicit InterferenceWait(std::shared_ptr<Run> run) : m_run(std::move(run)) {}
  Next Poll(ui::AppState&, const RpcParams&, json& answer) override {
    if (!m_run->done.load(std::memory_order_acquire))
      return Next::Wait;
    if (!m_run->error.empty())
      throw std::runtime_error(m_run->error);
    answer = std::move(m_run->answer);
    return Next::Answer;
  }

private:
  std::shared_ptr<Run> m_run;
};

} // namespace

// A check_insertion, parked on an `insertion` job: the frame never waits on
// it. Read and refused on the frame (a refused call starts no job).
std::unique_ptr<Parking> ParkInsertionRequest(ui::AppState& state,
                                              const std::string& m,
                                              const RpcParams& p) {
  OffFrameInsertion slot;
  g_offFrameInsertion = &slot;
  try {
    (void)HandleContactRpc(state, state.document.get(), m, p);
  } catch (...) {
    g_offFrameInsertion = nullptr;
    return nullptr; // the handler refuses it again, in its own words
  }
  g_offFrameInsertion = nullptr;
  if (!slot.compute || !p.UnknownKeys().empty())
    return nullptr;
  auto run = std::make_shared<InterferenceWait::Run>();
  auto bg = std::make_unique<ui::BackgroundJob>();
  bg->kind = slot.kind;
  bg->label =
      slot.kind == "insertion" ? "Insertion (" + slot.label + ")" : slot.label;
  bg->cancellable = true;
  bg->fraction.store(0.0);
  ui::BackgroundJob* raw = bg.get();
  // Holds the job before it computes (tests only), so a smoke can watch it
  // run while the instance answers other calls.
  int holdMs = 0;
  if (const char* ms = std::getenv("LOBOLE_TEST_INSERTION_MS"))
    holdMs = std::max(0, std::atoi(ms));
  bg->thread =
      std::thread([run, raw, holdMs, m, compute = std::move(slot.compute)]() {
        ArmOccSignalHandlers();
        if (holdMs > 0)
          std::this_thread::sleep_for(std::chrono::milliseconds(holdMs));
        try {
          run->answer = compute(raw->cancel, raw->fraction);
        } catch (const Standard_Failure& e) {
          run->error = m + " failed: " +
                       (e.GetMessageString() ? e.GetMessageString()
                                             : "OpenCASCADE failure");
        } catch (const std::exception& e) {
          run->error = e.what();
        }
        run->done.store(true, std::memory_order_release);
        raw->done.store(true); // last
      });
  bg->finish = [](ui::AppState&) { return true; };
  ui::StartBackgroundJob(state, std::move(bg));
  return std::make_unique<InterferenceWait>(std::move(run));
}

std::optional<NamedInterference> PrepareNamedInterference(ui::AppState& state,
                                                          const json& params) {
  if (!params.is_object() || !params.contains("a") || !params.contains("b"))
    return std::nullopt;
  for (const auto& [key, value] : params.items())
    if (key != "a" && key != "b" && key != "a_body" && key != "b_body")
      return std::nullopt;
  RpcParams p{params};
  OffFrameInterference slot;
  g_offFrame = &slot;
  try {
    (void)HandleContactRpc(state, state.document.get(), "interference", p);
  } catch (...) {
    g_offFrame = nullptr;
    return std::nullopt; // the frame refuses it again, in its own words
  }
  g_offFrame = nullptr;
  NamedInterference out;
  if (slot.answered)
    out.answered = std::move(slot.answered);
  else if (slot.compute)
    out.compute = std::move(slot.compute);
  else
    return std::nullopt;
  return out;
}

std::unique_ptr<Parking> ParkInspectionRequest(ui::AppState& state,
                                               const std::string& m,
                                               const json& request,
                                               const RpcParams& p) {
  if (m == "check_insertion" || m == "check_assembly_sequence" ||
      m == "check_containment")
    return ParkInsertionRequest(state, m, p);
  if (m == "compare_scan" || m == "set_scan_deviation")
    return ParkScanCompareRequest(state, m, p);
  if (m != "interference")
    return nullptr;
  try {
    // A named pair, asked exactly. The sweep (no pair), a named pair's
    // leaves (bounded like the sweep) and mesh mode answer on the frame:
    // the first two are bounded by their deadline and the last is
    // milliseconds. Asked here, a leaves call would be answered in full by
    // the trial below and then again on the frame. A guarded call is
    // checked where it is dispatched.
    if (!request.is_object() || !request.contains("a") ||
        !request.contains("b") || request.contains("expect_revision") ||
        request.value("mode", json("exact")) != json("exact") ||
        request.value("leaves", json(false)) == json(true))
      return nullptr;
    OffFrameInterference slot;
    g_offFrame = &slot;
    std::optional<json> unused;
    try {
      unused = HandleContactRpc(state, state.document.get(), m, p);
    } catch (...) {
      g_offFrame = nullptr;
      return nullptr; // the handler refuses it again, in its own words
    }
    g_offFrame = nullptr;
    // A key no handler read is refused by the server, before anything is
    // started: a refused call starts no job.
    if (slot.answered && p.UnknownKeys().empty()) {
      auto run = std::make_shared<InterferenceWait::Run>();
      run->answer = std::move(*slot.answered);
      run->done.store(true, std::memory_order_release);
      return std::make_unique<InterferenceWait>(std::move(run));
    }
    if (!slot.compute || !p.UnknownKeys().empty())
      return nullptr;
    auto run = std::make_shared<InterferenceWait::Run>();
    run->compute = std::move(slot.compute);
    // Holds the job before it computes (tests only), so a smoke can watch
    // it run while the instance answers other calls.
    int holdMs = 0;
    if (const char* ms = std::getenv("LOBOLE_TEST_INTERFERENCE_MS"))
      holdMs = std::max(0, std::atoi(ms));
    auto bg = std::make_unique<ui::BackgroundJob>();
    bg->kind = "interference";
    bg->label = "Interference (" + slot.label + ")";
    bg->cancellable = false; // one boolean: nothing to stop it between
    ui::BackgroundJob* raw = bg.get();
    bg->thread = std::thread([run, holdMs, raw]() {
      ArmOccSignalHandlers();
      if (holdMs > 0)
        std::this_thread::sleep_for(std::chrono::milliseconds(holdMs));
      try {
        run->answer = run->compute();
      } catch (const Standard_Failure& e) {
        run->error = std::string("interference check failed: ") +
                     (e.GetMessageString() ? e.GetMessageString()
                                           : "OpenCASCADE failure") +
                     " — run check_geometry on both sides";
      } catch (const std::exception& e) {
        run->error = e.what();
      }
      run->compute = nullptr; // the copies go on the worker, not the frame
      run->done.store(true, std::memory_order_release);
      // Last, for the registry: without it the entry was never reaped, and
      // background_jobs listed every exact interference ever asked as
      // running until the app quit.
      raw->done.store(true);
    });
    bg->finish = [](ui::AppState&) { return true; };
    ui::StartBackgroundJob(state, std::move(bg));
    return std::make_unique<InterferenceWait>(std::move(run));
  } catch (...) {
    g_offFrame = nullptr;
    return nullptr;
  }
}

namespace {
const char* EntryName(bool positive) {
  return positive ? "positive" : "negative";
}
} // namespace

InsertionCall ReadInsertionCall(ui::AppState& state, const json& p,
                                const std::vector<uint64_t>& a,
                                const std::vector<uint64_t>& b) {
  InsertionCall c;
  if (state.assembly == nullptr)
    throw std::runtime_error("check_insertion runs on an assembly: it slides "
                             "one placed occurrence onto another");
  const AssemblyDocument& asmDoc = *state.assembly;
  if (!p.contains("entry") || !p.at("entry").is_string())
    throw std::runtime_error(
        "check_insertion needs `entry`, the side the part goes on from: "
        "positive (from the axis direction's side), negative, or either");
  const std::string entry = p.at("entry").get<std::string>();
  if (entry == "positive")
    c.opt.entry = Measure::InsertionEntry::Positive;
  else if (entry == "negative")
    c.opt.entry = Measure::InsertionEntry::Negative;
  else if (entry == "either")
    c.opt.entry = Measure::InsertionEntry::Either;
  else
    throw std::runtime_error("check_insertion: unknown entry '" + entry +
                             "' (accepted: positive, negative, either)");
  const auto number = [&](const char* key, double lo) -> std::optional<double> {
    if (!p.contains(key))
      return std::nullopt;
    if (!p.at(key).is_number())
      throw std::runtime_error(std::string("check_insertion: ") + key +
                               " is a number, not " + p.at(key).dump());
    const double v = p.at(key).get<double>();
    if (!(v >= lo) || !std::isfinite(v))
      throw std::runtime_error(std::string("check_insertion: ") + key +
                               " is at least " + std::to_string(lo) + ", not " +
                               p.at(key).dump());
    return v;
  };
  if (auto v = number("allowance_mm", 0.0))
    c.opt.allowanceMm = *v;
  if (auto v = number("lead_in_mm", 0.0))
    c.opt.leadInMm = *v;
  for (const auto& [key, lo, out] :
       {std::tuple{"samples", 2, &c.opt.samples},
        std::tuple{"rotations", 1, &c.opt.rotations}}) {
    if (!p.contains(key))
      continue;
    if (!p.at(key).is_number_integer() || p.at(key).get<int64_t>() < lo ||
        p.at(key).get<int64_t>() > 4096)
      throw std::runtime_error(std::string("check_insertion: ") + key +
                               " is a whole number from " + std::to_string(lo) +
                               " to 4096, not " + p.at(key).dump());
    *out = static_cast<int>(p.at(key).get<int64_t>());
  }
  if (p.contains("mate") && p.contains("axis"))
    throw std::runtime_error("check_insertion takes its axis from ONE of "
                             "`mate` and `axis`, not both");
  if (p.contains("axis")) {
    const json& ax = p.at("axis");
    const auto vec = [&](const char* key) {
      if (!ax.is_object() || !ax.contains(key) || !ax.at(key).is_array() ||
          ax.at(key).size() != 3 ||
          !std::all_of(ax.at(key).begin(), ax.at(key).end(),
                       [](const json& e) { return e.is_number(); }))
        throw std::runtime_error(std::string("check_insertion: axis is "
                                             "{origin_mm: [x, y, z], "
                                             "direction: [x, y, z]} in the "
                                             "assembly's frame; `") +
                                 key + "` is missing or not three numbers");
      return glm::dvec3(ax.at(key)[0].get<double>(),
                        ax.at(key)[1].get<double>(),
                        ax.at(key)[2].get<double>());
    };
    for (auto it = ax.begin(); ax.is_object() && it != ax.end(); ++it)
      if (it.key() != "origin_mm" && it.key() != "direction")
        throw std::runtime_error("check_insertion: unknown axis key '" +
                                 it.key() +
                                 "' (accepted: origin_mm, "
                                 "direction)");
    c.point = vec("origin_mm");
    c.dir = vec("direction");
    if (!(glm::length(c.dir) > 1e-9))
      throw std::runtime_error("check_insertion: axis.direction has no "
                               "length");
    c.dir = glm::normalize(c.dir);
    c.axisFrom = "axis";
    return c;
  }
  const Mate* mate = nullptr;
  if (p.contains("mate")) {
    const json& v = p.at("mate");
    if (v.is_number_integer())
      mate = asmDoc.FindMateById(v.get<uint64_t>());
    else if (v.is_string())
      mate = UniqueNamed(
          asmDoc.GetMates(), v.get<std::string>(), "check_insertion: mate",
          [](const Mate& x) -> const std::string& { return x.name; },
          [](const Mate& x) { return x.id; });
    if (mate == nullptr)
      throw std::runtime_error("check_insertion: no mate " + v.dump() +
                               " (a mate id or name, see list_mates)");
  } else {
    // The one mate joining the two, when there is exactly one: a connector
    // on the side or on anything inside it.
    const auto inside = [](const Connector& c,
                           const std::vector<uint64_t>& side) {
      return c.occurrenceId == side.front() &&
             c.innerPath.size() + 1 >= side.size() &&
             std::equal(side.begin() + 1, side.end(), c.innerPath.begin());
    };
    int n = 0;
    for (const Mate& m : asmDoc.GetMates())
      if ((inside(m.a, a) && inside(m.b, b)) ||
          (inside(m.a, b) && inside(m.b, a))) {
        mate = &m;
        n++;
      }
    if (n != 1)
      throw std::runtime_error(
          std::string("check_insertion: ") +
          (n == 0 ? "no mate joins a and b" : "several mates join a and b") +
          ", so name the axis: `mate` (an id or name) or `axis` "
          "{origin_mm, direction}");
  }
  if (mate->type != MateType::Revolute && mate->type != MateType::Cylindrical &&
      mate->type != MateType::Slider && mate->type != MateType::Fastened)
    throw std::runtime_error("check_insertion: mate '" + mate->name +
                             "' has no axis to slide along (accepted: "
                             "revolute, cylindrical, slider, fastened -- "
                             "the axis is its frame's Z)");
  const auto frame =
      ui::ConnectorWorldFrame(state, mate->a, mate->joint.has_value());
  if (!frame)
    throw std::runtime_error("check_insertion: mate '" + mate->name +
                             "' has no frame to read its axis from");
  c.point = glm::dvec3((*frame)[3]);
  c.dir = glm::normalize(glm::dvec3((*frame)[2]));
  c.axisFrom = "mate '" + mate->name + "'";
  return c;
}

namespace {

InsertionAnswer InsertionOf(const Measure::InsertionReport& r,
                            const std::string& axisFrom) {
  const Measure::InsertionTry& b = r.best;
  InsertionAnswer out{};
  for (const Measure::InsertionTry& t : r.tries)
    out.tries.push_back({.entry = EntryName(t.positive),
                         .rotation_deg = t.rotationDeg,
                         .seats = t.seats,
                         .complete = t.complete,
                         .pass = t.pass,
                         .interfering_mm = t.interferingMm,
                         .excess_mm = t.excessMm,
                         .deeper_mm = t.deeperMm});
  out.pass = r.pass;
  out.entry = EntryName(b.positive);
  out.rotation_deg = b.rotationDeg;
  out.travel_mm = b.travelMm;
  out.interfering_mm = b.interferingMm;
  out.press_mm = b.pressMm;
  out.excess_mm = b.excessMm;
  out.lead_in_mm = r.leadInMm;
  out.from_mm = b.fromMm;
  out.deeper_mm = b.deeperMm;
  out.worst_depth_mm = b.worstDepthMm;
  out.worst_volume_mm3 = b.worstVolumeMm3;
  out.step_mm = r.stepMm;
  out.samples = r.samples;
  out.allowance_mm = r.allowanceMm;
  out.axis_point_mm = Xyz(r.axisPoint);
  out.axis_dir = Xyz(r.axisDir);
  out.axis_from = axisFrom;
  out.slice_mm = r.sliceMm;
  out.bands = {.moving = r.bandsMoving, .fixed = r.bandsFixed};
  out.pairs_read = r.pairsRead;
  out.seconds = {.sections = r.sectionsSeconds,
                 .pairs = r.pairsSeconds,
                 .confirm = r.confirmSeconds};
  if (r.confirm.ran) {
    InsertionConfirmRow& c = out.confirm.emplace();
    c.at_mm = r.confirm.atMm;
    c.expected_overlap = r.confirm.expectedOverlap;
    c.expected_gap = r.confirm.expectedGap;
    c.overlaps = r.confirm.overlaps;
    c.volume_mm3 = r.confirm.volumeMm3;
    if (r.confirm.gapMm >= 0.0)
      c.gap_mm.emplace(r.confirm.gapMm);
    c.agrees = r.confirm.agrees;
  }
  return out;
}

} // namespace

json InsertionJson(const Measure::InsertionReport& r,
                   const std::string& axisFrom) {
  return Answer(InsertionOf(r, axisFrom));
}

std::string NoMatterWhy(ui::AppState& state,
                        const std::vector<uint64_t>& chain) {
  if (chain.size() == 1)
    return NoMatterWhy(state, chain.front());
  std::string why;
  const Occurrence* o =
      ui::OccurrenceAtChain(state, *state.assembly, chain, &why);
  if (o == nullptr)
    return why;
  if (!ui::OccurrenceChainBodies(state, chain).empty())
    return {};
  return "'" + o->name + "' (" + ChainText(chain) +
         ") places no visible matter: it or what holds it is hidden, or its "
         "part has no bodies";
}

std::string NoMatterWhy(ui::AppState& state, uint64_t occurrenceId) {
  const Occurrence* o =
      state.assembly ? state.assembly->FindById(occurrenceId) : nullptr;
  const std::string name =
      o ? "'" + o->name + "'" : "occurrence " + std::to_string(occurrenceId);
  if (o && !o->visible)
    return name + " is hidden: a hidden occurrence places no matter";
  size_t leaves = 0, shown = 0, bodies = 0;
  bool framesOnly = true;
  for (const assembly::FlatInstance& inst : ui::FlattenActiveAssembly(state)) {
    if (inst.rootOccurrenceId != occurrenceId || inst.part == nullptr)
      continue;
    leaves++;
    if (!inst.visible)
      continue;
    shown++;
    for (const Body& b : inst.part->GetBodies())
      if (!b.reference)
        bodies++;
    for (const auto& f : inst.part->GetFeatures())
      if (dynamic_cast<const FrameFeature*>(f.get()) == nullptr)
        framesOnly = false;
  }
  if (bodies > 0)
    return {};
  if (leaves == 0)
    return name + " places no part";
  if (shown == 0)
    return name + "'s parts are all hidden: it places no matter";
  return name + " places no matter: its part has no bodies" +
         (framesOnly ? std::string(" -- only frames (a kinematic part, like "
                                   "the planetary's carrier), so nothing "
                                   "slides onto or off it")
                     : std::string(" -- its features build none"));
}

struct SequenceCheck {
  // One occurrence's matter at one pose: copies, each body with its
  // identity across poses and its placement there (the sections' cache
  // moves a body's bands with its placement rather than re-slicing them).
  struct Piece {
    std::vector<Body> bodies;
    std::vector<uint64_t> keys;
    std::vector<glm::dmat4> places;
  };
  struct Step {
    std::vector<uint64_t> occurrences; // empty: a pose
    std::vector<std::string> names;
    std::string name, note;
    int pose = 0;                     // the pose it is checked at: 0 as placed
    std::vector<SequencePosed> posed; // a pose step's values, answered
    std::vector<std::string> moved;   // a pose step: what it moved
    std::vector<size_t> before;       // the placing steps before it
    bool base = false;                // nothing placed before it
    glm::dvec3 point{0.0}, moves{0.0, 0.0, 1.0};
    bool eitherWay = false; // the path's line only: both ways tried
    std::string pathFrom;
    Measure::InsertionOptions opt;
  };
  std::map<std::pair<int, uint64_t>, Piece> pieces; // (pose, occurrence)
  std::vector<Step> steps;
  std::vector<std::string> missing; // occurrences with matter not placed
  double allowanceMm = 0.0;
  // Everything it was read from (remote::SequenceInputKey): the answer is
  // kept under it.
  uint64_t key = 0;
};

namespace {

std::string StepName(size_t i, const std::string& name) {
  return "step " + std::to_string(i + 1) + " ('" + name + "')";
}

// The axis of the moving part's own cylinder that a mate seats: the
// cylinder whose axis passes nearest the mate's frame origin on this side,
// within `tol`. Not the frame's Z, which a fastened mate need not put along
// the part (the engine's wrist pins and pulleys).
std::optional<std::pair<glm::dvec3, glm::dvec3>>
SeatedCylinder(const std::vector<Body>& bodies, const glm::dvec3& o,
               double tol) {
  std::optional<std::pair<glm::dvec3, glm::dvec3>> best;
  double bestD = tol;
  for (const Body& b : bodies)
    for (TopExp_Explorer e(b.shape.GetShape(), TopAbs_FACE); e.More();
         e.Next()) {
      BRepAdaptor_Surface s(TopoDS::Face(e.Current()));
      if (s.GetType() != GeomAbs_Cylinder)
        continue;
      const gp_Ax1 ax = s.Cylinder().Axis();
      const glm::dvec3 l(ax.Location().X(), ax.Location().Y(),
                         ax.Location().Z());
      const glm::dvec3 d(ax.Direction().X(), ax.Direction().Y(),
                         ax.Direction().Z());
      const double dist = glm::length(glm::cross(o - l, d));
      if (dist < bestD - 1e-9) {
        bestD = dist;
        best = std::make_pair(l + glm::dot(o - l, d) * d, d);
      }
    }
  return best;
}

} // namespace

std::shared_ptr<const SequenceCheck> ReadSequenceCheck(ui::AppState& state) {
  if (state.assembly == nullptr)
    throw std::runtime_error("an assembly sequence is checked on an assembly "
                             "tab (set_active_part)");
  const AssemblyDocument& asmDoc = *state.assembly;
  const AssemblySequence& seq = asmDoc.GetSequence();
  if (seq.Empty())
    throw std::runtime_error("this assembly has no sequence to check: state "
                             "one with set_assembly_sequence");
  auto c = std::make_shared<SequenceCheck>();
  c->allowanceMm = seq.allowanceMm;
  c->key = SequenceInputKey(state, asmDoc);
  const assembly::PartResolver parts = ui::PartResolverFor(state);
  const assembly::AssemblyResolver assemblies = ui::AssemblyResolverFor(state);
  // The assembly at the current pose: the document itself until a pose
  // step, then a solved copy.
  std::unique_ptr<AssemblyDocument> posedDoc;
  const AssemblyDocument* cur = &asmDoc;
  int pose = 0;
  std::vector<assembly::FlatInstance> flat = ui::FlattenActiveAssembly(state);
  // A body's identity across poses: its leaf and its index there.
  std::map<std::tuple<uint64_t, std::vector<uint64_t>, size_t>, uint64_t> keyOf;
  const auto pieceAt = [&](uint64_t occ) -> const SequenceCheck::Piece& {
    auto [it, made] = c->pieces.try_emplace({pose, occ});
    if (!made)
      return it->second;
    SequenceCheck::Piece& pc = it->second;
    for (const assembly::FlatInstance& inst : flat) {
      if (!inst.visible || inst.rootOccurrenceId != occ || !inst.part)
        continue;
      const auto& bodies = inst.part->GetBodies();
      for (size_t k = 0; k < bodies.size(); k++) {
        const Body& b = bodies[k];
        if (b.reference)
          continue;
        Body nb = b;
        const auto placed = b.shape.Transformed(inst.world);
        nb.shape = placed.DetachedUnlocated().LocatedLike(placed);
        pc.bodies.push_back(std::move(nb));
        pc.keys.push_back(
            keyOf.try_emplace({occ, inst.innerIds, k}, keyOf.size() + 1)
                .first->second);
        pc.places.push_back(inst.world);
      }
    }
    return pc;
  };
  const auto connectorWorld =
      [&](const Connector& con) -> std::optional<glm::dmat4> {
    const auto local =
        assembly::ConnectorLocalFrame(con, *cur, parts, nullptr, assemblies);
    const Occurrence* o = cur->FindById(con.occurrenceId);
    if (!local || o == nullptr)
      return std::nullopt;
    return ui::OccurrenceMatrix(*o) * *local;
  };
  std::set<uint64_t> placed;
  std::vector<size_t> placing; // the placing steps so far
  for (size_t i = 0; i < seq.steps.size(); i++) {
    const SequenceStep& st = seq.steps[i];
    SequenceCheck::Step s;
    s.note = st.note;
    if (st.IsPose()) {
      // Every value set, the assembly solved there: walked in strides so
      // a linkage stays on the branch it is on, as a motion study does.
      if (!posedDoc)
        posedDoc = std::make_unique<AssemblyDocument>(*cur);
      AssemblyDocument& doc = *posedDoc;
      const std::string at = "step " + std::to_string(i + 1) + " (a pose)";
      struct Leg {
        Mate* mate;
        MateDof dof;
        double from, to;
      };
      std::vector<Leg> legs;
      int strides = 1;
      std::vector<SequencePosed> posed;
      for (const SequencePose& p : st.pose) {
        Mate* m = doc.FindMateById(p.mateId);
        if (m == nullptr)
          throw std::runtime_error(at + ": mate " + std::to_string(p.mateId) +
                                   " is gone from the assembly");
        if (!assembly::MateHasDof(m->type, p.dof))
          throw std::runtime_error(
              at + ": mate '" + m->name + "' has no " +
              (p.dof == MateDof::Rotation ? "rotation" : "offset") +
              " to pose");
        const bool rot = p.dof == MateDof::Rotation;
        const double to = rot ? glm::radians(p.value.value) : p.value.value;
        // A limit set (or a file edited) after the sequence was stated:
        // the check refuses the pose as set_assembly_sequence would
        // (docs/assemblies/README.md#mate-limits), and the film with it.
        if (std::string why = assembly::RangeRefusal(*m, p.dof, to);
            !why.empty())
          throw std::runtime_error(at + ": " + why);
        const double from = assembly::MateDofValue(*m, p.dof);
        // Ten degrees, or two millimetres, a stride.
        strides = std::max(strides, static_cast<int>(std::ceil(
                                        std::abs(to - from) /
                                        (rot ? glm::radians(10.0) : 2.0))));
        legs.push_back({m, p.dof, from, to});
        SequencePosed& set = posed.emplace_back();
        set.mate = m->name;
        (rot ? set.rotation_deg : set.offset_mm) = p.value.value;
      }
      std::map<uint64_t, glm::dmat4> was;
      for (const Occurrence& o : doc.GetOccurrences())
        was[o.id] = ui::OccurrenceMatrix(o);
      assembly::SolveReport rep;
      for (int k = 1; k <= strides; k++) {
        for (const Leg& l : legs)
          assembly::SetMateDof(*l.mate, l.dof,
                               l.from + (l.to - l.from) * k / strides);
        assembly::PropagateRelations(doc, legs[0].mate->id, parts);
        rep = assembly::Solve(doc, parts, assemblies,
                              {legs[0].mate->id, legs[0].dof},
                              /*diagnose=*/false);
      }
      std::string why;
      for (const Mate& m : doc.GetMates())
        if (!m.error.empty() && why.empty())
          why = "mate '" + m.name + "': " + m.error;
      if (rep.erroredMates > 0 || !rep.loopsClosed)
        throw std::runtime_error(
            at + ": the assembly does not solve with mate '" +
            legs[0].mate->name + "' posed" +
            (why.empty() ? std::string{} : " (" + why + ")"));
      for (const Leg& l : legs)
        if (std::abs(assembly::MateDofValue(*l.mate, l.dof) - l.to) > 1e-6)
          throw std::runtime_error(
              at + ": the solve moved mate '" + l.mate->name +
              "' off its pose (a relation or a closed loop drives it): pose "
              "the mate that drives it");
      for (const Occurrence& o : doc.GetOccurrences()) {
        const glm::dmat4 now = ui::OccurrenceMatrix(o);
        double d = 0.0;
        for (int r = 0; r < 4; r++)
          for (int q = 0; q < 4; q++)
            d = std::max(d, std::abs(now[r][q] - was[o.id][r][q]));
        if (d > 1e-9)
          s.moved.push_back(o.name);
      }
      cur = posedDoc.get();
      pose++;
      auto f = assembly::Flatten(doc, parts, assemblies);
      if (!f)
        throw std::runtime_error(
            at + ": the posed assembly cannot be walked: " + f.error());
      flat = std::move(*f);
      s.pose = pose;
      s.posed = std::move(posed);
      s.name = "pose";
      c->steps.push_back(std::move(s));
      continue;
    }
    s.occurrences = st.occurrences;
    s.pose = pose;
    for (uint64_t id : st.occurrences) {
      const Occurrence* o = asmDoc.FindById(id);
      if (o == nullptr)
        throw std::runtime_error("step " + std::to_string(i + 1) +
                                 " places occurrence " + std::to_string(id) +
                                 ", which is gone from the assembly");
      s.names.push_back(o->name);
    }
    for (size_t k = 0; k < s.names.size(); k++)
      s.name += (k ? " + " : "") + s.names[k];
    for (size_t k = 0; k < st.occurrences.size(); k++)
      if (const std::string why = NoMatterWhy(state, st.occurrences[k]);
          !why.empty())
        throw std::runtime_error(StepName(i, s.name) +
                                 " cannot be checked: " + why);
    std::vector<Body> mine;
    for (uint64_t id : st.occurrences)
      for (const Body& b : pieceAt(id).bodies)
        mine.push_back(b);
    for (size_t k : placing)
      for (uint64_t id : c->steps[k].occurrences)
        pieceAt(id);
    s.before = placing;
    s.base = placing.empty();
    const bool group = st.occurrences.size() > 1;
    // The path.
    s.opt.allowanceMm = seq.allowanceMm;
    s.opt.travelMm = st.distanceMm;
    s.opt.turnDeg = st.turnDeg;
    s.opt.screw = st.thread;
    if (group)
      s.opt.rotations = 1; // a group goes in as it is assembled
    if (st.direction) {
      s.moves = glm::normalize(*st.direction);
      s.eitherWay = false;
      s.opt.rotations = 1; // it goes on as it is placed
      if (st.origin) {
        s.point = *st.origin;
      } else {
        glm::dvec3 lo, hi;
        if (!Measure::WorldBounds(mine, glm::dmat4(1.0), lo, hi))
          throw std::runtime_error(StepName(i, s.name) +
                                   " cannot be checked: it has no extent");
        s.point = 0.5 * (lo + hi);
      }
      s.pathFrom = "the step's direction";
    } else if (!s.base) {
      // Each member's seat on something placed before it: the axis of its
      // own cylinder at the mate that seats it. A group's is the one its
      // seated members share.
      struct Seat {
        std::string name, mate;
        glm::dvec3 point, dir;
      };
      std::vector<Seat> seats;
      for (size_t m = 0; m < st.occurrences.size(); m++) {
        const uint64_t id = st.occurrences[m];
        const Mate* mate = nullptr;
        if (st.mateId != 0) {
          const Mate* named = asmDoc.FindMateById(st.mateId);
          if (named == nullptr)
            throw std::runtime_error(StepName(i, s.name) + ": mate " +
                                     std::to_string(st.mateId) +
                                     " is gone from the assembly");
          if (named->a.occurrenceId == id || named->b.occurrenceId == id)
            mate = named;
          else if (group)
            continue;
          else
            throw std::runtime_error(StepName(i, s.name) + ": mate '" +
                                     named->name +
                                     "' does not join it to anything");
        } else {
          int n = 0;
          for (const Mate& mt : cur->GetMates()) {
            const uint64_t other = mt.a.occurrenceId == id   ? mt.b.occurrenceId
                                   : mt.b.occurrenceId == id ? mt.a.occurrenceId
                                                             : 0;
            if (other != 0 && placed.contains(other)) {
              mate = &mt;
              n++;
            }
          }
          if (n == 0 && group)
            continue; // seated on another member, not on what is placed
          if (n != 1)
            throw std::runtime_error(
                StepName(i, s.name) + " cannot be checked: " +
                (group ? "'" + s.names[m] + "': " : std::string{}) +
                (n == 0 ? "no mate joins it to an occurrence placed before it"
                        : "several mates join it to occurrences placed "
                          "before it") +
                ", so give the step its `direction` (or name its `mate`)");
        }
        const Connector& con = mate->a.occurrenceId == id ? mate->a : mate->b;
        const auto frame = connectorWorld(con);
        if (!frame)
          throw std::runtime_error(StepName(i, s.name) + ": mate '" +
                                   mate->name + "' has no frame to read");
        const std::vector<Body>& own = pieceAt(id).bodies;
        glm::dvec3 lo, hi;
        if (!Measure::WorldBounds(own, glm::dmat4(1.0), lo, hi))
          throw std::runtime_error(StepName(i, s.name) +
                                   " cannot be checked: '" + s.names[m] +
                                   "' has no extent");
        const double tol = std::max(0.5, 0.02 * glm::length(hi - lo));
        const auto cyl = SeatedCylinder(own, glm::dvec3((*frame)[3]), tol);
        if (!cyl)
          throw std::runtime_error(
              StepName(i, s.name) + " cannot be checked: no cylinder of " +
              (group ? "'" + s.names[m] + "'" : std::string("its part")) +
              " runs through mate '" + mate->name +
              "''s seat to slide along, so give the step its `direction`");
        seats.push_back({s.names[m], mate->name, cyl->first, cyl->second});
      }
      if (seats.empty())
        throw std::runtime_error(
            StepName(i, s.name) +
            " cannot be checked: no member is mated to an occurrence placed "
            "before it, so give the step its `direction`");
      for (const Seat& x : seats)
        if (glm::length(glm::cross(x.dir, seats[0].dir)) > 1e-6)
          throw std::runtime_error(StepName(i, s.name) +
                                   " cannot be checked: its members have no "
                                   "common seat axis ('" +
                                   seats[0].name + "' along " +
                                   fmt::format("[{:.3f}, {:.3f}, {:.3f}]",
                                               seats[0].dir.x, seats[0].dir.y,
                                               seats[0].dir.z) +
                                   ", '" + x.name + "' along " +
                                   fmt::format("[{:.3f}, {:.3f}, {:.3f}]",
                                               x.dir.x, x.dir.y, x.dir.z) +
                                   "), so give the step its `direction`");
      s.point = seats[0].point;
      s.moves = seats[0].dir;
      s.eitherWay = true;
      s.pathFrom =
          group ? "the axis its members' cylinders share at mate '" +
                      seats[0].mate + "'"
                : "the axis of its cylinder at mate '" + seats[0].mate + "'";
    }
    if (st.origin && !st.direction)
      s.point = *st.origin;
    placing.push_back(c->steps.size());
    c->steps.push_back(std::move(s));
    for (uint64_t id : st.occurrences)
      placed.insert(id);
  }
  for (const Occurrence& o : asmDoc.GetOccurrences())
    if (!placed.contains(o.id) && NoMatterWhy(state, o.id).empty())
      c->missing.push_back(o.name);
  return c;
}

namespace {

// The answers of the last few sequence checks, by their input key
// (docs/assemblies/README.md#a-check-answered-again): check_assembly_sequence,
// the assembly_sequence requirement and Play each run the check, often one
// after another on an assembly nothing has changed in -- the clock's
// generator checks a stage, then states it as a requirement and checks that.
// Written and read on whichever thread runs the check.
struct KeptSequenceAnswers {
  std::mutex mutex;
  inputhash::Store<SequenceAnswer> store{8};
};

KeptSequenceAnswers& KeptAnswers() {
  static KeptSequenceAnswers kept;
  return kept;
}

SequenceAnswer ComputeSequenceCheck(const SequenceCheck& c,
                                    const std::atomic<bool>& cancel,
                                    std::atomic<double>& fraction);

// RunSequenceCheck's answer as its struct: check_assembly_sequence's.
SequenceAnswer SequenceCheckOf(const SequenceCheck& c,
                               const std::atomic<bool>& cancel,
                               std::atomic<double>& fraction) {
  KeptSequenceAnswers& kept = KeptAnswers();
  if (c.key != 0) {
    std::shared_ptr<const SequenceAnswer> hit;
    {
      std::lock_guard lock(kept.mutex);
      hit = kept.store.Find(c.key);
    }
    if (hit) {
      SequenceAnswer r = *hit;
      r.reused = true;
      fraction.store(1.0);
      return r;
    }
  }
  SequenceAnswer r = ComputeSequenceCheck(c, cancel, fraction);
  if (c.key != 0 && !cancel.load()) {
    std::lock_guard lock(kept.mutex);
    kept.store.Put(c.key, std::make_shared<const SequenceAnswer>(r));
  }
  return r;
}

} // namespace

json RunSequenceCheck(const SequenceCheck& c, const std::atomic<bool>& cancel,
                      std::atomic<double>& fraction) {
  return Answer(SequenceCheckOf(c, cancel, fraction));
}

namespace {

SequenceAnswer ComputeSequenceCheck(const SequenceCheck& c,
                                    const std::atomic<bool>& cancel,
                                    std::atomic<double>& fraction) {
  SequenceAnswer out{};
  bool pass = c.missing.empty();
  const auto piece = [&](int pose,
                         uint64_t occ) -> const SequenceCheck::Piece& {
    return c.pieces.at({pose, occ});
  };
  // A placed part's sections, cut once per direction and moved to each
  // later step's path (MeasureSections.h, BandCache).
  Measure::sections::BandCache cache;
  const auto started = std::chrono::steady_clock::now();
  for (size_t i = 0; i < c.steps.size(); i++) {
    if (cancel.load())
      throw std::runtime_error("check_assembly_sequence: cancelled");
    const SequenceCheck::Step& s = c.steps[i];
    SequenceStepRow row{};
    row.step = i + 1;
    if (s.occurrences.empty()) {
      row.pose = s.posed;
      row.moved = s.moved;
      row.pass = true;
      if (!s.note.empty())
        row.note = s.note;
      out.steps.push_back(std::move(row));
      continue;
    }
    if (s.occurrences.size() == 1)
      row.occurrence = s.occurrences[0];
    else
      row.occurrences = s.occurrences;
    row.name = s.name;
    if (s.pose != 0)
      row.at_pose = s.pose;
    if (!s.note.empty())
      row.note = s.note;
    std::vector<std::string>& against = row.against.emplace();
    std::vector<Body> fixed, moving;
    std::vector<std::string> nameOf; // fixed body -> its occurrence
    Measure::InsertionOptions opt = s.opt;
    opt.cache = &cache;
    for (size_t k : s.before) {
      const SequenceCheck::Step& b = c.steps[k];
      for (size_t m = 0; m < b.occurrences.size(); m++) {
        against.push_back(b.names[m]);
        const SequenceCheck::Piece& pc = piece(s.pose, b.occurrences[m]);
        for (size_t x = 0; x < pc.bodies.size(); x++) {
          fixed.push_back(pc.bodies[x]);
          opt.fixedKeys.push_back(pc.keys[x]);
          opt.fixedPlaces.push_back(pc.places[x]);
          nameOf.push_back(b.names[m]);
        }
      }
    }
    if (s.base) {
      row.pass = true;
      row.base = true;
      out.steps.push_back(std::move(row));
      continue;
    }
    for (uint64_t id : s.occurrences) {
      const SequenceCheck::Piece& pc = piece(s.pose, id);
      for (size_t x = 0; x < pc.bodies.size(); x++) {
        moving.push_back(pc.bodies[x]);
        opt.movingKeys.push_back(pc.keys[x]);
        opt.movingPlaces.push_back(pc.places[x]);
      }
    }
    // The axis Insertion slides along points away from the way it moves:
    // `positive` comes from that side.
    opt.entry = s.eitherWay ? Measure::InsertionEntry::Either
                            : Measure::InsertionEntry::Positive;
    std::atomic<double> inner{0.0};
    const auto t0 = std::chrono::steady_clock::now();
    const auto r =
        Measure::Insertion(moving, glm::dmat4(1.0), fixed, glm::dmat4(1.0),
                           s.point, -s.moves, opt, &cancel, &inner);
    row.seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - t0)
            .count();
    SequencePath& path = row.path.emplace();
    path.from = s.pathFrom;
    path.origin_mm = Xyz(s.point);
    path.either_way = s.eitherWay;
    if (!r) {
      row.pass = false;
      row.error = r.error();
      pass = false;
    } else {
      const InsertionAnswer d = InsertionOf(*r, s.pathFrom);
      path.moves = Xyz(r->best.positive ? s.moves : -s.moves);
      row.pass = r->pass;
      row.solids = {.reused = r->solidsReused, .cut = r->solidsCut};
      // What it meets worst on the way: the occurrence to look at.
      if (r->best.worstFixedBody >= 0 &&
          static_cast<size_t>(r->best.worstFixedBody) < nameOf.size())
        row.worst_against = nameOf[static_cast<size_t>(r->best.worstFixedBody)];
      row.rotation_deg = d.rotation_deg;
      row.travel_mm = d.travel_mm;
      row.interfering_mm = d.interfering_mm;
      row.press_mm = d.press_mm;
      row.excess_mm = d.excess_mm;
      row.deeper_mm = d.deeper_mm;
      row.from_mm = d.from_mm;
      row.worst_depth_mm = d.worst_depth_mm;
      row.lead_in_mm = d.lead_in_mm;
      row.confirm = d.confirm;
      row.samples = d.samples;
      row.phases = d.seconds;
      row.bands = d.bands;
      row.pairs_read = d.pairs_read;
      if (!r->threads.empty()) {
        std::vector<SequenceThread>& th = row.threads.emplace();
        for (const Measure::InsertionThread& t : r->threads)
          th.push_back({.moving = t.moving,
                        .fixed = t.fixed,
                        .fits = t.fits,
                        .engaged_mm = t.engagedMm});
      }
      pass = pass && r->pass;
    }
    out.steps.push_back(std::move(row));
    fraction.store(static_cast<double>(i + 1) / c.steps.size());
  }
  out.pass = pass;
  out.allowance_mm = c.allowanceMm;
  out.missing = c.missing;
  out.seconds =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - started)
          .count();
  out.sections = {.reused = cache.stats.reused,
                  .cut = cache.stats.cut,
                  .evicted = cache.stats.evicted};
  return out;
}

} // namespace

namespace {

ContainmentAnswer ContainmentOf(const Measure::ContainmentReport& r) {
  ContainmentAnswer out{};
  out.inside = r.inside;
  out.protrusion_mm = r.protrusionMm;
  out.outside_volume_mm3 = r.outsideVolumeMm3;
  out.points = r.points;
  if (!r.inside)
    out.worst_at_mm = Xyz(r.worstAt);
  if (r.mesh) {
    out.mode = "mesh";
    out.tolerance_mm = r.toleranceMm;
  }
  return out;
}

SealAnswer SealOf(const Measure::SealReport& r) {
  SealAnswer out{};
  for (const Measure::SealRing& g : r.rings)
    out.rings.push_back({.least_width_mm = g.leastWidthMm,
                         .at_deg = g.atDeg,
                         .least_interference_mm = g.leastInterferenceMm,
                         .radius_mm = g.radiusMm,
                         .centre_mm = Xyz(g.centre)});
  for (const Measure::SealArc& a : r.open)
    out.open.push_back({.from_deg = a.fromDeg, .to_deg = a.toDeg});
  out.sealed = !r.rings.empty();
  out.least_width_mm = r.rings.empty() ? 0.0 : r.rings[0].leastWidthMm;
  out.axis_point_mm = Xyz(r.axisPoint);
  out.axis_dir = Xyz(r.axisDir);
  out.axis_from = r.axisFrom;
  out.samples = r.samples;
  out.touch_tol_mm = r.touchTolMm;
  out.contact_area_mm2 = r.contactAreaMm2;
  out.overlap_volume_mm3 = r.overlapVolumeMm3;
  if (r.roundButOpen)
    out.note = "contact all the way round, but no path round comes back "
               "to where it started: a helix (a thread) is not a seal";
  return out;
}

// check_insertion's parameters other than its sides, in the form the
// shared reader (ReadInsertionCall, which the requirement uses too) reads.
json InsertionQuery(const RpcParams& p, const std::string& entry) {
  json q = {{"entry", entry}};
  for (const char* key :
       {"mate", "axis", "allowance_mm", "samples", "rotations", "lead_in_mm"})
    if (p.contains(key))
      q[key] = p.at(key);
  return q;
}

} // namespace

json ContainmentJson(const Measure::ContainmentReport& r) {
  return Answer(ContainmentOf(r));
}

json SealJson(const Measure::SealReport& r) { return Answer(SealOf(r)); }

namespace {

glm::dvec3 SightVec3(const json& v, const std::string& what) {
  if (!v.is_array() || v.size() != 3)
    throw std::runtime_error(what + " must be [x, y, z]");
  glm::dvec3 out{0.0};
  for (int i = 0; i < 3; i++) {
    if (!v[i].is_number())
      throw std::runtime_error(what + "[" + std::to_string(i) +
                               "] must be a number");
    out[i] = v[i].get<double>();
    if (!std::isfinite(out[i]))
      throw std::runtime_error(what + "[" + std::to_string(i) +
                               "] must be finite");
  }
  return out;
}

void SightCheckAllowedKeys(const json& obj,
                           std::initializer_list<const char*> allowed,
                           const std::string& what) {
  for (auto it = obj.begin(); it != obj.end(); ++it) {
    bool ok = false;
    for (const char* k : allowed)
      if (it.key() == k) {
        ok = true;
        break;
      }
    if (!ok)
      throw std::runtime_error(what + ": unknown key '" + it.key() + "'");
  }
}

std::vector<uint64_t> ResolveSightOccurrence(ui::AppState& state,
                                             const AssemblyDocument& asmDoc,
                                             const json& v,
                                             const std::string& what) {
  if (v.is_number_integer()) {
    const int64_t id = v.get<int64_t>();
    if (id < 0)
      throw std::runtime_error(what + ": occurrence id " + v.dump() +
                               " must be non-negative");
    const auto r =
        sight::Scene::ResolveOccurrenceId(asmDoc, static_cast<uint64_t>(id));
    if (!r)
      throw std::runtime_error(what + ": " + r.error());
    return *r;
  }
  if (v.is_string()) {
    const auto r = sight::Scene::ResolveOccurrence(
        asmDoc, ui::PartResolverFor(state), ui::AssemblyResolverFor(state),
        v.get<std::string>());
    if (!r)
      throw std::runtime_error(what + ": " + r.error());
    return *r;
  }
  throw std::runtime_error(
      what + " must be an occurrence id, name, or path (\"Unit/Part\")");
}

void ParseBodyFilterList(const json& bodiesVal,
                         std::vector<std::string>& bodyNames,
                         std::vector<size_t>& bodyIndices,
                         const std::string& what) {
  if (!bodiesVal.is_array() || bodiesVal.empty())
    throw std::runtime_error(what + ": bodies must be a non-empty list");
  for (size_t i = 0; i < bodiesVal.size(); i++) {
    const json& b = bodiesVal[i];
    if (b.is_string()) {
      bodyNames.push_back(b.get<std::string>());
    } else if (b.is_number_integer()) {
      const int64_t idx = b.get<int64_t>();
      if (idx < 0)
        throw std::runtime_error(what + ": negative body index " +
                                 std::to_string(idx));
      bodyIndices.push_back(static_cast<size_t>(idx));
    } else {
      throw std::runtime_error(what + ": bodies[" + std::to_string(i) +
                               "] must be a body name or integer index");
    }
  }
}

sight::ClipPlane ParseClipPlane(const json& v, const std::string& what);

// `clips`, when given, takes a target's `clip` (one plane or a list: the
// matter on the kept side of every one blocks) into the map by item;
// without it a `clip` key is refused as unknown. An item named twice where
// either names a clip is refused: which of its matter blocks would be
// ambiguous.
std::vector<size_t> ResolveSightTargets(
    ui::AppState& state, const AssemblyDocument& asmDoc,
    const sight::Scene& scene, const json& listVal, bool allowEmpty,
    bool requireMatter, const std::string& what,
    std::map<size_t, std::vector<sight::ClipPlane>>* clips = nullptr) {
  if (!listVal.is_array())
    throw std::runtime_error(what + " must be a list");
  if (!allowEmpty && listVal.empty())
    throw std::runtime_error(what + " must not be empty");
  std::vector<size_t> items;
  const auto parts = ui::PartResolverFor(state);
  const auto asms = ui::AssemblyResolverFor(state);
  (void)parts;
  (void)asms;
  for (size_t i = 0; i < listVal.size(); i++) {
    const json& entry = listVal[i];
    const std::string label = what + "[" + std::to_string(i) + "]";
    std::vector<uint64_t> chain;
    std::vector<std::string> bodyNames;
    std::vector<size_t> bodyIndices;
    bool hasBodyFilter = false;
    std::string dispLabel;
    std::vector<sight::ClipPlane> entryClips;
    if (entry.is_object()) {
      if (clips != nullptr)
        SightCheckAllowedKeys(entry, {"occurrence", "bodies", "clip"}, label);
      else
        SightCheckAllowedKeys(entry, {"occurrence", "bodies"}, label);
      if (clips != nullptr && entry.contains("clip")) {
        const json& cl = entry.at("clip");
        if (cl.is_object()) {
          entryClips.push_back(ParseClipPlane(cl, label + ".clip"));
        } else if (cl.is_array() && !cl.empty()) {
          for (size_t k = 0; k < cl.size(); k++)
            entryClips.push_back(ParseClipPlane(
                cl[k], label + ".clip[" + std::to_string(k) + "]"));
        } else {
          throw std::runtime_error(
              label +
              ".clip is {origin_mm, normal} or a non-empty list of them");
        }
      }
      if (!entry.contains("occurrence"))
        throw std::runtime_error(label + " requires 'occurrence'");
      chain =
          ResolveSightOccurrence(state, asmDoc, entry.at("occurrence"), label);
      dispLabel = entry.at("occurrence").is_string()
                      ? entry.at("occurrence").get<std::string>()
                      : ChainText(chain);
      if (entry.contains("bodies")) {
        hasBodyFilter = true;
        ParseBodyFilterList(entry.at("bodies"), bodyNames, bodyIndices, label);
      }
    } else {
      chain = ResolveSightOccurrence(state, asmDoc, entry, label);
      dispLabel =
          entry.is_string() ? entry.get<std::string>() : ChainText(chain);
    }

    if (requireMatter) {
      const auto r =
          scene.ResolveItems(chain, bodyNames, bodyIndices, hasBodyFilter,
                             hasBodyFilter, dispLabel);
      if (!r)
        throw std::runtime_error(what + ": " + r.error());
      for (size_t idx : *r) {
        const bool seen =
            std::find(items.begin(), items.end(), idx) != items.end();
        if (clips != nullptr &&
            ((seen && (!entryClips.empty() || clips->contains(idx)))))
          throw std::runtime_error(
              label + ": names a body another target already names, and one "
                      "of them carries a `clip`; name each clipped body once");
        if (!seen)
          items.push_back(idx);
        if (!entryClips.empty())
          (*clips)[idx] = entryClips;
      }
    } else {
      // `ignore`: allow hidden/empty occurrences as long as the occurrence
      // exists, and validate body filter if any visible leaf matches.
      const auto r = scene.ResolveItems(chain, bodyNames, bodyIndices,
                                        hasBodyFilter, true, dispLabel);
      if (r) {
        for (size_t idx : *r)
          if (std::find(items.begin(), items.end(), idx) == items.end())
            items.push_back(idx);
      } else if (hasBodyFilter) {
        // Check if visible leaves exist and the body name was bad.
        for (const sight::Scene::Item& it : scene.Items()) {
          if (it.idChain.size() >= chain.size() &&
              std::equal(chain.begin(), chain.end(), it.idChain.begin()))
            throw std::runtime_error(what + ": " + r.error());
        }
      }
    }
  }
  return items;
}

sight::ClipPlane ParseClipPlane(const json& v, const std::string& what) {
  if (!v.is_object())
    throw std::runtime_error(what + " must be {origin_mm, normal}");
  SightCheckAllowedKeys(v, {"origin_mm", "normal"}, what);
  if (!v.contains("origin_mm") || !v.contains("normal"))
    throw std::runtime_error(what + " requires origin_mm and normal");
  sight::ClipPlane cp;
  cp.origin = SightVec3(v.at("origin_mm"), what + ".origin_mm");
  const glm::dvec3 n = SightVec3(v.at("normal"), what + ".normal");
  const double len = glm::length(n);
  if (len <= 1e-12)
    throw std::runtime_error(what + ".normal must be non-zero");
  cp.normal = n / len;
  return cp;
}

std::vector<sight::ResolvedRegion>
ParseSightRegions(ui::AppState& state, const AssemblyDocument& asmDoc,
                  const sight::Scene& scene, const json& val,
                  const std::string& what) {
  std::vector<const json*> entries;
  if (val.is_object()) {
    entries.push_back(&val);
  } else if (val.is_array()) {
    if (val.empty())
      throw std::runtime_error(what + " region list must not be empty");
    for (size_t i = 0; i < val.size(); i++) {
      if (!val[i].is_object())
        throw std::runtime_error(what + "[" + std::to_string(i) +
                                 "] must be a region object");
      entries.push_back(&val[i]);
    }
  } else {
    throw std::runtime_error(what + " must be a region object or list of them");
  }

  std::vector<sight::ResolvedRegion> out;
  out.reserve(entries.size());
  for (size_t i = 0; i < entries.size(); i++) {
    const json& obj = *entries[i];
    const std::string label =
        entries.size() == 1 ? what : what + "[" + std::to_string(i) + "]";
    SightCheckAllowedKeys(
        obj, {"points_mm", "occurrence", "bodies", "faces", "clip"}, label);

    const bool hasPts = obj.contains("points_mm");
    const bool hasOcc = obj.contains("occurrence");
    if (hasPts == hasOcc)
      throw std::runtime_error(
          label + " must specify either 'points_mm' or 'occurrence'");

    sight::ResolvedRegion reg;
    if (obj.contains("clip"))
      reg.clip = ParseClipPlane(obj.at("clip"), label + ".clip");

    if (hasPts) {
      if (obj.contains("bodies") || obj.contains("faces"))
        throw std::runtime_error(
            label + ": 'bodies'/'faces' cannot be combined with 'points_mm'");
      const json& pts = obj.at("points_mm");
      if (!pts.is_array() || pts.empty())
        throw std::runtime_error(label +
                                 ".points_mm must be a non-empty list of "
                                 "[x, y, z]");
      reg.isPoints = true;
      reg.label = label;
      reg.points.reserve(pts.size());
      for (size_t k = 0; k < pts.size(); k++)
        reg.points.push_back(
            SightVec3(pts[k], label + ".points_mm[" + std::to_string(k) + "]"));
      out.push_back(std::move(reg));
      continue;
    }

    const std::vector<uint64_t> chain =
        ResolveSightOccurrence(state, asmDoc, obj.at("occurrence"), label);
    const std::string occLabel = obj.at("occurrence").is_string()
                                     ? obj.at("occurrence").get<std::string>()
                                     : ChainText(chain);
    reg.label = occLabel;

    if (obj.contains("bodies") && obj.contains("faces"))
      throw std::runtime_error(label +
                               ": specify 'bodies' or 'faces', not both");

    if (obj.contains("faces")) {
      const json& fArr = obj.at("faces");
      if (!fArr.is_array() || fArr.empty())
        throw std::runtime_error(label + ".faces must be a non-empty list");
      std::vector<ElementRef> refs;
      refs.reserve(fArr.size());
      for (size_t k = 0; k < fArr.size(); k++) {
        const json& fj = fArr[k];
        const std::string flabel = label + ".faces[" + std::to_string(k) + "]";
        if (!fj.is_object())
          throw std::runtime_error(flabel + " must be {feature_id, element}");
        SightCheckAllowedKeys(fj, {"feature_id", "element"}, flabel);
        if (!fj.contains("feature_id") || !fj.contains("element"))
          throw std::runtime_error(flabel +
                                   " requires 'feature_id' and 'element'");
        if (!fj.at("feature_id").is_number_integer() ||
            fj.at("feature_id").get<int64_t>() <= 0)
          throw std::runtime_error(flabel +
                                   ".feature_id must be a positive integer");
        if (!fj.at("element").is_string() ||
            fj.at("element").get<std::string>().empty())
          throw std::runtime_error(flabel +
                                   ".element must be a non-empty string");
        refs.push_back({fj.at("feature_id").get<uint64_t>(),
                        fj.at("element").get<std::string>()});
      }
      auto lf = scene.ResolveFaces(chain, refs, occLabel);
      if (!lf)
        throw std::runtime_error(label + ": " + lf.error());
      reg.leaves = std::move(*lf);
      out.push_back(std::move(reg));
      continue;
    }

    std::vector<std::string> bodyNames;
    std::vector<size_t> bodyIndices;
    const bool hasBodyFilter = obj.contains("bodies");
    if (hasBodyFilter)
      ParseBodyFilterList(obj.at("bodies"), bodyNames, bodyIndices, label);
    const auto resolved = scene.ResolveItems(chain, bodyNames, bodyIndices,
                                             hasBodyFilter, true, occLabel);
    if (!resolved)
      throw std::runtime_error(label + ": " + resolved.error());
    for (const size_t idx : *resolved)
      reg.leaves.push_back({idx, {}, false});
    out.push_back(std::move(reg));
  }
  return out;
}

sight::Scene BuildSightScene(ui::AppState& state,
                             const AssemblyDocument& asmDoc) {
  auto scene = sight::Scene::Build(asmDoc, ui::PartResolverFor(state),
                                   ui::AssemblyResolverFor(state));
  if (!scene)
    throw std::runtime_error("assembly cannot be walked: " + scene.error());
  return std::move(*scene);
}

std::vector<RayCrossing> RayCrossingsOf(const sight::RayResult& r) {
  std::vector<RayCrossing> out;
  out.reserve(r.hits.size());
  for (const sight::RayCrossing& c : r.hits)
    out.push_back(
        {c.occurrence, c.body, c.element, Xyz(c.point), c.distanceMm});
  return out;
}

RayCastAnswer RunRayCast(ui::AppState& state, const RpcParams& p) {
  const sight::Scene scene = BuildSightScene(state, *state.assembly);

  const bool hasRays = p.contains("rays");
  const bool hasOrigins = p.contains("origins_mm");
  const bool hasDirections = p.contains("directions");
  const bool hasSingle =
      p.contains("origin_mm") || p.contains("direction") || p.contains("to_mm");

  if (hasRays && (hasSingle || hasOrigins || hasDirections))
    throw std::runtime_error(
        "ray_cast: 'rays' cannot be combined with 'origin_mm' or 'origins_mm'");
  if ((hasOrigins || hasDirections) && hasSingle)
    throw std::runtime_error(
        "ray_cast: 'origins_mm'/'directions' cannot be combined with "
        "'origin_mm'/'direction'/'to_mm'");
  if (hasOrigins != hasDirections)
    throw std::runtime_error(
        "ray_cast: 'origins_mm' and 'directions' must be given together");
  if (!hasRays && !hasOrigins && !hasSingle)
    throw std::runtime_error(
        "ray_cast: specify {origin_mm, direction | to_mm}, 'rays', or "
        "{origins_mm, directions}");

  double defaultMaxMm = 0.0;
  if (p.contains("max_mm")) {
    defaultMaxMm = p.at("max_mm").get<double>();
    if (!std::isfinite(defaultMaxMm) || defaultMaxMm <= 0.0)
      throw std::runtime_error("ray_cast: max_mm must be positive");
  }
  const bool defaultAll = p.value("all", false);
  std::vector<size_t> defaultIgnore;
  if (p.contains("ignore"))
    defaultIgnore =
        ResolveSightTargets(state, *state.assembly, scene, p.at("ignore"), true,
                            false, "ray_cast ignore");

  const auto parseSingleRay = [&](const json& obj, const std::string& label,
                                  double fallbackMax, bool fallbackAll,
                                  const std::vector<size_t>& fallbackIgnore) {
    if (!obj.is_object())
      throw std::runtime_error(label + " must be an object");
    SightCheckAllowedKeys(
        obj, {"origin_mm", "direction", "to_mm", "max_mm", "all", "ignore"},
        label);
    if (!obj.contains("origin_mm"))
      throw std::runtime_error(label + " requires 'origin_mm'");
    const bool hasDir = obj.contains("direction");
    const bool hasTo = obj.contains("to_mm");
    if (hasDir && hasTo)
      throw std::runtime_error(label +
                               ": specify 'direction' or 'to_mm', not both");
    if (!hasDir && !hasTo)
      throw std::runtime_error(label + " requires 'direction' or 'to_mm'");

    sight::RayQuery q;
    q.origin = SightVec3(obj.at("origin_mm"), label + ".origin_mm");
    q.maxDistanceMm = fallbackMax;
    if (obj.contains("max_mm")) {
      if (!obj.at("max_mm").is_number())
        throw std::runtime_error(label + ".max_mm must be a number");
      q.maxDistanceMm = obj.at("max_mm").get<double>();
      if (!std::isfinite(q.maxDistanceMm) || q.maxDistanceMm <= 0.0)
        throw std::runtime_error(label + ".max_mm must be positive");
    }
    if (hasDir) {
      const glm::dvec3 d = SightVec3(obj.at("direction"), label + ".direction");
      const double len = glm::length(d);
      if (len <= 1e-12)
        throw std::runtime_error(label + ".direction must be non-zero");
      q.direction = d / len;
    } else {
      const glm::dvec3 to = SightVec3(obj.at("to_mm"), label + ".to_mm");
      const glm::dvec3 delta = to - q.origin;
      const double len = glm::length(delta);
      if (len <= 1e-12)
        throw std::runtime_error(label + ": 'to_mm' equals 'origin_mm'");
      q.direction = delta / len;
      if (!obj.contains("max_mm") && fallbackMax <= 0.0)
        q.maxDistanceMm = len;
    }
    q.all = obj.contains("all") ? [&] {
      if (!obj.at("all").is_boolean())
        throw std::runtime_error(label + ".all must be a boolean");
      return obj.at("all").get<bool>();
    }()
                                : fallbackAll;
    q.ignoreItems = fallbackIgnore;
    if (obj.contains("ignore")) {
      for (size_t idx :
           ResolveSightTargets(state, *state.assembly, scene, obj.at("ignore"),
                               true, false, label + ".ignore"))
        if (std::find(q.ignoreItems.begin(), q.ignoreItems.end(), idx) ==
            q.ignoreItems.end())
          q.ignoreItems.push_back(idx);
    }
    return q;
  };

  if (hasSingle) {
    if (!p.contains("origin_mm"))
      throw std::runtime_error("ray_cast requires 'origin_mm'");
    const bool hasDir = p.contains("direction");
    const bool hasTo = p.contains("to_mm");
    if (hasDir && hasTo)
      throw std::runtime_error(
          "ray_cast: specify 'direction' or 'to_mm', not both");
    if (!hasDir && !hasTo)
      throw std::runtime_error("ray_cast requires 'direction' or 'to_mm'");
    sight::RayQuery q;
    q.origin = SightVec3(p.at("origin_mm"), "ray_cast.origin_mm");
    q.maxDistanceMm = defaultMaxMm;
    if (hasDir) {
      const glm::dvec3 d = SightVec3(p.at("direction"), "ray_cast.direction");
      const double len = glm::length(d);
      if (len <= 1e-12)
        throw std::runtime_error("ray_cast.direction must be non-zero");
      q.direction = d / len;
    } else {
      const glm::dvec3 to = SightVec3(p.at("to_mm"), "ray_cast.to_mm");
      const glm::dvec3 delta = to - q.origin;
      const double len = glm::length(delta);
      if (len <= 1e-12)
        throw std::runtime_error("ray_cast: 'to_mm' equals 'origin_mm'");
      q.direction = delta / len;
      if (defaultMaxMm <= 0.0)
        q.maxDistanceMm = len;
    }
    q.all = defaultAll;
    q.ignoreItems = std::move(defaultIgnore);

    const sight::RayResult res = scene.CastRay(q);
    RayCastAnswer out{};
    out.hit = res.hit;
    if (res.hit && !res.hits.empty()) {
      out.occurrence = res.hits[0].occurrence;
      out.body = res.hits[0].body;
      out.element = res.hits[0].element;
      out.point_mm = Xyz(res.hits[0].point);
      out.distance_mm = res.hits[0].distanceMm;
    }
    if (q.all)
      out.hits = RayCrossingsOf(res);
    return out;
  }

  std::vector<sight::RayQuery> queries;
  std::vector<bool> wantAll;
  if (hasRays) {
    const json& arr = p.at("rays");
    if (!arr.is_array() || arr.empty())
      throw std::runtime_error("ray_cast: 'rays' must be a non-empty list");
    queries.reserve(arr.size());
    wantAll.reserve(arr.size());
    for (size_t i = 0; i < arr.size(); i++) {
      auto q = parseSingleRay(arr[i], "rays[" + std::to_string(i) + "]",
                              defaultMaxMm, defaultAll, defaultIgnore);
      wantAll.push_back(q.all);
      queries.push_back(std::move(q));
    }
  } else {
    const json& originsJson = p.at("origins_mm");
    if (!originsJson.is_array() || originsJson.empty())
      throw std::runtime_error(
          "ray_cast: 'origins_mm' must be a non-empty list of [x, y, z]");
    std::vector<glm::dvec3> origins;
    origins.reserve(originsJson.size());
    for (size_t i = 0; i < originsJson.size(); i++)
      origins.push_back(
          SightVec3(originsJson[i], "origins_mm[" + std::to_string(i) + "]"));

    const json& dirsJson = p.at("directions");
    SightCheckAllowedKeys(dirsJson, {"sphere"}, "ray_cast.directions");
    if (!dirsJson.contains("sphere") ||
        !dirsJson.at("sphere").is_number_integer())
      throw std::runtime_error(
          "ray_cast.directions requires integer 'sphere' count");
    const int64_t sphereN = dirsJson.at("sphere").get<int64_t>();
    if (sphereN <= 0)
      throw std::runtime_error("ray_cast.directions.sphere must be at least 1");
    const std::vector<glm::dvec3> dirs =
        sight::Scene::SphereDirections(static_cast<size_t>(sphereN));

    queries.reserve(origins.size() * dirs.size());
    wantAll.assign(origins.size() * dirs.size(), defaultAll);
    for (const glm::dvec3& o : origins) {
      for (const glm::dvec3& d : dirs) {
        sight::RayQuery q;
        q.origin = o;
        q.direction = d;
        q.maxDistanceMm = defaultMaxMm;
        q.all = defaultAll;
        q.ignoreItems = defaultIgnore;
        queries.push_back(std::move(q));
      }
    }
  }

  const std::vector<sight::RayResult> results = scene.CastRays(queries);
  RayCastAnswer out{};
  auto& rows = out.rays.emplace();
  rows.reserve(results.size());
  for (size_t i = 0; i < results.size(); i++) {
    const sight::RayResult& r = results[i];
    RayCastRow row{};
    row.origin_mm = Xyz(r.origin);
    row.direction = Xyz(r.direction);
    row.hit = r.hit;
    if (r.hit && !r.hits.empty()) {
      row.occurrence = r.hits[0].occurrence;
      row.body = r.hits[0].body;
      row.element = r.hits[0].element;
      row.point_mm = Xyz(r.hits[0].point);
      row.distance_mm = r.hits[0].distanceMm;
    }
    if (wantAll[i])
      row.hits = RayCrossingsOf(r);
    rows.push_back(std::move(row));
  }
  return out;
}

std::vector<SightBlocker>
SightBlockersOf(const std::vector<sight::SightBlocker>& in) {
  std::vector<SightBlocker> out;
  out.reserve(in.size());
  for (const sight::SightBlocker& b : in)
    out.push_back({b.occurrence, b.body, b.lines});
  return out;
}

} // namespace

struct PreparedLineOfSight {
  sight::Scene scene;
  sight::SightQuery query;
};

namespace {

// Everything `line_of_sight` reads of the AppState, done: every reference
// resolved and every region sampled, before the first cast.
template <class Params>
PreparedLineOfSight PrepareLineOfSightWith(ui::AppState& state,
                                           const AssemblyDocument& asmDoc,
                                           const Params& p) {
  const std::string expectStr = p.at("expect").template get<std::string>();
  sight::SightExpect expect;
  if (expectStr == "clear") {
    expect = sight::SightExpect::Clear;
  } else if (expectStr == "blocked") {
    expect = sight::SightExpect::Blocked;
  } else {
    throw std::runtime_error("line_of_sight: unknown expect '" + expectStr +
                             "' (accepted: clear, blocked)");
  }

  if (expect == sight::SightExpect::Clear && p.contains("by"))
    throw std::runtime_error(
        "line_of_sight: 'by' is only accepted when expect is 'blocked'");
  if (expect == sight::SightExpect::Blocked &&
      (!p.contains("by") || p.at("by").empty()))
    throw std::runtime_error(
        "line_of_sight: expect 'blocked' requires non-empty 'by'");

  double spacingMm = 0.0;
  if (p.contains("spacing_mm")) {
    spacingMm = p.at("spacing_mm").template get<double>();
    if (!std::isfinite(spacingMm) || spacingMm <= 0.0)
      throw std::runtime_error("line_of_sight: spacing_mm must be positive");
  }

  PreparedLineOfSight prepared{BuildSightScene(state, asmDoc), {}};
  const sight::Scene& scene = prepared.scene;
  sight::SightQuery& query = prepared.query;

  query.expect = expect;
  if (p.contains("ignore"))
    query.ignoreItems =
        ResolveSightTargets(state, asmDoc, scene, p.at("ignore"), true, false,
                            "line_of_sight ignore");
  if (p.contains("by"))
    query.byItems =
        ResolveSightTargets(state, asmDoc, scene, p.at("by"), false, true,
                            "line_of_sight by", &query.byClips);

  // Parse and resolve `to` before `from` or any cast.
  const std::vector<sight::ResolvedRegion> toRegs =
      ParseSightRegions(state, asmDoc, scene, p.at("to"), "to");
  auto toSpacing = scene.SampleRegions(toRegs, spacingMm, query.toSamples);
  if (!toSpacing)
    throw std::runtime_error("line_of_sight: " + toSpacing.error());
  for (const auto& s : query.toSamples)
    if (s.hasNormal)
      query.toIsGeometry = true;

  // Parse and resolve `from` (either {groups: [...]} or regions).
  const json& fromVal = p.at("from");
  double fromSpacing = 0.0;
  if (fromVal.is_object() && fromVal.contains("groups")) {
    SightCheckAllowedKeys(fromVal, {"groups"}, "from");
    const json& groups = fromVal.at("groups");
    if (!groups.is_array() || groups.empty())
      throw std::runtime_error(
          "line_of_sight: from.groups must be a non-empty list");
    query.hasGroups = true;
    query.fromGroups.reserve(groups.size());
    for (size_t gi = 0; gi < groups.size(); gi++) {
      const json& g = groups[gi];
      const std::string glabel = "from.groups[" + std::to_string(gi) + "]";
      if (!g.is_object())
        throw std::runtime_error(glabel + " must be an object");
      SightCheckAllowedKeys(g, {"name", "points_mm", "ignore"}, glabel);
      if (!g.contains("points_mm"))
        throw std::runtime_error(glabel + " requires 'points_mm'");
      const json& pts = g.at("points_mm");
      if (!pts.is_array() || pts.empty())
        throw std::runtime_error(glabel +
                                 ".points_mm must be a non-empty list of "
                                 "[x, y, z]");
      sight::SightGroupInput sg;
      if (g.contains("name")) {
        if (!g.at("name").is_string())
          throw std::runtime_error(glabel + ".name must be a string");
        sg.name = g.at("name").get<std::string>();
      }
      sg.points.reserve(pts.size());
      for (size_t k = 0; k < pts.size(); k++)
        sg.points.push_back(SightVec3(pts[k], glabel + ".points_mm[" +
                                                  std::to_string(k) + "]"));
      if (g.contains("ignore"))
        sg.ignoreItems =
            ResolveSightTargets(state, asmDoc, scene, g.at("ignore"), true,
                                false, glabel + ".ignore");
      query.fromGroups.push_back(std::move(sg));
    }
  } else {
    const std::vector<sight::ResolvedRegion> fromRegs =
        ParseSightRegions(state, asmDoc, scene, fromVal, "from");
    auto fs = scene.SampleRegions(fromRegs, spacingMm, query.fromSamples);
    if (!fs)
      throw std::runtime_error("line_of_sight: " + fs.error());
    fromSpacing = *fs;
  }

  query.spacingMm = spacingMm > 0.0
                        ? spacingMm
                        : (*toSpacing > 0.0 ? *toSpacing : fromSpacing);

  double maxDefl = scene.MaxDeflection();
  for (const auto& s : query.toSamples)
    maxDefl = std::max(maxDefl, s.deflection);
  for (const auto& s : query.fromSamples)
    maxDefl = std::max(maxDefl, s.deflection);
  query.deflectionMm = maxDefl;

  return prepared;
}

// The answer of a prepared query. Touches no AppState: any thread.
LineOfSightAnswer EvaluatePrepared(const PreparedLineOfSight& prepared) {
  const sight::SightQuery& query = prepared.query;
  if (const char* ms = std::getenv("LOBOLE_TEST_SIGHT_EVAL_MS")) {
    // Holds each evaluation (tests only), so a smoke can watch a motion
    // study's worst sample being found off the frame.
    const int hold = std::max(0, std::atoi(ms));
    if (hold > 0)
      std::this_thread::sleep_for(std::chrono::milliseconds(hold));
  }
  const auto r = prepared.scene.EvaluateLineOfSight(query);
  if (!r)
    throw std::runtime_error("line_of_sight: " + r.error());

  LineOfSightAnswer out{};
  out.pass = (r->failing == 0);
  out.lines = r->lines;
  out.failing = r->failing;
  out.refined = r->refined;
  out.spacing_mm = r->spacingMm;
  out.samples = {r->fromSamples, r->toSamples};
  out.deflection_mm = r->deflectionMm;
  out.sampled = r->sampled;
  if (query.hasGroups) {
    auto& gs = out.groups.emplace();
    gs.reserve(r->groups.size());
    for (const sight::SightGroupSummary& g : r->groups)
      gs.push_back(
          {g.index, g.name, g.holds, g.fraction, SightBlockersOf(g.blockedBy)});
  } else {
    auto& ps = out.points.emplace();
    ps.reserve(r->points.size());
    for (const sight::SightPointSummary& pt : r->points)
      ps.push_back({Xyz(pt.point), pt.holds, pt.fraction,
                    SightBlockersOf(pt.blockedBy)});
  }
  out.blocked_by = SightBlockersOf(r->blockedBy);
  out.worst.reserve(r->worst.size());
  for (const sight::SightLineRecord& lr : r->worst) {
    SightLine sl{};
    sl.from_mm = Xyz(lr.from);
    sl.to_mm = Xyz(lr.to);
    sl.blocked = lr.blocked;
    sl.occurrence = lr.occurrence;
    sl.body = lr.body;
    if (lr.hit)
      sl.hit_mm = Xyz(*lr.hit);
    out.worst.push_back(std::move(sl));
  }
  return out;
}

// The failing lines and blockers of an answer onto the viewport overlay.
void SetSightOverlay(ui::AppState& state, const AssemblyDocument& asmDoc,
                     const LineOfSightAnswer& out) {
  state.sightOverlay = {};
  if (state.activePart >= 0 &&
      static_cast<size_t>(state.activePart) < state.parts.size())
    state.sightOverlay.assemblyId = state.parts[state.activePart].id;
  state.sightOverlay.lines.reserve(out.worst.size());
  for (const SightLine& sl : out.worst) {
    ui::AppState::SightOverlayState::Line ol;
    ol.from = glm::vec3(sl.from_mm[0], sl.from_mm[1], sl.from_mm[2]);
    ol.to = glm::vec3(sl.to_mm[0], sl.to_mm[1], sl.to_mm[2]);
    ol.blocked = sl.blocked;
    if (sl.hit_mm)
      ol.hit = glm::vec3((*sl.hit_mm)[0], (*sl.hit_mm)[1], (*sl.hit_mm)[2]);
    state.sightOverlay.lines.push_back(std::move(ol));
  }
  const auto addBlocker = [&](const std::string& occPath) {
    if (occPath.empty())
      return;
    const auto chain = sight::Scene::ResolveOccurrence(
        asmDoc, ui::PartResolverFor(state), ui::AssemblyResolverFor(state),
        occPath);
    if (!chain)
      return;
    if (std::find(state.sightOverlay.blockerChains.begin(),
                  state.sightOverlay.blockerChains.end(),
                  *chain) == state.sightOverlay.blockerChains.end())
      state.sightOverlay.blockerChains.push_back(*chain);
  };
  for (const SightBlocker& b : out.blocked_by)
    addBlocker(b.occurrence);
  for (const SightLine& sl : out.worst)
    if (sl.occurrence)
      addBlocker(*sl.occurrence);
  state.sightOverlay.stamp = ui::SightOverlayStamp(state);
}

template <class Params>
LineOfSightAnswer RunLineOfSightWith(ui::AppState& state,
                                     const AssemblyDocument& asmDoc,
                                     const Params& p, bool updateOverlay) {
  const LineOfSightAnswer out =
      EvaluatePrepared(PrepareLineOfSightWith(state, asmDoc, p));
  if (updateOverlay)
    SetSightOverlay(state, asmDoc, out);
  return out;
}

LineOfSightAnswer RunLineOfSight(ui::AppState& state, const RpcParams& p) {
  return RunLineOfSightWith(state, *state.assembly, p, true);
}

} // namespace

// Contact between bodies and occurrences: interference, contact_report and
// contact_status, check_insertion, check_assembly_sequence, check_seal and
// check_containment. `docIn` is null on an assembly/drawing tab.
std::optional<json> HandleContactRpc(ui::AppState& state, Document* docIn,
                                     const std::string& m, const RpcParams& p) {
  Document* doc = docIn;
  if (m == "check_insertion") {
    // rpc-params: a, b, mate, axis, entry, allowance_mm, samples, rotations
    // rpc-params: lead_in_mm
    if (state.assembly == nullptr || doc != nullptr)
      throw std::runtime_error("check_insertion runs on an assembly tab: it "
                               "slides one placed occurrence onto another");
    const std::vector<uint64_t> a = CheckSide(state, p, "a", "check_insertion"),
                                b = CheckSide(state, p, "b", "check_insertion");
    RefuseSameSide(a, b);
    // The row's own vocabulary for entry, read here as the shared reader
    // (ReadInsertionCall, which the requirement uses too) reads it.
    const std::string entry = p.at("entry").get<std::string>();
    if (entry != "positive" && entry != "negative" && entry != "either")
      throw std::runtime_error("check_insertion: unknown entry '" + entry +
                               "' (accepted: positive, negative, either)");
    const InsertionCall call =
        ReadInsertionCall(state, InsertionQuery(p, entry), a, b);
    for (const std::vector<uint64_t>& side : {a, b})
      if (const std::string why = NoMatterWhy(state, side); !why.empty())
        throw std::runtime_error("check_insertion: " + why);
    // Copies, so a job can read them while the frame goes on editing.
    const auto copies = [&](const std::vector<uint64_t>& side) {
      std::vector<Body> out;
      for (const Body& body : ui::OccurrenceChainBodies(state, side)) {
        Body nb = body;
        nb.shape = body.shape.DetachedUnlocated().LocatedLike(body.shape);
        out.push_back(std::move(nb));
      }
      return out;
    };
    auto compute = [A = copies(a), B = copies(b),
                    call](const std::atomic<bool>& cancel,
                          std::atomic<double>& fraction) {
      const auto r =
          Measure::Insertion(A, glm::dmat4(1.0), B, glm::dmat4(1.0), call.point,
                             call.dir, call.opt, &cancel, &fraction);
      if (cancel.load())
        throw std::runtime_error("check_insertion: cancelled");
      if (!r)
        throw std::runtime_error("check_insertion: " + r.error());
      return InsertionOf(*r, call.axisFrom);
    };
    if (g_offFrameInsertion != nullptr) {
      const auto nameOf = [&](const std::vector<uint64_t>& side) {
        const Occurrence* o =
            ui::OccurrenceAtChain(state, *state.assembly, side);
        return o ? o->name : ChainText(side);
      };
      g_offFrameInsertion->label = nameOf(a) + " onto " + nameOf(b);
      g_offFrameInsertion->compute =
          [compute = std::move(compute)](const std::atomic<bool>& cancel,
                                         std::atomic<double>& fraction) {
            return Answer(compute(cancel, fraction));
          };
      // The parked request answers instead: this one is never sent.
      return remote::Answer(InsertionAnswer{});
    }
    std::atomic<bool> never{false};
    std::atomic<double> fraction{0.0};
    const InsertionAnswer out = compute(never, fraction);
    return remote::Answer(out);
  }
  if (m == "check_assembly_sequence") {
    // rpc-params:
    if (state.assembly == nullptr || doc != nullptr)
      throw std::runtime_error("check_assembly_sequence runs on an assembly "
                               "tab (set_active_part)");
    auto check = ReadSequenceCheck(state);
    if (g_offFrameInsertion != nullptr) {
      g_offFrameInsertion->kind = "assembly_sequence";
      g_offFrameInsertion->label = "Assembly sequence (" +
                                   std::to_string(check->steps.size()) +
                                   " steps)";
      g_offFrameInsertion->compute = [check](const std::atomic<bool>& cancel,
                                             std::atomic<double>& fraction) {
        return RunSequenceCheck(*check, cancel, fraction);
      };
      // The parked request answers instead: this one is never sent.
      return remote::Answer(SequenceAnswer{});
    }
    std::atomic<bool> never{false};
    std::atomic<double> fraction{0.0};
    const SequenceAnswer out = SequenceCheckOf(*check, never, fraction);
    return remote::Answer(out);
  }
  if (m == "check_seal") {
    // rpc-params: a, b
    if (state.assembly == nullptr || doc != nullptr)
      throw std::runtime_error("check_seal runs on an assembly tab: a seal "
                               "is between two placed occurrences");
    const std::vector<uint64_t> a = CheckSide(state, p, "a", "check_seal"),
                                b = CheckSide(state, p, "b", "check_seal");
    RefuseSameSide(a, b);
    const std::vector<Body> A = ui::OccurrenceChainBodies(state, a),
                            B = ui::OccurrenceChainBodies(state, b);
    const auto r = Measure::Seal(A, glm::dmat4(1.0), B, glm::dmat4(1.0));
    if (!r)
      throw std::runtime_error("check_seal: " + r.error());
    return remote::Answer(SealOf(*r));
  }
  if (m == "check_containment") {
    // rpc-params: a, b
    if (state.assembly == nullptr || doc != nullptr)
      throw std::runtime_error("check_containment runs on an assembly tab: "
                               "it is between two placed occurrences");
    const std::vector<uint64_t> a = CheckSide(state, p, "a",
                                              "check_containment"),
                                b = CheckSide(state, p, "b",
                                              "check_containment");
    RefuseSameSide(a, b);
    // Parked (ParkInspectionRequest): a cancellable `containment` job on
    // deep copies of both sides, the request answered when it lands -- a
    // curved part out of a volume of many faces takes seconds to minutes.
    if (g_offFrameInsertion != nullptr) {
      const auto copies = [&](const std::vector<uint64_t>& side) {
        std::vector<Body> out;
        for (const Body& body : ui::OccurrenceChainVolume(state, side)) {
          Body nb = body;
          if (!body.IsMesh())
            nb.shape = body.shape.DetachedUnlocated().LocatedLike(body.shape);
          out.push_back(std::move(nb));
        }
        return out;
      };
      const auto nameOf = [&](const std::vector<uint64_t>& side) {
        const Occurrence* o =
            ui::OccurrenceAtChain(state, *state.assembly, side);
        return o ? o->name : ChainText(side);
      };
      g_offFrameInsertion->kind = "containment";
      g_offFrameInsertion->label =
          "Containment (" + nameOf(a) + " in " + nameOf(b) + ")";
      g_offFrameInsertion->compute =
          [A = copies(a), B = copies(b)](const std::atomic<bool>& cancel,
                                         std::atomic<double>& fraction) {
            const auto r = Measure::Containment(A, B, &cancel, &fraction);
            if (cancel.load())
              throw std::runtime_error("check_containment: cancelled");
            if (!r)
              throw std::runtime_error("check_containment: " + r.error());
            return Answer(ContainmentOf(*r));
          };
      // The parked request answers instead: this one is never sent.
      return remote::Answer(ContainmentAnswer{});
    }
    const auto r = Measure::Containment(ui::OccurrenceChainVolume(state, a),
                                        ui::OccurrenceChainVolume(state, b));
    if (!r)
      throw std::runtime_error("check_containment: " + r.error());
    return remote::Answer(ContainmentOf(*r));
  }
  if (m == "ray_cast") {
    // rpc-params: origin_mm, direction, to_mm, max_mm, all, ignore, rays
    // rpc-params: origins_mm, directions
    if (state.assembly == nullptr || doc != nullptr)
      throw std::runtime_error("ray_cast runs on an assembly tab: it casts "
                               "against placed occurrences");
    return remote::Answer(RunRayCast(state, p));
  }
  if (m == "line_of_sight") {
    // rpc-params: from, to, expect, by, ignore, spacing_mm
    if (state.assembly == nullptr || doc != nullptr)
      throw std::runtime_error("line_of_sight runs on an assembly tab: it "
                               "checks visibility between placed occurrences");
    return remote::Answer(RunLineOfSight(state, p));
  }
  if (m == "interference") {
    // Clash detection (inspection I4). Part tab: two bodies interfere when
    // their intersection has volume — params: {a: index, b: index}. Active
    // ASSEMBLY tab: a/b are occurrence ids (numbers) or names (strings); each
    // occurrence's part bodies are placed by its solved occurrence transform
    // and the same check runs in world space. Headless-safe (pure geometry).
    if (doc == nullptr && state.assembly) {
      // A resolved side of the question: which occurrence, and its geometry
      // already placed in world space.
      struct Target {
        const Occurrence* occ = nullptr;
        std::vector<Body> bodies;
        std::string label;
      };
      // An occurrence that places no matter is its reference envelopes (a
      // swept volume), when a side names it, as the requirements read it
      // (docs/assemblies/README.md#reading-an-envelope).
      const auto subtreeOf = [&](uint64_t rootId) {
        return ui::OccurrenceChainVolume(state, {rootId});
      };
      // One vocabulary with run_motion_study and contact_report: every pair
      // names its sides `a_name`/`b_name`, and carries `a_id`/`b_id` when
      // both are occurrences of THIS assembly (a path into a sub-assembly
      // names an inner occurrence, whose id means nothing up here). `a`/`b`
      // keep the label they always held.
      const auto nameSides = [&](auto& j, const Target& ta, const Target& tb) {
        j.a_name = ta.label;
        j.b_name = tb.label;
        const auto top = [&](const Target& t) {
          return t.occ != nullptr &&
                 state.assembly->FindById(t.occ->id) == t.occ;
        };
        if (top(ta) && top(tb)) {
          j.a_id = ta.occ->id;
          j.b_id = tb.occ->id;
        }
      };
      auto targetOf = [&](const json& v) -> Target {
        Target t;
        if (v.is_number()) {
          t.occ = state.assembly->FindById(v.get<uint64_t>());
          if (t.occ == nullptr)
            throw std::runtime_error("occurrence id " + v.dump() +
                                     " not found (see list_occurrences)");
          t.label = t.occ->name;
          t.bodies = subtreeOf(t.occ->id);
          return t;
        }
        const std::string name = v.get<std::string>();
        if (const Occurrence* o = UniqueNamed(
                state.assembly->GetOccurrences(), name, "interference",
                [](const Occurrence& x) -> const std::string& {
                  return x.name;
                },
                [](const Occurrence& x) { return x.id; })) {
          t.occ = o;
          t.label = o->name;
          t.bodies = subtreeOf(o->id); // a unit is its whole subtree
          return t;
        }
        // A5: a PATH into a sub-assembly ("Gangway/Board 19", or the id
        // chain "2/17"). Read-only, and the only way to ask a question that
        // spans the boundary — the board lives in the sub-assembly's
        // document and the hinge at the top, so no tab holds both.
        if (name.find('/') != std::string::npos) {
          auto hit = assembly::ResolvePath(*state.assembly, name,
                                           ui::PartResolverFor(state),
                                           ui::AssemblyResolverFor(state));
          if (!hit)
            throw std::runtime_error(hit.error());
          t.occ = hit->occ;
          t.label = name;
          // Its own geometry, as every requirement places a chain: the
          // flattened tree's leaves under it, at their SOLVED placements
          // (ui::OccurrenceChainBodies). Never re-derived from the id alone
          // (ids are unique per document, so an inner id collides with a
          // top-level one), and never by flattening the sub-assembly's own
          // document from here: that read a flexible placement's insides at
          // the transforms its document stores rather than the poses the
          // placement keeps, so the unit "1/4" read clear of a block its
          // crank "1/4/2" clashed with
          // (docs/inspect/README.md#clashes-contact-and-floating-parts).
          std::vector<uint64_t> chain;
          for (size_t at = 0;;) {
            const size_t slash = hit->path.find('/', at);
            chain.push_back(std::stoull(hit->path.substr(
                at,
                slash == std::string::npos ? std::string::npos : slash - at)));
            if (slash == std::string::npos)
              break;
            at = slash + 1;
          }
          t.bodies = ui::OccurrenceChainVolume(state, chain);
          return t;
        }
        throw std::runtime_error(
            "occurrence '" + name +
            "' not found (see list_occurrences; a part inside a "
            "sub-assembly is addressed by path, e.g. \"Gangway/Board 19\")");
      };
      // mode: "exact" (the default — a real boolean, and a volume) or "mesh"
      // (G3: triangles and an AABB tree; a yes/no, never a distance). A sweep
      // asks the same question over and over; a verdict asks it once.
      //
      // Called `mode` and not `method` on purpose: the python client takes
      // the RPC name as its own `method` argument, so a parameter of that
      // name can only be reached through request() — `help` and `describe`
      // are already stuck there and it is not a club to grow.
      const std::string mode = p.value("mode", std::string("exact"));
      if (mode != "exact" && mode != "mesh")
        throw std::runtime_error("interference mode '" + mode +
                                 "' is not one of: exact, mesh");
      // Each exact clash's separating translation too
      // (docs/inspect/README.md#how-far-it-has-to-move): tens of booleans a
      // clash, so asked for.
      const bool separate = p.value("separate", false);
      // One body of a side's part (docs/inspect/README.md#one-body-of-a-part)
      // narrows a named pair; the sweep and a named pair's leaves pair
      // whole parts.
      const bool oneBody = p.contains("a_body") || p.contains("b_body");
      if (oneBody && !(p.contains("a") && p.contains("b")))
        throw std::runtime_error(
            "interference a_body/b_body narrow a named pair {a, b} to one "
            "body of a side's part; the sweep (no pair) pairs whole "
            "occurrences");
      if (oneBody && p.value("leaves", false))
        throw std::runtime_error(
            "interference a_body/b_body narrow a side to one body of its "
            "part; leaves: true resolves a side to its parts -- leave one "
            "of them out");
      // Written from every worker of the parallel sweep below, so it cannot
      // be a plain double: the pairs run on all cores and each wants to
      // widen the same maximum. A CAS loop, because atomic<double> has no
      // fetch_max.
      std::atomic<double> meshDeflection{0.0};
      const auto widenDeflection = [&meshDeflection](double d) {
        double seen = meshDeflection.load(std::memory_order_relaxed);
        while (d > seen && !meshDeflection.compare_exchange_weak(
                               seen, d, std::memory_order_relaxed))
          ;
      };
      // A pair is a clash when any body pair overlaps, touching when the
      // rest only meet on the surface (collide::Mesh::Classify: a face
      // seated on a face, no triangle piercing another), the answer exact mode
      // gives the same pair (docs/inspect/README.md#touching-is-not-a-clash).
      const auto pairMesh = [&](const Target& ta, const Target& tb,
                                bool* touching = nullptr,
                                double* deflection = nullptr) {
        bool touch = false;
        for (const Body& a : ta.bodies) {
          if (!a.IsMesh() && !a.shape.IsValid())
            continue;
          for (const Body& b : tb.bodies) {
            if (!b.IsMesh() && !b.shape.IsValid())
              continue;
            // A mesh body by its own triangles (collide::MeshOf).
            const collide::Result r =
                a.IsMesh() || b.IsMesh()
                    ? collide::Overlap(SideOf(a), glm::dmat4(1.0), SideOf(b),
                                       glm::dmat4(1.0))
                    : collide::Overlap(a.shape, glm::dmat4(1.0), b.shape,
                                       glm::dmat4(1.0));
            widenDeflection(r.deflection);
            if (deflection)
              *deflection = std::max(*deflection, r.deflection);
            if (r.intersects)
              return true;
            touch = touch || r.touching;
          }
        }
        if (touching)
          *touching = touch;
        return false;
      };
      // The sweep's exact check: the overlap's volume AND where it is. The
      // same boolean InterferenceVolume runs, which weighs the intersection
      // it already built; the separation pass is not asked for.
      const auto pairContact = [&](const Target& ta, const Target& tb) {
        if (ta.bodies.empty() || tb.bodies.empty())
          throw std::runtime_error(
              "'" + (ta.bodies.empty() ? ta.label : tb.label) +
              "' resolves to no geometry (missing, hidden or empty)");
        if (const auto c = Measure::ContactBetween(
                ta.bodies, glm::dmat4(1.0), tb.bodies, glm::dmat4(1.0),
                /*wantDistance=*/false,
                /*wantDepth=*/true, separate))
          return *c;
        // ContactBetween gives up on the set when one body pair's boolean
        // does not finish; InterferenceVolume skips that pair and weighs the
        // rest, which is the answer this sweep has always given. The site
        // is then not known, and is left out rather than guessed.
        const auto v = Measure::InterferenceVolume(ta.bodies, glm::dmat4(1.0),
                                                   tb.bodies, glm::dmat4(1.0));
        if (!v)
          throw std::runtime_error(
              "interference check failed — an OpenCASCADE boolean/extrema "
              "threw, usually on an invalid or empty body; run "
              "check_geometry on both sides");
        Measure::SetContact volumeOnly;
        volumeOnly.volume = *v;
        volumeOnly.distanceKnown = false;
        return volumeOnly;
      };
      // A mesh check's leaf clashes checked exactly as well, on the
      // workers: what a caller did with one named exact call a pair. Puts
      // each pair's answer under its `exact`.
      const auto confirmLeaves =
          [separate](
              const std::vector<std::pair<const std::vector<Body>*,
                                          const std::vector<Body>*>>& sides,
              std::vector<InterferenceLeaf>& leafClashes, double touchTol,
              double deadline) {
            // Every mesh the pass reads is built here, on one thread: a mesh
            // written onto a shape a worker's boolean reads is the race
            // core/Parallel.h describes (RunContactSweep does the same).
            {
              std::vector<const CADShape*> shapes;
              for (const auto& [a, b] : sides)
                for (const std::vector<Body>* side : {a, b})
                  for (const Body& body : *side)
                    if (body.shape.IsValid())
                      shapes.push_back(&body.shape);
              collide::WarmAll(shapes);
            }
            SweepPlan exact;
            for (size_t k = 0; k < sides.size(); ++k) {
              exact.exact.emplace_back(k, k);
              exact.gap.push_back(0.0);
            }
            std::map<std::string, size_t> states;
            using Checked = std::variant<InterferenceExact, InterferenceError>;
            RunSweep(
                exact, deadline,
                [&](size_t k, size_t) -> Checked {
                  // The named pair's answer, on the shared shapes: every
                  // query boolean is non-destructive.
                  try {
                    return ExactPairAnswer(*sides[k].first, *sides[k].second,
                                           touchTol, false, separate);
                  } catch (const Standard_Failure& e) {
                    return InterferenceError{
                        std::string("interference check failed: ") +
                        (e.GetMessageString() ? e.GetMessageString()
                                              : "OpenCASCADE failure")};
                  } catch (const std::exception& e) {
                    return InterferenceError{e.what()};
                  }
                },
                [&](size_t k, size_t, const Checked& answer) {
                  const auto* ok = std::get_if<InterferenceExact>(&answer);
                  states[ok != nullptr ? ok->state : std::string("error")]++;
                  leafClashes[k].exact = answer;
                },
                nullptr, nullptr, /*booleans=*/true);
            InterferenceConfirm c;
            c.pairs = sides.size();
            c.checked = exact.exact.size();
            c.states = states;
            c.elapsed_s = exact.elapsed;
            if (exact.overBudget != 0)
              c.unchecked = exact.overBudget; // past deadline_s
            return c;
          };
      const auto meshNamed = [&](const Target& ta, const Target& tb) {
        // The same yes/no the sweep gives, for ONE named pair, the
        // deflection it was decided to, and -- apart -- the meshes'
        // distance, good to `tolerance_mm` (both deflections): what a
        // mesh-mode clearance requirement reads.
        bool touching = false;
        double deflection = 0.0;
        const bool hit = pairMesh(ta, tb, &touching, &deflection);
        InterferenceAnswer out{};
        out.clash = hit;
        out.state = hit ? "clash" : touching ? "touching" : "clear";
        out.mode = mode;
        out.deflection_mm = deflection;
        out.a = ta.label;
        out.b = tb.label;
        if (!hit) {
          double least = std::numeric_limits<double>::infinity();
          double tol = 0.0;
          bool known = false;
          for (const Body& a : ta.bodies)
            for (const Body& b : tb.bodies) {
              if ((!a.IsMesh() && !a.shape.IsValid()) ||
                  (!b.IsMesh() && !b.shape.IsValid()))
                continue;
              const collide::Gap g =
                  a.IsMesh() || b.IsMesh()
                      ? collide::MeshBodyDistance(SideOf(a), glm::dmat4(1.0),
                                                  SideOf(b), glm::dmat4(1.0))
                      : collide::Distance(a.shape, glm::dmat4(1.0), b.shape,
                                          glm::dmat4(1.0), least);
              if (!g.known)
                continue;
              known = true;
              if (g.distance < least) {
                least = g.distance;
                tol = g.tolerance;
              }
            }
          if (known && std::isfinite(least)) {
            out.distance_mm = least;
            out.tolerance_mm = tol;
          }
        }
        out.relieves = kMeshRelievesNothing;
        nameSides(out, ta, tb);
        return out;
      };
      if (p.contains("pairs")) {
        // rpc-params: pairs
        // Named pairs, many in one call
        // (docs/inspect/README.md#many-named-pairs): each side placed once
        // however many pairs name it, the pairs checked on the sweep's
        // workers. Every pair is read and resolved before the first check.
        for (const char* other : {"a", "b", "a_body", "b_body", "leaves",
                                  "confirm", "max_pairs", "deadline_s"})
          if (p.contains(other))
            throw std::runtime_error(
                std::string("interference pairs: ") + other +
                " does not go with a list of pairs, which takes mode, "
                "touch_tol and separate");
        const json& list = p.at("pairs");
        if (!list.is_array() || list.empty())
          throw std::runtime_error("interference pairs is a non-empty list of "
                                   "{a, b}, each an occurrence id, name or "
                                   "path");
        const double touchTol = p.value("touch_tol", 1e-3);
        std::map<std::string, Target> sides;
        std::vector<std::pair<const Target*, const Target*>> named;
        for (size_t k = 0; k < list.size(); ++k) {
          const std::string at =
              "interference pairs[" + std::to_string(k) + "]: ";
          const json& q = list[k];
          if (!q.is_object() || q.size() != 2 || !q.contains("a") ||
              !q.contains("b"))
            throw std::runtime_error(at +
                                     "is {a, b}, each an occurrence id, "
                                     "name or path, not " +
                                     q.dump());
          const auto side = [&](const char* key) {
            const json& v = q.at(key);
            if (!v.is_number_unsigned() && !v.is_string())
              throw std::runtime_error(at + key +
                                       " is an occurrence id, name "
                                       "or path, not " +
                                       v.dump());
            auto it = sides.find(v.dump());
            if (it == sides.end()) {
              try {
                it = sides.emplace(v.dump(), targetOf(v)).first;
              } catch (const std::exception& e) {
                throw std::runtime_error(at + e.what());
              }
            }
            if (it->second.bodies.empty())
              throw std::runtime_error(
                  at + "'" + it->second.label +
                  "' resolves to no geometry (missing, hidden or empty)");
            return &it->second;
          };
          const Target *ta = side("a"), *tb = side("b");
          if (ta->occ == tb->occ)
            throw std::runtime_error(at + "pick two different occurrences");
          named.emplace_back(ta, tb);
        }
        // A pair with a mesh body is read off its shapes' own triangles, to a
        // deflection from their boxes, which a triangulated shape's is not to
        // the bit: on copies without one, as the pair named alone is.
        std::map<size_t, std::pair<std::vector<Body>, std::vector<Body>>>
            copies;
        if (mode == "exact")
          for (size_t k = 0; k < named.size(); ++k) {
            const auto& [ta, tb] = named[k];
            const auto isMesh = [](const Body& x) { return x.IsMesh(); };
            if (std::ranges::none_of(ta->bodies, isMesh) &&
                std::ranges::none_of(tb->bodies, isMesh))
              continue;
            auto& [ca, cb] = copies[k];
            for (const Body& x : ta->bodies)
              ca.push_back(ContactBody(x, x.shape, true));
            for (const Body& x : tb->bodies)
              cb.push_back(ContactBody(x, x.shape, true));
          }
        // Every mesh a worker reads is built here first (core/Parallel.h).
        std::vector<const CADShape*> shapes;
        for (const auto& [key, t] : sides)
          for (const Body& body : t.bodies)
            if (!body.IsMesh() && body.shape.IsValid())
              shapes.push_back(&body.shape);
        collide::WarmAll(shapes);
        SweepPlan plan;
        for (size_t k = 0; k < named.size(); ++k) {
          plan.exact.emplace_back(k, k);
          plan.gap.push_back(0.0);
        }
        struct Checked {
          InterferenceAnswer answer{};
          std::string error;
        };
        InterferenceAnswer out{};
        out.mode = mode;
        out.answers.emplace(named.size());
        std::string failed;
        RunSweep(
            plan, 0.0,
            [&](size_t k, size_t) {
              const auto& [ta, tb] = named[k];
              Checked c;
              try {
                if (mode == "mesh") {
                  c.answer = meshNamed(*ta, *tb);
                } else {
                  c.answer.mode = mode;
                  c.answer.a = ta->label;
                  c.answer.b = tb->label;
                  nameSides(c.answer, *ta, *tb);
                  const auto own = copies.find(k);
                  const bool copied = own != copies.end();
                  c.answer = WithExact(
                      std::move(c.answer),
                      ExactPairAnswer(copied ? own->second.first : ta->bodies,
                                      copied ? own->second.second : tb->bodies,
                                      touchTol, copied, separate));
                }
              } catch (const Standard_Failure& e) {
                c.error = std::string("interference check failed: ") +
                          (e.GetMessageString() ? e.GetMessageString()
                                                : "OpenCASCADE failure");
              } catch (const std::exception& e) {
                c.error = e.what();
              }
              return c;
            },
            [&](size_t k, size_t, const Checked& c) {
              if (!c.error.empty() && failed.empty())
                failed =
                    "interference pairs[" + std::to_string(k) + "]: " + c.error;
              out.clash = out.clash || c.answer.clash;
              (*out.answers)[k] = c.answer;
            },
            nullptr, nullptr, /*booleans=*/mode != "mesh");
        if (!failed.empty())
          throw std::runtime_error(failed);
        return remote::Answer(out);
      }
      if (!p.contains("a") && !p.contains("b")) {
        // No pair named: sweep every visible, unsuppressed pair — the
        // whole-assembly clash check a design review actually wants. Only
        // pairs whose boxes OVERLAP can clash, and only clashing pairs are
        // reported: this used to run a boolean for all 31,878 pairs of a
        // 253-occurrence arm and return every one of them.
        //
        // Every level of the tree: the top-level occurrences pair with each
        // other (a sub-assembly as one unit, its whole subtree), and inside
        // each placed sub-assembly its own occurrences pair with each other,
        // labelled by path ("TSAC box/TSAC open/Lid"). So every two leaves
        // are paired once, at the level where their branches part, and the
        // pairs are each level's, not every leaf against every leaf. A lid
        // overlapping a wall inside a sub-assembly was invisible here.
        std::vector<Target> occs;
        std::vector<size_t> groupOf; // the assembly level a unit pairs in
        // The leaves under each unit (each a unit of its own, the deepest
        // of its chain), and what a named `interference` call takes for one:
        // a top-level occurrence's id, or the id chain into a sub-assembly.
        std::vector<std::vector<size_t>> leavesOf;
        std::vector<std::variant<uint64_t, std::string>> refOf;
        {
          // A unit by its id chain from the top, and a level by its
          // parent's chain (the top: empty).
          std::map<std::vector<uint64_t>, size_t> unitAt, levelAt;
          for (const assembly::FlatInstance& inst :
               ui::FlattenActiveAssembly(state)) {
            if (!inst.visible || inst.part == nullptr)
              continue;
            std::vector<Body> placed;
            for (const Body& b : inst.part->GetBodies()) {
              if (b.reference)
                continue; // a derived ghost is not the occurrence's matter
              placed.push_back(PlacedBody(b, inst.world));
            }
            if (placed.empty())
              continue;
            std::vector<uint64_t> chain{inst.rootOccurrenceId};
            chain.insert(chain.end(), inst.innerIds.begin(),
                         inst.innerIds.end());
            std::vector<std::string> names;
            for (const assembly::FlatInstance::Level& l : inst.levels)
              names.push_back(l.name);
            names.push_back(inst.name);
            std::string label;
            for (size_t d = 0; d < chain.size(); ++d) {
              label += (d ? "/" : "") + (d < names.size() ? names[d] : "?");
              const std::vector<uint64_t> unit(chain.begin(),
                                               chain.begin() + d + 1);
              auto [it, fresh] = unitAt.try_emplace(unit, occs.size());
              if (fresh) {
                const std::vector<uint64_t> level(chain.begin(),
                                                  chain.begin() + d);
                const size_t g =
                    levelAt.try_emplace(level, levelAt.size()).first->second;
                Target t;
                // Only a top-level unit is an occurrence of THIS assembly
                // (nameSides gives its id); an inner one is its path.
                t.occ = d == 0 ? state.assembly->FindById(chain[0]) : nullptr;
                t.label = d == 0 && t.occ ? t.occ->name : label;
                occs.push_back(std::move(t));
                groupOf.push_back(g);
                leavesOf.emplace_back();
                std::string ids;
                for (size_t k = 0; k <= d; ++k)
                  ids += (k ? "/" : "") + std::to_string(chain[k]);
                refOf.push_back(
                    d == 0 ? std::variant<uint64_t, std::string>(chain[0])
                           : std::variant<uint64_t, std::string>(ids));
              }
              std::vector<Body>& into = occs[it->second].bodies;
              into.insert(into.end(), placed.begin(), placed.end());
            }
            const size_t leaf = unitAt.at(chain);
            for (size_t d = 0; d < chain.size(); ++d)
              leavesOf[unitAt.at(std::vector<uint64_t>(chain.begin(),
                                                       chain.begin() + d + 1))]
                  .push_back(leaf);
          }
        }
        std::vector<glm::dvec3> mins(occs.size()), maxs(occs.size());
        std::vector<size_t> keep;
        std::vector<char> bounded(occs.size(), 0);
        for (size_t i = 0; i < occs.size(); ++i)
          if (Measure::WorldBounds(occs[i].bodies, glm::dmat4(1.0), mins[i],
                                   maxs[i])) {
            keep.push_back(i);
            bounded[i] = 1;
          }
        const bool resolveLeaves = p.value("leaves", true);
        // A mesh sweep's leaf clashes checked exactly as well, on the
        // workers: what a caller did with one named exact call a pair.
        const std::string confirm = p.value("confirm", std::string());
        if (!confirm.empty() && confirm != "exact")
          throw std::runtime_error("interference confirm '" + confirm +
                                   "' is not one of: exact");
        const bool confirmExact = confirm == "exact";
        if (confirmExact && mode != "mesh")
          throw std::runtime_error(
              "interference confirm: exact re-checks a MESH sweep's clashes "
              "exactly; mode exact already checks every pair that way");
        if (confirmExact && !resolveLeaves)
          throw std::runtime_error(
              "interference confirm: exact checks the sweep's leaf_clashes, "
              "which leaves: false turns off");
        const double touchTol = p.value("touch_tol", 1e-3);
        std::vector<glm::dvec3> km, kx;
        std::vector<size_t> kg;
        for (size_t i : keep) {
          km.push_back(mins[i]);
          kx.push_back(maxs[i]);
          kg.push_back(groupOf[i]);
        }
        const size_t maxPairs = p.value("max_pairs", size_t{4000});
        const double deadline = p.value("deadline_s", 20.0);
        SweepPlan plan = PlanSweep(km, kx, 0.0, maxPairs, &kg);
        std::vector<InterferencePair> pairs;
        // Every clashing pair of LEAVES, wherever the sweep met it: a
        // flagged pair of two parts as it is, a flagged pair with a
        // sub-assembly side as its leaf_pairs.
        std::vector<InterferenceLeaf> leafClashes;
        std::vector<std::pair<size_t, size_t>> leafUnits; // the same, units
        bool any = false;
        // A pair's answer. In mesh mode a hit carries no volume and no
        // site: a volume measured off triangles is the TESSELLATION's
        // volume, and reporting one would invite exactly the false precision
        // this method is not for. Exact carries the overlap solid's.
        struct LeafHit {
          size_t a = 0, b = 0;         // units, each a leaf
          Measure::SetContact contact; // exact mode only
        };
        struct PairAnswer {
          bool clash = false;
          Measure::SetContact contact; // exact mode only
          // A clashing pair of units, at least one a sub-assembly: the leaf
          // pairs under it that clash, checked the same way, in leaf order.
          std::vector<LeafHit> leaves;
          size_t leafPairsChecked = 0;
        };
        // The pairs the exact check relieved as press fits: not clashes, so
        // not in `pairs`, and listed apart so a clean sweep still says what
        // it took to be deliberate (docs/tolerances/README.md#press-fits).
        std::vector<InterferencePressFit> pressFits;
        double meshing = 0.0; // seconds of the deadline the meshes took
        if (mode == "mesh") {
          // The meshes of every unit the plan pairs, before the workers:
          // each was built by the first worker to ask, under the cache's
          // lock, so the workers queued behind one mesher at a time -- 31
          // CPU s of meshing in 13 s of wall on the Formula Student car,
          // two or three cores busy, for under a second of triangle tests
          // (docs/inspect/README.md#a-sweep-meshes-its-bodies-side-by-side).
          std::vector<const CADShape*> shapes;
          std::vector<char> planned(keep.size(), 0);
          for (const auto& [ki, kj] : plan.exact)
            planned[ki] = planned[kj] = 1;
          for (size_t k = 0; k < keep.size(); ++k)
            if (planned[k])
              for (const Body& b : occs[keep[k]].bodies)
                if (b.shape.IsValid())
                  shapes.push_back(&b.shape);
          // On the sweep's clock: past the deadline no mesh is started,
          // and the pairs get what is left of it.
          const auto t0 = std::chrono::steady_clock::now();
          const auto since = [t0] {
            return std::chrono::duration<double>(
                       std::chrono::steady_clock::now() - t0)
                .count();
          };
          collide::WarmAll(
              shapes, [&] { return deadline > 0.0 && since() > deadline; });
          meshing = since();
        }
        RunSweep(
            plan,
            deadline > 0.0 ? std::max(deadline - meshing, 1e-9) : deadline,
            [&](size_t ki, size_t kj) {
              const Target& ta = occs[keep[ki]];
              const Target& tb = occs[keep[kj]];
              PairAnswer a;
              if (mode == "mesh") {
                a.clash = pairMesh(ta, tb);
              } else {
                a.contact = pairContact(ta, tb);
                a.clash = a.contact.Clashes();
              }
              const std::vector<size_t>& la = leavesOf[keep[ki]];
              const std::vector<size_t>& lb = leavesOf[keep[kj]];
              if (!a.clash || !resolveLeaves ||
                  (la.size() < 2 && lb.size() < 2))
                return a;
              // Which leaves: every pair whose boxes meet, as the sweep
              // pairs units, asked the same question.
              for (size_t x : la)
                for (size_t y : lb) {
                  if (!bounded[x] || !bounded[y])
                    continue;
                  const glm::dvec3 gap =
                      glm::max(glm::max(mins[x] - maxs[y], mins[y] - maxs[x]),
                               glm::dvec3(0.0));
                  if (glm::length(gap) > 0.0)
                    continue;
                  a.leafPairsChecked++;
                  LeafHit h{x, y, {}};
                  bool hit = false;
                  if (mode == "mesh") {
                    hit = pairMesh(occs[x], occs[y]);
                  } else {
                    h.contact = pairContact(occs[x], occs[y]);
                    hit = h.contact.Clashes();
                  }
                  if (hit)
                    a.leaves.push_back(std::move(h));
                }
              return a;
            },
            [&](size_t ki, size_t kj, const PairAnswer& a) {
              if (!a.contact.pressFits.empty()) {
                InterferencePressFit fit;
                fit.a = occs[keep[ki]].label;
                fit.b = occs[keep[kj]].label;
                fit.fits = PressFitsOf(a.contact);
                fit.volume_mm3 = a.contact.pressFitVolume;
                nameSides(fit, occs[keep[ki]], occs[keep[kj]]);
                pressFits.push_back(std::move(fit));
              }
              if (!a.clash)
                return;
              any = true;
              InterferencePair hit;
              hit.a = occs[keep[ki]].label;
              hit.b = occs[keep[kj]].label;
              hit.clash = true;
              nameSides(hit, occs[keep[ki]], occs[keep[kj]]);
              // Two units by their labels and what a named call takes.
              const auto sides = [&](size_t x, size_t y) {
                InterferenceLeaf leaf;
                leaf.a = occs[x].label;
                leaf.b = occs[y].label;
                leaf.a_ref = refOf[x];
                leaf.b_ref = refOf[y];
                return leaf;
              };
              hit.a_ref = refOf[keep[ki]];
              hit.b_ref = refOf[keep[kj]];
              const bool resolved =
                  resolveLeaves && (leavesOf[keep[ki]].size() > 1 ||
                                    leavesOf[keep[kj]].size() > 1);
              if (resolveLeaves && !resolved) {
                leafClashes.push_back(sides(keep[ki], keep[kj]));
                leafUnits.emplace_back(keep[ki], keep[kj]);
              }
              if (resolved) {
                std::vector<InterferenceLeaf> leaves;
                for (const LeafHit& h : a.leaves) {
                  leafClashes.push_back(sides(h.a, h.b));
                  leafUnits.emplace_back(h.a, h.b);
                  InterferenceLeaf leaf = sides(h.a, h.b);
                  if (mode == "mesh") {
                    FillOverlapBound(leaf, glm::max(mins[h.a], mins[h.b]),
                                     glm::min(maxs[h.a], maxs[h.b]));
                  } else {
                    leaf.volume_mm3 = h.contact.volume;
                    if (h.contact.overlaps) {
                      FillOverlapCentre(leaf, h.contact);
                      FillOverlapPieces(leaf, h.contact);
                    }
                  }
                  leaves.push_back(std::move(leaf));
                }
                hit.leaf_pairs = std::move(leaves);
                hit.leaf_pairs_checked = a.leafPairsChecked;
              }
              if (mode == "mesh") {
                FillOverlapBound(hit, glm::dvec3(glm::max(km[ki], km[kj])),
                                 glm::dvec3(glm::min(kx[ki], kx[kj])));
              } else {
                hit.volume_mm3 = a.contact.volume;
                if (a.contact.overlaps) {
                  FillOverlapCentre(hit, a.contact);
                  FillOverlapPieces(hit, a.contact);
                }
                if (!a.contact.fitsRefused.empty())
                  hit.press_fit_refused = FitsRefusedOf(a.contact);
                FillSnapHooks(hit, a.contact);
              }
              pairs.push_back(std::move(hit));
            },
            nullptr, nullptr, /*booleans=*/mode != "mesh");
        plan.elapsed += meshing; // elapsed_s is the sweep's, meshes and all
        // Under BOTH names, and the duplication is the point. This sweep
        // only ever pushes clashing pairs, so its `pairs` holds what
        // contact_report calls `clashes` — while contact_report's own
        // `pairs` holds EVERY pair it looked at. One key, two meanings,
        // across two methods a caller uses interchangeably: reading
        // `clashes` off this response returned an empty list on a document
        // with 1,068,565 mm3 of one panel inside another, and the gate that
        // did it passed for a whole round.
        InterferenceAnswer out{};
        out.clash = any;
        out.pairs = pairs;
        out.clashes = pairs;
        out.mode = mode;
        if (confirmExact) {
          std::vector<
              std::pair<const std::vector<Body>*, const std::vector<Body>*>>
              sides;
          for (const auto& [x, y] : leafUnits)
            sides.emplace_back(&occs[x].bodies, &occs[y].bodies);
          out.confirm = confirmLeaves(sides, leafClashes, touchTol, deadline);
        }
        if (resolveLeaves)
          out.leaf_clashes = std::move(leafClashes);
        if (mode == "mesh") {
          out.deflection_mm = meshDeflection.load();
          out.relieves = kMeshRelievesNothing;
        } else {
          out.press_fits = pressFits;
        }
        // This sweep declines nothing: the face budget is contact_report's,
        // where a pair of imported meshes can hang a boolean.
        FillSweepCoverage(out, plan, keep.size(), maxPairs, deadline, 0);
        return remote::Answer(out);
      }
      // A named pair resolved to its LEAVES
      // (docs/inspect/README.md#leaf-pairs-of-two-named-sides): every part
      // under a against every part under b whose boxes meet, checked as the
      // sweep checks a flagged pair's leaves, on its workers and within its
      // bounds. Every parameter is read before the first pair.
      if (p.value("leaves", false)) {
        // rpc-params: a, b
        if (!p.contains("a") || !p.contains("b"))
          throw std::runtime_error(
              "interference leaves: true on a named pair takes both a and "
              "b (with neither, the sweep resolves its leaves already)");
        const std::vector<uint64_t> ca = CheckSide(state, p, "a",
                                                   "interference"),
                                    cb = CheckSide(state, p, "b",
                                                   "interference");
        RefuseSameSide(ca, cb);
        const std::string confirm = p.value("confirm", std::string());
        if (!confirm.empty() && confirm != "exact")
          throw std::runtime_error("interference confirm '" + confirm +
                                   "' is not one of: exact");
        const bool confirmExact = confirm == "exact";
        if (confirmExact && mode != "mesh")
          throw std::runtime_error(
              "interference confirm: exact re-checks a MESH check's clashes "
              "exactly; mode exact already checks every pair that way");
        const double touchTol = p.value("touch_tol", 1e-3);
        const size_t maxPairs = p.value("max_pairs", size_t{4000});
        const double deadline = p.value("deadline_s", 20.0);
        const std::vector<asmquery::Leaf> leaves =
            asmquery::Leaves(ui::FlattenActiveAssembly(state));
        const std::vector<size_t> la = asmquery::Under(leaves, ca),
                                  lb = asmquery::Under(leaves, cb);
        if (la.empty() || lb.empty())
          throw std::runtime_error(
              "'" + ChainText(la.empty() ? ca : cb) +
              "' resolves to no geometry (missing, hidden or empty)");
        // The sides as the sweep names them.
        const auto sideLabel = [&](const char* key,
                                   const std::vector<uint64_t>& chain) {
          const json& v = p.at(key);
          if (v.is_string())
            return v.get<std::string>();
          const Occurrence* o = state.assembly->FindById(chain[0]);
          return o != nullptr ? o->name : ChainText(chain);
        };
        const auto refOf = [](const std::vector<uint64_t>& chain)
            -> std::variant<uint64_t, std::string> {
          if (chain.size() == 1)
            return chain[0];
          return ChainText(chain);
        };
        std::vector<Target> units(leaves.size());
        for (const size_t i : la)
          units[i] = {nullptr, leaves[i].bodies, leaves[i].label};
        for (const size_t i : lb)
          units[i] = {nullptr, leaves[i].bodies, leaves[i].label};
        SweepPlan plan;
        for (const asmquery::Pair& c :
             asmquery::PairsWithin(leaves, la, lb, 0.0, plan.boxCleared)) {
          if (plan.exact.size() >= maxPairs) {
            plan.overBudget++;
            if (plan.overBudget == 1)
              plan.overBudgetGap = c.boxGap;
            continue;
          }
          plan.exact.emplace_back(c.a, c.b);
          plan.gap.push_back(c.boxGap);
        }
        double meshing = 0.0;
        if (mode == "mesh") {
          // Built side by side before the workers, as the sweep builds its
          // own
          // (docs/inspect/README.md#a-sweep-meshes-its-bodies-side-by-side).
          std::vector<const CADShape*> shapes;
          std::vector<char> planned(leaves.size(), 0);
          for (const auto& [x, y] : plan.exact)
            planned[x] = planned[y] = 1;
          for (size_t i = 0; i < leaves.size(); ++i)
            if (planned[i])
              for (const Body& b : leaves[i].bodies)
                if (b.shape.IsValid())
                  shapes.push_back(&b.shape);
          const auto t0 = std::chrono::steady_clock::now();
          const auto since = [t0] {
            return std::chrono::duration<double>(
                       std::chrono::steady_clock::now() - t0)
                .count();
          };
          collide::WarmAll(
              shapes, [&] { return deadline > 0.0 && since() > deadline; });
          meshing = since();
        }
        struct Hit {
          bool clash = false;
          Measure::SetContact contact; // exact mode only
        };
        std::vector<InterferenceLeaf> leafClashes;
        std::vector<
            std::pair<const std::vector<Body>*, const std::vector<Body>*>>
            clashing;
        std::vector<InterferencePressFit> pressFits;
        RunSweep(
            plan,
            deadline > 0.0 ? std::max(deadline - meshing, 1e-9) : deadline,
            [&](size_t x, size_t y) {
              Hit h;
              if (mode == "mesh") {
                h.clash = pairMesh(units[x], units[y]);
              } else {
                h.contact = pairContact(units[x], units[y]);
                h.clash = h.contact.Clashes();
              }
              return h;
            },
            [&](size_t x, size_t y, const Hit& h) {
              if (!h.contact.pressFits.empty()) {
                InterferencePressFit fit;
                fit.a = fit.a_name = leaves[x].label;
                fit.b = fit.b_name = leaves[y].label;
                fit.fits = PressFitsOf(h.contact);
                fit.volume_mm3 = h.contact.pressFitVolume;
                pressFits.push_back(std::move(fit));
              }
              if (!h.clash)
                return;
              InterferenceLeaf leaf;
              leaf.a = leaves[x].label;
              leaf.b = leaves[y].label;
              leaf.a_ref = refOf(leaves[x].chain);
              leaf.b_ref = refOf(leaves[y].chain);
              if (mode == "mesh") {
                FillOverlapBound(leaf, glm::max(leaves[x].lo, leaves[y].lo),
                                 glm::min(leaves[x].hi, leaves[y].hi));
              } else {
                leaf.volume_mm3 = h.contact.volume;
                if (h.contact.overlaps) {
                  FillOverlapCentre(leaf, h.contact);
                  FillOverlapPieces(leaf, h.contact);
                }
              }
              leafClashes.push_back(std::move(leaf));
              clashing.emplace_back(&leaves[x].bodies, &leaves[y].bodies);
            },
            nullptr, nullptr, /*booleans=*/mode != "mesh");
        plan.elapsed += meshing;
        InterferenceAnswer out{};
        out.clash = !leafClashes.empty();
        out.mode = mode;
        out.a = out.a_name = sideLabel("a", ca);
        out.b = out.b_name = sideLabel("b", cb);
        if (ca.size() == 1 && cb.size() == 1) {
          out.a_id = ca[0];
          out.b_id = cb[0];
        }
        if (confirmExact)
          out.confirm =
              confirmLeaves(clashing, leafClashes, touchTol, deadline);
        out.leaf_clashes = std::move(leafClashes);
        if (mode == "mesh") {
          out.deflection_mm = meshDeflection.load();
          out.relieves = kMeshRelievesNothing;
        } else {
          out.press_fits = pressFits;
        }
        FillSweepCoverage(out, plan, la.size() + lb.size(), maxPairs, deadline,
                          0);
        return remote::Answer(out);
      }
      Target ta = targetOf(p.at("a"));
      Target tb = targetOf(p.at("b"));
      if (ta.occ == tb.occ)
        throw std::runtime_error("pick two different occurrences");
      // A side narrowed to one body of its part, where the occurrence puts
      // it (docs/inspect/README.md#one-body-of-a-part).
      // rpc-params: a_body, b_body
      std::optional<std::string> bodyA, bodyB;
      for (const char* key : {"a", "b"}) {
        const std::string bodyKey = std::string(key) + "_body";
        if (!p.contains(bodyKey))
          continue;
        const SideBodyPick pick =
            SideBody(state, CheckSide(state, p, key, "interference"),
                     p.at(bodyKey), "interference " + bodyKey);
        Target& t = key[0] == 'a' ? ta : tb;
        std::erase_if(t.bodies, [&](const Body& b) {
          return b.name != pick.name || b.createdBy != pick.createdBy;
        });
        (key[0] == 'a' ? bodyA : bodyB) = pick.name;
      }
      const double touchTol = p.value("touch_tol", 1e-3);
      if (ta.bodies.empty() || tb.bodies.empty())
        throw std::runtime_error(
            "'" + (ta.bodies.empty() ? ta.label : tb.label) +
            "' resolves to no geometry (missing, hidden or empty)");
      if (mode == "mesh") {
        InterferenceAnswer out = meshNamed(ta, tb);
        out.a_body = bodyA;
        out.b_body = bodyB;
        return remote::Answer(out);
      }
      InterferenceAnswer base{};
      base.mode = mode;
      base.a = ta.label;
      base.b = tb.label;
      nameSides(base, ta, tb);
      base.a_body = bodyA;
      base.b_body = bodyB;
      return remote::Answer(ExactPair(ta.bodies, tb.bodies, touchTol,
                                      std::move(base),
                                      ta.label + " / " + tb.label, separate));
    }
    if (p.contains("pairs"))
      throw std::runtime_error("interference pairs names occurrences of an "
                               "assembly; on a part tab name one pair of "
                               "body indices, a and b");
    const auto& bodies = RequirePartDoc(doc, "interference").GetBodies();
    if (p.contains("a_body") || p.contains("b_body"))
      throw std::runtime_error(
          "interference a_body/b_body name one body of an assembly side's "
          "part; on a part tab a and b are body indices already");
    if (p.value("leaves", false))
      throw std::runtime_error(
          "interference leaves: true resolves the parts under two named "
          "occurrences of an assembly; a part's bodies have no leaves");
    const double touchTol = p.value("touch_tol", 1e-3);
    const int ia = IntParam(p.at("a"), "a");
    const int ib = IntParam(p.at("b"), "b");
    if (ia < 0 || ib < 0 || ia >= static_cast<int>(bodies.size()) ||
        ib >= static_cast<int>(bodies.size()))
      throw std::runtime_error(IndexError(
          "body", ia < 0 || ia >= static_cast<int>(bodies.size()) ? ia : ib,
          bodies.size(), "get_state lists bodies"));
    std::vector<Body> va(1), vb(1);
    va[0] = bodies[ia];
    vb[0] = bodies[ib];
    // A mesh body is read off its triangles on the same path
    // (docs/inspect/README.md#mesh-bodies-in-the-contact-checks).
    return remote::Answer(ExactPair(va, vb, touchTol, InterferenceAnswer{},
                                    va[0].name + " / " + vb[0].name,
                                    p.value("separate", false)));
  }
  if (m == "near") {
    // rpc-params: of, within_mm, against, mode, limit, deadline_s
    // What stands within a distance of one occurrence
    // (docs/inspect/README.md#near): every leaf whose box comes within
    // within_mm of a leaf of `of` is measured, on the sweep's workers, and
    // those within it listed nearest first. Every parameter is read and
    // checked before the first measurement.
    if (state.assembly == nullptr || doc != nullptr)
      throw std::runtime_error("near runs on an assembly tab: it measures "
                               "between placed occurrences");
    const std::vector<uint64_t> of = CheckSide(state, p, "of", "near");
    const double within = p.at("within_mm").get<double>();
    if (!std::isfinite(within) || within < 0.0)
      throw std::runtime_error("near: within_mm " + p.at("within_mm").dump() +
                               " is not a distance of 0 or more");
    const std::string mode = p.value("mode", std::string("mesh"));
    if (mode != "mesh" && mode != "exact")
      throw std::runtime_error("near mode '" + mode +
                               "' is not one of: mesh, exact");
    const int64_t limit = p.value("limit", int64_t{20});
    if (limit < 1)
      throw std::runtime_error("near: limit " + std::to_string(limit) +
                               " is not a count of 1 or more");
    const double deadline = p.value("deadline_s", 20.0);
    std::vector<std::vector<uint64_t>> against;
    if (p.contains("against")) {
      const json& list = p.at("against");
      if (!list.is_array() || list.empty())
        throw std::runtime_error(
            "near: against is a non-empty list of occurrences (ids, names "
            "or paths); leave it out for every other visible part");
      for (size_t k = 0; k < list.size(); ++k) {
        against.push_back(CheckSideValue(
            state, list[k], "near: against[" + std::to_string(k) + "]"));
        RefuseSameSide(of, against.back());
      }
    }
    const std::vector<asmquery::Leaf> leaves =
        asmquery::Leaves(ui::FlattenActiveAssembly(state));
    const std::vector<size_t> from = asmquery::Under(leaves, of);
    if (from.empty())
      throw std::runtime_error("near: '" + ChainText(of) +
                               "' resolves to no geometry (missing, hidden "
                               "or empty)");
    std::vector<char> mine(leaves.size(), 0), wanted(leaves.size(), 0);
    for (const size_t i : from)
      mine[i] = 1;
    if (against.empty()) {
      for (size_t i = 0; i < leaves.size(); ++i)
        wanted[i] = !mine[i];
    } else {
      for (const std::vector<uint64_t>& chain : against) {
        const std::vector<size_t> under = asmquery::Under(leaves, chain);
        if (under.empty())
          throw std::runtime_error("near: '" + ChainText(chain) +
                                   "' in against resolves to no geometry "
                                   "(missing, hidden or empty)");
        for (const size_t i : under)
          wanted[i] = 1;
      }
    }
    std::vector<size_t> others;
    for (size_t i = 0; i < leaves.size(); ++i)
      if (wanted[i])
        others.push_back(i);
    SweepPlan plan;
    for (const asmquery::Pair& c :
         asmquery::PairsWithin(leaves, from, others, within, plan.boxCleared)) {
      plan.exact.emplace_back(c.a, c.b);
      plan.gap.push_back(c.boxGap);
    }
    // The meshes first, side by side on every core: both modes read them
    // (the exact distance asks them where to look).
    {
      std::vector<const CADShape*> shapes;
      std::vector<char> planned(leaves.size(), 0);
      for (const auto& [x, y] : plan.exact)
        planned[x] = planned[y] = 1;
      for (size_t i = 0; i < leaves.size(); ++i)
        if (planned[i])
          for (const Body& b : leaves[i].bodies)
            if (b.shape.IsValid())
              shapes.push_back(&b.shape);
      collide::WarmAll(shapes);
    }
    const bool exact = mode == "exact";
    // Per leaf of the others, its nearest leaf of `of`.
    struct Best {
      bool known = false;
      asmquery::Reach reach;
      size_t from = 0;
    };
    std::vector<Best> best(leaves.size());
    RunSweep(
        plan, deadline,
        [&](size_t x, size_t y) {
          return asmquery::Distance(leaves[x], leaves[y], exact, within);
        },
        [&](size_t x, size_t y, const asmquery::Reach& r) {
          if (!r.known)
            return;
          Best& b = best[y];
          if (!b.known || r.distance < b.reach.distance) {
            b = {true, r, x};
          }
        },
        nullptr, nullptr, /*booleans=*/false);
    const auto refOf = [](const std::vector<uint64_t>& chain)
        -> std::variant<uint64_t, std::string> {
      if (chain.size() == 1)
        return chain[0];
      return ChainText(chain);
    };
    std::vector<NearLeaf> rows;
    for (const size_t y : others) {
      const Best& b = best[y];
      // Within, to what the measure can say: a mesh distance is good to
      // its tolerance, so a leaf that may be within is listed.
      if (!b.known || !std::isfinite(b.reach.distance) ||
          b.reach.distance - b.reach.tolerance > within)
        continue;
      NearLeaf row;
      row.occurrence = leaves[y].label;
      row.ref = refOf(leaves[y].chain);
      row.distance_mm = b.reach.distance;
      if (!exact)
        row.tolerance_mm = b.reach.tolerance;
      row.from = leaves[b.from].label;
      row.from_ref = refOf(leaves[b.from].chain);
      rows.push_back(std::move(row));
    }
    std::stable_sort(rows.begin(), rows.end(),
                     [](const NearLeaf& a, const NearLeaf& b) {
                       return a.distance_mm < b.distance_mm;
                     });
    NearAnswer out;
    const json& ofv = p.at("of");
    out.of = ofv.is_string() ? ofv.get<std::string>() : ChainText(of);
    out.mode = mode;
    out.within_mm = within;
    out.count = rows.size();
    if (rows.size() > static_cast<size_t>(limit))
      rows.resize(static_cast<size_t>(limit));
    out.parts = std::move(rows);
    out.leaves = others.size();
    out.pairs_checked = plan.exact.size();
    out.pairs_box_cleared = plan.boxCleared;
    out.elapsed_s = plan.elapsed;
    if (plan.overBudget != 0) {
      out.pairs_unchecked = plan.overBudget;
      out.truncation = "measured the " + std::to_string(plan.exact.size()) +
                       " nearest pairs by box, then stopped at deadline_s " +
                       std::to_string(deadline) + "; " +
                       std::to_string(plan.overBudget) +
                       " more were NOT measured, the nearest of them " +
                       std::to_string(plan.overBudgetGap) +
                       " mm apart by box. Raise deadline_s or name fewer "
                       "in against.";
    }
    return remote::Answer(out);
  }
  if (m == "contact_report") {
    // V1: the whole-assembly connectivity gate. Box prefilter over every
    // visible, unsuppressed occurrence pair; exact contact on candidates;
    // union-find over touching/clashing edges. A scripted build asserts
    // len(components) == 1 and near_misses == [] the way it asserts a BOM.
    //
    // Round-7 finding: on a PART tab the same sweep runs over the part's
    // BODIES — the occurrence-level gate structurally cannot see a bracket
    // floating INSIDE one part (the ladder mount plate that touched
    // nothing), so multi-body parts get their own connectivity check.
    // The response is built by RunContactSweep, above:
    if (doc == nullptr && state.assembly == nullptr)
      throw std::runtime_error(
          "contact_report needs a part or assembly tab — switch tabs with "
          "set_active_part (see list_parts)");
    // Read by ContactParams:
    // rpc-params: deadline_s, exact_face_budget, max_pairs
    // rpc-params: mode, near_tol, touch_tol, separate
    auto sw = std::make_shared<ContactSweep>(ContactParams(p));
    const bool async = p.value("async", false);
    const bool outlive = p.value("outlive_client", false);
    if (outlive && !async)
      throw std::runtime_error(
          "outlive_client is for an async report (async: true); a "
          "synchronous one ends with its call");
    if (async) {
      // One at a time: `cancel_background_job {kind: "contact"}` then says
      // which run it stops.
      if (const ui::BackgroundJob* running =
              ui::FindBackgroundJob(state, "contact"))
        throw std::runtime_error(
            "a contact report is already running (job " +
            std::to_string(running->id) +
            "): contact_status {job} reports it, cancel_background_job "
            "{kind: \"contact\"} stops it");
      sw->copies = true;
      if (const char* ms = std::getenv("LOBOLE_TEST_CONTACT_PAIR_MS"))
        sw->pairDelayMs = std::max(0, std::atoi(ms));
    }
    if (doc != nullptr)
      GatherContactBodies(*sw, *doc);
    else
      GatherContactOccurrences(*sw, state);
    if (!async)
      return remote::Answer(
          ContactAnswerOf(RunContactSweep(*sw, nullptr, nullptr)));
    const uint64_t owner = outlive ? 0 : state.rpcConnection;
    ContactReportAnswer handle;
    handle.started = true;
    handle.running = true;
    handle.job = StartContactJob(state, sw, owner);
    handle.kind = "contact";
    handle.outlives_client = owner == 0;
    return remote::Answer(handle);
  }
  if (m == "contact_status") {
    // An async contact_report by its job id, from any tab: how far it is
    // while it runs, how it ended and (when it finished) the report.
    ui::ReapBackgroundJobs(state);
    const uint64_t id = p.at("job").get<uint64_t>();
    if (ui::BackgroundJob* j = ui::FindBackgroundJobById(state, id)) {
      if (j->kind != "contact")
        throw std::runtime_error("job " + std::to_string(id) + " is a '" +
                                 j->kind +
                                 "' job, not a contact report -- "
                                 "background_jobs lists it");
      const double fraction = j->fraction.load();
      ContactStatus out{};
      out.job = id;
      out.kind = "contact";
      out.label = j->label;
      out.running = true;
      out.fraction.emplace(); // null while the share is not known
      if (fraction >= 0.0)
        out.fraction->emplace(fraction);
      out.elapsed_seconds = std::chrono::duration<double>(
                                std::chrono::steady_clock::now() - j->started)
                                .count();
      out.cancellable = j->cancellable;
      out.cancel_requested = j->cancel.load();
      out.outlives_client = j->owner == 0;
      return remote::Answer(out);
    }
    if (const ui::FinishedJob* f = ui::FinishedJobById(state, id)) {
      if (f->kind != "contact")
        throw std::runtime_error("job " + std::to_string(id) + " is a '" +
                                 f->kind + "' job, not a contact report");
      ContactStatus out{};
      out.job = id;
      out.kind = "contact";
      out.running = false;
      out.outcome = f->outcome;
      out.seconds = f->seconds;
      if (!f->error.empty())
        out.error = f->error;
      if (!f->cancelReason.empty())
        out.cancel_reason = f->cancelReason;
      if (const auto it = state.contactReports.find(id);
          it != state.contactReports.end())
        // Kept as the JSON its struct wrote (remote::Answer), so a strict
        // read of it cannot fail but on a bug here.
        out.report = ReadBackStrict<decltype(out.report)::value_type>(
            it->second, "contact_status report");
      return remote::Answer(out);
    }
    std::string known;
    for (const ui::BackgroundJobInfo& j : ui::ListBackgroundJobs(state))
      if (j.kind == "contact")
        known +=
            (known.empty() ? "" : ", ") + std::to_string(j.id) + " (running)";
    for (const ui::FinishedJob& f : state.finishedJobs)
      if (f.kind == "contact")
        known += (known.empty() ? "" : ", ") + std::to_string(f.id) + " (" +
                 f.outcome + ")";
    throw std::runtime_error(
        "no contact report job " + std::to_string(id) + " — " +
        (known.empty() ? std::string("none has run (contact_report "
                                     "{async: true} starts one)")
                       : "known: " + known));
  }
  return std::nullopt;
}

nlohmann::json RunLineOfSightOn(ui::AppState& state,
                                const AssemblyDocument& asmDoc,
                                const nlohmann::json& params,
                                bool updateOverlay) {
  return Answer(RunLineOfSightWith(state, asmDoc, params, updateOverlay));
}

std::shared_ptr<const PreparedLineOfSight>
PrepareLineOfSight(ui::AppState& state, const AssemblyDocument& asmDoc,
                   const nlohmann::json& params,
                   std::unordered_map<const void*, CADShape>* copies) {
  auto prepared = std::make_shared<PreparedLineOfSight>(
      PrepareLineOfSightWith(state, asmDoc, params));
  if (copies)
    prepared->scene.DetachShapes(*copies);
  return prepared;
}

nlohmann::json EvaluateLineOfSight(const PreparedLineOfSight& prepared) {
  return Answer(EvaluatePrepared(prepared));
}

void UpdateSightOverlayFromAnswer(ui::AppState& state,
                                  const AssemblyDocument& asmDoc,
                                  const nlohmann::json& answer) {
  state.sightOverlay = {};
  if (state.activePart >= 0 &&
      static_cast<size_t>(state.activePart) < state.parts.size())
    state.sightOverlay.assemblyId = state.parts[state.activePart].id;
  for (const json& sl : answer.value("worst", json::array())) {
    if (!sl.is_object() || !sl.contains("from_mm") || !sl.contains("to_mm"))
      continue;
    ui::AppState::SightOverlayState::Line ol;
    const auto& f = sl.at("from_mm");
    const auto& t = sl.at("to_mm");
    ol.from =
        glm::vec3(f[0].get<double>(), f[1].get<double>(), f[2].get<double>());
    ol.to =
        glm::vec3(t[0].get<double>(), t[1].get<double>(), t[2].get<double>());
    ol.blocked = sl.value("blocked", false);
    if (sl.contains("hit_mm") && sl.at("hit_mm").is_array()) {
      const auto& h = sl.at("hit_mm");
      ol.hit =
          glm::vec3(h[0].get<double>(), h[1].get<double>(), h[2].get<double>());
    }
    state.sightOverlay.lines.push_back(std::move(ol));
    if (sl.contains("occurrence") && sl.at("occurrence").is_string()) {
      const auto chain = sight::Scene::ResolveOccurrence(
          asmDoc, ui::PartResolverFor(state), ui::AssemblyResolverFor(state),
          sl.at("occurrence").get<std::string>());
      if (chain && std::find(state.sightOverlay.blockerChains.begin(),
                             state.sightOverlay.blockerChains.end(),
                             *chain) == state.sightOverlay.blockerChains.end())
        state.sightOverlay.blockerChains.push_back(*chain);
    }
  }
  for (const json& b : answer.value("blocked_by", json::array())) {
    if (!b.is_object() || !b.contains("occurrence") ||
        !b.at("occurrence").is_string())
      continue;
    const auto chain = sight::Scene::ResolveOccurrence(
        asmDoc, ui::PartResolverFor(state), ui::AssemblyResolverFor(state),
        b.at("occurrence").get<std::string>());
    if (chain && std::find(state.sightOverlay.blockerChains.begin(),
                           state.sightOverlay.blockerChains.end(),
                           *chain) == state.sightOverlay.blockerChains.end())
      state.sightOverlay.blockerChains.push_back(*chain);
  }
  state.sightOverlay.stamp = ui::SightOverlayStamp(state);
}

nlohmann::json CanonicalizeLineOfSightMeasure(ui::AppState& state,
                                              const AssemblyDocument& asmDoc,
                                              const nlohmann::json& measure) {
  if (!measure.is_object())
    return measure;
  json out = measure;
  const auto canonOcc = [&](const json& v, const std::string& what) -> json {
    const std::vector<uint64_t> chain =
        ResolveSightOccurrence(state, asmDoc, v, what);
    return chain.size() == 1 ? json(chain.front()) : json(ChainText(chain));
  };
  const auto canonTargets = [&](json& arr, const std::string& what) {
    if (!arr.is_array())
      return;
    for (size_t i = 0; i < arr.size(); i++) {
      json& e = arr[i];
      const std::string label = what + "[" + std::to_string(i) + "]";
      if (e.is_object() && e.contains("occurrence"))
        e["occurrence"] = canonOcc(e.at("occurrence"), label + ".occurrence");
      else if (!e.is_object())
        e = canonOcc(e, label);
    }
  };
  const auto canonRegions = [&](json& val, const std::string& what) {
    if (val.is_object()) {
      if (val.contains("occurrence"))
        val["occurrence"] =
            canonOcc(val.at("occurrence"), what + ".occurrence");
    } else if (val.is_array()) {
      for (size_t i = 0; i < val.size(); i++)
        if (val[i].is_object() && val[i].contains("occurrence"))
          val[i]["occurrence"] =
              canonOcc(val[i].at("occurrence"),
                       what + "[" + std::to_string(i) + "].occurrence");
    }
  };
  if (out.contains("ignore"))
    canonTargets(out["ignore"], "line_of_sight.ignore");
  if (out.contains("by"))
    canonTargets(out["by"], "line_of_sight.by");
  if (out.contains("to"))
    canonRegions(out["to"], "line_of_sight.to");
  if (out.contains("from")) {
    json& fr = out["from"];
    if (fr.is_object() && fr.contains("groups") && fr.at("groups").is_array()) {
      for (size_t gi = 0; gi < fr["groups"].size(); gi++) {
        json& g = fr["groups"][gi];
        if (g.is_object() && g.contains("ignore"))
          canonTargets(g["ignore"], "line_of_sight.from.groups[" +
                                        std::to_string(gi) + "].ignore");
      }
    } else {
      canonRegions(fr, "line_of_sight.from");
    }
  }
  return out;
}

} // namespace remote
