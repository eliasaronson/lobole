// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/AssemblyQueries.h"
#include "core/MeasureInsertion.h"
#include "remote/RemoteHelpers.h"
#include "remote/RemoteParking.h"
#include "remote/RpcParams.h"
#include <nlohmann/json.hpp>

#include <atomic>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <unordered_map>
#include <vector>

class AssemblyDocument;
class Document;
namespace Measure {
struct SealReport;
struct ContainmentReport;
} // namespace Measure
namespace ui {
struct AppState;
} // namespace ui

// Contact RPC handlers: interference, contact_report, contact_status,
// check_insertion, check_assembly_sequence, check_seal, check_containment.
// Returns the result json if `method` is one of them, std::nullopt otherwise.
// `doc` may be null on an assembly tab: interference then runs against
// occurrences.
namespace remote {

std::optional<nlohmann::json> HandleContactRpc(ui::AppState& state,
                                               Document* doc,
                                               const std::string& method,
                                               const RpcParams& params);

// One row per RPC this module dispatches (for the describe endpoint).
std::span<const MethodDoc> ContactMethodDocs();

// An exact `interference` between two NAMED sides waits instead of
// computing on the frame (docs/inspect/README.md#threads): the handler
// resolves the pair and deep-copies its bodies here, on the main thread, and
// the boolean and the distance run on an `interference` background job; the
// request is answered when it lands. A thread's helicoids cost seconds a
// pair, which held the frame past the watchdog. nullptr: dispatch it now (a
// sweep, mesh mode, or a request the handler refuses in its own words).
// `request` is the params as sent: what is asked is read off it without
// marking a key read, so the handler alone decides which keys it takes.
std::unique_ptr<Parking> ParkInspectionRequest(ui::AppState& state,
                                               const std::string& method,
                                               const nlohmann::json& request,
                                               const RpcParams& params);

// The parts at the ends of an assembly's tree against each other
// (docs/inspect/README.md#checking-a-whole-model), at every level at once:
// each pair the meshes find crossing or touching is weighed by the boolean,
// so a seated face, a thread and a press fit are not clashes; a pair they
// prove apart keeps the meshes' gap, good to both deflections. No exact
// distance is taken. Pure: a worker runs it on copies. Stops at `deadlineS`
// (0: none) or `cancel`, the pairs left over counted.
struct LeafContact {
  struct Pair {
    size_t a = 0, b = 0; // into the leaves
    double gapMm = 0.0;  // of a near one
    double volumeMm3 = 0.0, depthMm = 0.0;
    glm::dvec3 atMm{0.0}, loMm{0.0}, hiMm{0.0}; // where they overlap
    std::string note;
  };
  std::vector<Pair> clashes, touching, close;
  size_t pairs = 0, weighed = 0, unchecked = 0;
  // Pairs too heavy for a boolean, or one that failed: not known.
  std::vector<Pair> refused;
};
LeafContact SweepLeaves(const std::vector<asmquery::Leaf>& leaves,
                        double nearMm, double deadlineS,
                        const std::atomic<bool>* cancel,
                        std::atomic<double>* fraction);

// check_seal's answer for a report (docs/inspect/README.md#seals): sealed,
// least_width_mm (the widest closed ring's narrowest; 0 when none closes),
// rings[], open[] (arcs with no contact), the axis and how it was found.
nlohmann::json SealJson(const Measure::SealReport& r);

// check_containment's answer (docs/inspect/README.md#containment): inside,
// protrusion_mm (0 inside), outside_volume_mm3, worst_at_mm, points.
nlohmann::json ContainmentJson(const Measure::ContainmentReport& r);

// check_insertion's reading of everything but its two sides
// (docs/inspect/README.md#insertion), shared with the `insertion`
// requirement: the axis (`mate`, `axis`, or the one mate joining a and b),
// `entry`, and the options. Every parameter is checked before anything
// runs; a refusal names what is accepted.
struct InsertionCall {
  glm::dvec3 point{0.0}, dir{0.0, 0.0, 1.0};
  std::string axisFrom;
  Measure::InsertionOptions opt;
};
// `a` and `b` are id chains (one id for a top-level occurrence): the one
// mate joining them is one whose connectors lie inside each.
InsertionCall ReadInsertionCall(ui::AppState& state, const nlohmann::json& p,
                                const std::vector<uint64_t>& a,
                                const std::vector<uint64_t>& b);
nlohmann::json InsertionJson(const Measure::InsertionReport& r,
                             const std::string& axisFrom);

// Why a top-level occurrence places no matter to slide, naming it: it is
// hidden, or its part has no bodies (a frames-only part -- the planetary's
// kinematic carrier -- or one whose features build nothing). Empty when it
// does place matter.
std::string NoMatterWhy(ui::AppState& state, uint64_t occurrenceId);
// The same for an id chain into a sub-assembly ("2/17",
// docs/requirements/README.md#pairs-of-occurrences); also says when a step
// of it is gone.
std::string NoMatterWhy(ui::AppState& state,
                        const std::vector<uint64_t>& chain);

// A named exact `interference` {a, b} (no other key), prepared as a parked
// request prepares it (docs/inspect/README.md#a-pair-the-meshes-prove-apart):
// `answered` when the meshes prove the pair apart, or `compute` for a
// worker, on deep copies of both sides taken here. nullopt when the handler
// would refuse the call or answer it another way: ask it on the frame,
// which says why in its own words. What a contact requirement's worker
// measures (docs/requirements/README.md#checking-is-a-job).
struct NamedInterference {
  std::optional<nlohmann::json> answered;
  std::function<nlohmann::json()> compute;
};
std::optional<NamedInterference>
PrepareNamedInterference(ui::AppState& state, const nlohmann::json& params);

// The active assembly's sequence, checked
// (docs/assemblies/README.md#assembly-sequences): read on the frame -- every
// step's path resolved, its bodies and everything placed before it copied,
// and a step that cannot be checked refused naming why -- then run anywhere
// (a job), each step slid home against every occurrence placed before it.
struct SequenceCheck;
std::shared_ptr<const SequenceCheck> ReadSequenceCheck(ui::AppState& state);
// {pass, allowance_mm, steps[], missing[]}; `cancel` stops it between steps.
// A check whose inputs (remote::SequenceInputKey) are those of one answered
// lately is answered with that answer, `reused: true` added: the RPC, the
// assembly_sequence requirement and Play share them.
nlohmann::json RunSequenceCheck(const SequenceCheck& c,
                                const std::atomic<bool>& cancel,
                                std::atomic<double>& fraction);

// Evaluates `line_of_sight` over an explicit assembly document (the active
// assembly, or one posed at a motion study sample) and returns the
// `LineOfSightAnswer` JSON. When `updateOverlay` is true, records the failing
// lines and blocker chains into `state.sightOverlay` for viewport rendering.
nlohmann::json RunLineOfSightOn(ui::AppState& state,
                                const AssemblyDocument& asmDoc,
                                const nlohmann::json& params,
                                bool updateOverlay = true);

// `line_of_sight` resolved and sampled on the main thread, ready to be
// evaluated: it owns its scene and reads nothing of the AppState. With
// `copies`, each body's shape in it is a deep copy (one per shape across
// the calls sharing `copies`, the poses of one motion study), so a worker
// may evaluate it -- what a requirement over a motion study hands its
// worker (docs/requirements/README.md#checking-is-a-job). Without, it
// shares the document's shapes and is evaluated on the main thread.
struct PreparedLineOfSight;
std::shared_ptr<const PreparedLineOfSight>
PrepareLineOfSight(ui::AppState& state, const AssemblyDocument& asmDoc,
                   const nlohmann::json& params,
                   std::unordered_map<const void*, CADShape>* copies);
// The `LineOfSightAnswer` JSON of a prepared query.
nlohmann::json EvaluateLineOfSight(const PreparedLineOfSight& prepared);

// Updates `state.sightOverlay` from a `LineOfSightAnswer` JSON payload for the
// active assembly.
void UpdateSightOverlayFromAnswer(ui::AppState& state,
                                  const AssemblyDocument& asmDoc,
                                  const nlohmann::json& answer);

// Resolves any occurrence names/paths inside a `line_of_sight` requirement's
// measure into stable occurrence id / id-chain references.
nlohmann::json CanonicalizeLineOfSightMeasure(ui::AppState& state,
                                              const AssemblyDocument& asmDoc,
                                              const nlohmann::json& measure);

} // namespace remote
