// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <cstdint>

#include "core/Document.h"
#include "core/PartMeasures.h"
#include "core/Receipt.h"
#include "core/mesh/TriMesh.h"
#include "remote/RpcParams.h"
#include "remote/RpcResult.h"
#include "remote/results/CommonResults.h"

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <nlohmann/json.hpp>

#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

class CommandStack;
struct Occurrence;

// Small helpers shared by the RemoteServer RPC domain modules (RemoteModeling,
// RemoteMeasure, RemoteView, ...). Each module is
// `remote::HandleXxxRpc(AppState&, [Document&], method, params, out&) -> bool`,
// carved out of RemoteServer::HandleSemantic (the RemoteConfigurations
// pattern).
namespace ui {
struct AppState;
}

namespace remote {

// Resolve an optional `part` RPC param — a slot NAME, or a stable PartSlot id
// as a number or a numeric string, falling back to the slot index — to that
// part's document, WITHOUT switching the active tab. Throws naming what exists
// when nothing matches.
//
// The app holds exactly one live document: a PartSlot's `doc` is moved into
// AppState on activation and moved back when the tab leaves, so "the active
// part" is real in the document layer and most RPCs are gated on it. But a
// READ does not need it — `ui::PartDocById` reaches any slot whether it is
// active or stashed — and activating to read is not free: a tab switch clears
// the selection, the hidden-body set, the measure session, simulation mode and
// the explode state (ui::ResetActiveTabUiState). An agent reading a part from
// the human's running instance would silently wipe all of it.
//
// So every read-only RPC that can take `part` should
// (docs/scripting/rpc.md#reads-name-their-part).
[[nodiscard]] Document* ResolvePartParam(ui::AppState& state,
                                         const nlohmann::json& part);

// The undo history `part` keeps: the active tab's, or its stashed slot's
// (made empty if it has none yet), so an edit of a part named by `part`
// undoes on that part's tab and a batch's rollback reaches it. Refused for
// a document that is no tab's (a configured copy).
CommandStack& CommandsOf(ui::AppState& state, const Document& part);

// WHICH part a read-only question is about: the one it NAMES, or the tab you
// are on. A question that names its part has no business caring what tab is
// active — a bend audit over sixteen parts ran from an assembly and was
// refused sixteen times, so it walked the tabs to ask. Throws, naming the
// ways to say which, when there is neither a name nor an active part.
[[nodiscard]] const Document& SubjectPart(ui::AppState& state, Document* active,
                                          const RpcParams& params);

// A part's revision: {session, part_id, instance, version} -- this server
// process, the part's stable slot id, the document instance (a reopen or a
// replacement is a new one) and its regeneration count. What
// geometry_snapshot binds its references to, get_state reports, and a
// guarded write's `expect_revision` is compared against
// (docs/scripting/rpc.md#the-revision-guard).
[[nodiscard]] nlohmann::json PartRevision(const Document& part,
                                          uint64_t partId);
// Any guarded document's revision in that shape: the tab's id (`part_id`),
// the document's instance and its version -- an assembly's or a job's
// InstanceId() and Revision() (docs/scripting/rpc.md#the-revision-guard).
[[nodiscard]] nlohmann::json RevisionJson(uint64_t slotId, uint64_t instance,
                                          uint64_t version);

// A MethodDoc row's `returns`: its answer's struct
// (`remote::Returns<RouteAnswer>()`, remote/RpcResult.h). `Text()` is the
// column in the grammar of docs/scripting/rpc.md#typed-results, which
// `describe` publishes and the server's own check parses; a struct's text is
// made from its members, so it cannot drift from what the handler answers
// (docs/scripting/rpc.md#an-answer-is-a-struct).
struct ReturnsColumn {
  const ResultShape* shape;

  constexpr ReturnsColumn(const ResultShape* s) : shape(s) {}

  std::string_view Text() const { return shape->column(); }
  // Whether the answer may carry top-level `key`.
  bool Names(std::string_view key) const { return shape->has(key); }
};

// The `returns` of a row whose answer is the struct T.
template <class T> constexpr ReturnsColumn Returns() {
  return ReturnsColumn(&kResultShape<T>);
}

// One entry per RPC method for the describe endpoint. Each domain module
// keeps a static table ADJACENT to its dispatch if-chain (the drift defense:
// add the branch, add the row) exposed via XxxMethodDocs().
struct MethodDoc {
  const char* name; // exact RPC method literal
  const char* doc;  // one-line description (prose: what it does, and why)
  // The accepted TOP-LEVEL parameter keys, comma-separated, "" for none, or
  // "*" when the object is a free-form spec the handler reads opaquely
  // (`p.raw()`). This is what `describe` hands an agent so it does not have
  // to guess a key name, and it is the half `RpcParams` cannot supply:
  // SeenKeys() knows the exact vocabulary but only by RUNNING the handler.
  // So it is also what the dispatcher refuses an unknown key against,
  // BEFORE the handler runs (UndeclaredParamsError,
  // docs/scripting/rpc.md#a-refused-call-changes-nothing): a key it does not
  // list is refused while refusing still means nothing happened.
  //
  // Kept true by `tests/rpc_params_gate.py`, which reads the handlers with
  // tools/rpc_params_scan.py and fails when a row and its branch disagree in
  // either direction — so a new key without a row, or a row naming a key
  // nobody reads, is a failing test rather than a stale line.
  //
  // A row may TYPE its keys, and is then a contract
  // (docs/scripting/rpc.md#typed-contracts): `name?:type` per key, `?` for
  // optional, types int/number/bool/string/object/null/any/revision, `T[]`
  // or `T[N]`, unions with `|`, literals 'x', a describe vocabulary @name,
  // ranges int>=0 / number>0. The dispatcher validates such a request before
  // the handler runs, describe publishes it as `request_schema`, and
  // tools/generate_rpc_contracts.py types the SDK from it
  // (remote/RpcContract.h). A typed row types every key.
  const char* params;

  // What the DISPATCHER needs to know about this method, in the same row as
  // the method itself.
  //
  // Before this, a name was a key into four separate sets -- kNoPartDoc (166
  // entries), kNotInBatch (31), kDeferrable (10) and IsUiAction -- none of them
  // next to a handler, so adding a method meant remembering four places that
  // no test compared. That is the shape of every gate-list bug this project
  // has already paid for (docs/architecture.md#the-remote-json-rpc).
  //
  // A flag is stated only where it is NOT the default, so most rows are
  // unchanged: needing a part tab is the minority (41 of 230), and reaching
  // outside the document rarer still.
  uint8_t flags = 0;

  // The top-level keys of the RESPONSE, in the same comma-separated shape
  // `params` uses, with nesting shown where a caller would otherwise reach
  // for the wrong level: `total{mass_g,volume}`, `bodies[]{name,volume}`.
  //
  // Every refusal this project makes is good: a wrong key is named, a
  // missing field is named, an unknown enum lists the accepted set. That is
  // the parameter contract, and `rpc_params_gate` keeps it true. The RESULT
  // contract had nowhere to live, so it lived in prose when it lived at all
  // — and a caller that guesses wrong does not get a refusal, it gets a
  // KeyError three calls later. `mass_properties` reads "per body and
  // What it returns: `remote::Returns<T>()` naming the answer's struct
  // (`Done` for `{}`). Every row carries one (C++ refuses a missing row),
  // `tests/rpc_returns_gate.py` enforces that read-only methods do not
  // declare `Done`, and `tests/rpc_results_gate.py` holds each handler to
  // answering that struct and nothing else.
  ReturnsColumn returns;

  // The `kApiVersion` (remote/ApiVersion.h) this method arrived in, which
  // describe publishes as `since`. A row added after the first published
  // surface states it; tests/api_surface_gate.py fails a new method that
  // does not.
  int since = 1;

  // The area of describe's index this method is in
  // (docs/scripting/rpc.md#describe), when it is not its table's: a module
  // table names one area in AllMethodTables, and a row of another area in
  // it says so here ("sketch" in the modeling table). A name that is not a
  // method area of DescribeAreas() throws logic_error at the first describe
  // and fails tests/test_rpc_contract.cpp.
  const char* area = nullptr;
};

// The columns above, as a bitmask.
enum MethodFlag : uint8_t {
  // No flag applies. Spelled rather than written as a bare 0, because a row
  // that carries `returns` has to say something in the flags column.
  NoFlags = 0,
  // Refuses unless the active tab is a PART. Most methods do not care -- they
  // act on the project, an assembly, a drawing or a job -- so this is stated
  // rather than assumed.
  NeedsPart = 1u << 0,
  // Reaches outside the document (a file, a git tree, the window, the tab), or
  // makes an edit no undo history holds (units, a folder, a tab's name), so
  // a batch cannot roll it back: undoing the document would leave the world
  // half-changed and the response would be a lie about it. A method that
  // does so only with some parameters is refused by those instead
  // (BatchRefusalFor); tests/batch_rollback_gate.py finds the ones missed.
  NotInBatch = 1u << 1,
  // Its RESULT does not depend on freshly built geometry, so a batch can defer
  // the regeneration past it. Everything else flushes first, which is what
  // keeps a measure or a list_elements inside a batch honest.
  Deferrable = 1u << 2,
  // Goes on the ImGui queue instead of running here: ImGui state is only
  // coherent inside the frame.
  UiAction = 1u << 3,
  // Draws, or resolves through what the renderers hold (a capture, a still,
  // a face picked by mesh). Once the graphics device is lost and a rebuild
  // in place could not save it (the backstop) these are refused with
  // diagnostic code `device_lost`, before anything runs, and every other
  // method still answers (docs/rendering/README.md#a-lost-device). While a
  // rebuild is pending, requests wait in the queue instead.
  NeedsRenderer = 1u << 4,
  // Changes nothing the instance holds: not the document, what is open, the
  // tab, the selection, the camera or a setting (it may start a job that
  // only measures). A client refuses every OTHER method on an instance
  // another tree started, or a human did, unless told to drive it anyway
  // (docs/scripting/README.md#the-instance-registry); describe publishes it
  // as `read_only` and python/lobole/rpc.py as READ_ONLY.
  // tests/rpc_flags_gate.py holds the names to it.
  ReadOnly = 1u << 5,
  // Answers while heavy features build off the frame without waiting for
  // them, because its answer is honest then: it reads no part geometry (a
  // status poll, a setting, a tab, the file, the history), reports the
  // build itself (get_state's `build` and `regen.unbuilt`), or waits only
  // for the builds it reads (the route reads, RoutesItReadsPending). Every
  // other method -- except an edit that queues behind the build
  // (Deferrable, not ReadOnly), which answers when it lands -- waits while
  // a part it may read builds (BuildGate,
  // docs/ui/long-operations.md#calls-while-features-build).
  // tests/rpc_flags_gate.py audits the rows that carry it.
  BuildAware = 1u << 6,
};

// Whether the dispatcher holds a method with these flags while a part it may
// read builds a heavy feature (BuildAware, above). A UI action is not held:
// the GUI shows what builds, and its Cancel has to stay clickable.
constexpr bool WaitsForBuilds(uint8_t flags) {
  if (flags & (BuildAware | UiAction))
    return false;
  // An edit that queues behind the build, and answers when it lands
  // (BuildWait, AssemblySolveWait).
  return !((flags & Deferrable) && !(flags & ReadOnly));
}

// A receipt on the wire. Attached by every RPC that returns a VERDICT, so a
// caller cannot mistake "could not check" for "clean" (core/Receipt.h).
//
// `standing` is the roll-up and `summary` says it in words, because a caller
// who reads neither the claims nor the flags still sees UNVERIFIED in the one
// field they do read.
inline Receipt ReceiptOf(const receipt::Receipt& r) {
  Receipt out;
  for (const receipt::Claim& c : r.Claims()) {
    ReceiptClaim& j = out.claims.emplace_back();
    j.claim = c.name;
    j.verdict = receipt::ToString(c.verdict);
    j.basis = receipt::ToString(c.basis);
    j.oracle = {c.oracle.id, c.oracle.version};
    j.value = c.value;
    if (!c.unit.empty())
      j.unit = c.unit;
    if (!c.note.empty())
      j.note = c.note;
  }
  out.schema = receipt::kSchema;
  out.standing = receipt::ToString(r.Roll());
  out.summary = receipt::Summary(r);
  return out;
}

// `n` numbers out of a parameter, refused with what it was when it is not:
// "'position' must be [x, y, z] (3 numbers); got []". The hand-rolled
// `v.at(2).get<double>()` it replaces fell over with nlohmann's "array index
// 2 is out of range", labelled internal (hostile_params_smoke).
inline std::vector<double> NumbersParam(const nlohmann::json& v, size_t n,
                                        const std::string& what,
                                        const char* shape) {
  bool ok = v.is_array() && v.size() == n;
  for (size_t i = 0; ok && i < n; i++)
    ok = v[i].is_number();
  if (!ok) {
    std::string got = v.dump();
    if (got.size() > 80)
      got = got.substr(0, 77) + "...";
    throw std::runtime_error("'" + what + "' must be " + shape + " (" +
                             std::to_string(n) + " numbers); got " + got);
  }
  std::vector<double> out(n);
  for (size_t i = 0; i < n; i++)
    out[i] = v[i].get<double>();
  return out;
}
inline glm::dvec3 Vec3Param(const nlohmann::json& v, const std::string& what) {
  const std::vector<double> x = NumbersParam(v, 3, what, "[x, y, z]");
  return {x[0], x[1], x[2]};
}
inline glm::dvec2 Vec2Param(const nlohmann::json& v, const std::string& what) {
  const std::vector<double> x = NumbersParam(v, 2, what, "[x, y]");
  return {x[0], x[1]};
}
// [x, y, z, w], as the occurrence schema writes a quaternion.
inline glm::dquat QuatParam(const nlohmann::json& v, const std::string& what) {
  const std::vector<double> x = NumbersParam(v, 4, what, "[x, y, z, w]");
  return glm::dquat(x[3], x[0], x[1], x[2]);
}

// A number a method sets: `<key>` (a number, or -- the older spelling --
// an expression text) and `<key>_expr`, both marked read, through
// ReadExprParam (docs/scripting/rpc.md#numbers-that-take-an-expression).
// False when neither came.
inline bool ExprParam(const RpcParams& p, const std::string& key,
                      ExprValue& v) {
  const bool hasKey = p.contains(key);
  const bool hasExpr = p.contains(key + "_expr");
  if (!hasKey && !hasExpr)
    return false;
  nlohmann::json both = nlohmann::json::object();
  if (hasKey)
    both[key] = p.at(key);
  if (hasExpr)
    both[key + "_expr"] = p.at(key + "_expr");
  return ReadExprParam(both, key, v);
}

// The same, and a text that came is evaluated NOW over `symbols` -- the
// scope the document it lands in reads -- into the value, so a call that
// names a variable the scope does not have is refused naming the key before
// anything changes (docs/scripting/rpc.md#numbers-that-take-an-expression).
inline bool ExprParam(const RpcParams& p, const std::string& key, ExprValue& v,
                      const SymbolTable& symbols) {
  if (!ExprParam(p, key, v))
    return false;
  if (v.Bound()) {
    std::string why;
    if (!EvaluateSlot(ExprSlot(v, ExprQuantity::Other, key), symbols, &why))
      throw std::runtime_error(key + "_expr '" + v.expr + "': " + why);
  }
  return true;
}

// A {feature_id, element} reference out of a parameter, refused with what it
// was when it is not one (`r.at("feature_id")` on {} fell over as internal).
inline std::pair<uint64_t, std::string> ElementParam(const nlohmann::json& r,
                                                     const std::string& what) {
  if (!r.is_object() || !r.contains("feature_id") || !r.contains("element") ||
      !r.at("feature_id").is_number_unsigned() ||
      !r.at("element").is_string()) {
    std::string got = r.dump();
    if (got.size() > 80)
      got = got.substr(0, 77) + "...";
    throw std::runtime_error("'" + what +
                             "' is {feature_id, element}: a face or an edge "
                             "as list_elements names it; got " +
                             got);
  }
  return {r.at("feature_id").get<uint64_t>(),
          r.at("element").get<std::string>()};
}

inline nlohmann::json Vec3ToJson(const glm::dvec3& v) {
  return nlohmann::json::array({v.x, v.y, v.z});
}

// WHERE an overlap is, in the one vocabulary every clash report speaks —
// `interference` (named pair and sweep), `contact_report` and
// `run_motion_study`: the intersection solid's volume-weighted centre and
// its world bounds, in millimetres. A pair of names is a guessing game on an
// assembly carrying eight of each; the standing sweep on the PES pump took
// both occurrences' boxes to find one.
inline void AddOverlapSite(nlohmann::json& j, const glm::dvec3& centroid,
                           const glm::dvec3& lo, const glm::dvec3& hi) {
  j["centroid_mm"] = {centroid.x, centroid.y, centroid.z};
  j["bbox_min_mm"] = {lo.x, lo.y, lo.z};
  j["bbox_max_mm"] = {hi.x, hi.y, hi.z};
}

// All a MESH check knows of where: the region the two sides' world boxes
// share, which holds the overlap somewhere inside it. Named for what it is,
// so it cannot be read as the overlap's own bounds.
inline void AddOverlapBound(nlohmann::json& j, const glm::dvec3& lo,
                            const glm::dvec3& hi) {
  j["within_min_mm"] = {lo.x, lo.y, lo.z};
  j["within_max_mm"] = {hi.x, hi.y, hi.z};
}

// Decision-complete identity errors (error-audit round): the first
// rejection carries the measured state and the known vocabulary, so the
// correction needs no discovery round-trip.
inline std::string KnownList(const std::vector<std::string>& known,
                             size_t cap = 10) {
  if (known.empty())
    return "none exist yet";
  std::string out;
  const size_t shown = std::min(known.size(), cap);
  for (size_t i = 0; i < shown; i++)
    out += (i ? ", " : "") + known[i];
  if (known.size() > shown)
    out += ", +" + std::to_string(known.size() - shown) + " more";
  return out;
}

// A name names ONE thing (docs/scripting/rpc.md#a-name-names-one-thing):
// the element of `items` called `name`, nullptr when none. When several are
// called it the call is refused, naming each one's id, rather than taking
// the first or the last -- an occurrence placed twice, a mate left "Mate",
// two configurations given one name are all ordinary, and the one a loop
// happened to stop at is plausible and wrong. `what` names the parameter.
//
// An OCCURRENCE is also named by its id as text ("4"), as a path into a
// sub-assembly names each of its steps ("2/28"), when none has that name.
template <class Range, class NameOf, class IdOf>
auto UniqueNamed(Range& items, const std::string& name, const std::string& what,
                 NameOf nameOf, IdOf idOf) -> decltype(&*std::begin(items)) {
  decltype(&*std::begin(items)) found = nullptr;
  std::vector<std::string> ids;
  for (auto& item : items)
    if (nameOf(item) == name) {
      if (!found)
        found = &item;
      ids.push_back(std::to_string(idOf(item)));
    }
  if (ids.size() > 1)
    throw std::runtime_error(what + ": " + std::to_string(ids.size()) +
                             " are named '" + name + "' (ids " +
                             KnownList(ids, ids.size()) +
                             "), so the name does not say which: pass the id");
  using Item = std::remove_cvref_t<decltype(*std::begin(items))>;
  if constexpr (std::is_same_v<Item, Occurrence>)
    if (!found && !name.empty() &&
        name.find_first_not_of("0123456789") == std::string::npos)
      for (auto& item : items)
        if (std::to_string(idOf(item)) == name)
          return &item;
  return found;
}

// A part's bodies named by the caller, as body names or creating-feature ids
// (partmeasure::ResolveBodies, in core so a design sweep's worker reads a
// section_area requirement the way the RPC does).
inline std::set<uint64_t> ResolvePartBodies(const Document& doc,
                                            const nlohmann::json& list,
                                            const char* what) {
  return partmeasure::ResolveBodies(doc, list, what);
}

// An integer parameter: a whole number in [lo, hi], else refused naming the
// value given. `.get<int>()` narrows instead: 2^64 arrives as a double and
// came out INT_MIN, so compare_geometry {a: 2^64} was refused as "body index
// -2147483648 out of range" (hostile_params_smoke), and an integer past 2^31
// wraps to a small one -- a valid index nobody asked for. A double that is a
// whole number (3.0) is that number; 1.5 is refused, not rounded.
inline int IntParam(const nlohmann::json& v, const std::string& what,
                    long long lo = std::numeric_limits<int>::min(),
                    long long hi = std::numeric_limits<int>::max()) {
  bool ok = false;
  long long n = 0;
  if (v.is_number_unsigned()) {
    const uint64_t u = v.get<uint64_t>();
    ok = u <= static_cast<uint64_t>(std::numeric_limits<long long>::max());
    n = ok ? static_cast<long long>(u) : 0;
  } else if (v.is_number_integer()) {
    ok = true;
    n = v.get<long long>();
  } else if (v.is_number_float()) {
    const double d = v.get<double>();
    ok = std::isfinite(d) && d == std::floor(d) && d >= -9.0e18 && d <= 9.0e18;
    n = ok ? static_cast<long long>(d) : 0;
  }
  if (!ok || n < lo || n > hi) {
    const bool full = lo == std::numeric_limits<int>::min() &&
                      hi == std::numeric_limits<int>::max();
    throw std::runtime_error(
        what + " is a whole number" +
        (full ? std::string(" that fits 32 bits")
              : " from " + std::to_string(lo) + " to " + std::to_string(hi)) +
        "; got " + v.dump());
  }
  return static_cast<int>(n);
}

inline std::string IndexError(const char* what, long long given, size_t count,
                              const char* discovery) {
  std::string msg = std::string(what) + " index " + std::to_string(given) +
                    " out of range — there " + (count == 1 ? "is " : "are ") +
                    std::to_string(count) + (count == 1 ? " " : " ") + what +
                    (count == 1 ? "" : "s");
  if (count > 0)
    msg += " (0.." + std::to_string(count - 1) + ")";
  return msg + "; " + discovery;
}

// Compact regeneration outcome, appended as "regen" to every mutating RPC's
// response (and merged into get_state's regen block) so clients learn about
// failures from the call that caused them instead of having to poll:
//   {"ok": bool, "failed": [{"index", "name", "error",
//                            "after_earlier_failure"?}, ...],
//    "warnings": [{"index", "name", "warning"}, ...],
//    "owners"?: [{"owner", "error"}, ...]}
// `ok` reflects errors only — a warning means the feature built a valid
// result that is likely not what was intended (the silent no-op cut), and
// scripts should surface it without treating the edit as failed.
// Computed from the features' transient error state — regeneration has always
// completed synchronously by the time a handler builds its response.
// V2 digest: per-body kernel numbers (volume, bbox, disjoint-solid count)
// attached to every geometry-mutating response — the "measure" rung of the
// execute -> measure -> render loop, without a follow-up RPC. Bodies key on
// created_by (stable across regeneration) so DigestDeltaJson can say what an
// edit actually did: net volume change, bodies added, bodies removed. A
// zero-delta add/cut or a body that silently split into two lumps is visible
// in the same call that caused it.
inline std::vector<DigestBody> BodyDigestOf(const Document& doc) {
  std::vector<DigestBody> out;
  for (const Body& b : doc.GetBodies()) {
    glm::dvec3 mn(0.0), mx(0.0);
    // The MEASURED box, as get_state's: memoized on the shape, so each
    // body pays it once per regeneration (BodyBounds, get_state).
    BodyBounds(b, mn, mx, /*tight=*/true);
    DigestBody& d = out.emplace_back();
    d.name = b.name;
    d.created_by = b.createdBy;
    d.bbox_min = Xyz(mn);
    d.bbox_max = Xyz(mx);
    if (b.IsMesh()) {
      // A mesh body (docs/interchange/README.md#mesh-bodies): its triangles'
      // volume when they close, 0 when they do not -- and it says which.
      const bool closed = b.mesh->Closed();
      d.volume_mm3 = closed ? b.mesh->Volume() : 0.0;
      d.solids = 0;
      d.mesh = DigestMesh{b.mesh->triangles.size(), closed};
      continue;
    }
    d.volume_mm3 = b.shape.Volume();
    d.solids = b.shape.SolidCount();
  }
  return out;
}

inline nlohmann::json BodyDigestJson(const Document& doc) {
  nlohmann::json arr = nlohmann::json::array();
  for (const DigestBody& d : BodyDigestOf(doc))
    arr.push_back(Answer(d));
  return arr;
}

inline nlohmann::json DigestDeltaJson(const nlohmann::json& before,
                                      const nlohmann::json& after) {
  auto total = [](const nlohmann::json& bodies) {
    double v = 0.0;
    for (const auto& b : bodies)
      v += b.at("volume_mm3").get<double>();
    return v;
  };
  auto names = [](const nlohmann::json& bodies) {
    std::map<uint64_t, std::string> out;
    for (const auto& b : bodies)
      out[b.at("created_by").get<uint64_t>()] = b.at("name").get<std::string>();
    return out;
  };
  const auto pre = names(before), post = names(after);
  nlohmann::json added = nlohmann::json::array(),
                 removed = nlohmann::json::array();
  for (const auto& [id, name] : post)
    if (pre.find(id) == pre.end())
      added.push_back(name);
  for (const auto& [id, name] : pre)
    if (post.find(id) == post.end())
      removed.push_back(name);
  return {{"volume_mm3", total(after) - total(before)},
          {"added", std::move(added)},
          {"removed", std::move(removed)}};
}

// The digest as a struct-backed answer carries it: the bodies now, and the
// delta against `before` (BodyDigestJson of the document before the edit).
// A digest that would measure many bodies at once on the frame -- the open
// of a part imported from a whole car (4096 bodies) held it 40 s for their
// volumes and boxes -- is DEFERRED when the pump allows it: the answer goes
// out parked once a `body-measures` job has taken them off the frame, its
// digest computed then from the memos
// (docs/ui/long-operations.md#body-measures).
// True when this digest is deferred; the caller leaves it empty. Defined
// in RemoteUiActions.cpp, beside the pump.
bool DeferDigest(const Document& doc, const nlohmann::json& before);

inline Digest DigestOf(const nlohmann::json& before, const Document& doc) {
  Digest out;
  if (DeferDigest(doc, before))
    return out;
  out.bodies = BodyDigestOf(doc);
  nlohmann::json after = nlohmann::json::array();
  for (const DigestBody& d : out.bodies)
    after.push_back(Answer(d));
  const nlohmann::json delta = DigestDeltaJson(before, after);
  out.delta.volume_mm3 = delta.at("volume_mm3").get<double>();
  out.delta.added = delta.at("added").get<std::vector<std::string>>();
  out.delta.removed = delta.at("removed").get<std::vector<std::string>>();
  return out;
}

// Digest + delta in the shape mutating handlers attach: capture
// BodyDigestJson(doc) BEFORE the edit, pass it here after.
inline nlohmann::json DigestJson(const nlohmann::json& before,
                                 const Document& doc) {
  if (DeferDigest(doc, before))
    return {{"bodies", nlohmann::json::array()},
            {"delta",
             {{"volume_mm3", 0.0},
              {"added", nlohmann::json::array()},
              {"removed", nlohmann::json::array()}}}};
  nlohmann::json bodies = BodyDigestJson(doc);
  nlohmann::json delta = DigestDeltaJson(before, bodies);
  return {{"bodies", std::move(bodies)}, {"delta", std::move(delta)}};
}

// Attach the regeneration summary to a response. The `doc` guard is why this
// is a helper rather than a bare assignment: an assembly or drawing tab has no
// active PART document, so a handler reachable from those tabs must not
// dereference one — and the handlers that forgot the guard were not the
// problem, the ones that forgot the whole block were.
//
// The gap this closes: `undo` and `set_active_configuration` used to return a
// success with a plausible body count and volume while a feature had actually
// failed — for a 20 mm box whose fillet broke, the reported volume was exactly
// 20^3, i.e. the UNFILLETED box. Nothing in the response said so, so a script
// built its next edit on a broken model. `regen.ok` is now in the response
// that caused the failure, which is the contract this header already
// described.
//
// And the bodies' `digest` beside it, against `before` (BodyDigestJson of the
// document before the edit; an empty array where the call replaced the
// document): a response that says the part regenerated says what it built.
// The workflow prompt promises a digest on every mutating call, and
// `set_variable` -- the call that most often moves geometry -- answered
// without one. tests/rpc_digest_gate.py fails a handler that answers `regen`
// without `digest`.
inline void AttachRegen(nlohmann::json& out, const Document* doc,
                        const nlohmann::json& before);

// A feature's build state as `regen.unbuilt` and get_state's per-feature
// `build` say it; null for a built one.
inline const char* BuildStateName(Document::BuildState s) {
  switch (s) {
  case Document::BuildState::Built:
    return nullptr;
  case Document::BuildState::Building:
    return "building";
  case Document::BuildState::Waiting:
    return "waiting";
  case Document::BuildState::Cancelled:
    return "cancelled";
  }
  return nullptr;
}

// A FitHint as `regen.failed[].fits` and the refusal's diagnostic carry it:
// {param, asked_mm, fits_mm (null: nothing built), fails_mm?} for a length
// or the same in `_deg` for an angle, side, basis, element?, stopped?.
inline FitHintRow FitHintOf(const FitHint& h) {
  FitHintRow j;
  j.param = h.param;
  j.side = h.side;
  j.basis = h.basis;
  remote::Nullable<double> fits;
  fits = h.fitsMm;
  if (h.unit == "deg") {
    j.asked_deg = h.askedMm;
    j.fits_deg = fits;
    j.fails_deg = h.failsMm;
  } else {
    j.asked_mm = h.askedMm;
    j.fits_mm = fits;
    j.fails_mm = h.failsMm;
  }
  if (!h.element.empty())
    j.element = h.element;
  if (h.stopped)
    j.stopped = true;
  return j;
}
inline nlohmann::json FitHintJson(const FitHint& h) {
  return Answer(FitHintOf(h));
}

inline RegenSummary RegenSummaryOf(const Document& doc) {
  RegenSummary out;
  const auto& features = doc.GetFeatures();
  for (size_t i = 0; i < features.size(); i++) {
    const Feature* f = features[i].get();
    if (!f->GetWarning().empty())
      out.warnings.push_back({i, f->GetName(), f->GetWarning(), {}});
    // A face appearance whose face is gone (v164): the feature built fine,
    // but a face the caller painted is no longer painted — said here, in the
    // response to the edit that lost it, not left for a get_state poll.
    for (const std::string& name : f->UnresolvedFaceLooks())
      out.warnings.push_back(
          {i, f->GetName(),
           "face appearance on '" + name +
               "' names no face of its body any more; it is "
               "kept, unpainted — clear it with set_appearance "
               "{feature_id, element} or repaint another face",
           name});
    if (f->GetError().empty())
      continue;
    RegenFailed& entry = out.failed.emplace_back();
    entry.index = i;
    entry.name = f->GetName();
    entry.error = f->GetError();
    if (f->ErrorAfterEarlierFailure())
      entry.after_earlier_failure = true;
    // The error was a fault the kernel's signal scope caught: the process
    // went on, but save and restart
    // (docs/modeling/README.md#a-caught-kernel-fault).
    if (doc.KernelFaulted(f->GetId()))
      entry.kernel_fault = true;
    // A size that does not fit, and the one that does
    // (docs/scripting/rpc.md#what-a-response-carries).
    if (const auto& fit = f->GetFitHint())
      entry.fits = FitHintOf(*fit);
  }
  // A heavy feature building off the frame, or whose build was cancelled,
  // and every feature after it: not built, so not ok -- the bodies are those
  // before it (docs/ui/long-operations.md#heavy-features).
  std::vector<RegenUnbuilt> unbuilt;
  if (doc.HasUnbuilt())
    for (size_t i = 0; i < features.size(); i++) {
      const char* state =
          BuildStateName(doc.BuildStateOf(features[i]->GetId()));
      if (state == nullptr)
        continue;
      unbuilt.push_back({i, features[i]->GetName(), state});
    }
  // The part's numbers outside its features -- the sheet-metal and tube
  // rules, a tolerance's limits -- whose expressions do not stand: each keeps
  // its last good value, and the call that caused it says so
  // (docs/variables/README.md#numbers-that-are-expressions).
  std::vector<RegenOwner> owners;
  for (const DocumentExprProblem& pr : doc.ExprProblems())
    owners.push_back({pr.owner, pr.error});
  out.ok = out.failed.empty() && unbuilt.empty() && owners.empty();
  if (!owners.empty())
    out.owners = std::move(owners);
  if (!unbuilt.empty())
    out.unbuilt = std::move(unbuilt);
  return out;
}

inline void AttachRegen(nlohmann::json& out, const Document* doc,
                        const nlohmann::json& before) {
  if (doc == nullptr)
    return;
  out["regen"] = Answer(RegenSummaryOf(*doc));
  out["digest"] = DigestJson(before, *doc);
}

// AttachRegen for a struct-backed answer: `out.regen` and `out.digest` (a
// PartEdit's, or any struct with the two) of `doc`, against `before`
// (BodyDigestJson of the document before the edit). With a null `doc` -- a
// call on a tab with no part -- both are left as they are, which a
// ProjectEdit's optional members leave absent.
template <class T>
void SetRegen(T& out, const Document* doc, const nlohmann::json& before) {
  if (doc == nullptr)
    return;
  out.regen = RegenSummaryOf(*doc);
  out.digest = DigestOf(before, *doc);
}
template <class T>
void SetRegen(T& out, const Document& doc, const nlohmann::json& before) {
  SetRegen(out, &doc, before);
}

// BodyDigestJson of `doc`, or an empty array when there is none (an assembly
// or drawing tab): the `before` a handler reachable from any tab captures.
inline nlohmann::json BodyDigestOf(const Document* doc) {
  return doc != nullptr ? BodyDigestJson(*doc) : nlohmann::json::array();
}

// The flags of a method, or 0 for one we do not know. Defined in
// RemoteDispatch.cpp, which owns the tables; RemoteUiActions.cpp asks it
// whether a method belongs on the ImGui queue.
uint8_t MethodFlagsOf(const std::string& method);
// Whether the dispatcher holds `method` while a part it may read builds a
// heavy feature (WaitsForBuilds); false for one we do not know, which the
// handler refuses.
bool MethodWaitsForBuilds(const std::string& method);

// The refusal of a NeedsRenderer method once the graphics device is lost
// (`reason` as AppState::RendererStatus::lostReason says it), and its
// diagnostic, code `device_lost` (docs/scripting/rpc.md#structured-errors).
inline std::string DeviceLostMessage(const std::string& method,
                                     const std::string& reason) {
  return method + " is refused: device_lost — the graphics device was lost (" +
         reason +
         "), so nothing renders until Loböle restarts. The document is "
         "intact and every method that does not draw still answers.";
}
// The refusal of a NeedsRenderer method when there is no renderer to be had
// (a --headless instance whose bring-up failed, or LOBOLE_RENDERER=none),
// and its diagnostic, code `no_renderer`. `why` says what failed and what to
// install (gpuowners::EnsureStarted).
inline std::string NoRendererMessage(const std::string& method,
                                     const std::string& why) {
  return method + " is refused: no_renderer — " + why +
         " The document is intact and every method that does not draw "
         "still answers.";
}
inline nlohmann::json NoRendererDiagnostic(const std::string& method,
                                           const std::string& why) {
  return {{"operation", method},
          {"code", "no_renderer"},
          {"path", ""},
          {"expected", "a renderer (a Vulkan device, or Mesa's lavapipe)"},
          {"observed", why}};
}
// Bring the renderer up for a NeedsRenderer method (state.startRenderer);
// true when there is one. Defined in RemoteDispatch.cpp.
bool EnsureRenderer(ui::AppState& state, std::string* why);

inline nlohmann::json DeviceLostDiagnostic(const std::string& method,
                                           const std::string& reason) {
  return {{"operation", method},
          {"code", "device_lost"},
          {"path", ""},
          {"expected", "a working graphics device"},
          {"observed", reason}};
}

} // namespace remote
