// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// Routes in the app (docs/assemblies/routing.md): adding, changing and
// removing one, and keeping the part each writes in step with the assembly.
// The solve itself is core/RouteSolve.h; this is where its output becomes a
// part document (`the route part`).

#include "core/Occurrence.h"

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <glm/glm.hpp>

class Document;

namespace route {
struct Sites;
struct ClipShape;
} // namespace route

namespace ui {

struct AppState;

// The folder route parts are filed in, beside kStandardPartsFolder.
inline constexpr const char* kRoutesFolder = "Routes";

// What SyncRoutes did, for the answer of the call that caused it.
struct RouteSyncReport {
  int errored = 0; // routes left in error
  int written = 0; // route parts rewritten
  // given a run they had before at these keys (Route::recent), not solved
  int recalled = 0;
  // nothing solved: a heavy feature still builds, and the routes are solved
  // when it lands (PollDeferredRouteSolves)
  bool deferred = false;
};

// Every route of `asmDoc` (the assembly in slot `asmSlotId`) resolved
// where its occurrences now stand. A route whose key moved is solved and its
// part rewritten; one whose key did not costs a hash. A route that does not
// build is errored, naming why, and its part keeps the last good run. It
// never makes or deletes a tab (a batch could not take that back): a route
// whose part is missing is errored. Called after every solve of the active
// assembly and after an undo or redo of it. An assembly with no routes costs
// one empty test.
RouteSyncReport SyncRoutes(AppState& state, AssemblyDocument& asmDoc,
                           uint64_t asmSlotId);
// While one is alive, SyncRoutes leaves the routes it would build to a
// `route` job off the frame (docs/assemblies/routing.md#solving-off-the-frame)
// instead of building them in place: what a person's open does
// (StartOpenProject's adopt), so a project whose saved runs are stale does
// not stall the frame. The saved runs stay meanwhile. Not nested.
class RouteSolvesOffFrame {
public:
  RouteSolvesOffFrame();
  ~RouteSolvesOffFrame();
  RouteSolvesOffFrame(const RouteSolvesOffFrame&) = delete;
  RouteSolvesOffFrame& operator=(const RouteSolvesOffFrame&) = delete;
};

// While one is alive, the assembly's solve (SolveActiveAssembly) leaves the
// routes and openings as they are: for a caller that edits a route next,
// whose SetRoute solves them all where things then stand, so they are not
// solved twice -- once against a state the next step replaces. clip_route
// places its clips, then gives the run their stops. Not nested.
class RouteSyncHeld {
public:
  RouteSyncHeld();
  ~RouteSyncHeld();
  RouteSyncHeld(const RouteSyncHeld&) = delete;
  RouteSyncHeld& operator=(const RouteSyncHeld&) = delete;
};
[[nodiscard]] bool RouteSyncIsHeld();

// What a job's answers about the assembly's routes are computed against:
// the assembly in front (which one, and its version) and every document's
// version. One that lands on another is dropped (a `route` job) or refused
// (a `clip_route` one), and the clip sites found go with it.
[[nodiscard]] uint64_t RouteWorldStamp(AppState& state,
                                       const AssemblyDocument& asmDoc);

// The `route` job, if one runs: waits for it and applies what it solved, so
// what is asked next reads the routes current. Every RPC calls it first
// (RemoteServer::HandleSemantic), and so does every SyncRoutes that builds
// in place. Free when none runs.
void LandRouteSolves(AppState& state);
// Whether a `route` job runs, and how far it is: for the routes panel's bar.
[[nodiscard]] bool RouteSolvesRunning(const AppState& state);
// Whether an RPC of `method` lands a running `route` job before it is
// answered (HandleSemantic): all but the job's own status and cancel and the
// two the poll loops depend on. Such a call arriving while the job runs
// waits for it PARKED (docs/architecture.md#requests-that-wait), so the
// landing never joins the worker on the frame.
[[nodiscard]] bool LandsRouteSolves(const std::string& method);
// A SyncRoutes asked while a part still builds a heavy feature off the
// frame solves nothing (RouteSyncReport::deferred): the routes would be
// solved against bodies about to change. Once no part builds one, this
// solves every assembly that asked -- the one in front off the frame, any
// other in place. Called by PollFeatureBuilds.
void PollDeferredRouteSolves(AppState& state);
// Whether some assembly's route solve waits for heavy feature builds.
[[nodiscard]] bool RouteSolvesDeferred(const AppState& state);
// Whether the route solve of the assembly in slot `asmSlotId` waits for
// them.
[[nodiscard]] bool RouteSolveDeferred(const AppState& state,
                                      uint64_t asmSlotId);
// The part slots whose heavy feature build can change a route of `asmDoc`
// (docs/assemblies/routing.md#solving-off-the-frame): the parts placed by
// the occurrences its nodes name, and by every occurrence a mate, a
// relation or an attachment ties to one of those (what can move them) --
// every occurrence's when a route keeps a clearance -- with the parts those
// copy from (Derived and hole pattern links). Empty with no routes.
[[nodiscard]] std::set<uint64_t>
RouteInputParts(AppState& state, const AssemblyDocument& asmDoc);
// Whether one of RouteInputParts has a heavy feature waiting or building
// off the frame: SyncRoutes defers then, and only then.
[[nodiscard]] bool RouteInputsBuilding(AppState& state,
                                       const AssemblyDocument& asmDoc);
// Whether the routes of the assembly in slot `asmSlotId` would be answered
// from a run that is not current: its solve is deferred, or a part they read
// builds. AnyRoutesPending: of any assembly in the project.
[[nodiscard]] bool RoutesPending(AppState& state, uint64_t asmSlotId);
[[nodiscard]] bool AnyRoutesPending(AppState& state);
// Whether an RPC of `method` reads or edits routes (their runs, their
// parts, their checks): while the routes it reads are pending
// (RoutesPending), such a call waits PARKED until the builds land and the
// routes are solved (docs/architecture.md#requests-that-wait), rather than
// answer from the run before the edit. Which routes a call reads is the
// gate's (RemoteUiActions.cpp, WaitsForRouteBuilds): get_state only those
// of the route part it reads, if it reads one.
[[nodiscard]] bool ReadsRoutes(const std::string& method);
// How long the `route` job's worker holds before it solves (tests only;
// LOBOLE_TEST_ROUTE_MS in the environment), so a test can send a call while
// it runs.
void SetTestRouteHold(int ms);
// That hold, on a worker: until it is over, called off or `cancel` is set.
void HoldForTest(const std::atomic<bool>& cancel);

// ---- A route edit solved off the frame
// (docs/assemblies/routing.md#route-edits-off-the-frame)
//
// An edit that solves routes (SetRoute, AddRoute, InsertRouteNodes,
// PlaceClips) is run once as a trial: SyncRoutes and RouteBuildRefusal note
// what they would solve and solve nothing, and the assembly and its history
// are put back as they were. A `route_edit` job then solves those routes
// into the run store (route::RunStore), and the caller runs the edit again
// in place once it lands: every solve in it is then found in the store and
// builds nothing, so the answer is the one the edit gives in place. The
// edit is refused, changing nothing, when any document changed meanwhile.
struct RouteEditSolved; // what the job found: its builds that failed
struct RouteEditOutcome {
  uint64_t job = 0;
  uint64_t slot = 0, stamp = 0; // what the trial left (RouteWorldStamp)
  bool cancelled = false;
  std::string error; // the job fell over
  std::shared_ptr<const RouteEditSolved> solved;
};
using RouteEditDone = std::function<void(AppState&, const RouteEditOutcome&)>;
// Runs `trial` (the edit; it may throw or refuse) as a trial and starts the
// job over what it would solve; `done` is called on the main thread when
// the job ends, `owner` the RPC connection it dies with. 0 when there is
// nothing worth a job: the trial was refused, solved nothing, wrote a
// document, or the routes wait for a part's build -- then the caller makes
// the edit in place, as before.
uint64_t StartRouteEdit(AppState& state,
                        const std::function<void(AppState&)>& trial,
                        const std::string& label, RouteEditDone done,
                        uint64_t owner = 0);
// Whether a trial runs: an edit may stop once the routes it solves are
// asked for (PlaceClips, before its joints).
[[nodiscard]] bool RouteEditTrialRunning();
// Whether the documents are as the trial left them: the edit may land.
[[nodiscard]] bool RouteEditCurrent(AppState& state,
                                    const RouteEditOutcome& outcome);
// What a landing edit is refused with when they are not.
inline constexpr const char* kRouteEditOvertaken =
    "the document changed while the routes were solved off the frame, so "
    "nothing was changed: ask again";
// While one is alive, RouteBuildRefusal answers a run the job found does
// not build with the job's reason instead of building it again.
class LandingRouteEdit {
public:
  explicit LandingRouteEdit(const RouteEditOutcome& outcome);
  ~LandingRouteEdit();
  LandingRouteEdit(const LandingRouteEdit&) = delete;
  LandingRouteEdit& operator=(const LandingRouteEdit&) = delete;
};
// Whether a `route_edit` job runs: for the Routes section's bar.
[[nodiscard]] bool RouteEditsRunning(const AppState& state);
// A GUI edit off the frame: `edit` (returns "" or why it is refused) is
// run in place once its routes are solved -- `landing` then the job's
// outcome, else null (the trial, or at once when StartRouteEdit starts no
// job) -- and `after` told what it answered (`why` empty: done).
using RouteEditFn =
    std::function<std::string(AppState&, const RouteEditOutcome* landing)>;
void EditRoutesOffFrame(
    AppState& state, const std::string& label, RouteEditFn edit,
    std::function<void(AppState&, const std::string& why)> after);

// After an undo or redo of the assembly: makes again the part of a route
// the step brought back, and deletes (SweepRouteOrphans) the part of one it
// took away. The solve that follows writes the runs.
void RestoreRouteParts(AppState& state, AssemblyDocument& asmDoc,
                       uint64_t asmSlotId);
// Deletes the route parts of assembly `asmSlotId` whose route it no longer
// has: what an undo of add_route or a redo of remove_route leaves.
void SweepRouteOrphans(AppState& state, const AssemblyDocument& asmDoc,
                       uint64_t asmSlotId);

// The section and the solve of `r` against the active assembly as it stands,
// on a copy: "" when it builds, else why not. What add_route and set_route
// refuse on, before anything changes.
std::string RouteBuildRefusal(AppState& state, const Route& r);

// Adds `r` to the active assembly: one undo step, its part made in the
// Routes folder and placed fixed at the assembly's origin, then solved.
// Refused (0, `error` filled) when it does not build here.
uint64_t AddRoute(AppState& state, Route r, std::string* error);
// Replaces route `id`'s definition (its part and occurrence are kept).
bool SetRoute(AppState& state, uint64_t id, Route r, std::string* error);
// Inserts `node` into route `id`: after the node `after` (its id) when
// given, else where it falls along the solved centreline (by arc length,
// between the ends: an end stays an end). The node takes the next free id.
// Refused, changing nothing, as SetRoute is. Returns the new node's id, 0
// with `error`.
uint64_t InsertRouteNode(AppState& state, uint64_t id, RouteNode node,
                         std::optional<uint64_t> after, std::string* error);
// The same for several at once, in one step and one solve: each where it
// falls along the run as it is (after `after`, one behind the other). All of
// them or none; the new nodes' ids in the order given.
std::vector<uint64_t> InsertRouteNodes(AppState& state, uint64_t id,
                                       std::vector<RouteNode> nodes,
                                       std::optional<uint64_t> after,
                                       std::string* error);
// Removes node `node` from route `id`. A chain closes over it; in a tree a
// node in a run's middle (it has two segments) has them joined into one.
// Refused, changing nothing: a run of two nodes (it needs its ends), a
// tree's end or breakout (set_route its `segments`), a node a wire ends at,
// and whatever SetRoute refuses (a via left as an end).
bool RemoveRouteNode(AppState& state, uint64_t id, uint64_t node,
                     std::string* error);
// Moves node `node` of a chain to where node `onto` stands: `onto` and what
// lay between make room, so a node dragged down a list lands after the one
// it is dropped on and one dragged up before it. Refused for a tree (its
// order is its `segments`) and as SetRoute refuses.
bool MoveRouteNode(AppState& state, uint64_t id, uint64_t node, uint64_t onto,
                   std::string* error);
// ---- Clip sites (docs/assemblies/routing.md#clip-sites)

// A clip (or a spacer) as a part: its bore Frame (the run passes along its
// Z; its route block's bore), its `seat` Frame (origin on the face it is
// fixed by, Z out of that face toward what it is fixed to) and, to bolt it,
// its `bolt` Frame (origin where the head bears, Z along the bolt). A
// spacer names only `frame`: its face against the surface, Z toward the
// clip.
struct ClipPart {
  uint64_t partId = 0;
  uint64_t frameId = 0;
  uint64_t seatId = 0;
  uint64_t boltId = 0;
};
// The clip's shape read off its part: reach (the bore's axis to the seat's
// plane), width (its box along the bore), bore, stub, mesh. "" or why not.
std::string ReadClipShape(AppState& state, const ClipPart& clip,
                          route::ClipShape& out);

// What route_clip_sites asks: the route (in the assembly in front), the
// occurrence paths a clip may be fixed to, the spacing (unset: the route's
// max_unsupported_mm), the clip -- a part, or reach and width stated -- the
// bodies its clip keeps clear of (unset: every body but the one it sits
// on), the stand-off allowed (unset: the clip's reach), and a motion study
// to score the sites over. With a `spacer` (its part and the Frame on its
// face against the surface, Z toward the clip) a place that stands off is
// one only where the spacer fills it, clear of the same bodies.
struct ClipSiteAsk {
  uint64_t route = 0;
  std::vector<std::vector<uint64_t>> on;
  std::optional<double> spacingMm;
  std::optional<uint64_t> from, to;
  std::optional<ClipPart> clip;
  std::optional<double> reachMm, widthMm, boreMm, maxStandOffMm;
  std::optional<std::vector<std::vector<uint64_t>>> keepClear;
  std::optional<ClipPart> spacer;
  std::optional<uint64_t> study;
};
// The sites, read only: false with `why` when refused (no spacing, no
// solved run, a stale study, a clip that is not one).
bool FindRouteClipSites(AppState& state, const ClipSiteAsk& ask,
                        route::Sites& out, std::string* why);

// What clip_route asks: the sites -- each a point near the run and the
// occurrence path of the body it is fixed to, as route_clip_sites answers
// them -- or, with none, the sites `search` chooses; in `search` the clip
// part (with `seat`) and a spacer for a site that stands off; a bolt to
// fasten each clip through its `bolt` frame (fit_fastener {through}) instead
// of a clip joint.
struct ClipRouteAsk {
  ClipSiteAsk search;
  struct Site {
    glm::dvec3 atMm{0.0};
    std::vector<uint64_t> on;
    // the body of `on`'s part it sits on (its index); unset, the one body
    // under `on` that holds the clip there
    std::optional<size_t> body;
  };
  std::vector<Site> sites;
  struct Fasten {
    std::string size;
    std::string standard = "iso4762";
  };
  std::optional<Fasten> fasten;
  bool dryRun = false;
};
struct ClipPlaced {
  glm::dvec3 atMm{0.0};
  double sMm = 0.0;
  std::string on;
  double standOffMm = 0.0;
  glm::dmat4 clipAt{1.0};   // the clip occurrence's placement
  glm::dmat4 spacerAt{1.0}; // the spacer's, when it has one
  uint64_t clip = 0, spacer = 0, node = 0;
  std::vector<uint64_t> mates;     // the joints (or the bolt's mates)
  std::vector<uint64_t> fasteners; // the bolt's occurrences
};
// Places a clip at each site: an occurrence of the clip part with its bore
// on the run and its seat on the surface (on a spacer, when it stands off),
// the route's stop inserted there (insert_route_node), and a `clip` joint
// mate where they touch -- or, with `fasten`, a bolt through its `bolt`
// frame. One undo step; refused whole, changing nothing, when any site is.
// `out` holds what was (or, dry, would be) placed. In place; off the frame
// it is StartClipPlan's (ui/RouteClips.h).
bool ClipRoute(AppState& state, const ClipRouteAsk& ask,
               std::vector<ClipPlaced>& out, std::string* why);

// Removes route `id`, its occurrence and its part.
bool RemoveRoute(AppState& state, uint64_t id, std::string* error);

// The route a part is the output of, as "route 'Line' (id 7) in assembly
// 'Car'", or "" when it is a part of its own.
std::string RouteOwnerLabel(const AppState& state, const Document& part);
// The route `part` is the output of, null for a part of its own (or one
// whose assembly or route is gone): what the BOM reads a length from.
const Route* RouteOfPart(const AppState& state, const Document& part);
// Whether the slot `partId` holds a route part.
bool IsRoutePart(AppState& state, uint64_t partId);

// The routes of every assembly whose stops name a frame of `part` that no
// longer resolves there: {assembly name, route, error} for the answer of the
// part edit that broke them (docs/assemblies/routing.md#errors).
struct BrokenRoute {
  std::string assembly;
  uint64_t route = 0;
  std::string name;
  std::string error;
};
std::vector<BrokenRoute> RoutesBrokenBy(AppState& state, const Document& part);

} // namespace ui
