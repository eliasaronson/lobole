// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// Routes in the viewport (docs/assemblies/routing.md#in-the-gui): the Route
// command, its port glyphs and the port-to-port drag that makes a run, the
// via handles, a clip dropped onto a run, and the live re-route while an
// occurrence or a via is dragged. The route edits themselves are
// ui/RouteActions.h; the panel section is ui/RoutePanel.h.
//
// Direct manipulation, not a pick sequence: press on a port and release on
// another, and the run is made with defaults derived from the port's bore.

#include "core/Occurrence.h"
#include "core/Route.h"

#include <glm/glm.hpp>

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

struct PrimVertex;
struct Ray;

namespace route {
class Leaves; // core/RouteField.h
}

namespace ui {

struct AppState;
class RouteLiveSolver; // ui/RouteLive.h

// A Frame of a part placed in the active assembly, where it stands: what a
// route may stop on. Any Frame can be; one with a route block knows its
// bore.
struct RoutePort {
  Connector at;      // {occurrence, inner path, frame}
  std::string label; // "Pump: outlet"
  glm::dvec3 origin{0.0};
  glm::dvec3 z{0.0, 0.0, 1.0};
  std::optional<double> boreMm; // the frame's route block's bore
};

// The Frames of every part placed in the active assembly (into placed
// sub-assemblies too), where they stand now: each part's own and those its
// Template instances publish, labelled "Pump: Barb / seat"
// (docs/modeling/templates.md#published-frames). Route parts have none.
std::vector<RoutePort> ActiveRoutePorts(AppState& state);

// Why Frames a placed part carries are not ports: one line per Template
// instance that publishes none now (suppressed, or did not build), "Pump:
// Template instance 'Barb' is suppressed, and publishes nothing ('seat' not
// ports)". What the Route window shows under its count.
std::vector<std::string> UnofferedPortNotes(AppState& state);
// The same for the mate tool: "... ('seat' not connectors)", listed again
// when the assembly or a part changes (docs/assemblies/README.md#gui).
const std::vector<std::string>& UnofferedConnectorNotes(AppState& state);
// Both, `role` the word for what the Frames are not ("ports").
std::vector<std::string> UnofferedFrameNotes(AppState& state,
                                             const std::string& role);

// The library type a new run of `kind` takes from a port of bore `boreMm`
// (docs/ui/tool-sessions.md#defaults-and-refusals): the entries of that kind
// whose outside diameter passes the bore; of those, `lastUsed` when it is
// one, else the largest -- the closest fit. nullopt with `why` when no entry
// fits ("no hose type fits a 6.0 mm bore: add one (add_route_type)").
std::optional<std::string>
RouteTypeForBore(const std::vector<route::RouteType>& project, RouteKind kind,
                 double boreMm, const std::string& lastUsed, std::string* why);

// How a port is drawn (docs/assemblies/routing.md#in-the-gui). A car has a
// hundred ports with a bore, so a port is a DOT until it is aimed at: within
// a few glyph lengths of the cursor it is an ARROW along its Z, which is the
// form that is grabbed. While a run is dragged out, a port it would fit is a
// TARGET (the dot, ringed). A frame without a bore is hidden until it is
// aimed at. Every size is pixels at the port's own depth, from the font.
enum class PortGlyph : uint8_t { Hidden, Dot, Target, Arrow };
// The length of a port's arrow where it stands, in the model's units: a
// fixed number of pixels at the port's depth. 0 behind the camera.
float RoutePortArrowLength(const AppState& state, const RoutePort& port);

// The slack a new hose or cable is made with: 5 % longer than taut.
inline constexpr double kNewRouteSlackPct = 5.0;

// What the port-to-port drag makes: a run of the session's kind from `from`
// through `vias` to `to`, its type from the bore of `from` (else of `to`),
// slack 5 % on a hose or cable. Refused (0 and why, nothing changed) when
// neither frame has a bore, when no type fits it, or when the run does not
// build -- the same refusal add_route gives. One undo step, its solve off
// the frame: `made` is told the new route's id once it lands.
using MadeRoute =
    std::function<void(AppState&, uint64_t id, const std::string& why)>;
void MakeRouteBetween(AppState& state, const RoutePort& from,
                      const std::vector<RouteNode>& vias, const RoutePort& to,
                      MadeRoute made);

// The session: open while the Route command is on.
struct RouteSession {
  bool open = false;
  RouteKind kind = RouteKind::Hose;
  // The drag makes a spring instead of a run
  // (docs/assemblies/README.md#springs-in-the-gui): released on a port, a
  // spring between the two Frames; on a part, its end a point there.
  bool spring = false;
  // The type last made with, per kind: the default when it fits again.
  std::map<RouteKind, std::string> lastType;
  // What the last gesture did or why it was refused, shown in the tool
  // window until the next one.
  std::string message;
  bool refused = false;

  // The port-to-port drag. `held` while the button is down; after a via is
  // dropped, or after a click on a port without moving, the run follows
  // the cursor with the button up, and the next click lands it.
  struct PortDrag {
    bool active = false;
    bool held = false;
    RoutePort from;
    std::vector<RouteNode> vias;
    std::vector<glm::dvec3> viaWorld; // where each via stands
    glm::dvec3 cursor{0.0};
    int hoverPort = -1; // a port under the cursor, into `ports`
    bool moved = false;
    // The assembly's version when the drag began: an edit from elsewhere
    // (an undo, an RPC) drops the drag rather than land it on ports listed
    // for the document as it was.
    uint64_t asmVersion = 0;
  } drag;

  // A via handle being dragged: the route as it would be with the via where
  // the cursor puts it, committed (one set_route) on release.
  struct ViaDrag {
    bool active = false;
    uint64_t route = 0;
    uint64_t node = 0;
    glm::dvec3 world{0.0};       // where the via stands now
    glm::dvec3 planeNormal{0.0}; // the camera's, when no surface is hit
    Route working;
    // The assembly's version when the drag began. `working` is a copy of
    // the route as it was then: set after an undo or an RPC changed the
    // assembly under it, it would put that old route back over the change.
    uint64_t asmVersion = 0;
  } via;

  // The ports as last listed, and what they were listed for.
  std::vector<RoutePort> ports;
  std::vector<std::string> unoffered; // UnofferedPortNotes, listed with them
  uint64_t portsKey = 0;
  // How each was drawn in the last frame (`ports` order): what is published
  // as a handle (Arrow) and what the overlay draws (Dot, Target).
  std::vector<PortGlyph> glyphs;

  // The route the panel shows the details of.
  uint64_t selectedRoute = 0;

  // Find clip sites (docs/assemblies/routing.md#in-the-gui): the sites
  // found for one route, for the documents as they were (`stamp`,
  // RouteWorldStamp): each
  // drawn on the run as a ghost clip -- those at least a clip's width apart
  // -- the chosen ones solid; a click on one toggles it, and Place clips the
  // chosen (clip_route).
  struct ClipSites {
    uint64_t route = 0;
    uint64_t stamp = 0;
    uint64_t clipPart = 0, clipFrame = 0, clipSeat = 0;
    struct Site {
      glm::dvec3 at{0.0}, foot{0.0}, direction{0.0};
      std::vector<uint64_t> on;
      std::string onName;
      size_t body = 0; // of on's part
      double standOffMm = 0.0;
      size_t support = 0;
      bool chosen = false;
    };
    std::vector<Site> sites;
    std::vector<std::vector<uint64_t>> on; // what was searched
    size_t supports = 0, unsupported = 0;
    double widthMm = 0.0, boreMm = 0.0;
    std::string summary;
  } clipSites;
  // The panel's search running, by its job's id (0: none), and its route.
  uint64_t clipSearch = 0, clipSearchRoute = 0;
  // The clip part the panel's Find clip sites uses, per route; 0: the
  // default (ClipPartsFor's first).
  std::map<uint64_t, uint64_t> clipPartFor;
  // What the last panel edit was refused for, shown under the route.
  std::string panelMessage;
  // A check row clicked: its worst place, marked in the viewport.
  std::optional<glm::dvec3> marked;

  // Live re-route (docs/assemblies/routing.md#in-the-gui): while something
  // is dragged, each route whose input key moved is re-solved on a worker,
  // latest wins, and drawn as an overlay line; the sweep comes at release.
  struct Live {
    uint64_t shownKey = 0;      // the key `lines` were solved at
    uint64_t shownFieldKey = 0; // and the field's
    std::vector<std::vector<glm::dvec3>> lines; // per branch
    // keeping a clearance: the stretches nearer a body than it, the
    // steering points, the row's status
    std::vector<std::vector<glm::dvec3>> tooNear;
    std::vector<glm::dvec3> steered;
    std::string clearance;
    std::string error;
  };
  std::map<uint64_t, Live> live;
  // The document the live lines and the solves in flight are OF: the
  // project, the tab and the undo and redo depths, each by identity. A
  // change of any (another tab, another project, an undo under the drag)
  // drops them all, so a run solved for one document is never drawn over
  // another.
  struct LiveOwner {
    uint64_t project = 0, slot = 0;
    uint64_t undo = 0, redo = 0; // the top steps' stamps
    bool operator==(const LiveOwner&) const = default;
  } liveOwner;
  // The workers, made at the first solve asked. They end with the session:
  // its destructor joins them.
  std::shared_ptr<RouteLiveSolver> solver;
  // How many live solves finished, for a test to wait on, and each one's
  // time on its worker (the newest few hundred): what the p95 is read from.
  uint64_t liveSolves = 0;
  std::vector<double> liveSolveMs;
  // The bodies a route keeping a clearance is solved against while
  // something is dragged: flattened once a drag, placed again each frame
  // (route::Leaves::Repose). Main thread only.
  std::shared_ptr<route::Leaves> liveLeaves;
};

// The session, made on first use.
RouteSession& RouteSessionOf(AppState& state);
// Whether the Route command is on (false with no session yet).
[[nodiscard]] bool RouteToolOpen(const AppState& state);
void OpenRouteTool(AppState& state);
void CloseRouteTool(AppState& state);
// Back to nothing: what a test resets between cases, and what the app does
// before it tears down (the session's workers are joined here).
void ResetRouteSession(AppState& state);
// Another tab is in front: everything of the session that was about the
// document on screen goes -- a drag, the ports listed, the route selected,
// the live runs and their workers (joined) -- and what is the user's stays
// (the command on, the kind, the type last made with). Without it a run
// being drawn out of one assembly's port could be landed on another's.
void DetachRouteSession(AppState& state);

// Publishes the port glyphs (the Route command on) and the via handles (the
// command on, or a route selected in the panel) into
// AppState::viewportHandles (HandleOwner::Route).
void PublishRouteHandles(AppState& state);
// The viewport input of the Route command and the via handles: true when it
// took the mouse this frame. Called before the gizmo on an assembly tab.
bool HandleRouteInput(AppState& state, bool overViewport);
// Whether a route drag (a port drag or a via drag) is running.
[[nodiscard]] bool RouteDragActive(const AppState& state);

// Every frame: while an occurrence or a via is dragged, re-solves the
// routes whose input moved (off the frame) and takes in what finished;
// otherwise lets the live lines go.
void UpdateLiveRoutes(AppState& state);
// Whether the solve after a mate drag should leave the routes as they are:
// true while the gizmo drags, so a drag never sweeps
// (docs/assemblies/routing.md#in-the-gui).
[[nodiscard]] bool RoutesHeldForDrag(const AppState& state);

// The drag preview, the live lines, soft vias' balls and the marked check,
// on top of the model.
void AppendRouteOverlay(AppState& state, std::vector<PrimVertex>& out);

// After occurrence `occId` was dragged and released: each Frame of it that
// now lies on a run (within the run's diameter of its centreline) and is
// not already one of its stops joins that run as a clip, where it falls
// (insert_route_node). Folded into the drag's undo step. Returns how many
// it inserted; `why` gets a refusal.
int DropClipsOnRoutes(AppState& state, uint64_t occId, std::string* why);

// The parts that can be a clip on route `r`: each with a Frame whose route
// bore passes the run and another Frame square to it standing out from it
// (its seat), nearest bore first. Their frames, as ClipPart holds them.
struct ClipChoice {
  uint64_t part = 0, frame = 0, seat = 0;
  std::string name;
  double boreMm = 0.0;
};
std::vector<ClipChoice> ClipPartsFor(AppState& state, const Route& r);
// Finds the clip sites of route `id` with `clip` on every top-level
// occurrence but the route parts and the clip's own placements, off the
// frame (StartClipSiteSearch), into the session (`clipSites`) when it ends.
// False with `why` when none started.
bool FindClipSitesInPanel(AppState& state, uint64_t id, const ClipChoice& clip,
                          std::string* why);
// clip_route over the session's chosen sites: one undo step. False with
// `why`.
bool PlaceChosenClips(AppState& state, std::string* why);

// The Route command's tool window.
void DrawRouteToolWindow(AppState& state);

} // namespace ui
