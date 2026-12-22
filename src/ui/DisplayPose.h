// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// DISPLAY POSES (docs/assemblies/README.md#display-poses): the active
// assembly drawn at mate values and placements a caller gives -- a film's
// frame, a steering angle and four suspension travels -- solved on COPIES of
// the assemblies they reach, so the document is never posed, dirtied or
// given an undo step. Every leaf is drawn where the copies put it: the
// raster sync, the live pushes and the path tracer's scene all read it
// through DrawnLeafWorld / DisplayPoseLeaf. A route the pose moves is drawn
// carried by its nodes, or solved at the pose off the frame
// (docs/assemblies/README.md#routes-at-a-display-pose): only drawn, never
// written to the document.

#include "core/AssemblySolve.h"
#include "core/RouteCarry.h"

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace outline {
struct EdgeAdjacency;
}

namespace ui {

struct AppState;
struct BodyTessellation;
class RouteLiveSolver;

// How a display pose draws the routes it moves.
enum class PoseRoutes {
  Kept,    // their last run, where the document has it
  Carried, // that run carried by its nodes' moves: an approximation
  Solving, // carried, and solved off the frame; each run swapped in as it lands
  Solved,  // the same, the call answering once every run has landed
};

struct DisplayPoseRequest {
  // An occurrence's placement in the assembly holding it: `path` from the
  // active assembly down to it. Either half may be absent and keeps the
  // document's.
  struct Place {
    std::vector<uint64_t> path;
    std::optional<glm::dvec3> position; // mm
    std::optional<glm::dquat> orientation;
  };
  // A mate's value: `path` as set_mate's -- empty for one of the active
  // assembly, else down to the sub-assembly holding it (a flexible
  // placement's own pose of it when the path ends at one).
  struct MateValue {
    std::vector<uint64_t> path;
    uint64_t mate = 0;
    MateDof dof = MateDof::Rotation;
    double value = 0.0; // radians or mm
  };
  // A leaf turned about an axis of its own part frame -- or of `about`'s --
  // through that frame's origin, after the solve: a wheel fastened to its
  // upright, spinning.
  struct Spin {
    std::vector<uint64_t> path; // a leaf's key, from the active assembly
    double angleRad = 0.0;
    int axis = 2;                // 0 x, 1 y, 2 z
    std::vector<uint64_t> about; // empty: the leaf itself
  };
  std::vector<Place> places;
  std::vector<MateValue> mates;
  std::vector<Spin> spins;
  PoseRoutes routes = PoseRoutes::Carried;
};

struct DisplayPoseOutcome {
  // Each assembly the pose was solved in.
  struct Solved {
    std::vector<uint64_t> path; // from the active assembly; empty = itself
    std::string name;
    int erroredMates = 0;
    std::vector<std::string> errors;
    // Taken from the pose before, which asked the same of it.
    bool reused = false;
  };
  std::vector<Solved> solved;
  // A route whose nodes the pose moved, against the assembly holding it:
  // its run is the last one solved, so it no longer meets them.
  struct StaleRoute {
    std::vector<uint64_t> path; // the assembly holding it
    uint64_t id = 0;
    std::string name;
    double movedMm = 0.0; // the most any of its nodes moved
    std::string drawn;    // "kept", "carried" or "solved"
    bool solving = false; // a solve at the pose is still coming
    // The farthest its drawn run's stops stand from where the pose puts
    // them; NaN when it has no run to draw.
    double endGapMm = std::numeric_limits<double>::quiet_NaN();
  };
  std::vector<StaleRoute> staleRoutes;
  // A spring or damper whose ends the pose moved apart or together: its part
  // drawn stretched along its axis between them
  // (docs/assemblies/README.md#springs-at-a-display-pose); "kept", its part
  // as the document has it, when it cannot be, saying why.
  struct DrawnSpring {
    std::vector<uint64_t> path; // the assembly holding it
    uint64_t id = 0;
    std::string name;
    double lengthMm = std::numeric_limits<double>::quiet_NaN(); // at the pose
    double builtLengthMm = std::numeric_limits<double>::quiet_NaN();
    std::string drawn; // "stretched" or "kept"
    // Why it is kept, or what the spring says at that length (solid, past
    // its maximum); empty when neither.
    std::string error;
  };
  std::vector<DrawnSpring> springs;
  size_t leaves = 0;
  double seconds = 0.0;
  uint64_t serial = 0; // DisplayPoseRoutes::serial of the pose shown
};

// What is drawn: every leaf of the active assembly by its key (the
// top-level occurrence, then FlatInstance::innerIds), and every top-level
// occurrence, in world space.
struct DisplayPose {
  uint64_t assembly = 0; // the active assembly's InstanceId it was made on
  uint64_t stamp = 0;    // DisplayPoseStamp when it was made
  std::unordered_map<uint64_t, glm::dmat4> tops;
  std::map<std::vector<uint64_t>, glm::dmat4> leaves;
  // Each assembly it solved, as solved, and the key of what it was asked
  // (its values and placements, those of the assemblies it holds, the
  // documents' versions): a next pose that asks the same of it takes it
  // rather than solving again
  // (docs/assemblies/README.md#a-pose-that-repeats-a-solve).
  struct SolvedHost {
    uint64_t key = 0;
    std::shared_ptr<AssemblyDocument> copy; // never changed once solved
    DisplayPoseOutcome::Solved row;
  };
  std::map<std::vector<uint64_t>, SolvedHost> solved;
  // What it was asked, and every assembly a value or a placement reached as
  // the pose has it (solved, or only placed): what ShowDisplayPose draws the
  // routes from, so a pose is shown again without a solve.
  DisplayPoseRequest request;
  struct PosedHost {
    std::vector<uint64_t> path;
    uint64_t slot = 0; // its document's slot id; 0 = the active assembly
    uint64_t key = 0;  // as SolvedHost::key
    std::shared_ptr<AssemblyDocument> copy;
  };
  std::vector<PosedHost> hosts; // by path
  std::vector<DisplayPoseOutcome::Solved> solvedRows;
  std::vector<DisplayPoseOutcome::DrawnSpring> springs;
  double prepareSeconds = 0.0;
};

// A route the pose moved, as it is drawn: its last run carried by its
// nodes, or onto a run solved at the pose. Its part's tessellation moved
// with it is made when a renderer first places the leaf.
struct DrawnRoute {
  std::vector<uint64_t> host; // the assembly holding it, from the active
  std::vector<uint64_t> leaf; // its part's leaf key
  uint64_t route = 0;
  std::string name;
  double movedMm = 0.0;
  std::string drawn = "carried";
  bool solving = false;
  double endGapMm = 0.0;
  std::shared_ptr<const route::Solved> run; // the document's run
  std::vector<route::RunLine> lines;        // of `run`
  route::Carry carry;
  glm::dmat4 partLocal{1.0}; // the route part's placement in `host`
  // Where the pose puts each stop, and how each line's first node turned:
  // what a solved run is checked and carried by.
  std::map<uint64_t, glm::dvec3> stops;
  std::map<uint64_t, glm::dvec3> nodesAt; // every node's, vias too
  std::vector<glm::dquat> startTurn;
  uint64_t solveKey = 0; // the resolution asked of the solver
  // By body index, made on first draw; and the document's tessellation
  // each was moved from (kept from pose to pose, so a new pose of the same
  // routes swaps their instances instead of placing every leaf again).
  std::map<size_t, std::shared_ptr<BodyTessellation>> moved;
  std::map<size_t, std::shared_ptr<BodyTessellation>> bases;
};

// Every drawn route of the pose shown, the solver of its runs, and each
// route tessellation's vertices bound to its run (kept from pose to pose
// while the run and the tessellation are the same: a frame pays only the
// move).
struct DisplayPoseRoutes {
  uint64_t serial = 0; // counts poses shown; a solve is for one of them
  PoseRoutes how = PoseRoutes::Carried; // what the pose shown asked
  std::map<std::vector<uint64_t>, DrawnRoute> byLeaf;
  std::shared_ptr<RouteLiveSolver> solver;
  // The solver's id for each route asked: its leaf.
  std::map<uint64_t, std::vector<uint64_t>> asked;
  struct Binding {
    std::shared_ptr<BodyTessellation> base; // kept, so the key stays its
    std::shared_ptr<const route::Solved> run;
    glm::dmat4 partLocal{1.0};
    std::vector<route::Bound> vertices;
    std::vector<std::vector<route::Bound>> edges;
    // The outline's edge adjacency of `base`, built once: a moved copy
    // keeps its edges and their classes, and takes its triangles' normals
    // and centres anew.
    std::shared_ptr<const outline::EdgeAdjacency> adjacency;
  };
  std::map<const BodyTessellation*, Binding> bindings;
  // Runs a solve brought back for a pose no longer shown: dropped.
  uint64_t dropped = 0;
};

// Solve and show `req`, replacing any pose shown. Refused (throws
// std::runtime_error naming what is accepted) before anything changes: no
// assembly tab, an unknown path, mate or leaf, a DOF the mate does not
// have, a value outside its range or held by a configuration, a placement
// its mates decide, two paths reaching one shared sub-assembly.
DisplayPoseOutcome SetDisplayPose(AppState& state,
                                  const DisplayPoseRequest& req);
// Its two halves. PrepareDisplayPose makes every refusal and every solve and
// changes nothing; ShowDisplayPose draws what was prepared, replacing any
// pose shown, and is for the documents as they were then. A film's blurred
// frame prepares all its sub-frames before it shows the first (ui/Shutter.h).
// `after`: the pose whose solves may be taken over; null, the one shown.
std::shared_ptr<const DisplayPose>
PrepareDisplayPose(AppState& state, const DisplayPoseRequest& req,
                   const DisplayPose* after = nullptr);
DisplayPoseOutcome ShowDisplayPose(AppState& state,
                                   std::shared_ptr<const DisplayPose> pose);
// Waits for the solves of a pose shown with PoseRoutes::Solved, in place.
void FinishDisplayPoseRoutes(AppState& state);
// Back to the document's own placements. Free when none is shown.
void ClearDisplayPose(AppState& state);
// Drops the pose when the active tab or any document moved on since it was
// made: an edit is drawn as the document has it. Called by
// SyncRenderersToDocument, so before every frame and every capture.
void DropStaleDisplayPose(AppState& state);
// The versions of every open document and which assembly is in front.
uint64_t DisplayPoseStamp(AppState& state);

// Takes what the route solver finished: a run for the pose shown is drawn,
// one for an earlier pose dropped. True when a drawn route changed (the
// caller resyncs). Called by SyncRenderersToDocument and by a call waiting
// for the solves.
bool LandDisplayPoseRoutes(AppState& state);
// Whether solves asked for the pose shown are still running.
bool DisplayPoseRoutesSolving(const AppState& state);
// The routes of the pose shown as they are drawn now (the rows of
// DisplayPoseOutcome::staleRoutes, updated as solves land).
std::vector<DisplayPoseOutcome::StaleRoute>
DisplayPoseRouteRows(const AppState& state);
// The tessellation the leaf `root`/`innerIds`'s body `body` is drawn with
// when it is a route the pose moved: `base` (the document's) moved with
// the run, its GPU assets made on first use. Null when the leaf is no
// drawn route.
std::shared_ptr<BodyTessellation>
DisplayPoseRouteBody(AppState& state, uint64_t root,
                     const std::vector<uint64_t>& innerIds, size_t body,
                     const std::shared_ptr<BodyTessellation>& base);
// Gives back the moved tessellations' GPU assets (`release`) and forgets
// their ids: a device rebuilt, or the drawn routes let go.
void ForgetDisplayPoseRouteAssets(AppState& state, bool release);

// Where a display pose draws the leaf `innerIds` of top-level occurrence
// `root`, or the top-level occurrence itself: false when none is shown or it
// does not name that one.
bool DisplayPoseLeaf(const AppState& state, uint64_t root,
                     const std::vector<uint64_t>& innerIds, glm::dmat4& world);
bool DisplayPoseTop(const AppState& state, uint64_t occurrence,
                    glm::dmat4& world);

} // namespace ui
