// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// DISPLAY POSES (docs/assemblies/README.md#display-poses): the active
// assembly drawn at mate values and placements a caller gives -- a film's
// frame, a steering angle and four suspension travels -- solved on COPIES of
// the assemblies they reach, so the document is never posed, dirtied or
// given an undo step. Every leaf is drawn where the copies put it: the
// raster sync, the live pushes and the path tracer's scene all read it
// through DrawnLeafWorld / DisplayPoseLeaf. Routes keep their last run; the
// outcome names those whose ends moved.

#include "core/AssemblySolve.h"

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace ui {

struct AppState;

// What is drawn: every leaf of the active assembly by its key (the
// top-level occurrence, then FlatInstance::innerIds), and every top-level
// occurrence, in world space.
struct DisplayPose {
  uint64_t assembly = 0; // the active assembly's InstanceId it was made on
  uint64_t stamp = 0;    // DisplayPoseStamp when it was made
  std::unordered_map<uint64_t, glm::dmat4> tops;
  std::map<std::vector<uint64_t>, glm::dmat4> leaves;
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
};

struct DisplayPoseOutcome {
  // Each assembly the pose was solved in.
  struct Solved {
    std::vector<uint64_t> path; // from the active assembly; empty = itself
    std::string name;
    int erroredMates = 0;
    std::vector<std::string> errors;
  };
  std::vector<Solved> solved;
  // A route whose nodes the pose moved, against the assembly holding it:
  // its run is the last one solved, so it no longer meets them.
  struct StaleRoute {
    std::vector<uint64_t> path; // the assembly holding it
    uint64_t id = 0;
    std::string name;
    double movedMm = 0.0; // the most any of its nodes moved
  };
  std::vector<StaleRoute> staleRoutes;
  size_t leaves = 0;
  double seconds = 0.0;
};

// Solve and show `req`, replacing any pose shown. Refused (throws
// std::runtime_error naming what is accepted) before anything changes: no
// assembly tab, an unknown path, mate or leaf, a DOF the mate does not
// have, a value outside its range or held by a configuration, a placement
// its mates decide, two paths reaching one shared sub-assembly.
DisplayPoseOutcome SetDisplayPose(AppState& state,
                                  const DisplayPoseRequest& req);
// Back to the document's own placements. Free when none is shown.
void ClearDisplayPose(AppState& state);
// Drops the pose when the active tab or any document moved on since it was
// made: an edit is drawn as the document has it. Called by
// SyncRenderersToDocument, so before every frame and every capture.
void DropStaleDisplayPose(AppState& state);
// The versions of every open document and which assembly is in front.
uint64_t DisplayPoseStamp(AppState& state);

// Where a display pose draws the leaf `innerIds` of top-level occurrence
// `root`, or the top-level occurrence itself: false when none is shown or it
// does not name that one.
bool DisplayPoseLeaf(const AppState& state, uint64_t root,
                     const std::vector<uint64_t>& innerIds, glm::dmat4& world);
bool DisplayPoseTop(const AppState& state, uint64_t occurrence,
                    glm::dmat4& world);

} // namespace ui
