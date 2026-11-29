// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include <cstdint>
#include <string>
#include <vector>

// Spherical plain bearings and rod ends placed in an assembly
// (docs/parts/README.md#spherical-plain-bearings-and-rod-ends): the outer
// piece and its ball as two occurrences, joined by a ball mate whose cone is
// the catalogue's tilt angle.
namespace ui {

struct AppState;
struct RimPick;

struct SwivelPlacement {
  uint64_t outer = 0; // the outer ring, or the rod end's housing
  uint64_t inner = 0; // the ball (inner ring)
  uint64_t mate = 0;  // the ball mate "Swivel": a = the ball, b = the outer
  std::string part;   // the outer's part name ("SKF SIKAC 8 M")
};

// Place one where told, its sphere's centre at `position`, its bore axis
// the local +Z turned by `orientation` (a rod end's shank along local +X).
// One generated part per designation for each piece, filed with the
// standard parts; refused on a part tab and for an unknown designation
// before anything is made. One undo step. `outer` 0 with `error` on a
// refusal.
SwivelPlacement AddSphericalBearing(AppState& state,
                                    const std::string& designation,
                                    const glm::dvec3& position,
                                    const glm::dquat& orientation,
                                    std::string* error);
SwivelPlacement AddRodEnd(AppState& state, const std::string& designation,
                          const glm::dvec3& position,
                          const glm::dquat& orientation, std::string* error);

struct RodEndRequest {
  std::string designation; // which, when the thread takes several
  std::string series;      // or "K" / "E"
  bool dryRun = false;
};

struct RodEndFit {
  bool ok = false;
  std::string why;
  std::string summary;
  std::string designation;
  std::string thread; // the picked face's, canonical ("M8")
  bool male = false;  // the rod end's shank (a tapped hole takes a male)
  bool rightHand = true;
  double engagementMm = 0.0;
  std::vector<std::string> candidates; // every rod end the thread takes
  glm::dvec3 position{0.0};
  glm::dquat orientation{1.0, 0.0, 0.0, 0.0};
  SwivelPlacement placed;  // not on a dry run
  uint64_t threadMate = 0; // the fastened mate "Thread", 0 if none could be
};

// Screw a rod end into (or onto) a picked THREADED face: a tapped hole or a
// Thread feature's face, on a placed part, that carries a thread engagement
// region. An internal thread takes a male rod end, an external one a female,
// of the same thread AND hand; a designation of another size, gender or
// hand is refused naming what the thread takes. The shank goes in from the
// thread's open end by the shorter of the two threads, and a fastened mate
// "Thread" holds it there as placed.
RodEndFit FitRodEnd(AppState& state, const RimPick& thread,
                    const RodEndRequest& request);

} // namespace ui
