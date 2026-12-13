// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/Route.h"

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

struct AssemblyDocument;
struct Route;

// DIN 3017-1 worm-drive hose clamps as generated standard parts
// (docs/parts/README.md#hose-clamps): one placed where told, one fitted to
// a hose's end, and what route_report says about a hose's clamps.
namespace ui {

struct AppState;

// Place a clamp of `size` ("20-32x9") closed on `clampDMm` in the ACTIVE
// ASSEMBLY where told: one generated part per size and diameter, filed with
// the standard parts. Refused on a part tab, and for a size the table does
// not carry or a diameter outside its range, before any tab is made.
// Returns the occurrence id, or 0 with `error`.
uint64_t AddHoseClamp(AppState& state, const std::string& size, double clampDMm,
                      const glm::dvec3& position, const glm::dquat& orientation,
                      const std::string& name, std::string* error);

// What fitting a clamp to a hose's end worked out, placed or not.
struct HoseClampFit {
  bool ok = false;
  std::string why;
  std::string size;        // "20-32x9"
  std::string designation; // "DIN 3017 A 20-32x9"
  double odMm = 0.0;       // the hose's, which the band is closed on
  uint64_t node = 0;       // the end it clamps
  glm::dvec3 position{0.0};
  glm::dvec3 axis{0.0, 0.0, 1.0};
  glm::dquat orientation{1.0, 0.0, 0.0, 0.0};
  uint64_t occurrence = 0; // placed (not on a dry run)
};

// Clamp hose route `routeId` at its end `node` (a stop at an end of the
// run): the hose's outside diameter picks the range with the smallest upper
// end that holds it, of `bandMm` or the narrowest band carried; the clamp
// is closed on that diameter and centred on the run's axis one band width
// in from the port. Refused, placing nothing: a route that is not a hose, a
// node that is not an end stop, a hose no range holds, an end already
// clamped. One assembly undo step.
HoseClampFit FitHoseClamp(AppState& state, uint64_t routeId, uint64_t node,
                          std::optional<double> bandMm, bool dryRun,
                          const std::string& name);

// route_report's `clamp` rows for a hose: per end stop, pass where a clamp
// on it holds the hose's diameter, fail where one does not (a range that
// no longer holds it, a band closed on another diameter), unchecked where
// none is there. Nothing for a rigid line or a cable.
std::vector<route::Check> HoseClampChecks(AppState& state,
                                          const AssemblyDocument& asmDoc,
                                          const Route& r);

} // namespace ui
