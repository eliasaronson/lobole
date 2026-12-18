// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <glm/glm.hpp>

#include <atomic>
#include <cstddef>
#include <expected>
#include <string>
#include <vector>

struct Body;

namespace Measure {

// Whether body set A lies inside body set B, an ALLOWED volume
// (docs/inspect/README.md#containment): an aero package inside the box the
// rules allow it. What lies outside is the boolean A - B (built
// non-destructive: both sides are a frame's drawing); its volume says how
// much, and the protrusion how far: the largest distance from B over the
// outside piece's vertices and samples along its edges and inside its
// faces. Exact where the farthest point is a vertex (a flat-faced part out
// of a convex volume); a curved protrusion is sampled, and so read at or
// under its true reach.
struct ContainmentReport {
  bool inside = true;
  double protrusionMm = 0.0;     // 0 inside
  double outsideVolumeMm3 = 0.0; // of A outside B
  glm::dvec3 worstAt{0.0};       // the farthest point, when outside
  size_t points = 0;             // the points measured
  // A mesh body on either side (docs/inspect/README.md#containment): read
  // off the triangles (meshmeasure::Containment), good to `toleranceMm`,
  // the B-Rep side's tessellation.
  bool mesh = false;
  double toleranceMm = 0.0;
};

// Both sets in world space. An error when either side is empty, B has no
// solid to be inside of, the kernel fails, or `cancel` is set ("cancelled").
// `fraction`, when given, is the share done.
std::expected<ContainmentReport, std::string>
Containment(const std::vector<Body>& bodiesA, const std::vector<Body>& bodiesB,
            const std::atomic<bool>* cancel = nullptr,
            std::atomic<double>* fraction = nullptr);

} // namespace Measure
