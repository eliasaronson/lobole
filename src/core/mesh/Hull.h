// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <glm/glm.hpp>

#include <cstdint>
#include <expected>
#include <string>
#include <vector>

// Pure double-precision convex hull (no OpenCASCADE inside): 3D quickhull
// with coplanar triangle merging into planar faces, and 2D monotone chain.
namespace hull {

struct Face {
  glm::dvec3 normal{0.0};     // outward unit normal
  double offset = 0.0;        // plane: dot(normal, x) == offset
  std::vector<uint32_t> loop; // CCW polygon vertex indices into `vertices`
};

struct Hull {
  std::vector<glm::dvec3> vertices; // unique hull vertices referenced by faces
  std::vector<Face> faces; // merged planar polygon faces, normal-sorted
};

// The order Compute3D sorts its faces in, and so names them by: outward
// normal (x, y, z), then offset, each rounded to 1e-9 first. Rounding, not a
// tolerance: "equal within 1e-9" is no strict weak ordering (a ~ b and
// b ~ c while a < c), which std::sort is undefined on.
bool FaceOrderLess(const Face& a, const Face& b);

// Computes the 3D convex hull of `points` in double precision. Merges coplanar
// triangles into single planar polygon faces and sorts them deterministically
// by outward normal. Refuses fewer than 4 non-coplanar points.
std::expected<Hull, std::string>
Compute3D(const std::vector<glm::dvec3>& points);

// Computes the 2D convex hull of `points` (Andrew's monotone chain, CCW,
// collinear interior points removed). Refuses fewer than 3 non-collinear
// points.
std::expected<std::vector<glm::dvec2>, std::string>
Compute2D(const std::vector<glm::dvec2>& points);

} // namespace hull
