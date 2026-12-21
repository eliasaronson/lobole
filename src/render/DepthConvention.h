// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <glm/glm.hpp>

#include <cmath>

// The camera's depth convention: REVERSED depth, near at 1 and far at 0
// (docs/rendering/README.md#depth). Float's dense range near 0 meets the
// projection's 1/z fall-off, so a step in depth is about z x 2^-24 at any
// distance instead of z^2 x 2^-24 / near: 0.001 mm at 20 m, where standard
// depth was 5 mm and a 0.1 mm film vanished into the bodywork it sits on.
// Everything that clears, compares, writes a bias into or unprojects the
// camera's depth takes it from here (render/DepthState.h has the Vulkan
// side); test_conventions.cpp refuses a raw one in src/render. The shadow
// map is not the camera's depth and keeps the standard convention.
namespace camdepth {

// What a cleared camera depth buffer holds: the far plane, and beyond.
inline constexpr float kClear = 0.0f;
// NDC depth of the near and far planes (unprojecting a pixel's ray).
inline constexpr float kNdcNear = 1.0f;
inline constexpr float kNdcFar = 0.0f;

// The perspective projection in Vulkan clip space (y down, depth [0,1]),
// reversed. `fovyRad` is the vertical field of view. Built directly rather
// than by flipping glm's: its depth row is A z + B over w = -z, with
// A = n / (f - n) and B = f n / (f - n), so depth = B / dist - A, 1 at the
// near plane and 0 at the far one.
inline glm::mat4 ReversedPerspective(float fovyRad, float aspect, float zNear,
                                     float zFar) {
  const float t = std::tan(fovyRad * 0.5f);
  glm::mat4 p(0.0f);
  p[0][0] = 1.0f / (aspect * t);
  p[1][1] = -1.0f / t; // Vulkan's NDC y points down
  p[2][2] = zNear / (zFar - zNear);
  p[2][3] = -1.0f;
  p[3][2] = zFar * zNear / (zFar - zNear);
  return p;
}

// Distance in front of the eye (view -z, positive) of a depth sample under
// `proj` (any ReversedPerspective): B / (d + A). The SSAO blur computes the
// same thing from the two coefficients it is handed.
inline float LinearDepth(const glm::mat4& proj, float d) {
  return proj[3][2] / (d + proj[2][2]);
}

} // namespace camdepth
