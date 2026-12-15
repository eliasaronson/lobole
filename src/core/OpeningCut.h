// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// What an opening cuts (docs/assemblies/routing.md#openings), as the panel
// part's Opening feature holds it: per face of the panel body, the plane the
// outlines are drawn on, how deep the cut goes and the closed outlines --
// whole circles or polygons -- in that plane's coordinates. Plain data, kept
// apart from core/Opening.h so the feature and the file format need none of
// the solve.

#include <glm/glm.hpp>

#include <cstdint>
#include <optional>
#include <vector>

// How an opening is shaped round what passes: the smallest circle round it,
// its section offset by the clearance, or its box in the face's own
// directions.
enum class OpeningShape { Round, Outline, Rect };

// What is fitted in an opening's cut (docs/assemblies/routing.md
// #allowance-and-the-grommet): a grommet or an edge trim. With `part` (a
// top-level occurrence of a part whose Frame states `panel_hole_mm`) the
// hole is that part's and the part is seated in it; else `mm` is what the
// trim adds to the clearance all round.
enum class OpeningAllowanceKind { Grommet, EdgeTrim };
struct OpeningAllowance {
  OpeningAllowanceKind kind = OpeningAllowanceKind::Grommet;
  uint64_t part = 0;
  std::optional<double> mm;
  bool operator==(const OpeningAllowance&) const = default;
};

namespace opening {

// A plane in the panel part's frame: `normal` points out of the body at the
// face the outlines are drawn on, `xDir` is the outline's U axis (V =
// normal x U).
struct Plane {
  glm::dvec3 origin{0.0};
  glm::dvec3 normal{0.0, 0.0, 1.0};
  glm::dvec3 xDir{1.0, 0.0, 0.0};
  glm::dvec3 YDir() const { return glm::cross(normal, xDir); }
  glm::dvec2 To(const glm::dvec3& p) const {
    const glm::dvec3 d = p - origin;
    return {glm::dot(d, xDir), glm::dot(d, YDir())};
  }
  glm::dvec3 From(const glm::dvec2& uv) const {
    return origin + xDir * uv.x + YDir() * uv.y;
  }
  bool operator==(const Plane&) const = default;
};

// A closed outline: a whole circle, or a polygon (counter-clockwise, the
// last point not repeated).
struct Loop {
  bool circle = false;
  glm::dvec2 center{0.0};
  double radius = 0.0;
  std::vector<glm::dvec2> points;
  bool operator==(const Loop&) const = default;
};

// What one face of the panel body is cut by: the outlines on `plane`, cut
// from the plane `depthMm` into the body (the panel's thickness there), and
// the openings they are.
struct Cut {
  Plane plane;
  double depthMm = 0.0;
  std::vector<Loop> loops;
  std::vector<uint64_t> openings; // ids in the owning assembly
};

// Whether two lists of cuts are the same within `tolMm`: what a solve
// compares before it writes, so one that moves nothing regenerates nothing.
bool SameCuts(const std::vector<Cut>& a, const std::vector<Cut>& b,
              double tolMm = 0.01);

} // namespace opening
