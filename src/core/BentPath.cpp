// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/BentPath.h"

#include "core/Angles.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace bentpath {

// Each corner eats `radius * tan(turn/2)` of straight on either side of it, so
// two corners closer together than that cannot both be made: the refusal says
// which pair and by how much, because the fix is a longer straight or a
// tighter former and the caller has to know which.
std::optional<Plan> Build(const std::vector<glm::dvec3>& raw, double radius,
                          std::string* why) {
  const auto fail = [&](const std::string& s) -> std::optional<Plan> {
    if (why)
      *why = s;
    return std::nullopt;
  };
  std::vector<glm::dvec3> p;
  for (const glm::dvec3& d : raw)
    if (p.empty() || glm::length(d - p.back()) > 1e-9)
      p.push_back(d);
  if (p.size() < 2)
    return fail("a bent path needs at least two distinct points - the corners "
                "the tube is bent at, in order");
  if (!(radius > 1e-9))
    return fail("a bent path needs a positive bend radius: the former the "
                "tube is bent round, measured to its CENTRELINE");

  // Per corner: the turn, and how much straight it eats on each side.
  struct Corner {
    glm::dvec3 in{0.0}, out{0.0}; // unit directions arriving and leaving
    double turn = 0.0;            // radians, > 0
    double tangent = 0.0;
  };
  std::vector<Corner> corners(p.size());
  for (size_t i = 1; i + 1 < p.size(); i++) {
    Corner& c = corners[i];
    c.in = glm::normalize(p[i] - p[i - 1]);
    c.out = glm::normalize(p[i + 1] - p[i]);
    // atan2, not acos: acos of a dot a rounding error under 1 is 1.5e-8
    // rad, so three points on a line made a bend too small to be an arc
    // ("could not be made into an arc").
    c.turn =
        std::atan2(glm::length(glm::cross(c.in, c.out)), glm::dot(c.in, c.out));
    // Collinear: no bend here, the straights merge. A turn whose arc is
    // shorter than a micron is none either.
    if (c.turn < 1e-7 || radius * c.turn < 1e-6) {
      c.turn = 0.0;
      continue;
    }
    if (c.turn > M_PI - 1e-6)
      return fail("the path doubles back on itself at point " +
                  std::to_string(i + 1) + " (the segment from point " +
                  std::to_string(i + 1) + " to " + std::to_string(i + 2) +
                  " runs back along the one "
                  "before it); a tube cannot be bent 180 degrees on a former");
    c.tangent = radius * std::tan(c.turn / 2.0);
  }
  // Each straight runs from one real corner (or end) to the next: points on
  // a line between them are no corner, and their run is the whole line.
  std::vector<size_t> ends = {0};
  for (size_t i = 1; i + 1 < p.size(); i++)
    if (corners[i].turn != 0.0)
      ends.push_back(i);
  ends.push_back(p.size() - 1);
  for (size_t e = 0; e + 1 < ends.size(); e++) {
    const size_t i = ends[e], j = ends[e + 1];
    double run = 0.0;
    for (size_t k = i; k < j; k++)
      run += glm::length(p[k + 1] - p[k]);
    const double need = corners[i].tangent + corners[j].tangent;
    if (need > run + 1e-9) {
      char buf[256]; // the sentence with two point numbers and two lengths
      std::snprintf(buf, sizeof buf,
                    "the straight between points %zu and %zu is %.3g mm and "
                    "the bends at its ends need %.3g mm of it: use a longer "
                    "straight or a tighter former",
                    i + 1, j + 1, run, need);
      std::string msg = buf;
      // A turn back past a right angle eats more straight than the former's
      // radius: say which point turns the path back, the usual cause.
      for (const size_t k : {i, j})
        if (corners[k].turn > M_PI / 2) {
          std::snprintf(buf, sizeof buf,
                        " (the path turns back %.1f degrees at point %zu, "
                        "which on a %.3g mm former needs %.3g mm each side)",
                        angles::ToDegrees(corners[k].turn), k + 1, radius,
                        corners[k].tangent);
          msg += buf;
          break;
        }
      return fail(msg);
    }
  }

  Plan plan;
  glm::dvec3 from = p.front();
  double straight = 0.0;
  glm::dvec3 lastPlane(0.0);
  const auto line = [&](const glm::dvec3& a, const glm::dvec3& b) {
    const double l = glm::length(b - a);
    if (l <= 1e-9)
      return 0.0;
    plan.pieces.push_back({false, a, b, (a + b) * 0.5, l});
    plan.length += l;
    return l;
  };
  for (size_t i = 1; i + 1 < p.size(); i++) {
    const Corner& c = corners[i];
    if (c.turn == 0.0)
      continue;
    const glm::dvec3 a = p[i] - c.in * c.tangent;
    const glm::dvec3 b = p[i] + c.out * c.tangent;
    straight += line(from, a);
    // The arc through its own midpoint: the centre lies along the internal
    // bisector at radius / cos(turn/2), and the midpoint is on the ray from
    // there back to the corner.
    const glm::dvec3 bisector = glm::normalize(c.out - c.in);
    const glm::dvec3 centre = p[i] + bisector * (radius / std::cos(c.turn / 2));
    const glm::dvec3 mid = centre + glm::normalize(p[i] - centre) * radius;
    plan.pieces.push_back({true, a, b, mid, radius * c.turn});
    plan.length += radius * c.turn;

    Bend bend;
    bend.corner = p[i];
    bend.angleDeg = angles::ToDegrees(c.turn);
    bend.radius = radius;
    bend.straightBefore = straight;
    // The ROLL a bender turns the tube through between one bend and the next:
    // the angle between the two bend planes, which is the third number on a
    // bending schedule and zero for a flat path.
    const glm::dvec3 plane = glm::normalize(glm::cross(c.in, c.out));
    if (glm::length(lastPlane) > 0.5) {
      const double dot = std::clamp(glm::dot(lastPlane, plane), -1.0, 1.0);
      bend.rollDeg = angles::ToDegrees(std::acos(dot));
    }
    lastPlane = plane;
    plan.bends.push_back(bend);
    from = b;
    straight = 0.0;
  }
  line(from, p.back());
  return plan;
}

} // namespace bentpath
