// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// A flexible run's span (docs/assemblies/routing.md#flexible-routes): one
// cubic Hermite curve between two fixed points with fixed tangent
// DIRECTIONS, whose two tangent magnitudes are the only unknowns. Pure math,
// no kernel: microseconds a span.
//
// Which member of that two-parameter family a run takes:
// - taut: the one that minimises the scale-free bending energy
//   L * integral(kappa^2 ds). (Plain integral(kappa^2 ds) has no minimum
//   with the length free: a wider loop always bends less. Times the length
//   it is at least the square of the total turning, with equality on a
//   circular arc, so two antiparallel ends give the U nearest a half
//   circle and two facing coaxial ends the straight.)
// - at a length: the taut one's ratio of magnitudes, scaled to that length
//   (the least integral(kappa^2 ds) of a given length is not unique: two
//   mirror shapes tie, and the choice jumped between them as an end moved);
//   when that bends tighter than the run may, the one of that length whose
//   tightest radius is largest.

#include <glm/glm.hpp>

namespace route::hermite {

struct Span {
  glm::dvec3 p0{0.0}, p1{0.0}; // its ends
  glm::dvec3 m0{0.0}, m1{0.0}; // its scaled end tangents (mm)
  glm::dvec3 At(double t) const;
  glm::dvec3 D1(double t) const;
  glm::dvec3 D2(double t) const;
};

// The span's length and integral(kappa^2 ds), by 32-point Gauss-Legendre.
double Length(const Span& s);
double Energy(const Span& s);
// Its tightest radius, sampled (0 when it has a cusp; +inf when straight),
// and where.
double MinRadius(const Span& s, glm::dvec3* where = nullptr);

// Unit tangent directions at its ends: the run leaves p0 along t0 and
// arrives at p1 along t1.
struct Ends {
  glm::dvec3 p0{0.0}, t0{1.0, 0.0, 0.0};
  glm::dvec3 p1{0.0}, t1{1.0, 0.0, 0.0};
};

Span Taut(const Ends& e);

struct AtLengthResult {
  Span span;
  bool met = false; // the length was reached (false: target below the chord)
};
// The span of length `lengthMm` with the taut span's ratio of tangent
// magnitudes (`taut`, computed when null), or -- when that one bends tighter
// than `minRadiusMm` -- the one of that length whose tightest radius is
// largest.
AtLengthResult AtLength(const Ends& e, double lengthMm, double minRadiusMm,
                        const Span* taut = nullptr);

} // namespace route::hermite
