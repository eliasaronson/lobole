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

#include <cstdint>
#include <memory>
#include <vector>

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
// Its tightest radius, sampled (0 when it has a cusp or folds back on
// itself; +inf when straight), and where. A span whose direction turns back
// between two samples -- slack between two coaxial clips runs past the
// second and back -- has no curvature a sample sees (it moves along one
// line), and reads as the fold it is, not as a straight.
double MinRadius(const Span& s, glm::dvec3* where = nullptr);

// A run in pieces, each a cubic Hermite span, end to end: what a span
// becomes when it is arc-straight-arc rather than one cubic.
using Pieces = std::vector<Span>;
double Length(const Pieces& p);
double MinRadius(const Pieces& p, glm::dvec3* where = nullptr);

// Unit tangent directions at its ends: the run leaves p0 along t0 and
// arrives at p1 along t1.
struct Ends {
  glm::dvec3 p0{0.0}, t0{1.0, 0.0, 0.0};
  glm::dvec3 p1{0.0}, t1{1.0, 0.0, 0.0};
};

Span Taut(const Ends& e);
// The same, the search started from `from` -- the taut span of ends a step
// away (a via's place searched a step at a time): its magnitudes' ratio and
// scale, refined round them as Taut refines round its grid's best cell,
// without the grid. A different place's taut span, it is close to Taut's.
Span TautNear(const Ends& e, const Span& from);

// While one is alive on a thread, Taut, TautNear and MinRadius answer ends
// they were asked before from memory -- the same bits, worked out once. A
// search that turns one stop or one via builds the whole branch at every
// direction it tries, and all but the spans beside it are the spans of the
// try before (docs/assemblies/routing.md#flexible-routes). Nested ones share
// the outermost's.
class Remember {
public:
  Remember();
  ~Remember();
  Remember(const Remember&) = delete;
  Remember& operator=(const Remember&) = delete;

private:
  bool m_mine = false;
};
// The same for a loop over threads. Each item that opens a Lane reads what the
// thread that made this remembers, which must be kept still meanwhile, and
// keeps what it adds to itself; that goes to the maker's when this goes.
class RememberLanes {
public:
  explicit RememberLanes(size_t lanes);
  ~RememberLanes();
  RememberLanes(const RememberLanes&) = delete;
  RememberLanes& operator=(const RememberLanes&) = delete;
  class Lane {
  public:
    Lane(RememberLanes& of, size_t i);
    ~Lane();
    Lane(const Lane&) = delete;
    Lane& operator=(const Lane&) = delete;

  private:
    void *m_was = nullptr, *m_wasBehind = nullptr;
  };

private:
  struct Impl;
  std::unique_ptr<Impl> m;
};
// Taut spans searched for so far, by this process: what a test counts.
uint64_t TautSearches();
// Minimum radii searched for so far (MinRadius), on every thread.
uint64_t RadiusSearches();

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

// The shortest kind of run that keeps a radius
// (docs/assemblies/routing.md#reach): an arc of radius `r` out of p0 turning
// from t0 to the direction of a straight, the straight, and an arc of
// radius `r` turning from it into t1 at p1 -- the 3D arc-straight-arc
// (CSC) path, each arc in the plane of its end direction and the straight.
// `ok` false when no such path is found (the ends too close for the
// radius). Its pieces are cubic Hermite spans: a straight, and each arc as
// one cubic per quarter turn (within 0.03 % of the circle).
struct Csc {
  bool ok = false;
  double lengthMm = 0.0;
  double radiusMm = 0.0;
  glm::dvec3 q0{0.0}, q1{0.0}; // the straight's ends
  glm::dvec3 d{0.0};           // and its direction
  Pieces pieces;
};
Csc ArcStraightArc(const Ends& e, double radiusMm);
// The arc-straight-arc of length `lengthMm` on the largest radius, at least
// `minRadiusMm`, that makes it (its length grows with its radius): `ok`
// false when even `minRadiusMm` makes it longer, or no radius reaches it.
Csc ArcStraightArcOfLength(const Ends& e, double lengthMm, double minRadiusMm);
// The run of length `lengthMm` that takes its slack sideways: an
// arc-straight-arc whose straight bows out and back in four arcs of one
// radius, on the largest radius (at least `minRadiusMm`) all its arcs keep.
// It is what a run whose ends point nearly along its chord has: no member of
// the cubic family leaves the chord there, so those lengthen only by folding
// back. It bows to the side its ends lean, and downwards (-Z) when they lean
// nowhere. `ok` false when it cannot keep `minRadiusMm`.
Csc BowOfLength(const Ends& e, double lengthMm, double minRadiusMm);

} // namespace route::hermite
