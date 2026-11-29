// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <string>
#include <vector>

// Spherical plain bearings and rod ends: what swivels
// (docs/parts/README.md#spherical-plain-bearings-and-rod-ends).
//
// Static data typed from ONE cited catalogue, SKF's "Spherical plain
// bearings and rod ends" (PUB BU/P1 06116/1 EN, 2013), whose rows follow
// ISO 12240-1 (radial spherical plain bearings, dimension series E) and
// ISO 12240-4 (rod ends, dimension series E and K), and were checked against
// the standards' tables. A FIXED SCOPE like every standard-part table: a
// designation it does not carry is refused naming what it does.
namespace parts {

// A radial spherical plain bearing, ISO 12240-1 dimension series E.
struct SphericalBearingRow {
  const char* designation; // "GE 12 E", "GE 20 ES"
  double d;                // bore, mm
  double D;                // outside diameter, mm
  double B;                // inner ring width, mm
  double C;                // outer ring width, mm
  double dk;               // sphere diameter, mm
  double alphaDeg;         // tilt angle: how far the inner ring may swivel
  double r1Min;            // inner ring chamfer r1s min, mm
  double r2Min;            // outer ring chamfer r2s min, mm
  double massKg;           // the catalogue's, for a check against the body
};

// A rod end: a spherical plain bearing in a housing with a threaded shank.
// One row per designation: the hand is part of what is ordered (SKF writes
// a left-hand thread as an L in the prefix: SIKAC 8 M / SILKAC 8 M).
struct RodEndRow {
  std::string designation; // "SIKAC 8 M", "SALKAC 8 M", "SI 10 E"
  const char* series;      // "K" or "E" (ISO 12240-4 dimension series)
  bool male;               // a male (external) thread on the shank
  bool rightHand;
  double d;           // bore, mm
  double B;           // inner ring width, mm
  double dk;          // ball diameter, mm
  double C1;          // housing width at the eye (max), mm
  double d2;          // eye outside diameter (max), mm
  double h;           // eye centre to the shank's end face (h or h1), mm
  double threadLen;   // l1 min (male) or l3 min (female), mm
  double neck;        // female: the neck d3 next to the eye; 0 on a male
  double shank;       // female: the shank d4 max; 0 on a male (its thread)
  std::string thread; // "M8", "M20x1.5" — as threads::Resolve reads it
  double alphaDeg;
  double massKg;
};

[[nodiscard]] const std::vector<SphericalBearingRow>& AllSphericalBearings();
[[nodiscard]] const std::vector<RodEndRow>& AllRodEnds();

// The row for a designation, exactly as the catalogue writes it, or null
// with `why` naming every one carried. A suffix (2RS, /VZ019) is refused
// naming the bare designation: it is another product.
[[nodiscard]] const SphericalBearingRow*
FindSphericalBearing(const std::string& designation,
                     std::string* why = nullptr);
[[nodiscard]] const RodEndRow* FindRodEnd(const std::string& designation,
                                          std::string* why = nullptr);

// The ball of either: what a SphericalInnerRing is built from. d, B, dk.
struct InnerRingDims {
  double d = 0.0, B = 0.0, dk = 0.0, chamfer = 0.0;
};
[[nodiscard]] bool InnerRingOf(const std::string& designation,
                               InnerRingDims& out, std::string* why);

[[nodiscard]] std::string KnownSphericalBearings();
[[nodiscard]] std::string KnownRodEnds();
// The catalogue every row is typed from.
[[nodiscard]] const char* SphericalSource();

} // namespace parts
