// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// Springs and dampers between occurrences (docs/assemblies/README.md#springs):
// the force law, where the two ends stand, and what a spring does over a
// motion study's stored run. Pure: the definition is `Spring` in
// core/Occurrence.h; the app writes its part (ui/SpringActions.h).

#include "core/AssemblySolve.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"

#include <glm/glm.hpp>

#include <optional>
#include <string>
#include <vector>

namespace spring {

// The one spelling of each kind, written and refused by.
const char* KindName(SpringKind k);
// nullopt for a name that is not "spring", "damper" or "torsion".
std::optional<SpringKind> KindFromName(const std::string& name);
// "spring, damper, torsion": what a kind is refused naming.
const char* KindList();

// Why the definition cannot stand on its own -- a size that is not
// positive, a spring stating both a rate and a table or neither, a damper
// stating a spring's fields, a torsion spring with ends or without its
// mate -- or "" when it can. Its ends and its mate are not looked at here
// (ResolveEnds).
std::string Refusal(const Spring& s);

// The shortest length it reaches: a spring's solid length (coils x wire),
// a damper's body (its rod fully in).
double SolidLengthMm(const Spring& s);
// The longest: the stated maximum, and a damper's rod leaving its body at
// twice the body's length.
std::optional<double> MaxLengthMm(const Spring& s);

// A torsion spring's state is its angle's against min/max_angle_deg
// (UnderMin, OverMax); a spring's and a damper's their length's.
enum class State { Ok, Solid, OverMax, UnderMin };
// "ok", "solid", "over_max", "under_min"
const char* StateName(State st);
// `value`: the length (mm), or a torsion spring's angle (radians).
State StateAt(const Spring& s, double value);
// Why `value` is refused ("" when it is not): "compressed to solid ...",
// "stretched past its maximum ...", "wound past its limit ...".
std::string StateWhy(const Spring& s, double value);

// A torsion spring's moment at `angleRad` (the mate's rotation), N*mm
// about the mate's axis turning b, positive driving the angle up:
// preload + rate (free - angle).
double MomentNmm(const Spring& s, double angleRad);
// The mate types a torsion spring acts on, and the refusal of one that is
// not: "" when `type` turns about an axis.
bool TurnsAboutAxis(MateType type);
std::string TorsionMateRefusal(const Mate& m);

// A spring's force at `lengthMm`, N, positive pushing its ends apart:
// preload + rate (free - length), or its table read linearly. nullopt with
// `why` for a damper (its force needs a speed) and for a length outside
// the table.
std::optional<double> ForceN(const Spring& s, double lengthMm,
                             std::string* why);
// A damper's force at a stroke speed (mm/s, positive lengthening), N,
// positive pushing the ends apart: it resists the motion.
double DamperForceN(const Spring& s, double strokeMmPerS);

// The rate a spring of this coil has in spring steel (G = 79.3 GPa):
// G d^4 / (8 D^3 n), N/mm. What the GUI makes one with.
double CoilRateNPerMm(double wireDMm, double coilDMm, double coils);
// A torsion spring's rate in spring steel (E = 207 GPa): E d^4 / (64 D n),
// N*mm per radian, its legs left out. What the GUI makes one with.
double TorsionRateNmmPerRad(double wireDMm, double coilDMm, double coils);

// Where the two ends are: each top-level occurrence and the point in its
// placement coordinates (what Occurrence::Rigid() maps to the world). A
// torsion spring's are its mate's two sides: `frameA`, `frameB` the
// connector frames in those coordinates, the points their origins.
struct Ends {
  uint64_t occA = 0, occB = 0;
  glm::dvec3 localA{0.0}, localB{0.0};
  glm::dmat4 frameA{1.0}, frameB{1.0};
};
// nullopt with `why` when an end's occurrence is gone, suppressed or
// hidden, its Frame does not resolve, or it lies inside a flexible
// placement (whose inner motion a run does not pose per sample); a torsion
// spring's mate gone, suppressed, of a type that does not turn, or one
// whose connectors do not resolve.
std::optional<Ends> ResolveEnds(const AssemblyDocument& asmDoc, const Spring& s,
                                const assembly::PartResolver& parts,
                                const assembly::AssemblyResolver& asms,
                                std::string* why);

// The spring part's placement: its origin at `a`, its Z toward `b`, its X
// the world X turned the least way (deterministic, so a spring standing
// still writes the same bits).
glm::dmat4 Placement(const glm::dvec3& a, const glm::dvec3& b);

// A torsion spring's angle (radians) with its mate's sides placed at
// `worldA`, `worldB`: b's connector X turned about a's connector Z, as the
// mate's rotation reads it, on the turn nearest `nearRad`.
double AngleAt(const Ends& ends, const glm::dmat4& worldA,
               const glm::dmat4& worldB, double nearRad);
// The coil's pitch and length along the axis (it is close wound, a tenth
// of a wire apart, and does not change with the angle).
double TorsionPitchMm(const Spring& s);
double TorsionCoilLengthMm(const Spring& s);
// A torsion spring part's placement: centred on the hinge, its Z the
// mate's axis (a's connector frame at `frameAWorld`).
glm::dmat4 TorsionPlacement(const Spring& s, const glm::dmat4& frameAWorld);

// One sample of a run, for one spring. A torsion spring's length and
// force are its angle (radians) and moment (N*mm): `lengthMm` holds the
// angle, `lengthPerDriver` d angle / d driver, `forceN` the moment.
struct SampleRow {
  size_t sample = 0;
  double driver = 0.0; // the driver's value (radians or mm)
  bool solved = true;
  double lengthMm = 0.0;
  // d length / d driver (mm per radian or per mm), central differences.
  double lengthPerDriver = 0.0;
  std::optional<double> forceN;
  std::string forceWhy; // why forceN is null
  State state = State::Ok;
};
struct OverRun {
  std::vector<SampleRow> rows;
  double minLengthMm = 0.0, maxLengthMm = 0.0;
  std::optional<double> minForceN, maxForceN;
  // where it is solid, past its maximum, under its minimum angle (a
  // torsion spring's)
  std::vector<size_t> solidAt, overMaxAt, underMinAt;
  std::string refused; // the first refusal, worded; "" when none
};
// The spring at every sample of `run`. `driverSpeed` (driver units per
// second: rad/s or mm/s), when given, gives a damper its force.
OverRun Over(const Spring& s, const Ends& ends, const AssemblyDocument& asmDoc,
             const motion::Result& run,
             std::optional<double> driverSpeed = std::nullopt);

// A placement's world at a sample: the run's, else where it stands.
glm::dmat4 WorldAt(const motion::Sample& smp, const AssemblyDocument& asmDoc,
                   uint64_t occ);

} // namespace spring
