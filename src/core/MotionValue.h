// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// A geometric reading over a motion study
// (docs/requirements/README.md#motion-values): camber, toe, a damper's
// length, a wheel centre's height, a mate's value, read at every sample of
// a study's run, as a function of the driver or of a second reading, and
// one number taken from that curve -- the value at a place, its slope there
// (camber gain, a motion ratio), its least, its most or its span (bump
// steer).
//
// A reading's points and directions ride on occurrences: a point in the
// part's own coordinates, or a mate anchor (a Frame, a face, snap edges),
// which ConnectorLocalFrame resolves exactly as a mate does, so a face
// moved in its part moves the reading. Only top-level placements are
// followed, as a clearance over a study follows them.

#include "core/AssemblySolve.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"

#include <glm/glm.hpp>
#include <nlohmann/json.hpp>

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace motionvalue {

// A point on an occurrence: `local` in its part's coordinates, or an
// anchor's origin.
struct Point {
  uint64_t occurrence = 0;
  bool anchored = false;
  Connector connector; // when anchored (its occurrenceId = occurrence)
  glm::dvec3 local{0.0};
};

// A direction: fixed in the assembly's frame (`world`), in an occurrence's
// part coordinates, or an anchor's Z.
struct Direction {
  bool world = false;
  glm::dvec3 vec{0.0}; // world, or part coordinates
  uint64_t occurrence = 0;
  bool anchored = false;
  Connector connector;
};

enum class Quantity { Angle, Distance, Position, Mate };

struct Reading {
  Quantity quantity = Quantity::Angle;
  Point pa, pb;                   // distance (both), position (pa)
  Direction da, db;               // angle
  std::optional<glm::dvec3> axis; // angle: about; distance/position: along
  uint64_t mate = 0;              // mate
};

enum class Take { At, Slope, Min, Max, Span };

struct Spec {
  Reading reading;
  std::optional<Reading> against; // none: the study's driver
  std::optional<Take> take;
  std::optional<double> at; // in the against's unit
};

// The accepted words, for refusals.
inline constexpr const char* kQuantities = "angle, distance, position, mate";
inline constexpr const char* kTakes = "at, slope, min, max, span";

// {reading, against?, take?, at?} as a requirement's measure or the
// motion_value RPC holds them (other keys are the caller's). Throws a
// refusal naming what is accepted: an unknown quantity or take, a missing
// operand, a direction of no length, `at` with a take that does not read
// it or missing from one that does. `needTake`: a requirement must say what
// it takes; the RPC may ask for the curve alone.
Spec ParseSpec(const nlohmann::json& m, bool needTake);

// Why the spec's references do not resolve in `asmDoc` (an occurrence or a
// mate that is gone, a nested occurrence), or empty.
std::string WhyNot(const AssemblyDocument& asmDoc, const Spec& spec);

// One reading per solved sample, in sample order.
struct Series {
  std::vector<double> driver; // the study's driver, deg or mm
  std::vector<double> x;      // the against reading (the driver when none)
  std::vector<double> y;      // the reading
  std::string xUnit, yUnit;   // "deg" or "mm"
  std::string driverUnit;
};

// The spec's readings at every sample of `result`. Throws with the reason
// the curve has no meaning: a sample that did not solve, an anchor that no
// longer resolves, an occurrence the run did not place, a mate that does
// not move in the study.
Series Evaluate(const AssemblyDocument& asmDoc,
                const assembly::PartResolver& parts,
                const assembly::AssemblyResolver& assemblies,
                const MotionStudy& study, const motion::Result& result,
                const Spec& spec);

struct Value {
  double value = 0.0;
  std::string unit;  // the reading's, or "<reading>/<against>" for a slope
  size_t sample = 0; // min/max: where; at/slope: the nearest sample
};

// The spec's take of `series`. Throws for at/slope when `at` is outside the
// sampled range (never extrapolated) or the against reading turns back
// over the samples (so `at` names more than one place), and for a slope
// over fewer than three samples.
Value TakeOf(const Series& series, const Spec& spec);

// The series and the take as the RPC and a requirement's detail say them.
nlohmann::json SeriesJson(const Series& series);

} // namespace motionvalue
