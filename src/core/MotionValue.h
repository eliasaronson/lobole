// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// A geometric reading over a motion study
// (docs/requirements/README.md#motion-values): camber, toe, a damper's
// length, a wheel centre's height, a mate's value, or a point/direction
// constructed from others (intersect, velocity, square_to, instant_centre,
// lowest_on, mirror), or a formula over named readings and project variables,
// read at every sample of a study's run, as a function of the driver or of a
// second reading, and one number taken from that curve -- the value at a place,
// its slope there (camber gain, a motion ratio), its least, its most or its
// span (bump steer).
//
// Base points and directions ride on occurrences: a point in the part's own
// coordinates, or a mate anchor (a Frame, a face, snap edges), which
// ConnectorLocalFrame resolves exactly as a mate does, so a face moved in its
// part moves the reading. A point or direction may also ride on a MOVING
// occurrence inside a flexible placement, named by its path [placement,
// occurrence] as a study's trace names one.

#include "core/AssemblySolve.h"
#include "core/Expression.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"

#include <glm/glm.hpp>
#include <nlohmann/json.hpp>

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <variant>
#include <vector>

namespace motionvalue {

struct Point;
struct Direction;

struct Plane {
  std::shared_ptr<const Direction> normal;
  std::shared_ptr<const Point> through; // nullptr -> world origin [0, 0, 0]
};

struct Line {
  enum class Kind { Through, PointDir };
  Kind kind = Kind::Through;
  std::shared_ptr<const Point> a;
  std::shared_ptr<const Point> b;       // Through
  std::shared_ptr<const Direction> dir; // PointDir
};

struct Circle {
  std::shared_ptr<const Point> centre;
  std::shared_ptr<const Direction> axis;
  double radiusMm = 0.0;
};

// A point on an occurrence (`local` in its part's coordinates or an anchor's
// origin), or constructed at every sample (`intersect`, `instant_centre`,
// `lowest_on`, `mirror`).
struct Point {
  struct Fixed {
    uint64_t occurrence = 0;
    // A moving occurrence of the flexible placement `occurrence`, by its id
    // in that sub-assembly (the path [occurrence, inner]); 0 = the
    // placement itself. `local` is then in the inner part's coordinates.
    uint64_t inner = 0;
    bool anchored = false;
    Connector connector; // when anchored (its occurrenceId = occurrence)
    glm::dvec3 local{0.0};
  };
  struct Intersect {
    Line a, b;
    Plane plane;
  };
  struct InstantCentre {
    uint64_t of = 0;
    std::optional<uint64_t> relativeTo;
    Plane plane;
  };
  struct LowestOn {
    Circle circle;
    std::shared_ptr<const Direction> along;
  };
  struct Mirror {
    std::shared_ptr<const Point> point;
    Plane plane;
  };
  // Its first member, written out: GCC 13 finds no default constructor in a
  // variant of structs nested in the class that holds it.
  std::variant<Fixed, Intersect, InstantCentre, LowestOn, Mirror> value =
      Fixed{};
};

// A direction: fixed in the assembly's frame (`world`), in an occurrence's
// part coordinates, an anchor's Z, or constructed (`velocity`, `square_to`,
// `mirror`).
struct Direction {
  struct World {
    glm::dvec3 vec{0.0};
  };
  struct Occurrence {
    uint64_t occurrence = 0;
    uint64_t inner = 0; // as Point::Fixed's
    bool anchored = false;
    Connector connector;
    glm::dvec3 vec{0.0};
  };
  struct Velocity {
    std::shared_ptr<const Point> of;
    std::optional<uint64_t> relativeTo;
  };
  struct SquareTo {
    std::shared_ptr<const Direction> direction;
    std::shared_ptr<const Direction> normal;
  };
  struct Mirror {
    std::shared_ptr<const Direction> direction;
    Plane plane;
  };
  std::variant<World, Occurrence, Velocity, SquareTo, Mirror> value =
      World{}; // as Point's
};

enum class Quantity { Angle, Distance, Position, Mate, Extent };

struct Reading {
  Quantity quantity = Quantity::Angle;
  Point pa, pb;                   // distance (both), position (pa)
  Direction da, db;               // angle
  std::optional<glm::dvec3> axis; // angle: about; distance/position: along
  uint64_t mate = 0;              // mate
  // extent: the occurrence chains ({12}, {2, 17}) whose bodies' farthest
  // reach along `axis` is read (docs/requirements/README.md#motion-values)
  std::vector<std::vector<uint64_t>> of;
};

enum class Take { At, Slope, Min, Max, Span };

struct Spec {
  std::optional<Reading> reading;
  std::map<std::string, Reading> readings; // formula: name -> reading
  std::optional<std::string> expression;
  std::optional<std::string> unit; // optional unit for formula reading
  std::optional<Reading> against;  // none: the study's driver
  std::optional<Take> take;
  std::optional<double> at; // in the against's unit
};

// The accepted words, for refusals.
inline constexpr const char* kQuantities =
    "angle, distance, position, mate, extent";
inline constexpr const char* kTakes = "at, slope, min, max, span";
inline constexpr const char* kPointConstructions =
    "intersect, instant_centre, lowest_on, mirror";
inline constexpr const char* kDirectionConstructions =
    "velocity, square_to, mirror";
inline constexpr const char* kLineForms =
    "{through: [point, point]} or {point, direction}";

// {reading | (readings, expression, unit?), against?, take?, at?} as a
// requirement's measure or the motion_value RPC holds them (other keys are
// the caller's). Throws a refusal naming what is accepted: an unknown quantity,
// construction or take, a missing operand, a direction of no length, `at` with
// a take that does not read it or missing from one that does, or an invalid
// formula expression. `needTake`: a requirement must say what it takes; the
// RPC may ask for the curve alone.
Spec ParseSpec(const nlohmann::json& m, bool needTake);

// Why the spec's references do not resolve in `asmDoc` (an occurrence or a
// mate that is gone, a nested occurrence, a path into a placement that is
// not flexible, naming the flexible ones), or empty.
std::string WhyNot(const AssemblyDocument& asmDoc, const Spec& spec);

// One reading per solved sample, in sample order.
struct Series {
  std::vector<double> driver; // the study's driver, deg or mm
  std::vector<double> x;      // the against reading (the driver when none)
  std::vector<double> y;      // the reading
  std::string xUnit, yUnit;   // "deg", "mm", or the formula's unit
  std::string driverUnit;
  // Coordinates per sample in world mm when the reading constructs points.
  std::optional<std::vector<glm::dvec3>> pointsMm;
};

// The spec's readings at every sample of `result`. Throws with the reason
// the curve has no meaning: a sample that did not solve, an anchor that no
// longer resolves, an occurrence the run did not place, a mate that does
// not move in the study, parallel lines in `intersect`, or a translating body
// in `instant_centre`.
Series Evaluate(const AssemblyDocument& asmDoc,
                const assembly::PartResolver& parts,
                const assembly::AssemblyResolver& assemblies,
                const MotionStudy& study, const motion::Result& result,
                const Spec& spec, const SymbolTable& projectSymbols = {});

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
