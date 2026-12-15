// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"

// What the spring RPCs answer (src/remote/RemoteSprings.cpp,
// docs/assemblies/README.md#springs), and a motion run's spring summary.
// Result structs and their field lists only: tools/rpc_results_scan.py reads
// this file.
namespace remote {

// One end: a Frame of a part or a point in its coordinates, and where it
// stands now (world).
struct SpringEndRow {
  uint64_t occurrence;
  std::optional<std::vector<uint64_t>> inner_path;
  std::optional<uint64_t> frame;
  std::optional<std::array<double, 3>> point_mm;
  std::optional<std::array<double, 3>> at_mm;
};
LOBOLE_RESULT(SpringEndRow, occurrence, inner_path, frame, point_mm, at_mm)

struct SpringTableRowR {
  double length_mm;
  double force_n;
};
LOBOLE_RESULT(SpringTableRowR, length_mm, force_n)

// A spring as it is defined and where it stands: `length_mm`, `force_n`
// (positive pushing its ends apart; a damper's is null) and `state` (ok,
// solid, over_max), or `error` when it does not stand.
struct SpringRow {
  uint64_t id;
  std::string name;
  std::string kind;
  SpringEndRow a;
  SpringEndRow b;
  std::optional<double> free_length_mm;
  std::optional<double> rate_n_per_mm;
  std::optional<std::vector<SpringTableRowR>> table;
  std::optional<double> preload_n;
  std::optional<double> wire_d_mm;
  std::optional<double> coil_d_mm;
  std::optional<double> coils;
  std::optional<double> damping_n_s_per_mm;
  std::optional<double> body_d_mm;
  std::optional<double> body_length_mm;
  std::optional<double> rod_d_mm;
  double solid_length_mm;
  std::optional<double> max_length_mm;
  std::optional<std::string> material;
  uint64_t part_id;
  uint64_t occurrence;
  std::optional<double> length_mm;
  std::optional<double> force_n;
  std::optional<std::string> state;
  std::optional<std::string> error;
};
LOBOLE_RESULT(SpringRow, id, name, kind, a, b, free_length_mm, rate_n_per_mm,
              table, preload_n, wire_d_mm, coil_d_mm, coils, damping_n_s_per_mm,
              body_d_mm, body_length_mm, rod_d_mm, solid_length_mm,
              max_length_mm, material, part_id, occurrence, length_mm, force_n,
              state, error)

struct SpringList {
  std::vector<SpringRow> springs;
};
LOBOLE_RESULT(SpringList, springs)

struct SpringRemoved {
  uint64_t removed;
};
LOBOLE_RESULT(SpringRemoved, removed)

// One sample of a run: the length, its rate per driver unit (mm per degree
// or per mm), the force (null, with `why`, for a damper without a speed or
// a length outside a table) and the state.
struct SpringSampleRow {
  size_t sample;
  double driver;
  bool solved;
  double length_mm;
  double length_per_driver;
  remote::Nullable<double> force_n;
  std::optional<std::string> why;
  std::string state;
};
LOBOLE_RESULT(SpringSampleRow, sample, driver, solved, length_mm,
              length_per_driver, force_n, why, state)

// A spring over a run: its range, where it is solid or past its maximum,
// and the first refusal worded (`refused`).
struct MotionSpring {
  uint64_t spring;
  std::string name;
  std::string kind;
  double min_length_mm;
  double max_length_mm;
  std::optional<double> min_force_n;
  std::optional<double> max_force_n;
  std::vector<size_t> solid_at;
  std::vector<size_t> over_max_at;
  std::optional<std::string> refused;
  std::optional<std::vector<SpringSampleRow>> samples;
};
LOBOLE_RESULT(MotionSpring, spring, name, kind, min_length_mm, max_length_mm,
              min_force_n, max_force_n, solid_at, over_max_at, refused, samples)

struct SpringReport {
  uint64_t study;
  std::string driver_unit;
  std::optional<double> driver_speed;
  bool clean;
  std::vector<MotionSpring> springs;
};
LOBOLE_RESULT(SpringReport, study, driver_unit, driver_speed, clean, springs)

// One free degree of freedom at rest (spring_equilibrium): a mate's
// rotation (`unit` deg) or offset (mm), where it started and where it
// rests; the generalised force left on it (`force_unit` N*mm about a turn,
// N along a slide) and its stiffness there (N*mm/deg or N/mm).
struct RestCoordinate {
  uint64_t mate;
  std::string name;
  std::string dof;
  std::string unit;
  double start;
  double value;
  double force_left;
  std::string force_unit;
  double stiffness;
};
LOBOLE_RESULT(RestCoordinate, mate, name, dof, unit, start, value, force_left,
              force_unit, stiffness)

struct RestSpring {
  uint64_t spring;
  std::string name;
  double length_mm;
  double force_n;
};
LOBOLE_RESULT(RestSpring, spring, name, length_mm, force_n)

// An occurrence the rest moved: where its origin stands, and how far it
// moved from where it stood.
struct RestOccurrence {
  uint64_t occurrence;
  std::string name;
  std::array<double, 3> position_mm;
  double moved_mm;
};
LOBOLE_RESULT(RestOccurrence, occurrence, name, position_mm, moved_mm)

struct RestPose {
  std::vector<RestCoordinate> coordinates;
  std::vector<RestSpring> springs;
  std::vector<RestOccurrence> occurrences;
  double residual;
  int iterations;
  int dampers;
  std::optional<std::string> note;
};
LOBOLE_RESULT(RestPose, coordinates, springs, occurrences, residual, iterations,
              dampers, note)

struct RestSample {
  size_t sample;
  double driver;
  std::optional<RestPose> rest;
  std::optional<std::string> refused;
};
LOBOLE_RESULT(RestSample, sample, driver, rest, refused)

struct SpringEquilibriumAnswer {
  std::optional<RestPose> rest;
  bool left;
  std::optional<uint64_t> study;
  std::optional<std::string> driver_unit;
  std::optional<std::vector<RestSample>> samples;
  std::optional<size_t> refused_samples;
};
LOBOLE_RESULT(SpringEquilibriumAnswer, rest, left, study, driver_unit, samples,
              refused_samples)

} // namespace remote
