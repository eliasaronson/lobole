// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"

// What the motion-study RPCs answer (src/remote/RemoteMotion.cpp,
// docs/assemblies/motion.md). Result structs and their field lists only:
// tools/rpc_results_scan.py reads this file.
namespace remote {

// --- list_motion_studies -----------------------------------------------------

// A motion study as the file holds it (DocumentIO::MotionStudyToJson), in
// the surface's units (`from`/`to` in degrees for a rotation), and whether
// it has a result and a run in progress.
struct MotionStudyRow {
  bool check_clash;
  std::string clash_mode;
  std::string driver_dof;
  uint64_t driver_mate;
  std::optional<std::vector<uint64_t>> driver_path;
  double from;
  bool has_result;
  uint64_t id;
  int max_refine;
  std::string name;
  bool running;
  int samples;
  double to;
  std::string type;
  std::string unit;
  std::optional<bool> clean;
  std::optional<bool> collision_checked;
  std::optional<bool> stale;
  std::optional<double> clash_deflection_mm;
  std::optional<uint64_t> configuration;
  std::optional<std::string> why_not;
  std::optional<std::string> from_expr;
  std::optional<std::string> to_expr;
  std::optional<std::string> samples_expr;
  std::optional<std::string> clash_deflection_mm_expr;
};
LOBOLE_RESULT(MotionStudyRow, check_clash, clash_mode, driver_dof, driver_mate,
              driver_path, from, has_result, id, max_refine, name, running,
              samples, to, type, unit, clean, collision_checked, stale,
              clash_deflection_mm, configuration, why_not, from_expr, to_expr,
              samples_expr, clash_deflection_mm_expr)

struct MotionStudyList {
  std::vector<MotionStudyRow> studies;
};
LOBOLE_RESULT(MotionStudyList, studies)

// --- check_followers ---------------------------------------------------------
//
// A follower that turns reports its DOF in degrees (`_deg` keys), one that
// slides in millimetres (`_mm`): each such key is a pair of optional fields,
// one of which is on the wire.

// A sample where the follower enters a cut across the width.
struct FollowerFailure {
  size_t sample;
  std::optional<double> clash_mm;
  std::optional<double> clash_deg;
  std::optional<double> gap_mm;
  std::optional<double> gap_deg;
  double across_mm;
};
LOBOLE_RESULT(FollowerFailure, sample, clash_mm, clash_deg, gap_mm, gap_deg,
              across_mm)

// The contact and the force on the cam in the cam part's own frame.
struct FollowerInCamPart {
  std::array<double, 3> contact_mm;
  std::array<double, 3> force_on_cam_n;
};
LOBOLE_RESULT(FollowerInCamPart, contact_mm, force_on_cam_n)

// One sample: its pressure angle and deviation where the check has them,
// and with a speed the loads where the force is known.
struct FollowerSampleRow {
  size_t sample;
  double cam_deg;
  std::optional<double> pressure_angle_deg;
  std::optional<double> deviation_mm;
  std::optional<double> deviation_deg;
  std::optional<double> contact_force_n;
  std::optional<double> force_along_follower_n;
  std::optional<double> force_along_follower_n_m;
  std::optional<double> cam_torque_n_mm;
  std::optional<double> driver_torque_n_mm;
  std::optional<std::array<double, 3>> contact_mm;
  std::optional<std::array<double, 3>> force_on_cam_n;
  std::optional<FollowerInCamPart> in_cam_part;
};
LOBOLE_RESULT(FollowerSampleRow, sample, cam_deg, pressure_angle_deg,
              deviation_mm, deviation_deg, contact_force_n,
              force_along_follower_n, force_along_follower_n_m, cam_torque_n_mm,
              driver_torque_n_mm, contact_mm, force_on_cam_n, in_cam_part)

// `ok` is the verdict against `limit_deg`, or "unchecked" without one.
struct FollowerPressureAngle {
  double max_deg;
  double at_cam_deg;
  std::optional<double> limit_deg;
  std::variant<bool, std::string> ok;
};
LOBOLE_RESULT(FollowerPressureAngle, max_deg, at_cam_deg, limit_deg, ok)

// Cam angle ranges are [from, to] in degrees.
struct FollowerCurvature {
  double min_cam_convex_mm;
  double min_cam_concave_mm;
  double follower_radius_mm;
  std::vector<std::array<double, 2>> bridges_deg;
};
LOBOLE_RESULT(FollowerCurvature, min_cam_convex_mm, min_cam_concave_mm,
              follower_radius_mm, bridges_deg)

// An occurrence that moves with the follower, and its mass.
struct FollowerMovingRow {
  uint64_t occurrence;
  std::string name;
  double mass_g;
};
LOBOLE_RESULT(FollowerMovingRow, occurrence, name, mass_g)

// A drop: where, how far and how long it falls; `turn_deg` and `lands` at
// the speed asked about.
struct FollowerDrop {
  bool jams;
  double at_cam_deg;
  std::optional<double> height_mm;
  std::optional<double> height_deg;
  double fall_s;
  double dwell_deg;
  double drop_rpm;
  std::optional<double> turn_deg;
  std::optional<bool> lands;
};
LOBOLE_RESULT(FollowerDrop, jams, at_cam_deg, height_mm, height_deg, fall_s,
              dwell_deg, drop_rpm, turn_deg, lands)

// Whether gravity holds the follower on: a liftoff speed is null when it
// never leaves.
struct FollowerGravity {
  bool held;
  std::vector<std::array<double, 2>> not_held_deg;
  remote::Nullable<double> liftoff_rpm;
  remote::Nullable<double> liftoff_cam_rpm;
  double liftoff_at_cam_deg;
  double driver_per_cam;
  std::vector<FollowerMovingRow> moving;
  std::vector<FollowerDrop> drops;
};
LOBOLE_RESULT(FollowerGravity, held, not_held_deg, liftoff_rpm, liftoff_cam_rpm,
              liftoff_at_cam_deg, driver_per_cam, moving, drops)

// The worst sample of a load.
struct FollowerWorst {
  double value;
  size_t sample;
  double cam_deg;
};
LOBOLE_RESULT(FollowerWorst, value, sample, cam_deg)

// The loads at a speed.
struct FollowerForces {
  double speed_rpm;
  size_t samples_known;
  std::optional<FollowerWorst> max_contact_force_n;
  std::optional<FollowerWorst> max_driver_torque_n_mm;
};
LOBOLE_RESULT(FollowerForces, speed_rpm, samples_known, max_contact_force_n,
              max_driver_torque_n_mm)

// No speed, no loads.
struct FollowerForcesUnchecked {
  bool checked;
  std::string why;
};
LOBOLE_RESULT(FollowerForcesUnchecked, checked, why)

struct FollowerRelationRow {
  uint64_t relation;
  uint64_t cam;
  uint64_t follower;
  size_t samples;
  size_t samples_in_drops;
  bool touching;
  std::optional<double> clash_mm;
  std::optional<double> clash_deg;
  std::optional<double> gap_mm;
  std::optional<double> gap_deg;
  double tolerance_mm;
  std::vector<FollowerFailure> failures;
  std::vector<size_t> study_clashes;
  std::vector<FollowerSampleRow> per_sample;
  std::optional<std::string> touching_why;
  FollowerPressureAngle pressure_angle;
  FollowerCurvature curvature;
  std::optional<double> deviation_mm;
  std::optional<double> deviation_deg;
  std::optional<double> deviation_at_cam_deg;
  std::optional<double> fit_deviation_mm;
  std::optional<double> mate_zero_mm;
  std::optional<double> mate_zero_deg;
  FollowerGravity gravity;
  std::optional<bool> holds_at_speed;
  std::variant<FollowerForces, FollowerForcesUnchecked> forces;
};
LOBOLE_RESULT(FollowerRelationRow, relation, cam, follower, samples,
              samples_in_drops, touching, clash_mm, clash_deg, gap_mm, gap_deg,
              tolerance_mm, failures, study_clashes, per_sample, touching_why,
              pressure_angle, curvature, deviation_mm, deviation_deg,
              deviation_at_cam_deg, fit_deviation_mm, mate_zero_mm,
              mate_zero_deg, gravity, holds_at_speed, forces)

struct FollowerDriverTorqueSample {
  size_t sample;
  double driver_torque_n_mm;
};
LOBOLE_RESULT(FollowerDriverTorqueSample, sample, driver_torque_n_mm)

// The driver's torque summed over the relations, at the samples every one
// has a force; `max` null when there is none.
struct FollowerDriverTorque {
  std::vector<FollowerDriverTorqueSample> per_sample;
  remote::Nullable<FollowerDriverTorqueSample> max;
};
LOBOLE_RESULT(FollowerDriverTorque, per_sample, max)

struct FollowerCheckAnswer {
  uint64_t study;
  std::optional<double> speed_rpm;
  std::vector<FollowerRelationRow> relations;
  std::optional<FollowerDriverTorque> driver_torque;
};
LOBOLE_RESULT(FollowerCheckAnswer, study, speed_rpm, relations, driver_torque)

// --- motion_value ------------------------------------------------------------

// One sample of the curve: the driver, the against reading and the reading.
struct MotionValueSample {
  double driver;
  double x;
  double y;
};
LOBOLE_RESULT(MotionValueSample, driver, x, y)

// The curve (motionvalue::SeriesJson), its ranges, and with a take its one
// number.
struct MotionValueAnswer {
  uint64_t study;
  std::string driver_unit;
  std::string x_unit;
  std::string y_unit;
  std::array<double, 2> x_range;
  std::array<double, 2> y_range;
  std::vector<MotionValueSample> samples;
  std::optional<std::string> take;
  std::optional<double> at;
  std::optional<double> value;
  std::optional<std::string> unit;
  std::optional<size_t> sample;
  std::optional<double> at_driver;
};
LOBOLE_RESULT(MotionValueAnswer, study, driver_unit, x_unit, y_unit, x_range,
              y_range, samples, take, at, value, unit, sample, at_driver)

} // namespace remote
