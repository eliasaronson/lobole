// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"
#include "remote/results/AssemblyResults.h"
#include "remote/results/CommonResults.h"
#include "remote/results/SpringResults.h"

// What the motion-study RPCs answer (src/remote/RemoteMotion.cpp,
// docs/assemblies/motion.md). Result structs and their field lists only:
// tools/rpc_results_scan.py reads this file.
namespace remote {

// --- list_motion_studies -----------------------------------------------------

// A motion study as the file holds it (DocumentIO::MotionStudyToJson), in
// the surface's units (`from`/`to` in degrees for a rotation), and whether
// it has a result and a run in progress.
// A mate a study holds for its run (docs/assemblies/README.md
// #holding-a-second-mate): degrees for a rotation, mm for an offset.
struct MotionHoldRow {
  uint64_t mate;
  std::optional<std::vector<uint64_t>> path;
  std::optional<double> value_deg;
  std::optional<double> value_mm;
};
LOBOLE_RESULT(MotionHoldRow, mate, path, value_deg, value_mm)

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
  std::optional<std::vector<MotionHoldRow>> holds;
};
LOBOLE_RESULT(MotionStudyRow, check_clash, clash_mode, driver_dof, driver_mate,
              driver_path, from, has_result, id, max_refine, name, running,
              samples, to, type, unit, clean, collision_checked, stale,
              clash_deflection_mm, configuration, why_not, from_expr, to_expr,
              samples_expr, clash_deflection_mm_expr, holds)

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

// A relation's check but its per-sample table: what a follower
// requirement keeps as its detail.
struct FollowerRelationCore {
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
LOBOLE_RESULT(FollowerRelationCore, relation, cam, follower, samples,
              samples_in_drops, touching, clash_mm, clash_deg, gap_mm, gap_deg,
              tolerance_mm, failures, study_clashes, touching_why,
              pressure_angle, curvature, deviation_mm, deviation_deg,
              deviation_at_cam_deg, fit_deviation_mm, mate_zero_mm,
              mate_zero_deg, gravity, holds_at_speed, forces)

struct FollowerRelationRow : FollowerRelationCore {
  std::vector<FollowerSampleRow> per_sample;
};
LOBOLE_RESULT_EXTENDS(FollowerRelationRow, FollowerRelationCore, per_sample)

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

// The curve (motionvalue::SeriesJson), its ranges, constructed point path
// (`points_mm`, when the reading constructs points), and with a take its one
// number.
struct MotionValueAnswer {
  uint64_t study;
  std::string driver_unit;
  std::string x_unit;
  std::string y_unit;
  std::array<double, 2> x_range;
  std::array<double, 2> y_range;
  std::vector<MotionValueSample> samples;
  std::optional<std::vector<std::array<double, 3>>> points_mm;
  std::optional<std::string> take;
  std::optional<double> at;
  std::optional<double> value;
  std::optional<std::string> unit;
  std::optional<size_t> sample;
  std::optional<double> at_driver;
};
LOBOLE_RESULT(MotionValueAnswer, study, driver_unit, x_unit, y_unit, x_range,
              y_range, samples, points_mm, take, at, value, unit, sample,
              at_driver)

// motion_clearance (docs/assemblies/README.md#nearest-approach-over-a-motion):
// a pair's nearest approach over the studies -- its gap, or a clash with
// the overlap's volume, never a negative gap -- and where it is.
struct MotionClearancePair {
  // id chains, "2/17"
  std::string a;
  std::string b;
  std::string a_name;
  std::string b_name;
  std::optional<double> gap_mm;
  std::optional<bool> clash;
  std::optional<double> volume_mm3;
  uint64_t study;
  size_t sample;
  std::optional<double> driver_deg;
  std::optional<double> driver_mm;
};
LOBOLE_RESULT(MotionClearancePair, a, b, a_name, b_name, gap_mm, clash,
              volume_mm3, study, sample, driver_deg, driver_mm)

struct MotionClearanceAnswer {
  std::vector<uint64_t> studies;
  std::string mode;
  double within_mm;
  // Nearest first, up to `limit`; `pairs_within` all of them before the
  // limit, `pairs_screened` those that move relative to each other,
  // `pairs_measured` those whose boxes came within within_mm,
  // `pairs_rigid` those dropped as never moving relative to each other.
  // `deflection_mm`: mesh mode's coarsest tolerance; `clash`: the nearest
  // pair overlaps.
  std::vector<MotionClearancePair> pairs;
  size_t pairs_within;
  size_t pairs_screened;
  size_t pairs_measured;
  size_t pairs_rigid;
  std::optional<double> deflection_mm;
  std::optional<bool> clash;
};
LOBOLE_RESULT(MotionClearanceAnswer, studies, mode, within_mm, pairs,
              pairs_within, pairs_screened, pairs_measured, pairs_rigid,
              deflection_mm, clash)

// mate_range (docs/assemblies/README.md#finding-a-mates-range): a pair of
// parts by their id chains ("2/17") and names, and the exact overlap: at
// the first clashing value for the pair that ends a direction, where the
// mate stands for one left out.
struct MateRangePair {
  std::string a;
  std::string b;
  std::string a_name;
  std::string b_name;
  double volume_mm3;
  std::array<double, 3> centroid_mm;
};
LOBOLE_RESULT(MateRangePair, a, b, a_name, b_name, volume_mm3, centroid_mm)

// One end of the range: `state` collides | free | locked | limit; `limit_*`
// the mate's value there (the last clear one, the last that solves, or for
// free the start plus the bound); `clash_at_*` the first clashing value;
// `why` what the solve said for locked and limit; `text` the end as a line.
struct MateRangeEndRow {
  std::string state;
  std::optional<double> limit_deg;
  std::optional<double> limit_mm;
  std::optional<double> clash_at_deg;
  std::optional<double> clash_at_mm;
  std::optional<MateRangePair> pair;
  std::optional<std::string> why;
  size_t steps;
  std::string text;
};
LOBOLE_RESULT(MateRangeEndRow, state, limit_deg, limit_mm, clash_at_deg,
              clash_at_mm, pair, why, steps, text)

struct MateRangeAnswer {
  uint64_t mate;
  std::string name;
  // "rotation" or "offset".
  std::string dof;
  std::optional<double> start_deg;
  std::optional<double> start_mm;
  MateRangeEndRow max;
  MateRangeEndRow min;
  // Pairs overlapping where the mate stands, left out of the search.
  std::vector<MateRangePair> excluded;
  std::vector<std::string> moving;
  // The step, the bound each way and the bisection's resolution, in the
  // DOF's unit; `step_stated` false when derived from the parts: the
  // fastest moving point travels `rate_mm` per degree or mm, and the
  // thinnest body in reach is `thin_mm` across.
  std::optional<double> step_deg;
  std::optional<double> step_mm;
  std::optional<double> bound_deg;
  std::optional<double> bound_mm;
  std::optional<double> resolution_deg;
  std::optional<double> resolution_mm;
  bool step_stated;
  double rate_mm;
  double thin_mm;
  size_t solves;
  size_t pairs_screened;
  size_t mesh_checks;
  size_t exact_checks;
  // pairs a seat answered with no boolean: a pose already found clear up
  // to the two bodies' own turns, or a ball turning in its socket
  size_t exact_reused;
  double seconds;
  // `apply`: the range written, each end pulled in by the margin.
  std::optional<bool> applied;
  std::optional<std::array<double, 2>> limits_deg;
  std::optional<std::array<double, 2>> limits_mm;
  // The assembly or a part it reads changed while it searched: the range
  // is for the assembly as it was asked (and an `apply` is refused).
  std::optional<std::string> overtaken;
};
LOBOLE_RESULT(MateRangeAnswer, mate, name, dof, start_deg, start_mm, max, min,
              excluded, moving, step_deg, step_mm, bound_deg, bound_mm,
              resolution_deg, resolution_mm, step_stated, rate_mm, thin_mm,
              solves, pairs_screened, mesh_checks, exact_checks, exact_reused,
              seconds, applied, limits_deg, limits_mm, overtaken)

// --- the study edits ---------------------------------------------------------

// add_motion_study, set_motion_study: the study as list_motion_studies lists
// it, without what only the list says.
struct MotionStudyEdited {
  bool check_clash;
  std::string clash_mode;
  std::string driver_dof;
  uint64_t driver_mate;
  std::optional<std::vector<uint64_t>> driver_path;
  double from;
  uint64_t id;
  int max_refine;
  std::string name;
  int samples;
  double to;
  std::string type;
  std::string unit;
  std::optional<double> clash_deflection_mm;
  std::optional<uint64_t> configuration;
  std::optional<std::string> why_not;
  std::optional<std::string> from_expr;
  std::optional<std::string> to_expr;
  std::optional<std::string> samples_expr;
  std::optional<std::string> clash_deflection_mm_expr;
  std::optional<std::vector<RequirementChange>> requirements;
  std::optional<std::vector<MotionHoldRow>> holds;
};
LOBOLE_RESULT(MotionStudyEdited, check_clash, clash_mode, driver_dof,
              driver_mate, driver_path, from, id, max_refine, name, samples, to,
              type, unit, clash_deflection_mm, configuration, why_not,
              from_expr, to_expr, samples_expr, clash_deflection_mm_expr,
              requirements, holds)

// remove_motion_study: the study's id.
struct MotionStudyRemoved {
  uint64_t removed;
  std::optional<std::vector<RequirementChange>> requirements;
};
LOBOLE_RESULT(MotionStudyRemoved, removed, requirements)

// --- a run's result
// ------------------------------------------------------------ A side inside a
// flexible placement also says its path, [placement, occurrence]: `a`/`b` stay
// the top-level ids.

// Two occurrences that met: appeared, or touching on the surface only.
struct MotionPair {
  uint64_t a;
  uint64_t b;
  std::string a_name;
  std::string b_name;
  std::optional<std::array<uint64_t, 2>> a_path;
  std::optional<std::array<uint64_t, 2>> b_path;
};
LOBOLE_RESULT(MotionPair, a, b, a_name, b_name, a_path, b_path)

// A pair whose exact contact could not be computed, and why.
struct MotionUnknownContact {
  uint64_t a;
  uint64_t b;
  std::string a_name;
  std::string b_name;
  std::string reason;
  std::optional<std::array<uint64_t, 2>> a_path;
  std::optional<std::array<uint64_t, 2>> b_path;
};
LOBOLE_RESULT(MotionUnknownContact, a, b, a_name, b_name, reason, a_path,
              b_path)

// A clash: an exact check's volume and site, a mesh check's region that
// holds it (within_*).
struct MotionClash {
  uint64_t a;
  uint64_t b;
  std::string a_name;
  std::string b_name;
  bool rigid;
  std::optional<std::array<uint64_t, 2>> a_path;
  std::optional<std::array<uint64_t, 2>> b_path;
  std::optional<double> volume_mm3;
  std::optional<std::array<double, 3>> centroid_mm;
  std::optional<std::array<double, 3>> bbox_min_mm;
  std::optional<std::array<double, 3>> bbox_max_mm;
  std::optional<std::array<double, 3>> within_min_mm;
  std::optional<std::array<double, 3>> within_max_mm;
};
LOBOLE_RESULT(MotionClash, a, b, a_name, b_name, rigid, a_path, b_path,
              volume_mm3, centroid_mm, bbox_min_mm, bbox_max_mm, within_min_mm,
              within_max_mm)

// A free joint that jumped between branches at the finest step: the joint's
// move and the move expected in its own unit (_deg or _mm), the driver's
// value and step in the driver's.
struct MotionBranchJump {
  uint64_t mate;
  std::string name;
  std::string dof;
  std::optional<double> jump_deg;
  std::optional<double> jump_mm;
  std::optional<double> expected_deg;
  std::optional<double> expected_mm;
  std::optional<double> at_deg;
  std::optional<double> at_mm;
  std::optional<double> step_deg;
  std::optional<double> step_mm;
  std::optional<std::vector<uint64_t>> path;
};
LOBOLE_RESULT(MotionBranchJump, mate, name, dof, jump_deg, jump_mm,
              expected_deg, expected_mm, at_deg, at_mm, step_deg, step_mm, path)

// An occurrence's pose at a sample (position mm, orientation [x, y, z, w]):
// a top-level one by `occurrence`, one inside a flexible placement by
// `path`.
struct MotionPose {
  std::optional<uint64_t> occurrence;
  std::optional<std::array<uint64_t, 2>> path;
  std::array<double, 3> position;
  std::array<double, 4> orientation;
  std::optional<bool> mirrored;
};
LOBOLE_RESULT(MotionPose, occurrence, path, position, orientation, mirrored)

// A mate's value at a sample: its rotation in degrees, its offset in mm.
struct MotionMateValue {
  uint64_t mate;
  std::string name;
  std::optional<std::vector<uint64_t>> path;
  std::optional<double> rotation_deg;
  std::optional<double> offset;
};
LOBOLE_RESULT(MotionMateValue, mate, name, path, rotation_deg, offset)

struct MotionSample {
  size_t index;
  double t;
  double value;
  bool solved;
  int errored_mates;
  // what errored_mates counts, named; an inner one by its path
  std::optional<std::vector<SolveErrorRow>> errors;
  double residual_mm;
  std::vector<MotionClash> clashes;
  size_t joints_held_apart;
  std::vector<uint64_t> held_apart;
  std::optional<bool> refined;
  std::optional<MotionBranchJump> branch_jump;
  std::vector<MotionPair> touching;
  std::vector<MotionUnknownContact> unknown_contacts;
  std::optional<std::vector<MotionPose>> poses;
  std::optional<std::vector<MotionMateValue>> mates;
};
LOBOLE_RESULT(MotionSample, index, t, value, solved, errored_mates, errors,
              residual_mm, clashes, joints_held_apart, held_apart, refined,
              branch_jump, touching, unknown_contacts, poses, mates)

// Why a run ended before its last sample: a follower at its limit (the
// limit in the mate's unit, where it stopped in the driver's).
struct MotionLimitStop {
  std::string reason;
  uint64_t mate;
  std::string name;
  std::string value;
  size_t sample;
  std::string text;
  std::optional<std::vector<uint64_t>> path;
  std::optional<double> limit_deg;
  std::optional<double> limit_mm;
  std::optional<double> at_deg;
  std::optional<double> at_mm;
};
LOBOLE_RESULT(MotionLimitStop, reason, mate, name, value, sample, text, path,
              limit_deg, limit_mm, at_deg, at_mm)

// A press fit an exact check relieved, once per pair.
struct MotionPressFit {
  uint64_t a;
  uint64_t b;
  std::string a_name;
  std::string b_name;
  std::string fit;
  double interference_mm;
  double max_interference_mm;
  double volume_mm3;
  std::optional<std::array<uint64_t, 2>> a_path;
  std::optional<std::array<uint64_t, 2>> b_path;
};
LOBOLE_RESULT(MotionPressFit, a, b, a_name, b_name, fit, interference_mm,
              max_interference_mm, volume_mm3, a_path, b_path)

// A snap hook's nose through another part, once per pair and hook.
struct MotionSnapEngagement {
  uint64_t a;
  uint64_t b;
  std::string a_name;
  std::string b_name;
  std::string hook;
  uint64_t hook_id;
  double max_depth_mm;
  double undercut_mm;
  size_t first_sample;
  size_t last_sample;
  bool engaged_at_end;
  std::optional<std::array<uint64_t, 2>> a_path;
  std::optional<std::array<uint64_t, 2>> b_path;
};
LOBOLE_RESULT(MotionSnapEngagement, a, b, a_name, b_name, hook, hook_id,
              max_depth_mm, undercut_mm, first_sample, last_sample,
              engaged_at_end, a_path, b_path)

// A traced point: where it was at every sample (`points_mm`, [x, y, z] mm or
// null where the sample did not solve) and its extent over the solved ones
// (null when none did).
struct MotionTrace {
  std::string name;
  std::optional<uint64_t> occurrence;
  std::optional<std::array<uint64_t, 2>> path;
  std::array<double, 3> point_mm;
  remote::AnyValue points_mm;
  size_t unsolved_samples;
  remote::Nullable<std::array<double, 3>> min_mm;
  remote::Nullable<std::array<double, 3>> max_mm;
  remote::Nullable<std::array<double, 3>> extent_mm;
};
LOBOLE_RESULT(MotionTrace, name, occurrence, path, point_mm, points_mm,
              unsolved_samples, min_mm, max_mm, extent_mm)

// A run's result: every sample, what turning changed, and the verdict.
struct MotionResult {
  bool clean;
  size_t seated_contacts;
  std::vector<MotionPair> appeared;
  std::vector<MotionSample> samples;
  size_t worst_sample;
  size_t pairs_checked;
  size_t pairs_cached;
  size_t pairs_repeated;
  size_t pairs_executed;
  // the kernel's booleans among them; only of a run of this session
  std::optional<size_t> exact_checks;
  size_t pairs_unknown;
  std::string collision_status;
  size_t pairs_rigid;
  size_t pairs_rigid_checked;
  remote::Nullable<int> rigid_checked_at_sample;
  std::vector<MotionClash> rigid_clashes;
  double seconds;
  size_t refined_samples;
  size_t branch_jumps;
  int64_t samples_with_joints_held_apart;
  std::string unit;
  std::string table;
  std::optional<double> deflection_mm;
  std::optional<MotionLimitStop> stopped_by;
  std::optional<std::vector<MotionPressFit>> press_fits;
  std::optional<std::vector<MotionSnapEngagement>> snap_engagements;
  std::optional<std::string> relieves;
  std::optional<bool> cancelled;
  std::optional<std::string> error;
  std::optional<std::string> input_hash;
  Receipt receipt;
  std::optional<std::vector<MotionTrace>> trace;
  std::optional<bool> last_clean;
  std::optional<std::vector<MotionSpring>> springs;
};
LOBOLE_RESULT(MotionResult, clean, seated_contacts, appeared, samples,
              worst_sample, pairs_checked, pairs_cached, pairs_repeated,
              pairs_executed, exact_checks, pairs_unknown, collision_status,
              pairs_rigid, pairs_rigid_checked, rigid_checked_at_sample,
              rigid_clashes, seconds, refined_samples, branch_jumps,
              samples_with_joints_held_apart, unit, table, deflection_mm,
              stopped_by, press_fits, snap_engagements, relieves, cancelled,
              error, input_hash, receipt, trace, last_clean, springs)

// run_motion_study: the result as MotionResult has it, with whether it was
// reused and where the assembly was left; with `async`, only whether a job
// started (or a stored run stands for it).
struct MotionRun {
  std::optional<bool> started;
  std::optional<bool> running;
  std::optional<uint64_t> job;
  std::optional<std::string> kind;
  std::optional<bool> outlives_client;
  std::optional<bool> reused;
  std::optional<bool> clean;
  std::optional<size_t> seated_contacts;
  std::optional<std::vector<MotionPair>> appeared;
  std::optional<std::vector<MotionSample>> samples;
  std::optional<size_t> worst_sample;
  std::optional<size_t> pairs_checked;
  std::optional<size_t> pairs_cached;
  std::optional<size_t> pairs_repeated;
  std::optional<size_t> pairs_executed;
  std::optional<size_t> exact_checks;
  std::optional<size_t> pairs_unknown;
  std::optional<std::string> collision_status;
  std::optional<size_t> pairs_rigid;
  std::optional<size_t> pairs_rigid_checked;
  std::optional<remote::Nullable<int>> rigid_checked_at_sample;
  std::optional<std::vector<MotionClash>> rigid_clashes;
  std::optional<double> seconds;
  std::optional<size_t> refined_samples;
  std::optional<size_t> branch_jumps;
  std::optional<int64_t> samples_with_joints_held_apart;
  std::optional<std::string> unit;
  std::optional<std::string> table;
  std::optional<double> deflection_mm;
  std::optional<MotionLimitStop> stopped_by;
  std::optional<std::vector<MotionPressFit>> press_fits;
  std::optional<std::vector<MotionSnapEngagement>> snap_engagements;
  std::optional<std::string> relieves;
  std::optional<bool> cancelled;
  std::optional<std::string> error;
  std::optional<std::string> input_hash;
  std::optional<Receipt> receipt;
  std::optional<std::vector<MotionTrace>> trace;
  std::optional<int> left_at;
  std::optional<double> left_at_value;
  std::optional<uint64_t> left_solves;
  std::optional<std::vector<RequirementChange>> requirements;
  std::optional<std::vector<MotionSpring>> springs;
};
LOBOLE_RESULT(MotionRun, started, running, job, kind, outlives_client, reused,
              clean, seated_contacts, appeared, samples, worst_sample,
              pairs_checked, pairs_cached, pairs_repeated, pairs_executed,
              exact_checks, pairs_unknown, collision_status, pairs_rigid,
              pairs_rigid_checked, rigid_checked_at_sample, rigid_clashes,
              seconds, refined_samples, branch_jumps,
              samples_with_joints_held_apart, unit, table, deflection_mm,
              stopped_by, press_fits, snap_engagements, relieves, cancelled,
              error, input_hash, receipt, trace, left_at, left_at_value,
              left_solves, requirements, springs)

// motion_status: the run in progress, and the stored result.
struct MotionStatus {
  bool running;
  std::optional<uint64_t> job;
  std::optional<double> fraction;
  std::optional<MotionResult> result;
  std::optional<bool> stale;
  bool has_result;
};
LOBOLE_RESULT(MotionStatus, running, job, fraction, result, stale, has_result)

// set_motion_pose: where the driver now is, and what the solve left
// errored (errored_routes and failing_routes put beside it by the
// dispatcher, RemoteUiActions.cpp).
struct MotionPoseSet {
  double t;
  double value;
  std::string unit;
  int errored_mates;
  std::optional<std::vector<ErroredRoute>> errored_routes;
  std::optional<std::vector<SolveErrorRow>> errors;
  // the routes wait for heavy features building: solved when they land
  // (docs/assemblies/routing.md#solving-off-the-frame)
  std::optional<std::string> routes_pending;
  std::optional<std::vector<AssemblyFailingRoute>> failing_routes;
  std::optional<std::vector<RequirementChange>> requirements;
};
LOBOLE_RESULT(MotionPoseSet, t, value, unit, errored_mates, errored_routes,
              errors, routes_pending, failing_routes, requirements)

// export_motion: the GLB written.
struct MotionGlbExport {
  std::string path;
  size_t nodes;
  size_t frames;
};
LOBOLE_RESULT(MotionGlbExport, path, nodes, frames)

// export_motion_video, export_assembly_video: the film planned (async, with
// `started` and `job`) or written (`bytes`, `seconds`). `frames` is null
// until a sequence's check has run; `quality` null for png.
struct MotionVideo {
  std::string path;
  std::string format;
  remote::Nullable<int> frames;
  int width;
  int height;
  double fps;
  remote::Nullable<std::string> quality;
  std::optional<bool> started;
  std::optional<std::string> job;
  std::optional<uint64_t> bytes;
  std::optional<double> seconds;
  std::optional<std::vector<std::string>> warnings;
};
LOBOLE_RESULT(MotionVideo, path, format, frames, width, height, fps, quality,
              started, job, bytes, seconds, warnings)

// The last video export to finish.
struct MotionVideoLast {
  bool ok;
  std::string path;
  std::string format;
  int frames;
  int width;
  int height;
  double fps;
  uint64_t bytes;
  double seconds;
  std::optional<std::string> error;
  std::optional<bool> cancelled;
  std::optional<std::vector<std::string>> warnings;
};
LOBOLE_RESULT(MotionVideoLast, ok, path, format, frames, width, height, fps,
              bytes, seconds, error, cancelled, warnings)

// motion_video_status.
struct MotionVideoStatus {
  bool running;
  std::optional<double> fraction;
  std::optional<MotionVideoLast> last;
};
LOBOLE_RESULT(MotionVideoStatus, running, fraction, last)

} // namespace remote
