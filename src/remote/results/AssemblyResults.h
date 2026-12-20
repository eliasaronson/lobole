// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"
#include "remote/results/CommonResults.h"
#include "remote/results/RoutingResults.h"

// What the assembly RPCs answer (src/remote/RemoteAssembly.cpp,
// docs/assemblies/README.md). Result structs and their field lists only:
// tools/rpc_results_scan.py reads this file.
namespace remote {

// A face or an axis of a part, by name.
struct AsmElementRef {
  uint64_t feature_id;
  std::string element;
};
LOBOLE_RESULT(AsmElementRef, feature_id, element)

// --- an occurrence (list_occurrences) -------------------------------------

struct OccurrenceTransform {
  std::array<double, 3> position;
  std::array<double, 4> orientation;
  std::optional<std::array<std::string, 3>> position_expr;
  std::optional<bool> mirror;
};
LOBOLE_RESULT(OccurrenceTransform, position, orientation, position_expr, mirror)

// The faces a rider is seated on (docs/parts/README.md#attached-and-mated).
struct OccurrenceSeat {
  AsmElementRef face;
  AsmElementRef axis;
  std::optional<std::vector<uint64_t>> inner_path;
};
LOBOLE_RESULT(OccurrenceSeat, face, axis, inner_path)

// Where a flexible placement holds one of its sub-assembly's occurrences.
struct OccurrenceInnerPose {
  uint64_t occurrence;
  std::array<double, 3> position;
  std::array<double, 4> orientation;
};
LOBOLE_RESULT(OccurrenceInnerPose, occurrence, position, orientation)

// A flexible placement's pose of one of its sub-assembly's mates: the
// rotation in radians, its text in degrees.
struct OccurrenceInnerMateDof {
  uint64_t mate;
  double rotation;
  std::optional<std::string> rotation_expr;
  double offset;
  std::optional<std::string> offset_expr;
  std::optional<double> dx;
  std::optional<double> dy;
  std::optional<std::array<double, 4>> ball_rotation;
};
LOBOLE_RESULT(OccurrenceInnerMateDof, mate, rotation, rotation_expr, offset,
              offset_expr, dx, dy, ball_rotation)

struct OccurrenceRow {
  uint64_t configuration_id;
  bool fixed;
  uint64_t id;
  std::string name;
  uint64_t part_id;
  remote::Nullable<std::string> part_version;
  std::string ref_kind;
  OccurrenceTransform transform;
  std::string type;
  bool visible;
  std::optional<std::array<double, 3>> bbox_max;
  std::optional<std::array<double, 3>> bbox_min;
  std::optional<std::array<double, 3>> attach_offset;
  std::optional<std::array<double, 4>> attach_rotation;
  std::optional<OccurrenceSeat> attach_seat;
  // no seat, but the part inside the sub-assembly it rides (v292)
  std::optional<std::vector<uint64_t>> attach_inner_path;
  std::optional<uint64_t> attached_to;
  std::optional<bool> flexible;
  std::optional<bool> in_bom;
  std::optional<std::vector<OccurrenceInnerMateDof>> inner_mate_dofs;
  std::optional<std::vector<OccurrenceInnerPose>> inner_poses;
  std::optional<int> leaf_count;
  std::optional<std::vector<std::string>> leaves;
  std::optional<std::string> material;
  std::optional<std::string> attach_error;
  std::optional<std::string> attach_warning;
  // the spring whose part this placement is (docs/assemblies/README.md#springs)
  std::optional<uint64_t> spring;
};
LOBOLE_RESULT(OccurrenceRow, configuration_id, fixed, id, name, part_id,
              part_version, ref_kind, transform, type, visible, bbox_max,
              bbox_min, attach_offset, attach_rotation, attach_seat,
              attach_inner_path, attached_to, flexible, in_bom, inner_mate_dofs,
              inner_poses, leaf_count, leaves, material, attach_error,
              attach_warning, spring)

struct OccurrenceList {
  std::vector<OccurrenceRow> occurrences;
  // The assembly's, for a guarded write's expect_revision.
  StateRevision revision;
};
LOBOLE_RESULT(OccurrenceList, occurrences, revision)

// --- a mate (list_mates) ---------------------------------------------------

// What a named face or edge measured when it was picked (v201): a face's
// area, an edge's length.
struct AsmElementPrint {
  std::string element;
  std::string shape;
  std::optional<double> area_mm2;
  std::optional<double> length_mm;
  std::array<double, 3> centroid_mm;
};
LOBOLE_RESULT(AsmElementPrint, element, shape, area_mm2, length_mm, centroid_mm)

struct MateAnchorRef {
  uint64_t feature_id;
  std::string element;
  std::optional<AsmElementPrint> fingerprint;
};
LOBOLE_RESULT(MateAnchorRef, feature_id, element, fingerprint)

// One of a named Frame, the part's origin, or a face with its snaps.
struct MateAnchor {
  std::optional<uint64_t> frame;
  std::optional<uint64_t> pattern;
  std::optional<bool> origin;
  std::optional<MateAnchorRef> face;
  std::optional<MateAnchorRef> snap_edge;
  std::optional<MateAnchorRef> snap_edge2;
};
LOBOLE_RESULT(MateAnchor, frame, pattern, origin, face, snap_edge, snap_edge2)

struct MateConnector {
  uint64_t occurrence;
  std::optional<std::vector<uint64_t>> inner_path;
  MateAnchor anchor;
};
LOBOLE_RESULT(MateConnector, occurrence, inner_path, anchor)

// The active configuration's held values.
struct MateHeld {
  std::optional<double> rotation;
  std::optional<double> rotation_deg;
  std::optional<double> offset;
};
LOBOLE_RESULT(MateHeld, rotation, rotation_deg, offset)

// docs/assemblies/README.md#mate-limits: [min, max] in degrees or mm, each
// end's text beside it ("" for a number).
struct MateLimits {
  std::optional<std::array<double, 2>> rotation_range_deg;
  std::optional<std::array<std::string, 2>> rotation_range_deg_expr;
  std::optional<std::array<double, 2>> offset_range_mm;
  std::optional<std::array<std::string, 2>> offset_range_mm_expr;
  std::optional<std::array<double, 2>> dx_range_mm;
  std::optional<std::array<std::string, 2>> dx_range_mm_expr;
  std::optional<std::array<double, 2>> dy_range_mm;
  std::optional<std::array<std::string, 2>> dy_range_mm_expr;
  std::optional<double> cone_deg;
  std::optional<std::string> cone_deg_expr;
};
LOBOLE_RESULT(MateLimits, rotation_range_deg, rotation_range_deg_expr,
              offset_range_mm, offset_range_mm_expr, dx_range_mm,
              dx_range_mm_expr, dy_range_mm, dy_range_mm_expr, cone_deg,
              cone_deg_expr)

struct MateWeld {
  std::optional<std::string> form;
  std::optional<double> a_mm;
  std::optional<double> length_mm;
  std::optional<bool> both_sides;
};
LOBOLE_RESULT(MateWeld, form, a_mm, length_mm, both_sides)

// A joint mate's kind (docs/assemblies/README.md#joints-and-attachment).
struct MateJointRow {
  std::string kind;
  std::optional<MateWeld> weld;
};
LOBOLE_RESULT(MateJointRow, kind, weld)

// A mate as the calls that make or edit one answer it; `type` is its kind.
struct MateFields {
  MateConnector a;
  MateConnector b;
  bool flipped;
  uint64_t id;
  std::string name;
  double offset;
  double rotation;
  double rotation_deg;
  std::string type;
  std::optional<MateHeld> held;
  std::optional<std::string> error;
  std::optional<double> residual_mm;
  std::optional<double> dx;
  std::optional<double> dy;
  std::optional<std::array<double, 4>> ball_rotation;
  std::optional<bool> suppressed;
  std::optional<MateLimits> limits;
  std::optional<std::string> rotation_deg_expr;
  std::optional<std::string> offset_expr;
  std::optional<std::string> dx_expr;
  std::optional<std::string> dy_expr;
  std::optional<MateJointRow> joint;
  // A pattern mate (docs/assemblies/README.md#pattern-mates): the holes it
  // pairs, and how far the worst is off when its layouts do not line up.
  std::optional<int> holes;
  std::optional<double> misaligned_mm;
  // A fastener mate fit_fastener made (true; absent otherwise).
  std::optional<bool> bolted;
};
LOBOLE_RESULT(MateFields, a, b, flipped, id, name, offset, rotation,
              rotation_deg, type, held, error, residual_mm, dx, dy,
              ball_rotation, suppressed, limits, rotation_deg_expr, offset_expr,
              dx_expr, dy_expr, joint, holes, misaligned_mm, bolted)

// A mate as list_mates lists it, with its status.
struct MateRow : MateFields {
  std::string status;
};
LOBOLE_RESULT_EXTENDS(MateRow, MateFields, status)

struct MateList {
  std::vector<MateRow> mates;
};
LOBOLE_RESULT(MateList, mates)

// --- a relation (list_relations) -------------------------------------------

// A member of a relation over several mates: sum(coefficient * dof) =
// constant.
struct RelationTermRow {
  uint64_t mate;
  std::string dof;
  double coefficient;
  std::optional<std::string> coefficient_expr;
  std::optional<std::vector<uint64_t>> path;
  std::optional<int> teeth;
};
LOBOLE_RESULT(RelationTermRow, mate, dof, coefficient, coefficient_expr, path,
              teeth)

// An input of a sum or a table_2d (docs/assemblies/relations.md
// #relations-with-two-inputs), as add_relation takes it: a sum's ratio in
// the unit it was stated in, a table's grid in the input's unit.
struct RelationInputRow {
  uint64_t mate;
  std::string dof;
  std::optional<double> ratio;
  std::optional<double> ratio_mm_per_deg;
  std::optional<double> ratio_deg_per_mm;
  std::optional<std::vector<double>> grid_deg;
  std::optional<std::vector<double>> grid_mm;
  std::optional<bool> periodic;
};
LOBOLE_RESULT(RelationInputRow, mate, dof, ratio, ratio_mm_per_deg,
              ratio_deg_per_mm, grid_deg, grid_mm, periodic)

// A cam's profile, a feature of a part.
struct RelationProfile {
  uint64_t part;
  uint64_t feature;
};
LOBOLE_RESULT(RelationProfile, part, feature)

// A freewheel's teeth riding a mate.
struct RelationRide {
  double amount;
  uint64_t mate;
  std::string dof;
};
LOBOLE_RESULT(RelationRide, amount, mate, dof)

// A drop of a contact relation's table, in b's unit.
// Where the driver stands at the drop: degrees for a cam that turns, mm
// for one that slides.
struct ContactDrop {
  std::optional<double> at_deg;
  std::optional<double> to_deg;
  std::optional<double> at_mm;
  std::optional<double> to_mm;
  std::optional<double> height_mm;
  std::optional<double> height_deg;
};
LOBOLE_RESULT(ContactDrop, at_deg, to_deg, at_mm, to_mm, height_mm, height_deg)

// The pose a captive follower was made in: a's value and b's, each in its
// own unit.
struct ContactGroove {
  std::optional<double> a_deg;
  std::optional<double> a_mm;
  std::optional<double> b_deg;
  std::optional<double> b_mm;
};
LOBOLE_RESULT(ContactGroove, a_deg, a_mm, b_deg, b_mm)

// What a contact relation's geometry filled.
struct ContactTableRow {
  size_t points;
  double tolerance_mm;
  std::optional<double> bound_mm;
  std::optional<double> bound_deg;
  std::vector<ContactDrop> drops;
  std::vector<std::array<double, 2>> bridges_deg;
  // A sliding cam's.
  std::vector<std::array<double, 2>> bridges_mm;
  std::optional<double> roller_radius_mm;
  std::optional<double> roll_per_turn_deg;
  // A table over part of the driver's travel (a cam driven by another
  // contact, or within its mate's limits): the range it covers.
  std::optional<std::array<double, 2>> driver_range_deg;
  std::optional<std::array<double, 2>> driver_range_mm;
  // A captive follower's play between the walls over the table, least and
  // most (b's unit); a barrel cam's cut radius.
  std::optional<std::array<double, 2>> play_mm;
  std::optional<std::array<double, 2>> play_deg;
  std::optional<double> barrel_radius_mm;
};
LOBOLE_RESULT(ContactTableRow, points, tolerance_mm, bound_mm, bound_deg, drops,
              bridges_deg, bridges_mm, roller_radius_mm, roll_per_turn_deg,
              driver_range_deg, driver_range_mm, play_mm, play_deg,
              barrel_radius_mm)

// A relation as list_relations lists it (docs/assemblies/relations.md).
struct RelationRow {
  std::optional<std::string> dof_a;
  std::optional<std::string> dof_b;
  uint64_t id;
  std::string kind;
  std::optional<uint64_t> mate_a;
  std::optional<uint64_t> mate_b;
  std::string name;
  std::optional<double> phase;
  std::optional<double> ratio;
  std::optional<uint64_t> thread_feature;
  std::optional<uint64_t> thread_part;
  std::string type;
  std::optional<int> teeth_a;
  std::optional<int> teeth_b;
  std::optional<std::string> drives;
  std::optional<double> lead;
  std::optional<double> constant;
  std::optional<std::string> held;
  std::optional<std::vector<RelationTermRow>> terms;
  std::optional<double> duration_deg;
  std::optional<std::string> error;
  std::optional<std::string> motion;
  std::optional<double> period_deg;
  std::optional<int> slots;
  std::optional<double> start_deg;
  std::optional<double> step;
  std::optional<std::vector<std::array<double, 2>>> table;
  std::optional<std::vector<uint64_t>> mate_b_path;
  std::optional<std::vector<uint64_t>> mate_a_path;
  std::optional<bool> internal;
  std::optional<std::vector<std::array<double, 2>>> lift;
  std::optional<RelationProfile> profile;
  std::optional<RelationRide> ride;
  std::optional<int> teeth;
  std::optional<std::string> toward;
  std::optional<uint64_t> cam;
  std::optional<uint64_t> follower;
  std::optional<uint64_t> cam_body;
  std::optional<uint64_t> follower_body;
  std::optional<uint64_t> roller;
  std::optional<double> roller_phase_deg;
  std::optional<ContactGroove> groove;
  std::optional<ContactTableRow> contact;
  std::optional<std::string> ratio_expr;
  std::optional<std::string> phase_expr;
  std::optional<std::string> constant_expr;
  std::optional<std::string> start_deg_expr;
  std::optional<std::string> step_expr;
  std::optional<std::string> period_deg_expr;
  std::optional<std::string> duration_deg_expr;
  std::optional<std::vector<std::array<std::string, 2>>> lift_expr;
  std::optional<double> ratio_mm_per_deg;
  std::optional<double> ratio_deg_per_mm;
  std::optional<int> teeth_planet_sun;
  std::optional<int> teeth_planet_ring;
  std::optional<std::vector<RelationInputRow>> inputs;
  std::optional<std::vector<std::vector<double>>> values_deg;
  std::optional<std::vector<std::vector<double>>> values_mm;
};
LOBOLE_RESULT(RelationRow, dof_a, dof_b, id, kind, mate_a, mate_b, name, phase,
              ratio, thread_feature, thread_part, type, teeth_a, teeth_b,
              drives, lead, constant, held, terms, duration_deg, error, motion,
              period_deg, slots, start_deg, step, table, mate_b_path,
              mate_a_path, internal, lift, profile, ride, teeth, toward, cam,
              follower, cam_body, follower_body, roller, roller_phase_deg,
              groove, contact, ratio_expr, phase_expr, constant_expr,
              start_deg_expr, step_expr, period_deg_expr, duration_deg_expr,
              lift_expr, ratio_mm_per_deg, ratio_deg_per_mm, teeth_planet_sun,
              teeth_planet_ring, inputs, values_deg, values_mm)

struct RelationList {
  std::vector<RelationRow> relations;
};
LOBOLE_RESULT(RelationList, relations)

// --- solve_assembly --------------------------------------------------------

// What an errored_mates counts, named (the dispatcher puts it beside every
// errored_mates that is not 0, RemoteUiActions.cpp): a mate or relation of
// this assembly, or one inside a flexible placement by `path` and the
// sub-assembly's own id; a `placement` that could not move has id 0
// (docs/assemblies/README.md#errors-inside-a-flexible-placement).
struct SolveErrorRow {
  std::string kind;
  uint64_t id;
  std::string name;
  std::string error;
  std::optional<std::vector<uint64_t>> path;
};
LOBOLE_RESULT(SolveErrorRow, kind, id, name, error, path)

struct SolveMateRow {
  uint64_t id;
  std::string name;
  std::string status;
  std::optional<std::string> error;
  std::optional<double> residual_mm;
};
LOBOLE_RESULT(SolveMateRow, id, name, status, error, residual_mm)

// A mate inside a flexible placement, by its path.
struct FlexibleMateRow {
  std::vector<uint64_t> path;
  uint64_t id;
  std::string name;
  std::string status;
  std::optional<std::string> error;
  std::optional<double> residual_mm;
  std::optional<double> rotation_deg;
  std::optional<double> offset;
};
LOBOLE_RESULT(FlexibleMateRow, path, id, name, status, error, residual_mm,
              rotation_deg, offset)

// A flexible placement as the solve moved it, or its `error`.
struct FlexibleRow {
  uint64_t configuration_id;
  std::optional<std::vector<FlexibleMateRow>> mates;
  std::string name;
  uint64_t occurrence;
  std::optional<size_t> placed_by_mates;
  std::optional<size_t> placed_by_transform;
  std::optional<std::string> error;
  // Its occurrences a parent mate lifted out to place (neither fixed nor
  // placed by its own mates), by their ids in the sub-assembly.
  std::optional<std::vector<uint64_t>> lifted;
  // In an occurrence edit's `solve`: how many mates were satisfied, left
  // out of `mates` (solve_assembly and list_mates {path} list them all).
  std::optional<size_t> satisfied_mates;
};
LOBOLE_RESULT(FlexibleRow, configuration_id, mates, name, occurrence,
              placed_by_mates, placed_by_transform, error, lifted,
              satisfied_mates)

// A rider whose seat no longer resolves.
struct AttachmentErrorRow {
  uint64_t occurrence;
  std::string name;
  std::string error;
};
LOBOLE_RESULT(AttachmentErrorRow, occurrence, name, error)

// A mate whose axis, tilted, would close a loop that did not close.
struct LoopSuspect {
  std::vector<uint64_t> closes;
  std::optional<std::string> connector;
  uint64_t mate;
  std::string name;
  bool sole;
  double tilt_deg;
};
LOBOLE_RESULT(LoopSuspect, closes, connector, mate, name, sole, tilt_deg)

// A route whose solve fails a check: the name of each failing check, one
// per row (route_report and list_routes answer the rows).
struct AssemblyFailingRoute {
  uint64_t id;
  std::string name;
  std::vector<std::string> failing;
};
LOBOLE_RESULT(AssemblyFailingRoute, id, name, failing)

// errored_routes and failing_routes are put beside errored_mates by the
// dispatcher (RemoteUiActions.cpp), from RemoteRouting.cpp's builders.
struct SolveAssemblyAnswer {
  int errored_mates;
  std::optional<std::vector<ErroredRoute>> errored_routes;
  std::optional<std::vector<SolveErrorRow>> errors;
  // the routes wait for heavy features building: solved when they land
  // (docs/assemblies/routing.md#solving-off-the-frame)
  std::optional<std::string> routes_pending;
  std::optional<std::vector<AssemblyFailingRoute>> failing_routes;
  std::vector<SolveMateRow> mates;
  size_t occurrences;
  int placed;
  size_t placed_by_mates;
  size_t placed_by_transform;
  std::optional<int> dof;
  std::optional<int> loop_mates;
  std::optional<bool> loops_closed;
  std::optional<std::vector<uint64_t>> redundant_mates;
  std::optional<double> residual_mm;
  std::optional<std::vector<uint64_t>> held_apart_mates;
  std::optional<std::vector<FlexibleRow>> flexible;
  std::optional<int> errored_attachments;
  std::optional<std::vector<AttachmentErrorRow>> attachment_errors;
  std::optional<std::vector<LoopSuspect>> suspects;
};
LOBOLE_RESULT(SolveAssemblyAnswer, errored_mates, errored_routes, errors,
              routes_pending, failing_routes, mates, occurrences, placed,
              placed_by_mates, placed_by_transform, dof, loop_mates,
              loops_closed, redundant_mates, residual_mm, held_apart_mates,
              flexible, errored_attachments, attachment_errors, suspects)

// --- check_fasteners -------------------------------------------------------

struct FastenerFinding {
  uint64_t occurrence;
  std::string part;
  std::string why;
  std::string kind;
  std::optional<std::string> layer;
  std::optional<double> overlap_mm;
  std::optional<double> distance_mm;
};
LOBOLE_RESULT(FastenerFinding, occurrence, part, why, kind, layer, overlap_mm,
              distance_mm)

// What a bolt carries (docs/parts/README.md#what-a-bolt-carries): one row
// of one screw.
struct BoltRowAnswer {
  std::string check;
  // pass | fail | unchecked
  std::string verdict;
  std::optional<double> value;
  std::optional<double> limit;
  std::optional<std::string> unit;
  // at_most | at_least
  std::optional<std::string> bound;
  std::string rule;
  std::optional<std::string> why;
  std::optional<std::string> layer;
  std::optional<int> plane;
  std::optional<std::string> section;
};
LOBOLE_RESULT(BoltRowAnswer, check, verdict, value, limit, unit, bound, rule,
              why, layer, plane, section)

struct BoltAnswer {
  uint64_t occurrence;
  std::string part;
  std::optional<std::string> property_class;
  std::string size;
  std::optional<std::string> why;
  std::vector<std::string> layers;
  std::vector<std::string> interfaces;
  double axial_n;
  std::vector<double> plane_shear_n;
  std::optional<double> preload_n;
  std::string preload_basis;
  std::optional<double> torque_n_m;
  std::optional<double> proof_load_n;
  std::optional<double> joint_constant;
  std::optional<double> grip_mm;
  // From a study that preloads the screw: its tension there, the least
  // clamp across its interfaces, and the joint constant its solve shows.
  std::optional<double> bolt_n;
  std::optional<double> clamp_n;
  std::optional<double> study_joint_constant;
  std::vector<BoltRowAnswer> rows;
};
LOBOLE_RESULT(BoltAnswer, occurrence, part, property_class, size, why, layers,
              interfaces, axial_n, plane_shear_n, preload_n, preload_basis,
              torque_n_m, proof_load_n, joint_constant, grip_mm, bolt_n,
              clamp_n, study_joint_constant, rows)

// The rows counted.
struct BoltRowCounts {
  int pass;
  int fail;
  int unchecked;
};
LOBOLE_RESULT(BoltRowCounts, pass, fail, unchecked)

// With `stacks`: one examined screw as it stands
// (docs/parts/README.md#what-each-screw-stands-in).
struct FastenerStackLayerAnswer {
  std::string part;
  std::optional<std::string> hardware;
  double enter_mm;
  double exit_mm;
};
LOBOLE_RESULT(FastenerStackLayerAnswer, part, hardware, enter_mm, exit_mm)

struct FastenerStackAnswer {
  uint64_t occurrence;
  std::string path;
  std::string part;
  std::string standard;
  std::string size;
  std::optional<std::string> property_class;
  std::string material;
  double length_mm;
  std::optional<double> pitch_mm;
  std::vector<FastenerStackLayerAnswer> layers;
  std::optional<std::string> nut;
  std::optional<double> past_nut_mm;
  std::array<double, 3> origin;
  std::array<double, 3> axis;
  std::array<double, 3> box_min;
  std::array<double, 3> box_max;
};
LOBOLE_RESULT(FastenerStackAnswer, occurrence, path, part, standard, size,
              property_class, material, length_mm, pitch_mm, layers, nut,
              past_nut_mm, origin, axis, box_min, box_max)

struct FastenerCheckAnswer {
  size_t examined;
  std::vector<FastenerFinding> findings;
  bool ok;
  Receipt receipt;
  size_t skipped;
  // With `loads`: each loaded screw's rows, and their counts.
  std::optional<std::vector<BoltAnswer>> bolts;
  std::optional<BoltRowCounts> rows;
  // Loads from a study: its name and the load case read.
  std::optional<std::string> study;
  std::optional<std::string> load_case;
  // With `stacks`: every examined screw, as it stands.
  std::optional<std::vector<FastenerStackAnswer>> fasteners;
};
LOBOLE_RESULT(FastenerCheckAnswer, examined, findings, ok, receipt, skipped,
              bolts, rows, study, load_case, fasteners)

// --- set_fastener_preload --------------------------------------------------

struct FastenerTightened {
  uint64_t occurrence;
  std::string part;
  std::optional<double> preload_n;
  std::optional<double> torque_n_m;
  std::optional<double> friction;
};
LOBOLE_RESULT(FastenerTightened, occurrence, part, preload_n, torque_n_m,
              friction)

// --- check_attachment ------------------------------------------------------

// A floating part's mates, counted by kind.
struct AttachmentMates {
  std::optional<int> fastened;
  std::optional<int> revolute;
  std::optional<int> slider;
  std::optional<int> cylindrical;
  std::optional<int> planar;
  std::optional<int> ball;
};
LOBOLE_RESULT(AttachmentMates, fastened, revolute, slider, cylindrical, planar,
              ball)

struct AttachmentPart {
  std::string path;
  uint64_t occurrence;
  std::string line;
  AttachmentMates mates;
  std::vector<std::string> touching;
  remote::Nullable<std::string> nearest;
  std::optional<double> nearest_mm;
};
LOBOLE_RESULT(AttachmentPart, path, occurrence, line, mates, touching, nearest,
              nearest_mm)

// The floating parts that form one piece among themselves.
struct AttachmentPiece {
  std::string line;
  std::vector<AttachmentPart> parts;
};
LOBOLE_RESULT(AttachmentPiece, line, parts)

struct AttachmentRefusal {
  std::string kind;
  std::string name;
  std::optional<uint64_t> id;
  std::string why;
  std::optional<double> gap_mm;
};
LOBOLE_RESULT(AttachmentRefusal, kind, name, id, why, gap_mm)

// The holds credited, counted by kind: a joint's kind, a fastener, a seat,
// a mate through a seat, a route, a spring.
struct AttachmentCredited {
  std::optional<int> weld;
  std::optional<int> braze;
  std::optional<int> bond;
  std::optional<int> press;
  std::optional<int> clamp;
  std::optional<int> clip;
  std::optional<int> fastener;
  std::optional<int> seat;
  std::optional<int> mate;
  std::optional<int> route;
  std::optional<int> spring;
};
LOBOLE_RESULT(AttachmentCredited, weld, braze, bond, press, clamp, clip,
              fastener, seat, mate, route, spring)

struct AttachmentWork {
  size_t explored;
  size_t joints;
  size_t screws;
  size_t seat_pairs;
  size_t mates;
  size_t exact_pairs;
  size_t reused;
};
LOBOLE_RESULT(AttachmentWork, explored, joints, screws, seat_pairs, mates,
              exact_pairs, reused)

struct AttachmentCheck {
  bool ok;
  std::vector<std::string> ground;
  size_t checked;
  size_t held;
  std::vector<AttachmentPiece> floating;
  std::vector<AttachmentRefusal> refused;
  AttachmentCredited credited;
  size_t hidden;
  bool limited;
  AttachmentWork work;
};
LOBOLE_RESULT(AttachmentCheck, ok, ground, checked, held, floating, refused,
              credited, hidden, limited, work)

// --- standard parts: bearings, swivels, rod ends, retaining rings ----------

// add_bearing, add_fastener, add_retaining_ring: the occurrence placed and
// its name.
struct PartPlaced : ProjectEdit {
  uint64_t occurrence;
  std::string part;
};
LOBOLE_RESULT_EXTENDS(PartPlaced, ProjectEdit, occurrence, part)

// A deep-groove or angular-contact bearing, with the supplier's abutment
// limits (null where the catalogue prints none).
struct BearingListRow {
  double B_mm;
  remote::Nullable<double> D_a_max_mm;
  double D_mm;
  double contact_deg;
  remote::Nullable<double> d_a_max_mm;
  remote::Nullable<double> d_a_min_mm;
  double d_mm;
  std::string designation;
  remote::Nullable<double> r_a_max_mm;
  double r_min_mm;
  std::string series;
};
LOBOLE_RESULT(BearingListRow, B_mm, D_a_max_mm, D_mm, contact_deg, d_a_max_mm,
              d_a_min_mm, d_mm, designation, r_a_max_mm, r_min_mm, series)

struct BearingList {
  std::vector<BearingListRow> bearings;
};
LOBOLE_RESULT(BearingList, bearings)

struct SphericalBearingListRow {
  double B_mm;
  double C_mm;
  double D_mm;
  double alpha_deg;
  double d_mm;
  std::string designation;
  double dk_mm;
  double mass_kg;
  double r1_min_mm;
  double r2_min_mm;
};
LOBOLE_RESULT(SphericalBearingListRow, B_mm, C_mm, D_mm, alpha_deg, d_mm,
              designation, dk_mm, mass_kg, r1_min_mm, r2_min_mm)

struct SphericalBearingList {
  std::vector<SphericalBearingListRow> bearings;
  std::string source;
};
LOBOLE_RESULT(SphericalBearingList, bearings, source)

// add_spherical_bearing, add_rod_end: the outer, the ball and the mate
// between them, and the requirements the dispatcher attaches.
struct SwivelPlaced : ProjectEdit {
  uint64_t inner;
  uint64_t mate;
  uint64_t occurrence;
  std::string part;
};
LOBOLE_RESULT_EXTENDS(SwivelPlaced, ProjectEdit, inner, mate, occurrence, part)

struct RodEndListRow {
  double B_mm;
  double C1_mm;
  double alpha_deg;
  double d2_mm;
  double d_mm;
  std::string designation;
  double dk_mm;
  double h_mm;
  bool male;
  double mass_kg;
  bool right_hand;
  std::string series;
  std::string thread;
  double thread_length_mm;
};
LOBOLE_RESULT(RodEndListRow, B_mm, C1_mm, alpha_deg, d2_mm, d_mm, designation,
              dk_mm, h_mm, male, mass_kg, right_hand, series, thread,
              thread_length_mm)

struct RodEndList {
  std::vector<RodEndListRow> rod_ends;
  std::string source;
};
LOBOLE_RESULT(RodEndList, rod_ends, source)

struct RodEndFitAnswer {
  std::vector<std::string> candidates;
  std::string designation;
  double engagement_mm;
  uint64_t inner;
  bool male;
  uint64_t mate;
  uint64_t occurrence;
  bool right_hand;
  std::string summary;
  std::string thread;
  uint64_t thread_mate;
};
LOBOLE_RESULT(RodEndFitAnswer, candidates, designation, engagement_mm, inner,
              male, mate, occurrence, right_hand, summary, thread, thread_mate)

struct RetainingRingFitAnswer {
  std::string designation;
  uint64_t groove_feature;
  uint64_t occurrence;
  std::array<double, 4> orientation;
  uint64_t parent;
  std::string part;
  std::array<double, 3> position;
  double size_mm;
  std::string standard;
  std::string summary;
};
LOBOLE_RESULT(RetainingRingFitAnswer, designation, groove_feature, occurrence,
              orientation, parent, part, position, size_mm, standard, summary)

// The groove a ring takes (DIN 471/472).
struct RetainingRingGroove {
  double d2_mm;
  double m_mm;
  double t_mm;
  double n_mm;
};
LOBOLE_RESULT(RetainingRingGroove, d2_mm, m_mm, t_mm, n_mm)

struct RetainingRingListRow {
  double a_mm;
  double b_mm;
  double d3_mm;
  double d5_mm;
  std::string designation;
  RetainingRingGroove groove;
  double s_mm;
  double size_mm;
};
LOBOLE_RESULT(RetainingRingListRow, a_mm, b_mm, d3_mm, d5_mm, designation,
              groove, s_mm, size_mm)

struct RetainingRingList {
  std::vector<RetainingRingListRow> rings;
  std::string source;
  std::string standard;
};
LOBOLE_RESULT(RetainingRingList, rings, source, standard)

// --- hose clamps (docs/parts/README.md#hose-clamps) --------------------------
// fit_hose_clamp: the size and designation chosen, the hose's od_mm the band
// is closed on, where it stands, and the occurrence (null on a dry run).
// list_hose_clamps: band_thickness_mm is the standard's range; torque_n_m
// the installation torque, proof_torque_n_m the proof torque, both maxima.

struct HoseClampFitAnswer {
  std::string designation;
  std::string size;
  double od_mm;
  uint64_t route;
  uint64_t node;
  std::array<double, 3> position;
  std::array<double, 3> axis;
  std::array<double, 4> orientation;
  remote::Nullable<uint64_t> occurrence;
  std::string part;
  bool dry_run;
};
LOBOLE_RESULT(HoseClampFitAnswer, designation, size, od_mm, route, node,
              position, axis, orientation, occurrence, part, dry_run)

struct HoseClampListRow {
  std::string size;
  std::string designation;
  double d_min_mm;
  double d_max_mm;
  double band_mm;
  std::array<double, 2> band_thickness_mm;
  double housing_width_mm;
  double housing_height_mm;
  double hex_mm;
  double torque_n_m;
  double proof_torque_n_m;
};
LOBOLE_RESULT(HoseClampListRow, size, designation, d_min_mm, d_max_mm, band_mm,
              band_thickness_mm, housing_width_mm, housing_height_mm, hex_mm,
              torque_n_m, proof_torque_n_m)

struct HoseClampList {
  std::vector<HoseClampListRow> clamps;
  std::string source;
};
LOBOLE_RESULT(HoseClampList, clamps, source)

// --- check_seat, and fit_bearing's other ring -------------------------------

// The supplier's abutment limits for the designation.
struct SeatAbutment {
  double D_a_max;
  remote::Nullable<double> d_a_max;
  double d_a_min;
  double r_a_max;
  std::string source;
  remote::Nullable<std::string> variant;
};
LOBOLE_RESULT(SeatAbutment, D_a_max, d_a_max, d_a_min, r_a_max, source, variant)

// One characteristic judged: observed against its limit, or why it is not.
struct SeatCheckRow {
  std::string characteristic;
  std::optional<double> observed;
  std::optional<double> required;
  std::string status;
  std::optional<double> maximum;
  std::optional<std::string> reason;
  std::optional<std::string> units;
  std::optional<std::string> limit;
  std::optional<std::string> source;
  std::optional<std::string> variant;
  std::optional<std::string> printed;
  std::optional<double> minimum;
};
LOBOLE_RESULT(SeatCheckRow, characteristic, observed, required, status, maximum,
              reason, units, limit, source, variant, printed, minimum)

// A retaining ring that locates the ring where no shoulder does.
struct SeatRetainer {
  uint64_t occurrence;
  std::string designation;
  double gap_mm;
  double reach_mm;
};
LOBOLE_RESULT(SeatRetainer, occurrence, designation, gap_mm, reach_mm)

// The seat a ring sits on (a mate's other side, or found on the axis), or
// the `error` that says why it is not one.
struct SeatRow {
  std::optional<double> diameter;
  std::optional<std::string> face;
  std::optional<uint64_t> feature_id;
  std::optional<double> fillet_radius;
  std::optional<double> gap_mm;
  std::optional<std::vector<uint64_t>> inner_path;
  remote::Nullable<uint64_t> mate;
  std::optional<uint64_t> occurrence;
  std::optional<std::string> part;
  std::string ring;
  std::optional<bool> shoulder;
  std::optional<double> shoulder_diameter;
  std::optional<std::string> found;
  std::optional<double> modelled_diameter;
  std::optional<SeatRetainer> retainer;
  std::optional<std::string> error;
};
LOBOLE_RESULT(SeatRow, diameter, face, feature_id, fillet_radius, gap_mm,
              inner_path, mate, occurrence, part, ring, shoulder,
              shoulder_diameter, found, modelled_diameter, retainer, error)

// What was measured, in the catalog schema's terms.
struct SeatMeasurements {
  std::optional<double> fillet_radius;
  std::optional<double> housing_diameter;
  std::optional<double> shaft_diameter;
  std::optional<double> shoulder_diameter;
};
LOBOLE_RESULT(SeatMeasurements, fillet_radius, housing_diameter, shaft_diameter,
              shoulder_diameter)

// An installed catalog revision, as check_seat names the one it read.
struct SeatCatalogSummary {
  std::string id;
  std::string revision;
  std::string source;
  std::string license;
  std::string schema;
  std::string units;
  std::string storage;
  std::string hash;
  size_t record_count;
  bool resolved;
};
LOBOLE_RESULT(SeatCatalogSummary, id, revision, source, license, schema, units,
              storage, hash, record_count, resolved)

struct SeatCatalogCheck {
  std::string characteristic;
  std::string units;
  std::string status;
  std::optional<std::string> reason;
  std::optional<double> maximum;
  std::optional<double> minimum;
  std::optional<double> observed;
};
LOBOLE_RESULT(SeatCatalogCheck, characteristic, units, status, reason, maximum,
              minimum, observed)

// The measurements judged against an installed catalog's limits.
struct SeatCatalogReport {
  SeatCatalogSummary catalog;
  std::string designation;
  std::vector<SeatCatalogCheck> checks;
  std::string status;
  std::string evidence;
};
LOBOLE_RESULT(SeatCatalogReport, catalog, designation, checks, status, evidence)

struct SeatCheck {
  double B;
  double D;
  remote::Nullable<SeatAbutment> abutment;
  std::vector<SeatCheckRow> checks;
  double d;
  std::string designation;
  std::string evidence;
  SeatMeasurements measurements;
  uint64_t occurrence;
  double r_min;
  std::vector<SeatRow> seats;
  std::string status;
  std::optional<SeatCatalogReport> catalog;
};
LOBOLE_RESULT(SeatCheck, B, D, abutment, checks, d, designation, evidence,
              measurements, occurrence, r_min, seats, status, catalog)

// The ring fit_bearing did not seat, read as check_seat reads it.
struct BearingOtherRing {
  std::optional<SeatCheckRow> diameter_check;
  std::string ring;
  std::optional<SeatRow> seat;
  std::optional<std::string> error;
};
LOBOLE_RESULT(BearingOtherRing, diameter_check, ring, seat, error)

struct BearingFitAnswer {
  std::vector<std::string> candidates;
  std::string designation;
  uint64_t mate;
  uint64_t occurrence;
  uint64_t other_mate;
  // null on a dry run, which places nothing to read.
  remote::Nullable<BearingOtherRing> other_ring;
  double overhang_mm;
  double seat_diameter_mm;
  bool shaft;
  bool shoulder;
  std::string summary;
};
LOBOLE_RESULT(BearingFitAnswer, candidates, designation, mate, occurrence,
              other_mate, other_ring, overhang_mm, seat_diameter_mm, shaft,
              shoulder, summary)

// --- hands, exploded views, the assembly sequence --------------------------

struct HandNamesAnswer {
  std::string as_modelled;
  std::string mirrored;
  std::string part;
};
LOBOLE_RESULT(HandNamesAnswer, as_modelled, mirrored, part)

struct ExplodeStepRow {
  uint64_t occurrence;
  std::array<double, 3> offset;
  std::optional<std::array<std::string, 3>> offset_expr;
  std::optional<std::vector<uint64_t>> path;
};
LOBOLE_RESULT(ExplodeStepRow, occurrence, offset, offset_expr, path)

struct ExplodedViewRow {
  uint64_t id;
  std::string name;
  std::vector<ExplodeStepRow> steps;
  std::string type;
};
LOBOLE_RESULT(ExplodedViewRow, id, name, steps, type)

struct ExplodedViewList {
  uint64_t active;
  double factor;
  std::vector<ExplodedViewRow> views;
};
LOBOLE_RESULT(ExplodedViewList, active, factor, views)

// A mate value a pose step holds: a rotation in degrees or an offset in mm.
struct AsmSequencePose {
  uint64_t mate;
  std::optional<std::string> mate_name;
  std::optional<double> rotation_deg;
  std::optional<std::string> rotation_deg_expr;
  std::optional<double> offset_mm;
  std::optional<std::string> offset_mm_expr;
};
LOBOLE_RESULT(AsmSequencePose, mate, mate_name, rotation_deg, rotation_deg_expr,
              offset_mm, offset_mm_expr)

// One step: an occurrence, a group (`occurrences`) or a pose.
struct AsmSequenceStep {
  std::optional<std::vector<AsmSequencePose>> pose;
  std::optional<uint64_t> occurrence;
  std::optional<std::string> name;
  std::optional<std::vector<uint64_t>> occurrences;
  std::optional<std::vector<std::string>> names;
  std::optional<std::array<double, 3>> direction;
  std::optional<std::array<double, 3>> origin_mm;
  std::optional<uint64_t> mate;
  std::optional<std::string> mate_name;
  std::optional<double> distance_mm;
  std::optional<std::string> distance_mm_expr;
  std::optional<double> turn_deg;
  std::optional<std::string> turn_deg_expr;
  std::optional<bool> thread;
  std::optional<std::string> note;
};
LOBOLE_RESULT(AsmSequenceStep, pose, occurrence, name, occurrences, names,
              direction, origin_mm, mate, mate_name, distance_mm,
              distance_mm_expr, turn_deg, turn_deg_expr, thread, note)

// set_assembly_sequence, get_assembly_sequence.
struct AssemblySequenceAnswer {
  std::vector<AsmSequenceStep> steps;
  double allowance_mm;
  std::optional<std::string> allowance_mm_expr;
};
LOBOLE_RESULT(AssemblySequenceAnswer, steps, allowance_mm, allowance_mm_expr)

// --- the edits ---------------------------------------------------------------
// An assembly edit has no part to regenerate: its ProjectEdit carries the
// expression requirements it moved, which the dispatcher attaches after the
// handler, and no regen or digest. errored_routes and failing_routes beside
// an errored_mates are the dispatcher's too (RemoteUiActions.cpp).

// add_occurrence: what was placed; a flexible one's solve, a mirror copy's
// hand and transform.
struct OccurrenceAdded : ProjectEdit {
  uint64_t id;
  uint64_t part_id;
  std::string ref_kind;
  std::optional<bool> mirror;
  std::optional<OccurrenceTransform> transform;
  std::optional<bool> flexible;
  std::optional<int> errored_mates;
  std::optional<std::vector<ErroredRoute>> errored_routes;
  std::optional<std::vector<SolveErrorRow>> errors;
  // the routes wait for heavy features building: solved when they land
  // (docs/assemblies/routing.md#solving-off-the-frame)
  std::optional<std::string> routes_pending;
  std::optional<std::vector<AssemblyFailingRoute>> failing_routes;
};
LOBOLE_RESULT_EXTENDS(OccurrenceAdded, ProjectEdit, id, part_id, ref_kind,
                      mirror, transform, flexible, errored_mates,
                      errored_routes, errors, routes_pending, failing_routes)

// What the solve an occurrence edit ran left: the joint mates it pulled
// apart, the mates a move was kept in, a flexible placement's row.
struct OccurrenceSolve {
  int errored_mates;
  std::optional<std::vector<ErroredRoute>> errored_routes;
  std::optional<std::vector<SolveErrorRow>> errors;
  // the routes wait for heavy features building: solved when they land
  // (docs/assemblies/routing.md#solving-off-the-frame)
  std::optional<std::string> routes_pending;
  std::optional<std::vector<AssemblyFailingRoute>> failing_routes;
  std::optional<std::vector<uint64_t>> held_apart;
  std::optional<std::vector<uint64_t>> kept_in_mates;
  std::optional<FlexibleRow> flexible;
};
LOBOLE_RESULT(OccurrenceSolve, errored_mates, errored_routes, errors,
              routes_pending, failing_routes, held_apart, kept_in_mates,
              flexible)

// set_occurrence_*, rename_occurrence: the occurrence as the file writes it,
// and the solve when the edit ran one.
struct OccurrenceEdited : OccurrenceRow {
  std::optional<OccurrenceSolve> solve;
  std::optional<std::vector<RequirementChange>> requirements;
};
LOBOLE_RESULT_EXTENDS(OccurrenceEdited, OccurrenceRow, solve, requirements)

// select_occurrence, select_mate: the id now selected, 0 for none.
struct SelectedAnswer {
  uint64_t selected;
};
LOBOLE_RESULT(SelectedAnswer, selected)

// A mate the last solve left errored, or a joint mate it found held apart.
struct MateProblem {
  uint64_t id;
  std::string name;
  std::string error;
};
LOBOLE_RESULT(MateProblem, id, name, error)

// The face pair a joint mate joins where the parts touch.
struct JointFaces {
  AsmElementRef a;
  AsmElementRef b;
  double contact_mm2;
};
LOBOLE_RESULT(JointFaces, a, b, contact_mm2)

// One mate of a joint made with `all`, one per touching face pair.
struct JointMateMade {
  uint64_t id;
  double gap_mm;
  AsmElementRef a;
  AsmElementRef b;
};
LOBOLE_RESULT(JointMateMade, id, gap_mm, a, b)

// One mate of add_mate {patterns}, one per pair, in the pairs' order.
struct PatternMateMade {
  uint64_t id;
  int holes;
  std::optional<std::string> error;
};
LOBOLE_RESULT(PatternMateMade, id, holes, error)

// A limit a solve held a loop against, or found a value past.
struct LimitHeld {
  uint64_t mate;
  std::string name;
  std::string value;
  bool held;
  std::optional<std::vector<uint64_t>> path;
  std::optional<double> limit_deg;
  std::optional<double> at_deg;
  std::optional<double> limit_mm;
  std::optional<double> at_mm;
};
LOBOLE_RESULT(LimitHeld, mate, name, value, held, path, limit_deg, at_deg,
              limit_mm, at_mm)

// One mate made (or planned in dry_run) by joining sets of parts.
struct JointSetMate {
  std::optional<uint64_t> id;
  std::string a;
  std::string b;
  AsmElementRef face_a;
  AsmElementRef face_b;
  double gap_mm;
  double contact_mm2;
};
LOBOLE_RESULT(JointSetMate, id, a, b, face_a, face_b, gap_mm, contact_mm2)

// One leaf (or body, when per_body: true) of `a` that touched nothing in `b`.
struct JointSetApart {
  std::string path;
  std::optional<std::string> body;
  std::optional<uint64_t> body_feature_id;
  std::optional<std::string> nearest;
  std::optional<double> gap_mm;
};
LOBOLE_RESULT(JointSetApart, path, body, body_feature_id, nearest, gap_mm)

// One touching face pair of an `alike` leaf pair.
struct JointSetAlikePair {
  AsmElementRef a;
  AsmElementRef b;
  double gap_mm;
  double contact_mm2;
};
LOBOLE_RESULT(JointSetAlikePair, a, b, gap_mm, contact_mm2)

// A pair whose touching faces are alike and left unjoined (unless `all`).
struct JointSetAlike {
  std::string a;
  std::string b;
  std::vector<JointSetAlikePair> pairs;
};
LOBOLE_RESULT(JointSetAlike, a, b, pairs)

// A pair whose two leaves lie in one top-level placement (dry_run only).
struct JointSetSamePlacement {
  std::string a;
  std::string b;
  std::string document;
};
LOBOLE_RESULT(JointSetSamePlacement, a, b, document)

// Work counters for joining sets.
struct JointSetWork {
  size_t pairs;
  size_t after_boxes;
  size_t after_within;
  size_t touching_pairs;
  size_t exact_pairs;
  size_t reused;
};
LOBOLE_RESULT(JointSetWork, pairs, after_boxes, after_within, touching_pairs,
              exact_pairs, reused)

// add_mate: the mate made (a joint's: its kind, the gap and faces it
// joined), or for a set join (`a: [...]`): `mates`, `apart`, `alike`, `work`,
// and on dry_run `same_placement`; and the solve's errored and held-apart
// mates.
struct MateAdded {
  std::optional<MateConnector> a;
  std::optional<MateConnector> b;
  std::optional<bool> flipped;
  std::optional<uint64_t> id;
  std::optional<std::string> name;
  std::optional<double> offset;
  std::optional<double> rotation;
  std::optional<double> rotation_deg;
  std::optional<std::string> type;
  std::optional<MateHeld> held;
  std::optional<std::string> error;
  std::optional<double> residual_mm;
  std::optional<double> dx;
  std::optional<double> dy;
  std::optional<std::array<double, 4>> ball_rotation;
  std::optional<bool> suppressed;
  std::optional<MateLimits> limits;
  std::optional<std::string> rotation_deg_expr;
  std::optional<std::string> offset_expr;
  std::optional<std::string> dx_expr;
  std::optional<std::string> dy_expr;
  std::optional<MateJointRow> joint;
  std::optional<int> holes;
  std::optional<double> misaligned_mm;
  std::optional<bool> bolted;
  std::optional<int> errored_mates;
  std::optional<std::vector<ErroredRoute>> errored_routes;
  std::optional<std::vector<SolveErrorRow>> errors;
  // the routes wait for heavy features building: solved when they land
  // (docs/assemblies/routing.md#solving-off-the-frame)
  std::optional<std::string> routes_pending;
  std::optional<std::vector<AssemblyFailingRoute>> failing_routes;
  std::optional<std::vector<MateProblem>> errored;
  std::optional<std::vector<MateProblem>> held_apart;
  std::optional<std::string> kind;
  std::optional<double> gap_mm;
  std::optional<JointFaces> faces;
  std::optional<std::vector<JointMateMade>> joints;
  std::optional<std::vector<RequirementChange>> requirements;
  std::optional<std::vector<PatternMateMade>> patterns;
  std::optional<std::vector<uint64_t>> replaced;
  std::optional<std::vector<JointSetMate>> mates;
  std::optional<std::vector<JointSetApart>> apart;
  std::optional<std::vector<JointSetAlike>> alike;
  std::optional<std::vector<JointSetSamePlacement>> same_placement;
  std::optional<JointSetWork> work;
  std::optional<bool> dry_run;
};
LOBOLE_RESULT(MateAdded, a, b, flipped, id, name, offset, rotation,
              rotation_deg, type, held, error, residual_mm, dx, dy,
              ball_rotation, suppressed, limits, rotation_deg_expr, offset_expr,
              dx_expr, dy_expr, joint, holes, misaligned_mm, bolted,
              errored_mates, errored_routes, errors, routes_pending,
              failing_routes, errored, held_apart, kind, gap_mm, faces, joints,
              requirements, patterns, replaced, mates, apart, alike,
              same_placement, work, dry_run)

// --- placed hole patterns (list_patterns) ----------------------------------

// One hole of a placed pattern, in the assembly's frame.
struct PlacedPatternHole {
  uint64_t id;
  std::array<double, 3> position;
  bool fastener;
};
LOBOLE_RESULT(PlacedPatternHole, id, position, fastener)

// Another pattern of the project, by its part and feature.
struct PatternRef {
  uint64_t part;
  std::string part_name;
  uint64_t pattern;
  std::string name;
};
LOBOLE_RESULT(PatternRef, part, part_name, pattern, name)

// A hole pattern as the active assembly places it.
struct PlacedPatternRow {
  std::string path;
  uint64_t occurrence;
  std::optional<std::vector<uint64_t>> inner_path;
  uint64_t part;
  std::string part_name;
  uint64_t feature;
  std::string name;
  std::vector<PlacedPatternHole> holes;
  std::array<double, 3> axis;
  std::optional<std::string> thread;
  std::optional<PatternRef> source;
  std::optional<std::vector<PatternRef>> copies;
  std::optional<uint64_t> mate;
  std::optional<std::string> error;
};
LOBOLE_RESULT(PlacedPatternRow, path, occurrence, inner_path, part, part_name,
              feature, name, holes, axis, thread, source, copies, mate, error)

struct PatternList {
  std::vector<PlacedPatternRow> patterns;
};
LOBOLE_RESULT(PatternList, patterns)

// set_mate: the mate as edited; with a `path`, this placement's pose of the
// mate inside it (id, path, name, its rotation and offset, the solve's
// errored_mates) and none of the mate's own keys.
struct MateSet {
  std::optional<MateConnector> a;
  std::optional<MateConnector> b;
  std::optional<bool> flipped;
  uint64_t id;
  std::string name;
  std::optional<double> offset;
  std::optional<double> rotation;
  std::optional<double> rotation_deg;
  std::optional<std::string> type;
  std::optional<std::string> status;
  std::optional<std::string> error;
  std::optional<double> dx;
  std::optional<double> dy;
  std::optional<std::array<double, 4>> ball_rotation;
  std::optional<MateLimits> limits;
  std::optional<std::string> rotation_deg_expr;
  std::optional<std::string> offset_expr;
  std::optional<std::string> dx_expr;
  std::optional<std::string> dy_expr;
  std::optional<MateJointRow> joint;
  std::optional<std::vector<uint64_t>> path;
  std::optional<int> errored_mates;
  std::optional<std::vector<ErroredRoute>> errored_routes;
  std::optional<std::vector<SolveErrorRow>> errors;
  // the routes wait for heavy features building: solved when they land
  // (docs/assemblies/routing.md#solving-off-the-frame)
  std::optional<std::string> routes_pending;
  std::optional<std::vector<AssemblyFailingRoute>> failing_routes;
  std::optional<std::vector<LimitHeld>> limits_held;
  std::optional<std::vector<RequirementChange>> requirements;
};
LOBOLE_RESULT(MateSet, a, b, flipped, id, name, offset, rotation, rotation_deg,
              type, status, error, dx, dy, ball_rotation, limits,
              rotation_deg_expr, offset_expr, dx_expr, dy_expr, joint, path,
              errored_mates, errored_routes, errors, routes_pending,
              failing_routes, limits_held, requirements)

// set_display_pose (docs/assemblies/README.md#display-poses): what was shown
// -- each assembly the pose was solved in, the routes it left behind (their
// runs are the last solved; `moved_mm` how far their nodes went), and how
// long it took.
// `reused` (true, else absent): taken from the pose before, which asked the
// same of that assembly
// (docs/assemblies/README.md#a-pose-that-repeats-a-solve).
struct DisplayPoseSolvedRow {
  std::vector<uint64_t> path;
  std::string name;
  int errored_mates;
  std::optional<std::vector<std::string>> errors;
  std::optional<bool> reused;
};
LOBOLE_RESULT(DisplayPoseSolvedRow, path, name, errored_mates, errors, reused)
// How it is drawn (docs/assemblies/README.md#routes-at-a-display-pose):
// "kept" (its last run), "carried" (that run carried by its nodes: an
// approximation) or "solved" (solved at the pose); `solving` while a solve
// is still coming; `end_gap_mm` the farthest its drawn stops stand from
// where the pose puts them (absent with no run to draw).
struct DisplayPoseStaleRoute {
  std::vector<uint64_t> path;
  uint64_t id;
  std::string name;
  double moved_mm;
  std::string drawn;
  bool solving;
  std::optional<double> end_gap_mm;
};
LOBOLE_RESULT(DisplayPoseStaleRoute, path, id, name, moved_mm, drawn, solving,
              end_gap_mm)
// A spring or damper the pose moved the ends of
// (docs/assemblies/README.md#springs-at-a-display-pose): `drawn` "stretched"
// (its part along its axis between them) or "kept" (as the document has it,
// `error` saying why); `length_mm` between its ends at the pose,
// `built_length_mm` its part's; `error` too when the spring stands solid or
// past its maximum there.
struct DisplayPoseSpring {
  std::vector<uint64_t> path;
  uint64_t id;
  std::string name;
  std::optional<double> length_mm;
  std::optional<double> built_length_mm;
  std::string drawn;
  std::optional<std::string> error;
};
LOBOLE_RESULT(DisplayPoseSpring, path, id, name, length_mm, built_length_mm,
              drawn, error)
struct DisplayPoseShown {
  bool shown;
  uint64_t leaves;
  std::vector<DisplayPoseSolvedRow> solved;
  std::vector<DisplayPoseStaleRoute> stale_routes;
  std::vector<DisplayPoseSpring> springs;
  double seconds;
};
LOBOLE_RESULT(DisplayPoseShown, shown, leaves, solved, stale_routes, springs,
              seconds)

// add_relation, set_relation: the relation as the file writes it, with its
// error and held member; an epicyclic with stepped planets lists the
// planets' relations, and add_relation its warnings.
struct RelationEdited : RelationRow {
  std::optional<std::vector<RelationRow>> planets;
  std::optional<std::vector<std::string>> warnings;
  std::optional<std::vector<RequirementChange>> requirements;
};
LOBOLE_RESULT_EXTENDS(RelationEdited, RelationRow, planets, warnings,
                      requirements)

// One joint of a fastener fit: what the rim path answers, and each row of
// the pattern path's `fits` (docs/assemblies/README.md#fasteners-in-a-pattern)
// with the pattern's `hole` it fills.
struct FastenerJoint {
  uint64_t occurrence;
  std::string size;
  std::string clearance;
  double grip_mm;
  double length_mm;
  bool blind;
  std::string summary;
  std::vector<uint64_t> placed;
  std::vector<std::string> parts;
  std::vector<uint64_t> mates;
  std::vector<std::string> warnings;
  std::optional<uint64_t> hole;
  std::optional<uint64_t> located_by;
};
LOBOLE_RESULT(FastenerJoint, occurrence, size, clearance, grip_mm, length_mm,
              blind, summary, placed, parts, mates, warnings, hole, located_by)

struct FastenerThroughLayer {
  std::string part;
  uint64_t occurrence;
  double thickness_mm;
  std::string status;
  std::optional<double> diameter_mm;
  std::optional<std::string> fit;
  std::optional<bool> tapped;
  std::optional<int> passes;
  std::optional<std::string> hole_feature;
  std::optional<std::vector<std::string>> shared_by;
  std::optional<std::string> reason;
};
LOBOLE_RESULT(FastenerThroughLayer, part, occurrence, thickness_mm, status,
              diameter_mm, fit, tapped, passes, hole_feature, shared_by, reason)

struct FastenerSkippedSite {
  std::array<double, 3> at_mm;
  std::string reason;
};
LOBOLE_RESULT(FastenerSkippedSite, at_mm, reason)

// fit_fastener: on the rim path one joint's keys at the top level; on the
// pattern path `fits` (one joint per hole) and none of them. `located_by` is
// the pattern mate that locates the joint, whose interfaces got no Bolted
// mate. `through` adds `layers`, `shared_by`, and on `dry_run` any `refusal`;
// `along` adds `holes_cut`, `skipped`, `shared_by`, and `pattern_id`.
struct FastenerFitted : ProjectEdit {
  std::optional<uint64_t> occurrence;
  std::optional<std::string> size;
  std::optional<std::string> clearance;
  std::optional<double> grip_mm;
  std::optional<double> length_mm;
  std::optional<bool> blind;
  std::optional<std::string> summary;
  std::optional<std::vector<uint64_t>> placed;
  std::optional<std::vector<std::string>> parts;
  std::optional<std::vector<uint64_t>> mates;
  std::optional<std::vector<std::string>> warnings;
  std::optional<std::vector<FastenerJoint>> fits;
  std::optional<std::string> pattern;
  std::optional<uint64_t> located_by;
  std::optional<std::vector<FastenerThroughLayer>> layers;
  std::optional<std::vector<std::string>> shared_by;
  std::optional<std::string> refusal;
  std::optional<std::vector<std::string>> holes_cut;
  std::optional<std::vector<FastenerSkippedSite>> skipped;
  std::optional<uint64_t> pattern_id;
};
LOBOLE_RESULT_EXTENDS(FastenerFitted, ProjectEdit, occurrence, size, clearance,
                      grip_mm, length_mm, blind, summary, placed, parts, mates,
                      warnings, fits, pattern, located_by, layers, shared_by,
                      refusal, holes_cut, skipped, pattern_id)

// --- the bill of materials ---------------------------------------------------

struct BomLaidUp {
  std::vector<std::string> bodies;
  std::string simulation;
};
LOBOLE_RESULT(BomLaidUp, bodies, simulation)

// What a printed part weighs as it prints, or why that is not known.
struct BomPrinted {
  std::optional<double> unit_mass_g;
  std::optional<double> total_mass_g;
  std::optional<std::string> why;
};
LOBOLE_RESULT(BomPrinted, unit_mass_g, total_mass_g, why)

struct BomPlate {
  std::string plate;
  int pieces;
};
LOBOLE_RESULT(BomPlate, plate, pieces)

// One row: a (part, configuration, material, hand) placed.
struct BomLine {
  uint64_t part_id;
  std::string part;
  std::string configuration;
  uint64_t configuration_id;
  std::string hand;
  int quantity;
  std::string material;
  std::string standard;
  std::string designation;
  double unit_volume;
  remote::Nullable<double> unit_mass_g;
  remote::Nullable<double> total_mass_g;
  std::optional<std::vector<std::string>> overridden;
  std::optional<BomLaidUp> laid_up;
  remote::Nullable<BomPrinted> printed;
  std::vector<BomPlate> plates;
  std::optional<int> pair;
  std::string source;
  std::string vendor;
  std::string part_number;
  std::string process;
  std::string output;
  std::optional<std::string> url;
  std::optional<double> catalogue_mass_g;
  std::optional<double> length_mm;
  // The assembly cuts that cut these placements
  // (docs/assemblies/README.md#assembly-cuts); absent when none does.
  std::optional<std::vector<std::string>> cut_in_assembly;
};
LOBOLE_RESULT(BomLine, part_id, part, configuration, configuration_id, hand,
              quantity, material, standard, designation, unit_volume,
              unit_mass_g, total_mass_g, overridden, laid_up, printed, plates,
              pair, source, vendor, part_number, process, output, url,
              catalogue_mass_g, length_mm, cut_in_assembly)

struct BomBySource {
  size_t bought;
  size_t made;
  size_t unsourced;
};
LOBOLE_RESULT(BomBySource, bought, made, unsourced)

struct BomTotal {
  remote::Nullable<double> mass_g;
  remote::Nullable<double> made_mass_g;
};
LOBOLE_RESULT(BomTotal, mass_g, made_mass_g)

// A loom's wire as bought: one type, colour and part number's cut lengths.
struct BomWire {
  std::string type;
  std::optional<double> gauge_mm2;
  double od_mm;
  std::string colour;
  std::string part_number;
  int wires;
  double length_mm;
  double mass_g;
  std::vector<std::string> routes;
};
LOBOLE_RESULT(BomWire, type, gauge_mm2, od_mm, colour, part_number, wires,
              length_mm, mass_g, routes)

struct BomWeldment {
  std::vector<std::string> parts;
};
LOBOLE_RESULT(BomWeldment, parts)

struct BomAnswer {
  std::vector<BomLine> rows;
  BomBySource by_source;
  BomTotal total;
  std::optional<std::vector<std::string>> warnings;
  std::optional<std::vector<BomWire>> wires;
  std::optional<std::vector<BomWeldment>> weldments;
};
LOBOLE_RESULT(BomAnswer, rows, by_source, total, warnings, wires, weldments)

struct BomExported {
  std::string path;
  size_t rows;
};
LOBOLE_RESULT(BomExported, path, rows)

// --- tabs and exploded views -------------------------------------------------

// set_active_part: the tab now active.
struct ActiveTabAnswer {
  int active;
};
LOBOLE_RESULT(ActiveTabAnswer, active)

// delete_part: the tab now active.
struct PartDeleted : ProjectEdit {
  int active;
};
LOBOLE_RESULT_EXTENDS(PartDeleted, ProjectEdit, active)

// edit_in_context: the part's tab, the assembly's and the occurrence edited.
struct InContextAnswer {
  int active;
  uint64_t assembly_slot;
  uint64_t occurrence;
};
LOBOLE_RESULT(InContextAnswer, active, assembly_slot, occurrence)

// add_exploded_view: the new view's id.
struct ExplodedViewAdded : ProjectEdit {
  uint64_t id;
};
LOBOLE_RESULT_EXTENDS(ExplodedViewAdded, ProjectEdit, id)

// set_explode_step: the view as the file writes it.
struct ExplodedViewEdited : ExplodedViewRow {
  std::optional<std::vector<RequirementChange>> requirements;
};
LOBOLE_RESULT_EXTENDS(ExplodedViewEdited, ExplodedViewRow, requirements)

// auto_explode: the view, and its id again as `view` (possibly just made).
struct AutoExplodeAnswer : ExplodedViewEdited {
  uint64_t view;
};
LOBOLE_RESULT_EXTENDS(AutoExplodeAnswer, ExplodedViewEdited, view)

// set_explode: the view applied (0 for none) and how far.
struct ExplodeDisplayAnswer {
  uint64_t active;
  double factor;
};
LOBOLE_RESULT(ExplodeDisplayAnswer, active, factor)

// --- mass items (docs/assemblies/README.md#mass-items) ---------------------

// A mass item as declared, and where it stands now.
struct MassItemDef {
  uint64_t id;
  std::string name;
  double mass_g;
  std::string basis;
  std::optional<std::string> note;
  // at | on | spread
  std::string place;
  std::optional<std::array<double, 3>> position_mm;
  std::optional<std::string> occurrence;
  std::optional<uint64_t> frame;
  std::optional<std::vector<std::string>> spread_over;
  std::optional<std::array<std::array<double, 3>, 3>> inertia_g_mm2;
  // Where it is in the world now (the assembly's own placement of it), or
  // why it cannot be placed.
  std::optional<std::array<double, 3>> world_mm;
  std::optional<std::string> why;
};
LOBOLE_RESULT(MassItemDef, id, name, mass_g, basis, note, place, position_mm,
              occurrence, frame, spread_over, inertia_g_mm2, world_mm, why)

struct MassItemAnswer {
  MassItemDef item;
};
LOBOLE_RESULT(MassItemAnswer, item)

struct MassItemDeleted {
  uint64_t deleted;
};
LOBOLE_RESULT(MassItemDeleted, deleted)

struct MassItemsList {
  std::vector<MassItemDef> items;
};
LOBOLE_RESULT(MassItemsList, items)

// The mass groups as set_mass_groups states them, each member's name.
struct MassGroupMemberDef {
  std::optional<std::string> occurrence;
  std::optional<uint64_t> item;
  std::string name;
};
LOBOLE_RESULT(MassGroupMemberDef, occurrence, item, name)

struct MassGroupDef {
  uint64_t id;
  std::string name;
  std::vector<MassGroupMemberDef> members;
};
LOBOLE_RESULT(MassGroupDef, id, name, members)

struct MassGroupsAnswer {
  std::vector<MassGroupDef> groups;
};
LOBOLE_RESULT(MassGroupsAnswer, groups)

} // namespace remote
