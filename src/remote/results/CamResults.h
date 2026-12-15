// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"
#include "remote/results/CommonResults.h"

// What the CAM RPCs answer (src/remote/RemoteCam.cpp, docs/cam/README.md).
// Result structs and their field lists only: tools/rpc_results_scan.py reads
// this file. It compiles without CAM; only RemoteCam.cpp includes it.
namespace remote {

// A box as two corners, mm: a machine's travel, a stock's resolved box.
struct CamBox {
  std::array<double, 3> min;
  std::array<double, 3> max;
};
LOBOLE_RESULT(CamBox, min, max)

// How a machine's rotary is installed (DocumentIO::MachineToJson).
struct CamRotaryMount {
  std::string along;
  std::string chuck_end;
  std::string word;
  std::string top_moves;
};
LOBOLE_RESULT(CamRotaryMount, along, chuck_end, word, top_moves)

// The chuck and tailstock a rotary toolpath is kept out of: each size only
// when stated.
struct CamRotaryHolding {
  std::optional<double> chuck_diameter_mm;
  std::optional<double> grip_mm;
  std::optional<bool> tailstock;
  std::optional<double> centre_length_mm;
  std::optional<double> centre_diameter_mm;
  std::optional<double> tailstock_body_diameter_mm;
  std::optional<double> clearance_mm;
};
LOBOLE_RESULT(CamRotaryHolding, chuck_diameter_mm, grip_mm, tailstock,
              centre_length_mm, centre_diameter_mm, tailstock_body_diameter_mm,
              clearance_mm)

// A tool in a machine's library, as the machine file holds it: what nobody
// stated is left out.
struct CamMachineTool {
  int number;
  std::string name;
  double diameter;
  int flutes;
  double flute_length;
  double feed_cut;
  double feed_plunge;
  double spindle_rpm;
  std::optional<std::string> tool_type;
  std::optional<double> tip_angle;
  std::optional<double> chipload_min;
  std::optional<double> chipload_max;
  std::optional<double> overall_length;
  std::optional<double> collar_diameter;
  std::optional<double> shank_diameter;
  std::optional<double> tip_flat;
  std::optional<double> neck_diameter;
  std::optional<double> neck_length;
};
LOBOLE_RESULT(CamMachineTool, number, name, diameter, flutes, flute_length,
              feed_cut, feed_plunge, spindle_rpm, tool_type, tip_angle,
              chipload_min, chipload_max, overall_length, collar_diameter,
              shank_diameter, tip_flat, neck_diameter, neck_length)

// A machine, as its file holds it (a store's, or a setup's embedded copy).
struct CamMachine {
  std::string name;
  std::string post;
  std::optional<CamBox> travel;
  std::optional<bool> fit_arcs;
  std::optional<bool> has_rotary_axis;
  std::optional<double> rapid_feed;
  std::optional<double> a_max_deg_min;
  std::optional<std::vector<CamMachineTool>> tools;
  std::optional<CamRotaryMount> rotary;
  std::optional<CamRotaryHolding> holding;
};
LOBOLE_RESULT(CamMachine, name, post, travel, fit_arcs, has_rotary_axis,
              rapid_feed, a_max_deg_min, tools, rotary, holding)

struct CamMachines {
  std::string dir;
  std::vector<CamMachine> machines;
};
LOBOLE_RESULT(CamMachines, dir, machines)

// --- job parts ----------------------------------------------------------

struct CamJobPartConfigured {
  uint64_t configuration;
  uint64_t id;
  int moved;
  std::optional<std::string> configuration_name;
};
LOBOLE_RESULT(CamJobPartConfigured, configuration, id, moved,
              configuration_name)

// Where a job part sits in one setup's stock.
struct CamJobPlacement {
  uint64_t setup;
  uint64_t id;
  std::array<double, 2> pos;
  double rot_z;
  bool enabled;
  std::array<double, 4> frame;
  bool clamped_per_part;
  std::optional<std::array<std::string, 2>> pos_expr;
  std::optional<std::string> rot_z_expr;
};
LOBOLE_RESULT(CamJobPlacement, setup, id, pos, rot_z, enabled, frame,
              clamped_per_part, pos_expr, rot_z_expr)

struct CamJobPartRow {
  uint64_t configuration;
  std::optional<std::string> configuration_name;
  uint64_t id;
  bool missing;
  std::string name;
  std::vector<CamJobPlacement> placements;
  uint64_t source;
  std::optional<std::string> why;
};
LOBOLE_RESULT(CamJobPartRow, configuration, configuration_name, id, missing,
              name, placements, source, why)

struct CamJobParts {
  std::vector<CamJobPartRow> parts;
  // The job's, for a guarded write's expect_revision.
  StateRevision revision;
};
LOBOLE_RESULT(CamJobParts, parts, revision)

// --- fixtures -----------------------------------------------------------

// A fixture resting on the stock: its pose is solved from these.
struct CamFixtureSeat {
  double along_mm;
  std::string edge;
  std::string element;
  uint64_t feature_id;
  double over_mm;
  double spin_deg;
  std::optional<std::string> along_mm_expr;
  std::optional<std::string> over_mm_expr;
  std::optional<std::string> spin_deg_expr;
};
LOBOLE_RESULT(CamFixtureSeat, along_mm, edge, element, feature_id, over_mm,
              spin_deg, along_mm_expr, over_mm_expr, spin_deg_expr)

// A fixture as a setup lists it: a part (`part`) or a keep-out box (`box`).
struct CamFixture {
  uint64_t id;
  std::string name;
  std::array<double, 3> pos;
  double rot_z;
  bool enabled;
  std::optional<std::array<double, 3>> box;
  std::optional<uint64_t> part;
  std::optional<CamFixtureSeat> seat;
  std::optional<std::array<std::string, 3>> box_expr;
  std::optional<std::array<std::string, 3>> pos_expr;
  std::optional<std::string> rot_z_expr;
};
LOBOLE_RESULT(CamFixture, id, name, pos, rot_z, enabled, box, part, seat,
              box_expr, pos_expr, rot_z_expr)

// add_job_fixture: the fixture made, its setup and the safe Z re-derived.
struct CamFixtureAdded {
  std::optional<std::vector<double>> box;
  bool enabled;
  uint64_t id;
  std::string name;
  std::vector<double> pos;
  double rot_z;
  double safe_z;
  uint64_t setup;
  std::optional<uint64_t> part;
  std::optional<std::vector<std::string>> box_expr;
  std::optional<std::vector<std::string>> pos_expr;
  std::optional<std::string> rot_z_expr;
};
LOBOLE_RESULT(CamFixtureAdded, box, enabled, id, name, pos, rot_z, safe_z,
              setup, part, box_expr, pos_expr, rot_z_expr)

// set_job_fixture: the fixture as changed, its setup and the safe Z.
struct CamFixtureChanged {
  bool enabled;
  uint64_t id;
  std::string name;
  std::optional<uint64_t> part;
  std::vector<double> pos;
  double rot_z;
  double safe_z;
  uint64_t setup;
  std::optional<CamFixtureSeat> seat;
  std::optional<std::vector<double>> box;
  std::optional<std::vector<std::string>> box_expr;
  std::optional<std::vector<std::string>> pos_expr;
  std::optional<std::string> rot_z_expr;
};
LOBOLE_RESULT(CamFixtureChanged, enabled, id, name, part, pos, rot_z, safe_z,
              setup, seat, box, box_expr, pos_expr, rot_z_expr)

// --- setups -------------------------------------------------------------

// A setup's tool: everything set_cam_setup takes, each number's text beside
// it when bound; a thread mill's head only on a thread mill.
struct CamTool {
  int number;
  std::string name;
  double diameter;
  std::string tool_type;
  double tip_angle;
  int flutes;
  double flute_length;
  double overall_length;
  double collar_diameter;
  double shank_diameter;
  double feed_cut;
  double feed_plunge;
  double spindle_rpm;
  double chipload_min;
  double chipload_max;
  std::optional<double> tip_flat;
  std::optional<double> neck_diameter;
  std::optional<double> neck_length;
  std::optional<std::string> diameter_expr;
  std::optional<std::string> tip_angle_expr;
  std::optional<std::string> flutes_expr;
  std::optional<std::string> flute_length_expr;
  std::optional<std::string> overall_length_expr;
  std::optional<std::string> collar_diameter_expr;
  std::optional<std::string> shank_diameter_expr;
  std::optional<std::string> feed_cut_expr;
  std::optional<std::string> feed_plunge_expr;
  std::optional<std::string> spindle_rpm_expr;
  std::optional<std::string> chipload_min_expr;
  std::optional<std::string> chipload_max_expr;
  std::optional<std::string> tip_flat_expr;
  std::optional<std::string> neck_diameter_expr;
  std::optional<std::string> neck_length_expr;
};
LOBOLE_RESULT(CamTool, number, name, diameter, tool_type, tip_angle, flutes,
              flute_length, overall_length, collar_diameter, shank_diameter,
              feed_cut, feed_plunge, spindle_rpm, chipload_min, chipload_max,
              tip_flat, neck_diameter, neck_length, diameter_expr,
              tip_angle_expr, flutes_expr, flute_length_expr,
              overall_length_expr, collar_diameter_expr, shank_diameter_expr,
              feed_cut_expr, feed_plunge_expr, spindle_rpm_expr,
              chipload_min_expr, chipload_max_expr, tip_flat_expr,
              neck_diameter_expr, neck_length_expr)

// An operation's holding tabs, when it has any.
struct CamOpTabs {
  int count;
  double width;
  double height;
  std::optional<std::string> count_expr;
  std::optional<std::string> width_expr;
  std::optional<std::string> height_expr;
};
LOBOLE_RESULT(CamOpTabs, count, width, height, count_expr, width_expr,
              height_expr)

// A face or edge an operation cuts; `part` when the job holds several.
struct CamOpTarget {
  uint64_t feature_id;
  std::string element;
  std::optional<uint64_t> part;
};
LOBOLE_RESULT(CamOpTarget, feature_id, element, part)

// An operation: what every type has, listed; the fields its TYPE uses
// (cam::OpFieldRows, each with its `_expr` text when bound) in `more`, as
// set_cam_op takes them.
struct CamOperation {
  uint64_t id;
  std::string name;
  std::string type;
  int tool;
  double top_z;
  double bottom_z;
  std::optional<int> finish_tool;
  std::optional<double> finish_stock;
  std::optional<CamOpTabs> tabs;
  std::optional<std::vector<CamOpTarget>> targets;
  std::optional<std::string> top_z_expr;
  std::optional<std::string> bottom_z_expr;
  std::optional<std::string> finish_stock_expr;
  remote::FreeObject more;
};
LOBOLE_RESULT_OPEN(CamOperation, id, name, type, tool, top_z, bottom_z,
                   finish_tool, finish_stock, tabs, targets, top_z_expr,
                   bottom_z_expr, finish_stock_expr)

// What the stock was asked to be, and the box it resolves to (in setup
// space) or why it does not.
struct CamStock {
  std::string mode;
  std::array<double, 3> margin;
  double bottom_margin;
  std::array<double, 3> size;
  std::array<double, 3> place;
  std::optional<CamBox> box;
  std::optional<std::string> refusal;
  std::optional<std::array<std::string, 3>> margin_expr;
  std::optional<std::string> bottom_margin_expr;
  std::optional<std::array<std::string, 3>> size_expr;
  std::optional<std::array<std::string, 3>> place_expr;
};
LOBOLE_RESULT(CamStock, mode, margin, bottom_margin, size, place, box, refusal,
              margin_expr, bottom_margin_expr, size_expr, place_expr)

// The face a setup's Z zero was picked from.
struct CamTopFace {
  uint64_t feature_id;
  std::string element;
  uint64_t part;
};
LOBOLE_RESULT(CamTopFace, feature_id, element, part)

struct CamSetupRow {
  int chuck;
  bool fit_arcs;
  std::vector<CamFixture> fixtures;
  std::vector<double> frame;
  double grip_mm;
  bool has_rotary_axis;
  std::string held_in;
  uint64_t id;
  CamMachine machine;
  std::string machine_match;
  std::string name;
  std::vector<CamOperation> operations;
  std::string order;
  std::vector<double> origin;
  std::string origin_at;
  std::string post;
  std::vector<double> reach_offset;
  double rotation_a;
  double safe_z;
  bool split_output;
  CamStock stock;
  int tailstock;
  std::vector<CamTool> tools;
  std::optional<CamTopFace> top_face;
  std::optional<std::string> grip_mm_expr;
  std::optional<std::vector<std::string>> reach_offset_expr;
  std::optional<std::string> rotation_a_expr;
  std::optional<std::string> safe_z_expr;
};
LOBOLE_RESULT(CamSetupRow, chuck, fit_arcs, fixtures, frame, grip_mm,
              has_rotary_axis, held_in, id, machine, machine_match, name,
              operations, order, origin, origin_at, post, reach_offset,
              rotation_a, safe_z, split_output, stock, tailstock, tools,
              top_face, grip_mm_expr, reach_offset_expr, rotation_a_expr,
              safe_z_expr)

struct CamSetups {
  std::vector<CamSetupRow> setups;
  // The job's, for a guarded write's expect_revision.
  StateRevision revision;
};
LOBOLE_RESULT(CamSetups, setups, revision)

// --- the edits ------------------------------------------------------------
// A call that changes the job (or makes one) carries the expression
// requirements it moved, which the dispatcher attaches after the handler
// (remote::RefreshExpressionRequirements). A job has no part to regenerate.

struct CamJobEdit {
  std::optional<std::vector<RequirementChange>> requirements;
};
LOBOLE_RESULT(CamJobEdit, requirements)

// delete_machine: the machine's name.
struct CamMachineDeleted {
  std::string deleted;
};
LOBOLE_RESULT(CamMachineDeleted, deleted)

// A job part as it was added: its id, its source document and the
// configuration it is cut in (0 = the source's active one).
struct CamJobPartRef {
  uint64_t id;
  uint64_t source;
  std::string name;
  uint64_t configuration;
};
LOBOLE_RESULT(CamJobPartRef, id, source, name, configuration)

// machine_part: the job's tab and the part it holds.
struct CamJobMade : CamJobEdit {
  uint64_t id;
  std::string name;
  CamJobPartRef part;
};
LOBOLE_RESULT_EXTENDS(CamJobMade, CamJobEdit, id, name, part)

// add_job_part: the job part made.
struct CamJobPartAdded : CamJobEdit {
  uint64_t id;
  uint64_t source;
  std::string name;
  uint64_t configuration;
};
LOBOLE_RESULT_EXTENDS(CamJobPartAdded, CamJobEdit, id, source, name,
                      configuration)

// remove_job_part: the job part's id.
struct CamJobPartRemoved : CamJobEdit {
  uint64_t removed;
};
LOBOLE_RESULT_EXTENDS(CamJobPartRemoved, CamJobEdit, removed)

// set_job_placement: the placement as it now stands, and how the part ends
// up clamped (`clamped_per_part`: its own frame, not the setup's).
struct CamPlacementSet : CamJobEdit {
  uint64_t setup;
  uint64_t part;
  uint64_t id;
  std::array<double, 2> pos;
  double rot_z;
  bool enabled;
  std::array<double, 4> frame;
  bool clamped_per_part;
  std::optional<std::array<std::string, 2>> pos_expr;
  std::optional<std::string> rot_z_expr;
};
LOBOLE_RESULT_EXTENDS(CamPlacementSet, CamJobEdit, setup, part, id, pos, rot_z,
                      enabled, frame, clamped_per_part, pos_expr, rot_z_expr)

// remove_job_fixture: the fixture's id, its setup and the safe Z re-derived.
struct CamFixtureRemoved : CamJobEdit {
  uint64_t removed;
  uint64_t setup;
  double safe_z;
};
LOBOLE_RESULT_EXTENDS(CamFixtureRemoved, CamJobEdit, removed, setup, safe_z)

// add_cam_setup: the setup made, the machine copy it embeds and the safe Z
// derived for it.
struct CamSetupAdded : CamJobEdit {
  uint64_t id;
  std::string name;
  std::string post;
  CamMachine machine;
  std::string machine_match;
  double safe_z;
  std::optional<std::string> safe_z_expr;
};
LOBOLE_RESULT_EXTENDS(CamSetupAdded, CamJobEdit, id, name, post, machine,
                      machine_match, safe_z, safe_z_expr)

// set_cam_setup, set_cam_op: what was changed, and what its tools' reach
// had to say when it is not a refusal.
struct CamEdited : CamJobEdit {
  uint64_t id;
  std::optional<std::vector<std::string>> warnings;
};
LOBOLE_RESULT_EXTENDS(CamEdited, CamJobEdit, id, warnings)

// add_cam_op: the operation as CamOperation lists it, whether its depths
// were derived, and the derivation's and the reach's notes.
struct CamOpAdded {
  uint64_t id;
  std::string name;
  std::string type;
  int tool;
  double top_z;
  double bottom_z;
  bool derived;
  std::optional<int> finish_tool;
  std::optional<double> finish_stock;
  std::optional<CamOpTabs> tabs;
  std::optional<std::vector<CamOpTarget>> targets;
  std::optional<std::string> top_z_expr;
  std::optional<std::string> bottom_z_expr;
  std::optional<std::string> finish_stock_expr;
  std::optional<std::vector<std::string>> warnings;
  std::optional<std::vector<RequirementChange>> requirements;
  remote::FreeObject more;
};
LOBOLE_RESULT_OPEN(CamOpAdded, id, name, type, tool, top_z, bottom_z, derived,
                   finish_tool, finish_stock, tabs, targets, top_z_expr,
                   bottom_z_expr, finish_stock_expr, warnings, requirements)

// cam_derive_op: what add_cam_op would make, without making it.
struct CamOpDerived {
  bool derived;
  CamOperation operation;
  std::optional<std::vector<std::string>> warnings;
};
LOBOLE_RESULT(CamOpDerived, derived, operation, warnings)

// move_cam_op: the setup's operations in their new order.
struct CamOpOrder : CamJobEdit {
  std::vector<uint64_t> order;
};
LOBOLE_RESULT_EXTENDS(CamOpOrder, CamJobEdit, order)

// --- check_layout ---------------------------------------------------------

// One placement against its stock: inside, partly_outside or fully_outside,
// the placements it runs into, and its box in setup space.
struct CamLayoutFit {
  uint64_t placement;
  uint64_t part;
  std::string fit;
  std::optional<std::vector<uint64_t>> overlaps;
  CamBox box;
};
LOBOLE_RESULT(CamLayoutFit, placement, part, fit, overlaps, box)

struct CamLayoutSetup {
  uint64_t setup;
  std::string name;
  std::vector<CamLayoutFit> placements;
  std::optional<std::string> refusal;
  std::optional<std::vector<std::string>> warnings;
};
LOBOLE_RESULT(CamLayoutSetup, setup, name, placements, refusal, warnings)

struct CamLayout {
  std::vector<CamLayoutSetup> setups;
  Receipt receipt;
};
LOBOLE_RESULT(CamLayout, setups, receipt)

// --- cam_toolpath, cam_post -------------------------------------------------

// One operation's toolpath: its moves, cut length and lowest Z (mm), the
// error when it produced nothing, and what it lost.
struct CamOpPath {
  uint64_t operation;
  int tool;
  size_t moves;
  double cut_length_mm;
  double min_z;
  std::optional<std::string> error;
  std::optional<std::string> strategy;
  std::optional<std::vector<std::string>> skipped;
  std::optional<double> clipped_mm;
  std::optional<double> holding_clipped_mm;
};
LOBOLE_RESULT(CamOpPath, operation, tool, moves, cut_length_mm, min_z, error,
              strategy, skipped, clipped_mm, holding_clipped_mm)

// A chip-load finding: the sentence, its source, and the arithmetic when
// there is some (mm per tooth against the band).
struct CamFeedFinding {
  int tool;
  std::string source;
  std::string says;
  std::optional<double> chipload_mm_per_tooth;
  std::optional<double> band_min;
  std::optional<double> band_max;
};
LOBOLE_RESULT(CamFeedFinding, tool, source, says, chipload_mm_per_tooth,
              band_min, band_max)

struct CamFeeds {
  std::optional<std::vector<CamFeedFinding>> findings;
  std::optional<std::vector<std::string>> unchecked;
};
LOBOLE_RESULT(CamFeeds, findings, unchecked)

// cam_toolpath: per operation its toolpath, and the setup's totals; with
// `async`, only what is still owed (pending, queued_passes, job).
struct CamToolpaths {
  std::optional<size_t> pending;
  std::optional<size_t> queued_passes;
  std::optional<std::string> job;
  std::optional<std::vector<CamOpPath>> operations;
  std::optional<double> cut_length_mm;
  std::optional<double> min_z;
  std::optional<int> failed;
  std::optional<double> clipped_mm;
  std::optional<std::vector<std::string>> warnings;
  std::optional<CamFeeds> feeds;
};
LOBOLE_RESULT(CamToolpaths, pending, queued_passes, job, operations,
              cut_length_mm, min_z, failed, clipped_mm, warnings, feeds)

// A file of a split program: one per tool.
struct CamPostFile {
  int tool;
  std::string path;
};
LOBOLE_RESULT(CamPostFile, tool, path)

// cam_post: the file written (or the files, one per tool), and the
// toolpaths' report beside it.
struct CamPost {
  std::string path;
  std::vector<CamPostFile> files;
  std::string post;
  size_t lines;
  std::vector<CamOpPath> operations;
  double cut_length_mm;
  double cutting_minutes;
  double min_z;
  int failed;
  std::optional<double> clipped_mm;
  std::optional<std::vector<std::string>> warnings;
  std::optional<CamFeeds> feeds;
};
LOBOLE_RESULT(CamPost, path, files, post, lines, operations, cut_length_mm,
              cutting_minutes, min_z, failed, clipped_mm, warnings, feeds)

// export_setup_sheet: the sheet written.
struct CamSetupSheet {
  std::string path;
  std::string program;
  bool picture;
  double cycle_minutes;
  size_t tools;
  size_t operations;
  std::vector<std::string> warnings;
};
LOBOLE_RESULT(CamSetupSheet, path, program, picture, cycle_minutes, tools,
              operations, warnings)

// --- cam_simulate ---------------------------------------------------------

// The playback: where its cursor is and what has come off; `close` answers
// `open` alone.
struct CamSimulation {
  bool open;
  std::optional<bool> playing;
  std::optional<double> at;
  std::optional<double> distance_mm;
  std::optional<double> total_mm;
  std::optional<double> cutting_minutes;
  std::optional<double> removed_mm3;
  std::optional<bool> rotary;
  std::optional<double> a_deg;
  std::optional<double> resolution_mm;
  std::optional<std::vector<std::string>> starts_from;
  std::optional<std::vector<uint64_t>> cutter_comp;
  std::optional<size_t> segments;
  std::optional<std::array<double, 3>> position;
  std::optional<std::vector<std::string>> earlier_setups_not_read;
  std::optional<uint64_t> operation;
  std::optional<int> tool;
  std::optional<int> line;
  std::optional<bool> rapid;
  std::optional<double> feed_mm_min;
  std::optional<std::string> operation_name;
};
LOBOLE_RESULT(CamSimulation, open, playing, at, distance_mm, total_mm,
              cutting_minutes, removed_mm3, rotary, a_deg, resolution_mm,
              starts_from, cutter_comp, segments, position,
              earlier_setups_not_read, operation, tool, line, rapid,
              feed_mm_min, operation_name)

// --- cam_verify -----------------------------------------------------------

// Material another setup of the job removes, mm^2.
struct CamOtherCut {
  uint64_t setup;
  std::string name;
  double area_mm2;
};
LOBOLE_RESULT(CamOtherCut, setup, name, area_mm2)

// A region left standing, largest first; on a rotary setup also whether it
// is on an end face, how far round it reaches and whether it is a ring.
struct CamLeftoverRegion {
  std::array<double, 2> at;
  double area_mm2;
  double depth_mm;
  std::optional<bool> end_face;
  std::optional<bool> ring;
  std::optional<double> span_deg;
};
LOBOLE_RESULT(CamLeftoverRegion, at, area_mm2, depth_mm, end_face, ring,
              span_deg)

// How deep an op's cutting bit, against what its passes allow (mm).
struct CamBite {
  uint64_t op;
  double max_mm;
  double allowed_mm;
};
LOBOLE_RESULT(CamBite, op, max_mm, allowed_mm)

struct CamFailedOp {
  uint64_t op;
  std::string error;
};
LOBOLE_RESULT(CamFailedOp, op, error)

// A milled thread judged from the file's helix; the measurements only when
// it was judged, `why` when not.
struct CamThreadVerdict {
  uint64_t op;
  std::string designation;
  std::string class_;
  bool class_stated;
  bool internal;
  bool judged;
  std::optional<std::string> why;
  std::optional<double> pitch_mm;
  std::optional<double> pitch_measured_mm;
  std::optional<std::string> hand;
  std::optional<std::string> hand_measured;
  std::optional<std::array<double, 2>> pitch_diameter_band_mm;
  std::optional<double> pitch_diameter_mm;
  std::optional<bool> in_band;
  std::optional<int> passes;
  std::optional<std::array<double, 2>> span_mm;
  std::optional<std::array<double, 2>> full_thread_mm;
  std::optional<double> short_mm;
  std::optional<bool> floor_limited;
  std::optional<double> bore_standing_mm;
  std::optional<double> neck_clearance_mm;
  std::optional<bool> ok;
  std::optional<bool> good;
};
LOBOLE_RESULT(CamThreadVerdict, op, designation, class_, class_stated, internal,
              judged, why, pitch_mm, pitch_measured_mm, hand, hand_measured,
              pitch_diameter_band_mm, pitch_diameter_mm, in_band, passes,
              span_mm, full_thread_mm, short_mm, floor_limited,
              bore_standing_mm, neck_clearance_mm, ok, good)

// A toleranced wall (kind size) or distance from a reference face (kind
// distance) against its band, mm.
struct CamFitVerdict {
  std::vector<uint64_t> ops;
  std::string kind;
  bool internal;
  std::string class_;
  std::array<double, 2> centre;
  double nominal_mm;
  std::array<double, 2> band_mm;
  double aim_mm;
  bool judged;
  std::optional<double> cut_mm;
  std::optional<bool> in_band;
  std::optional<bool> scrap;
  std::optional<std::string> why;
  std::optional<double> reference_z;
};
LOBOLE_RESULT(CamFitVerdict, ops, kind, internal, class_, centre, nominal_mm,
              band_mm, aim_mm, judged, cut_mm, in_band, scrap, why, reference_z)

// A piece through cuts part from everything holding it (mm^2).
struct CamCutFree {
  std::array<double, 2> at;
  double area_mm2;
  bool part;
};
LOBOLE_RESULT(CamCutFree, at, area_mm2, part)

// A face by its feature and stable name.
struct CamFaceRef {
  uint64_t feature_id;
  std::string element;
};
LOBOLE_RESULT(CamFaceRef, feature_id, element)

// A hole or thread of the job's parts nothing in the job cuts.
struct CamUncut {
  std::string kind;
  uint64_t job_part;
  uint64_t feature_id;
  std::string feature;
  CamFaceRef face;
  std::string what;
  std::array<double, 3> at;
};
LOBOLE_RESULT(CamUncut, kind, job_part, feature_id, feature, face, what, at)

// cam_verify: the posted file simulated against the model.
struct CamVerify {
  std::vector<CamOtherCut> leftover_other_setups;
  std::vector<std::string> other_setups_not_checked;
  double max_gouge_mm;
  double max_leftover_mm;
  double below_stock_mm;
  std::array<double, 2> below_stock_at;
  std::array<double, 2> gouge_at;
  std::array<double, 2> leftover_at;
  double leftover_area_mm2;
  int leftover_regions;
  std::vector<CamLeftoverRegion> leftover_biggest;
  int rapids_through_stock;
  double worst_rapid_depth_mm;
  std::array<double, 2> worst_rapid_at;
  int worst_rapid_line;
  bool rotary;
  int file_errors;
  std::string first_file_error;
  int file_warnings;
  std::string first_file_warning;
  std::vector<uint64_t> cutter_comp;
  int over_bites;
  double worst_bite_mm;
  double worst_bite_allowed_mm;
  std::array<double, 2> worst_bite_at;
  int worst_bite_line;
  uint64_t worst_bite_op;
  std::vector<CamBite> bite_by_op;
  int holding_collisions;
  double worst_holding_depth_mm;
  double worst_holding_x;
  int worst_holding_line;
  std::string worst_holding;
  std::vector<std::string> holding_defaults;
  int shank_collisions;
  double worst_shank_depth_mm;
  std::array<double, 2> worst_shank_at;
  int worst_shank_line;
  int holder_collisions;
  double worst_holder_depth_mm;
  std::array<double, 2> worst_holder_at;
  int worst_holder_line;
  int fixture_collisions;
  int fixtures_checked;
  double worst_fixture_depth_mm;
  std::array<double, 2> worst_fixture_at;
  int worst_fixture_line;
  std::string worst_fixture;
  std::string worst_fixture_by;
  std::vector<std::string> not_checked;
  int outside_travel;
  std::string outside_travel_axis;
  double outside_travel_overshoot_mm;
  int first_outside_line;
  double z_span_over_mm;
  int z_deepest_line;
  int z_highest_line;
  int first_bad_line;
  double resolution_mm;
  size_t cells;
  std::vector<CamFailedOp> failed_ops;
  std::vector<std::string> says;
  int tabs;
  int reliefs;
  int grooves;
  double groove_shallow_mm;
  int narrow_grooves;
  bool ok;
  bool complete;
  bool cuts_nothing;
  std::optional<std::vector<CamThreadVerdict>> threads;
  std::vector<CamFitVerdict> fits;
  std::vector<CamCutFree> cut_free;
  double offcut_area_mm2;
  std::vector<CamUncut> uncut;
  std::optional<double> leftover_p95_mm;
  std::optional<double> leftover_surface_max_mm;
  std::optional<std::array<double, 2>> leftover_surface_at;
  std::optional<double> leftover_surface_p99_mm;
  std::optional<double> leftover_end_face_area_mm2;
  Receipt receipt;
};
// clang-format off
LOBOLE_RESULT(CamVerify, leftover_other_setups, other_setups_not_checked,
              max_gouge_mm, max_leftover_mm, below_stock_mm, below_stock_at,
              gouge_at, leftover_at, leftover_area_mm2, leftover_regions,
              leftover_biggest, rapids_through_stock, worst_rapid_depth_mm,
              worst_rapid_at, worst_rapid_line, rotary, file_errors,
              first_file_error, file_warnings, first_file_warning, cutter_comp,
              over_bites, worst_bite_mm, worst_bite_allowed_mm, worst_bite_at,
              worst_bite_line, worst_bite_op, bite_by_op, holding_collisions,
              worst_holding_depth_mm, worst_holding_x, worst_holding_line,
              worst_holding, holding_defaults, shank_collisions,
              worst_shank_depth_mm, worst_shank_at, worst_shank_line,
              holder_collisions, worst_holder_depth_mm, worst_holder_at,
              worst_holder_line, fixture_collisions, fixtures_checked,
              worst_fixture_depth_mm, worst_fixture_at, worst_fixture_line,
              worst_fixture, worst_fixture_by, not_checked, outside_travel,
              outside_travel_axis, outside_travel_overshoot_mm,
              first_outside_line, z_span_over_mm, z_deepest_line,
              z_highest_line, first_bad_line, resolution_mm, cells, failed_ops,
              says, tabs, reliefs, grooves, groove_shallow_mm, narrow_grooves,
              ok, complete, cuts_nothing, threads, fits, cut_free,
              offcut_area_mm2, uncut, leftover_p95_mm, leftover_surface_max_mm,
              leftover_surface_at, leftover_surface_p99_mm,
              leftover_end_face_area_mm2, receipt)
// clang-format on

} // namespace remote
