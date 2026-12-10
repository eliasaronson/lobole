// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"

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
};
LOBOLE_RESULT(CamJobParts, parts)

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
};
LOBOLE_RESULT(CamSetups, setups)

} // namespace remote
