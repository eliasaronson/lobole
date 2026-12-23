// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"

// What the routing RPCs answer (src/remote/RemoteRouting.cpp,
// docs/assemblies/routing.md). Result structs and their field lists only:
// tools/rpc_results_scan.py reads this file.
namespace remote {

// A node where it stands: its stop's frame or its via's point, and -- once
// solved -- where the run passes it.
struct RouteNodeRow {
  uint64_t id;
  std::string kind;
  uint64_t occurrence;
  std::optional<std::string> name;
  std::optional<std::vector<uint64_t>> inner_path;
  std::optional<uint64_t> frame;
  std::optional<std::array<double, 3>> point_mm;
  std::optional<double> radius_mm;
  std::optional<std::array<double, 3>> at_mm;
  std::optional<std::array<double, 3>> z;
  std::optional<bool> clip;
  std::optional<double> offset_mm;
  std::optional<double> swivel_deg;
  std::optional<std::string> about;
  std::optional<double> turned_deg;
};
LOBOLE_RESULT(RouteNodeRow, id, kind, occurrence, name, inner_path, frame,
              point_mm, radius_mm, at_mm, z, clip, offset_mm, swivel_deg, about,
              turned_deg)

// A section stated in full (a route without a library type).
struct RouteSectionRow {
  double od_mm;
  double wall_mm;
  std::optional<double> min_bend_radius_mm;
  std::optional<double> min_bend_ratio;
  std::optional<double> former_radius_mm;
  std::optional<double> kg_per_m;
  std::optional<std::string> material;
};
LOBOLE_RESULT(RouteSectionRow, od_mm, wall_mm, min_bend_radius_mm,
              min_bend_ratio, former_radius_mm, kg_per_m, material)

// A loom's wire: its numbers, and once solved its cut and path.
struct RouteWireRow {
  std::string name;
  uint64_t from;
  uint64_t to;
  std::optional<std::string> type;
  std::optional<std::string> colour;
  std::optional<double> od_mm;
  std::optional<double> gauge_mm2;
  std::optional<double> kg_per_m;
  std::optional<std::string> part_number;
  std::optional<double> cut_length_mm;
  std::optional<std::vector<uint64_t>> path;
};
LOBOLE_RESULT(RouteWireRow, name, from, to, type, colour, od_mm, gauge_mm2,
              kg_per_m, part_number, cut_length_mm, path)

// One span of the solved run, between two nodes.
struct RouteSegment {
  uint64_t from;
  uint64_t to;
  double length_mm;
  double min_radius_mm;
  std::optional<double> taut_mm;
  std::optional<double> reach_mm;
  std::optional<std::array<double, 3>> tightest_at_mm;
  double diameter_mm;
  size_t branch;
  std::optional<std::array<uint64_t, 2>> span;
};
LOBOLE_RESULT(RouteSegment, from, to, length_mm, min_radius_mm, taut_mm,
              reach_mm, tightest_at_mm, diameter_mm, branch, span)

// A tree's branch (a chain is one), or a loom's.
struct RouteBranch {
  std::vector<uint64_t> nodes;
  double length_mm;
  double diameter_mm;
  double min_bend_radius_mm;
  double min_radius_mm;
  std::optional<double> mass_g;
  std::optional<std::vector<std::string>> wires;
};
LOBOLE_RESULT(RouteBranch, nodes, length_mm, diameter_mm, min_bend_radius_mm,
              min_radius_mm, mass_g, wires)

// A hard line's bend.
struct RouteBend {
  double angle_deg;
  double straight_before_mm;
  double roll_deg;
};
LOBOLE_RESULT(RouteBend, angle_deg, straight_before_mm, roll_deg)

// A check: a finding, not an error. Over a motion study it is its worst
// sample's, with that sample's time and driver.
struct RouteCheck {
  std::string name;
  std::string status;
  double value;
  double limit;
  std::string note;
  std::optional<uint64_t> node;
  std::optional<std::array<double, 3>> at_mm;
  std::optional<int> sample;
  std::optional<double> t;
  std::optional<double> driver_deg;
  std::optional<double> driver_mm;
  std::optional<std::array<uint64_t, 2>> span;
  // over several studies: the study its worst sample is in
  std::optional<uint64_t> study;
};
LOBOLE_RESULT(RouteCheck, name, status, value, limit, note, node, at_mm, sample,
              t, driver_deg, driver_mm, span, study)

// A point the solve steered the run off a body by, or one that opened a
// bend tighter than the section allows (`for: "bend_radius"`).
struct RouteSteered {
  std::array<double, 3> at_mm;
  std::array<double, 3> from_mm;
  std::optional<std::string> for_;
  std::optional<std::string> body;
};
LOBOLE_RESULT(RouteSteered, at_mm, from_mm, for_, body)

// A stated span's length on a route.
struct RouteSpanRow {
  uint64_t from;
  uint64_t to;
  std::optional<double> slack_pct;
  std::optional<double> length_mm;
};
LOBOLE_RESULT(RouteSpanRow, from, to, slack_pct, length_mm)

// A route as add_route, set_route and list_routes answer it.
struct RouteRow {
  uint64_t id;
  std::string name;
  std::string kind;
  std::vector<RouteNodeRow> nodes;
  uint64_t part_id;
  uint64_t occurrence;
  std::string configuration;
  double diameter_mm;
  double wall_mm;
  double min_bend_radius_mm;
  std::optional<double> length_mm;
  std::optional<double> former_radius_mm;
  std::optional<double> min_radius_mm;
  std::optional<std::vector<RouteBend>> bends;
  std::optional<std::vector<RouteCheck>> checks;
  std::optional<std::string> type;
  std::optional<RouteSectionRow> section;
  std::optional<std::string> error;
  std::optional<std::string> length_mode;
  std::optional<std::vector<RouteSegment>> segments;
  std::optional<double> slack_pct;
  std::optional<double> fixed_length_mm;
  std::optional<double> max_unsupported_mm;
  std::optional<double> clearance_mm;
  std::optional<double> taut_mm;
  std::optional<double> reach_mm;
  std::optional<std::vector<RouteBranch>> branches;
  std::optional<std::vector<RouteWireRow>> wires;
  std::optional<std::string> sleeve;
  std::optional<double> fill;
  std::optional<double> mass_g;
  std::optional<std::vector<RouteSteered>> steered;
  std::optional<std::vector<RouteSpanRow>> spans;
  // The route this one is the other hand of
  // (docs/assemblies/routing.md#a-routes-other-hand).
  std::optional<uint64_t> mirror_of;
  // How it yields to other routes
  // (docs/assemblies/routing.md#routes-keep-clear-of-each-other): its
  // priority (absent: 0) and the routes it is bundled with by name.
  std::optional<int> priority;
  std::optional<std::vector<uint64_t>> bundled_with;
};
LOBOLE_RESULT(RouteRow, id, name, kind, nodes, part_id, occurrence,
              configuration, diameter_mm, wall_mm, min_bend_radius_mm,
              length_mm, former_radius_mm, min_radius_mm, bends, checks, type,
              section, error, length_mode, segments, slack_pct, fixed_length_mm,
              max_unsupported_mm, clearance_mm, taut_mm, reach_mm, branches,
              wires, sleeve, fill, mass_g, steered, spans, mirror_of, priority,
              bundled_with)

// A route of the assembly that does not build where its parts stand.
struct ErroredRoute {
  uint64_t id;
  std::string name;
  std::string error;
};
LOBOLE_RESULT(ErroredRoute, id, name, error)

// add_route, set_route, set_route_wires: the route, and the assembly's
// errored routes beside it.
struct RouteAnswer : RouteRow {
  std::vector<ErroredRoute> errored_routes;
};
LOBOLE_RESULT_EXTENDS(RouteAnswer, RouteRow, errored_routes)

// insert_route_node: the route with the new node's id.
struct RouteNodeInserted : RouteAnswer {
  uint64_t node;
};
LOBOLE_RESULT_EXTENDS(RouteNodeInserted, RouteAnswer, node)

struct RouteList {
  std::vector<RouteRow> routes;
  std::vector<ErroredRoute> errored_routes;
};
LOBOLE_RESULT(RouteList, routes, errored_routes)

struct RouteCutList {
  std::string path;
  int rows;
};
LOBOLE_RESULT(RouteCutList, path, rows)

// --- a routing problem as a file --------------------------------------------

// A route's run, as the assembly has it (export_route_problem) or as the
// file alone solves (solve_route_problem). Two runs alike to the bit have
// one `digest`.
struct RouteProblemRun {
  uint64_t id;
  std::string name;
  std::string kind;
  std::optional<double> length_mm;
  std::optional<double> min_radius_mm;
  std::optional<std::vector<RouteCheck>> checks;
  std::optional<std::string> digest;
  std::optional<std::string> error;
};
LOBOLE_RESULT(RouteProblemRun, id, name, kind, length_mm, min_radius_mm, checks,
              digest, error)

struct RouteProblemExport {
  std::string path;
  size_t bodies;
  size_t other_routes;
  std::vector<RouteProblemRun> routes;
};
LOBOLE_RESULT(RouteProblemExport, path, bodies, other_routes, routes)

struct RouteProblemSolved {
  std::string path;
  size_t bodies;
  size_t other_routes;
  // of the solve alone, the file read
  double solve_ms;
  std::vector<RouteProblemRun> routes;
};
LOBOLE_RESULT(RouteProblemSolved, path, bodies, other_routes, solve_ms, routes)

// --- propose_route ---------------------------------------------------------

// A node as add_route and set_route take one.
struct RouteStopRef {
  uint64_t occurrence;
  std::optional<std::vector<uint64_t>> inner_path;
  uint64_t frame;
  std::optional<double> swivel_deg;
  std::optional<std::string> about;
};
LOBOLE_RESULT(RouteStopRef, occurrence, inner_path, frame, swivel_deg, about)

struct RouteViaRef {
  uint64_t occurrence;
  std::optional<std::vector<uint64_t>> inner_path;
  std::array<double, 3> point_mm;
  std::optional<double> radius_mm;
};
LOBOLE_RESULT(RouteViaRef, occurrence, inner_path, point_mm, radius_mm)

struct RouteNodeRef {
  std::optional<RouteStopRef> stop;
  std::optional<RouteViaRef> via;
  std::optional<std::string> name;
};
LOBOLE_RESULT(RouteNodeRef, stop, via, name)

// Where a run is nearer or tighter than it states.
struct RouteTight {
  std::string check;
  std::optional<std::string> body;
  double value_mm;
  double limit_mm;
  std::array<double, 3> at_mm;
};
LOBOLE_RESULT(RouteTight, check, body, value_mm, limit_mm, at_mm)

// What the route's own solve makes of some nodes.
struct RouteTriedRun {
  bool clear;
  std::optional<double> length_mm;
  std::optional<double> min_radius_mm;
  std::optional<std::vector<RouteCheck>> checks;
  std::vector<RouteTight> tight;
  std::optional<std::string> error;
};
LOBOLE_RESULT(RouteTriedRun, clear, length_mm, min_radius_mm, checks, tight,
              error)

// The way between two stops (node ids) is closed: by what, and where.
struct RouteBlock {
  uint64_t from;
  uint64_t to;
  std::string body;
  std::array<double, 3> at_mm;
  double gap_mm;
  double need_mm;
};
LOBOLE_RESULT(RouteBlock, from, to, body, at_mm, gap_mm, need_mm)

struct RouteProposalRow {
  uint64_t route;
  std::string name;
  std::string status;
  std::vector<RouteNodeRef> nodes;
  // where the vias proposed are, assembly frame
  std::vector<std::array<double, 3>> vias_at_mm;
  size_t vias_now;
  RouteTriedRun run;
  RouteTriedRun without_vias;
  std::vector<RouteBlock> blocked;
  std::vector<std::string> crowds;
  double cell_mm;
  size_t solves;
  std::optional<std::string> stopped;
};
LOBOLE_RESULT(RouteProposalRow, route, name, status, nodes, vias_at_mm,
              vias_now, run, without_vias, blocked, crowds, cell_mm, solves,
              stopped)

struct RouteProposals {
  std::vector<RouteProposalRow> routes;
};
LOBOLE_RESULT(RouteProposals, routes)

struct RouteRemoved {
  uint64_t removed;
};
LOBOLE_RESULT(RouteRemoved, removed)

// --- route_report ---------------------------------------------------------

// A body near the run, as a clearance check measures it.
struct RouteNearest {
  std::string body;
  double gap_mm;
  std::array<double, 3> at_mm;
  bool inside;
};
LOBOLE_RESULT(RouteNearest, body, gap_mm, at_mm, inside)

// A branch's sampled centreline.
struct RouteCentreline {
  std::vector<uint64_t> nodes;
  std::vector<std::array<double, 3>> points_mm;
};
LOBOLE_RESULT(RouteCentreline, nodes, points_mm)

// A stop with `swivel_deg` at one sample of a motion study: the direction
// it is held in there (chosen once, at the worst sample) and how far that
// is turned from its frame's Z.
struct RoutePoseStop {
  uint64_t id;
  std::array<double, 3> z;
  double turned_deg;
};
LOBOLE_RESULT(RoutePoseStop, id, z, turned_deg)

// The route at one sample of a motion study.
struct RoutePose {
  size_t sample;
  double t;
  bool built;
  std::optional<double> driver_deg;
  std::optional<double> driver_mm;
  std::optional<std::string> error;
  std::optional<double> length_mm;
  std::optional<double> min_radius_mm;
  std::optional<double> taut_mm;
  std::optional<double> reach_mm;
  std::optional<double> clearance_mm;
  std::optional<std::string> nearest;
  // the nearest other route built at this sample, and the gap to it
  std::optional<double> route_gap_mm;
  std::optional<std::string> nearest_route;
  std::optional<size_t> steered;
  std::optional<std::vector<RoutePoseStop>> nodes;
  // over several studies: whose sample
  std::optional<uint64_t> study;
};
LOBOLE_RESULT(RoutePose, sample, t, built, driver_deg, driver_mm, error,
              length_mm, min_radius_mm, taut_mm, reach_mm, clearance_mm,
              nearest, route_gap_mm, nearest_route, steered, nodes, study)

// Direction advice for a stop ending a failing or folded span: the
// direction, the angle from where it points now, and the tightest radius
// of its spans turned so (absent: they run straight).
struct RouteDirectionAdvice {
  uint64_t node;
  std::array<double, 3> direction;
  double angle_deg;
  std::optional<double> radius_mm;
  std::optional<int> sample;
  // over several studies: whose sample
  std::optional<uint64_t> study;
};
LOBOLE_RESULT(RouteDirectionAdvice, node, direction, angle_deg, radius_mm,
              sample, study)

struct RouteReportRow {
  uint64_t id;
  std::string name;
  std::string kind;
  bool pass;
  std::vector<RouteCheck> checks;
  std::optional<double> length_mm;
  std::optional<std::string> length_mode;
  std::optional<double> taut_mm;
  std::optional<double> reach_mm;
  std::optional<std::vector<RouteSegment>> segments;
  std::string configuration;
  std::optional<std::string> error;
  std::optional<std::vector<RouteWireRow>> wires;
  std::optional<std::vector<RouteBranch>> branches;
  std::optional<double> mass_g;
  std::optional<double> clearance_mm;
  std::optional<std::vector<RouteNearest>> nearest;
  std::optional<std::vector<RouteCentreline>> centreline;
  std::optional<uint64_t> study;
  std::optional<std::string> held;
  std::optional<double> held_length_mm;
  std::optional<bool> moves;
  std::optional<std::vector<RoutePose>> poses;
  std::optional<std::vector<RouteDirectionAdvice>> directions;
  // why `directions` holds no row for a stop: a hard line, nothing fails,
  // or no turn helps
  std::optional<std::string> directions_note;
};
LOBOLE_RESULT(RouteReportRow, id, name, kind, pass, checks, length_mm,
              length_mode, taut_mm, reach_mm, segments, configuration, error,
              wires, branches, mass_g, clearance_mm, nearest, centreline, study,
              held, held_length_mm, moves, poses, directions, directions_note)

struct RouteReportStudy {
  uint64_t id;
  std::string name;
  size_t samples;
};
LOBOLE_RESULT(RouteReportStudy, id, name, samples)

// The two routes nearest each other where the parts stand
// (docs/assemblies/routing.md#routes-keep-clear-of-each-other): measured
// from the later one's side, as its solve measures it; `limit_mm` the
// larger clearance of the two (absent, and `status` unchecked, when
// neither keeps one).
// `routes`: the earlier in solve order first.
struct RouteGap {
  std::array<uint64_t, 2> routes;
  std::array<std::string, 2> names;
  double gap_mm;
  std::array<double, 3> at_mm;
  std::optional<double> limit_mm;
  std::string status;
};
LOBOLE_RESULT(RouteGap, routes, names, gap_mm, at_mm, limit_mm, status)

struct RouteReport {
  std::vector<RouteReportRow> routes;
  bool pass;
  std::optional<RouteReportStudy> study;
  // `studies`: every study it was checked over, in the order asked
  std::optional<std::vector<RouteReportStudy>> studies;
  std::optional<RouteGap> least_route_gap;
  std::vector<ErroredRoute> errored_routes;
};
LOBOLE_RESULT(RouteReport, routes, pass, study, studies, least_route_gap,
              errored_routes)

// --- the route-type library -----------------------------------------------

struct RouteTypeRow {
  std::string name;
  std::string kind;
  double od_mm;
  std::optional<double> wall_mm;
  std::optional<double> min_bend_radius_mm;
  std::optional<double> min_bend_ratio;
  std::optional<double> kg_per_m;
  std::optional<double> former_radius_mm;
  std::optional<std::string> material;
  std::optional<std::string> colour;
  std::optional<std::string> source;
  std::optional<double> gauge_mm2;
  bool built_in;
  bool verified;
};
LOBOLE_RESULT(RouteTypeRow, name, kind, od_mm, wall_mm, min_bend_radius_mm,
              min_bend_ratio, kg_per_m, former_radius_mm, material, colour,
              source, gauge_mm2, built_in, verified)

struct RouteTypes {
  std::vector<RouteTypeRow> types;
};
LOBOLE_RESULT(RouteTypes, types)

struct RouteTypeAdded {
  std::string name;
  size_t types;
};
LOBOLE_RESULT(RouteTypeAdded, name, types)

// --- route_clip_sites / clip_route ------------------------------------------

// A place a clip may sit (docs/assemblies/routing.md#clip-sites): the run
// there and the surface under it; `rule` and `reason` when it was turned
// down (listed with `rejected: true`).
struct RouteClipSite {
  std::array<double, 3> at_mm;
  double s_mm;
  size_t branch;
  std::array<double, 3> direction;
  std::optional<std::string> on;
  // the body of `on`'s part, its index as get_state lists them
  std::optional<size_t> body;
  std::optional<std::array<double, 3>> foot_mm;
  std::optional<std::array<double, 3>> normal;
  std::optional<double> offset_mm;
  std::optional<double> stand_off_mm;
  std::optional<double> clearance_mm;
  std::optional<std::string> clear_of;
  std::optional<std::array<double, 2>> spans_mm;
  std::optional<bool> over_motion;
  std::optional<std::string> rule;
  std::optional<std::string> reason;
  std::optional<int> sample;
};
LOBOLE_RESULT(RouteClipSite, at_mm, s_mm, branch, direction, on, body, foot_mm,
              normal, offset_mm, stand_off_mm, clearance_mm, clear_of, spans_mm,
              over_motion, rule, reason, sample)

// One support the route wants: its window, its candidates best first and
// the one chosen.
struct RouteClipSupport {
  size_t branch;
  std::array<double, 2> window_mm;
  uint64_t from;
  uint64_t to;
  std::vector<RouteClipSite> candidates;
  std::optional<size_t> chosen;
};
LOBOLE_RESULT(RouteClipSupport, branch, window_mm, from, to, candidates, chosen)

// A support no clip can hold: the nearest surface, why it was not taken,
// and the stretch left unheld.
struct RouteClipUnsupported {
  size_t support;
  std::array<double, 2> window_mm;
  std::string why;
  std::optional<std::string> nearest;
  std::optional<double> nearest_mm;
  double stretch_mm;
};
LOBOLE_RESULT(RouteClipUnsupported, support, window_mm, why, nearest,
              nearest_mm, stretch_mm)

struct RouteClipSites {
  uint64_t route;
  double spacing_mm;
  double reach_mm;
  double width_mm;
  double step_mm;
  double play_deg;
  std::vector<RouteClipSupport> supports;
  std::vector<RouteClipSite> chosen;
  std::vector<RouteClipUnsupported> unsupported;
  // branches between two breakouts no clip can hold, held across by the
  // clips round them
  std::optional<std::vector<size_t>> bridged;
  double longest_mm;
  std::optional<uint64_t> study;
  std::optional<std::vector<RouteClipSite>> rejected;
};
LOBOLE_RESULT(RouteClipSites, route, spacing_mm, reach_mm, width_mm, step_mm,
              play_deg, supports, chosen, unsupported, bridged, longest_mm,
              study, rejected)

// A clip clip_route placed (or, dry, would place).
struct RouteClipPlaced {
  std::array<double, 3> at_mm;
  double s_mm;
  std::string on;
  double stand_off_mm;
  std::array<double, 3> position_mm;
  std::optional<uint64_t> occurrence;
  std::optional<uint64_t> spacer;
  std::optional<uint64_t> node;
  std::optional<std::vector<uint64_t>> mates;
  std::optional<std::vector<uint64_t>> fasteners;
};
LOBOLE_RESULT(RouteClipPlaced, at_mm, s_mm, on, stand_off_mm, position_mm,
              occurrence, spacer, node, mates, fasteners)

// clip_route: the clips, and the route as list_routes gives it.
struct RouteClipped : RouteAnswer {
  std::vector<RouteClipPlaced> clips;
  bool dry_run;
};
LOBOLE_RESULT_EXTENDS(RouteClipped, RouteAnswer, clips, dry_run)

// --- openings (docs/assemblies/routing.md#openings) ------------------------

// Its panel: the placed part and the body cut.
struct OpeningPanelRow {
  uint64_t occurrence;
  std::optional<std::vector<uint64_t>> inner_path;
  std::optional<uint64_t> body_id;
};
LOBOLE_RESULT(OpeningPanelRow, occurrence, inner_path, body_id)

// One thing let through: a route (a branch of it) or a placed part.
struct OpeningThroughRow {
  std::optional<uint64_t> route;
  std::optional<uint64_t> branch;
  std::optional<uint64_t> occurrence;
  std::optional<std::vector<uint64_t>> inner_path;
};
LOBOLE_RESULT(OpeningThroughRow, route, branch, occurrence, inner_path)

// Where something passes the panel: which of `through` (its index), in the
// assembly's frame, the wall it crosses there, and the gap the cut actually
// leaves it.
struct OpeningCrossingRow {
  uint64_t through;
  std::string what;
  std::string shape;
  std::array<double, 3> at_mm;
  std::array<double, 3> normal;
  double angle_deg;
  double thickness_mm;
  std::optional<double> gap_mm;
  // Over a motion study: the poses united (the standing one and each
  // sample), and the sample the least gap is at (absent: where things
  // stand).
  std::optional<uint64_t> poses;
  std::optional<uint64_t> gap_sample;
};
LOBOLE_RESULT(OpeningCrossingRow, through, what, shape, at_mm, normal,
              angle_deg, thickness_mm, gap_mm, poses, gap_sample)

// What is fitted in the cut (`for`: grommet or edge_trim): a grommet (a
// part) or a trim's `mm`.
struct OpeningAllowanceRow {
  std::string for_;
  std::optional<uint64_t> part;
  std::optional<double> mm;
};
LOBOLE_RESULT(OpeningAllowanceRow, for_, part, mm)

// The grommet seated in the cut: its frame's hole and bore, and the run's
// diameter through it (the route's fit row there: pass, fail or
// unchecked).
struct OpeningGrommetRow {
  uint64_t occurrence;
  std::string frame;
  double panel_hole_mm;
  std::optional<double> bore_mm;
  double run_mm;
  std::string fit;
};
LOBOLE_RESULT(OpeningGrommetRow, occurrence, frame, panel_hole_mm, bore_mm,
              run_mm, fit)

// One outline of the cut: its size and what is left around it.
struct OpeningOutlineRow {
  uint64_t cut;
  uint64_t loops;
  double area_mm2;
  bool notch;
  double web_to_edge_mm;
  std::optional<double> web_to_other_mm;
  double open_fraction;
  std::optional<bool> merged;
};
LOBOLE_RESULT(OpeningOutlineRow, cut, loops, area_mm2, notch, web_to_edge_mm,
              web_to_other_mm, open_fraction, merged)

struct OpeningRow {
  uint64_t id;
  std::string name;
  OpeningPanelRow panel;
  std::vector<OpeningThroughRow> through;
  std::optional<double> clearance_mm;
  std::optional<std::string> shape;
  std::optional<double> min_web_mm;
  std::optional<uint64_t> study;
  std::optional<OpeningAllowanceRow> allowance;
  // The part and body cut, and the feature that cuts it.
  std::optional<uint64_t> part_id;
  std::optional<uint64_t> body_id;
  std::optional<std::string> feature;
  std::vector<OpeningCrossingRow> crossings;
  std::vector<OpeningOutlineRow> outlines;
  std::vector<uint64_t> also_shown_by;
  std::optional<OpeningGrommetRow> grommet;
  std::optional<std::string> error;
};
LOBOLE_RESULT(OpeningRow, id, name, panel, through, clearance_mm, shape,
              min_web_mm, study, allowance, part_id, body_id, feature,
              crossings, outlines, also_shown_by, grommet, error)

struct ErroredOpening {
  uint64_t id;
  std::string name;
  std::string error;
};
LOBOLE_RESULT(ErroredOpening, id, name, error)

// add_opening, set_opening: the opening, and the assembly's errored
// openings beside it.
struct OpeningAnswer {
  OpeningRow opening;
  std::vector<ErroredOpening> errored_openings;
};
LOBOLE_RESULT(OpeningAnswer, opening, errored_openings)

struct OpeningList {
  std::vector<OpeningRow> openings;
  std::vector<ErroredOpening> errored_openings;
};
LOBOLE_RESULT(OpeningList, openings, errored_openings)

struct OpeningRemoved {
  uint64_t removed;
  std::vector<ErroredOpening> errored_openings;
};
LOBOLE_RESULT(OpeningRemoved, removed, errored_openings)

} // namespace remote
