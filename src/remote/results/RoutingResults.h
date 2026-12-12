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
};
LOBOLE_RESULT(RouteCheck, name, status, value, limit, note, node, at_mm, sample,
              t, driver_deg, driver_mm, span)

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
};
LOBOLE_RESULT(RouteRow, id, name, kind, nodes, part_id, occurrence,
              configuration, diameter_mm, wall_mm, min_bend_radius_mm,
              length_mm, former_radius_mm, min_radius_mm, bends, checks, type,
              section, error, length_mode, segments, slack_pct, fixed_length_mm,
              max_unsupported_mm, clearance_mm, taut_mm, reach_mm, branches,
              wires, sleeve, fill, mass_g, steered, spans)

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
  std::optional<size_t> steered;
  std::optional<std::vector<RoutePoseStop>> nodes;
};
LOBOLE_RESULT(RoutePose, sample, t, built, driver_deg, driver_mm, error,
              length_mm, min_radius_mm, taut_mm, reach_mm, clearance_mm,
              nearest, steered, nodes)

// Direction advice for a stop ending a failing or folded span: the
// direction, the angle from where it points now, and the tightest radius
// of its spans turned so (absent: they run straight).
struct RouteDirectionAdvice {
  uint64_t node;
  std::array<double, 3> direction;
  double angle_deg;
  std::optional<double> radius_mm;
  std::optional<int> sample;
};
LOBOLE_RESULT(RouteDirectionAdvice, node, direction, angle_deg, radius_mm,
              sample)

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

struct RouteReport {
  std::vector<RouteReportRow> routes;
  bool pass;
  std::optional<RouteReportStudy> study;
  std::vector<ErroredRoute> errored_routes;
};
LOBOLE_RESULT(RouteReport, routes, pass, study, errored_routes)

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

} // namespace remote
