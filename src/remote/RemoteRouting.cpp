// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RemoteRouting.h"

#include "cad/CADMaterials.h"
#include "core/Angles.h"
#include "core/DatumFrame.h"
#include "core/Document.h"
#include "core/MotionStudy.h"
#include "core/Route.h"
#include "core/RouteMotion.h"
#include "core/RouteSolve.h"
#include "core/features/FrameFeature.h"
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/MotionActions.h"
#include "ui/RouteActions.h"
#include "ui/VariableActions.h"

#include <algorithm>
#include <cmath>
#include <fstream>

using nlohmann::json;

namespace remote {

// describe: one row per `m ==` branch below — extend together.
static constexpr MethodDoc RoutingMethods[] = {
    {"add_route",
     "Route a run between parts of the active assembly "
     "(docs/assemblies/routing.md): a hard line (`kind: rigid`, bent "
     "line-arc-line on its former), a hose or a cable (`hose`/`cable`: "
     "the smooth run that bends least between its nodes, one cubic Hermite "
     "span between each two). `nodes` in order along "
     "the run, each {stop: {occurrence: id|name, frame: id|name, "
     "inner_path?}} -- a Frame of that part, the run passing through its "
     "origin along its Z: a port at an end, a clip in the middle (checked "
     "to sit on a straight) -- or {via: {occurrence, point_mm: [x, y, z], "
     "inner_path?}}, a point in that part's coordinates riding with it (a "
     "hard line's corner; with `radius_mm` a SOFT via, the run passing "
     "within that of the point where it bends least: "
     "docs/assemblies/routing.md#soft-via-points); either takes `name`. "
     "The section: `type`, a "
     "library entry (list_route_types), or stated in full: od_mm, wall_mm, "
     "min_bend_radius_mm or min_bend_ratio (one; nothing assumes it), "
     "former_radius_mm? (rigid; absent: the minimum), kg_per_m?, "
     "material?. The route writes a part of its own in the Routes folder, "
     "placed fixed at the origin -- what the BOM, mass, clash and exports "
     "read -- and follows its stops and via points on every solve. "
     "Refused, changing nothing, when it cannot be built where the parts "
     "stand now (a straight too short for its bends, a stop that does not "
     "resolve). Returns the route: nodes where they are, length_mm (the "
     "cut length), length_mode, segments {from, to, length_mm, "
     "min_radius_mm}, bends (rigid), and its checks (bend_radius, fit, "
     "clip_off_straight (rigid), clip_spacing, does_not_reach -- judged "
     "against reach_mm, the shortest run keeping the minimum radius, "
     "arc-straight-arc per span, beside taut_mm, the one that bends "
     "least; a check that fails is a finding, not an error), with "
     "errored_routes. `clearance_mm`: the gap the tube keeps to every "
     "other body, KEPT by the solve: a hose or cable built too near a body "
     "is re-solved clear -- its slack, via directions and soft vias placed "
     "clear, then steering points (`steered` [{at_mm, from_mm, body}], "
     "never nodes) moving it off the body, its slack then a share of the "
     "steered run taut; a clear run bending tighter than the section "
     "allows is opened by points of its own (`for: \"bend_radius\"` in "
     "place of `body`) -- and its `clearance` check says the gap it keeps, "
     "or fails naming the body where no clear run is within reach (a rigid "
     "line is measured, not steered; docs/assemblies/routing.md"
     "#clearance). "
     "`segments` [[a, b], ...] (node ids, 1 = the first of `nodes`, or "
     "names) makes a hose or cable a TREE: a breakout is a via point with "
     "three or more segments, its first two its trunk "
     "(docs/assemblies/routing.md#branching); without, the nodes in order "
     "are a chain. A cable may carry `wires` [{name, from, to, type? (a "
     "wire type) | od_mm + kg_per_m (+ gauge_mm2?), colour?, "
     "part_number?}] from end to end (from/to: end nodes, id or name), "
     "with `sleeve` (a sleeve type) and `fill?` (0.75): then its section is "
     "their bundle and no type or od_mm is given "
     "(docs/assemblies/routing.md#wires-and-bundles). Not in a batch: it "
     "makes a tab.",
     "kind:@route_kinds, nodes:object[], name?:string, "
     "type?:string, od_mm?:number>0, wall_mm?:number>=0, "
     "min_bend_radius_mm?:number>0, min_bend_ratio?:number>0, "
     "former_radius_mm?:number>0, kg_per_m?:number>0, material?:string, "
     "slack_pct?:number>=0, fixed_length_mm?:number>0, "
     "max_unsupported_mm?:number>0, clearance_mm?:number>=0, "
     "segments?:any[], wires?:object[], "
     "sleeve?:string, fill?:number>0",
     NotInBatch,
     "id:int, name:string, kind:string, nodes:object[], part_id:int, "
     "occurrence:int, configuration:string, diameter_mm:number, "
     "wall_mm:number, min_bend_radius_mm:number, length_mm?:number, "
     "former_radius_mm?:number, min_radius_mm?:number, bends?:object[], "
     "checks?:object[], type?:string, section?:object, error?:string, "
     "length_mode?:string, segments?:object[], slack_pct?:number, "
     "fixed_length_mm?:number, max_unsupported_mm?:number, "
     "clearance_mm?:number, taut_mm?:number, reach_mm?:number, "
     "branches?:object[], wires?:object[], sleeve?:string, fill?:number, "
     "mass_g?:number, steered?:object[], errored_routes:object[]"},
    {"set_route",
     "Change route `route` (id or name): any of add_route's fields. "
     "`nodes` replaces the whole list; `type`, or any section number, "
     "replaces the whole section (a section stated in full, as add_route "
     "takes it). Refused, changing nothing, when the route would not "
     "build. `slack_pct` or `fixed_length_mm` replaces the length mode "
     "(slack_pct 0: taut). `nodes` without `segments` makes it a chain "
     "again; `segments` replaces the tree; `wires`, `sleeve`, `fill` as "
     "set_route_wires. `clearance_mm` is kept by the solve, as add_route "
     "says. Returns the route, as add_route does.",
     "route:int|string, kind?:@route_kinds, nodes?:object[], "
     "name?:string, type?:string, od_mm?:number>0, wall_mm?:number>=0, "
     "min_bend_radius_mm?:number>0, min_bend_ratio?:number>0, "
     "former_radius_mm?:number>0, kg_per_m?:number>0, material?:string, "
     "slack_pct?:number>=0, fixed_length_mm?:number>0, "
     "max_unsupported_mm?:number>0, clearance_mm?:number>=0, "
     "segments?:any[], wires?:object[], "
     "sleeve?:string, fill?:number>0",
     NoFlags,
     "id:int, name:string, kind:string, nodes:object[], part_id:int, "
     "occurrence:int, configuration:string, diameter_mm:number, "
     "wall_mm:number, min_bend_radius_mm:number, length_mm?:number, "
     "former_radius_mm?:number, min_radius_mm?:number, bends?:object[], "
     "checks?:object[], type?:string, section?:object, error?:string, "
     "length_mode?:string, segments?:object[], slack_pct?:number, "
     "fixed_length_mm?:number, max_unsupported_mm?:number, "
     "clearance_mm?:number, taut_mm?:number, reach_mm?:number, "
     "branches?:object[], wires?:object[], sleeve?:string, fill?:number, "
     "mass_g?:number, steered?:object[], errored_routes:object[]"},
    {"set_route_wires",
     "Set the wires of cable route `route` (id or name): `wires` "
     "[{name, from, to, type? | od_mm + kg_per_m (+ gauge_mm2?), colour?, "
     "part_number?}] replaces the list, each from end node to end node (id "
     "or name) along the unique path between them through the route's "
     "tree; `sleeve` (a sleeve type) and `fill` (0.75) the bundle's "
     "(docs/assemblies/routing.md#wires-and-bundles). A loom's section is "
     "then its wires': each branch's diameter is sqrt(sum od^2 / fill) plus "
     "the sleeve's two walls, it bends no tighter than the sleeve's ratio "
     "of that (or its stiffest wire's own minimum), and its body weighs its "
     "wires' and sleeve's kg/m times its length -- so a type or stated "
     "section the route had is dropped. To take them away, set_route "
     "{wires: [], type | od_mm...}. Refused, changing "
     "nothing, when the route would not build. Returns the route with "
     "`wires` (each with its cut_length_mm: its path's segments plus each "
     "end frame's internal_mm, and its `path`).",
     "route:int|string, wires:object[], sleeve?:string, fill?:number>0",
     NoFlags,
     "id:int, name:string, kind:string, nodes:object[], wires:object[], "
     "branches?:object[], segments?:object[], length_mm?:number, "
     "mass_g?:number, checks?:object[], error?:string, "
     "errored_routes:object[]"},
    {"export_route_cut_list",
     "Write route `route`'s wire cut list to a CSV `path`: one row per wire "
     "(wire,from,to,type,gauge_mm2,od_mm,colour,part_number,cut_length_mm), "
     "the cut length its path through the tree plus each end frame's "
     "internal_mm, as route_report gives it -- the cut list beside the BOM, "
     "as export_cut_list is a tube frame's.",
     "route:int|string, path:string", NotInBatch, "path:string, rows:int"},
    {"insert_route_node",
     "Insert a node into route `route` (id or name): `node` in add_route's "
     "node form ({stop: ...} or {via: ...}, name?), after the node whose id "
     "is `after`, or -- without it -- where it falls along the solved run "
     "(the nearest point of the centreline, by arc length; the ends stay "
     "the ends): a clip dropped on a hose. On a tree the node goes where it "
     "falls on the nearest branch, its segment split, and `after` is "
     "refused. Refused, changing nothing, when "
     "the route would not build. Returns the route with `node`, the new "
     "node's id.",
     "route:int|string, node:object, after?:int", NoFlags,
     "id:int, name:string, kind:string, nodes:object[], node:int, "
     "part_id:int, occurrence:int, configuration:string, "
     "diameter_mm:number, wall_mm:number, min_bend_radius_mm:number, "
     "length_mm?:number, checks?:object[], segments?:object[], "
     "length_mode?:string, error?:string, errored_routes:object[]"},
    {"route_report",
     "The checks of the active assembly's routes, or of `route` (id or "
     "name), where their parts stand now: per route `pass` (every check "
     "passes or is unchecked, and it builds), its checks {name, status "
     "pass|fail|unchecked, value, limit, node?, at_mm?, sample?, note} -- "
     "bend_radius, fit, clip_off_straight (rigid), clip_spacing (with "
     "max_unsupported_mm), does_not_reach (with fixed_length_mm), "
     "clearance (with clearance_mm: the tube's surface to every other "
     "body's mesh, less its deflection (none to a plane, which meshes "
     "exactly), not within a stop's stub of it -- "
     "the measure the solve keeps it clear by; `nearest` names the closest "
     "bodies) -- its length_mm, length_mode, "
     "taut_mm and reach_mm, and segments {from, to, length_mm, taut_mm, "
     "reach_mm, min_radius_mm, tightest_at_mm?, diameter_mm, branch}, "
     "`configuration`, `error` (docs/assemblies/routing.md#checks); a "
     "tree's bend_radius is one row per branch, and a loom answers its "
     "`wires` and `branches`. `clearance_to` [occurrence paths or ids] "
     "narrows the bodies a clearance is measured against in this report "
     "(the run is the document's: it is not steered again). `centreline: "
     "true` adds each branch's sampled centreline {nodes, points_mm}. "
     "`study` (a motion study id, its run stored and current) checks "
     "them OVER THE MOTION instead (docs/assemblies/routing.md"
     "#over-a-motion): at every sample the assembly is posed as the run "
     "left it and each route built at the length it was cut to (`held`: "
     "fixed, or as cut now; a tree takes its slack again), and each check "
     "is its worst sample's {sample, t, driver_deg|driver_mm} -- with "
     "does_not_reach (the cut length against the longest reach_mm), "
     "length_change (reach_mm's range over the study), `builds` (a sample "
     "where it does not build, or where a run kept clear passes a body on "
     "the other side than at the sample before) and, on a rigid line, "
     "`moves` (its nodes moving relative to each other). A route with "
     "clearance_mm is steered at every sample as its solve would steer it "
     "there, starting from the sample before's steering points. `poses` "
     "per sample {sample, t, driver, built, length_mm, min_radius_mm, "
     "taut_mm, reach_mm, clearance_mm?, nearest?, steered?, error?}, "
     "`moves` and `held_length_mm`.",
     "route?:int|string, study?:int, centreline?:bool, "
     "clearance_to?:any[]",
     Deferrable,
     "routes:{id:int, name:string, kind:string, pass:bool, "
     "checks:object[], length_mm?:number, length_mode?:string, "
     "taut_mm?:number, reach_mm?:number, segments?:object[], "
     "configuration:string, error?:string, wires?:object[], "
     "branches?:object[], mass_g?:number, clearance_mm?:number, "
     "nearest?:object[], centreline?:object[], study?:int, held?:string, "
     "held_length_mm?:number, moves?:bool, poses?:object[]}[], "
     "pass:bool, study?:object, errored_routes:object[]"},
    {"remove_route",
     "Remove route `route` (id or name), with its part and that part's "
     "placement. One undo step brings all three back. Not in a batch: it "
     "deletes a tab.",
     "route:int|string", NotInBatch, "removed:int"},
    {"list_routes",
     "The active assembly's routes, each as add_route answers it: kind, "
     "section (type or stated), nodes with where they stand (at_mm, a "
     "stop's z), length_mm (the centreline's: the cut length), bends "
     "{angle_deg, straight_before_mm, roll_deg}, min_radius_mm, its checks "
     "{name, status pass|fail|unchecked, value, limit, node?, at_mm?, "
     "note}, part_id and occurrence, `configuration` (the one the run was "
     "taken in), and `error` when it does not build where its parts now "
     "stand (its part keeps the last good run).",
     "", Deferrable,
     "routes:{id:int, name:string, kind:string, nodes:object[], "
     "part_id:int, occurrence:int, configuration:string, "
     "diameter_mm:number, wall_mm:number, min_bend_radius_mm:number, "
     "length_mm?:number, former_radius_mm?:number, min_radius_mm?:number, "
     "bends?:object[], checks?:object[], type?:string, section?:object, "
     "error?:string, length_mode?:string, segments?:object[], "
     "slack_pct?:number, fixed_length_mm?:number, "
     "max_unsupported_mm?:number, clearance_mm?:number, taut_mm?:number, "
     "reach_mm?:number, branches?:object[], wires?:object[], "
     "sleeve?:string, fill?:number, mass_g?:number, "
     "steered?:object[]}[], errored_routes:object[]"},
    {"list_route_types",
     "The route-type library (docs/assemblies/routing.md#route-types): the "
     "built-in entries, each with the datasheet it came from (`source`, "
     "and `verified`: whether its numbers were read off that sheet), then "
     "the project's own (add_route_type). Besides the runs (hose, cable, "
     "rigid) it holds a loom's wires (`wire`: od_mm insulated, gauge_mm2, "
     "kg_per_m) and sleeves (`sleeve`: wall_mm, min_bend_ratio of the "
     "bundle, kg_per_m at od_mm). `kind` narrows to one of those; "
     "`fits_bore_mm` to the entries whose outside diameter passes a bore of "
     "that size.",
     "kind?:@route_type_kinds, fits_bore_mm?:number>0", Deferrable,
     "types:{name:string, kind:string, od_mm:number, wall_mm?:number, "
     "min_bend_radius_mm?:number, min_bend_ratio?:number, "
     "kg_per_m?:number, former_radius_mm?:number, material?:string, "
     "colour?:string, source?:string, gauge_mm2?:number, built_in:bool, "
     "verified:bool}[]"},
    {"add_route_type",
     "Add a route type to the project's library (saved in project.json, "
     "undone like a variable): name, kind, od_mm, wall_mm (hose and "
     "rigid; none on a cable), min_bend_radius_mm (to the centreline) OR "
     "min_bend_ratio (times the diameter) -- one, nothing assumes it -- "
     "kg_per_m?, material?, colour? (#rrggbb), former_radius_mm? (rigid "
     "only), source? (the datasheet, in words). A `wire` takes od_mm "
     "(insulated), gauge_mm2 and kg_per_m (its own bend optional: the "
     "bundle's governs); a `sleeve` wall_mm, min_bend_ratio (of the bundle "
     "it covers) and kg_per_m at its od_mm. A built-in name or one the "
     "project has is refused; `replace: true` replaces the project's own. "
     "`verified: true` says its numbers were read off the datasheet "
     "`source` names (refused without a source).",
     "name:string, kind:@route_type_kinds, od_mm:number>0, "
     "gauge_mm2?:number>0, "
     "wall_mm?:number>=0, min_bend_radius_mm?:number>0, "
     "min_bend_ratio?:number>0, kg_per_m?:number>0, material?:string, "
     "colour?:string, former_radius_mm?:number>0, source?:string, "
     "verified?:bool, replace?:bool",
     NotInBatch, "name:string, types:int"},
};

std::span<const MethodDoc> RoutingMethodDocs() { return RoutingMethods; }

namespace {

bool MaterialKnown(const std::string& slug) {
  const auto& all = CADMaterials::MaterialLibrary::AllSlugs();
  return std::find(all.begin(), all.end(), slug) != all.end();
}

std::string Fmt(double v) {
  char buf[32];
  std::snprintf(buf, sizeof buf, "%.4g", v);
  return buf;
}

json Vec(const glm::dvec3& v) { return json::array({v.x, v.y, v.z}); }

AssemblyDocument& ActiveAssembly(ui::AppState& state) {
  if (!state.assembly)
    throw std::runtime_error(
        "the active document is not an assembly — a route runs between "
        "parts of one; switch tabs with set_active_part (see list_parts)");
  return *state.assembly;
}

const Occurrence* OccurrenceArg(const AssemblyDocument& a, const json& v,
                                const std::string& what) {
  const Occurrence* o = nullptr;
  if (v.is_number_unsigned())
    o = a.FindById(v.get<uint64_t>());
  else if (v.is_string())
    o = UniqueNamed(
        a.GetOccurrences(), v.get<std::string>(), "occurrence",
        [](const Occurrence& x) -> const std::string& { return x.name; },
        [](const Occurrence& x) { return x.id; });
  else
    throw std::runtime_error(what + ": `occurrence` is an id or a name");
  if (o == nullptr)
    throw std::runtime_error(what + ": no occurrence " + v.dump() +
                             " here (list_occurrences)");
  return o;
}

// One node of add_route's / set_route's `nodes`.
RouteNode ParseNode(ui::AppState& state, const AssemblyDocument& a,
                    const json& j, uint64_t id) {
  const std::string what =
      id == 0 ? std::string("node") : "nodes[" + std::to_string(id - 1) + "]";
  if (!j.is_object() || j.contains("stop") == j.contains("via"))
    throw std::runtime_error(what +
                             " is {stop: {occurrence, frame, inner_path?}} or "
                             "{via: {occurrence, point_mm, inner_path?}}, "
                             "with name? beside either");
  for (auto it = j.begin(); it != j.end(); ++it)
    if (it.key() != "stop" && it.key() != "via" && it.key() != "name")
      throw std::runtime_error(what + ": unknown key '" + it.key() +
                               "' (a node takes stop or via, and name)");
  RouteNode n;
  n.id = id;
  if (j.contains("name")) {
    if (!j.at("name").is_string())
      throw std::runtime_error(what + ": `name` is a string");
    n.name = j.at("name").get<std::string>();
  }
  const bool stop = j.contains("stop");
  const json& b = stop ? j.at("stop") : j.at("via");
  const std::vector<std::string> keys =
      stop ? std::vector<std::string>{"occurrence", "frame", "inner_path"}
           : std::vector<std::string>{"occurrence", "point_mm", "inner_path",
                                      "radius_mm"};
  if (!b.is_object())
    throw std::runtime_error(what + ": `" + (stop ? "stop" : "via") +
                             "` is an object");
  for (auto it = b.begin(); it != b.end(); ++it)
    if (std::find(keys.begin(), keys.end(), it.key()) == keys.end())
      throw std::runtime_error(what + ": unknown key '" + it.key() + "' in " +
                               (stop ? "stop" : "via") + " (it takes " +
                               KnownList(keys) + ")");
  if (!b.contains("occurrence"))
    throw std::runtime_error(what + " needs `occurrence`");
  const Occurrence* o = OccurrenceArg(a, b.at("occurrence"), what);
  n.at.occurrenceId = o->id;
  if (b.contains("inner_path")) {
    if (!b.at("inner_path").is_array())
      throw std::runtime_error(what + ": inner_path is a list of ids");
    for (const json& x : b.at("inner_path")) {
      if (!x.is_number_unsigned())
        throw std::runtime_error(what + ": inner_path is a list of ids");
      n.at.innerPath.push_back(x.get<uint64_t>());
    }
  }
  // The part the path ends at.
  const Occurrence* leaf = o;
  for (const uint64_t inner : n.at.innerPath) {
    const AssemblyDocument* sub = leaf->refKind == OccurrenceRef::Assembly
                                      ? ui::AssemblyDocById(state, leaf->partId)
                                      : nullptr;
    leaf = sub != nullptr ? sub->FindById(inner) : nullptr;
    if (leaf == nullptr)
      throw std::runtime_error(what + ": inner_path names " +
                               std::to_string(inner) +
                               ", which is not inside "
                               "'" +
                               o->name + "'");
  }
  if (leaf->refKind != OccurrenceRef::Part)
    throw std::runtime_error(what + ": '" + leaf->name +
                             "' is a sub-assembly, which has no frames or "
                             "points of its own: add inner_path down to the "
                             "part you mean");
  if (stop) {
    n.kind = RouteNodeKind::Stop;
    if (!b.contains("frame"))
      throw std::runtime_error(what + ": a stop names a `frame` (id or name) "
                                      "of the part");
    // Its frames by name, as add_mate resolves them: the live part
    const Document* part = ui::PartDocById(state, leaf->partId);
    if (part == nullptr)
      throw std::runtime_error(what + ": the part of '" + leaf->name +
                               "' is not loaded");
    std::string frames;
    const Feature* hit = datumframe::Find(*part, b.at("frame"), frames);
    if (hit == nullptr)
      throw std::runtime_error(
          what + ": no Frame " + b.at("frame").dump() + " on the part of '" +
          leaf->name + "'; there: " +
          (frames.empty() ? std::string("none (add_feature type Frame on "
                                        "that part, with route {bore_mm})")
                          : frames));
    if (dynamic_cast<const FrameFeature*>(hit) == nullptr)
      throw std::runtime_error(
          what + ": " + b.at("frame").dump() + " is a " +
          datumframe::KindLabel(*hit) +
          ", and a stop needs a Frame: the run passes along a Z it means "
          "(add a Frame on it)");
    n.at.anchor.frameId = hit->GetId();
  } else {
    n.kind = RouteNodeKind::Via;
    const json& pt = b.contains("point_mm") ? b.at("point_mm") : json();
    if (!pt.is_array() || pt.size() != 3 ||
        !std::all_of(pt.begin(), pt.end(),
                     [](const json& x) { return x.is_number(); }))
      throw std::runtime_error(what + ": a via names `point_mm` [x, y, z], "
                                      "in that part's coordinates");
    n.pointMm = {pt[0].get<double>(), pt[1].get<double>(), pt[2].get<double>()};
    if (b.contains("radius_mm")) {
      if (!b.at("radius_mm").is_number() ||
          !(b.at("radius_mm").get<double>() > 0.0))
        throw std::runtime_error(what + ": a soft via's `radius_mm` is a "
                                        "number above 0 (how far from "
                                        "point_mm the run may pass)");
      n.radiusMm = b.at("radius_mm").get<double>();
    }
  }
  return n;
}

const char* kSectionKeys[] = {
    "od_mm",          "wall_mm",          "min_bend_radius_mm",
    "min_bend_ratio", "former_radius_mm", "kg_per_m",
    "material"};

// The fields add_route and set_route share, read into `r`. `whole`: every
// field is the call's (add_route); otherwise only what it gives.
RouteKind KindArg(const json& v) {
  const std::string kind = v.get<std::string>();
  const auto k = route::KindFromName(kind);
  if (!k)
    throw std::runtime_error("kind '" + kind + "' is not one of " +
                             route::KindNames());
  return *k;
}

std::vector<RouteNode> NodesArg(ui::AppState& state, const AssemblyDocument& a,
                                const json& v) {
  std::vector<RouteNode> out;
  uint64_t id = 1;
  for (const json& nj : v)
    out.push_back(ParseNode(state, a, nj, id++));
  return out;
}

// A node of `r` named by its id or its name (segments, a wire's ends).
uint64_t NodeRef(const Route& r, const json& v, const std::string& what) {
  if (v.is_number_unsigned()) {
    const uint64_t id = v.get<uint64_t>();
    if (r.FindNode(id) == nullptr)
      throw std::runtime_error(what + ": the route has no node " +
                               std::to_string(id) +
                               " (ids are 1, 2, ... in "
                               "the order of `nodes`)");
    return id;
  }
  if (v.is_string()) {
    const RouteNode* hit = nullptr;
    for (const RouteNode& n : r.nodes)
      if (n.name == v.get<std::string>()) {
        if (hit != nullptr)
          throw std::runtime_error(what + ": two nodes are named " + v.dump() +
                                   ": name it by its id");
        hit = &n;
      }
    if (hit == nullptr) {
      std::vector<std::string> names;
      for (const RouteNode& n : r.nodes)
        if (!n.name.empty())
          names.push_back(n.name);
      throw std::runtime_error(
          what + ": no node named " + v.dump() + "; named: " +
          (names.empty() ? std::string("none") : KnownList(names)));
    }
    return hit->id;
  }
  throw std::runtime_error(what + ": a node is its id or its name");
}

std::vector<std::pair<uint64_t, uint64_t>> SegmentsArg(const Route& r,
                                                       const json& v) {
  std::vector<std::pair<uint64_t, uint64_t>> out;
  if (!v.is_array())
    throw std::runtime_error("`segments` is a list of [node, node] pairs");
  for (size_t i = 0; i < v.size(); i++) {
    const std::string what = "segments[" + std::to_string(i) + "]";
    if (!v[i].is_array() || v[i].size() != 2)
      throw std::runtime_error(what + " is [node, node] (ids or names)");
    out.push_back({NodeRef(r, v[i][0], what), NodeRef(r, v[i][1], what)});
  }
  return out;
}

std::vector<RouteWire> WiresArg(const Route& r, const json& v) {
  std::vector<RouteWire> out;
  if (!v.is_array())
    throw std::runtime_error("`wires` is a list of {name, from, to, ...}");
  const std::vector<std::string> keys = {"name",     "from",   "to",
                                         "type",     "od_mm",  "gauge_mm2",
                                         "kg_per_m", "colour", "part_number"};
  for (size_t i = 0; i < v.size(); i++) {
    const json& w = v[i];
    const std::string what = "wires[" + std::to_string(i) + "]";
    if (!w.is_object())
      throw std::runtime_error(what + " is {name, from, to, type? | od_mm + "
                                      "kg_per_m, gauge_mm2?, colour?, "
                                      "part_number?}");
    for (auto it = w.begin(); it != w.end(); ++it)
      if (std::find(keys.begin(), keys.end(), it.key()) == keys.end())
        throw std::runtime_error(what + ": unknown key '" + it.key() +
                                 "' (a wire takes " + KnownList(keys) + ")");
    for (const char* k : {"name", "from", "to"})
      if (!w.contains(k))
        throw std::runtime_error(what + " needs `" + k + "`");
    RouteWire x;
    if (!w.at("name").is_string())
      throw std::runtime_error(what + ": `name` is a string (its circuit)");
    x.name = w.at("name").get<std::string>();
    x.from = NodeRef(r, w.at("from"), what + " from");
    x.to = NodeRef(r, w.at("to"), what + " to");
    const auto num = [&](const char* k) -> std::optional<double> {
      if (!w.contains(k))
        return std::nullopt;
      if (!w.at(k).is_number() || !(w.at(k).get<double>() > 0.0))
        throw std::runtime_error(what + ": `" + std::string(k) +
                                 "` is a number above 0");
      return w.at(k).get<double>();
    };
    x.odMm = num("od_mm").value_or(0.0);
    x.gaugeMm2 = num("gauge_mm2");
    x.kgPerM = num("kg_per_m");
    for (const auto& [k, dst] :
         {std::pair<const char*, std::string*>{"type", &x.type},
          {"colour", &x.colour},
          {"part_number", &x.partNumber}})
      if (w.contains(k)) {
        if (!w.at(k).is_string())
          throw std::runtime_error(what + ": `" + std::string(k) +
                                   "` is a string");
        *dst = w.at(k).get<std::string>();
      }
    out.push_back(std::move(x));
  }
  return out;
}

// The section and the name, which add_route and set_route read alike.
void ReadRouteFields(const RpcParams& p, Route& r, bool whole) {
  if (p.contains("name"))
    r.name = p.at("name").get<std::string>();
  if (p.contains("segments"))
    r.segments = SegmentsArg(r, p.at("segments"));
  if (p.contains("wires"))
    r.wires = WiresArg(r, p.at("wires"));
  if (p.contains("sleeve"))
    r.sleeve = p.at("sleeve").get<std::string>();
  if (p.contains("fill"))
    r.fill = p.at("fill").get<double>();
  if (p.contains("slack_pct") && p.contains("fixed_length_mm"))
    throw std::runtime_error("a run is `slack_pct` longer than taut OR cut "
                             "to `fixed_length_mm`, not both");
  if (p.contains("slack_pct")) {
    r.slackPct = p.at("slack_pct").get<double>();
    r.fixedLengthMm.reset();
  }
  if (p.contains("fixed_length_mm")) {
    r.fixedLengthMm = p.at("fixed_length_mm").get<double>();
    r.slackPct.reset();
  }
  if (p.contains("max_unsupported_mm"))
    r.maxUnsupportedMm = p.at("max_unsupported_mm").get<double>();
  if (p.contains("clearance_mm"))
    r.clearanceMm = p.at("clearance_mm").get<double>();
  bool sectionGiven = p.contains("type");
  for (const char* k : kSectionKeys)
    sectionGiven = p.contains(k) || sectionGiven;
  if (!r.wires.empty() && !sectionGiven) {
    // a loom: its section is its wires'
    r.type.clear();
    r.section = {};
    return;
  }
  if (!sectionGiven && !whole)
    return;
  r.type = p.value("type", std::string{});
  r.section = {};
  RouteSectionSpec& c = r.section;
  c.odMm = p.value("od_mm", 0.0);
  c.wallMm = p.value("wall_mm", 0.0);
  if (p.contains("min_bend_radius_mm"))
    c.minBendRadiusMm = p.at("min_bend_radius_mm").get<double>();
  if (p.contains("min_bend_ratio"))
    c.minBendRatio = p.at("min_bend_ratio").get<double>();
  if (p.contains("former_radius_mm"))
    c.formerRadiusMm = p.at("former_radius_mm").get<double>();
  if (p.contains("kg_per_m"))
    c.kgPerM = p.at("kg_per_m").get<double>();
  c.material = p.value("material", std::string{});
  if (!r.type.empty()) {
    for (const char* k : kSectionKeys)
      if (p.contains(k))
        throw std::runtime_error(
            std::string("`type` names the catalogue entry the section comes "
                        "from, so `") +
            k + "` beside it would contradict it: give one or the other");
  } else {
    if (!c.material.empty() && !MaterialKnown(c.material))
      throw std::runtime_error("no material '" + c.material +
                               "' in the library (" +
                               CADMaterials::MaterialLibrary::SlugList() + ")");
    if (c.minBendRadiusMm.has_value() == c.minBendRatio.has_value())
      throw std::runtime_error(
          "a section stated in full gives ONE of `min_bend_radius_mm` (to "
          "the centreline) or `min_bend_ratio` (times the diameter): "
          "nothing assumes how tight a run may bend");
  }
}

const Route& RouteArg(const AssemblyDocument& a, const json& v) {
  const Route* r = nullptr;
  if (v.is_number_unsigned())
    r = a.FindRouteById(v.get<uint64_t>());
  else if (v.is_string())
    r = UniqueNamed(
        a.GetRoutes(), v.get<std::string>(), "route",
        [](const Route& x) -> const std::string& { return x.name; },
        [](const Route& x) { return x.id; });
  if (r == nullptr) {
    std::vector<std::string> have;
    for (const Route& x : a.GetRoutes())
      have.push_back(std::to_string(x.id) + " '" + x.name + "'");
    throw std::runtime_error(
        "no route " + v.dump() + " here; routes: " +
        (have.empty() ? std::string("none") : KnownList(have)));
  }
  return *r;
}

json CheckJson(const route::Check& c) {
  json j{{"name", c.name},
         {"status", c.status},
         {"value", c.value},
         {"limit", c.limit},
         {"note", c.note}};
  if (c.node != 0)
    j["node"] = c.node;
  if (c.where)
    j["at_mm"] = Vec(*c.where);
  if (c.sample >= 0)
    j["sample"] = c.sample;
  return j;
}

json RouteJson(ui::AppState& state, const AssemblyDocument& a, const Route& r) {
  json j{{"id", r.id},
         {"name", r.name},
         {"kind", route::KindName(r.kind)},
         {"part_id", r.partId},
         {"occurrence", r.occurrenceId}};
  const Configuration* cfg = a.ActiveConfig();
  j["configuration"] = cfg != nullptr ? cfg->name : std::string("base");
  std::string why;
  if (const auto s = route::ResolveSection(r, state.projectRouteTypes, &why)) {
    j["diameter_mm"] = s->odMm;
    j["wall_mm"] = s->wallMm;
    j["min_bend_radius_mm"] = s->minBendRadiusMm;
  } else {
    j["diameter_mm"] = r.section.odMm;
    j["wall_mm"] = r.section.wallMm;
    j["min_bend_radius_mm"] = r.section.minBendRadiusMm.value_or(0.0);
  }
  if (!r.type.empty()) {
    j["type"] = r.type;
  } else {
    json sec{{"od_mm", r.section.odMm}, {"wall_mm", r.section.wallMm}};
    if (r.section.minBendRadiusMm)
      sec["min_bend_radius_mm"] = *r.section.minBendRadiusMm;
    if (r.section.minBendRatio)
      sec["min_bend_ratio"] = *r.section.minBendRatio;
    if (r.section.formerRadiusMm)
      sec["former_radius_mm"] = *r.section.formerRadiusMm;
    if (r.section.kgPerM)
      sec["kg_per_m"] = *r.section.kgPerM;
    if (!r.section.material.empty())
      sec["material"] = r.section.material;
    j["section"] = std::move(sec);
  }
  json nodes = json::array();
  for (const RouteNode& n : r.nodes) {
    json nj{{"id", n.id},
            {"kind", n.kind == RouteNodeKind::Stop ? "stop" : "via"},
            {"occurrence", n.at.occurrenceId}};
    if (!n.name.empty())
      nj["name"] = n.name;
    if (!n.at.innerPath.empty())
      nj["inner_path"] = n.at.innerPath;
    if (n.kind == RouteNodeKind::Stop)
      nj["frame"] = n.at.anchor.frameId;
    else
      nj["point_mm"] = Vec(n.pointMm);
    if (n.radiusMm > 0.0)
      nj["radius_mm"] = n.radiusMm;
    if (r.solved)
      for (const route::SolvedNode& sn : r.solved->nodes)
        if (sn.id == n.id) {
          nj["at_mm"] = Vec(sn.at);
          if (sn.z)
            nj["z"] = Vec(*sn.z);
          if (sn.clip)
            nj["clip"] = true;
          if (sn.soft)
            nj["offset_mm"] = sn.offsetMm;
        }
    nodes.push_back(std::move(nj));
  }
  j["nodes"] = std::move(nodes);
  if (r.slackPct)
    j["slack_pct"] = *r.slackPct;
  if (r.fixedLengthMm)
    j["fixed_length_mm"] = *r.fixedLengthMm;
  if (r.maxUnsupportedMm)
    j["max_unsupported_mm"] = *r.maxUnsupportedMm;
  if (r.clearanceMm)
    j["clearance_mm"] = *r.clearanceMm;
  if (!r.sleeve.empty())
    j["sleeve"] = r.sleeve;
  if (r.fill)
    j["fill"] = *r.fill;
  if (!r.wires.empty()) {
    json wires = json::array();
    for (size_t i = 0; i < r.wires.size(); i++) {
      const RouteWire& w = r.wires[i];
      json wj{{"name", w.name}, {"from", w.from}, {"to", w.to}};
      if (!w.type.empty())
        wj["type"] = w.type;
      if (!w.colour.empty())
        wj["colour"] = w.colour;
      // its numbers and its cut, as solved (a type's when it names one)
      if (r.solved && i < r.solved->section.wires.size() &&
          i < r.solved->wireRuns.size()) {
        const route::ResolvedWire& rw = r.solved->section.wires[i];
        wj["od_mm"] = rw.odMm;
        if (rw.gaugeMm2)
          wj["gauge_mm2"] = *rw.gaugeMm2;
        wj["kg_per_m"] = rw.kgPerM;
        if (!rw.partNumber.empty())
          wj["part_number"] = rw.partNumber;
        wj["cut_length_mm"] = r.solved->wireRuns[i].cutLengthMm;
        wj["path"] = r.solved->wireRuns[i].path;
      } else {
        if (w.odMm > 0.0)
          wj["od_mm"] = w.odMm;
        if (w.gaugeMm2)
          wj["gauge_mm2"] = *w.gaugeMm2;
        if (w.kgPerM)
          wj["kg_per_m"] = *w.kgPerM;
        if (!w.partNumber.empty())
          wj["part_number"] = w.partNumber;
      }
      wires.push_back(std::move(wj));
    }
    j["wires"] = std::move(wires);
  }
  if (r.solved) {
    const route::Solved& s = *r.solved;
    j["length_mm"] = s.lengthMm;
    j["length_mode"] = s.lengthMode;
    if (s.reachMm > 0.0) {
      // a chain: the run taut, and the shortest keeping its radius
      j["taut_mm"] = s.tautMm;
      j["reach_mm"] = s.reachMm;
    }
    if (r.kind == RouteKind::Rigid)
      j["former_radius_mm"] = s.formerRadiusMm;
    j["min_radius_mm"] = s.minRadiusMm;
    json segs = json::array();
    for (const route::Solved::Segment& g : s.segments) {
      json sj{{"from", g.from},
              {"to", g.to},
              {"length_mm", g.lengthMm},
              {"min_radius_mm", g.minRadiusMm}};
      if (r.kind != RouteKind::Rigid) {
        sj["taut_mm"] = g.tautMm;
        sj["reach_mm"] = g.reachMm;
      }
      if (g.tightestAt)
        sj["tightest_at_mm"] = Vec(*g.tightestAt);
      sj["diameter_mm"] = g.diameterMm;
      sj["branch"] = g.branch;
      segs.push_back(std::move(sj));
    }
    j["segments"] = std::move(segs);
    // a tree's branches (a chain is one): each its diameter and bend
    if (s.branches.size() > 1 || s.section.Loom()) {
      json brs = json::array();
      double mass = 0.0;
      bool massKnown = true;
      for (const route::Solved::Branch& b : s.branches) {
        json bj{{"nodes", b.nodes},
                {"length_mm", b.lengthMm},
                {"diameter_mm", b.diameterMm},
                {"min_bend_radius_mm", b.minBendRadiusMm},
                {"min_radius_mm", b.minRadiusMm}};
        if (b.massG) {
          bj["mass_g"] = *b.massG;
          mass += *b.massG;
        } else {
          massKnown = false;
        }
        json names = json::array();
        for (const size_t w : b.wires)
          names.push_back(s.section.wires[w].name);
        if (!names.empty())
          bj["wires"] = std::move(names);
        brs.push_back(std::move(bj));
      }
      j["branches"] = std::move(brs);
      if (massKnown)
        j["mass_g"] = mass;
    }
    json bends = json::array();
    for (const route::Solved::Bend& b : s.bends)
      bends.push_back({{"angle_deg", b.angleDeg},
                       {"straight_before_mm", b.straightBeforeMm},
                       {"roll_deg", b.rollDeg}});
    j["bends"] = std::move(bends);
    json checks = json::array();
    for (const route::Check& c : s.checks)
      checks.push_back(CheckJson(c));
    j["checks"] = std::move(checks);
    // where the solve steered the run off a body to keep its clearance
    if (!s.steered.empty()) {
      json st = json::array();
      for (const route::Solved::Steered& p : s.steered) {
        json e = {{"at_mm", Vec(p.at)}, {"from_mm", Vec(p.from)}};
        // a point steered off a body names it; one that opened a bend
        // tighter than the section allows says so
        if (p.body.empty())
          e["for"] = "bend_radius";
        else
          e["body"] = p.body;
        st.push_back(std::move(e));
      }
      j["steered"] = std::move(st);
    }
  }
  if (!r.error.empty())
    j["error"] = r.error;
  return j;
}

json TypeRow(const route::RouteType& t) {
  json j = route::TypeToJson(t);
  j["built_in"] = t.builtIn;
  j["verified"] = t.verified;
  return j;
}

} // namespace

json FailingRoutesJson(const ui::AppState& state) {
  json out = json::array();
  if (!state.assembly)
    return out;
  for (const Route& r : state.assembly->GetRoutes()) {
    if (!r.solved || !r.error.empty())
      continue;
    json rows = json::array();
    for (const route::Check& c : r.solved->checks)
      if (c.status == "fail")
        rows.push_back(CheckJson(c));
    if (!rows.empty())
      out.push_back({{"id", r.id}, {"name", r.name}, {"checks", rows}});
  }
  return out;
}

json ErroredRoutesJson(const ui::AppState& state) {
  if (!state.assembly || state.assembly->GetRoutes().empty())
    return nullptr;
  json out = json::array();
  for (const Route& r : state.assembly->GetRoutes())
    if (!r.error.empty())
      out.push_back({{"id", r.id}, {"name", r.name}, {"error", r.error}});
  return out;
}

std::string RoutePartEditRefusal(const ui::AppState& state, const Document* doc,
                                 uint64_t stampBefore) {
  if (doc == nullptr || !doc->RouteOwnerOf().IsSet() ||
      doc->SaveStamp() == stampBefore)
    return {};
  // The route's own write leaves the stamp it recorded.
  for (const ui::PartSlot& slot : state.parts)
    if (slot.id == doc->RouteOwnerOf().assembly) {
      const AssemblyDocument* a =
          slot.assembly ? slot.assembly.get() : state.assembly.get();
      if (a != nullptr)
        if (const Route* r = a->FindRouteById(doc->RouteOwnerOf().route);
            r != nullptr && r->writtenStamp == doc->SaveStamp())
          return {};
    }
  return "this part is the output of " + ui::RouteOwnerLabel(state, *doc) +
         ": its run is written by the route, so an edit here would be lost "
         "at its next solve. Change the route (set_route) on its assembly's "
         "tab instead";
}

void AttachBrokenRoutes(ui::AppState& state, const Document& part, json& out) {
  const std::vector<ui::BrokenRoute> broken = ui::RoutesBrokenBy(state, part);
  if (broken.empty())
    return;
  if (!out.contains("regen") || !out["regen"].is_object())
    out["regen"] = {
        {"ok", true}, {"failed", json::array()}, {"warnings", json::array()}};
  json& rows = out["regen"]["assemblies"];
  if (!rows.is_array())
    rows = json::array();
  for (const ui::BrokenRoute& b : broken) {
    json* row = nullptr;
    for (json& x : rows)
      if (x.value("assembly", std::string{}) == b.assembly)
        row = &x;
    if (row == nullptr) {
      rows.push_back({{"assembly", b.assembly}, {"failed", json::array()}});
      row = &rows.back();
    }
    (*row)["failed"].push_back({{"owner", "route '" + b.name + "'"},
                                {"id", b.route},
                                {"error", b.error}});
  }
  out["regen"]["ok"] = false;
}

json RouteReportJson(ui::AppState& state, const json& params) {
  const RpcParams p(params);
  {
    AssemblyDocument& a = ActiveAssembly(state);
    std::vector<const Route*> which;
    if (p.contains("route"))
      which.push_back(&RouteArg(a, p.at("route")));
    else
      for (const Route& r : a.GetRoutes())
        which.push_back(&r);
    const bool centreline = p.value("centreline", false);
    // the bodies a clearance is measured against: all, or under these
    std::vector<std::vector<uint64_t>> to;
    if (p.contains("clearance_to"))
      for (const json& ref : p.at("clearance_to")) {
        const std::string text =
            ref.is_string() ? ref.get<std::string>() : ref.dump();
        const auto hit =
            assembly::ResolvePath(a, text, ui::PartResolverFor(state),
                                  ui::AssemblyResolverFor(state));
        if (!hit)
          throw std::runtime_error("route_report: clearance_to " + ref.dump() +
                                   ": " + hit.error());
        std::vector<uint64_t> ids;
        std::string part;
        for (const char c : hit->path + "/") {
          if (c == '/') {
            if (!part.empty())
              ids.push_back(std::stoull(part));
            part.clear();
          } else {
            part += c;
          }
        }
        to.push_back(std::move(ids));
      }
    // Over a motion study: its stored run, current and every sample solved.
    const MotionStudy* study = nullptr;
    const motion::Result* run = nullptr;
    if (p.contains("study")) {
      const uint64_t sid = p.at("study").get<uint64_t>();
      study = a.FindMotionStudyById(sid);
      if (study == nullptr)
        throw std::runtime_error("route_report: no motion study " +
                                 std::to_string(sid) +
                                 " in this assembly (list_motion_studies)");
      run = ui::MotionResultFor(state, sid);
      if (run == nullptr || ui::MotionResultStale(state, sid))
        throw std::runtime_error(
            "route_report answers from a stored run, and study '" +
            study->name + "' has " +
            (run ? "a stale one (" + ui::MotionStaleWhy(state, sid) + ")"
                 : std::string("none")) +
            ": run_motion_study first");
      size_t unsolved = 0;
      for (const motion::Sample& smp : run->samples)
        unsolved += smp.solved ? 0 : 1;
      if (unsolved > 0)
        throw std::runtime_error(
            "route_report: " + std::to_string(unsolved) + " of " +
            std::to_string(run->samples.size()) + " samples of study '" +
            study->name + "' did not solve, so the routes there are unknown");
    }
    const bool turns = study && study->driverDof == MateDof::Rotation;
    const auto driverKey = [&](json& j, double v) {
      if (turns)
        j["driver_deg"] = angles::ToDegrees(v);
      else
        j["driver_mm"] = v;
    };
    std::vector<route::RouteMotion> motions;
    if (run != nullptr) {
      route::MotionIn in;
      in.asmDoc = &a;
      in.parts = ui::PartResolverFor(state);
      in.assemblies = ui::AssemblyResolverFor(state);
      in.run = run;
      in.projectTypes = state.projectRouteTypes;
      in.routes = which;
      in.clearanceTo = to;
      motions = route::OverMotion(in);
    }
    std::optional<route::Neighbours> around;
    json rows = json::array();
    bool all = true;
    for (size_t k = 0; k < which.size(); k++) {
      const Route* r = which[k];
      json full = RouteJson(state, a, *r);
      json row{{"id", r->id},
               {"name", r->name},
               {"kind", full["kind"]},
               {"configuration", full["configuration"]}};
      for (const char* key :
           {"length_mm", "length_mode", "taut_mm", "reach_mm", "segments",
            "error", "wires", "branches", "mass_g", "clearance_mm"})
        if (full.contains(key))
          row[key] = full[key];
      bool pass = r->error.empty() && r->solved != nullptr;
      json checks = json::array();
      if (run == nullptr) {
        if (r->solved)
          for (const route::Check& c : r->solved->checks) {
            if (c.name == "clearance")
              continue; // measured below, against `clearance_to`'s bodies
            pass = pass && c.status != "fail";
            checks.push_back(CheckJson(c));
          }
        // the clearance it declares, where its parts stand now: the solve's
        // own measure (route::Field::Worst), narrowed to `clearance_to`'s
        // bodies when it names some
        if (r->solved && r->clearanceMm) {
          if (!around)
            around.emplace(a, ui::PartResolverFor(state),
                           ui::AssemblyResolverFor(state), to);
          std::string why;
          const auto sec =
              route::ResolveSection(*r, state.projectRouteTypes, &why);
          if (sec) {
            const route::Resolution res =
                route::Resolve(a, *r, *sec, ui::PartResolverFor(state),
                               ui::AssemblyResolverFor(state));
            std::vector<route::Neighbours::Gap> nearest;
            const double horizon = *r->clearanceMm + route::kClearanceHorizonMm;
            const route::Neighbours::Gap g =
                around->Clearance(*r, *r->solved, res, horizon, &nearest);
            const route::Check c =
                route::ClearanceCheck(*r, g, *r->clearanceMm, horizon);
            pass = pass && c.status != "fail";
            checks.push_back(CheckJson(c));
            json nj = json::array();
            for (const route::Neighbours::Gap& x : nearest)
              nj.push_back({{"body", x.body},
                            {"gap_mm", x.gapMm},
                            {"at_mm", Vec(x.at)},
                            {"inside", x.inside}});
            row["nearest"] = std::move(nj);
          }
        }
      } else {
        const route::RouteMotion& mo = motions[k];
        row["study"] = study->id;
        if (!mo.error.empty()) {
          pass = false;
          row["error"] = mo.error;
        } else {
          row["held"] = mo.held;
          row["held_length_mm"] = mo.heldLengthMm;
          row["moves"] = mo.moves;
          for (const route::Check& c : mo.checks) {
            pass = pass && c.status != "fail";
            json cj = CheckJson(c);
            if (c.sample >= 0 &&
                static_cast<size_t>(c.sample) < run->samples.size()) {
              cj["t"] = run->samples[c.sample].t;
              driverKey(cj, run->samples[c.sample].value);
            }
            checks.push_back(std::move(cj));
          }
          json poses = json::array();
          for (const route::PoseRow& pr : mo.poses) {
            json pj{{"sample", pr.index}, {"t", pr.t}, {"built", pr.built}};
            driverKey(pj, pr.driver);
            if (!pr.error.empty())
              pj["error"] = pr.error;
            if (pr.built) {
              pj["length_mm"] = pr.lengthMm;
              pj["min_radius_mm"] = pr.minRadiusMm;
            }
            if (pr.reachMm > 0.0) {
              pj["taut_mm"] = pr.tautMm;
              pj["reach_mm"] = pr.reachMm;
            }
            if (pr.clearanceMm) {
              pj["clearance_mm"] = *pr.clearanceMm;
              pj["nearest"] = pr.nearest;
            }
            if (pr.steered > 0)
              pj["steered"] = pr.steered;
            poses.push_back(std::move(pj));
          }
          row["poses"] = std::move(poses);
        }
      }
      if (centreline && r->solved) {
        json cl = json::array();
        for (const route::Solved::Branch& b : r->solved->branches) {
          json pts = json::array();
          for (const glm::dvec3& q : b.samples)
            pts.push_back(Vec(q));
          cl.push_back({{"nodes", b.nodes}, {"points_mm", std::move(pts)}});
        }
        row["centreline"] = std::move(cl);
      }
      row["pass"] = pass;
      row["checks"] = std::move(checks);
      all = all && pass;
      rows.push_back(std::move(row));
    }
    json out{{"routes", rows}, {"pass", all}};
    if (study)
      out["study"] = {{"id", study->id},
                      {"name", study->name},
                      {"samples", run->samples.size()}};
    out["errored_routes"] = ErroredRoutesJson(state);
    if (out["errored_routes"].is_null())
      out["errored_routes"] = json::array();
    return out;
  }
}

std::optional<json> HandleRoutingRpc(ui::AppState& state, const std::string& m,
                                     const RpcParams& p) {
  if (m == "list_route_types") {
    std::optional<std::string> kind;
    if (p.contains("kind")) {
      route::RouteType probe;
      kind = p.at("kind").get<std::string>();
      if (!route::SetTypeKind(probe, *kind))
        throw std::runtime_error("kind is one of " + route::TypeKindNames());
    }
    std::optional<double> bore;
    if (p.contains("fits_bore_mm"))
      bore = p.at("fits_bore_mm").get<double>();
    json rows = json::array();
    for (const std::vector<route::RouteType>* list :
         {&route::BuiltInTypes(),
          const_cast<const std::vector<route::RouteType>*>(
              &state.projectRouteTypes)})
      for (const route::RouteType& t : *list) {
        if (kind && route::TypeKindName(t) != *kind)
          continue;
        if (bore && t.odMm > *bore + 1e-9)
          continue;
        rows.push_back(TypeRow(t));
      }
    return json{{"types", rows}};
  }
  if (m == "add_route_type") {
    route::RouteType t;
    t.name = p.at("name").get<std::string>();
    if (!route::SetTypeKind(t, p.at("kind").get<std::string>()))
      throw std::runtime_error("kind is one of " + route::TypeKindNames());
    t.odMm = p.at("od_mm").get<double>();
    if (p.contains("gauge_mm2"))
      t.gaugeMm2 = p.at("gauge_mm2").get<double>();
    t.wallMm = p.value("wall_mm", 0.0);
    if (p.contains("min_bend_radius_mm"))
      t.minBendRadiusMm = p.at("min_bend_radius_mm").get<double>();
    if (p.contains("min_bend_ratio"))
      t.minBendRatio = p.at("min_bend_ratio").get<double>();
    if (p.contains("kg_per_m"))
      t.kgPerM = p.at("kg_per_m").get<double>();
    if (p.contains("former_radius_mm"))
      t.formerRadiusMm = p.at("former_radius_mm").get<double>();
    t.material = p.value("material", std::string{});
    t.colour = p.value("colour", std::string{});
    t.source = p.value("source", std::string{});
    t.verified = p.value("verified", false);
    const bool replace = p.value("replace", false);
    if (!t.colour.empty() &&
        (t.colour.size() != 7 || t.colour[0] != '#' ||
         t.colour.find_first_not_of("0123456789abcdefABCDEF", 1) !=
             std::string::npos))
      throw std::runtime_error("colour is #rrggbb, got '" + t.colour + "'");
    if (std::string why = route::TypeRefusal(t, &MaterialKnown); !why.empty())
      throw std::runtime_error(why);
    for (const route::RouteType& b : route::BuiltInTypes())
      if (b.name == t.name)
        throw std::runtime_error("'" + t.name +
                                 "' is a built-in route type; the project's "
                                 "own takes another name");
    auto it = std::find_if(
        state.projectRouteTypes.begin(), state.projectRouteTypes.end(),
        [&](const route::RouteType& x) { return x.name == t.name; });
    if (it != state.projectRouteTypes.end() && !replace)
      throw std::runtime_error("the project has a route type '" + t.name +
                               "': pass replace: true to replace it");
    ui::PushProjectVarUndoWithFeatures(state, {});
    if (it != state.projectRouteTypes.end())
      *it = t;
    else
      state.projectRouteTypes.push_back(t);
    state.projectMetaDirty = true;
    // A route on it is solved again with its new numbers.
    if (state.assembly)
      for (Route& r : state.assembly->GetRoutes())
        if (r.type == t.name || r.sleeve == t.name ||
            std::any_of(r.wires.begin(), r.wires.end(),
                        [&](const RouteWire& w) { return w.type == t.name; }))
          r.solvedKey = 0;
    if (state.assembly && !state.assembly->GetRoutes().empty())
      (void)ui::SyncRoutes(
          state, *state.assembly,
          state.parts[static_cast<size_t>(state.activePart)].id);
    return json{{"name", t.name},
                {"types", route::BuiltInTypes().size() +
                              state.projectRouteTypes.size()}};
  }
  if (m == "list_routes") {
    AssemblyDocument& a = ActiveAssembly(state);
    json rows = json::array();
    for (const Route& r : a.GetRoutes())
      rows.push_back(RouteJson(state, a, r));
    json out{{"routes", rows}};
    out["errored_routes"] = ErroredRoutesJson(state);
    if (out["errored_routes"].is_null())
      out["errored_routes"] = json::array();
    return out;
  }
  if (m == "add_route") {
    AssemblyDocument& a = ActiveAssembly(state);
    Route r;
    r.kind = KindArg(p.at("kind"));
    r.nodes = NodesArg(state, a, p.at("nodes"));
    ReadRouteFields(p, r, true);
    std::string why;
    const uint64_t id = ui::AddRoute(state, std::move(r), &why);
    if (id == 0)
      throw std::runtime_error("add_route: " + why);
    json out =
        RouteJson(state, *state.assembly, *state.assembly->FindRouteById(id));
    out["errored_routes"] = ErroredRoutesJson(state);
    return out;
  }
  if (m == "set_route") {
    AssemblyDocument& a = ActiveAssembly(state);
    Route r = RouteArg(a, p.at("route"));
    const uint64_t id = r.id;
    if (p.contains("kind"))
      r.kind = KindArg(p.at("kind"));
    if (p.contains("nodes")) {
      r.nodes = NodesArg(state, a, p.at("nodes"));
      r.segments.clear(); // a chain again, unless `segments` says otherwise
    }
    ReadRouteFields(p, r, false);
    std::string why;
    if (!ui::SetRoute(state, id, std::move(r), &why))
      throw std::runtime_error("set_route: " + why);
    json out =
        RouteJson(state, *state.assembly, *state.assembly->FindRouteById(id));
    out["errored_routes"] = ErroredRoutesJson(state);
    return out;
  }
  if (m == "set_route_wires") {
    AssemblyDocument& a = ActiveAssembly(state);
    Route r = RouteArg(a, p.at("route"));
    const uint64_t id = r.id;
    if (r.kind != RouteKind::Cable)
      throw std::runtime_error(std::string("set_route_wires: route '") +
                               r.name + "' is a " + route::KindName(r.kind) +
                               ": only a cable carries wires");
    r.wires = WiresArg(r, p.at("wires"));
    if (r.wires.empty())
      throw std::runtime_error(
          "set_route_wires: give the wires; to take them away, set_route "
          "{wires: [], type: ...} gives the cable a section of its own");
    if (p.contains("sleeve"))
      r.sleeve = p.at("sleeve").get<std::string>();
    if (p.contains("fill"))
      r.fill = p.at("fill").get<double>();
    r.type.clear(); // a loom's section is its wires'
    r.section = {};
    std::string why;
    if (!ui::SetRoute(state, id, std::move(r), &why))
      throw std::runtime_error("set_route_wires: " + why);
    json out =
        RouteJson(state, *state.assembly, *state.assembly->FindRouteById(id));
    out["errored_routes"] = ErroredRoutesJson(state);
    return out;
  }
  if (m == "export_route_cut_list") {
    AssemblyDocument& a = ActiveAssembly(state);
    const Route& r = RouteArg(a, p.at("route"));
    const std::string path = p.at("path").get<std::string>();
    if (r.wires.empty())
      throw std::runtime_error("export_route_cut_list: route '" + r.name +
                               "' has no wires (set_route_wires)");
    if (!r.solved ||
        r.solved->wireRuns.size() != r.solved->section.wires.size())
      throw std::runtime_error(
          "export_route_cut_list: route '" + r.name + "' has no solved run" +
          (r.error.empty() ? std::string() : ": " + r.error));
    const auto field = [](const std::string& x) {
      if (x.find_first_of(",\"\n") == std::string::npos)
        return x;
      std::string q = "\"";
      for (const char c : x)
        q += c == '"' ? std::string("\"\"") : std::string(1, c);
      return q + "\"";
    };
    const auto label = [&](uint64_t id) {
      const RouteNode* n = r.FindNode(id);
      return n != nullptr && !n->name.empty() ? n->name : std::to_string(id);
    };
    std::string csv = "wire,from,to,type,gauge_mm2,od_mm,colour,part_number,"
                      "cut_length_mm\n";
    const route::Solved& s = *r.solved;
    for (size_t i = 0; i < s.section.wires.size(); i++) {
      const route::ResolvedWire& w = s.section.wires[i];
      csv += field(w.name) + "," + field(label(w.from)) + "," +
             field(label(w.to)) + "," + field(w.type) + "," +
             (w.gaugeMm2 ? Fmt(*w.gaugeMm2) : std::string()) + "," +
             Fmt(w.odMm) + "," + field(w.colour) + "," + field(w.partNumber) +
             "," + Fmt(s.wireRuns[i].cutLengthMm) + "\n";
    }
    std::ofstream file(path, std::ios::binary);
    if (!file)
      throw std::runtime_error("export_route_cut_list: cannot write '" + path +
                               "'");
    file << csv;
    if (!file)
      throw std::runtime_error("export_route_cut_list: failed while writing '" +
                               path + "'");
    return json{{"path", path},
                {"rows", static_cast<int>(s.section.wires.size())}};
  }
  if (m == "insert_route_node") {
    AssemblyDocument& a = ActiveAssembly(state);
    const Route& r = RouteArg(a, p.at("route"));
    const uint64_t id = r.id;
    RouteNode node = ParseNode(state, a, p.at("node"), 0);
    std::optional<uint64_t> after;
    if (p.contains("after"))
      after = p.at("after").get<uint64_t>();
    std::string why;
    const uint64_t nid =
        ui::InsertRouteNode(state, id, std::move(node), after, &why);
    if (nid == 0)
      throw std::runtime_error("insert_route_node: " + why);
    json out =
        RouteJson(state, *state.assembly, *state.assembly->FindRouteById(id));
    out["node"] = nid;
    out["errored_routes"] = ErroredRoutesJson(state);
    return out;
  }
  if (m == "route_report") {
    // rpc-params: route, study, centreline, clearance_to
    for (const char* k : {"route", "study", "centreline", "clearance_to"})
      (void)p.contains(k); // read by RouteReportJson, from the same params
    return RouteReportJson(state, p.raw_view());
  }
  if (m == "remove_route") {
    AssemblyDocument& a = ActiveAssembly(state);
    const uint64_t id = RouteArg(a, p.at("route")).id;
    std::string why;
    if (!ui::RemoveRoute(state, id, &why))
      throw std::runtime_error("remove_route: " + why);
    return json{{"removed", id}};
  }
  return std::nullopt;
}

} // namespace remote
