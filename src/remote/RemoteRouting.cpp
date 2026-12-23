// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RemoteRouting.h"
#include "remote/results/RoutingResults.h"

#include "cad/CADKernel.h"
#include "cad/CADMaterials.h"
#include "core/Angles.h"
#include "core/DatumFrame.h"
#include "core/Document.h"
#include "core/MeshCollide.h"
#include "core/MotionStudy.h"
#include "core/Opening.h"
#include "core/Parallel.h"
#include "core/Route.h"
#include "core/RouteMotion.h"
#include "core/RoutePropose.h"
#include "core/RouteSites.h"
#include "core/RouteSolve.h"
#include "core/features/FrameFeature.h"
#include "core/features/OpeningFeature.h"
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/BackgroundJobs.h"
#include "ui/DocumentSlots.h" // PartIdByName
#include "ui/HoseClampActions.h"
#include "ui/MotionActions.h"
#include "ui/OpeningActions.h"
#include "ui/RouteActions.h"
#include "ui/RouteClips.h"
#include "ui/RouteProblems.h"
#include "ui/VariableActions.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <fstream>
#include <functional>
#include <map>
#include <set>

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
     "the run, each {stop: {occurrence: id|name, frame: id|name|{instance, "
     "name} (one a Template instance publishes), "
     "inner_path?, swivel_deg?, about?}} -- a Frame of that part, the run "
     "passing through its origin along its Z (with `swivel_deg`, free to "
     "turn within that half-angle cone in degrees about Z, or within "
     "[-swivel_deg, swivel_deg] up to 180 degrees about frame axis `about` "
     "('x' or 'y'), answering `z` as turned and `turned_deg`): a port at "
     "an end, a clip in the middle (checked "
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
     "#clearance) -- and of the routes solved before it (those that do not "
     "steer, then higher `priority`, then lower id), the pair keeping the "
     "larger clearance, its `route_clearance` check naming the route; "
     "`bundled_with` [routes] names those it may touch where their stops "
     "stand together (one bore shared bundles unnamed), over the stop and "
     "the lead it needs to bend clear; elsewhere the pair is measured. "
     "`segments` [[a, b], ...] (node ids, 1 = the first of `nodes`, or "
     "names) makes a hose or cable a TREE: a breakout is a via point with "
     "three or more segments, its first two its trunk "
     "(docs/assemblies/routing.md#branching); without, the nodes in order "
     "are a chain. A cable may carry `wires` [{name, from, to, type? (a "
     "wire type) | od_mm + kg_per_m (+ gauge_mm2?), colour?, "
     "part_number?}] from end to end (from/to: end nodes, id or name), "
     "with `sleeve` (a sleeve type) and `fill?` (0.75): then its section is "
     "their bundle and no type or od_mm is given "
     "(docs/assemblies/routing.md#wires-and-bundles). `spans` [{from, to, "
     "slack_pct? | length_mm?}] states per-span lengths between consecutive "
     "stops on one branch (each solved alone at its length; the route's "
     "slack_pct or remaining fixed_length_mm is shared among the rest). "
     "`mirror_of` {route, plane: \"XY\"|\"XZ\"|\"YZ\"|{origin_mm, "
     "normal}} in place of everything else is the route's OTHER HAND: its "
     "nodes reflected, each stop on the Frame standing at its reflection "
     "(refused naming the stop where none is), re-derived from the source "
     "on every solve (docs/assemblies/routing.md#a-routes-other-hand). "
     "Not in a batch: it makes a tab.",
     "kind?:@route_kinds, nodes?:object[], name?:string, "
     "mirror_of?:object, "
     "type?:string, od_mm?:number>0, wall_mm?:number>=0, "
     "min_bend_radius_mm?:number>0, min_bend_ratio?:number>0, "
     "former_radius_mm?:number>0, kg_per_m?:number>0, material?:string, "
     "slack_pct?:number>=0, fixed_length_mm?:number>0, "
     "max_unsupported_mm?:number>0, clearance_mm?:number>=0, "
     "priority?:int, bundled_with?:any[], "
     "segments?:any[], spans?:object[], wires?:object[], "
     "sleeve?:string, fill?:number>0",
     NotInBatch, Returns<RouteAnswer>()},
    {"set_route",
     "Change route `route` (id or name): any of add_route's fields. "
     "`nodes` replaces the whole list; `type`, or any section number, "
     "replaces the whole section (a section stated in full, as add_route "
     "takes it). Refused, changing nothing, when the route would not "
     "build. `slack_pct` or `fixed_length_mm` replaces the length mode "
     "(slack_pct 0: taut). `nodes` without `segments` makes it a chain "
     "again; `segments` replaces the tree; `spans` replaces per-span "
     "lengths (`spans: []` clears); a node of `nodes` still at its place "
     "keeps its id (in this call number them 1, 2, ... as listed) and with "
     "it the stated spans, one that no longer fits refused; "
     "`wires`, `sleeve`, `fill` as "
     "set_route_wires. `clearance_mm` is kept by the solve, as add_route "
     "says. Returns the route, as add_route does.",
     "route:int|string, kind?:@route_kinds, nodes?:object[], "
     "name?:string, type?:string, od_mm?:number>0, wall_mm?:number>=0, "
     "min_bend_radius_mm?:number>0, min_bend_ratio?:number>0, "
     "former_radius_mm?:number>0, kg_per_m?:number>0, material?:string, "
     "slack_pct?:number>=0, fixed_length_mm?:number>0, "
     "max_unsupported_mm?:number>0, clearance_mm?:number>=0, "
     "priority?:int, bundled_with?:any[], "
     "segments?:any[], spans?:object[], wires?:object[], "
     "sleeve?:string, fill?:number>0",
     NoFlags, Returns<RouteAnswer>()},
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
     NoFlags, Returns<RouteAnswer>()},
    {"export_route_cut_list",
     "Write route `route`'s wire cut list to a CSV `path`: one row per wire "
     "(wire,from,to,type,gauge_mm2,od_mm,colour,part_number,cut_length_mm), "
     "the cut length its path through the tree plus each end frame's "
     "internal_mm, as route_report gives it -- the cut list beside the BOM, "
     "as export_cut_list is a tube frame's.",
     "route:int|string, path:string", NotInBatch, Returns<RouteCutList>()},
    {"export_route_problem",
     "Write what the solve of `routes` (ids or names) of the active assembly "
     "reads to a folder `path` (docs/assemblies/routing.md"
     "#a-problem-as-a-file): the routes with their sections and stops as "
     "resolved, the bodies their solves read as triangles, and the other "
     "routes' runs near -- a run can then be solved, timed or studied "
     "without the project (solve_route_problem). `margin_mm` takes in every "
     "body within that of the routes' nodes too. The folder is made; one "
     "that holds anything but a routing problem is refused. Answers each "
     "route's run as the assembly has it, its `digest` the one "
     "solve_route_problem gives a run the same to the last bit.",
     "routes:any[], path:string, margin_mm?:number>=0", NotInBatch,
     Returns<RouteProblemExport>()},
    {"solve_route_problem",
     "Solve the routes of the folder `path` export_route_problem wrote, "
     "from the folder alone: no project is read or changed. Answers each "
     "route's length, tightest radius, checks and `digest` (equal to the "
     "exported run's when it is the same to the last bit), and `solve_ms`, "
     "the solve's time without the file's read.",
     "path:string", Deferrable | ReadOnly, Returns<RouteProblemSolved>()},
    {"propose_route",
     "Via points that lead `routes` (hoses and cables that state a "
     "clearance_mm; ids or names) of the active assembly clear of what is in "
     "their way (docs/assemblies/routing.md#a-proposed-path). Changes "
     "nothing: a route's `nodes`, passed to set_route, is the edit that "
     "accepts it (several: set_route calls in one batch). Each route's stops "
     "stand and its vias are left out; the space between is searched, the "
     "path cut to as few vias as do, and each try solved as set_route would, "
     "so `run` is what accepting gives: `clear`, length_mm, min_radius_mm, "
     "checks, and `tight` where it falls short. `without_vias` is the same "
     "through the stops alone. `status`: clear; tight (the best found, not "
     "clear); no_path (the way between two stops is closed: `blocked` "
     "[{from, to, body, at_mm, gap_mm, need_mm}]). Routes asked together "
     "keep clear of one another. `crowds` names routes solved after it that "
     "it comes nearer than they keep: they yield when it is accepted. "
     "`max_vias` between two stops (unset: 6). Judged where the parts stand, "
     "not over a motion. Stops at a bound of work, and after `budget_s` "
     "(unset: 300), with the best it has and `stopped` saying which. A hard "
     "line, a branched route and a mirrored one are refused.",
     "routes:any[], max_vias?:int>0, budget_s?:number>0", Deferrable | ReadOnly,
     Returns<RouteProposals>()},
    {"insert_route_node",
     "Insert a node into route `route` (id or name): `node` in add_route's "
     "node form ({stop: ...} or {via: ...}, name?), after the node whose id "
     "is `after`, or -- without it -- where it falls along the solved run "
     "(the nearest point of the centreline, by arc length; the ends stay "
     "the ends): a clip dropped on a hose. On a tree the node goes where it "
     "falls on the nearest branch, its segment split, and `after` is "
     "refused. A stop inside a stated span is refused naming the span "
     "(set_route its `spans` with the stop). Refused, changing nothing, when "
     "the route would not build. Returns the route with `node`, the new "
     "node's id.",
     "route:int|string, node:object, after?:int", NoFlags,
     Returns<RouteNodeInserted>()},
    {"route_report",
     "The checks of the active assembly's routes, or of `route` (id or "
     "name), where their parts stand now: per route `pass` (every check "
     "passes or is unchecked, and it builds), its checks {name, status "
     "pass|fail|unchecked, value, limit, node?, at_mm?, sample?, note} -- "
     "bend_radius, fit, clip_off_straight (rigid), clamp (a hose end's, "
     "unchecked with none), clip_spacing (with "
     "max_unsupported_mm), does_not_reach (with fixed_length_mm), "
     "clearance (with clearance_mm: the tube's surface to every other "
     "body's mesh, less its deflection (none to a plane, which meshes "
     "exactly), not within a stop's stub of it -- "
     "the measure the solve keeps it clear by; `nearest` names the closest "
     "bodies), route_clearance (with a clearance on it or the other: the "
     "tightest pair with another route, named, measured from the later "
     "one's side; `least_route_gap` {routes, names, gap_mm, at_mm, "
     "limit_mm?, status} is the assembly's nearest pair) -- its length_mm, "
     "length_mode, "
     "taut_mm and reach_mm, and segments {from, to, length_mm, taut_mm, "
     "reach_mm, min_radius_mm, tightest_at_mm?, diameter_mm, branch, span?}, "
     "`configuration`, `error` (docs/assemblies/routing.md#checks); a "
     "tree's bend_radius is one row per branch, and a loom answers its "
     "`wires` and `branches`. `clearance_to` [occurrence paths or ids] "
     "narrows the bodies a clearance is measured against in this report "
     "(the run is the document's: it is not steered again). `centreline: "
     "true` adds each branch's sampled centreline {nodes, points_mm}. "
     "`directions: true` adds per stop ending a span under its bend "
     "radius or folded {node, direction, angle_deg, radius_mm?, sample?}: "
     "the direction within 90 degrees of where it points (as turned, with "
     "swivel_deg) that raises the tightest radius of its spans most, each "
     "turn built as the solve builds it (radius_mm absent: straight); with "
     "`study`, at each sample whose bend_radius or builds row fails, the "
     "route held as the motion holds it. A stop no turn helps has no row, "
     "and `directions_note` says why there is none (a hard line, nothing "
     "fails, or no turn helps). "
     "`study` (a motion study id, its run stored and current) checks "
     "them OVER THE MOTION instead (docs/assemblies/routing.md"
     "#over-a-motion): at every sample the assembly is posed as the run "
     "left it and each route built at the length it was cut to (`held`: "
     "fixed, or as cut now; a tree takes its slack again), and each check "
     "is its worst sample's {sample, t, driver_deg|driver_mm} -- with "
     "does_not_reach and length_change (per stated span when `spans` are "
     "set), `builds` (a sample "
     "where it does not build, or where a run kept clear passes a body on "
     "the other side than at the sample before) and, on a rigid line, "
     "`moves` (its nodes moving relative to each other). A route with "
     "clearance_mm is steered at every sample as its solve would steer it "
     "there, starting from the sample before's steering points. `poses` "
     "per sample {sample, t, driver, built, length_mm, min_radius_mm, "
     "taut_mm, reach_mm, clearance_mm?, nearest?, route_gap_mm?, "
     "nearest_route?, steered?, error?}, "
     "`moves` and `held_length_mm`. `studies` [ids] instead of `study`: "
     "each check is its worst over all of them. With either, every row "
     "with a `sample` names its `study`.",
     "route?:int|string, study?:int, studies?:int[], centreline?:bool, "
     "clearance_to?:any[], directions?:bool",
     Deferrable | ReadOnly | BuildAware, Returns<RouteReport>()},
    {"route_clip_sites",
     "Where clips can hold a route. Route `route` (id or name) of the "
     "active assembly (docs/assemblies/routing.md#clip-sites); reads only. The "
     "supports wanted are the fewest that leave no stretch between holds "
     "(stops; a breakout of a tree counts half the spacing either side) "
     "longer than `spacing_mm` (unset: the route's max_unsupported_mm; "
     "neither is refused), each with its window along the centreline. In "
     "each window the run is walked at half the clip's width, and every "
     "body under `on` [occurrence paths or ids] is asked for its nearest "
     "point: a place is a candidate when it is outside every stop's stub "
     "(and half the clip), the run turns there no more than the clip's "
     "bore allows over its width (a hard line: on a straight, off its "
     "bends), the surface is a face (not an edge), square to the run "
     "within that play (at least 1 degree), no nearer than the clip's "
     "reach and no further than reach plus `max_stand_off_mm` (unset: the "
     "reach), and the clip there keeps clear of `keep_clear` [paths] "
     "(unset: every body but the one it sits on). With `spacer` {part, "
     "frame}, a place that stands off is one only where the spacer fills "
     "it, as clip_route judges it. The clip is `clip` "
     "{part, frame (its bore, a Frame with a route bore), seat (a Frame on "
     "the face it is fixed by, Z out of it), bolt?}: its reach (bore axis "
     "to seat plane), width (its box along the bore) and bore read off the "
     "part -- or `reach_mm` and `width_mm` (and `bore_mm?`) stated. `from`/"
     "`to` (node ids or names) bound a chain's search. Answers `supports` "
     "[{window_mm, from, to, candidates best first (seated before stood "
     "off, then nearest the window's middle) {at_mm, s_mm, branch, "
     "direction, on, body (its index), foot_mm, normal, offset_mm, "
     "stand_off_mm (0 when it "
     "seats), clearance_mm?, clear_of?, spans_mm [before, after]}, "
     "chosen?}], `chosen` (one per support, keeping the spacing where any "
     "choice can), `unsupported` [{support, window_mm, why, nearest?, "
     "nearest_mm?, stretch_mm}], `bridged?` (branches between breakouts "
     "that take no clip, held by those round them) and `longest_mm`; "
     "`rejected: true` lists "
     "every place turned down with its `rule` (stub, turn, bend, square, "
     "edge, inside, too_near, too_far, clearance, spacer, motion) and "
     "`reason`. "
     "`study` (a motion study, its run stored and current) scores a "
     "candidate on a body moving relative to the run's stops over its "
     "samples: clipped there, the run held as cut and built at each sample "
     "with the clip riding its body, it is rejected (`motion`, `sample`) "
     "where it does not build or a span to the clip bends under its radius "
     "(docs/assemblies/routing.md#clip-sites-over-a-motion).",
     "route:int|string, on:any[], spacing_mm?:number>0, from?:int|string, "
     "to?:int|string, clip?:object, reach_mm?:number>0, "
     "width_mm?:number>0, bore_mm?:number>0, "
     "max_stand_off_mm?:number>=0, keep_clear?:any[], spacer?:object, "
     "study?:int, rejected?:bool",
     Deferrable | ReadOnly | BuildAware, Returns<RouteClipSites>()},
    {"clip_route",
     "Places clips along a route. Route `route` (id or name) of the active "
     "assembly (docs/assemblies/routing.md#clip-sites): at each site an "
     "occurrence of the clip part `clip` {part, frame, seat, bolt?} is "
     "placed with "
     "its bore on the run (its Z along it) and its seat on the surface, the "
     "route's stop inserted there (insert_route_node), and the clip held "
     "by a `clip` joint mate where it touches the surface -- or, with "
     "`fasten` {size, standard? (iso4762)}, bolted through its `bolt` "
     "frame and the holes already there (fit_fastener {through}). The sites "
     "are "
     "`sites` [{at_mm, on, body?}] (route_clip_sites' candidates: each "
     "judged again where it is, refused naming the rule it breaks, or the "
     "bodies when two under `on` hold it and `body` names neither), or, "
     "without, "
     "the ones route_clip_sites chooses for `on` and `spacing_mm` (a "
     "support with no site refuses the call, naming it). A site that "
     "stands off its surface is refused unless `spacer` {part, frame (on "
     "its face against the surface, Z toward the clip)} fills it (its "
     "thickness within half the run's diameter of the stand-off) clear of "
     "`keep_clear`; it is joined to the surface, the clip to it. `study` "
     "scores the sites over a motion as route_clip_sites does. One undo "
     "step; refused whole, changing nothing, when any site, joint or bolt "
     "is. `dry_run` answers where each clip would go and places nothing. "
     "Returns `clips` [{at_mm, s_mm, on, stand_off_mm, position_mm, "
     "occurrence, spacer?, node, mates, fasteners?}] and the route as "
     "list_routes gives it, with its checks. The sites and the run are "
     "solved off the frame; an edit meanwhile refuses the call. Not in a "
     "batch.",
     "route:int|string, clip:object, sites?:object[], on?:any[], "
     "spacing_mm?:number>0, from?:int|string, to?:int|string, "
     "max_stand_off_mm?:number>=0, keep_clear?:any[], spacer?:object, "
     "fasten?:object, study?:int, dry_run?:bool",
     NotInBatch, Returns<RouteClipped>()},
    {"add_opening",
     "Cut an opening through `panel` {occurrence, inner_path?, body_id?} "
     "where `through` [{route, branch?} | {occurrence, inner_path?}] "
     "passes it (docs/assemblies/routing.md#openings), `clearance_mm` all "
     "round (unset: the route's; neither is refused); `shape` round, "
     "outline or rect; openings nearer than `min_web_mm` merge. The cut "
     "is written into the panel's part and follows what passes. `study` (a "
     "motion study's id): the cut passes it at every "
     "pose too. `allowance` {for: grommet|edge_trim, part?, mm?}: a "
     "grommet occurrence whose Frame states panel_hole_mm sets the hole and "
     "is seated in it, or `mm` a trim adds to the clearance. Refused, "
     "changing nothing, when it would not solve. Solved off the frame; an "
     "edit meanwhile refuses the call. Returns the opening (crossings with "
     "gap_mm, outlines) and errored_openings. Not in a batch.",
     "panel:object, through:object[], name?:string, "
     "clearance_mm?:number>=0, shape?:@opening_shapes, "
     "min_web_mm?:number>0, study?:int|null, allowance?:object|null",
     NotInBatch, Returns<OpeningAnswer>()},
    {"set_opening",
     "Change opening `opening` (id or name): add_opening's fields. Refused, "
     "changing nothing, as add_opening is.",
     "opening:int|string, panel?:object, through?:object[], name?:string, "
     "clearance_mm?:number>=0|null, shape?:@opening_shapes, "
     "min_web_mm?:number>0, study?:int|null, allowance?:object|null",
     NotInBatch, Returns<OpeningAnswer>()},
    {"remove_opening",
     "Remove opening `opening` (id or name) and its cut, as set_opening "
     "solves. One undo step; not in a batch.",
     "opening:int|string", NotInBatch, Returns<OpeningRemoved>()},
    {"list_openings", "The active assembly's openings, and the errored ones.",
     "", Deferrable | ReadOnly | BuildAware, Returns<OpeningList>()},
    {"remove_route",
     "Remove route `route` (id or name), with its part and that part's "
     "placement. One undo step brings all three back. Not in a batch: it "
     "deletes a tab.",
     "route:int|string", NotInBatch, Returns<RouteRemoved>()},
    {"list_routes",
     "The active assembly's routes, each as add_route answers it: kind, "
     "section (type or stated), nodes with where they stand (at_mm, a "
     "stop's z), length_mm (the centreline's: the cut length), a hard "
     "line's bends {angle_deg, straight_before_mm, roll_deg} (the path: "
     "route_report centreline), min_radius_mm, its checks "
     "{name, status pass|fail|unchecked, value, limit, node?, at_mm?, "
     "note}, part_id and occurrence, `configuration` (the one the run was "
     "taken in), and `error` when it does not build where its parts now "
     "stand (its part keeps the last good run).",
     "", Deferrable | ReadOnly | BuildAware, Returns<RouteList>()},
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
     "kind?:@route_type_kinds, fits_bore_mm?:number>0",
     Deferrable | ReadOnly | BuildAware, Returns<RouteTypes>()},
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
     NotInBatch, Returns<RouteTypeAdded>()},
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
      stop ? std::vector<std::string>{"occurrence", "frame", "inner_path",
                                      "swivel_deg", "about"}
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
    const Feature* hit =
        datumframe::Find(*part, b.at("frame"), frames, /*published=*/true);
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
    if (b.contains("swivel_deg")) {
      if (!b.at("swivel_deg").is_number())
        throw std::runtime_error(what + ": `swivel_deg` is a number in "
                                        "(0, 180] degrees");
      n.swivelDeg = b.at("swivel_deg").get<double>();
      if (!(std::isfinite(n.swivelDeg) && n.swivelDeg > 0.0 &&
            n.swivelDeg <= 180.0))
        throw std::runtime_error(what + ": `swivel_deg` is above 0 and at most "
                                        "180 degrees");
    }
    if (b.contains("about")) {
      if (!b.at("about").is_string())
        throw std::runtime_error(what + ": `about` is 'x' or 'y'");
      n.about = b.at("about").get<std::string>();
      if (n.about != "x" && n.about != "y")
        throw std::runtime_error(what + ": `about` is 'x' or 'y', got '" +
                                 n.about + "'");
      if (!(n.swivelDeg > 0.0))
        throw std::runtime_error(what + ": `about` needs `swivel_deg` above 0");
    }
    if (n.swivelDeg > 90.0 && n.about.empty())
      throw std::runtime_error(
          what + ": `swivel_deg` above 90 degrees needs `about` ('x' or 'y')");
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

// The id each of `now` (numbered 1, 2, ... as given) has on a route whose
// nodes were `was`: a node still at its place -- the same frame, or the same
// point of the same occurrence -- keeps the id it had, whatever else of it
// changed; the others take ids the route has not used, so nothing that
// names an old node by id (a span, a wire, a caller) finds another there.
std::map<uint64_t, uint64_t> KeptNodeIds(const std::vector<RouteNode>& was,
                                         const std::vector<RouteNode>& now) {
  const auto samePlace = [](const RouteNode& a, const RouteNode& b) {
    return a.kind == b.kind && a.at.occurrenceId == b.at.occurrenceId &&
           a.at.innerPath == b.at.innerPath &&
           a.at.anchor.frameId == b.at.anchor.frameId &&
           (a.kind == RouteNodeKind::Stop || a.pointMm == b.pointMm);
  };
  std::map<uint64_t, uint64_t> out;
  std::set<uint64_t> taken;
  uint64_t next = 1;
  for (const RouteNode& n : was)
    next = std::max(next, n.id + 1);
  // the one of its name first, where two stand at one place
  for (const bool named : {true, false})
    for (const RouteNode& n : now)
      for (const RouteNode& o : was)
        if (!out.contains(n.id) && !taken.contains(o.id) && samePlace(n, o) &&
            (!named || n.name == o.name)) {
          out[n.id] = o.id;
          taken.insert(o.id);
        }
  for (const RouteNode& n : now)
    if (!out.contains(n.id))
      out[n.id] = next++;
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

std::vector<RouteSpan> SpansArg(const Route& r, const json& v) {
  std::vector<RouteSpan> out;
  if (!v.is_array())
    throw std::runtime_error(
        "`spans` is a list of {from, to, slack_pct? | length_mm?}");
  const std::vector<std::string> keys = {"from", "to", "slack_pct",
                                         "length_mm"};
  for (size_t i = 0; i < v.size(); i++) {
    const json& sj = v[i];
    const std::string what = "spans[" + std::to_string(i) + "]";
    if (!sj.is_object())
      throw std::runtime_error(what +
                               " is {from, to, slack_pct? | length_mm?}");
    for (auto it = sj.begin(); it != sj.end(); ++it)
      if (std::find(keys.begin(), keys.end(), it.key()) == keys.end())
        throw std::runtime_error(what + ": unknown key '" + it.key() +
                                 "' (a span takes " + KnownList(keys) + ")");
    for (const char* k : {"from", "to"})
      if (!sj.contains(k))
        throw std::runtime_error(what + " needs `" + k + "`");
    RouteSpan s;
    s.from = NodeRef(r, sj.at("from"), what + " from");
    s.to = NodeRef(r, sj.at("to"), what + " to");
    if (sj.contains("slack_pct")) {
      if (!sj.at("slack_pct").is_number())
        throw std::runtime_error(what + ": `slack_pct` is a number >= 0");
      s.slackPct = sj.at("slack_pct").get<double>();
    }
    if (sj.contains("length_mm")) {
      if (!sj.at("length_mm").is_number())
        throw std::runtime_error(what + ": `length_mm` is a number > 0");
      s.lengthMm = sj.at("length_mm").get<double>();
    }
    out.push_back(std::move(s));
  }
  return out;
}

// The section and the name, which add_route and set_route read alike.
void ReadRouteFields(const RpcParams& p, Route& r, bool whole) {
  if (p.contains("name"))
    r.name = p.at("name").get<std::string>();
  if (p.contains("segments"))
    r.segments = SegmentsArg(r, p.at("segments"));
  if (p.contains("spans"))
    r.spans = SpansArg(r, p.at("spans"));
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
  if (p.contains("priority")) // higher: solved first, the others yield
    r.priority = IntParam(p.at("priority"), "priority");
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

// `bundled_with` [route ids or names]: the routes `r` may touch where a stop
// of each stands together (docs/assemblies/routing.md
// #routes-keep-clear-of-each-other).
// A route that is not there, `r` itself, or one named twice is refused.
void ReadBundles(const RpcParams& p, const AssemblyDocument& a, Route& r) {
  if (!p.contains("bundled_with"))
    return;
  const json& v = p.at("bundled_with");
  if (!v.is_array())
    throw std::runtime_error("`bundled_with` is a list of route ids or names "
                             "(`[]` clears it)");
  std::vector<uint64_t> ids;
  for (const json& e : v) {
    const Route& o = RouteArg(a, e);
    if (o.id == r.id)
      throw std::runtime_error("`bundled_with` names route '" + o.name +
                               "' itself: a route is bundled with others");
    if (std::find(ids.begin(), ids.end(), o.id) != ids.end())
      throw std::runtime_error("`bundled_with` names route '" + o.name +
                               "' twice");
    ids.push_back(o.id);
  }
  r.bundledWith = std::move(ids);
}

// --- openings ---------------------------------------------------------------

std::array<double, 3> Arr(const glm::dvec3& v) { return {v.x, v.y, v.z}; }

std::vector<ErroredOpening> ErroredOpeningsOf(const ui::AppState& state) {
  std::vector<ErroredOpening> out;
  if (state.assembly)
    for (const Opening& o : state.assembly->GetOpenings())
      if (!o.error.empty())
        out.push_back({o.id, o.name, o.error});
  return out;
}

const Opening& OpeningArg(const AssemblyDocument& a, const json& v) {
  const Opening* o = nullptr;
  if (v.is_number_unsigned())
    o = a.FindOpeningById(v.get<uint64_t>());
  else if (v.is_string())
    o = UniqueNamed(
        a.GetOpenings(), v.get<std::string>(), "opening",
        [](const Opening& x) -> const std::string& { return x.name; },
        [](const Opening& x) { return x.id; });
  if (o == nullptr) {
    std::vector<std::string> have;
    for (const Opening& x : a.GetOpenings())
      have.push_back(std::to_string(x.id) + " '" + x.name + "'");
    throw std::runtime_error(
        "no opening " + v.dump() + " here; openings: " +
        (have.empty() ? std::string("none") : KnownList(have)));
  }
  return *o;
}

std::vector<uint64_t> InnerPathArg(const json& v, const std::string& what) {
  if (!v.is_array())
    throw std::runtime_error(what + ": inner_path is a list of ids");
  std::vector<uint64_t> out;
  for (const json& x : v) {
    if (!x.is_number_unsigned())
      throw std::runtime_error(what + ": inner_path is a list of ids");
    out.push_back(x.get<uint64_t>());
  }
  return out;
}

void RefuseKeys(const json& j, const std::vector<std::string>& keys,
                const std::string& what) {
  if (!j.is_object())
    throw std::runtime_error(what + " is an object of " + KnownList(keys));
  for (auto it = j.begin(); it != j.end(); ++it)
    if (std::find(keys.begin(), keys.end(), it.key()) == keys.end())
      throw std::runtime_error(what + ": unknown key '" + it.key() +
                               "' (it takes " + KnownList(keys) + ")");
}

// An opening's `panel`.
void ReadPanel(const AssemblyDocument& a, const json& j, Opening& o) {
  RefuseKeys(j, {"occurrence", "inner_path", "body_id"}, "panel");
  if (!j.contains("occurrence"))
    throw std::runtime_error("panel needs `occurrence`");
  o.panelOccurrence = OccurrenceArg(a, j.at("occurrence"), "panel")->id;
  o.panelPath = j.contains("inner_path")
                    ? InnerPathArg(j.at("inner_path"), "panel")
                    : std::vector<uint64_t>{};
  o.panelBody = 0;
  if (j.contains("body_id")) {
    if (!j.at("body_id").is_number_unsigned())
      throw std::runtime_error("panel: body_id is a feature id");
    o.panelBody = j.at("body_id").get<uint64_t>();
  }
}

// An opening's `through`, replacing the list.
void ReadThrough(const AssemblyDocument& a, const json& list, Opening& o) {
  if (!list.is_array() || list.empty())
    throw std::runtime_error(
        "through is a list of {route, branch?} and {occurrence, "
        "inner_path?}, at least one");
  o.through.clear();
  for (size_t i = 0; i < list.size(); i++) {
    const json& j = list[i];
    const std::string what = "through[" + std::to_string(i) + "]";
    if (!j.is_object() || j.contains("route") == j.contains("occurrence"))
      throw std::runtime_error(what + " is {route, branch?} or "
                                      "{occurrence, inner_path?}");
    OpeningThrough t;
    if (j.contains("route")) {
      RefuseKeys(j, {"route", "branch"}, what);
      t.route = RouteArg(a, j.at("route")).id;
      if (j.contains("branch")) {
        if (!j.at("branch").is_number_unsigned())
          throw std::runtime_error(what + ": branch is an index");
        t.branch = j.at("branch").get<size_t>();
      }
    } else {
      RefuseKeys(j, {"occurrence", "inner_path"}, what);
      t.occurrenceId = OccurrenceArg(a, j.at("occurrence"), what)->id;
      if (j.contains("inner_path"))
        t.innerPath = InnerPathArg(j.at("inner_path"), what);
    }
    o.through.push_back(std::move(t));
  }
}

// The rest of an opening's fields, each when given; null clears one that
// may be unset.
void ReadOpeningFields(const AssemblyDocument& a, const RpcParams& p,
                       Opening& o) {
  if (p.contains("name"))
    o.name = p.at("name").get<std::string>();
  if (p.contains("clearance_mm")) {
    if (p.at("clearance_mm").is_null())
      o.clearanceMm.reset();
    else
      o.clearanceMm = p.at("clearance_mm").get<double>();
  }
  if (p.contains("study")) {
    const json& v = p.at("study");
    o.study = 0;
    if (!v.is_null()) {
      if (!v.is_number_unsigned() ||
          a.FindMotionStudyById(v.get<uint64_t>()) == nullptr)
        throw std::runtime_error("study: no motion study " + v.dump() +
                                 " in this assembly (list_motion_studies)");
      o.study = v.get<uint64_t>();
    }
  }
  if (p.contains("allowance")) {
    const json& v = p.at("allowance");
    o.allowance.reset();
    if (!v.is_null()) {
      if (!v.is_object() || !v.contains("for"))
        throw std::runtime_error(
            "allowance is {for: " + opening::AllowanceNames() +
            ", part?: a grommet's occurrence, mm?: what a trim adds}");
      RefuseKeys(v, {"for", "part", "mm"}, "allowance");
      OpeningAllowance al;
      const std::string kind = v.at("for").get<std::string>();
      const auto k = opening::AllowanceFromName(kind);
      if (!k)
        throw std::runtime_error("allowance: for is one of " +
                                 opening::AllowanceNames() + ", not '" + kind +
                                 "'");
      al.kind = *k;
      if (v.contains("part"))
        al.part = OccurrenceArg(a, v.at("part"), "allowance part")->id;
      if (v.contains("mm"))
        al.mm = v.at("mm").get<double>();
      if (std::string why = opening::AllowanceProblem(al); !why.empty())
        throw std::runtime_error("allowance: " + why);
      o.allowance = al;
    }
  }
  if (p.contains("shape")) {
    const std::string sh = p.at("shape").get<std::string>();
    o.shape = opening::ShapeFromName(sh);
    if (!o.shape)
      throw std::runtime_error("shape is one of " + opening::ShapeNames() +
                               ", not '" + sh + "'");
  }
  if (p.contains("min_web_mm"))
    o.minWebMm = p.at("min_web_mm").get<double>();
}

OpeningRow OpeningRowOf(ui::AppState& state, AssemblyDocument& a, Opening& o) {
  const uint64_t asmSlot =
      state.parts[static_cast<size_t>(state.activePart)].id;
  ui::EnsureOpeningReport(state, a, asmSlot, o);
  OpeningRow row;
  row.id = o.id;
  row.name = o.name;
  row.panel.occurrence = o.panelOccurrence;
  if (!o.panelPath.empty())
    row.panel.inner_path = o.panelPath;
  if (o.panelBody != 0)
    row.panel.body_id = o.panelBody;
  for (const OpeningThrough& t : o.through) {
    OpeningThroughRow tr;
    if (t.route != 0) {
      tr.route = t.route;
      if (t.branch)
        tr.branch = *t.branch;
    } else {
      tr.occurrence = t.occurrenceId;
      if (!t.innerPath.empty())
        tr.inner_path = t.innerPath;
    }
    row.through.push_back(std::move(tr));
  }
  row.clearance_mm = o.clearanceMm;
  if (o.shape)
    row.shape = opening::ShapeName(*o.shape);
  row.min_web_mm = o.minWebMm;
  if (o.study != 0)
    row.study = o.study;
  if (o.allowance) {
    OpeningAllowanceRow al;
    al.for_ = opening::AllowanceName(o.allowance->kind);
    if (o.allowance->part != 0)
      al.part = o.allowance->part;
    al.mm = o.allowance->mm;
    row.allowance = std::move(al);
  }
  if (!o.error.empty())
    row.error = o.error;
  if (const opening::Report* rep = o.report.get()) {
    row.part_id = rep->partSlot;
    row.body_id = rep->bodyId;
    if (const Document* part = ui::PartDocById(state, rep->partSlot))
      for (const auto& f : part->GetFeatures())
        if (const auto* op = dynamic_cast<const OpeningFeature*>(f.get());
            op != nullptr && op->assembly == asmSlot &&
            op->bodyId == rep->bodyId)
          row.feature = op->GetName();
    const glm::dmat3 rot(rep->world);
    for (size_t c = 0; c < rep->crossings.size(); c++) {
      const opening::Crossing& cr = rep->crossings[c];
      OpeningCrossingRow cj;
      cj.through = cr.through;
      cj.what = cr.what;
      cj.shape = opening::ShapeName(cr.shape);
      cj.at_mm = Arr(glm::dvec3(rep->world * glm::dvec4(cr.at, 1.0)));
      cj.normal = Arr(glm::normalize(rot * cr.plane.normal));
      cj.angle_deg = cr.angleDeg;
      cj.thickness_mm = cr.thicknessMm;
      if (c < rep->gapMm.size())
        cj.gap_mm = rep->gapMm[c];
      if (rep->poses > 1) {
        cj.poses = rep->poses;
        if (c < rep->gapSample.size() && rep->gapSample[c] >= 0)
          cj.gap_sample = static_cast<uint64_t>(rep->gapSample[c]);
      }
      row.crossings.push_back(std::move(cj));
    }
    for (size_t i = 0; i < rep->outlines.size(); i++) {
      const opening::Outline& ol = rep->outlines[i];
      const opening::Measured& m = rep->measured[i];
      OpeningOutlineRow oj;
      oj.cut = ol.cut;
      oj.loops = ol.loops.size();
      oj.area_mm2 = m.areaMm2;
      oj.notch = m.notch;
      oj.web_to_edge_mm = m.webToEdgeMm;
      oj.web_to_other_mm = m.webToOtherMm;
      oj.open_fraction = m.openFraction;
      // Merged with another opening's: its loop cuts both.
      bool shared = false;
      if (ol.cut < rep->cuts.size())
        for (const uint64_t id : rep->cuts[ol.cut].openings)
          shared = shared || id != o.id;
      if (shared)
        oj.merged = true;
      row.outlines.push_back(std::move(oj));
    }
    row.also_shown_by = rep->alsoShownBy;
    if (rep->grommet) {
      OpeningGrommetRow gr;
      gr.occurrence = rep->grommet->occurrence;
      gr.frame = rep->grommet->frame;
      gr.panel_hole_mm = rep->grommet->holeMm;
      gr.bore_mm = rep->grommet->boreMm;
      gr.run_mm = rep->grommet->runMm;
      gr.fit = !rep->grommet->boreMm ? "unchecked"
               : rep->grommet->runMm <= *rep->grommet->boreMm + 1e-9 ? "pass"
                                                                     : "fail";
      row.grommet = std::move(gr);
    }
  }
  return row;
}

OpeningAnswer OpeningAnswerOf(ui::AppState& state, uint64_t id) {
  AssemblyDocument& a = *state.assembly;
  OpeningAnswer out;
  out.opening = OpeningRowOf(state, a, *a.FindOpeningById(id));
  out.errored_openings = ErroredOpeningsOf(state);
  return out;
}

// The assembly's routes that do not build where their parts stand.
std::vector<ErroredRoute> ErroredRoutesOf(const ui::AppState& state) {
  std::vector<ErroredRoute> out;
  if (state.assembly)
    for (const Route& r : state.assembly->GetRoutes())
      if (!r.error.empty())
        out.push_back({r.id, r.name, r.error});
  return out;
}

RouteCheck CheckOf(const route::Check& c) {
  RouteCheck j;
  j.name = c.name;
  j.status = c.status;
  j.value = c.value;
  j.limit = c.limit;
  j.note = c.note;
  if (c.node != 0)
    j.node = c.node;
  if (c.where)
    j.at_mm = Xyz(*c.where);
  if (c.sample >= 0)
    j.sample = c.sample;
  if (c.span)
    j.span = std::array<uint64_t, 2>{c.span->first, c.span->second};
  return j;
}

RouteRow RouteRowOf(ui::AppState& state, const AssemblyDocument& a,
                    const Route& r) {
  RouteRow j;
  j.id = r.id;
  j.name = r.name;
  j.kind = route::KindName(r.kind);
  j.part_id = r.partId;
  if (r.mirrorOf)
    j.mirror_of = r.mirrorOf->route;
  j.occurrence = r.occurrenceId;
  const Configuration* cfg = a.ActiveConfig();
  j.configuration = cfg != nullptr ? cfg->name : std::string("base");
  std::string why;
  if (const auto s = route::ResolveSection(r, state.projectRouteTypes, &why)) {
    j.diameter_mm = s->odMm;
    j.wall_mm = s->wallMm;
    j.min_bend_radius_mm = s->minBendRadiusMm;
  } else {
    j.diameter_mm = r.section.odMm;
    j.wall_mm = r.section.wallMm;
    j.min_bend_radius_mm = r.section.minBendRadiusMm.value_or(0.0);
  }
  if (!r.type.empty()) {
    j.type = r.type;
  } else {
    RouteSectionRow sec;
    sec.od_mm = r.section.odMm;
    sec.wall_mm = r.section.wallMm;
    sec.min_bend_radius_mm = r.section.minBendRadiusMm;
    sec.min_bend_ratio = r.section.minBendRatio;
    sec.former_radius_mm = r.section.formerRadiusMm;
    sec.kg_per_m = r.section.kgPerM;
    if (!r.section.material.empty())
      sec.material = r.section.material;
    j.section = std::move(sec);
  }
  for (const RouteNode& n : r.nodes) {
    RouteNodeRow& nj = j.nodes.emplace_back();
    nj.id = n.id;
    nj.kind = n.kind == RouteNodeKind::Stop ? "stop" : "via";
    nj.occurrence = n.at.occurrenceId;
    if (!n.name.empty())
      nj.name = n.name;
    if (!n.at.innerPath.empty())
      nj.inner_path = n.at.innerPath;
    if (n.kind == RouteNodeKind::Stop)
      nj.frame = n.at.anchor.frameId;
    else
      nj.point_mm = Xyz(n.pointMm);
    if (n.radiusMm > 0.0)
      nj.radius_mm = n.radiusMm;
    if (n.swivelDeg > 0.0)
      nj.swivel_deg = n.swivelDeg;
    if (!n.about.empty())
      nj.about = n.about;
    if (r.solved)
      for (const route::SolvedNode& sn : r.solved->nodes)
        if (sn.id == n.id) {
          nj.at_mm = Xyz(sn.at);
          if (sn.z)
            nj.z = Xyz(*sn.z);
          if (sn.clip)
            nj.clip = true;
          if (sn.soft)
            nj.offset_mm = sn.offsetMm;
          if (n.swivelDeg > 0.0 || sn.turnedDeg > 0.0)
            nj.turned_deg = sn.turnedDeg;
        }
  }
  j.slack_pct = r.slackPct;
  j.fixed_length_mm = r.fixedLengthMm;
  j.max_unsupported_mm = r.maxUnsupportedMm;
  j.clearance_mm = r.clearanceMm;
  if (r.priority != 0)
    j.priority = r.priority;
  if (!r.bundledWith.empty())
    j.bundled_with = r.bundledWith;
  if (!r.spans.empty()) {
    std::vector<RouteSpanRow> sp;
    for (const RouteSpan& s : r.spans)
      sp.push_back({s.from, s.to, s.slackPct, s.lengthMm});
    j.spans = std::move(sp);
  }
  if (!r.sleeve.empty())
    j.sleeve = r.sleeve;
  j.fill = r.fill;
  if (!r.wires.empty()) {
    std::vector<RouteWireRow> wires;
    for (size_t i = 0; i < r.wires.size(); i++) {
      const RouteWire& w = r.wires[i];
      RouteWireRow& wj = wires.emplace_back();
      wj.name = w.name;
      wj.from = w.from;
      wj.to = w.to;
      if (!w.type.empty())
        wj.type = w.type;
      if (!w.colour.empty())
        wj.colour = w.colour;
      // its numbers and its cut, as solved (a type's when it names one)
      if (r.solved && i < r.solved->section.wires.size() &&
          i < r.solved->wireRuns.size()) {
        const route::ResolvedWire& rw = r.solved->section.wires[i];
        wj.od_mm = rw.odMm;
        wj.gauge_mm2 = rw.gaugeMm2;
        wj.kg_per_m = rw.kgPerM;
        if (!rw.partNumber.empty())
          wj.part_number = rw.partNumber;
        wj.cut_length_mm = r.solved->wireRuns[i].cutLengthMm;
        wj.path = r.solved->wireRuns[i].path;
      } else {
        if (w.odMm > 0.0)
          wj.od_mm = w.odMm;
        wj.gauge_mm2 = w.gaugeMm2;
        wj.kg_per_m = w.kgPerM;
        if (!w.partNumber.empty())
          wj.part_number = w.partNumber;
      }
    }
    j.wires = std::move(wires);
  }
  if (r.solved) {
    const route::Solved& s = *r.solved;
    j.length_mm = s.lengthMm;
    j.length_mode = s.lengthMode;
    if (s.reachMm > 0.0) {
      // a chain: the run taut, and the shortest keeping its radius
      j.taut_mm = s.tautMm;
      j.reach_mm = s.reachMm;
    }
    if (r.kind == RouteKind::Rigid)
      j.former_radius_mm = s.formerRadiusMm;
    j.min_radius_mm = s.minRadiusMm;
    std::vector<RouteSegment> segs;
    for (const route::Solved::Segment& g : s.segments) {
      RouteSegment& sj = segs.emplace_back();
      sj.from = g.from;
      sj.to = g.to;
      sj.length_mm = g.lengthMm;
      sj.min_radius_mm = g.minRadiusMm;
      if (r.kind != RouteKind::Rigid) {
        sj.taut_mm = g.tautMm;
        sj.reach_mm = g.reachMm;
      }
      if (g.tightestAt)
        sj.tightest_at_mm = Xyz(*g.tightestAt);
      sj.diameter_mm = g.diameterMm;
      sj.branch = g.branch;
      if (g.span)
        sj.span = std::array<uint64_t, 2>{g.span->first, g.span->second};
    }
    j.segments = std::move(segs);
    // a tree's branches (a chain is one): each its diameter and bend
    if (s.branches.size() > 1 || s.section.Loom()) {
      std::vector<RouteBranch> brs;
      double mass = 0.0;
      bool massKnown = true;
      for (const route::Solved::Branch& b : s.branches) {
        RouteBranch& bj = brs.emplace_back();
        bj.nodes = b.nodes;
        bj.length_mm = b.lengthMm;
        bj.diameter_mm = b.diameterMm;
        bj.min_bend_radius_mm = b.minBendRadiusMm;
        bj.min_radius_mm = b.minRadiusMm;
        if (b.massG) {
          bj.mass_g = *b.massG;
          mass += *b.massG;
        } else {
          massKnown = false;
        }
        std::vector<std::string> names;
        for (const size_t w : b.wires)
          names.push_back(s.section.wires[w].name);
        if (!names.empty())
          bj.wires = std::move(names);
      }
      j.branches = std::move(brs);
      if (massKnown)
        j.mass_g = mass;
    }
    // a hard line's bend schedule; a hose or cable bends everywhere and
    // has none (an empty list read as a straight run): its path is
    // route_report's centreline
    if (r.kind == RouteKind::Rigid) {
      std::vector<RouteBend> bends;
      for (const route::Solved::Bend& b : s.bends)
        bends.push_back({b.angleDeg, b.straightBeforeMm, b.rollDeg});
      j.bends = std::move(bends);
    }
    std::vector<RouteCheck> checks;
    for (const route::Check& c : s.checks)
      checks.push_back(CheckOf(c));
    // the grommets it passes, seated in openings
    for (const route::Check& c : ui::OpeningFitChecks(a, r))
      checks.push_back(CheckOf(c));
    j.checks = std::move(checks);
    // where the solve steered the run off a body to keep its clearance
    if (!s.steered.empty()) {
      std::vector<RouteSteered> st;
      for (const route::Solved::Steered& p : s.steered) {
        RouteSteered& e = st.emplace_back();
        e.at_mm = Xyz(p.at);
        e.from_mm = Xyz(p.from);
        // a point steered off a body names it; one that opened a bend
        // tighter than the section allows says so
        if (p.body.empty())
          e.for_ = "bend_radius";
        else
          e.body = p.body;
      }
      j.steered = std::move(st);
    }
  }
  if (!r.error.empty())
    j.error = r.error;
  return j;
}

// A library entry as list_route_types lists it (route::TypeToJson's keys,
// with built_in and verified always said).
RouteTypeRow TypeRowOf(const route::RouteType& t) {
  RouteTypeRow j;
  j.name = t.name;
  j.kind = route::TypeKindName(t);
  j.od_mm = t.odMm;
  if (t.role == route::TypeRole::Sleeve ||
      (t.role == route::TypeRole::Run && t.kind != RouteKind::Cable))
    j.wall_mm = t.wallMm;
  j.gauge_mm2 = t.gaugeMm2;
  j.min_bend_radius_mm = t.minBendRadiusMm;
  j.min_bend_ratio = t.minBendRatio;
  j.kg_per_m = t.kgPerM;
  j.former_radius_mm = t.formerRadiusMm;
  if (!t.material.empty())
    j.material = t.material;
  if (!t.colour.empty())
    j.colour = t.colour;
  if (!t.source.empty())
    j.source = t.source;
  j.built_in = t.builtIn;
  j.verified = t.verified;
  return j;
}

// The route as add_route, set_route and set_route_wires answer it.
RouteAnswer RouteAnswerOf(ui::AppState& state, uint64_t id) {
  RouteAnswer out;
  static_cast<RouteRow&>(out) =
      RouteRowOf(state, *state.assembly, *state.assembly->FindRouteById(id));
  out.errored_routes = ErroredRoutesOf(state);
  return out;
}

} // namespace

json FailingRoutesJson(const ui::AppState& state) {
  json out = json::array();
  if (!state.assembly)
    return out;
  for (const Route& r : state.assembly->GetRoutes()) {
    if (!r.solved || !r.error.empty())
      continue;
    json names = json::array();
    for (const route::Check& c : r.solved->checks)
      if (c.status == "fail")
        names.push_back(c.name);
    for (const route::Check& c : ui::OpeningFitChecks(*state.assembly, r))
      if (c.status == "fail")
        names.push_back(c.name);
    if (!names.empty())
      out.push_back({{"id", r.id}, {"name", r.name}, {"failing", names}});
  }
  return out;
}

json ErroredRoutesJson(const ui::AppState& state) {
  if (!state.assembly || state.assembly->GetRoutes().empty())
    return nullptr;
  json out = json::array();
  for (const ErroredRoute& e : ErroredRoutesOf(state))
    out.push_back(Answer(e));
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

namespace {

// An occurrence path (a name or id, "a/b" or [ids]) as an id path from the
// top. A list of ids was handed to the resolver as its JSON text, "[3]",
// and refused as no such occurrence.
std::vector<uint64_t> PathArg(ui::AppState& state, const AssemblyDocument& a,
                              const json& ref, const std::string& what) {
  const auto refuse = [&] {
    return std::runtime_error(what + " " + ref.dump() +
                              ": an occurrence path is an id, a name, a "
                              "path (\"2/17\" or names) or a list of ids");
  };
  const auto isId = [](const json& id) {
    return id.is_number_unsigned() ||
           (id.is_number_integer() && id.get<int64_t>() >= 0);
  };
  std::string text;
  if (ref.is_string()) {
    text = ref.get<std::string>();
  } else if (isId(ref)) {
    text = std::to_string(ref.get<uint64_t>());
  } else if (ref.is_array() && !ref.empty()) {
    for (const json& id : ref) {
      if (!isId(id))
        throw refuse();
      text += (text.empty() ? "" : "/") + std::to_string(id.get<uint64_t>());
    }
  } else {
    throw refuse();
  }
  const auto hit = assembly::ResolvePath(a, text, ui::PartResolverFor(state),
                                         ui::AssemblyResolverFor(state));
  if (!hit)
    throw std::runtime_error(what + " " + ref.dump() + ": " + hit.error());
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
  return ids;
}

// A list of them.
std::vector<std::vector<uint64_t>> PathsArg(ui::AppState& state,
                                            const AssemblyDocument& a,
                                            const json& v,
                                            const std::string& what) {
  if (!v.is_array())
    throw std::runtime_error(what + " is a list of occurrence paths or ids");
  std::vector<std::vector<uint64_t>> out;
  for (const json& ref : v)
    out.push_back(PathArg(state, a, ref, what));
  return out;
}

// {part, frame, seat?, bolt?}: a clip (or, `spacer`, a spacer) as a part.
ui::ClipPart ClipPartArg(ui::AppState& state, const json& v,
                         const std::string& what, bool spacer) {
  if (!v.is_object())
    throw std::runtime_error(what + (spacer
                                         ? " is {part, frame}"
                                         : " is {part, frame, seat, bolt?}"));
  const std::vector<std::string> keys =
      spacer ? std::vector<std::string>{"part", "frame"}
             : std::vector<std::string>{"part", "frame", "seat", "bolt"};
  for (auto it = v.begin(); it != v.end(); ++it)
    if (std::find(keys.begin(), keys.end(), it.key()) == keys.end())
      throw std::runtime_error(what + ": unknown key '" + it.key() +
                               "' (it takes " + KnownList(keys) + ")");
  if (!v.contains("part") || !v.contains("frame") ||
      (!spacer && !v.contains("seat")))
    throw std::runtime_error(
        what + (spacer ? " needs `part` and `frame`"
                       : " needs `part`, `frame` (its bore) and `seat` (the "
                         "face it is fixed by)"));
  ui::ClipPart c;
  const json& pv = v.at("part");
  if (pv.is_number_unsigned()) {
    const uint64_t id = pv.get<uint64_t>();
    for (const ui::PartSlot& slot : state.parts)
      if (slot.id == id && slot.kind == ui::DocKind::Part)
        c.partId = id;
  } else if (pv.is_string()) {
    c.partId = ui::PartIdByName(state, pv.get<std::string>());
  }
  if (c.partId == 0)
    throw std::runtime_error(what + ": no part " + pv.dump() + " (list_parts)");
  // the live part: its frames name the clip (or spacer) placed new
  const Document* part = ui::PartDocById(state, c.partId);
  if (part == nullptr)
    throw std::runtime_error(what + ": part " + pv.dump() + " is not loaded");
  const auto frameArg = [&](const char* key) -> uint64_t {
    if (!v.contains(key))
      return 0;
    std::string frames;
    const Feature* hit =
        datumframe::Find(*part, v.at(key), frames, /*published=*/true);
    if (hit == nullptr || dynamic_cast<const FrameFeature*>(hit) == nullptr)
      throw std::runtime_error(
          what + "." + key + ": no Frame " + v.at(key).dump() + " on " +
          pv.dump() + "; there: " + (frames.empty() ? "none" : frames));
    return hit->GetId();
  };
  c.frameId = frameArg("frame");
  c.seatId = frameArg("seat");
  c.boltId = frameArg("bolt");
  return c;
}

// What route_clip_sites and clip_route read alike: the route, the spacing,
// the stretch, the stand-off, what to keep clear of and the study. `on` and
// the clip are each method's own (required by one, not the other).
ui::ClipSiteAsk ClipSiteAskArg(ui::AppState& state, const RpcParams& p) {
  AssemblyDocument& a = ActiveAssembly(state);
  const Route& r = RouteArg(a, p.at("route"));
  ui::ClipSiteAsk ask;
  ask.route = r.id;
  if (p.contains("spacing_mm"))
    ask.spacingMm = p.at("spacing_mm").get<double>();
  if (p.contains("from"))
    ask.from = NodeRef(r, p.at("from"), "from");
  if (p.contains("to"))
    ask.to = NodeRef(r, p.at("to"), "to");
  if (p.contains("max_stand_off_mm"))
    ask.maxStandOffMm = p.at("max_stand_off_mm").get<double>();
  if (p.contains("keep_clear"))
    ask.keepClear = PathsArg(state, a, p.at("keep_clear"), "keep_clear");
  if (p.contains("spacer"))
    ask.spacer = ClipPartArg(state, p.at("spacer"), "spacer", true);
  if (p.contains("study"))
    ask.study = p.at("study").get<uint64_t>();
  return ask;
}

// route_clip_sites' params: the search, and whether what it turned down is
// listed.
std::pair<ui::ClipSiteAsk, bool> ClipSearchArg(ui::AppState& state,
                                               const RpcParams& p) {
  ui::ClipSiteAsk ask = ClipSiteAskArg(state, p);
  ask.on = PathsArg(state, ActiveAssembly(state), p.at("on"), "on");
  if (p.contains("clip"))
    ask.clip = ClipPartArg(state, p.at("clip"), "clip", false);
  if (p.contains("reach_mm"))
    ask.reachMm = p.at("reach_mm").get<double>();
  if (p.contains("width_mm"))
    ask.widthMm = p.at("width_mm").get<double>();
  if (p.contains("bore_mm"))
    ask.boreMm = p.at("bore_mm").get<double>();
  return {std::move(ask), p.value("rejected", false)};
}

// clip_route's params.
ui::ClipRouteAsk ClipRouteArg(ui::AppState& state, const RpcParams& p) {
  ui::ClipRouteAsk ask;
  ask.search = ClipSiteAskArg(state, p);
  AssemblyDocument& a = ActiveAssembly(state);
  ask.search.clip = ClipPartArg(state, p.at("clip"), "clip", false);
  if (p.contains("on"))
    ask.search.on = PathsArg(state, a, p.at("on"), "on");
  if (p.contains("sites")) {
    const json& v = p.at("sites");
    if (!v.is_array() || v.empty())
      throw std::runtime_error("clip_route: `sites` is a list of {at_mm, "
                               "on}, as route_clip_sites answers them");
    if (p.contains("spacing_mm"))
      throw std::runtime_error("clip_route: give `sites`, or `spacing_mm` "
                               "(and `on`) for the search to choose them, "
                               "not both");
    for (size_t i = 0; i < v.size(); i++) {
      const json& sj = v[i];
      const std::string what = "sites[" + std::to_string(i) + "]";
      if (!sj.is_object() || !sj.contains("at_mm") || !sj.contains("on"))
        throw std::runtime_error(what + " is {at_mm, on, body?}");
      for (auto it = sj.begin(); it != sj.end(); ++it)
        if (it.key() != "at_mm" && it.key() != "on" && it.key() != "body")
          throw std::runtime_error(what + ": unknown key '" + it.key() +
                                   "' (it takes at_mm, on and body)");
      const json& at = sj.at("at_mm");
      if (!at.is_array() || at.size() != 3 ||
          !std::all_of(at.begin(), at.end(),
                       [](const json& x) { return x.is_number(); }))
        throw std::runtime_error(what + ".at_mm is [x, y, z]");
      ui::ClipRouteAsk::Site site;
      site.atMm = {at[0].get<double>(), at[1].get<double>(),
                   at[2].get<double>()};
      site.on = PathArg(state, a, sj.at("on"), what + ".on");
      if (sj.contains("body")) {
        const json& bj = sj.at("body");
        if (!bj.is_number_unsigned() &&
            !(bj.is_number_integer() && bj.get<int64_t>() >= 0))
          throw std::runtime_error(what + ".body is a body's index in `on`'s "
                                          "part, as get_state lists them");
        site.body = sj.at("body").get<size_t>();
      }
      ask.sites.push_back(std::move(site));
    }
  } else if (ask.search.on.empty()) {
    throw std::runtime_error("clip_route: give `sites`, or `on` (and "
                             "`spacing_mm` unless the route states "
                             "max_unsupported_mm) for the search to "
                             "choose them");
  }
  if (p.contains("fasten")) {
    const json& f = p.at("fasten");
    if (!f.is_object() || !f.contains("size") || !f.at("size").is_string())
      throw std::runtime_error("fasten is {size, standard?}");
    for (auto it = f.begin(); it != f.end(); ++it)
      if (it.key() == "holes")
        throw std::runtime_error(
            "fasten: the bolt goes through holes already there (a clip's "
            "and its surface's); drilling them is fit_fastener {through, "
            "holes: drill}'s, whose holes are edits of their own parts and "
            "not of this one undo step");
      else if (it.key() != "size" && it.key() != "standard")
        throw std::runtime_error("fasten: unknown key '" + it.key() +
                                 "' (it takes size and standard)");
    ui::ClipRouteAsk::Fasten fa;
    fa.size = f.at("size").get<std::string>();
    if (f.contains("standard"))
      fa.standard = f.at("standard").get<std::string>();
    ask.fasten = fa;
  }
  ask.dryRun = p.value("dry_run", false);
  return ask;
}

RouteClipSite ClipSiteOf(const route::SiteCandidate& c) {
  RouteClipSite o;
  o.at_mm = Xyz(c.at);
  o.s_mm = c.sMm;
  o.branch = c.branch;
  o.direction = Xyz(c.direction);
  if (!c.on.empty()) {
    o.on = c.on;
    o.body = c.onBody;
    o.foot_mm = Xyz(c.foot);
    o.normal = Xyz(c.normal);
    o.offset_mm = c.offsetMm;
    o.stand_off_mm = c.standOffMm;
  }
  if (c.clearanceMm) {
    o.clearance_mm = *c.clearanceMm;
    o.clear_of = c.clearOf;
  }
  if (c.rule.empty())
    o.spans_mm = std::array<double, 2>{c.spanBeforeMm, c.spanAfterMm};
  if (c.checkedOverMotion)
    o.over_motion = c.rule.empty();
  if (!c.rule.empty()) {
    o.rule = c.rule;
    o.reason = c.rejected;
  }
  if (c.sample >= 0)
    o.sample = c.sample;
  return o;
}

RouteClipSites ClipSitesOf(const ui::ClipSiteAsk& ask, const route::Sites& s,
                           const route::ClipShape& clip, bool rejected) {
  RouteClipSites out;
  out.route = ask.route;
  out.spacing_mm = s.spacingMm;
  out.reach_mm = clip.reachMm;
  out.width_mm = clip.widthMm;
  out.step_mm = s.stepMm;
  out.play_deg = s.playDeg;
  out.longest_mm = s.longestMm;
  for (size_t i = 0; i < s.supports.size(); i++) {
    const route::SiteWindow& w = s.supports[i];
    RouteClipSupport& sj = out.supports.emplace_back();
    sj.branch = w.branch;
    sj.window_mm = {w.loMm, w.hiMm};
    sj.from = w.fromNode;
    sj.to = w.toNode;
    for (const route::SiteCandidate& c : w.candidates)
      sj.candidates.push_back(ClipSiteOf(c));
    if (w.chosen >= 0) {
      sj.chosen = static_cast<size_t>(w.chosen);
      out.chosen.push_back(
          ClipSiteOf(w.candidates[static_cast<size_t>(w.chosen)]));
    } else {
      RouteClipUnsupported& u = out.unsupported.emplace_back();
      u.support = i;
      u.window_mm = {w.loMm, w.hiMm};
      u.why = w.why;
      if (!w.nearestBody.empty()) {
        u.nearest = w.nearestBody;
        u.nearest_mm = w.nearestMm;
      }
      u.stretch_mm = w.stretchMm;
    }
  }
  if (!s.bridged.empty())
    out.bridged = s.bridged;
  if (ask.study)
    out.study = *ask.study;
  if (rejected) {
    std::vector<RouteClipSite> rj;
    for (const route::SiteCandidate& c : s.rejected)
      rj.push_back(ClipSiteOf(c));
    out.rejected = std::move(rj);
  }
  return out;
}

// One study a report reads over: its run's samples, what its check works on
// and each route's rows over it (route::OverMotion, in the order of the
// routes).
struct OverStudy {
  uint64_t id = 0;
  std::string name;
  bool rotation = false; // what drives it: an angle, or a distance
  struct At {
    double t = 0.0, value = 0.0;
  };
  std::vector<At> samples; // every one solved
  std::shared_ptr<route::MotionWork> work;
  std::vector<route::RouteMotion> motions;
};

// A report read off the documents on the main thread and answered on any
// (docs/assemblies/routing.md#where-the-solve-runs): copies throughout.
struct ReportWork {
  ReportWork() = default;
  ReportWork(const ReportWork&) = delete;
  ReportWork& operator=(const ReportWork&) = delete;
  struct One {
    const Route* route = nullptr; // of `routes`
    RouteRow full;
    std::vector<route::Check> fits; // the opening's and the clamps' rows
    std::optional<route::Section> section;
    std::string why;       // no section
    route::Resolution res; // where the parts stand; with no study
  };
  std::vector<Route> routes; // the assembly's
  std::vector<One> which;    // those reported
  std::vector<OverStudy> over;
  std::vector<route::PairRoute> pairs; // of `routes`; with no study
  std::shared_ptr<route::Leaves> around;
  std::vector<ErroredRoute> errored;
  bool centreline = false, directions = false;
  size_t steps = 0; // routes' samples to hold (route::MotionSteps)
};

// The samples of `motion` whose bend_radius or builds row fails.
std::vector<int> FailingSamples(const route::RouteMotion& motion) {
  std::vector<int> samples;
  if (!motion.error.empty())
    return samples;
  for (const route::Check& ck : motion.checks)
    if ((ck.name == "bend_radius" || ck.name == "builds") &&
        ck.status == "fail" && ck.sample >= 0 &&
        std::find(samples.begin(), samples.end(), ck.sample) == samples.end())
      samples.push_back(ck.sample);
  return samples;
}

// The advice for each reported route at each failing sample of each study,
// [route][study][failing sample]: each on a thread of its own.
using MotionAdvice =
    std::vector<std::vector<std::vector<std::vector<route::DirectionAdvice>>>>;
MotionAdvice AdviseOverMotion(const ReportWork& work,
                              const std::atomic<bool>* cancel,
                              const std::function<void(double)>& at) {
  struct Ask {
    size_t k, study, row;
    int sample;
  };
  MotionAdvice out(work.which.size());
  std::vector<Ask> asks;
  for (size_t k = 0; k < work.which.size(); k++) {
    out[k].resize(work.over.size());
    const ReportWork::One& one = work.which[k];
    if (one.route->kind == RouteKind::Rigid || !one.section)
      continue;
    for (size_t o = 0; o < work.over.size(); o++) {
      const std::vector<int> at = FailingSamples(work.over[o].motions[k]);
      out[k][o].resize(at.size());
      for (size_t i = 0; i < at.size(); i++)
        if (static_cast<size_t>(at[i]) < work.over[o].samples.size())
          asks.push_back({k, o, i, at[i]});
    }
  }
  std::atomic<size_t> advised{0};
  parallel::For(asks.size(), [&](size_t i) {
    const Ask& a = asks[i];
    if (cancel && cancel->load())
      return;
    const OverStudy& os = work.over[a.study];
    const route::RouteMotion& motion = os.motions[a.k];
    const route::Resolution res =
        route::HeldAt(*os.work, a.k, static_cast<size_t>(a.sample), motion);
    if (res.error.empty())
      out[a.k][a.study][a.row] = route::AdviseDirections(
          motion.heldRoute, *work.which[a.k].section, res, nullptr, cancel);
    at(static_cast<double>(++advised) / static_cast<double>(asks.size()));
  });
  return out;
}

// route_report's `directions` (docs/assemblies/routing.md#checks): per stop
// ending a failing span, the turn that raises its tightest radius most --
// where its parts stand now, or with `motion` at each sample whose
// `bend_radius` or `builds` row fails, built as the motion builds it there
// (HeldAt). `directions_note` says why there is no row.
void AdviseInto(const ReportWork& work, const MotionAdvice& advice,
                const std::vector<RouteCheck>& checks, size_t k,
                RouteReportRow& row) {
  const ReportWork::One& one = work.which[k];
  const Route& r = *one.route;
  const std::vector<OverStudy>& over = work.over;
  std::vector<RouteDirectionAdvice> rows;
  const auto add = [&](const route::DirectionAdvice& adv, int sample,
                       uint64_t study) {
    for (const RouteDirectionAdvice& ex : rows)
      if (ex.node == adv.node && ex.sample.value_or(-1) == sample &&
          ex.study.value_or(0) == study)
        return;
    RouteDirectionAdvice da;
    da.node = adv.node;
    da.direction = Xyz(adv.direction);
    da.angle_deg = adv.angleDeg;
    if (std::isfinite(adv.radiusMm))
      da.radius_mm = adv.radiusMm;
    if (sample >= 0)
      da.sample = sample;
    if (study != 0)
      da.study = study;
    rows.push_back(da);
  };
  if (r.kind == RouteKind::Rigid) {
    row.directions = std::move(rows);
    row.directions_note = "a hard line's stops hold their frames' "
                          "directions: it bends where its via points are, "
                          "so no turn is advised";
    return;
  }
  bool failing = false;
  if (!one.section) {
    row.directions = std::move(rows);
    row.directions_note = one.why;
    return;
  }
  if (over.empty()) {
    failing = !r.error.empty() || !r.solved;
    for (const RouteCheck& ck : checks)
      failing = failing || (ck.name == "bend_radius" && ck.status == "fail");
    if (failing && one.res.error.empty())
      for (const route::DirectionAdvice& adv :
           route::AdviseDirections(r, *one.section, one.res, r.solved.get()))
        add(adv, -1, 0);
  }
  for (size_t o = 0; o < over.size(); o++) {
    const std::vector<int> samples = FailingSamples(over[o].motions[k]);
    failing = failing || !samples.empty();
    for (size_t i = 0; i < samples.size(); i++)
      for (const route::DirectionAdvice& adv : advice[k][o][i])
        add(adv, samples[i], over[o].id);
  }
  if (!failing)
    row.directions_note = "no span fails its bend radius or folds: no turn "
                          "is needed";
  else if (rows.empty())
    row.directions_note =
        "no stop ending a failing span raises its tightest radius by "
        "turning within 90 degrees of where it points: move a node, or add "
        "a via point off the line";
  row.directions = std::move(rows);
}

// The documents' part of it, on the main thread; what is refused is refused
// here.
std::shared_ptr<ReportWork> ReadRouteReport(ui::AppState& state,
                                            const RpcParams& p) {
  auto work = std::make_shared<ReportWork>();
  {
    AssemblyDocument& a = ActiveAssembly(state);
    std::vector<const Route*> which;
    if (p.contains("route"))
      which.push_back(&RouteArg(a, p.at("route")));
    else
      for (const Route& r : a.GetRoutes())
        which.push_back(&r);
    work->centreline = p.value("centreline", false);
    work->directions = p.value("directions", false);
    // the bodies a clearance is measured against: all, or under these
    std::vector<std::vector<uint64_t>> to;
    if (p.contains("clearance_to"))
      to = PathsArg(state, a, p.at("clearance_to"),
                    "route_report: clearance_to");
    // Over a motion study, or several (`studies`): each one's stored run,
    // current and every sample solved, every one checked before any runs.
    if (p.contains("study") && p.contains("studies"))
      throw std::runtime_error(
          "route_report: one study (`study`, its id) or several (`studies`, "
          "their ids), not both");
    std::vector<uint64_t> sids;
    if (p.contains("study"))
      sids.push_back(p.at("study").get<uint64_t>());
    if (p.contains("studies")) {
      const json& st = p.at("studies");
      if (!st.is_array() || st.empty())
        throw std::runtime_error("route_report: `studies` is a list of motion "
                                 "study ids, one or more");
      for (const json& v : st) {
        if (!v.is_number_unsigned())
          throw std::runtime_error("route_report: `studies` lists motion "
                                   "study ids, not " +
                                   v.dump());
        const uint64_t id = v.get<uint64_t>();
        if (std::find(sids.begin(), sids.end(), id) != sids.end())
          throw std::runtime_error("route_report: study " + std::to_string(id) +
                                   " is listed twice in `studies`");
        sids.push_back(id);
      }
    }
    std::vector<OverStudy>& over = work->over;
    std::vector<const motion::Result*> runs;
    for (const uint64_t sid : sids) {
      OverStudy& os = over.emplace_back();
      const MotionStudy* study = a.FindMotionStudyById(sid);
      if (study == nullptr)
        throw std::runtime_error("route_report: no motion study " +
                                 std::to_string(sid) +
                                 " in this assembly (list_motion_studies)");
      const motion::Result* run = ui::MotionResultFor(state, sid);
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
        throw std::runtime_error("route_report: " + std::to_string(unsolved) +
                                 " of " + std::to_string(run->samples.size()) +
                                 " samples of study '" + study->name +
                                 "' did not solve, so the routes there are "
                                 "unknown");
      os.id = sid;
      os.name = study->name;
      os.rotation = study->driverDof == MateDof::Rotation;
      for (const motion::Sample& smp : run->samples)
        os.samples.push_back({smp.t, smp.value});
      runs.push_back(run);
    }
    // Over a motion, the routes those reported yield to are built with
    // them at every sample (docs/assemblies/routing.md
    // #routes-keep-clear-of-each-other): each earlier in solve order whose
    // run, where the parts stand, is in the region a reported one's read --
    // and theirs in turn. Only the reported are answered (they come first).
    std::vector<const Route*> built = which;
    if (!over.empty() && which.size() < a.GetRoutes().size()) {
      const std::vector<size_t> order = route::SolveOrder(a.GetRoutes());
      std::set<uint64_t> in;
      for (const Route* r : which)
        in.insert(r->id);
      for (size_t q = order.size(); q-- > 0;) {
        const Route& r = a.GetRoutes()[order[q]];
        if (!in.count(r.id) || !r.solved || !r.clearanceMm)
          continue;
        for (size_t e = 0; e < q; e++) {
          const Route& y = a.GetRoutes()[order[e]];
          if (in.count(y.id) || !y.solved)
            continue;
          const route::Tube t = route::MakeTube(y, y.solved);
          bool meets = false;
          for (const route::Box& b : t.boxes)
            meets = meets || r.solved->reads.Meets(b);
          if (meets) {
            in.insert(y.id);
            built.push_back(&y);
          }
        }
      }
    }
    for (size_t o = 0; o < over.size(); o++) {
      route::MotionIn in;
      in.asmDoc = &a;
      in.parts = ui::PartResolverFor(state);
      in.assemblies = ui::AssemblyResolverFor(state);
      in.run = runs[o];
      in.projectTypes = state.projectRouteTypes;
      in.routes = built;
      in.clearanceTo = to;
      over[o].work = route::PrepareOverMotion(in);
      work->steps += route::MotionSteps(*over[o].work);
    }
    work->routes.assign(a.GetRoutes().begin(), a.GetRoutes().end());
    bool clearance = false;
    for (const Route* r : which) {
      ReportWork::One& one = work->which.emplace_back();
      one.route = &work->routes[static_cast<size_t>(r - a.GetRoutes().data())];
      one.full = RouteRowOf(state, a, *r);
      one.section =
          route::ResolveSection(*r, state.projectRouteTypes, &one.why);
      if (!over.empty())
        continue;
      one.fits = ui::OpeningFitChecks(a, *r);
      // a hose's clamps, on its end stops (docs/parts/README.md#hose-clamps)
      if (r->error.empty())
        for (route::Check& c : ui::HoseClampChecks(state, a, *r))
          one.fits.push_back(std::move(c));
      if (one.section)
        one.res =
            route::Resolve(a, *r, *one.section, ui::PartResolverFor(state),
                           ui::AssemblyResolverFor(state));
      clearance = clearance || (r->solved && r->clearanceMm && one.section);
    }
    // Where the parts stand: every pair of the assembly's routes, measured
    // from the later one's side as its solve measures it, and the bodies a
    // declared clearance is measured against.
    if (over.empty())
      for (const Route& r : work->routes) {
        route::PairRoute& x = work->pairs.emplace_back();
        x.route = &r;
        x.run = r.solved;
        std::string why;
        if (const auto sec =
                route::ResolveSection(r, state.projectRouteTypes, &why)) {
          route::Resolution res =
              route::Resolve(a, r, *sec, ui::PartResolverFor(state),
                             ui::AssemblyResolverFor(state));
          x.nodes = std::move(res.nodes);
        }
      }
    if (clearance)
      work->around = std::make_shared<route::Leaves>(
          a, ui::PartResolverFor(state), ui::AssemblyResolverFor(state), to);
    work->errored = ErroredRoutesOf(state);
  }
  return work;
}

// The rest of it, from what was read alone: any thread. Stopped, its answer
// is none.
RouteReport RouteReportFrom(ReportWork& work,
                            const std::atomic<bool>* cancel = nullptr,
                            std::atomic<double>* fraction = nullptr) {
  // held over the samples first, then, when asked, advised at the failing
  const double held = work.directions ? 0.5 : 1.0;
  const auto tell = [&](double f) {
    if (fraction)
      fraction->store(f);
  };
  std::atomic<size_t> steps{0};
  const route::Progress progress{cancel, [&] {
                                   tell(held * static_cast<double>(++steps) /
                                        static_cast<double>(work.steps));
                                 }};
  std::vector<OverStudy>& over = work.over;
  RouteReport out;
  for (OverStudy& os : over) {
    os.motions = route::OverMotion(*os.work, progress);
    if (progress.Stop())
      return out;
  }
  MotionAdvice advice;
  if (work.directions && !over.empty())
    advice =
        AdviseOverMotion(work, cancel, [&](double f) { tell(held + 0.5 * f); });
  if (progress.Stop())
    return out;
  std::vector<route::PairGap> pairs;
  if (over.empty())
    pairs = route::PairGaps(
        work.pairs, work.which.size() == 1 ? work.which.front().route->id : 0);
  const std::optional<route::Neighbours> around =
      work.around ? std::optional<route::Neighbours>(*work.around)
                  : std::nullopt;
  const bool several = over.size() > 1;
  const auto driverKey = [&](auto& j, const OverStudy& os, double v) {
    if (os.rotation)
      j.driver_deg = angles::ToDegrees(v);
    else
      j.driver_mm = v;
  };
  {
    bool all = true;
    for (size_t k = 0; k < work.which.size(); k++) {
      if (progress.Stop())
        return out;
      const ReportWork::One& one = work.which[k];
      const Route* r = one.route;
      RouteRow full = one.full;
      RouteReportRow& row = out.routes.emplace_back();
      row.id = r->id;
      row.name = r->name;
      row.kind = full.kind;
      row.configuration = full.configuration;
      row.length_mm = full.length_mm;
      row.length_mode = full.length_mode;
      row.taut_mm = full.taut_mm;
      row.reach_mm = full.reach_mm;
      row.segments = std::move(full.segments);
      row.error = full.error;
      row.wires = std::move(full.wires);
      row.branches = std::move(full.branches);
      row.mass_g = full.mass_g;
      row.clearance_mm = full.clearance_mm;
      bool pass = r->error.empty() && r->solved != nullptr;
      std::vector<RouteCheck>& checks = row.checks;
      if (over.empty()) {
        if (r->solved)
          for (const route::Check& c : r->solved->checks) {
            if (c.name == "clearance" || c.name == "route_clearance")
              continue; // measured below: `clearance_to`'s bodies, and
                        // every pair of routes
            pass = pass && c.status != "fail";
            checks.push_back(CheckOf(c));
          }
        for (const route::Check& c : one.fits) {
          pass = pass && c.status != "fail";
          checks.push_back(CheckOf(c));
        }
        // the clearance it declares, where its parts stand now: the solve's
        // own measure (route::Field::Worst), narrowed to `clearance_to`'s
        // bodies when it names some
        if (r->solved && r->clearanceMm && one.section) {
          std::vector<route::Neighbours::Gap> nearest;
          const double horizon = *r->clearanceMm + route::kClearanceHorizonMm;
          const route::Neighbours::Gap g =
              around->Clearance(*r, *r->solved, one.res, horizon, &nearest);
          const route::Check c =
              route::ClearanceCheck(*r, g, *r->clearanceMm, horizon);
          pass = pass && c.status != "fail";
          checks.push_back(CheckOf(c));
          std::vector<RouteNearest> nj;
          for (const route::Neighbours::Gap& x : nearest)
            nj.push_back({x.body, x.gapMm, Xyz(x.at), x.inside});
          row.nearest = std::move(nj);
        }
        // its tightest pair with another route, either side of it
        if (r->solved)
          if (const std::optional<route::Check> c =
                  route::RouteClearanceCheck(*r, pairs)) {
            pass = pass && c->status != "fail";
            checks.push_back(CheckOf(*c));
          }
      } else {
        if (!several)
          row.study = over.front().id;
        // Each study's rows, then per check the worst of them, naming the
        // study it is in (route::WorseOverMotion, the rule a study's own
        // samples are judged by).
        std::vector<std::pair<route::Check, RouteCheck>> worst;
        std::vector<RoutePose> poses;
        bool moves = false;
        bool unchecked = false; // a study could not check it at all
        for (const OverStudy& os : over) {
          const route::RouteMotion& mo = os.motions[k];
          if (!mo.error.empty()) {
            pass = false;
            unchecked = true;
            row.error =
                several ? "study '" + os.name + "': " + mo.error : mo.error;
            break;
          }
          row.held = mo.held;
          row.held_length_mm = mo.heldLengthMm;
          moves = moves || mo.moves;
          for (const route::Check& c : mo.checks) {
            RouteCheck cj = CheckOf(c);
            if (c.sample >= 0 &&
                static_cast<size_t>(c.sample) < os.samples.size()) {
              cj.t = os.samples[static_cast<size_t>(c.sample)].t;
              driverKey(cj, os,
                        os.samples[static_cast<size_t>(c.sample)].value);
              cj.study = os.id;
            }
            bool placed = false;
            for (auto& [wc, wj] : worst)
              if (wc.name == c.name && wc.node == c.node && wc.span == c.span) {
                placed = true;
                if (route::WorseOverMotion(c, wc)) {
                  wc = c;
                  wj = std::move(cj);
                }
                break;
              }
            if (!placed)
              worst.emplace_back(c, std::move(cj));
          }
          for (const route::PoseRow& pr : mo.poses) {
            RoutePose& pj = poses.emplace_back();
            pj.sample = pr.index;
            pj.t = pr.t;
            pj.built = pr.built;
            pj.study = os.id;
            driverKey(pj, os, pr.driver);
            if (!pr.error.empty())
              pj.error = pr.error;
            if (pr.built) {
              pj.length_mm = pr.lengthMm;
              pj.min_radius_mm = pr.minRadiusMm;
            }
            if (pr.reachMm > 0.0) {
              pj.taut_mm = pr.tautMm;
              pj.reach_mm = pr.reachMm;
            }
            if (pr.clearanceMm) {
              pj.clearance_mm = *pr.clearanceMm;
              pj.nearest = pr.nearest;
            }
            if (pr.routeGapMm) {
              pj.route_gap_mm = *pr.routeGapMm;
              pj.nearest_route = pr.nearestRoute;
            }
            if (pr.steered > 0)
              pj.steered = pr.steered;
            if (!pr.turned.empty()) {
              std::vector<RoutePoseStop> stops;
              for (const route::SolvedNode& sn : pr.turned)
                stops.push_back(
                    {sn.id, Xyz(sn.z.value_or(glm::dvec3(0.0))), sn.turnedDeg});
              pj.nodes = std::move(stops);
            }
          }
        }
        if (!unchecked) {
          row.moves = moves;
          for (auto& [wc, wj] : worst) {
            pass = pass && wc.status != "fail";
            checks.push_back(std::move(wj));
          }
          row.poses = std::move(poses);
        }
      }
      if (work.centreline && r->solved) {
        std::vector<RouteCentreline> cl;
        for (const route::Solved::Branch& b : r->solved->branches) {
          RouteCentreline& c = cl.emplace_back();
          c.nodes = b.nodes;
          for (const glm::dvec3& q : b.samples)
            c.points_mm.push_back(Xyz(q));
        }
        row.centreline = std::move(cl);
      }
      if (work.directions)
        AdviseInto(work, advice, checks, k, row);
      row.pass = pass;
      all = all && pass;
    }
    out.pass = all;
    // the two routes nearest each other
    const route::PairGap* least = nullptr;
    for (const route::PairGap& pg : pairs)
      if (!least || pg.gap.gapMm < least->gap.gapMm)
        least = &pg;
    if (least) {
      RouteGap g;
      g.routes = {least->earlier, least->later};
      g.names = {least->earlierName, least->laterName};
      g.gap_mm = least->gap.gapMm;
      g.at_mm = Xyz(least->gap.at);
      g.limit_mm = least->limitMm;
      g.status = !least->limitMm                              ? "unchecked"
                 : least->gap.gapMm + 1e-9 >= *least->limitMm ? "pass"
                                                              : "fail";
      out.least_route_gap = std::move(g);
    }
    if (over.size() == 1)
      out.study = RouteReportStudy{over.front().id, over.front().name,
                                   over.front().samples.size()};
    if (several) {
      std::vector<RouteReportStudy>& all = out.studies.emplace();
      for (const OverStudy& os : over)
        all.push_back({os.id, os.name, os.samples.size()});
    }
    out.errored_routes = work.errored;
    return out;
  }
}

// What the report meshes, left to the thread that answers it: on copies of
// the bodies, which a worker may mesh beside the document's.
void MeshOnCopies(ReportWork& work) {
  const auto copies = std::make_shared<collide::ShapeCopies>();
  for (OverStudy& os : work.over)
    route::MeshOnCopies(*os.work, copies);
  if (work.around)
    work.around->MeshOnCopies(copies);
}

RouteReport RouteReportOf(ui::AppState& state, const json& params) {
  return RouteReportFrom(*ReadRouteReport(state, RpcParams(params)));
}

} // namespace

json RouteReportJson(ui::AppState& state, const json& params) {
  return Answer(RouteReportOf(state, params));
}

std::function<json(const std::atomic<bool>*, std::atomic<double>*)>
RouteReportTask(ui::AppState& state, const json& params) {
  const std::shared_ptr<ReportWork> work =
      ReadRouteReport(state, RpcParams(params));
  MeshOnCopies(*work);
  return
      [work](const std::atomic<bool>* cancel, std::atomic<double>* fraction) {
        return Answer(RouteReportFrom(*work, cancel, fraction));
      };
}

namespace {

RouteProblemRun ProblemRunOf(const Route& r, const route::Solved* s,
                             const std::string& why) {
  RouteProblemRun j;
  j.id = r.id;
  j.name = r.name;
  j.kind = route::KindName(r.kind);
  if (s == nullptr) {
    j.error = why;
    return j;
  }
  j.length_mm = s->lengthMm;
  j.min_radius_mm = s->minRadiusMm;
  j.checks.emplace();
  for (const route::Check& c : s->checks)
    j.checks->push_back(CheckOf(c));
  char digest[17];
  std::snprintf(digest, sizeof digest, "%016llx",
                static_cast<unsigned long long>(route::RunDigest(*s)));
  j.digest = digest;
  return j;
}

// What a job works out, off the frame: its answer. None once cancelled.
template <class T>
using RouteWork = std::function<std::optional<T>(const std::atomic<bool>*,
                                                 std::atomic<double>*)>;

// `routes`: one or more, each once.
std::vector<uint64_t> RouteIdsArg(const AssemblyDocument& a, const json& list,
                                  const std::string& what) {
  if (!list.is_array() || list.empty())
    throw std::runtime_error(what + ": `routes` names one route or more, by "
                                    "id or name");
  std::vector<uint64_t> ids;
  for (const json& v : list) {
    const Route& r = RouteArg(a, v);
    if (std::find(ids.begin(), ids.end(), r.id) != ids.end())
      throw std::runtime_error(what + ": route '" + r.name +
                               "' is named twice");
    ids.push_back(r.id);
  }
  return ids;
}

// export_route_problem, read off the documents and checked; the work meshes
// the bodies and writes the folder.
RouteWork<RouteProblemExport> ReadProblemExport(ui::AppState& state,
                                                const RpcParams& p) {
  const AssemblyDocument& a = ActiveAssembly(state);
  const json& list = p.at("routes");
  const auto path = p.at("path").get<std::string>();
  const double margin = p.value("margin_mm", 0.0);
  if (!(margin >= 0.0))
    throw std::runtime_error("export_route_problem: margin_mm is 0 or more");
  if (path.empty())
    throw std::runtime_error("export_route_problem: `path` is a folder");
  const std::vector<uint64_t> ids =
      RouteIdsArg(a, list, "export_route_problem");
  RouteProblemExport out;
  out.path = path;
  for (const uint64_t id : ids) {
    const Route& r = *a.FindRouteById(id);
    out.routes.push_back(ProblemRunOf(
        r, r.solved.get(), r.error.empty() ? "it has no run" : r.error));
  }
  auto read = std::make_shared<ui::RouteProblemRead>();
  std::string why;
  if (!read->Read(state, ids, [&](const auto&) { return margin; }, &why))
    throw std::runtime_error("export_route_problem: " + why);
  return
      [read, out, path](
          const std::atomic<bool>* cancel,
          std::atomic<double>*) mutable -> std::optional<RouteProblemExport> {
        const route::Problem problem = read->Finish();
        if (cancel != nullptr && cancel->load())
          return std::nullopt;
        std::string error;
        if (!DocumentIO::WriteRouteProblem(problem, path, &error))
          throw std::runtime_error(error);
        out.bodies = problem.bodies.size();
        out.other_routes = problem.others.size();
        return out;
      };
}

RouteWork<RouteProblemSolved> ReadProblemSolve(const RpcParams& p) {
  const auto path = p.at("path").get<std::string>();
  return [path](const std::atomic<bool>* cancel, std::atomic<double>* fraction)
             -> std::optional<RouteProblemSolved> {
    route::Problem problem;
    std::string error;
    if (!DocumentIO::ReadRouteProblem(path, problem, &error))
      throw std::runtime_error(error);
    RouteProblemSolved out;
    out.path = path;
    out.bodies = problem.bodies.size();
    out.other_routes = problem.others.size();
    std::vector<std::shared_ptr<const route::Solved>> solved(
        problem.routes.size());
    std::vector<std::string> why(problem.routes.size());
    const auto from = std::chrono::steady_clock::now();
    for (size_t i = 0; i < solved.size(); i++) {
      if (cancel != nullptr && cancel->load())
        return {};
      solved[i] = route::SolveProblem(problem, i, solved, &why[i]);
      if (fraction != nullptr)
        fraction->store(static_cast<double>(i + 1) / solved.size());
    }
    out.solve_ms = std::chrono::duration<double, std::milli>(
                       std::chrono::steady_clock::now() - from)
                       .count();
    for (size_t i = 0; i < solved.size(); i++)
      out.routes.push_back(
          ProblemRunOf(problem.routes[i].route, solved[i].get(), why[i]));
    return out;
  };
}

RouteTriedRun TriedRunOf(const route::ProposedRun& r) {
  RouteTriedRun j;
  j.clear = r.clear;
  if (!r.run) {
    j.error = r.why;
    return j;
  }
  j.length_mm = r.run->lengthMm;
  j.min_radius_mm = r.run->minRadiusMm;
  j.checks.emplace();
  for (const route::Check& c : r.run->checks)
    j.checks->push_back(CheckOf(c));
  for (const route::ProposedRun::Tight& t : r.tight) {
    RouteTight x{t.what, std::nullopt, t.valueMm, t.limitMm, Xyz(t.at)};
    if (!t.body.empty())
      x.body = t.body;
    j.tight.push_back(std::move(x));
  }
  return j;
}

RouteNodeRef NodeRefOf(const RouteNode& n) {
  RouteNodeRef j;
  if (!n.name.empty())
    j.name = n.name;
  std::optional<std::vector<uint64_t>> inner;
  if (!n.at.innerPath.empty())
    inner = n.at.innerPath;
  if (n.kind == RouteNodeKind::Stop) {
    j.stop = RouteStopRef{n.at.occurrenceId, inner, n.at.anchor.frameId,
                          std::nullopt, std::nullopt};
    if (n.swivelDeg > 0.0)
      j.stop->swivel_deg = n.swivelDeg;
    if (!n.about.empty())
      j.stop->about = n.about;
  } else {
    j.via = RouteViaRef{n.at.occurrenceId, inner, Xyz(n.pointMm), std::nullopt};
    if (n.radiusMm > 0.0)
      j.via->radius_mm = n.radiusMm;
  }
  return j;
}

RouteWork<RouteProposals> ReadPropose(ui::AppState& state, const RpcParams& p) {
  const AssemblyDocument& a = ActiveAssembly(state);
  const json& list = p.at("routes");
  route::ProposeLimits limits;
  if (p.contains("max_vias")) {
    limits.vias = IntParam(p.at("max_vias"), "max_vias", 1);
  }
  if (p.contains("budget_s")) {
    limits.seconds = p.at("budget_s").get<double>();
    if (!(limits.seconds > 0.0 && std::isfinite(limits.seconds)))
      throw std::runtime_error("propose_route: budget_s is above 0");
  }
  const std::vector<uint64_t> ids = RouteIdsArg(a, list, "propose_route");
  for (const uint64_t id : ids)
    if (const std::string why = route::ProposeRefusal(*a.FindRouteById(id));
        !why.empty())
      throw std::runtime_error("propose_route: " + why);
  auto read = std::make_shared<ui::RouteProblemRead>();
  std::string why;
  if (!read->Read(state, ids, route::ProposeMarginMm, &why))
    throw std::runtime_error("propose_route: " + why);
  return [read, limits](
             const std::atomic<bool>* cancel,
             std::atomic<double>* fraction) -> std::optional<RouteProposals> {
    const route::Problem problem = read->Finish();
    const std::vector<route::Proposal> got =
        route::ProposePaths(problem, limits, cancel, fraction);
    if (got.empty())
      return {};
    RouteProposals out;
    for (size_t i = 0; i < got.size(); i++) {
      const route::Proposal& g = got[i];
      const Route& r = problem.routes[i].route;
      RouteProposalRow j;
      j.route = r.id;
      j.name = r.name;
      j.status = g.status;
      for (size_t k = 0; k < g.nodes.size(); k++) {
        j.nodes.push_back(NodeRefOf(g.nodes[k]));
        if (g.nodes[k].kind == RouteNodeKind::Via)
          j.vias_at_mm.push_back(Xyz(g.at[k]));
      }
      j.vias_now = static_cast<size_t>(
          std::count_if(r.nodes.begin(), r.nodes.end(), [](const RouteNode& n) {
            return n.kind == RouteNodeKind::Via;
          }));
      j.run = TriedRunOf(g.best);
      j.without_vias = TriedRunOf(g.local);
      for (const route::Proposal::Block& b : g.blocked)
        j.blocked.push_back(
            {b.from, b.to, b.body, Xyz(b.at), b.gapMm, b.needMm});
      j.crowds = g.crowds;
      j.cell_mm = g.cellMm;
      j.solves = g.solves;
      if (!g.stopped.empty())
        j.stopped = g.stopped;
      out.routes.push_back(std::move(j));
    }
    return out;
  };
}

constexpr const char* kProblemKind = "route_problem";
constexpr const char* kProposeKind = "route_propose";

// The calls whose whole answer is worked out by a RouteWork, on a job of
// this kind.
using WorkAnswer =
    std::function<json(const std::atomic<bool>*, std::atomic<double>*)>;
struct RouteWorkRow {
  const char* kind;
  const char* label;
  // the call read and checked: what answers it, a null once cancelled
  WorkAnswer (*read)(ui::AppState& state, const RpcParams& p);
};
template <class T> WorkAnswer Answering(RouteWork<T> work) {
  return [work = std::move(work)](const std::atomic<bool>* cancel,
                                  std::atomic<double>* fraction) {
    const std::optional<T> out = work(cancel, fraction);
    return out ? Answer(*out) : json();
  };
}
const RouteWorkRow* RouteWorkOf(const std::string& m) {
  static const std::map<std::string, RouteWorkRow> rows{
      {"export_route_problem",
       {kProblemKind, "Writing a routing problem",
        [](ui::AppState& s, const RpcParams& p) {
          return Answering(ReadProblemExport(s, p));
        }}},
      {"solve_route_problem",
       {kProblemKind, "Solving a routing problem",
        [](ui::AppState&, const RpcParams& p) {
          return Answering(ReadProblemSolve(p));
        }}},
      {"propose_route",
       {kProposeKind, "Looking for a clear path",
        [](ui::AppState& s, const RpcParams& p) {
          return Answering(ReadPropose(s, p));
        }}},
  };
  const auto it = rows.find(m);
  return it == rows.end() ? nullptr : &it->second;
}

// A route_report or route_clip_sites parked on its job: answered when it
// lands (docs/architecture.md#requests-that-wait).
class RouteWait : public Parking {
public:
  struct Run {
    std::string method;
    bool done = false, cancelled = false;
    std::string error;
    json answer;
  };
  explicit RouteWait(std::shared_ptr<Run> run) : m_run(std::move(run)) {}
  Next Poll(ui::AppState&, const RpcParams&, json& answer) override {
    if (!m_run->done)
      return Next::Wait;
    if (m_run->cancelled)
      throw std::runtime_error(m_run->method +
                               " was cancelled (cancel_background_job): "
                               "nothing was answered");
    if (!m_run->error.empty())
      throw std::runtime_error(m_run->method + ": " + m_run->error);
    answer = std::move(m_run->answer);
    return Next::Answer;
  }
  std::string Waiting(const ui::AppState&) const override {
    return "its " + m_run->method + " job";
  }

private:
  std::shared_ptr<Run> m_run;
};

// The route and opening edits whose solve runs on a route_edit job
// (docs/assemblies/routing.md#route-edits-off-the-frame); clip_route's
// follows its sites' job.
bool IsRouteEdit(const std::string& m) {
  return m == "add_route" || m == "set_route" || m == "set_route_wires" ||
         m == "insert_route_node" || m == "clip_route" || m == "add_opening" ||
         m == "set_opening" || m == "remove_opening";
}

// The edits whose routes were solved, by method and params, as their calls
// are dispatched again: filed by RouteEditWait, taken by the handler. One
// whose caller is gone is never taken: the oldest goes.
std::deque<std::tuple<std::string, json, ui::RouteEditOutcome>> g_landedEdits;

void FileLandedEdit(const std::string& m, const json& params,
                    const ui::RouteEditOutcome& out) {
  g_landedEdits.emplace_back(m, params, out);
  if (g_landedEdits.size() > 8)
    g_landedEdits.pop_front();
}

std::optional<ui::RouteEditOutcome> TakeLandedEdit(const std::string& m,
                                                   const json& params) {
  if (!IsRouteEdit(m))
    return std::nullopt;
  for (auto it = g_landedEdits.begin(); it != g_landedEdits.end(); ++it)
    if (std::get<0>(*it) == m && std::get<1>(*it) == params) {
      ui::RouteEditOutcome out = std::move(std::get<2>(*it));
      g_landedEdits.erase(it);
      return out;
    }
  return std::nullopt;
}

// A route edit on its route_edit job: its handler is run again once the
// routes it solves are solved.
class RouteEditWait : public Parking {
public:
  struct Run {
    bool done = false;
    ui::RouteEditOutcome out;
  };
  RouteEditWait(std::string method, std::shared_ptr<Run> run)
      : m_method(std::move(method)), m_run(std::move(run)) {}
  Next Poll(ui::AppState&, const RpcParams& p, json&) override {
    if (!m_run->done)
      return Next::Wait;
    if (m_run->out.cancelled)
      throw std::runtime_error(m_method +
                               " was cancelled (cancel_background_job): "
                               "nothing was changed");
    if (!m_run->out.error.empty())
      throw std::runtime_error(m_method + ": " + m_run->out.error);
    FileLandedEdit(m_method, p.raw_view(), m_run->out);
    return Next::Dispatch;
  }
  std::string Waiting(const ui::AppState&) const override {
    return "its route_edit job";
  }

private:
  std::string m_method;
  std::shared_ptr<Run> m_run;
};

// The plans of the clip_route calls being resumed, by their params: filed by
// ClipWait as it hands a call back to its handler, and taken there. One
// whose caller is gone is never taken: the oldest goes.
std::deque<std::pair<json, std::shared_ptr<const ui::ClipPlan>>> g_clipPlans;

std::shared_ptr<const ui::ClipPlan> TakeClipPlan(const json& params) {
  for (auto it = g_clipPlans.begin(); it != g_clipPlans.end(); ++it)
    if (it->first == params) {
      std::shared_ptr<const ui::ClipPlan> plan = std::move(it->second);
      g_clipPlans.erase(it);
      return plan;
    }
  return nullptr;
}

// A clip_route on its job: its sites worked out off the frame, then its
// handler run, which places them as any edit is made.
class ClipWait : public Parking {
public:
  struct Run {
    bool done = false;
    ui::ClipPlanOutcome out;
    // then the run with its new stops, solved on a route_edit job
    // (docs/assemblies/routing.md#route-edits-off-the-frame)
    std::shared_ptr<RouteEditWait::Run> solve;
  };
  explicit ClipWait(std::shared_ptr<Run> run) : m_run(std::move(run)) {}
  Next Poll(ui::AppState& state, const RpcParams& p, json&) override {
    if (!m_run->done)
      return Next::Wait;
    if (m_run->out.cancelled)
      throw std::runtime_error("clip_route was cancelled "
                               "(cancel_background_job): nothing was placed");
    if (!m_run->out.error.empty())
      throw std::runtime_error("clip_route: " + m_run->out.error);
    std::shared_ptr<const ui::ClipPlan> plan = m_run->out.plan;
    if (!m_run->solve && !ui::ClipPlanIsDry(*plan)) {
      // The edit tried, and its solve started: the call waits again.
      auto solve = std::make_shared<RouteEditWait::Run>();
      const auto trial = [plan](ui::AppState& st) {
        std::vector<ui::ClipPlaced> out;
        std::string why;
        if (!ui::PlaceClips(st, *plan, out, &why))
          throw std::runtime_error(why);
      };
      if (ui::StartRouteEdit(
              state, trial, "clip_route",
              [solve](ui::AppState&, const ui::RouteEditOutcome& o) {
                solve->out = o;
                solve->done = true;
              },
              state.rpcConnection) != 0) {
        m_run->solve = std::move(solve);
        return Next::Wait;
      }
    }
    if (m_run->solve) {
      const ui::RouteEditOutcome& o = m_run->solve->out;
      if (!m_run->solve->done)
        return Next::Wait;
      if (o.cancelled)
        throw std::runtime_error("clip_route was cancelled "
                                 "(cancel_background_job): nothing was "
                                 "placed");
      if (!o.error.empty())
        throw std::runtime_error("clip_route: " + o.error);
      // its trial moved the stamp the plan was read at, and the edit lands
      // only where the trial left the documents
      ui::RestampClipPlan(*plan, o.stamp);
      FileLandedEdit("clip_route", p.raw_view(), o);
    }
    g_clipPlans.emplace_back(p.raw_view(), plan);
    if (g_clipPlans.size() > 8)
      g_clipPlans.pop_front();
    return Next::Dispatch;
  }
  std::string Waiting(const ui::AppState&) const override {
    return m_run->solve ? "its route_edit job" : "its clip_route job";
  }

private:
  std::shared_ptr<Run> m_run;
};

std::optional<json> HandleRoutingBody(ui::AppState& state, const std::string& m,
                                      const RpcParams& p);

// The edit's handler run as a trial, and its routes solved on a job;
// nullptr leaves the call to its handler, in place.
std::unique_ptr<Parking>
ParkRouteEdit(ui::AppState& state, const std::string& m, const RpcParams& p) {
  auto run = std::make_shared<RouteEditWait::Run>();
  const json params = p.raw_view();
  const auto trial = [&](ui::AppState& st) {
    const RpcParams copy(params);
    (void)HandleRoutingBody(st, m, copy);
    if (!copy.UnknownKeys().empty())
      throw std::runtime_error("unknown keys"); // the server refuses it
  };
  if (ui::StartRouteEdit(
          state, trial, m,
          [run](ui::AppState&, const ui::RouteEditOutcome& o) {
            run->out = o;
            run->done = true;
          },
          state.rpcConnection) == 0)
    return nullptr;
  return std::make_unique<RouteEditWait>(m, std::move(run));
}

// What route_report reads of its params.
void ReadReportKeys(const RpcParams& p) {
  for (const char* k : {"route", "study", "studies", "centreline",
                        "clearance_to", "directions"})
    (void)p.contains(k); // read by ReadRouteReport, from the same params
}

void StartRouteReport(ui::AppState& state, std::shared_ptr<ReportWork> work,
                      std::shared_ptr<RouteWait::Run> run) {
  MeshOnCopies(*work);
  auto bg = std::make_unique<ui::BackgroundJob>();
  bg->kind = "route_report";
  bg->label =
      work->which.size() == 1
          ? "Checking route '" + work->which.front().route->name + "'"
          : "Checking " + std::to_string(work->which.size()) + " routes";
  if (work->over.size() == 1)
    bg->label += " over '" + work->over.front().name + "'";
  else if (!work->over.empty())
    bg->label +=
        " over " + std::to_string(work->over.size()) + " motion studies";
  bg->cancellable = true;
  bg->owner = state.rpcConnection;
  ui::BackgroundJob* raw = bg.get();
  auto out = std::make_shared<RouteReport>();
  // (the bar follows the samples held, which its workers count)
  bg->thread = std::thread([work, out, raw]() {
    ArmOccSignalHandlers();
    try {
      *out = RouteReportFrom(*work, &raw->cancel, &raw->fraction);
    } catch (const std::exception& e) {
      raw->error = e.what();
    } catch (const Standard_Failure& e) {
      raw->error = e.GetMessageString();
    }
    raw->done.store(true); // last
  });
  bg->finish = [out, run, raw](ui::AppState&) {
    run->cancelled = raw->cancel.load();
    run->error = raw->error;
    if (!run->cancelled && run->error.empty())
      run->answer = Answer(*out);
    run->done = true;
    return true;
  };
  ui::StartBackgroundJob(state, std::move(bg));
}

void StartRouteWork(ui::AppState& state, const RouteWorkRow& row,
                    WorkAnswer work, std::shared_ptr<RouteWait::Run> run) {
  auto bg = std::make_unique<ui::BackgroundJob>();
  bg->kind = row.kind;
  bg->label = row.label;
  bg->cancellable = true;
  bg->owner = state.rpcConnection;
  ui::BackgroundJob* raw = bg.get();
  auto out = std::make_shared<json>();
  bg->thread = std::thread([work = std::move(work), out, raw]() {
    ArmOccSignalHandlers();
    ui::HoldForTest(raw->cancel);
    try {
      if (!raw->cancel.load())
        *out = work(&raw->cancel, &raw->fraction);
    } catch (const std::exception& e) {
      raw->error = e.what();
    } catch (const Standard_Failure& e) {
      raw->error = e.GetMessageString();
    }
    raw->done.store(true); // last
  });
  bg->finish = [out, run, raw](ui::AppState&) {
    run->error = raw->error;
    // (a cancel that came too late lets the answer stand: it is whole)
    run->cancelled = run->error.empty() && out->is_null();
    run->answer = std::move(*out);
    run->done = true;
    return true;
  };
  ui::StartBackgroundJob(state, std::move(bg));
}

// clip_route's sites found on a job; nullptr leaves the call to its
// handler, which refuses it in its own words.
std::unique_ptr<Parking> ParkClipRoute(ui::AppState& state,
                                       const RpcParams& p) {
  const ui::ClipRouteAsk ask = ClipRouteArg(state, p);
  if (!p.UnknownKeys().empty())
    return nullptr; // refused by the server, against what was read
  auto run = std::make_shared<ClipWait::Run>();
  std::string why;
  if (ui::StartClipPlan(
          state, ask,
          [run](ui::AppState&, const ui::ClipPlanOutcome& o) {
            run->out = o;
            run->done = true;
          },
          &why, state.rpcConnection) == 0)
    return nullptr;
  return std::make_unique<ClipWait>(std::move(run));
}

} // namespace

std::unique_ptr<Parking> ParkRoutingRequest(ui::AppState& state,
                                            const std::string& m,
                                            const RpcParams& p) {
  if (const RouteWorkRow* row = RouteWorkOf(m)) {
    try {
      auto run = std::make_shared<RouteWait::Run>();
      run->method = m;
      WorkAnswer work = row->read(state, p);
      if (!p.UnknownKeys().empty())
        return nullptr;
      StartRouteWork(state, *row, std::move(work), run);
      return std::make_unique<RouteWait>(std::move(run));
    } catch (...) {
      return nullptr; // the handler refuses it, in its own words
    }
  }
  if ((m != "route_report" && m != "route_clip_sites" && !IsRouteEdit(m)) ||
      !state.assembly)
    return nullptr;
  try {
    if (m == "clip_route")
      return ParkClipRoute(state, p);
    if (IsRouteEdit(m))
      return ParkRouteEdit(state, m, p);
    // Read and checked on the frame, so a refused call starts no job.
    auto run = std::make_shared<RouteWait::Run>();
    run->method = m;
    if (m != "route_clip_sites") {
      ReadReportKeys(p);
      if (!p.UnknownKeys().empty())
        return nullptr; // refused by the server, against what was read
      const std::shared_ptr<ReportWork> work =
          ReadRouteReport(state, RpcParams(p.raw_view()));
      StartRouteReport(state, work, run);
      return std::make_unique<RouteWait>(std::move(run));
    }
    const auto [ask, rejected] = ClipSearchArg(state, p);
    if (!p.UnknownKeys().empty())
      return nullptr;
    std::string why;
    if (ui::StartClipSiteSearch(
            state, ask,
            [run, ask, rejected](ui::AppState&, const ui::ClipSitesOutcome& o) {
              run->cancelled = o.cancelled;
              run->error = o.error;
              if (!o.cancelled && o.error.empty())
                run->answer =
                    Answer(ClipSitesOf(ask, o.sites, o.clip, rejected));
              run->done = true;
            },
            &why, state.rpcConnection) == 0)
      return nullptr; // the handler refuses it, in its own words
    return std::make_unique<RouteWait>(std::move(run));
  } catch (...) {
    return nullptr; // the handler refuses it, in its own words
  }
}

namespace {

std::optional<json> HandleRoutingBody(ui::AppState& state, const std::string& m,
                                      const RpcParams& p) {
  if (m == "export_route_problem") {
    const RouteProblemExport out =
        *ReadProblemExport(state, p)(nullptr, nullptr);
    return Answer(out);
  }
  if (m == "solve_route_problem") {
    const RouteProblemSolved out = *ReadProblemSolve(p)(nullptr, nullptr);
    return Answer(out);
  }
  if (m == "propose_route") {
    const RouteProposals out = *ReadPropose(state, p)(nullptr, nullptr);
    return Answer(out);
  }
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
    RouteTypes out;
    for (const std::vector<route::RouteType>* list :
         {&route::BuiltInTypes(),
          const_cast<const std::vector<route::RouteType>*>(
              &state.projectRouteTypes)})
      for (const route::RouteType& t : *list) {
        if (kind && route::TypeKindName(t) != *kind)
          continue;
        if (bore && t.odMm > *bore + 1e-9)
          continue;
        out.types.push_back(TypeRowOf(t));
      }
    return remote::Answer(out);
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
    return remote::Answer(RouteTypeAdded{
        t.name, route::BuiltInTypes().size() + state.projectRouteTypes.size()});
  }
  if (m == "list_routes") {
    AssemblyDocument& a = ActiveAssembly(state);
    RouteList out;
    for (const Route& r : a.GetRoutes())
      out.routes.push_back(RouteRowOf(state, a, r));
    out.errored_routes = ErroredRoutesOf(state);
    return remote::Answer(out);
  }
  if (m == "add_route" && p.contains("mirror_of")) {
    AssemblyDocument& a = ActiveAssembly(state);
    const json& given = p.raw_view();
    for (const auto& [key, value] : given.items())
      if (key != "mirror_of" && key != "name")
        throw std::runtime_error(
            "add_route: `mirror_of` takes the source's whole definition; "
            "drop `" +
            key + "` (it takes mirror_of and name)");
    const json& mo = p.at("mirror_of");
    if (!mo.is_object() || !mo.contains("route") || !mo.contains("plane"))
      throw std::runtime_error(
          "add_route: mirror_of is {route, plane}: the route to reflect and "
          "the plane to reflect it about");
    for (const auto& [key, value] : mo.items())
      if (key != "route" && key != "plane")
        throw std::runtime_error("add_route: mirror_of: unknown key '" + key +
                                 "' (it takes route, plane)");
    const Route& src = RouteArg(a, mo.at("route"));
    Route r;
    r.mirrorOf = Route::Mirror{src.id, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};
    const json& pl = mo.at("plane");
    if (pl.is_string()) {
      const std::string name = pl.get<std::string>();
      if (name == "XY")
        r.mirrorOf->normal = {0, 0, 1};
      else if (name == "XZ")
        r.mirrorOf->normal = {0, 1, 0};
      else if (name == "YZ")
        r.mirrorOf->normal = {1, 0, 0};
      else
        throw std::runtime_error("add_route: mirror_of.plane: unknown plane '" +
                                 name +
                                 "' (accepted: \"XY\", \"XZ\", \"YZ\", "
                                 "or {origin_mm, normal})");
    } else if (pl.is_object()) {
      for (const auto& [key, value] : pl.items())
        if (key != "origin_mm" && key != "normal")
          throw std::runtime_error("add_route: mirror_of.plane: unknown key '" +
                                   key + "' (it takes origin_mm, normal)");
      if (!pl.contains("normal"))
        throw std::runtime_error("add_route: mirror_of.plane needs `normal`");
      r.mirrorOf->normal =
          remote::Vec3Param(pl.at("normal"), "mirror_of.plane.normal");
      if (!(glm::length(r.mirrorOf->normal) > 1e-12))
        throw std::runtime_error(
            "add_route: mirror_of.plane.normal is zero: no plane");
      if (pl.contains("origin_mm"))
        r.mirrorOf->originMm =
            remote::Vec3Param(pl.at("origin_mm"), "mirror_of.plane.origin_mm");
    } else {
      throw std::runtime_error("add_route: mirror_of.plane is \"XY\", "
                               "\"XZ\", \"YZ\" or {origin_mm, normal}");
    }
    if (src.mirrorOf)
      throw std::runtime_error("add_route: '" + src.name +
                               "' is itself the other hand of a route: "
                               "mirror its source");
    r.name = p.value("name", src.name + " (mirrored)");
    std::string why;
    if (!route::DeriveMirror(a, r, ui::PartResolverFor(state),
                             ui::AssemblyResolverFor(state), &why))
      throw std::runtime_error("add_route: mirror of '" + src.name +
                               "': " + why);
    const uint64_t id = ui::AddRoute(state, std::move(r), &why);
    if (id == 0)
      throw std::runtime_error("add_route: " + why);
    return remote::Answer(RouteAnswerOf(state, id));
  }
  if (m == "add_route") {
    // Without mirror_of (the branch above) a route is stated in full.
    if (!p.contains("kind") || !p.contains("nodes"))
      throw std::runtime_error(
          "add_route needs `kind` and `nodes` -- or `mirror_of` {route, "
          "plane} for the other hand of a route");
    AssemblyDocument& a = ActiveAssembly(state);
    Route r;
    r.kind = KindArg(p.at("kind"));
    r.nodes = NodesArg(state, a, p.at("nodes"));
    ReadRouteFields(p, r, true);
    ReadBundles(p, a, r);
    std::string why;
    const uint64_t id = ui::AddRoute(state, std::move(r), &why);
    if (id == 0)
      throw std::runtime_error("add_route: " + why);
    return remote::Answer(RouteAnswerOf(state, id));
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
    ReadBundles(p, a, r);
    if (p.contains("nodes")) {
      // `segments`, `spans` and `wires` beside `nodes` number them 1, 2, ...
      // in its order; what the route keeps names them by the ids they had.
      const auto ids = KeptNodeIds(RouteArg(a, p.at("route")).nodes, r.nodes);
      for (RouteNode& n : r.nodes)
        n.id = ids.at(n.id);
      for (auto& [from, to] : r.segments) {
        from = ids.at(from);
        to = ids.at(to);
      }
      if (p.contains("spans"))
        for (RouteSpan& x : r.spans) {
          x.from = ids.at(x.from);
          x.to = ids.at(x.to);
        }
      if (p.contains("wires"))
        for (RouteWire& x : r.wires) {
          x.from = ids.at(x.from);
          x.to = ids.at(x.to);
        }
    }
    // New nodes keep the route's stated spans (by node id); one they no
    // longer fit is refused, not dropped.
    if (p.contains("nodes") && !p.contains("spans") && !r.spans.empty())
      if (const std::string why = route::ShapeRefusal(r);
          why.rfind("spans[", 0) == 0)
        throw std::runtime_error(
            "set_route: the route's stated `spans` do not fit the new "
            "`nodes`: " +
            why + " -- give `spans` with the nodes (`spans: []` drops them)");
    std::string why;
    if (!ui::SetRoute(state, id, std::move(r), &why))
      throw std::runtime_error("set_route: " + why);
    return remote::Answer(RouteAnswerOf(state, id));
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
    return remote::Answer(RouteAnswerOf(state, id));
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
    return remote::Answer(
        RouteCutList{path, static_cast<int>(s.section.wires.size())});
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
    RouteNodeInserted out;
    static_cast<RouteAnswer&>(out) = RouteAnswerOf(state, id);
    out.node = nid;
    return remote::Answer(out);
  }
  if (m == "route_report") {
    // rpc-params: route, study, studies, centreline, clearance_to, directions
    ReadReportKeys(p);
    return remote::Answer(RouteReportOf(state, p.raw_view()));
  }
  if (m == "route_clip_sites") {
    const auto [ask, rejected] = ClipSearchArg(state, p);
    route::Sites sites;
    std::string why;
    if (!ui::FindRouteClipSites(state, ask, sites, &why))
      throw std::runtime_error("route_clip_sites: " + why);
    route::ClipShape clip;
    if (ask.clip)
      (void)ui::ReadClipShape(state, *ask.clip, clip);
    else {
      clip.reachMm = *ask.reachMm;
      clip.widthMm = *ask.widthMm;
    }
    return remote::Answer(ClipSitesOf(ask, sites, clip, rejected));
  }
  if (m == "clip_route") {
    const ui::ClipRouteAsk ask = ClipRouteArg(state, p);
    std::vector<ui::ClipPlaced> placed;
    std::string why;
    // Back from its job (ClipWait): the sites are found, what is left is
    // the edit.
    const std::shared_ptr<const ui::ClipPlan> plan = TakeClipPlan(p.raw_view());
    if (!(plan ? ui::PlaceClips(state, *plan, placed, &why)
               : ui::ClipRoute(state, ask, placed, &why)))
      throw std::runtime_error("clip_route: " + why);
    RouteClipped out;
    static_cast<RouteAnswer&>(out) = RouteAnswerOf(state, ask.search.route);
    out.dry_run = ask.dryRun;
    for (const ui::ClipPlaced& c : placed) {
      RouteClipPlaced& cj = out.clips.emplace_back();
      cj.at_mm = Xyz(c.atMm);
      cj.s_mm = c.sMm;
      cj.on = c.on;
      cj.stand_off_mm = c.standOffMm;
      cj.position_mm = Xyz(glm::dvec3(c.clipAt[3]));
      if (c.clip != 0) {
        cj.occurrence = c.clip;
        cj.node = c.node;
        cj.mates = c.mates;
      }
      if (c.spacer != 0)
        cj.spacer = c.spacer;
      if (!c.fasteners.empty())
        cj.fasteners = c.fasteners;
    }
    return remote::Answer(out);
  }
  if (m == "list_openings") {
    AssemblyDocument& a = ActiveAssembly(state);
    OpeningList out;
    for (Opening& o : a.GetOpenings())
      out.openings.push_back(OpeningRowOf(state, a, o));
    out.errored_openings = ErroredOpeningsOf(state);
    return remote::Answer(out);
  }
  if (m == "add_opening") {
    AssemblyDocument& a = ActiveAssembly(state);
    Opening o;
    ReadPanel(a, p.at("panel"), o);
    ReadThrough(a, p.at("through"), o);
    ReadOpeningFields(a, p, o);
    std::string why;
    const uint64_t id = ui::AddOpening(state, std::move(o), &why);
    if (id == 0)
      throw std::runtime_error("add_opening: " + why);
    return remote::Answer(OpeningAnswerOf(state, id));
  }
  if (m == "set_opening") {
    AssemblyDocument& a = ActiveAssembly(state);
    Opening o = OpeningArg(a, p.at("opening"));
    const uint64_t id = o.id;
    o.error.clear();
    o.solvedKey = 0;
    o.report = nullptr;
    if (p.contains("panel"))
      ReadPanel(a, p.at("panel"), o);
    if (p.contains("through"))
      ReadThrough(a, p.at("through"), o);
    ReadOpeningFields(a, p, o);
    std::string why;
    if (!ui::SetOpening(state, id, std::move(o), &why))
      throw std::runtime_error("set_opening: " + why);
    return remote::Answer(OpeningAnswerOf(state, id));
  }
  if (m == "remove_opening") {
    AssemblyDocument& a = ActiveAssembly(state);
    const uint64_t id = OpeningArg(a, p.at("opening")).id;
    std::string why;
    if (!ui::RemoveOpening(state, id, &why))
      throw std::runtime_error("remove_opening: " + why);
    return remote::Answer(OpeningRemoved{id, ErroredOpeningsOf(state)});
  }
  if (m == "remove_route") {
    AssemblyDocument& a = ActiveAssembly(state);
    const uint64_t id = RouteArg(a, p.at("route")).id;
    std::string why;
    if (!ui::RemoveRoute(state, id, &why))
      throw std::runtime_error("remove_route: " + why);
    return remote::Answer(RouteRemoved{id});
  }
  return std::nullopt;
}

} // namespace

std::optional<json> HandleRoutingRpc(ui::AppState& state, const std::string& m,
                                     const RpcParams& p) {
  // Back from its route_edit job (RouteEditWait): the edit lands only on
  // the documents its trial left, and every solve in it is in the store.
  if (std::optional<ui::RouteEditOutcome> landed =
          TakeLandedEdit(m, p.raw_view())) {
    if (!ui::RouteEditCurrent(state, *landed)) {
      if (m == "clip_route") // its sites go with it, not to a later call
        (void)TakeClipPlan(p.raw_view());
      throw std::runtime_error(m + ": " + ui::kRouteEditOvertaken);
    }
    const ui::LandingRouteEdit landing(*landed);
    return HandleRoutingBody(state, m, p);
  }
  return HandleRoutingBody(state, m, p);
}

} // namespace remote
