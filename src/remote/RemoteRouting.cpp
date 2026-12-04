// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RemoteRouting.h"

#include "cad/CADMaterials.h"
#include "core/DatumFrame.h"
#include "core/Document.h"
#include "core/Route.h"
#include "core/RouteSolve.h"
#include "core/features/FrameFeature.h"
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/RouteActions.h"
#include "ui/VariableActions.h"

#include <algorithm>
#include <cmath>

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
     "hard line's corner); either takes `name`. The section: `type`, a "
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
     "clip_off_straight (rigid), clip_spacing, does_not_reach; a check "
     "that fails is a finding, not an error), with errored_routes. Not in a "
     "batch: it makes a tab.",
     "kind:@route_kinds, nodes:object[], name?:string, "
     "type?:string, od_mm?:number>0, wall_mm?:number>=0, "
     "min_bend_radius_mm?:number>0, min_bend_ratio?:number>0, "
     "former_radius_mm?:number>0, kg_per_m?:number>0, material?:string, "
     "slack_pct?:number>=0, fixed_length_mm?:number>0, "
     "max_unsupported_mm?:number>0",
     NotInBatch,
     "id:int, name:string, kind:string, nodes:object[], part_id:int, "
     "occurrence:int, configuration:string, diameter_mm:number, "
     "wall_mm:number, min_bend_radius_mm:number, length_mm?:number, "
     "former_radius_mm?:number, min_radius_mm?:number, bends?:object[], "
     "checks?:object[], type?:string, section?:object, error?:string, "
     "length_mode?:string, segments?:object[], slack_pct?:number, "
     "fixed_length_mm?:number, max_unsupported_mm?:number, "
     "errored_routes:object[]"},
    {"set_route",
     "Change route `route` (id or name): any of add_route's fields. "
     "`nodes` replaces the whole list; `type`, or any section number, "
     "replaces the whole section (a section stated in full, as add_route "
     "takes it). Refused, changing nothing, when the route would not "
     "build. `slack_pct` or `fixed_length_mm` replaces the length mode "
     "(slack_pct 0: taut). Returns the route, as add_route does.",
     "route:int|string, kind?:@route_kinds, nodes?:object[], "
     "name?:string, type?:string, od_mm?:number>0, wall_mm?:number>=0, "
     "min_bend_radius_mm?:number>0, min_bend_ratio?:number>0, "
     "former_radius_mm?:number>0, kg_per_m?:number>0, material?:string, "
     "slack_pct?:number>=0, fixed_length_mm?:number>0, "
     "max_unsupported_mm?:number>0",
     NoFlags,
     "id:int, name:string, kind:string, nodes:object[], part_id:int, "
     "occurrence:int, configuration:string, diameter_mm:number, "
     "wall_mm:number, min_bend_radius_mm:number, length_mm?:number, "
     "former_radius_mm?:number, min_radius_mm?:number, bends?:object[], "
     "checks?:object[], type?:string, section?:object, error?:string, "
     "length_mode?:string, segments?:object[], slack_pct?:number, "
     "fixed_length_mm?:number, max_unsupported_mm?:number, "
     "errored_routes:object[]"},
    {"insert_route_node",
     "Insert a node into route `route` (id or name): `node` in add_route's "
     "node form ({stop: ...} or {via: ...}, name?), after the node whose id "
     "is `after`, or -- without it -- where it falls along the solved run "
     "(the nearest point of the centreline, by arc length; the ends stay "
     "the ends): a clip dropped on a hose. Refused, changing nothing, when "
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
     "pass|fail|unchecked, value, limit, node?, at_mm?, note} -- "
     "bend_radius, fit, clip_off_straight (rigid), clip_spacing (with "
     "max_unsupported_mm), does_not_reach (with fixed_length_mm) -- its "
     "length_mm, length_mode and segments {from, to, length_mm, taut_mm, "
     "min_radius_mm, tightest_at_mm?}, `configuration`, `error`. Over a "
     "motion study (`study`) arrives with R4 (docs/plans/routing.md).",
     "route?:int|string", Deferrable,
     "routes:{id:int, name:string, kind:string, pass:bool, "
     "checks:object[], length_mm?:number, length_mode?:string, "
     "segments?:object[], configuration:string, error?:string}[], "
     "pass:bool, errored_routes:object[]"},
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
     "length_mm?:number, checks?:object[], part_id:int, occurrence:int, "
     "configuration:string, error?:string, type?:string, "
     "section?:object, bends?:object[], diameter_mm:number, "
     "wall_mm:number, former_radius_mm?:number, min_radius_mm?:number, "
     "min_bend_radius_mm:number}[], errored_routes:object[]"},
    {"list_route_types",
     "The route-type library (docs/assemblies/routing.md#route-types): the "
     "built-in entries, each with the datasheet it came from (`source`, "
     "and `verified`: whether its numbers were read off that sheet), then "
     "the project's own (add_route_type). `kind` narrows to hose, cable or "
     "rigid; `fits_bore_mm` to the entries whose outside diameter passes a "
     "bore of that size.",
     "kind?:@route_kinds, fits_bore_mm?:number>0", Deferrable,
     "types:{name:string, kind:string, od_mm:number, wall_mm?:number, "
     "min_bend_radius_mm?:number, min_bend_ratio?:number, "
     "kg_per_m?:number, former_radius_mm?:number, material?:string, "
     "colour?:string, source?:string, built_in:bool, verified:bool}[]"},
    {"add_route_type",
     "Add a route type to the project's library (saved in project.json, "
     "undone like a variable): name, kind, od_mm, wall_mm (hose and "
     "rigid; none on a cable), min_bend_radius_mm (to the centreline) OR "
     "min_bend_ratio (times the diameter) -- one, nothing assumes it -- "
     "kg_per_m?, material?, colour? (#rrggbb), former_radius_mm? (rigid "
     "only), source? (the datasheet, in words). A built-in name or one the "
     "project has is refused; `replace: true` replaces the project's own.",
     "name:string, kind:@route_kinds, od_mm:number>0, "
     "wall_mm?:number>=0, min_bend_radius_mm?:number>0, "
     "min_bend_ratio?:number>0, kg_per_m?:number>0, material?:string, "
     "colour?:string, former_radius_mm?:number>0, source?:string, "
     "replace?:bool",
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
           : std::vector<std::string>{"occurrence", "point_mm", "inner_path"};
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

// The section and the name, which add_route and set_route read alike.
void ReadRouteFields(const RpcParams& p, Route& r, bool whole) {
  if (p.contains("name"))
    r.name = p.at("name").get<std::string>();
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
  bool sectionGiven = p.contains("type");
  for (const char* k : kSectionKeys)
    sectionGiven = p.contains(k) || sectionGiven;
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
    if (r.solved)
      for (const route::SolvedNode& sn : r.solved->nodes)
        if (sn.id == n.id) {
          nj["at_mm"] = Vec(sn.at);
          if (sn.z)
            nj["z"] = Vec(*sn.z);
          if (sn.clip)
            nj["clip"] = true;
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
  if (r.solved) {
    const route::Solved& s = *r.solved;
    j["length_mm"] = s.lengthMm;
    j["length_mode"] = s.lengthMode;
    if (r.kind == RouteKind::Rigid)
      j["former_radius_mm"] = s.formerRadiusMm;
    j["min_radius_mm"] = s.minRadiusMm;
    json segs = json::array();
    for (const route::Solved::Segment& g : s.segments) {
      json sj{{"from", g.from},
              {"to", g.to},
              {"length_mm", g.lengthMm},
              {"min_radius_mm", g.minRadiusMm}};
      if (r.kind != RouteKind::Rigid)
        sj["taut_mm"] = g.tautMm;
      if (g.tightestAt)
        sj["tightest_at_mm"] = Vec(*g.tightestAt);
      segs.push_back(std::move(sj));
    }
    j["segments"] = std::move(segs);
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

std::optional<json> HandleRoutingRpc(ui::AppState& state, const std::string& m,
                                     const RpcParams& p) {
  if (m == "list_route_types") {
    std::optional<RouteKind> kind;
    if (p.contains("kind")) {
      kind = route::KindFromName(p.at("kind").get<std::string>());
      if (!kind)
        throw std::runtime_error("kind is one of " + route::KindNames());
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
        if (kind && t.kind != *kind)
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
    const auto kind = route::KindFromName(p.at("kind").get<std::string>());
    if (!kind)
      throw std::runtime_error("kind is one of " + route::KindNames());
    t.kind = *kind;
    t.odMm = p.at("od_mm").get<double>();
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
        if (r.type == t.name)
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
    if (p.contains("nodes"))
      r.nodes = NodesArg(state, a, p.at("nodes"));
    ReadRouteFields(p, r, false);
    std::string why;
    if (!ui::SetRoute(state, id, std::move(r), &why))
      throw std::runtime_error("set_route: " + why);
    json out =
        RouteJson(state, *state.assembly, *state.assembly->FindRouteById(id));
    out["errored_routes"] = ErroredRoutesJson(state);
    return out;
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
    AssemblyDocument& a = ActiveAssembly(state);
    std::vector<const Route*> which;
    if (p.contains("route"))
      which.push_back(&RouteArg(a, p.at("route")));
    else
      for (const Route& r : a.GetRoutes())
        which.push_back(&r);
    json rows = json::array();
    bool all = true;
    for (const Route* r : which) {
      json full = RouteJson(state, a, *r);
      bool pass = r->error.empty() && r->solved != nullptr;
      if (r->solved)
        for (const route::Check& c : r->solved->checks)
          pass = pass && c.status != "fail";
      json row{{"id", r->id},
               {"name", r->name},
               {"kind", full["kind"]},
               {"pass", pass},
               {"configuration", full["configuration"]},
               {"checks", full.value("checks", json::array())}};
      for (const char* k : {"length_mm", "length_mode", "segments", "error"})
        if (full.contains(k))
          row[k] = full[k];
      all = all && pass;
      rows.push_back(std::move(row));
    }
    json out{{"routes", rows}, {"pass", all}};
    out["errored_routes"] = ErroredRoutesJson(state);
    if (out["errored_routes"].is_null())
      out["errored_routes"] = json::array();
    return out;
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
