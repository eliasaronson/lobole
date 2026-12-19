// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RemoteAssemblyCuts.h"
#include "remote/results/AssemblyCutResults.h"

#include "core/AssemblySolve.h"
#include "core/Requirements.h"        // req::OccurrenceChain
#include "core/parts/FastenerTable.h" // parts::HoleDiameter
#include "remote/RemoteHelpers.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/AssemblyCutActions.h"

#include <cmath>
#include <numbers>
#include <string>

using nlohmann::json;

namespace remote {

// describe: one row per `m ==` branch below -- extend together.
static constexpr MethodDoc AssemblyCutMethods[] = {
    {"add_assembly_cut",
     "Cut through the parts the active assembly places, in the assembly "
     "only: each part's own document stays as designed "
     "(docs/assemblies/README.md#assembly-cuts). kind: hole (diameter_mm, or "
     "fit {thread: \"M6\", kind: close|normal|loose} it is drilled for, at "
     "points_mm [[u, v]], default the plane's origin) or extrude (profile "
     "[{circle: {center_mm, diameter_mm}} | {rect: {center_mm?, width_mm, "
     "height_mm, angle_deg?}} | {polygon: {points_mm}}]), drawn on face "
     "{occurrence, point_mm} (it then rides that part) or plane {origin_mm, "
     "normal, x_dir?} (assembly frame; with `on` it rides that occurrence). "
     "Cuts into -normal, through_all (default; both_sides? too) or depth_mm. "
     "targets: occurrence ids it cuts; none: every part it passes through. "
     "Mass, BOM (its own row), STEP, drawings, sections and clashes read "
     "the cut parts; mates read the parts as designed. Refused, nothing "
     "changed, when it removes nothing where the parts stand. One undo "
     "step.",
     "name?:string, kind:string, face?:object, plane?:object, "
     "on?:int>=0, profile?:object[], diameter_mm?:number>0, "
     "fit?:object, points_mm?:any[], through_all?:bool, "
     "both_sides?:bool, depth_mm?:number>0, targets?:int[], "
     "expect_revision?:revision",
     NoFlags, remote::Returns<AssemblyCutAnswer>()},
    {"set_assembly_cut",
     "Change an assembly cut: {id, and any of add_assembly_cut's fields}; "
     "those given replace its own (face or plane its plane, on: 0 the "
     "assembly's frame). Refused as add_assembly_cut is. One undo step.",
     "id:int>=0, name?:string, kind?:string, face?:object, "
     "plane?:object, on?:int>=0, profile?:object[], "
     "diameter_mm?:number>0, fit?:object|null, points_mm?:any[], "
     "through_all?:bool, both_sides?:bool, depth_mm?:number>0, "
     "targets?:int[], expect_revision?:revision",
     NoFlags, remote::Returns<AssemblyCutAnswer>()},
    {"delete_assembly_cut",
     "Remove an assembly cut: {id}. The parts it cut are as designed again. "
     "One undo step.",
     "id:int>=0, expect_revision?:revision", NoFlags,
     remote::Returns<AssemblyCutDeleted>()},
    {"push_assembly_cut",
     "Make an assembly cut the parts' own "
     "(docs/assemblies/README.md#pushing-a-cut-into-the-parts): {id, "
     "targets?: part occurrences it cuts (default all), all_placements?}. "
     "Each part gets a sketch on the cut's plane and a Hole (hole) or "
     "Extrude cut (extrude) in its frame at the end of its history, through "
     "all (both ways for both_sides) or as deep, so a part grown later is "
     "still cut as the cut said; the targets leave the cut, which goes when "
     "none is left. Refused, nothing changed: a cut with an error, a hole "
     "through all both_sides (a Hole drills one way), a sub-assembly "
     "target, a standard/bought/route part, and "
     "another placement of a pushed part it would cut too unless "
     "all_placements. One undo step across the assembly and the parts.",
     "id:int>=0, targets?:int[], all_placements?:bool, "
     "expect_revision?:revision",
     remote::NotInBatch, remote::Returns<AssemblyCutPushed>()},
    {"list_assembly_cuts",
     "The active assembly's cuts as add_assembly_cut states them, the plane "
     "where it is now, each part it `cuts` (path, occurrence, part_id, "
     "removed_mm3) and, for one that removes nothing where the parts now "
     "stand, `error`; `errored` lists those.",
     "", ReadOnly, remote::Returns<AssemblyCutsList>()},
};

std::span<const MethodDoc> AssemblyCutMethodDocs() {
  return AssemblyCutMethods;
}

namespace {

AssemblyDocument& ActiveAssembly(ui::AppState& state, const std::string& m) {
  if (!state.assembly)
    throw std::runtime_error(m + ": the active document is not an assembly "
                                 "-- switch tabs with set_active_part (see "
                                 "list_parts)");
  return *state.assembly;
}

void RefuseKeys(const json& j, std::initializer_list<const char*> known,
                const std::string& what) {
  if (!j.is_object())
    throw std::runtime_error(what + " is an object");
  for (auto it = j.begin(); it != j.end(); ++it) {
    bool ok = false;
    for (const char* k : known)
      ok = ok || it.key() == k;
    if (!ok) {
      std::string list;
      for (const char* k : known)
        list += (list.empty() ? "" : ", ") + std::string(k);
      throw std::runtime_error("unknown key '" + it.key() + "' in " + what +
                               " (accepted: " + list + ")");
    }
  }
}

glm::dvec3 Direction(const json& v, const std::string& what) {
  const glm::dvec3 d = Vec3Param(v, what);
  if (!(glm::length(d) > 1e-9) || !std::isfinite(glm::length(d)))
    throw std::runtime_error(what + " must be a non-zero [x, y, z] direction");
  return glm::normalize(d);
}

double Positive(const json& v, const std::string& what) {
  if (!v.is_number() || !(v.get<double>() > 0.0) ||
      !std::isfinite(v.get<double>()))
    throw std::runtime_error(what + " must be a positive number of mm");
  return v.get<double>();
}

opening::Loop LoopOf(const json& lj) {
  RefuseKeys(lj, {"circle", "rect", "polygon"}, "a profile outline");
  if (lj.size() != 1)
    throw std::runtime_error(
        "a profile outline is one of circle, rect or polygon");
  opening::Loop l;
  if (lj.contains("circle")) {
    const json& c = lj.at("circle");
    RefuseKeys(c, {"center_mm", "diameter_mm"}, "profile circle");
    l.circle = true;
    l.center = c.contains("center_mm")
                   ? Vec2Param(c.at("center_mm"), "circle.center_mm")
                   : glm::dvec2(0.0);
    if (!c.contains("diameter_mm"))
      throw std::runtime_error("a profile circle states its diameter_mm");
    l.radius = 0.5 * Positive(c.at("diameter_mm"), "circle.diameter_mm");
  } else if (lj.contains("rect")) {
    const json& r = lj.at("rect");
    RefuseKeys(r, {"center_mm", "width_mm", "height_mm", "angle_deg"},
               "profile rect");
    const glm::dvec2 c = r.contains("center_mm")
                             ? Vec2Param(r.at("center_mm"), "rect.center_mm")
                             : glm::dvec2(0.0);
    if (!r.contains("width_mm") || !r.contains("height_mm"))
      throw std::runtime_error("a profile rect states width_mm and height_mm");
    const double w = Positive(r.at("width_mm"), "rect.width_mm");
    const double h = Positive(r.at("height_mm"), "rect.height_mm");
    double a = 0.0;
    if (r.contains("angle_deg")) {
      if (!r.at("angle_deg").is_number())
        throw std::runtime_error("rect.angle_deg is a number of degrees");
      a = r.at("angle_deg").get<double>() * std::numbers::pi / 180.0;
    }
    const glm::dvec2 u(std::cos(a), std::sin(a)), v(-u.y, u.x);
    const double corners[4][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
    for (const auto& k : corners)
      l.points.push_back(c + u * (0.5 * w * k[0]) + v * (0.5 * h * k[1]));
  } else {
    const json& pg = lj.at("polygon");
    RefuseKeys(pg, {"points_mm"}, "profile polygon");
    if (!pg.contains("points_mm") || !pg.at("points_mm").is_array())
      throw std::runtime_error("a profile polygon states points_mm [[u, v]]");
    for (const json& q : pg.at("points_mm"))
      l.points.push_back(Vec2Param(q, "polygon.points_mm"));
  }
  return l;
}

// Reads add_assembly_cut's (or set_assembly_cut's) fields onto `c`; `kind`
// is the one the call states, if it states one.
void ReadCut(ui::AppState& state, const RpcParams& p, const std::string* kind,
             AssemblyCut& c, bool adding) {
  const AssemblyDocument& a = *state.assembly;
  if (p.contains("name"))
    c.name = p.at("name").get<std::string>();
  if (kind != nullptr) {
    AssemblyCutKind k;
    if (!assemblycut::KindFromName(*kind, k))
      throw std::runtime_error("unknown kind '" + *kind +
                               "' (accepted: hole, extrude)");
    if (k != c.kind) {
      // The other kind's fields go with it.
      c.profile.clear();
      c.points.clear();
      c.holeDiameterMm = 0.0;
      c.fitThread.clear();
      c.fitKind.clear();
    }
    c.kind = k;
  }
  if (p.contains("face") && p.contains("plane"))
    throw std::runtime_error(
        "the cut is drawn on a face or on a plane, one of them");
  if (p.contains("face") && p.contains("on"))
    throw std::runtime_error(
        "a cut drawn on a face rides that face's part: drop `on`");
  // Where it is drawn, in the assembly's frame first.
  opening::Plane world = ui::PlaneFromCutFrame(state, c);
  bool planeGiven = false;
  if (p.contains("face")) {
    const json& f = p.at("face");
    RefuseKeys(f, {"occurrence", "point_mm"}, "face");
    if (!f.contains("occurrence") || !f.contains("point_mm"))
      throw std::runtime_error("face names its occurrence (an id or an id "
                               "chain \"2/17\") and point_mm on it");
    const std::vector<uint64_t> chain =
        req::OccurrenceChain(f.at("occurrence"), "face.occurrence");
    std::string why;
    if (ui::OccurrenceAtChain(state, a, chain, &why) == nullptr)
      throw std::runtime_error("face.occurrence: " + why);
    const glm::dvec3 at = Vec3Param(f.at("point_mm"), "face.point_mm");
    if (!ui::CutPlaneOnFace(
            state, chain.front(),
            std::vector<uint64_t>(chain.begin() + 1, chain.end()), at, world,
            &why))
      throw std::runtime_error("face: " + why);
    c.on = chain.front();
    planeGiven = true;
  } else if (p.contains("plane")) {
    const json& pl = p.at("plane");
    RefuseKeys(pl, {"origin_mm", "normal", "x_dir"}, "plane");
    if (!pl.contains("origin_mm") || !pl.contains("normal"))
      throw std::runtime_error("plane states origin_mm and normal (x_dir is "
                               "optional)");
    world.origin = Vec3Param(pl.at("origin_mm"), "plane.origin_mm");
    world.normal = Direction(pl.at("normal"), "plane.normal");
    glm::dvec3 x;
    if (pl.contains("x_dir")) {
      x = Direction(pl.at("x_dir"), "plane.x_dir");
      x -= world.normal * glm::dot(x, world.normal);
      if (!(glm::length(x) > 1e-6))
        throw std::runtime_error("plane.x_dir is along the normal: it must "
                                 "lie in the plane");
    } else {
      x = std::abs(world.normal.x) < 0.9 ? glm::dvec3(1, 0, 0)
                                         : glm::dvec3(0, 1, 0);
      x -= world.normal * glm::dot(x, world.normal);
    }
    world.xDir = glm::normalize(x);
    planeGiven = true;
  } else if (adding) {
    throw std::runtime_error(
        "say where the cut is drawn: face {occurrence, point_mm} on a part, "
        "or plane {origin_mm, normal, x_dir?}");
  }
  if (p.contains("on")) {
    const uint64_t on = p.at("on").get<uint64_t>();
    if (on != 0 && a.FindById(on) == nullptr)
      throw std::runtime_error("on: " + std::to_string(on) +
                               " is not an occurrence of this assembly "
                               "(list_occurrences)");
    c.on = on;
  }
  if (planeGiven || p.contains("on"))
    c.plane = ui::PlaneIntoCutFrame(state, c.on, world);

  if (p.contains("profile")) {
    if (!p.at("profile").is_array())
      throw std::runtime_error("profile is a list of outlines");
    c.profile.clear();
    for (const json& lj : p.at("profile"))
      c.profile.push_back(LoopOf(lj));
  }
  if (p.contains("diameter_mm") && p.contains("fit") && !p.at("fit").is_null())
    throw std::runtime_error("a hole states diameter_mm or the fit it is "
                             "drilled for, one of them");
  if (p.contains("diameter_mm")) {
    c.holeDiameterMm = Positive(p.at("diameter_mm"), "diameter_mm");
    c.fitThread.clear();
    c.fitKind.clear();
  }
  if (p.contains("fit") && p.at("fit").is_null()) {
    c.fitThread.clear(); // set_assembly_cut: the diameter stays as it is
    c.fitKind.clear();
  } else if (p.contains("fit")) {
    const json& f = p.at("fit");
    RefuseKeys(f, {"thread", "kind"}, "fit");
    if (!f.contains("thread") || !f.at("thread").is_string())
      throw std::runtime_error("fit names its thread (\"M6\")");
    const std::string kind = f.value("kind", std::string("normal"));
    if (kind == "tapped")
      throw std::runtime_error("an assembly cut drills clearance holes "
                               "(close, normal, loose); a tapped hole is "
                               "the part's own (add a Hole to it)");
    const std::optional<parts::Fit> fit = parts::FitFromName(kind);
    if (!fit)
      throw std::runtime_error("unknown fit kind '" + kind +
                               "' (accepted: close, normal, loose)");
    std::string why;
    const std::optional<double> d =
        parts::HoleDiameter(f.at("thread").get<std::string>(), *fit, 0.0, &why);
    if (!d)
      throw std::runtime_error("fit: " + why);
    c.fitThread = f.at("thread").get<std::string>();
    c.fitKind = kind;
    c.holeDiameterMm = *d;
  }
  if (p.contains("points_mm")) {
    if (!p.at("points_mm").is_array())
      throw std::runtime_error("points_mm is a list of [u, v]");
    c.points.clear();
    for (const json& q : p.at("points_mm"))
      c.points.push_back(Vec2Param(q, "points_mm"));
  } else if (c.kind == AssemblyCutKind::Hole && c.points.empty()) {
    c.points = {glm::dvec2(0.0)}; // one hole, where it is drawn
  }
  if (p.contains("depth_mm") && p.value("through_all", false))
    throw std::runtime_error(
        "a cut goes through_all or depth_mm into the material, one of them");
  if (p.contains("depth_mm")) {
    c.depthMm = Positive(p.at("depth_mm"), "depth_mm");
    c.throughAll = false;
    c.bothSides = false;
  }
  if (p.contains("through_all")) {
    c.throughAll = p.at("through_all").get<bool>();
    if (c.throughAll)
      c.depthMm = 0.0;
    else if (!p.contains("depth_mm") && c.depthMm <= 0.0)
      throw std::runtime_error(
          "through_all: false needs depth_mm, how deep it goes");
  }
  if (p.contains("both_sides"))
    c.bothSides = p.at("both_sides").get<bool>();
  if (p.contains("targets")) {
    if (!p.at("targets").is_array())
      throw std::runtime_error("targets is a list of occurrence ids");
    c.targets = p.at("targets").get<std::vector<uint64_t>>();
  }
}

std::array<double, 3> A3(const glm::dvec3& v) { return {v.x, v.y, v.z}; }
std::array<double, 2> A2(const glm::dvec2& v) { return {v.x, v.y}; }

AssemblyCutDef DefOf(ui::AppState& state, const AssemblyCut& c,
                     const std::map<uint64_t, assembly::CutStatus>& status) {
  AssemblyCutDef d;
  d.id = c.id;
  d.name = c.name;
  d.kind = assemblycut::KindName(c.kind);
  if (c.on != 0)
    d.on = c.on;
  const opening::Plane w = ui::PlaneFromCutFrame(state, c);
  d.plane = {A3(w.origin), A3(w.normal), A3(w.xDir)};
  if (c.kind == AssemblyCutKind::Extrude) {
    std::vector<AssemblyCutLoop> loops;
    for (const opening::Loop& l : c.profile) {
      AssemblyCutLoop out;
      if (l.circle) {
        out.center_mm = A2(l.center);
        out.diameter_mm = 2.0 * l.radius;
      } else {
        std::vector<std::array<double, 2>> pts;
        for (const glm::dvec2& q : l.points)
          pts.push_back(A2(q));
        out.points_mm = std::move(pts);
      }
      loops.push_back(std::move(out));
    }
    d.profile = std::move(loops);
  } else {
    d.diameter_mm = c.holeDiameterMm;
    if (!c.fitThread.empty())
      d.fit = AssemblyCutFit{c.fitThread, c.fitKind};
    std::vector<std::array<double, 2>> pts;
    for (const glm::dvec2& q : c.points)
      pts.push_back(A2(q));
    d.points_mm = std::move(pts);
  }
  d.through_all = c.throughAll;
  if (c.throughAll && c.bothSides)
    d.both_sides = true;
  if (!c.throughAll)
    d.depth_mm = c.depthMm;
  d.targets = c.targets;
  if (const auto it = status.find(c.id); it != status.end()) {
    for (const assembly::CutLeaf& leaf : it->second.leaves)
      d.cuts.push_back(
          {leaf.path, leaf.rootOccurrenceId, leaf.partId, leaf.removedMm3});
    if (!it->second.error.empty())
      d.error = it->second.error;
  }
  return d;
}

} // namespace

bool HandleAssemblyCutRpc(ui::AppState& state, const std::string& m,
                          const RpcParams& p, json& out) {
  if (m == "add_assembly_cut") {
    ActiveAssembly(state, m);
    AssemblyCut c;
    const std::string kind = p.at("kind").get<std::string>();
    ReadCut(state, p, &kind, c, /*adding=*/true);
    std::string why;
    const uint64_t id = ui::AddAssemblyCut(state, std::move(c), &why);
    if (id == 0)
      throw std::runtime_error("add_assembly_cut: " + why);
    out = remote::Answer(
        AssemblyCutAnswer{DefOf(state, *state.assembly->FindCutById(id),
                                ui::AssemblyCutStatus(state))});
    return true;
  }
  if (m == "set_assembly_cut") {
    AssemblyDocument& a = ActiveAssembly(state, m);
    const uint64_t id = p.at("id").get<uint64_t>();
    const AssemblyCut* had = a.FindCutById(id);
    if (had == nullptr)
      throw std::runtime_error("set_assembly_cut: " + std::to_string(id) +
                               " is not a cut of this assembly "
                               "(list_assembly_cuts)");
    AssemblyCut c = *had;
    const std::string kind =
        p.contains("kind") ? p.at("kind").get<std::string>() : std::string();
    ReadCut(state, p, p.contains("kind") ? &kind : nullptr, c,
            /*adding=*/false);
    std::string why;
    if (!ui::SetAssemblyCut(state, id, std::move(c), &why))
      throw std::runtime_error("set_assembly_cut: " + why);
    out = remote::Answer(AssemblyCutAnswer{
        DefOf(state, *a.FindCutById(id), ui::AssemblyCutStatus(state))});
    return true;
  }
  if (m == "delete_assembly_cut") {
    ActiveAssembly(state, m);
    const uint64_t id = p.at("id").get<uint64_t>();
    std::string why;
    if (!ui::DeleteAssemblyCut(state, id, &why))
      throw std::runtime_error("delete_assembly_cut: " + why);
    out = remote::Answer(AssemblyCutDeleted{id});
    return true;
  }
  if (m == "push_assembly_cut") {
    ActiveAssembly(state, m);
    const uint64_t id = p.at("id").get<uint64_t>();
    std::vector<uint64_t> targets;
    if (p.contains("targets"))
      targets = p.at("targets").get<std::vector<uint64_t>>();
    const ui::PushCutResult r = ui::PushAssemblyCut(
        state, id, targets, p.value("all_placements", false));
    if (!r.ok)
      throw std::runtime_error("push_assembly_cut: " + r.why);
    AssemblyCutPushed ans;
    ans.pushed = id;
    for (const ui::PushedCutPart& part : r.parts)
      ans.parts.push_back(
          {part.partId, part.part, part.placements, part.features});
    ans.removed = r.cutRemoved;
    if (const AssemblyCut* c = state.assembly->FindCutById(id))
      ans.cut = DefOf(state, *c, ui::AssemblyCutStatus(state));
    out = remote::Answer(ans);
    return true;
  }
  if (m == "list_assembly_cuts") {
    AssemblyDocument& a = ActiveAssembly(state, m);
    const auto status = ui::AssemblyCutStatus(state);
    AssemblyCutsList list;
    for (const AssemblyCut& c : a.GetCuts()) {
      list.cuts.push_back(DefOf(state, c, status));
      if (list.cuts.back().error)
        list.errored.push_back(c.id);
    }
    out = remote::Answer(list);
    return true;
  }
  return false;
}

} // namespace remote
