// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/DisplayPose.h"

#include "common/Logger.h"
#include "core/Configuration.h"
#include "core/InputHash.h"
#include "core/Parallel.h"
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/RendererSync.h"
#include "ui/RouteLive.h"
#include "ui/SpringActions.h"

#include "cad/FaceSelector.h"
#include "core/RouteField.h"
#include "core/RouteSolve.h"
#include "core/Spring.h"
#include "render/MeshRenderer.h"
#include "render/OutlineEdges.h"
#include "render/OutlineRenderer.h"

#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <format>
#include <memory>
#include <set>
#include <stdexcept>
#include <thread>
#include <tuple>

namespace ui {

namespace {

[[noreturn]] void Refuse(const std::string& why) {
  throw std::runtime_error(why);
}

std::string PathText(const std::vector<uint64_t>& path) {
  std::string s = "[";
  for (size_t i = 0; i < path.size(); i++)
    s += (i ? ", " : "") + std::to_string(path[i]);
  return s + "]";
}

// The occurrences of `doc`, named for a refusal: the first dozen.
std::string Candidates(const AssemblyDocument& doc) {
  std::string s;
  size_t n = 0;
  for (const Occurrence& o : doc.GetOccurrences()) {
    if (n == 12) {
      s += ", ...";
      break;
    }
    s += (n++ ? ", " : "") + o.name + " (" + std::to_string(o.id) + ")";
  }
  return s.empty() ? std::string("none") : s;
}

std::string MateCandidates(const AssemblyDocument& doc) {
  std::string s;
  size_t n = 0;
  for (const Mate& m : doc.GetMates()) {
    if (!assembly::MateHasDof(m.type, MateDof::Rotation) &&
        !assembly::MateHasDof(m.type, MateDof::Offset))
      continue;
    if (n == 12) {
      s += ", ...";
      break;
    }
    s += (n++ ? ", " : "") + m.name + " (" + std::to_string(m.id) + ")";
  }
  return s.empty() ? std::string("none with a value to set") : s;
}

// One assembly the pose is solved in: the document a path reaches, copied.
struct Host {
  std::vector<uint64_t> path;
  uint64_t slot = 0; // its document's slot id; 0 = the active assembly
  const AssemblyDocument* doc = nullptr;
  std::shared_ptr<AssemblyDocument> copy;
  std::string name;
  bool solve = false;
  assembly::Driven driven;
  uint64_t key = 0; // what it is asked, and what the hosts in it are
  const DisplayPose::SolvedHost* reuse = nullptr; // the pose before's
};

// The documents a path walks through: `docs[i]` holds `path[i]`.
struct Walk {
  std::vector<const AssemblyDocument*> docs;
  std::vector<const Occurrence*> occs;
  std::vector<uint64_t> slots; // the slot each docs[i] is (0 = active)
};

Walk WalkPath(AppState& state, const std::vector<uint64_t>& path,
              bool lastMayBePart) {
  Walk w;
  const AssemblyDocument* doc = state.assembly.get();
  uint64_t slot = 0;
  std::string where = "the active assembly";
  for (size_t i = 0; i < path.size(); i++) {
    const Occurrence* o = doc->FindById(path[i]);
    if (o == nullptr)
      Refuse("path " + PathText(path) + ": no occurrence " +
             std::to_string(path[i]) + " in " + where + "; it has " +
             Candidates(*doc));
    w.docs.push_back(doc);
    w.occs.push_back(o);
    w.slots.push_back(slot);
    if (i + 1 == path.size() && lastMayBePart)
      break;
    if (o->refKind != OccurrenceRef::Assembly)
      Refuse("path " + PathText(path) + ": '" + o->name +
             "' places a part, and a path goes on only through a "
             "sub-assembly");
    const AssemblyDocument* sub = AssemblyDocById(state, o->partId);
    if (sub == nullptr)
      Refuse("path " + PathText(path) + ": the sub-assembly '" + o->name +
             "' places is not loaded");
    if (i + 1 < path.size() && o->flexible && i + 2 < path.size())
      Refuse("path " + PathText(path) + ": '" + o->name +
             "' is a flexible placement; its insides are posed by its mates "
             "(give their values with the path ending at it)");
    doc = sub;
    slot = o->partId;
    where = "'" + o->name + "'";
  }
  w.docs.push_back(doc);
  w.slots.push_back(slot);
  return w;
}

// The point `s` along a line of points with arc lengths `at`.
glm::dvec3 PointAt(const std::vector<glm::dvec3>& p,
                   const std::vector<double>& at, double s) {
  if (p.empty())
    return glm::dvec3(0.0);
  size_t i = 0;
  while (i + 2 < p.size() && at[i + 1] < s)
    i++;
  if (p.size() < 2)
    return p[0];
  const double seg = at[i + 1] - at[i];
  const double u = seg > 1e-12 ? std::clamp((s - at[i]) / seg, 0.0, 1.0) : 0.0;
  return glm::mix(p[i], p[i + 1], u);
}

// The farthest the drawn run's stops stand from where the pose puts them:
// the run as the document has it (`kept`), or as carried.
double EndGap(const DrawnRoute& d, bool kept) {
  double gap = 0.0;
  for (size_t li = 0; li < d.lines.size(); li++) {
    const route::RunLine& l = d.lines[li];
    const std::vector<glm::dvec3>& p =
        kept || li >= d.carry.lines.size() ? l.points : d.carry.lines[li].to;
    for (size_t k = 0; k < l.nodes.size() && k < l.nodeS.size(); k++) {
      const auto stop = d.stops.find(l.nodes[k]);
      if (stop != d.stops.end())
        gap = std::max(gap,
                       glm::length(PointAt(p, l.s, l.nodeS[k]) - stop->second));
    }
  }
  return gap;
}

// Springs at the pose (docs/assemblies/README.md#springs-at-a-display-pose):
// each spring's or damper's part, fixed in the assembly holding it, drawn
// stretched along its axis between where the pose puts its two ends -- the
// placement SyncSprings would give it, scaled along Z from the length its
// part is built at, as motion playback draws it (SpringPlaybackWorld). A
// torsion spring's coil turns with its hinge's a side. Nothing is written:
// the leaf's matrix in `pose` is all that changes. Rows for each spring
// whose drawing changed, and each that could not be (kept, saying why).
void StretchSprings(AppState& state, const AssemblyDocument& top,
                    const std::vector<assembly::FlatInstance>& flat,
                    DisplayPose& pose, const assembly::PartResolver& parts,
                    const assembly::AssemblyResolver& asms,
                    std::vector<DisplayPoseOutcome::DrawnSpring>& rows) {
  // The assemblies holding springs, by slot (0: the active one, posed).
  std::map<uint64_t, const AssemblyDocument*> holders;
  if (!top.GetSprings().empty())
    holders[0] = &top;
  for (size_t i = 0; i < state.parts.size(); i++)
    if (state.parts[i].kind == DocKind::Assembly &&
        static_cast<int>(i) != state.activePart)
      if (const AssemblyDocument* a = SlotAssembly(state, i);
          a != nullptr && !a->GetSprings().empty())
        holders[state.parts[i].id] = a;
  if (holders.empty())
    return;
  // Every occurrence's world at the pose, leaves and sub-assembly
  // placements alike, by its key; and whether a mirror is above it.
  struct At {
    glm::dmat4 world{1.0};
    bool mirrored = false;
  };
  std::map<std::vector<uint64_t>, At> at;
  for (const assembly::FlatInstance& inst : flat) {
    std::vector<uint64_t> key{inst.rootOccurrenceId};
    glm::dmat4 w(1.0);
    for (size_t l = 0; l < inst.levels.size(); l++) {
      if (l > 0)
        key.push_back(inst.levels[l].occurrenceId);
      w = w * inst.levels[l].local;
      at.try_emplace(key, At{w, inst.levels[l].mirrored});
    }
    std::vector<uint64_t> leaf{inst.rootOccurrenceId};
    leaf.insert(leaf.end(), inst.innerIds.begin(), inst.innerIds.end());
    at.try_emplace(leaf, At{inst.world, inst.mirrored});
  }
  for (const assembly::FlatInstance& inst : flat) {
    const uint64_t slot =
        inst.levels.empty() ? 0 : inst.levels.back().assemblyId;
    const auto holder = holders.find(slot);
    if (holder == holders.end())
      continue;
    const AssemblyDocument& doc = *holder->second;
    const Spring* s = nullptr;
    for (const Spring& x : doc.GetSprings())
      if (x.occurrenceId == inst.occurrenceId)
        s = &x;
    if (s == nullptr || inst.part == nullptr)
      continue;
    std::vector<uint64_t> key{inst.rootOccurrenceId};
    key.insert(key.end(), inst.innerIds.begin(), inst.innerIds.end());
    DisplayPoseOutcome::DrawnSpring row;
    row.path.assign(key.begin(), key.end() - 1);
    row.id = s->id;
    row.name = s->name;
    row.drawn = "kept";
    const auto keep = [&](std::string why) {
      row.error = std::move(why);
      rows.push_back(row);
    };
    if (inst.mirrored ||
        (!inst.levels.empty() && inst.levels.back().mirrored)) {
      keep("it is placed under a mirrored sub-assembly, whose spring is not "
           "stretched at a pose");
      continue;
    }
    std::string why;
    const auto ends = spring::ResolveEnds(doc, *s, parts, asms, &why);
    if (!ends) {
      keep(why);
      continue;
    }
    const auto worldOf = [&](uint64_t occ) -> std::optional<glm::dmat4> {
      std::vector<uint64_t> k = row.path;
      k.push_back(occ);
      const auto it = at.find(k);
      if (it == at.end())
        return std::nullopt;
      return it->second.world;
    };
    const auto wa = worldOf(ends->occA), wb = worldOf(ends->occB);
    if (!wa || !wb) {
      keep("an end's placement is not drawn (suppressed, hidden or empty)");
      continue;
    }
    // The assembly holding it, where the pose puts it.
    const glm::dmat4 level = inst.world * glm::inverse(inst.local);
    const glm::dmat4 toLevel = glm::inverse(level);
    glm::dmat4 drawnAt;
    if (s->kind == SpringKind::Torsion) {
      drawnAt =
          level * spring::TorsionPlacement(*s, toLevel * *wa * ends->frameA);
      row.drawn = "turned";
    } else {
      const glm::dvec3 a(toLevel * *wa * glm::dvec4(ends->localA, 1.0));
      const glm::dvec3 b(toLevel * *wb * glm::dvec4(ends->localB, 1.0));
      const double L = glm::length(b - a);
      const double built = SpringPartLength(*inst.part, *s);
      row.lengthMm = L;
      if (!(built > 0.0) || L < 1e-9) {
        keep(L < 1e-9 ? "its ends meet at the pose"
                      : "its part is not in the shape the spring writes");
        continue;
      }
      row.builtLengthMm = built;
      row.drawn = "stretched";
      row.error = spring::StateWhy(*s, L);
      drawnAt =
          glm::scale(spring::Placement(a, b), glm::dvec3(1.0, 1.0, L / built));
      drawnAt = level * drawnAt;
    }
    // A row only for one whose drawing changed.
    double moved = 0.0;
    for (int c = 0; c < 4; c++)
      for (int r = 0; r < 3; r++)
        moved = std::max(moved, std::abs(drawnAt[c][r] - inst.world[c][r]));
    pose.leaves[key] = drawnAt;
    if (key.size() == 1)
      pose.tops[key.front()] = drawnAt;
    if (moved > 1e-6)
      rows.push_back(row);
  }
}

glm::dmat4 Spin(const glm::dmat4& about, int axis, double angle) {
  glm::dvec3 a(0.0);
  a[axis] = 1.0;
  return about * glm::rotate(glm::dmat4(1.0), angle, a) * glm::inverse(about);
}

double SecondsSince(std::chrono::steady_clock::time_point t0) {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0)
      .count();
}

} // namespace

uint64_t DisplayPoseStamp(AppState& state) {
  inputhash::Hasher h;
  if (state.assembly) {
    h.U64(state.assembly->InstanceId());
    h.U64(state.assembly->Version());
  }
  for (size_t i = 0; i < state.parts.size(); i++) {
    h.U64(state.parts[i].id);
    if (state.parts[i].kind == DocKind::Assembly) {
      if (const AssemblyDocument* a = SlotAssembly(state, i))
        h.U64(a->Version());
    } else if (const Document* d = SlotDoc(state, i)) {
      h.U64(d->InstanceId());
      h.U64(d->Version());
    }
  }
  return h.Digest();
}

DisplayPoseOutcome SetDisplayPose(AppState& state,
                                  const DisplayPoseRequest& req) {
  return ShowDisplayPose(state, PrepareDisplayPose(state, req));
}

std::shared_ptr<const DisplayPose>
PrepareDisplayPose(AppState& state, const DisplayPoseRequest& req,
                   const DisplayPose* after) {
  const auto t0 = std::chrono::steady_clock::now();
  if (!state.assembly)
    Refuse("the active document is not an assembly: a display pose poses "
           "the assembly in front (set_active_part)");
  const assembly::PartResolver parts = PartResolverFor(state);
  const assembly::AssemblyResolver subs = AssemblyResolverFor(state);

  // ---- Every entry checked, nothing changed --------------------------------
  std::map<std::vector<uint64_t>, Host> hosts;
  const auto hostAt = [&](const std::vector<uint64_t>& path,
                          const Walk& w) -> Host& {
    auto it = hosts.find(path);
    if (it != hosts.end())
      return it->second;
    const uint64_t slot = w.slots[path.size()];
    for (const auto& [p, h] : hosts)
      if (slot != 0 && h.slot == slot)
        Refuse("paths " + PathText(p) + " and " + PathText(path) +
               " reach the same sub-assembly document: its placements share "
               "it, so one display pose cannot pose them apart");
    Host& h = hosts[path];
    h.path = path;
    h.slot = slot;
    h.doc = w.docs[path.size()];
    h.name = path.empty() ? std::string("the active assembly")
                          : "'" + w.occs[path.size() - 1]->name + "'";
    return h;
  };
  struct MateSet {
    std::vector<uint64_t> inner;
    uint64_t mate;
    MateDof dof;
    double value;
  };
  std::map<std::vector<uint64_t>, std::vector<MateSet>> mateSets;
  std::set<std::tuple<std::vector<uint64_t>, uint64_t, MateDof>> seen;
  for (const DisplayPoseRequest::MateValue& mv : req.mates) {
    const Walk w = WalkPath(state, mv.path, false);
    std::vector<uint64_t> hostPath = mv.path, inner;
    const Mate* mate = nullptr;
    const Configuration* cfg = nullptr;
    if (!mv.path.empty() && w.occs.back()->flexible) {
      // A flexible placement's own pose of a mate of its sub-assembly.
      hostPath.pop_back();
      inner = {mv.path.back()};
      std::string why;
      mate = assembly::MateAtPath(*w.docs[hostPath.size()], inner, mv.mate,
                                  subs, &why);
      if (mate == nullptr)
        Refuse("mate " + std::to_string(mv.mate) + " at " + PathText(mv.path) +
               ": " + why + "; its mates are " +
               MateCandidates(*w.docs.back()));
      cfg = w.docs.back()->ConfigurationFor(w.occs.back()->configurationId);
    } else {
      mate = w.docs.back()->FindMateById(mv.mate);
      if (mate == nullptr)
        Refuse("no mate " + std::to_string(mv.mate) + " in " +
               (mv.path.empty() ? std::string("the active assembly")
                                : "'" + w.occs.back()->name + "'") +
               "; its mates are " + MateCandidates(*w.docs.back()));
      cfg = w.docs.back()->ActiveConfig();
    }
    const bool turn = mv.dof == MateDof::Rotation;
    if (!assembly::MateHasDof(mate->type, mv.dof))
      Refuse("mate '" + mate->name + "' (" + std::to_string(mate->id) +
             ") has no " + (turn ? "rotation" : "offset") + " to set: give " +
             (turn ? "offset_mm" : "rotation_deg") +
             " if it has that, or "
             "pose another mate");
    if (std::string why = assembly::RangeRefusal(*mate, mv.dof, mv.value);
        !why.empty())
      Refuse(why);
    if (cfg != nullptr)
      if (const MateOverride* hold = cfg->OverrideForMate(mate->id))
        if ((turn && hold->rotation) || (!turn && hold->offset))
          Refuse("mate '" + mate->name + "''s " +
                 (turn ? "rotation" : "offset") +
                 " is held by configuration '" + cfg->name +
                 "', so a value given here would not be drawn");
    if (!seen.insert({mv.path, mv.mate, mv.dof}).second)
      Refuse("mate " + std::to_string(mv.mate) + " at " + PathText(mv.path) +
             " is given twice");
    hostAt(hostPath, w);
    mateSets[hostPath].push_back({inner, mate->id, mv.dof, mv.value});
  }
  struct PlaceSet {
    uint64_t occurrence;
    std::optional<glm::dvec3> position;
    std::optional<glm::dquat> orientation;
  };
  std::map<std::vector<uint64_t>, std::vector<PlaceSet>> placeSets;
  std::set<std::vector<uint64_t>> placed;
  for (const DisplayPoseRequest::Place& pl : req.places) {
    if (pl.path.empty())
      Refuse("an occurrence's placement needs its path (at least its id)");
    if (!pl.position && !pl.orientation)
      Refuse("placement of " + PathText(pl.path) +
             " gives neither a position nor an orientation");
    if (!placed.insert(pl.path).second)
      Refuse("occurrence " + PathText(pl.path) + " is placed twice");
    const Walk w = WalkPath(state, pl.path, true);
    std::vector<uint64_t> hostPath(pl.path.begin(), pl.path.end() - 1);
    for (size_t i = 0; i + 1 < w.occs.size(); i++)
      if (w.occs[i]->flexible)
        Refuse("'" + w.occs.back()->name +
               "' is inside the flexible "
               "placement '" +
               w.occs[i]->name +
               "', whose mates place it: "
               "give their values instead");
    const AssemblyDocument& doc = *w.docs[hostPath.size()];
    const Occurrence& occ = *w.occs.back();
    for (const Route& r : doc.GetRoutes())
      if (r.occurrenceId == occ.id)
        Refuse("'" + occ.name + "' is route '" + r.name +
               "''s part, placed by what it runs between");
    bool mated = false;
    for (const Mate& m : doc.GetMates())
      mated = mated || m.a.occurrenceId == occ.id || m.b.occurrenceId == occ.id;
    if (mated && !occ.fixed)
      Refuse("'" + occ.name +
             "' is placed by its mates: pose them (mates) "
             "rather than place it");
    Host& h = hostAt(hostPath, w);
    // A fixed occurrence moved carries what is mated to it: solve.
    h.solve = h.solve || mated;
    placeSets[hostPath].push_back({occ.id, pl.position, pl.orientation});
  }
  for (const DisplayPoseRequest::Spin& sp : req.spins) {
    if (sp.path.empty())
      Refuse("a spin needs the path of the leaf it turns");
    if (sp.axis < 0 || sp.axis > 2)
      Refuse("a spin's axis is x, y or z of the part frame");
    if (!std::isfinite(sp.angleRad))
      Refuse("a spin's angle_deg must be a finite number");
  }

  // ---- What each host is asked ----------------------------------------------
  // Its own values and placements, the documents' versions, and the keys of
  // the hosts inside it (it solves against them). Deepest first.
  const uint64_t stamp = DisplayPoseStamp(state);
  if (after == nullptr)
    after = state.displayPose.get();
  {
    std::vector<Host*> deep;
    for (auto& [p, h] : hosts)
      deep.push_back(&h);
    std::sort(deep.begin(), deep.end(), [](const Host* a, const Host* b) {
      return a->path.size() > b->path.size();
    });
    for (Host* h : deep) {
      inputhash::Hasher k;
      k.U64(stamp);
      k.U64(h->slot);
      for (uint64_t id : h->path)
        k.U64(id);
      for (const MateSet& ms : mateSets[h->path]) {
        k.U64(ms.inner.size());
        for (uint64_t id : ms.inner)
          k.U64(id);
        k.U64(ms.mate);
        k.U64(static_cast<uint64_t>(ms.dof));
        k.F64(ms.value);
      }
      for (const PlaceSet& ps : placeSets[h->path]) {
        k.U64(ps.occurrence);
        k.U64(ps.position ? 1 : 0);
        if (ps.position)
          for (int i = 0; i < 3; i++)
            k.F64((*ps.position)[i]);
        k.U64(ps.orientation ? 1 : 0);
        if (ps.orientation)
          for (int i = 0; i < 4; i++)
            k.F64((*ps.orientation)[i]);
      }
      for (const Host* in : deep)
        if (in != h && in->path.size() > h->path.size() &&
            std::equal(h->path.begin(), h->path.end(), in->path.begin()))
          k.U64(in->key);
      h->key = k.Digest();
      if (after != nullptr && after->assembly == state.assembly->InstanceId())
        if (const auto was = after->solved.find(h->path);
            was != after->solved.end() && was->second.key == h->key)
          h->reuse = &was->second;
    }
  }

  // ---- Solved on the copies ------------------------------------------------
  for (auto& [path, h] : hosts) {
    if (h.reuse != nullptr) {
      h.copy = h.reuse->copy; // as solved for the same values
      h.solve = true;
      continue;
    }
    h.copy = std::make_shared<AssemblyDocument>(*h.doc);
    for (const PlaceSet& ps : placeSets[path]) {
      Occurrence* o = h.copy->FindById(ps.occurrence);
      if (ps.position)
        o->position = *ps.position;
      if (ps.orientation)
        o->orientation = glm::normalize(*ps.orientation);
    }
    bool first = true;
    for (const MateSet& ms : mateSets[path]) {
      assembly::SetMateDofAt(*h.copy, ms.inner, ms.mate, ms.dof, ms.value,
                             subs);
      if (first) {
        h.driven.mate = ms.mate;
        h.driven.dof = ms.dof;
        h.driven.path = ms.inner;
        first = false;
      } else {
        h.driven.more.push_back({ms.mate, ms.dof, ms.inner});
      }
      h.solve = true;
    }
  }
  // A copy reads the copies below it: a mate at the top that names a face
  // inside a posed sub-assembly sees it posed.
  const assembly::AssemblyResolver posed =
      [&](uint64_t slot) -> const AssemblyDocument* {
    for (const auto& [p, h] : hosts)
      if (h.slot != 0 && h.slot == slot)
        return h.copy.get();
    return subs(slot);
  };
  auto pose = std::make_shared<DisplayPose>();
  std::vector<DisplayPoseOutcome::Solved>& rows = pose->solvedRows;
  // Deepest first, so a host solves against its posed insides.
  std::vector<Host*> order;
  for (auto& [p, h] : hosts)
    order.push_back(&h);
  std::sort(order.begin(), order.end(), [](const Host* a, const Host* b) {
    return a->path.size() > b->path.size();
  });
  for (Host* h : order) {
    if (!h->solve)
      continue;
    if (h->reuse != nullptr) {
      DisplayPoseOutcome::Solved s = h->reuse->row;
      s.reused = true;
      rows.push_back(std::move(s));
      continue;
    }
    const assembly::SolveReport rep =
        assembly::Solve(*h->copy, parts, posed, h->driven, /*diagnose=*/false);
    DisplayPoseOutcome::Solved s;
    s.path = h->path;
    s.name = h->name;
    s.erroredMates = rep.erroredMates;
    for (const Mate& m : h->copy->GetMates())
      if (MateErrored(m))
        s.errors.push_back("mate '" + m.name + "': " + m.error);
    for (const auto& im : rep.innerMates)
      if (!im.error.empty())
        s.errors.push_back("mate '" + im.name + "' in placement " +
                           std::to_string(im.occurrence) + ": " + im.error);
    // A relation the pose broke counts as an errored mate too
    // (SolveReport::erroredMates): name it, or the count has no text.
    for (const auto& r : h->copy->GetRelations())
      if (!r.error.empty())
        s.errors.push_back("relation '" + r.name + "': " + r.error);
    for (const auto& ir : rep.innerRelations)
      if (!ir.error.empty())
        s.errors.push_back("relation '" + ir.name + "' in placement " +
                           std::to_string(ir.occurrence) + ": " + ir.error);
    rows.push_back(std::move(s));
  }

  // ---- Every leaf where the copies put it ----------------------------------
  const auto active = hosts.find({});
  const AssemblyDocument& top =
      active != hosts.end() ? *active->second.copy : *state.assembly;
  auto flat = assembly::Flatten(top, parts, posed);
  if (!flat)
    Refuse("the posed assembly cannot be walked: " + flat.error());
  for (const Occurrence& o : top.GetOccurrences())
    pose->tops[o.id] = o.Rigid();
  for (const assembly::FlatInstance& inst : *flat) {
    std::vector<uint64_t> key{inst.rootOccurrenceId};
    key.insert(key.end(), inst.innerIds.begin(), inst.innerIds.end());
    pose->leaves[key] = inst.world;
  }
  StretchSprings(state, top, *flat, *pose, parts, posed, pose->springs);
  // Which spin turned each leaf: one leaf turned twice (named twice, or
  // named and riding another that is) is refused, not composed.
  std::map<std::vector<uint64_t>, std::vector<uint64_t>> turnedBy;
  for (const DisplayPoseRequest::Spin& sp : req.spins) {
    auto leaf = pose->leaves.find(sp.path);
    if (leaf == pose->leaves.end())
      Refuse("spin: no leaf part at " + PathText(sp.path) +
             " (a path from the active assembly down to a placed part)");
    const std::vector<uint64_t>& aboutPath =
        sp.about.empty() ? sp.path : sp.about;
    auto about = pose->leaves.find(aboutPath);
    if (about == pose->leaves.end())
      Refuse("spin: no leaf part at " + PathText(aboutPath) + " to turn about");
    const glm::dmat4 turn = Spin(about->second, sp.axis, sp.angleRad);
    // What rides on the part turns with it: a wheel's bolts and nuts ride
    // its rim (docs/parts/README.md#attached-and-mated), and a wheel turned
    // without them would leave them standing in the air. Riders of riders
    // too, and every leaf under a rider that is a sub-assembly.
    const AssemblyDocument& level = *WalkPath(state, sp.path, true).docs.back();
    const std::vector<uint64_t> prefix(sp.path.begin(), sp.path.end() - 1);
    std::vector<uint64_t> turned{sp.path.back()};
    for (size_t i = 0; i < turned.size(); i++)
      for (const Occurrence& o : level.GetOccurrences())
        if (o.attachedTo == turned[i] &&
            std::find(turned.begin(), turned.end(), o.id) == turned.end())
          turned.push_back(o.id);
    for (uint64_t id : turned) {
      std::vector<uint64_t> under = prefix;
      under.push_back(id);
      for (auto it = pose->leaves.lower_bound(under);
           it != pose->leaves.end() &&
           std::equal(under.begin(), under.end(), it->first.begin(),
                      it->first.begin() +
                          std::min(it->first.size(), under.size())) &&
           it->first.size() >= under.size();
           ++it) {
        auto [was, fresh] = turnedBy.emplace(it->first, sp.path);
        if (!fresh)
          Refuse("spins: the leaf at " + PathText(it->first) +
                 " is turned by the spin of " + PathText(was->second) +
                 " and by the spin of " + PathText(sp.path) +
                 " (what rides on a spun part turns with it)");
        it->second = turn * it->second;
      }
      if (under.size() == 1)
        pose->tops[id] = turn * pose->tops[id];
    }
  }

  pose->assembly = state.assembly->InstanceId();
  pose->stamp = stamp;
  pose->request = req;
  for (const auto& [path, h] : hosts)
    pose->hosts.push_back({path, h.slot, h.key, h.copy});
  for (const DisplayPoseOutcome::Solved& row : rows) {
    const Host& h = hosts.at(row.path);
    DisplayPose::SolvedHost& kept = pose->solved[row.path];
    kept.key = h.key;
    kept.copy = h.copy;
    kept.row = row;
    kept.row.reused = false;
  }
  pose->prepareSeconds = SecondsSince(t0);
  return pose;
}

DisplayPoseOutcome ShowDisplayPose(AppState& state,
                                   std::shared_ptr<const DisplayPose> pose) {
  const auto t0 = std::chrono::steady_clock::now();
  if (!state.assembly || pose->assembly != state.assembly->InstanceId() ||
      pose->stamp != DisplayPoseStamp(state))
    Refuse("the documents changed since the display pose was prepared");
  const DisplayPoseRequest& req = pose->request;
  const assembly::PartResolver parts = PartResolverFor(state);
  const assembly::AssemblyResolver subs = AssemblyResolverFor(state);
  const assembly::AssemblyResolver posed =
      [&](uint64_t slot) -> const AssemblyDocument* {
    for (const DisplayPose::PosedHost& h : pose->hosts)
      if (h.slot != 0 && h.slot == slot)
        return h.copy.get();
    return subs(slot);
  };
  DisplayPoseOutcome out;
  out.solved = pose->solvedRows;
  out.springs = pose->springs;
  const double prepared = pose->prepareSeconds;

  // ---- The routes the pose moved -------------------------------------------
  // Each drawn carried by its nodes (or kept, or solved below): only drawn,
  // never written (docs/assemblies/README.md#routes-at-a-display-pose).
  auto drawn = std::make_shared<DisplayPoseRoutes>();
  const std::shared_ptr<DisplayPoseRoutes> before = state.displayPoseRoutes;
  if (before) {
    drawn->serial = before->serial;
    drawn->solver = before->solver;
    drawn->bindings = std::move(before->bindings);
    drawn->dropped = before->dropped;
  }
  drawn->serial++;
  // What was asked of the solver is for the pose before: forgotten, and a
  // solve still running finishes into nothing.
  if (drawn->solver)
    drawn->solver->Clear();
  const bool solve =
      req.routes == PoseRoutes::Solving || req.routes == PoseRoutes::Solved;
  drawn->how = req.routes;
  uint64_t asked = 0;
  // Routes drawn as the pose before drew them, their moved tessellations
  // and GPU assets kept (not released below).
  std::set<std::vector<uint64_t>> carriedOver;
  for (const DisplayPose::PosedHost& h : pose->hosts) {
    const std::vector<uint64_t>& path = h.path;
    const AssemblyDocument& doc = *WalkPath(state, path, false).docs.back();
    // A host solved as in the pose before draws its routes
    // as that pose drew them -- the same runs carried the same way -- when
    // it asked the same of them and none was still solving
    // (docs/assemblies/README.md#a-pose-that-repeats-a-solve).
    const auto solvedAs = [&](const DisplayPose* p) {
      if (p == nullptr || p->assembly != pose->assembly)
        return false;
      const auto it = p->solved.find(path);
      return it != p->solved.end() && it->second.key == h.key;
    };
    if (solvedAs(state.displayPose.get()) && before &&
        before->how == req.routes) {
      bool same = true;
      for (const auto& [leaf, d] : before->byLeaf)
        same = same && !(d.host == path && d.solving);
      if (same) {
        for (const auto& [leaf, d] : before->byLeaf)
          if (d.host == path) {
            drawn->byLeaf[leaf] = d;
            carriedOver.insert(leaf);
            out.staleRoutes.push_back({path, d.route, d.name, d.movedMm,
                                       d.drawn, d.solving, d.endGapMm});
          }
        continue;
      }
    }
    std::shared_ptr<route::Leaves> leaves; // the posed bodies, when asked
    std::vector<route::Tube> tubes;
    const Route* prev = nullptr;
    for (const size_t oi : route::SolveOrder(h.copy->GetRoutes())) {
      if (prev != nullptr && prev->solved)
        tubes.push_back(route::MakeTube(*prev, prev->solved));
      const Route& r = h.copy->GetRoutes()[oi];
      prev = &r;
      double moved = 0.0;
      for (const RouteNode& n : r.nodes) {
        const Occurrence* was = doc.FindById(n.at.occurrenceId);
        const Occurrence* now = h.copy->FindById(n.at.occurrenceId);
        if (was == nullptr || now == nullptr)
          continue;
        const auto fWas =
            assembly::ConnectorLocalFrame(n.at, doc, parts, nullptr, subs);
        const auto fNow =
            assembly::ConnectorLocalFrame(n.at, *h.copy, parts, nullptr, posed);
        if (!fWas || !fNow)
          continue;
        const glm::dvec4 p(
            n.kind == RouteNodeKind::Via ? n.pointMm : glm::dvec3(0.0), 1.0);
        moved =
            std::max(moved, glm::length(glm::dvec3(was->Rigid() * *fWas * p) -
                                        glm::dvec3(now->Rigid() * *fNow * p)));
      }
      if (moved <= 1e-3)
        continue;
      std::vector<uint64_t> leaf = path;
      leaf.push_back(r.occurrenceId);
      DrawnRoute d;
      d.host = path;
      d.leaf = leaf;
      d.route = r.id;
      d.name = r.name;
      d.movedMm = moved;
      d.drawn = "kept";
      d.endGapMm = std::numeric_limits<double>::quiet_NaN();
      std::string noSection;
      const auto section =
          route::ResolveSection(r, state.projectRouteTypes, &noSection);
      const Occurrence* holder = doc.FindById(r.occurrenceId);
      route::Resolution was, now;
      if (section && r.solved && holder != nullptr) {
        was = route::Resolve(doc, r, *section, parts, subs);
        now = route::Resolve(*h.copy, r, *section, parts, posed);
      }
      if (section && r.solved && holder != nullptr && was.error.empty() &&
          now.error.empty() && was.nodes.size() == now.nodes.size()) {
        d.run = r.solved;
        d.lines = route::RunLines(*r.solved);
        d.partLocal = holder->Rigid();
        std::map<uint64_t, glm::dmat4> moves;
        for (size_t i = 0; i < now.nodes.size(); i++) {
          moves[now.nodes[i].id] =
              now.nodes[i].frame * glm::inverse(was.nodes[i].frame);
          d.nodesAt[now.nodes[i].id] = now.nodes[i].at;
          if (now.nodes[i].stop)
            d.stops[now.nodes[i].id] = now.nodes[i].at;
        }
        d.carry = route::CarryByNodes(d.lines, moves);
        for (const route::Carry::Line& cl : d.carry.lines)
          d.startTurn.push_back(cl.turn.empty() ? glm::dquat(1, 0, 0, 0)
                                                : cl.turn.front());
        const bool keep = req.routes == PoseRoutes::Kept;
        d.endGapMm = EndGap(d, keep);
        if (!keep)
          d.drawn = "carried";
        if (solve) {
          // As the live drag's re-route solves it
          // (docs/assemblies/routing.md#in-the-gui): a clearance against the
          // posed bodies, the routes before it as their document runs.
          RouteLiveSolver::Around field;
          if (r.clearanceMm && !r.solved->reads.Empty()) {
            if (!leaves)
              leaves = std::make_shared<route::Leaves>(*h.copy, parts, posed);
            if (leaves->Error().empty()) {
              uint64_t tubeKey = 0;
              std::vector<route::FieldLeaf> others =
                  route::TubeLeaves(r, now.nodes, route::SizeOf(*section),
                                    tubes, r.solved->reads, &tubeKey);
              field.field = route::WithTubes(leaves->Take(r.solved->reads),
                                             std::move(others));
              field.key =
                  route::CombineKeys(leaves->Key(r.solved->reads), tubeKey);
            }
          }
          if (!drawn->solver)
            drawn->solver = std::make_shared<RouteLiveSolver>();
          if (const char* ms = std::getenv("LOBOLE_TEST_POSE_ROUTE_MS")) {
            const int hold = std::atoi(ms);
            drawn->solver->SetBeforeSolve([hold](std::stop_token stop) {
              for (int i = 0; i < hold && !stop.stop_requested(); i += 10)
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            });
          }
          d.solveKey = now.key;
          d.solving = true;
          // Ids of the solver's own, never reused: a result is found by it.
          const uint64_t id = (drawn->serial << 20) | ++asked;
          drawn->asked[id] = leaf;
          drawn->solver->Submit(id, r, *section, std::move(now),
                                std::move(field));
        }
      }
      // The document's tessellations it was drawn from, when the pose
      // before drew it from the same run.
      if (before)
        if (const auto was = before->byLeaf.find(leaf);
            was != before->byLeaf.end() && was->second.run == d.run)
          d.bases = was->second.bases;
      DisplayPoseOutcome::StaleRoute row{path,    r.id,      r.name,    moved,
                                         d.drawn, d.solving, d.endGapMm};
      out.staleRoutes.push_back(std::move(row));
      drawn->byLeaf[leaf] = std::move(d);
    }
  }

  // ---- Shown ---------------------------------------------------------------
  out.leaves = pose->leaves.size();
  out.serial = drawn->serial;
  const bool first = state.displayPose == nullptr;
  // The same routes drawn moved as by the pose before: their instances
  // swapped and the rest pushed (SwapDisplayPoseRoutes). Another set: every
  // leaf placed again.
  const auto movedLeaves = [](const DisplayPoseRoutes* r) {
    std::set<std::vector<uint64_t>> leaves;
    if (r != nullptr)
      for (const auto& [k, d] : r->byLeaf)
        if (d.drawn != "kept")
          leaves.insert(k);
    return leaves;
  };
  bool resync = first || movedLeaves(before.get()) != movedLeaves(drawn.get());
  if (before) {
    for (const std::vector<uint64_t>& leaf : carriedOver)
      if (const auto it = before->byLeaf.find(leaf); it != before->byLeaf.end())
        it->second.moved.clear(); // the new pose's now
    ForgetDisplayPoseRouteAssets(state, true);
  }
  state.displayPose = std::move(pose);
  state.displayPoseRoutes = std::move(drawn);
  if (!resync) {
    for (const Occurrence& o : state.assembly->GetOccurrences())
      PushOccurrenceLive(state, o.id); // matrices only
    resync = !SwapDisplayPoseRoutes(state);
  }
  if (resync)
    state.gpu.syncedDocumentVersion = UINT64_MAX; // RT, pickers follow too
  out.seconds = prepared + SecondsSince(t0);
  return out;
}

void FinishDisplayPoseRoutes(AppState& state) {
  while (DisplayPoseRoutesSolving(state)) {
    (void)LandDisplayPoseRoutes(state);
    if (DisplayPoseRoutesSolving(state))
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
}

void ClearDisplayPose(AppState& state) {
  if (!state.displayPose)
    return;
  if (state.displayPoseRoutes) {
    ForgetDisplayPoseRouteAssets(state, true);
    // Kept for its solver's workers; what it drew and asked is gone.
    state.displayPoseRoutes->byLeaf.clear();
    state.displayPoseRoutes->asked.clear();
    state.displayPoseRoutes->bindings.clear();
    state.displayPoseRoutes->serial++;
    if (state.displayPoseRoutes->solver)
      state.displayPoseRoutes->solver->Clear();
  }
  state.displayPose.reset();
  state.gpu.syncedDocumentVersion = UINT64_MAX;
}

void DropStaleDisplayPose(AppState& state) {
  if (!state.displayPose)
    return;
  if (state.assembly &&
      state.assembly->InstanceId() == state.displayPose->assembly &&
      DisplayPoseStamp(state) == state.displayPose->stamp)
    return;
  LOG_INFO("display pose dropped: the document or the tab changed");
  ClearDisplayPose(state);
}

bool DisplayPoseLeaf(const AppState& state, uint64_t root,
                     const std::vector<uint64_t>& innerIds, glm::dmat4& world) {
  if (!state.displayPose)
    return false;
  std::vector<uint64_t> key{root};
  key.insert(key.end(), innerIds.begin(), innerIds.end());
  const auto it = state.displayPose->leaves.find(key);
  if (it == state.displayPose->leaves.end())
    return false;
  world = it->second;
  return true;
}

bool DisplayPoseTop(const AppState& state, uint64_t occurrence,
                    glm::dmat4& world) {
  if (!state.displayPose)
    return false;
  const auto it = state.displayPose->tops.find(occurrence);
  if (it == state.displayPose->tops.end())
    return false;
  world = it->second;
  return true;
}

bool LandDisplayPoseRoutes(AppState& state) {
  DisplayPoseRoutes* R = state.displayPoseRoutes.get();
  if (R == nullptr || !R->solver)
    return false;
  bool changed = false;
  for (RouteLiveSolver::Result& done : R->solver->Take()) {
    const auto a = R->asked.find(done.route);
    auto d = a == R->asked.end() ? R->byLeaf.end() : R->byLeaf.find(a->second);
    // Asked for another pose (the ids are the pose's own), or for another
    // resolution of this route: not this pose's run.
    if (d == R->byLeaf.end() || !d->second.solving ||
        d->second.solveKey != done.key) {
      R->dropped++;
      continue;
    }
    DrawnRoute& dr = d->second;
    dr.solving = false;
    changed = true;
    if (!done.error.empty() || done.lines.empty()) {
      LOG_INFO("display pose: route '{}' does not solve at the pose ({}); "
               "drawn carried",
               dr.name, done.error);
      continue;
    }
    route::Carry onto =
        route::CarryOnto(dr.lines, done.lines, dr.startTurn, dr.nodesAt);
    if (onto.lines.empty())
      continue; // another tree than the run's: stays carried
    dr.carry = std::move(onto);
    dr.drawn = "solved";
    dr.endGapMm = EndGap(dr, false);
    for (auto& [bi, t] : dr.moved)
      if (t) {
        if (state.meshRenderer && t->meshAsset != 0)
          state.meshRenderer->ReleaseAsset(t->meshAsset);
        if (state.outlineRenderer && t->outlineAsset != 0)
          state.outlineRenderer->ReleaseAsset(t->outlineAsset);
      }
    dr.moved.clear();
  }
  if (changed && state.displayPose && !SwapDisplayPoseRoutes(state))
    state.gpu.syncedDocumentVersion = UINT64_MAX;
  return changed;
}

bool DisplayPoseRoutesSolving(const AppState& state) {
  if (!state.displayPoseRoutes)
    return false;
  for (const auto& [k, d] : state.displayPoseRoutes->byLeaf)
    if (d.solving)
      return true;
  return false;
}

std::vector<DisplayPoseOutcome::StaleRoute>
DisplayPoseRouteRows(const AppState& state) {
  std::vector<DisplayPoseOutcome::StaleRoute> out;
  if (!state.displayPoseRoutes || !state.displayPose)
    return out;
  for (const auto& [k, d] : state.displayPoseRoutes->byLeaf)
    out.push_back(
        {d.host, d.route, d.name, d.movedMm, d.drawn, d.solving, d.endGapMm});
  return out;
}

std::shared_ptr<BodyTessellation>
DisplayPoseRouteBody(AppState& state, uint64_t root,
                     const std::vector<uint64_t>& innerIds, size_t body,
                     const std::shared_ptr<BodyTessellation>& base) {
  DisplayPoseRoutes* R = state.displayPoseRoutes.get();
  if (R == nullptr || !base || !state.displayPose)
    return nullptr;
  std::vector<uint64_t> key{root};
  key.insert(key.end(), innerIds.begin(), innerIds.end());
  const auto it = R->byLeaf.find(key);
  if (it == R->byLeaf.end() || it->second.drawn == "kept" ||
      it->second.carry.lines.empty())
    return nullptr;
  DrawnRoute& d = it->second;
  d.bases[body] = base;
  std::shared_ptr<BodyTessellation>& moved = d.moved[body];
  if (!moved) {
    // Each vertex bound once to its nearest point of the run, in the
    // assembly's frame the run is in.
    DisplayPoseRoutes::Binding& b = R->bindings[base.get()];
    if (b.base != base || b.run != d.run || b.partLocal != d.partLocal) {
      b = {};
      b.base = base;
      b.run = d.run;
      b.partLocal = d.partLocal;
      double reach = 1.0;
      for (const route::Solved::Branch& br : d.run->branches)
        reach = std::max(reach, 0.5 * br.diameterMm + 1.0);
      std::vector<glm::dvec3> pts;
      pts.reserve(base->vertices.size());
      for (const Vertex3D& v : base->vertices)
        pts.push_back(glm::dvec3(d.partLocal * glm::dvec4(v.position, 1.0)));
      // In chunks over the cores: each point's place is its own.
      constexpr size_t kChunk = 8192;
      const size_t chunks = (pts.size() + kChunk - 1) / kChunk;
      std::vector<std::vector<route::Bound>> parts(chunks);
      parallel::For(chunks, [&](size_t c) {
        const auto from = pts.begin() + static_cast<std::ptrdiff_t>(c * kChunk);
        const auto to =
            pts.begin() +
            static_cast<std::ptrdiff_t>(std::min(pts.size(), (c + 1) * kChunk));
        parts[c] =
            route::Bind(d.lines, std::vector<glm::dvec3>(from, to), reach);
      });
      for (std::vector<route::Bound>& part : parts)
        b.vertices.insert(b.vertices.end(), part.begin(), part.end());
      for (const std::vector<glm::vec3>& e : base->edges) {
        pts.clear();
        for (const glm::vec3& p : e)
          pts.push_back(glm::dvec3(d.partLocal * glm::dvec4(p, 1.0)));
        b.edges.push_back(route::Bind(d.lines, pts, reach));
      }
    }
    const glm::dmat4 toLocal = glm::inverse(d.partLocal);
    const glm::dmat3 turnIn(d.partLocal), turnOut(toLocal);
    auto t = std::make_shared<BodyTessellation>();
    t->solid = base->solid;
    t->indices = base->indices;
    t->triangleFaces = base->triangleFaces;
    t->vertices = base->vertices;
    // Pure arithmetic on vectors of their own: split over the cores.
    constexpr size_t kChunk = 8192;
    parallel::For((t->vertices.size() + kChunk - 1) / kChunk, [&](size_t c) {
      const size_t end = std::min(t->vertices.size(), (c + 1) * kChunk);
      for (size_t i = c * kChunk; i < end; i++) {
        Vertex3D& v = t->vertices[i];
        glm::dvec3 p(d.partLocal * glm::dvec4(v.position, 1.0)), n;
        route::Move(d.carry, b.vertices[i], p, turnIn * glm::dvec3(v.normal), p,
                    n);
        v.position = glm::vec3(toLocal * glm::dvec4(p, 1.0));
        v.normal = glm::vec3(glm::normalize(turnOut * n));
      }
    });
    if (state.outlineRenderer && !b.adjacency && !base->vertices.empty())
      b.adjacency = std::make_shared<const outline::EdgeAdjacency>(
          outline::BuildEdgeAdjacency(
              &base->vertices[0].position, base->vertices.size(),
              sizeof(Vertex3D), base->indices.data(), base->indices.size(),
              0.5f, &base->vertices[0].normal));
    if (b.adjacency) {
      outline::EdgeAdjacency a = *b.adjacency;
      for (size_t tri = 0;
           tri < a.triNormal.size() && 3 * tri + 2 < t->indices.size(); tri++) {
        const glm::vec3 p0 = t->vertices[t->indices[3 * tri]].position;
        const glm::vec3 p1 = t->vertices[t->indices[3 * tri + 1]].position;
        const glm::vec3 p2 = t->vertices[t->indices[3 * tri + 2]].position;
        const glm::vec3 n = glm::cross(p1 - p0, p2 - p0);
        const float l = glm::length(n);
        a.triNormal[tri] = l > 1e-12f ? n / l : glm::vec3(0.0f);
        a.triCentroid[tri] = (p0 + p1 + p2) / 3.0f;
      }
      t->outlineAdjacency = std::move(a);
    }
    t->edges = base->edges;
    for (size_t e = 0; e < t->edges.size() && e < b.edges.size(); e++)
      for (size_t i = 0; i < t->edges[e].size(); i++) {
        const glm::dvec3 p(d.partLocal * glm::dvec4(t->edges[e][i], 1.0));
        t->edges[e][i] = glm::vec3(
            toLocal *
            glm::dvec4(route::MovePoint(d.carry, b.edges[e][i], p), 1.0));
      }
    t->pick = FaceSelector::BuildPickGeometry(
        t->vertices, t->indices, t->triangleFaces, t->edges, t->solid, nullptr);
    moved = std::move(t);
  }
  // Its own GPU assets, held by the drawn route (a device rebuilt forgets
  // them: ForgetDisplayPoseRouteAssets).
  if (state.meshRenderer && moved->meshAsset == 0) {
    moved->meshAsset =
        state.meshRenderer->CreateAsset(moved->vertices, moved->indices);
    state.meshRenderer->RetainAsset(moved->meshAsset);
  }
  if (state.outlineRenderer && moved->outlineAsset == 0) {
    if (moved->outlineAdjacency)
      moved->outlineAsset = state.outlineRenderer->CreateAsset(
          moved->vertices, moved->indices, *moved->outlineAdjacency);
    else
      moved->outlineAsset =
          state.outlineRenderer->CreateAsset(moved->vertices, moved->indices);
    state.outlineRenderer->RetainAsset(moved->outlineAsset);
  }
  return moved;
}

void ForgetDisplayPoseRouteAssets(AppState& state, bool release) {
  if (!state.displayPoseRoutes)
    return;
  for (auto& [k, d] : state.displayPoseRoutes->byLeaf)
    for (auto& [bi, t] : d.moved) {
      if (!t)
        continue;
      if (release && state.meshRenderer && t->meshAsset != 0)
        state.meshRenderer->ReleaseAsset(t->meshAsset);
      if (release && state.outlineRenderer && t->outlineAsset != 0)
        state.outlineRenderer->ReleaseAsset(t->outlineAsset);
      t->meshAsset = 0;
      t->outlineAsset = 0;
    }
}

} // namespace ui
