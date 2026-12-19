// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/DisplayPose.h"

#include "common/Logger.h"
#include "core/Configuration.h"
#include "core/InputHash.h"
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"

#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>
#include <memory>
#include <set>
#include <stdexcept>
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
  std::unique_ptr<AssemblyDocument> copy;
  std::string name;
  bool solve = false;
  assembly::Driven driven;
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

glm::dmat4 Spin(const glm::dmat4& about, int axis, double angle) {
  glm::dvec3 a(0.0);
  a[axis] = 1.0;
  return about * glm::rotate(glm::dmat4(1.0), angle, a) * glm::inverse(about);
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

  // ---- Solved on the copies ------------------------------------------------
  for (auto& [path, h] : hosts) {
    h.copy = std::make_unique<AssemblyDocument>(*h.doc);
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
  DisplayPoseOutcome out;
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
    out.solved.push_back(std::move(s));
  }

  // ---- Every leaf where the copies put it ----------------------------------
  const auto active = hosts.find({});
  const AssemblyDocument& top =
      active != hosts.end() ? *active->second.copy : *state.assembly;
  auto flat = assembly::Flatten(top, parts, posed);
  if (!flat)
    Refuse("the posed assembly cannot be walked: " + flat.error());
  auto pose = std::make_shared<DisplayPose>();
  for (const Occurrence& o : top.GetOccurrences())
    pose->tops[o.id] = o.Rigid();
  for (const assembly::FlatInstance& inst : *flat) {
    std::vector<uint64_t> key{inst.rootOccurrenceId};
    key.insert(key.end(), inst.innerIds.begin(), inst.innerIds.end());
    pose->leaves[key] = inst.world;
  }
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

  // ---- The routes the pose moved -------------------------------------------
  for (const auto& [path, h] : hosts) {
    for (const Route& r : h.copy->GetRoutes()) {
      double moved = 0.0;
      for (const RouteNode& n : r.nodes) {
        const Occurrence* was = h.doc->FindById(n.at.occurrenceId);
        const Occurrence* now = h.copy->FindById(n.at.occurrenceId);
        if (was == nullptr || now == nullptr)
          continue;
        const auto fWas =
            assembly::ConnectorLocalFrame(n.at, *h.doc, parts, nullptr, subs);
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
      if (moved > 1e-3)
        out.staleRoutes.push_back({path, r.id, r.name, moved});
    }
  }

  // ---- Shown
  // -----------------------------------------------------------------
  pose->assembly = state.assembly->InstanceId();
  pose->stamp = DisplayPoseStamp(state);
  out.leaves = pose->leaves.size();
  const bool first = state.displayPose == nullptr;
  state.displayPose = std::move(pose);
  if (first)
    state.gpu.syncedDocumentVersion = UINT64_MAX; // RT, pickers follow too
  else
    for (const Occurrence& o : state.assembly->GetOccurrences())
      PushOccurrenceLive(state, o.id); // matrices only
  out.seconds =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - t0)
          .count();
  return out;
}

void ClearDisplayPose(AppState& state) {
  if (!state.displayPose)
    return;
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

} // namespace ui
