// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/OpeningActions.h"

#include "common/Logger.h"
#include "core/AssemblySolve.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/InputHash.h"
#include "core/MotionStudy.h"
#include "core/Opening.h"
#include "core/RouteMotion.h"
#include "core/RouteSolve.h"
#include "core/features/FlatPatternFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/OpeningFeature.h"
#include "core/io/Serialization.h"
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/RouteActions.h"

#include <glm/gtc/matrix_inverse.hpp>

#include <algorithm>
#include <chrono>
#include <deque>
#include <map>
#include <memory>
#include <optional>

namespace ui {

namespace {

uint64_t ActiveSlotId(const AppState& state) {
  return state.activePart >= 0 &&
                 static_cast<size_t>(state.activePart) < state.parts.size()
             ? state.parts[static_cast<size_t>(state.activePart)].id
             : 0;
}

// The save stamp each part was left at by an assembly's own write of its
// Opening feature, by the document's instance: the edit refusal lets that
// change through and no other.
std::map<uint64_t, uint64_t>& WrittenStamps() {
  static std::map<uint64_t, uint64_t> stamps;
  return stamps;
}

CommandStack* StackOf(AppState& state, Document& part) {
  if (state.document.get() == &part)
    return state.commands.get();
  for (PartSlot& slot : state.parts)
    if (slot.doc.get() == &part)
      return slot.commands.get();
  return nullptr;
}

std::string SlotName(const AppState& state, uint64_t slot) {
  for (const PartSlot& s : state.parts)
    if (s.id == slot)
      return s.name;
  return "slot " + std::to_string(slot);
}

std::string Label(const Opening& o) {
  return o.name.empty()
             ? "opening " + std::to_string(o.id)
             : "opening '" + o.name + "' (id " + std::to_string(o.id) + ")";
}

// The feature of `doc` holding assembly `asmSlot`'s openings through body
// `bodyId`, and its index.
OpeningFeature* FeatureOf(const Document& doc, uint64_t asmSlot,
                          uint64_t bodyId, size_t* index = nullptr) {
  for (size_t i = 0; i < doc.FeatureCount(); i++)
    if (auto* f = dynamic_cast<OpeningFeature*>(
            const_cast<Feature*>(doc.GetFeature(i)));
        f != nullptr && f->assembly == asmSlot && f->bodyId == bodyId) {
      if (index)
        *index = i;
      return f;
    }
  return nullptr;
}

// Where a new Opening feature goes: last, before a flat pattern at the end
// (it flattens what the features before it made, the opening with them).
size_t InsertionIndex(const Document& doc) {
  size_t at = doc.FeatureCount();
  while (at > 0 &&
         dynamic_cast<const FlatPatternFeature*>(doc.GetFeature(at - 1)))
    at--;
  return at;
}

std::string ChainOf(uint64_t occ, const std::vector<uint64_t>& inner) {
  std::string s = std::to_string(occ);
  for (const uint64_t id : inner)
    s += "/" + std::to_string(id);
  return s;
}

void HashMat(inputhash::Hasher& h, const glm::dmat4& m) {
  for (int c = 0; c < 4; c++)
    for (int r = 0; r < 4; r++)
      h.F64(m[c][r]);
}

// One opening resolved where things stand: its panel and what passes,
// carried into the panel part's frame, and the key of all of it.
struct Resolved {
  Opening* o = nullptr;
  std::string error;
  uint64_t slot = 0; // the panel's part
  uint64_t body = 0; // the body cut
  uint64_t key = 0;
  glm::dmat4 world{1.0}; // the panel's placement
  std::string panelName;
  const Document* placed = nullptr; // the panel as placed (its configuration)
  std::vector<opening::Passing> passing;
  std::vector<uint64_t> alsoShownBy;
  // Over a motion study: the study, and once solved what passes at each of
  // its samples (parallel to `passing`).
  const MotionStudy* study = nullptr;
  std::vector<std::vector<opening::Passing>> posed;
  // A grommet seated in the cut: its occurrence, the Frame stating its
  // hole and bore, and that frame in the grommet part's space.
  struct Grommet {
    Occurrence* occ = nullptr;
    std::string frame;
    double holeMm = 0.0;
    std::optional<double> boreMm;
    glm::dmat4 frameInPart{1.0};
  };
  std::optional<Grommet> grommet;
};

// A route's run as it stands at one pose, by route id: what Resolve reads
// instead of the route's own solve when posing an opening over a study.
using Runs = std::map<uint64_t, std::shared_ptr<const route::Solved>>;

// A part's history as the openings read it: up to its first Opening
// feature, so a cut written does not move what the motion is keyed by.
uint64_t HistoryBeforeOpenings(const Document& doc) {
  for (size_t i = 0; i < doc.FeatureCount(); i++)
    if (dynamic_cast<const OpeningFeature*>(doc.GetFeature(i)) != nullptr)
      return i > 0 ? doc.ChainHashAt(i - 1) : 1;
  return doc.TipChainHash() != 0 ? doc.TipChainHash() : doc.InstanceId();
}

// What a study's poses depend on: its driver and range, and the
// assembly's placements, mates, relations and configurations through every
// sub-assembly, and every part placed by its history before the openings.
// Not motion::InputKey: that hashes the parts' bodies, which the opening's
// own cut changes, and the clash check, which the poses do not read.
uint64_t MotionKey(AppState& state, const AssemblyDocument& asmDoc,
                   const MotionStudy& study) {
  inputhash::Hasher h;
  h.Str("opening-motion/1");
  nlohmann::json def = DocumentIO::MotionStudyToJson(study);
  for (const char* k : {"id", "name", "check_clash", "clash_mode",
                        "clash_deflection_mm", "clash_deflection_mm_expr"})
    def.erase(k);
  h.Json(def);
  const auto kinematics = [&](const AssemblyDocument& d) {
    for (const Occurrence& o : d.GetOccurrences())
      h.Json(DocumentIO::OccurrenceToJson(o));
    for (const Mate& m : d.GetMates())
      h.Json(DocumentIO::MateToJson(m));
    for (const Relation& r : d.GetRelations())
      h.Json(DocumentIO::RelationToJson(r));
    for (const Configuration& c : d.GetConfigurations())
      h.Json(DocumentIO::ConfigurationToJson(c));
    h.U64(d.ActiveConfiguration());
  };
  kinematics(asmDoc);
  const assembly::PartResolver parts = PartResolverFor(state);
  const assembly::AssemblyResolver assemblies = AssemblyResolverFor(state);
  for (const auto& [id, version] :
       assembly::SubtreeVersions(asmDoc, parts, assemblies)) {
    (void)version;
    if (const AssemblyDocument* sub = assemblies(id)) {
      h.U64(id);
      kinematics(*sub);
    }
  }
  for (const auto& [part, configuration] :
       assembly::SubtreePartConfigurations(asmDoc, assemblies)) {
    h.U64(part);
    h.U64(configuration);
    const Document* doc = parts(part, configuration);
    h.U64(doc ? HistoryBeforeOpenings(*doc) : 0);
  }
  return h.Digest();
}

// A study's poses, solved without its clash check, by MotionKey: the
// openings over one study share one run, and a solve that moved nothing
// the poses read runs nothing.
std::shared_ptr<const motion::Result>
MotionPoses(AppState& state, const AssemblyDocument& asmDoc,
            const MotionStudy& study, uint64_t key, std::string* why) {
  static std::deque<std::pair<uint64_t, std::shared_ptr<const motion::Result>>>
      cache;
  for (const auto& [k, run] : cache)
    if (k == key)
      return run;
  MotionStudy poses = study;
  poses.checkClash = false;
  auto run = std::make_shared<const motion::Result>(motion::Run(
      asmDoc, PartResolverFor(state), AssemblyResolverFor(state), poses));
  if (!run->error.empty()) {
    *why = "its motion study '" + study.name + "' does not run: " + run->error;
    return nullptr;
  }
  size_t unsolved = 0;
  for (const motion::Sample& smp : run->samples)
    unsolved += smp.solved ? 0 : 1;
  if (run->cancelled || run->samples.empty() || unsolved > 0) {
    *why = "its motion study '" + study.name +
           "': " + std::to_string(unsolved) + " of " +
           std::to_string(run->samples.size()) +
           " samples do not solve, so what passes there is unknown";
    return nullptr;
  }
  cache.emplace_back(key, run);
  if (cache.size() > 8)
    cache.pop_front();
  return run;
}

// What the panel's body was before the opening's feature: the input the
// cut is solved against, and the history's key up to it.
struct Input {
  uint64_t hash = 0;
  std::vector<Body> bodies;
  std::string error;
};

Input InputOf(const Document& placed, uint64_t asmSlot, uint64_t bodyId) {
  Input in;
  size_t idx = 0;
  const bool has = FeatureOf(placed, asmSlot, bodyId, &idx) != nullptr;
  const size_t before = has ? idx : InsertionIndex(placed);
  in.hash = before > 0 ? placed.ChainHashAt(before - 1) : 0;
  // From the regeneration cache, or -- a part whose bodies an open
  // installed from its saved geometry -- its history up to there rebuilt
  // once (BodiesBefore), not at every sync: each route edit ends in one.
  in.bodies = *BodiesBefore(placed, before);
  return in;
}

// The grommet `o`'s allowance names, checked: one route passes, nothing
// else sizes the hole, and the part is free to be seated -- a placed part,
// not the panel, fixed, mated or riding anything else -- with one Frame
// stating panel_hole_mm. "" or why not.
std::string ResolveGrommet(const AssemblyDocument& asmDoc, Opening& o,
                           const std::vector<assembly::FlatInstance>& flat,
                           Resolved& r) {
  if (o.through.size() != 1 || o.through.front().route == 0)
    return "a grommet is seated where one route passes: `through` names "
           "one route";
  if (o.clearanceMm)
    return "a grommet's hole is its own (its Frame's panel_hole_mm): "
           "clearance_mm is not read, leave it unset";
  if (o.shape && *o.shape != OpeningShape::Round)
    return "a grommet's hole is round: leave shape unset";
  if (o.study != 0)
    return "a grommet's hole is its own size, so a motion moves the run in "
           "it, not the hole: leave study unset";
  const uint64_t id = o.allowance->part;
  Occurrence* occ = const_cast<AssemblyDocument&>(asmDoc).FindById(id);
  if (occ == nullptr)
    return "its grommet's occurrence " + std::to_string(id) + " is gone";
  const std::string name = "its grommet '" + occ->name + "'";
  if (occ->refKind != OccurrenceRef::Part)
    return name + " is a sub-assembly: a grommet is a placed part";
  if (id == o.panelOccurrence)
    return name + " is its panel";
  if (occ->fixed)
    return name + " is fixed: the opening places it, so it is not";
  for (const Mate& m : asmDoc.GetMates())
    if (m.a.occurrenceId == id || m.b.occurrenceId == id)
      return name + " is placed by mate '" + m.name +
             "': the opening places it, so nothing else does";
  if (occ->attachedTo != 0 && occ->attachedTo != o.panelOccurrence) {
    const Occurrence* other = asmDoc.FindById(occ->attachedTo);
    return name + " rides '" + (other ? other->name : std::string("?")) +
           "': the opening seats it on its panel";
  }
  if (const Occurrence* panel = asmDoc.FindById(o.panelOccurrence);
      panel != nullptr && panel->attachedTo != 0)
    return "its panel '" + panel->name +
           "' rides another occurrence: a grommet rides a panel placed "
           "itself";
  const assembly::FlatInstance* inst = nullptr;
  for (const assembly::FlatInstance& f : flat)
    if (f.rootOccurrenceId == id && f.innerIds.empty())
      inst = &f;
  if (inst == nullptr || inst->part == nullptr)
    return name + " places no part here (suppressed?)";
  Resolved::Grommet g;
  g.occ = occ;
  std::vector<std::string> found;
  for (const auto& f : inst->part->GetFeatures())
    if (const auto* fr = dynamic_cast<const FrameFeature*>(f.get());
        fr != nullptr && fr->route && fr->route->panelHoleMm) {
      found.push_back(fr->GetName());
      g.frame = fr->GetName();
      g.holeMm = fr->route->panelHoleMm->value;
      g.boreMm = fr->route->boreMm.value;
      g.frameInPart = fr->Matrix();
    }
  if (found.empty())
    return name + " has no Frame whose route block states panel_hole_mm, "
                  "the hole it is fitted in";
  if (found.size() > 1) {
    std::string list;
    for (const std::string& f : found)
      list += (list.empty() ? "'" : ", '") + f + "'";
    return name + " has " + std::to_string(found.size()) +
           " Frames stating panel_hole_mm (" + list +
           "): a grommet is seated by one";
  }
  r.grommet = std::move(g);
  return {};
}

// `runs`, when given: the routes' runs at a pose of a study (PosePassing),
// read instead of their own solves; the key and the study are not.
Resolved Resolve(AppState& state, const AssemblyDocument& asmDoc,
                 uint64_t asmSlot, Opening& o,
                 const std::vector<assembly::FlatInstance>& flat,
                 const Runs* runs = nullptr) {
  Resolved r;
  r.o = &o;
  // The panel: a leaf part of the walk.
  const assembly::FlatInstance* panel = nullptr;
  for (const assembly::FlatInstance& inst : flat)
    if (inst.rootOccurrenceId == o.panelOccurrence &&
        inst.innerIds == o.panelPath) {
      panel = &inst;
      break;
    }
  if (panel == nullptr) {
    const Occurrence* occ = asmDoc.FindById(o.panelOccurrence);
    r.error = occ == nullptr
                  ? "its panel's occurrence " +
                        std::to_string(o.panelOccurrence) + " is gone"
              : occ->refKind == OccurrenceRef::Assembly && o.panelPath.empty()
                  ? "its panel '" + occ->name +
                        "' is a sub-assembly: name the part in it "
                        "(panel inner_path)"
                  : "its panel (" + ChainOf(o.panelOccurrence, o.panelPath) +
                        ") is not a part placed here, or is suppressed";
    return r;
  }
  if (panel->mirrored) {
    r.error = "its panel '" + panel->path +
              "' is placed mirrored: an opening is cut through a placement "
              "of the part as modelled";
    return r;
  }
  if (IsRoutePart(state, panel->partId)) {
    r.error = "its panel '" + panel->path + "' is a route's part";
    return r;
  }
  r.slot = panel->partId;
  r.world = panel->world;
  r.panelName = panel->path;
  r.placed = panel->part;
  for (const assembly::FlatInstance& inst : flat)
    if (inst.partId == panel->partId && &inst != panel)
      r.alsoShownBy.push_back(inst.rootOccurrenceId);
  const glm::dmat4 toPart = glm::inverse(panel->world);
  // The body: the one named, else the only one there is.
  std::vector<uint64_t> bodies;
  for (const Body& b : panel->part->GetBodies())
    if (!b.reference)
      bodies.push_back(b.createdBy);
  if (o.panelBody != 0) {
    if (std::find(bodies.begin(), bodies.end(), o.panelBody) == bodies.end()) {
      r.error = "its panel '" + panel->path + "' has no body made by feature " +
                std::to_string(o.panelBody);
      return r;
    }
    r.body = o.panelBody;
  } else if (bodies.size() == 1) {
    r.body = bodies.front();
  } else {
    std::string ids;
    for (const uint64_t b : bodies)
      ids += (ids.empty() ? "" : ", ") + std::to_string(b);
    r.error =
        "its panel '" + panel->path + "' has " + std::to_string(bodies.size()) +
        " bodies: name the one it goes through (panel body_id: " + ids + ")";
    return r;
  }
  inputhash::Hasher h;
  h.U64(opening::kRevision);
  h.U64(asmSlot);
  h.Json(DocumentIO::OpeningToJson(o));
  h.U64(r.slot);
  h.U64(r.body);
  HashMat(h, r.world);
  if (o.study != 0 && runs == nullptr) {
    r.study = asmDoc.FindMotionStudyById(o.study);
    if (r.study == nullptr) {
      r.error = "its motion study " + std::to_string(o.study) + " is gone";
      return r;
    }
    h.U64(MotionKey(state, asmDoc, *r.study));
  }
  if (o.allowance) {
    if (std::string why = opening::AllowanceProblem(*o.allowance);
        !why.empty()) {
      r.error = why;
      return r;
    }
    if (o.allowance->part != 0) {
      r.error = ResolveGrommet(asmDoc, o, flat, r);
      if (!r.error.empty())
        return r;
      const Resolved::Grommet& g = *r.grommet;
      h.Json(DocumentIO::OccurrenceToJson(*g.occ));
      h.Str(g.frame);
      h.F64(g.holeMm);
      h.F64(g.boreMm.value_or(-1.0));
      HashMat(h, g.frameInPart);
    }
  }
  for (size_t i = 0; i < o.through.size(); i++) {
    const OpeningThrough& t = o.through[i];
    opening::Passing p;
    p.through = i;
    if (t.route != 0) {
      const Route* route = asmDoc.FindRouteById(t.route);
      if (route == nullptr) {
        r.error =
            "route " + std::to_string(t.route) + " it lets through is gone";
        return r;
      }
      p.what = "route '" + route->name + "'";
      const route::Solved* run = route->solved.get();
      if (runs != nullptr) {
        const auto it = runs->find(t.route);
        run = it == runs->end() ? nullptr : it->second.get();
      } else if (!route->error.empty()) {
        run = nullptr;
      }
      if (run == nullptr) {
        r.error = p.what + " does not build" +
                  (route->error.empty() ? std::string{} : ": " + route->error);
        return r;
      }
      const route::Solved& s = *run;
      if (t.branch && *t.branch >= s.branches.size()) {
        r.error = p.what + " has " + std::to_string(s.branches.size()) +
                  " branches, no branch " + std::to_string(*t.branch);
        return r;
      }
      double dia = 0.0;
      for (size_t b = 0; b < s.branches.size(); b++) {
        if (t.branch && *t.branch != b)
          continue;
        std::vector<glm::dvec3> line;
        line.reserve(s.branches[b].samples.size());
        for (const glm::dvec3& q : s.branches[b].samples)
          line.push_back(glm::dvec3(toPart * glm::dvec4(q, 1.0)));
        p.lines.push_back(std::move(line));
        dia = std::max(dia, s.branches[b].diameterMm);
      }
      p.radiusMm = dia / 2.0;
      p.shape = o.shape.value_or(OpeningShape::Round);
      h.U64(route->solvedKey);
      h.U64(route->solvedFieldKey);
      // A solve of the same key is the same run; one taken off a saved
      // solution carries the key it was solved at.
      h.U64(s.samples.size());
    } else {
      bool found = false;
      for (const assembly::FlatInstance& inst : flat) {
        if (inst.rootOccurrenceId != t.occurrenceId ||
            inst.innerIds.size() < t.innerPath.size() ||
            !std::equal(t.innerPath.begin(), t.innerPath.end(),
                        inst.innerIds.begin()))
          continue;
        found = true;
        if (&inst == panel) {
          r.error = "its panel cannot pass through itself";
          return r;
        }
        if (!inst.visible || inst.part == nullptr)
          continue;
        if (p.what.empty())
          p.what = "'" + inst.path + "'";
        const glm::dmat4 m = toPart * inst.world;
        for (const Body& b : inst.part->GetBodies())
          if (!b.reference)
            p.bodies.push_back(b.shape.Transformed(m));
        h.U64(inst.partId);
        h.U64(inst.configurationId);
        h.U64(inst.mirrored ? 1 : 0);
        h.U64(inst.part->TipChainHash() != 0 ? inst.part->TipChainHash()
                                             : inst.part->InstanceId());
        HashMat(h, inst.world);
      }
      if (!found) {
        const Occurrence* occ = asmDoc.FindById(t.occurrenceId);
        r.error = occ == nullptr
                      ? "occurrence " + std::to_string(t.occurrenceId) +
                            " it lets through is gone"
                      : "'" + occ->name + "' places no part it can let through";
        return r;
      }
      if (p.bodies.empty()) {
        r.error = p.what + " has no visible body to let through";
        return r;
      }
      p.shape = o.shape.value_or(OpeningShape::Outline);
    }
    r.passing.push_back(std::move(p));
  }
  r.key = h.Digest();
  return r;
}

// The clearance each thing passing is given: the opening's, else a route's
// own; "" or why there is none.
std::string Clearances(const AssemblyDocument& asmDoc, const Opening& o,
                       std::vector<double>& out) {
  out.clear();
  // A grommet's hole is its own: the run is crossed bare and the hole set
  // round it (SolveGroup).
  if (o.allowance && o.allowance->part != 0) {
    out.assign(o.through.size(), 0.0);
    return {};
  }
  // A trim's allowance on top of the gap.
  const double trim = o.allowance && o.allowance->mm ? *o.allowance->mm : 0.0;
  for (const OpeningThrough& t : o.through) {
    if (o.clearanceMm) {
      out.push_back(*o.clearanceMm + trim);
      continue;
    }
    const Route* r = t.route != 0 ? asmDoc.FindRouteById(t.route) : nullptr;
    if (r != nullptr && r->clearanceMm) {
      out.push_back(*r->clearanceMm + trim);
      continue;
    }
    return "no clearance: state the gap left all round (clearance_mm)" +
           std::string(t.route != 0 ? ", or give the route a clearance_mm"
                                    : "") +
           " -- no gap is right for every panel";
  }
  return {};
}

// A sheet-metal body's bends, named by the features that made them.
std::vector<opening::Bend> BendsOf(const Document& part, const Body& body) {
  std::vector<opening::Bend> out;
  for (const BendRegion& b : body.bends) {
    if (b.flat)
      continue;
    opening::Bend nb;
    const Feature* f = part.FindFeatureById(b.featureId);
    nb.name = f != nullptr ? f->GetName()
                           : "made by feature " + std::to_string(b.featureId);
    nb.axisOrigin = b.axisOrigin;
    nb.axisDir = b.axisDir;
    nb.radiusMm = b.radius;
    out.push_back(std::move(nb));
  }
  return out;
}

// What passes through `m`'s panel at each sample of its study, in the
// panel part's frame there: the assembly posed as the sample left it
// (route::PosedAt), each route let through held as a motion holds it and
// built there (route::OverMotion, route::ResolveHeld). "" or why not.
std::string PosePassing(AppState& state, const AssemblyDocument& asmDoc,
                        uint64_t asmSlot, Resolved& m) {
  m.posed.clear();
  const MotionStudy& study = *m.study;
  std::string why;
  const auto run =
      MotionPoses(state, asmDoc, study, MotionKey(state, asmDoc, study), &why);
  if (!run)
    return why;
  const assembly::PartResolver parts = PartResolverFor(state);
  const assembly::AssemblyResolver assemblies = AssemblyResolverFor(state);
  std::vector<const Route*> routes;
  for (const OpeningThrough& t : m.o->through)
    if (t.route != 0)
      if (const Route* r = asmDoc.FindRouteById(t.route))
        routes.push_back(r);
  std::vector<route::RouteMotion> held;
  std::vector<route::Section> sections;
  if (!routes.empty()) {
    route::MotionIn in;
    in.asmDoc = &asmDoc;
    in.parts = parts;
    in.assemblies = assemblies;
    in.run = run.get();
    in.projectTypes = state.projectRouteTypes;
    in.routes = routes;
    in.clearance = false;
    held = route::OverMotion(in);
    for (size_t k = 0; k < routes.size(); k++) {
      if (!held[k].error.empty())
        return "route '" + routes[k]->name + "' over study '" + study.name +
               "': " + held[k].error;
      const auto sec =
          route::ResolveSection(*routes[k], state.projectRouteTypes, &why);
      if (!sec)
        return "route '" + routes[k]->name + "': " + why;
      sections.push_back(*sec);
    }
  }
  for (size_t si = 0; si < run->samples.size(); si++) {
    const motion::Sample& smp = run->samples[si];
    const std::string at =
        "at sample " + std::to_string(si) + " of study '" + study.name + "'";
    const AssemblyDocument posed = route::PosedAt(asmDoc, smp);
    auto flat = assembly::Flatten(posed, parts, assemblies);
    if (!flat)
      return at + " the assembly cannot be walked: " + flat.error();
    Runs runs;
    for (size_t k = 0; k < routes.size(); k++) {
      const route::Resolution res =
          route::ResolveHeld(held[k], posed, sections[k], parts, assemblies);
      std::shared_ptr<const route::Solved> built =
          res.error.empty()
              ? route::Build(held[k].heldRoute, sections[k], res, &why)
              : nullptr;
      if (!built)
        return "route '" + routes[k]->name + "' does not build " + at + ": " +
               (res.error.empty() ? why : res.error);
      runs[routes[k]->id] = std::move(built);
    }
    Resolved here = Resolve(state, posed, asmSlot, *m.o, *flat, &runs);
    if (!here.error.empty())
      return at + ", " + here.error;
    if (here.slot != m.slot || here.body != m.body)
      return at + ", its panel is another part";
    m.posed.push_back(std::move(here.passing));
  }
  return {};
}

// Where a crossing's least gap is measured: each pose's crossing it
// holds, with what passes there (`pose` 0: as things stand; s: the study's
// sample s - 1).
struct GapSource {
  opening::Crossing crossing;
  size_t pose = 0;
};

const opening::Passing* PassingAt(const Resolved& m, size_t pose,
                                  size_t through) {
  const std::vector<opening::Passing>& list =
      pose == 0 ? m.passing : m.posed.at(pose - 1);
  for (const opening::Passing& p : list)
    if (p.through == through)
      return &p;
  return nullptr;
}

// opening::Build's solves and the gaps measured on this thread
// (OpeningWorkOnThisThread).
thread_local size_t t_openingWork = 0;

// The least gap at each of the report's crossings, over the poses it holds,
// on the panel as built.
void MeasureGaps(const Resolved& m,
                 const std::vector<std::vector<GapSource>>& sources,
                 const CADShape& built, opening::Report& rep) {
  t_openingWork++;
  rep.gapMm.assign(rep.crossings.size(), std::nullopt);
  rep.gapSample.assign(rep.crossings.size(), -1);
  for (size_t c = 0; c < rep.crossings.size() && c < sources.size(); c++)
    for (const GapSource& src : sources[c]) {
      const opening::Passing* p = PassingAt(m, src.pose, src.crossing.through);
      if (p == nullptr)
        continue;
      const std::optional<double> g = opening::GapAt(src.crossing, *p, built);
      if (g && (!rep.gapMm[c] || *g < *rep.gapMm[c])) {
        rep.gapMm[c] = g;
        rep.gapSample[c] = static_cast<int>(src.pose) - 1;
      }
    }
}

// MeasureGaps, kept by the member's key and the panel as built (`builtKey`:
// its part's chain hash and the body), so an undo or a redo measures
// nothing; 0 for either keeps nothing.
void MeasureGapsKept(const Resolved& m, uint64_t memberKey, uint64_t builtKey,
                     const std::vector<std::vector<GapSource>>& sources,
                     const CADShape& built, opening::Report& rep);

// A grommet's hole in place of the run's own: one crossing, the circle of
// its panel_hole_mm round the centre of the run's section there (crossed
// bare, round), which must lie inside it. "" or why not.
std::string SeatHole(const Resolved& m, std::vector<opening::Crossing>& cs,
                     const std::vector<std::vector<GapSource>>& sources) {
  (void)sources;
  const Resolved::Grommet& g = *m.grommet;
  if (cs.size() != 1)
    return m.passing.front().what + " crosses '" + m.panelName + "' " +
           std::to_string(cs.size()) +
           " times: a grommet is seated where it crosses once";
  opening::Crossing& c = cs.front();
  if (!c.shaped.circle)
    return "a grommet's hole is round";
  if (2.0 * c.shaped.radius > g.holeMm + 1e-9)
    return m.passing.front().what + "'s section through '" + m.panelName +
           "' is " + std::to_string(2.0 * c.shaped.radius).substr(0, 6) +
           " mm across, wider than grommet '" + g.occ->name + "''s " +
           std::to_string(g.holeMm).substr(0, 6) + " mm panel hole";
  c.shaped.radius = g.holeMm / 2.0;
  c.region = {opening::LoopPath(c.shaped)};
  return {};
}

// Seats `m`'s grommet in the hole crossing `c` made: its Frame's origin on
// the face's centre of the hole, its Z the face's normal (out of the panel
// on the side the run enters), its X the face's own; riding the panel's
// occurrence as a fastener rides its hole, so it moves with the panel and
// the next solve moves it with the run. True when it moved.
bool SeatGrommet(AssemblyDocument& asmDoc, const Resolved& m,
                 const opening::Crossing& c) {
  const Resolved::Grommet& g = *m.grommet;
  const Occurrence* root = asmDoc.FindById(m.o->panelOccurrence);
  Occurrence* occ = asmDoc.FindById(g.occ->id);
  if (root == nullptr || occ == nullptr || !c.shaped.circle)
    return false;
  const glm::dvec3 z = glm::normalize(c.plane.normal);
  const glm::dvec3 x = glm::normalize(c.plane.xDir);
  glm::dmat4 at(1.0);
  at[0] = glm::dvec4(x, 0.0);
  at[1] = glm::dvec4(glm::cross(z, x), 0.0);
  at[2] = glm::dvec4(z, 0.0);
  at[3] = glm::dvec4(c.plane.From(c.shaped.center), 1.0);
  const glm::dmat4 world = m.world * at * glm::inverse(g.frameInPart);
  const glm::dmat4 rel = glm::inverse(root->Rigid()) * world;
  const glm::dvec3 offset(rel[3]);
  const glm::dquat rot = glm::normalize(glm::quat_cast(glm::dmat3(rel)));
  if (occ->attachedTo == root->id && !occ->attachSeat.IsSet() &&
      glm::length(occ->attachOffset - offset) < 1e-7 &&
      std::abs(glm::dot(occ->attachRotation, rot)) > 1.0 - 1e-12)
    return false;
  occ->attachedTo = root->id;
  occ->attachOffset = offset;
  occ->attachRotation = rot;
  occ->attachSeat = AttachSeat{};
  occ->attachSearched = true; // seated by the opening, not on a hole found
  occ->attachError.clear();
  occ->attachWarning.clear();
  // (settled as a solve's pose is: within a nanometre of the saved pose
  // it is written as saved, so a reopened car does not read as moved)
  glm::dvec3 pos;
  glm::dquat q;
  assembly::DecomposeRigid(world, pos, q);
  if (assembly::PoseToWrite(pos, q, asmDoc, *occ)) {
    occ->position = pos;
    occ->orientation = q;
  }
  return true;
}

// ---- Each opening's solve kept by its key
// (docs/assemblies/routing.md#how-an-opening-is-solved)

// What one opening's own solve found, before its body's openings are
// merged: its crossings, each with what its least gap is measured over, or
// why it does not solve; over a study, what passed at each sample.
struct MemberSolve {
  opening::Solved all;
  std::vector<std::vector<GapSource>> sources;
  std::vector<std::vector<opening::Passing>> posed;
};

// What that solve reads: opening::Build's asks, one per thing passing.
struct MemberAsk {
  uint64_t key = 0;
  opening::Ask base; // the panel body, its name, bends and sheet
  std::vector<opening::Passing> passing;            // as things stand
  std::vector<double> clearance;                    // per passing
  std::vector<std::vector<opening::Passing>> posed; // a study's samples
  std::string study;                                // its name
};

MemberSolve SolveMember(const MemberAsk& a) {
  t_openingWork++;
  MemberSolve out;
  out.posed = a.posed;
  opening::Solved& all = out.all;
  const auto passingAt = [&](size_t pose,
                             size_t through) -> const opening::Passing* {
    const std::vector<opening::Passing>& list =
        pose == 0 ? a.passing : a.posed.at(pose - 1);
    for (const opening::Passing& p : list)
      if (p.through == through)
        return &p;
    return nullptr;
  };
  // One ask per thing passing: each its own clearance; over a study, at
  // every pose, united.
  for (size_t i = 0; i < a.passing.size() && all.error.empty(); i++) {
    opening::Ask ask = a.base;
    ask.clearanceMm = a.clearance[i];
    std::vector<std::vector<opening::Crossing>> poses;
    for (size_t pose = 0; pose <= a.posed.size() && all.error.empty(); pose++) {
      const opening::Passing* p = passingAt(pose, a.passing[i].through);
      if (p == nullptr) {
        all.error = a.passing[i].what + " is not there at sample " +
                    std::to_string(pose - 1);
        break;
      }
      ask.passing = {*p};
      opening::Solved one = opening::Build(ask);
      if (!one.error.empty())
        all.error = pose == 0 ? one.error
                              : "at sample " + std::to_string(pose - 1) +
                                    " of study '" + a.study + "': " + one.error;
      poses.push_back(std::move(one.crossings));
    }
    if (!all.error.empty())
      break;
    if (poses.size() == 1) {
      for (opening::Crossing& c : poses.front()) {
        out.sources.push_back({GapSource{c, 0}});
        all.crossings.push_back(std::move(c));
      }
      continue;
    }
    opening::United u = opening::Unite(poses);
    for (size_t c = 0; c < u.crossings.size(); c++) {
      std::vector<GapSource> from;
      for (const auto& [pose, idx] : u.from[c])
        from.push_back({poses[pose][idx], pose});
      out.sources.push_back(std::move(from));
      all.crossings.push_back(std::move(u.crossings[c]));
    }
  }
  return out;
}

// The solves lately made, by MemberKey: an undo, a redo, and every sync
// that moved nothing an opening reads -- one that errors included -- find
// theirs here and solve nothing.
inputhash::Store<MemberSolve>& MemberSolves() {
  static inputhash::Store<MemberSolve> store(64);
  return store;
}

// What a member's solve reads, to the bit: its panel's history before the
// cut (`inputHash`), the opening's key (Resolve), and the names its errors
// give. 0 (kept nowhere) with no history hash.
uint64_t MemberKey(uint64_t inputHash, const Resolved& m) {
  if (inputHash == 0 || m.key == 0)
    return 0;
  inputhash::Hasher h;
  h.U64(inputHash);
  h.U64(m.key);
  h.Str(m.panelName);
  for (const opening::Passing& p : m.passing)
    h.Str(p.what);
  return h.Digest();
}

// The least gaps measured, by the member's key and the panel as built.
struct KeptGaps {
  std::vector<std::optional<double>> mm;
  std::vector<int> sample;
};
inputhash::Store<KeptGaps>& GapStore() {
  static inputhash::Store<KeptGaps> store(128);
  return store;
}

// Asks a trial (BeginOpeningTrial) noted instead of solving them.
std::shared_ptr<OpeningAsks> g_trial;

} // namespace

struct OpeningAsks {
  std::vector<MemberAsk> asks;
  std::vector<std::shared_ptr<const MemberSolve>> solved; // parallel
};

void BeginOpeningTrial() { g_trial = std::make_shared<OpeningAsks>(); }

std::shared_ptr<OpeningAsks> EndOpeningTrial() {
  std::shared_ptr<OpeningAsks> out = std::move(g_trial);
  g_trial = nullptr;
  if (out && out->asks.empty())
    return nullptr;
  return out;
}

size_t OpeningAskCount(const OpeningAsks& asks) { return asks.asks.size(); }

void SolveOpeningAsks(OpeningAsks& asks, const std::atomic<bool>& cancel) {
  asks.solved.assign(asks.asks.size(), nullptr);
  for (size_t i = 0; i < asks.asks.size() && !cancel.load(); i++)
    asks.solved[i] =
        std::make_shared<const MemberSolve>(SolveMember(asks.asks[i]));
}

void FileOpeningAsks(const OpeningAsks& asks) {
  for (size_t i = 0; i < asks.asks.size() && i < asks.solved.size(); i++)
    if (asks.solved[i])
      MemberSolves().Put(asks.asks[i].key, asks.solved[i]);
}

size_t OpeningWorkOnThisThread() { return t_openingWork; }

void ForgetOpeningSolves() {
  MemberSolves().Clear();
  GapStore().Clear();
}

namespace {

// `s` with its own copy of every shape, at the same place: a worker's
// (docs/ui/long-operations.md).
CADShape Detached(const CADShape& s) {
  return s.IsValid() ? s.DetachedUnlocated().LocatedLike(s) : s;
}

void DetachPassing(std::vector<opening::Passing>& list) {
  for (opening::Passing& p : list)
    for (CADShape& b : p.bodies)
      b = Detached(b);
}

void MeasureGapsKept(const Resolved& m, uint64_t memberKey, uint64_t builtKey,
                     const std::vector<std::vector<GapSource>>& sources,
                     const CADShape& built, opening::Report& rep) {
  uint64_t key = 0;
  if (memberKey != 0 && builtKey != 0) {
    inputhash::Hasher h;
    h.U64(memberKey);
    h.U64(builtKey);
    key = h.Digest();
  }
  if (const auto kept = GapStore().Find(key)) {
    rep.gapMm = kept->mm;
    rep.gapSample = kept->sample;
    return;
  }
  MeasureGaps(m, sources, built, rep);
  GapStore().Put(key, std::make_shared<const KeptGaps>(
                          KeptGaps{rep.gapMm, rep.gapSample}));
}

// The panel as built, for the gaps kept: its part's whole history and the
// body; 0 while a feature of it builds.
uint64_t BuiltKey(const Document& part, uint64_t bodyId) {
  const uint64_t tip = part.TipChainHash();
  if (tip == 0)
    return 0;
  inputhash::Hasher h;
  h.U64(tip);
  h.U64(bodyId);
  return h.Digest();
}

// What one group (one body of one part) solves to.
struct GroupSolve {
  std::vector<std::shared_ptr<opening::Report>> reports; // per member
  std::vector<std::string> errors;                       // per member
  std::vector<opening::Solved> solved;                   // per member
  // per member, parallel to its solved crossings
  std::vector<std::vector<std::vector<GapSource>>> sources;
  std::vector<uint64_t> keys; // per member: MemberKey
  opening::Merged merged;
  bool complete = true; // every member's crossings are in the merge
  bool pending = false; // a trial noted a member's solve, unmade
};

GroupSolve SolveGroup(AppState& state, const AssemblyDocument& asmDoc,
                      uint64_t asmSlot, const std::vector<Resolved*>& members,
                      const std::vector<Body>& input, uint64_t inputHash,
                      uint64_t bodyId) {
  GroupSolve g;
  g.reports.resize(members.size());
  g.errors.resize(members.size());
  g.solved.resize(members.size());
  g.sources.resize(members.size());
  g.keys.resize(members.size());
  const auto body =
      std::find_if(input.begin(), input.end(),
                   [&](const Body& b) { return b.createdBy == bodyId; });
  std::vector<opening::Placed> placed;
  for (size_t k = 0; k < members.size(); k++) {
    Resolved& m = *members[k];
    if (body == input.end()) {
      g.errors[k] = "its panel's body (made by feature " +
                    std::to_string(bodyId) + ") is not there before its cut";
      g.complete = false;
      continue;
    }
    std::vector<double> clearance;
    if (std::string why = Clearances(asmDoc, *m.o, clearance); !why.empty()) {
      g.errors[k] = why;
      g.complete = false;
      continue;
    }
    const uint64_t key = MemberKey(inputHash, m);
    g.keys[k] = key;
    std::shared_ptr<const MemberSolve> s = MemberSolves().Find(key);
    if (s != nullptr) {
      m.posed = s->posed;
    } else {
      if (m.study != nullptr)
        if (std::string why = PosePassing(state, asmDoc, asmSlot, m);
            !why.empty()) {
          g.errors[k] = why;
          if (m.o->report)
            g.solved[k].crossings = m.o->report->crossings;
          else
            g.complete = false;
          g.sources[k].resize(g.solved[k].crossings.size());
          continue;
        }
      MemberAsk ask;
      ask.key = key;
      ask.base.panel = body->shape;
      ask.base.panelName = m.panelName;
      ask.base.bends = BendsOf(*m.placed, *body);
      if (m.placed->SheetMetal())
        ask.base.sheetThicknessMm = m.placed->SheetMetal()->thickness;
      ask.passing = m.passing;
      ask.clearance = clearance;
      ask.posed = m.posed;
      if (m.study != nullptr)
        ask.study = m.study->name;
      // A trial notes it for the route_edit job, on copies, and solves it
      // when the edit lands (docs/assemblies/routing.md
      // #route-edits-off-the-frame); a study's poses are solved here.
      if (g_trial != nullptr && m.study == nullptr && key != 0) {
        if (std::none_of(g_trial->asks.begin(), g_trial->asks.end(),
                         [&](const MemberAsk& a) { return a.key == key; })) {
          ask.base.panel = Detached(ask.base.panel);
          DetachPassing(ask.passing);
          g_trial->asks.push_back(std::move(ask));
        }
        g.pending = true;
        g.complete = false;
        continue;
      }
      s = std::make_shared<const MemberSolve>(SolveMember(ask));
      MemberSolves().Put(key, s);
    }
    opening::Solved all = s->all;
    std::vector<std::vector<GapSource>> sources = s->sources;
    if (all.error.empty() && m.grommet)
      all.error = SeatHole(m, all.crossings, sources);
    if (!all.error.empty()) {
      g.errors[k] = all.error;
      all.crossings.clear();
      sources.clear();
      // Its last outline stays: the crossings its last solve found. One
      // that has none (in error since the project opened, its report made
      // by an errored solve) leaves the feature as it is: its cut was
      // taken out at the first edit of anything else, and on the FS car
      // the undertray rebuilt its whole history on the frame.
      if (m.o->report && !m.o->report->crossings.empty())
        for (const opening::Crossing& c : m.o->report->crossings)
          all.crossings.push_back(c);
      else
        g.complete = false;
      all.error.clear();
      sources.resize(all.crossings.size());
    }
    g.sources[k] = std::move(sources);
    g.solved[k] = std::move(all);
  }
  for (size_t k = 0; k < members.size(); k++)
    for (const opening::Crossing& c : g.solved[k].crossings)
      placed.push_back(
          {members[k]->o->id, members[k]->o->minWebMm.value_or(0.0), &c});
  g.merged = opening::Merge(placed);
  for (size_t k = 0; k < members.size(); k++) {
    auto rep = std::make_shared<opening::Report>();
    rep->partSlot = members[k]->slot;
    rep->bodyId = bodyId;
    rep->world = members[k]->world;
    rep->crossings = g.solved[k].crossings;
    rep->cuts = g.merged.cuts;
    rep->alsoShownBy = members[k]->alsoShownBy;
    rep->poses = 1 + members[k]->posed.size();
    if (const auto& gr = members[k]->grommet; gr && g.errors[k].empty()) {
      opening::Report::Grommet rg;
      rg.occurrence = gr->occ->id;
      rg.frame = gr->frame;
      rg.holeMm = gr->holeMm;
      rg.boreMm = gr->boreMm;
      rg.runMm = 2.0 * members[k]->passing.front().radiusMm;
      rep->grommet = rg;
    }
    for (const opening::Outline& ol : g.merged.outlines) {
      if (ol.opening != members[k]->o->id)
        continue;
      const opening::Crossing* any = nullptr;
      for (const opening::Crossing& c : rep->crossings)
        if (ol.cut < g.merged.cuts.size() &&
            glm::dot(c.plane.normal, g.merged.cuts[ol.cut].plane.normal) >
                1.0 - 1e-9 &&
            std::abs(
                glm::dot(c.plane.origin - g.merged.cuts[ol.cut].plane.origin,
                         c.plane.normal)) < 1e-6)
          any = &c;
      rep->outlines.push_back(ol);
      rep->measured.push_back(any ? opening::Measure(g.merged, ol, *any)
                                  : opening::Measured{});
    }
    rep->gapMm.assign(rep->crossings.size(), std::nullopt);
    rep->gapSample.assign(rep->crossings.size(), -1);
    g.reports[k] = std::move(rep);
  }
  return g;
}

// Writes `cuts` as assembly `asmSlot`'s Opening feature through `bodyId` of
// `part`: in place where there is one, else a new one before a flat pattern
// at the end, taken out when nothing is left to cut. Each part stack's
// indices follow an insert or a removal (Command::ShiftFeatureIndices).
// True when the part changed.
bool WriteFeature(AppState& state, Document& part, uint64_t asmSlot,
                  const std::string& asmName, uint64_t bodyId,
                  const std::vector<opening::Cut>& cuts, uint64_t key) {
  size_t idx = 0;
  OpeningFeature* f = FeatureOf(part, asmSlot, bodyId, &idx);
  CommandStack* stack = StackOf(state, part);
  if (cuts.empty()) {
    if (f == nullptr)
      return false;
    (void)part.RemoveFeature(idx);
    if (stack)
      stack->ShiftFeatureIndices(idx, -1);
  } else if (f != nullptr) {
    // Changed in place, never replaced: a panel drawing this part's tree
    // may hold the feature (docs/assemblies/routing.md#the-opening-feature).
    f->cuts = cuts;
    f->key = key;
    part.Regenerate();
  } else {
    auto nf = std::make_unique<OpeningFeature>("Openings (" + asmName + ")");
    nf->assembly = asmSlot;
    nf->bodyId = bodyId;
    nf->cuts = cuts;
    nf->key = key;
    const size_t at = InsertionIndex(part);
    part.InsertFeature(std::move(nf), at);
    if (stack)
      stack->ShiftFeatureIndices(at, +1);
  }
  WrittenStamps()[part.InstanceId()] = part.SaveStamp();
  return true;
}

// The assemblies that may have written opening features into parts this
// project, so one with no openings left is swept once and then costs
// nothing.
std::set<uint64_t> g_mayHold;
uint64_t g_mayHoldGeneration = UINT64_MAX;
const AppState* g_mayHoldState = nullptr;

bool MayHoldFeatures(AppState& state, uint64_t asmSlot) {
  if (g_mayHoldGeneration != state.projectGeneration ||
      g_mayHoldState != &state) {
    g_mayHold.clear();
    g_mayHoldGeneration = state.projectGeneration;
    g_mayHoldState = &state;
    // An opened project: whatever its parts hold.
    for (size_t i = 0; i < state.parts.size(); i++)
      if (const Document* d = SlotDoc(state, i))
        for (const uint64_t a : OpeningAssembliesOf(*d))
          g_mayHold.insert(a);
  }
  return g_mayHold.contains(asmSlot);
}

} // namespace

std::vector<uint64_t> OpeningAssembliesOf(const Document& doc) {
  std::vector<uint64_t> out;
  for (const auto& f : doc.GetFeatures())
    if (const auto* op = dynamic_cast<const OpeningFeature*>(f.get()))
      if (std::find(out.begin(), out.end(), op->assembly) == out.end())
        out.push_back(op->assembly);
  return out;
}

uint64_t OpeningFeaturesDigest(const Document& doc) {
  inputhash::Hasher h;
  bool any = false;
  for (const auto& f : doc.GetFeatures())
    if (dynamic_cast<const OpeningFeature*>(f.get()) != nullptr) {
      h.Json(DocumentIO::FeatureToJson(*f));
      any = true;
    }
  return any ? h.Digest() : 0;
}

std::string OpeningEditRefusal(const AppState& state, const Document* doc,
                               uint64_t digestBefore) {
  if (doc == nullptr)
    return {};
  const uint64_t now = OpeningFeaturesDigest(*doc);
  if (now == digestBefore)
    return {};
  const auto it = WrittenStamps().find(doc->InstanceId());
  if (it != WrittenStamps().end() && it->second == doc->SaveStamp())
    return {}; // the assembly's own write
  // Which openings: those of every assembly that cut this part.
  AppState& st = const_cast<AppState&>(state);
  uint64_t slot = 0;
  for (size_t i = 0; i < st.parts.size(); i++)
    if (SlotDoc(st, i) == doc)
      slot = st.parts[i].id;
  std::string names;
  for (size_t i = 0; i < st.parts.size(); i++) {
    const AssemblyDocument* a = SlotAssembly(st, i);
    if (a == nullptr)
      continue;
    for (const Opening& o : a->GetOpenings()) {
      const Occurrence* occ = a->FindById(o.panelOccurrence);
      const bool cuts = o.report ? o.report->partSlot == slot
                                 : occ != nullptr && o.panelPath.empty() &&
                                       occ->refKind == OccurrenceRef::Part &&
                                       occ->partId == slot;
      if (cuts)
        names += (names.empty() ? "" : ", ") + Label(o) + " of '" +
                 st.parts[i].name + "'";
    }
  }
  return "this part's Opening features are written by the assembly whose "
         "openings cut it" +
         (names.empty() ? std::string{} : " (" + names + ")") +
         ": an edit here would be lost at its next solve. Change the "
         "opening (set_opening, remove_opening) on its assembly's tab "
         "instead.";
}

std::set<uint64_t> OpeningOccurrences(const AssemblyDocument& asmDoc) {
  std::set<uint64_t> out;
  for (const Opening& o : asmDoc.GetOpenings()) {
    out.insert(o.panelOccurrence);
    for (const OpeningThrough& t : o.through)
      if (t.route == 0)
        out.insert(t.occurrenceId);
    if (o.allowance && o.allowance->part != 0)
      out.insert(o.allowance->part);
  }
  return out;
}

std::vector<route::Check> OpeningFitChecks(const AssemblyDocument& asmDoc,
                                           const Route& r) {
  std::vector<route::Check> out;
  for (const Opening& o : asmDoc.GetOpenings()) {
    if (!o.report || !o.report->grommet || o.through.size() != 1 ||
        o.through.front().route != r.id)
      continue;
    const opening::Report::Grommet& g = *o.report->grommet;
    const Occurrence* occ = asmDoc.FindById(g.occurrence);
    const std::string name =
        "grommet '" + (occ ? occ->name : std::to_string(g.occurrence)) + "'";
    route::Check c;
    c.name = "fit";
    c.value = g.runMm;
    if (!o.report->crossings.empty())
      c.where = glm::dvec3(o.report->world *
                           glm::dvec4(o.report->crossings.front().at, 1.0));
    char buf[160];
    if (!g.boreMm) {
      c.status = "unchecked";
      c.note = name + " states no route bore, so its fit is unchecked";
    } else {
      c.limit = *g.boreMm;
      c.status = g.runMm <= *g.boreMm + 1e-9 ? "pass" : "fail";
      std::snprintf(buf, sizeof buf,
                    "the run's %.4g mm through %s's %.4g mm "
                    "bore (opening '%s')",
                    g.runMm, name.c_str(), *g.boreMm, o.name.c_str());
      c.note = buf;
    }
    out.push_back(std::move(c));
  }
  return out;
}

OpeningSyncReport SyncOpenings(AppState& state, AssemblyDocument& asmDoc,
                               uint64_t asmSlotId) {
  OpeningSyncReport report;
  const bool any = !asmDoc.GetOpenings().empty();
  if (!any && !MayHoldFeatures(state, asmSlotId))
    return report;
  const auto t0 = std::chrono::steady_clock::now();
  const assembly::PartResolver parts = PartResolverFor(state);
  const assembly::AssemblyResolver assemblies = AssemblyResolverFor(state);
  std::vector<assembly::FlatInstance> flat;
  if (any) {
    auto f = assembly::Flatten(asmDoc, parts, assemblies);
    if (!f) {
      for (Opening& o : asmDoc.GetOpenings())
        o.error = "the assembly cannot be walked: " + f.error();
      report.errored = static_cast<int>(asmDoc.GetOpenings().size());
      return report;
    }
    flat = std::move(*f);
  }
  std::string asmName = SlotName(state, asmSlotId);
  std::vector<Resolved> resolved;
  resolved.reserve(asmDoc.GetOpenings().size());
  for (Opening& o : asmDoc.GetOpenings()) {
    resolved.push_back(Resolve(state, asmDoc, asmSlotId, o, flat));
    if (!resolved.back().error.empty()) {
      o.error = resolved.back().error;
      report.errored++;
    }
  }
  // Group by panel part and body: one feature each.
  std::map<std::pair<uint64_t, uint64_t>, std::vector<Resolved*>> groups;
  for (Resolved& r : resolved)
    if (r.error.empty())
      groups[{r.slot, r.body}].push_back(&r);
  std::set<std::pair<uint64_t, uint64_t>> kept; // groups whose feature stays
  for (const Resolved& r : resolved)
    if (!r.error.empty() && r.slot != 0)
      kept.insert({r.slot, r.body});
  std::set<uint64_t> writtenSlots;
  int seated = 0; // grommets moved to their holes
  for (auto& [where, members] : groups) {
    const auto [slot, bodyId] = where;
    Document* live = PartDocById(state, slot);
    if (live == nullptr)
      continue;
    const Input input = InputOf(*members.front()->placed, asmSlotId, bodyId);
    inputhash::Hasher gh;
    gh.U64(input.hash);
    for (const Resolved* m : members)
      gh.U64(m->key);
    const uint64_t groupKey = gh.Digest();
    const OpeningFeature* existing = FeatureOf(*live, asmSlotId, bodyId);
    // Nothing it reads moved: no solve.
    const bool current =
        std::all_of(members.begin(), members.end(), [](const Resolved* m) {
          return m->o->solvedKey == m->key && m->o->error.empty();
        });
    if (existing != nullptr && existing->key == groupKey &&
        (current ||
         std::all_of(members.begin(), members.end(),
                     [](const Resolved* m) { return m->o->solvedKey == 0; }))) {
      // Current, or opened with the part holding exactly this solve's
      // outlines: the report is made when it is asked for.
      for (Resolved* m : members) {
        if (m->o->solvedKey != m->key)
          m->o->report = nullptr;
        m->o->solvedKey = m->key;
        m->o->error.clear();
      }
      continue;
    }
    GroupSolve g = SolveGroup(state, asmDoc, asmSlotId, members, input.bodies,
                              input.hash, bodyId);
    // A trial (StartRouteEdit) only notes what the edit would solve: it
    // writes nothing (docs/assemblies/routing.md#route-edits-off-the-frame).
    if (g_trial != nullptr)
      continue;
    for (size_t k = 0; k < members.size(); k++) {
      Opening& o = *members[k]->o;
      o.error = g.errors[k];
      if (!o.error.empty())
        report.errored++;
    }
    // Nothing written: the panel is as it was, and what is left between it
    // and what passes is measured when it is asked for
    // (EnsureOpeningReport), as a current opening's is. Measured here it
    // was a Boolean a crossing, 0.1 s of the FS car's open on the frame,
    // for a report nobody had asked for.
    bool unchanged = false;
    if (g.complete) {
      std::vector<opening::Cut> cuts = g.merged.cuts;
      const bool differs = existing == nullptr
                               ? !cuts.empty()
                               : !opening::SameCuts(existing->cuts, cuts);
      unchanged = !differs;
      if (differs) {
        if (WriteFeature(state, *live, asmSlotId, asmName, bodyId, cuts,
                         groupKey)) {
          report.written++;
          writtenSlots.insert(slot);
          g_mayHold.insert(asmSlotId);
        }
      }
      // The same outlines from other inputs keep the feature as it is,
      // its key with it: the next open solves them once more and writes
      // nothing.
    }
    // The gap left, on the panel as built.
    const Body* built = nullptr;
    for (const Body& b : live->GetBodies())
      if (b.createdBy == bodyId)
        built = &b;
    const uint64_t builtKey = BuiltKey(*live, bodyId);
    for (size_t k = 0; k < members.size(); k++) {
      opening::Report& rep = *g.reports[k];
      if (built != nullptr && g.errors[k].empty() && !unchanged)
        MeasureGapsKept(*members[k], g.keys[k], builtKey, g.sources[k],
                        built->shape, rep);
      Opening& o = *members[k]->o;
      o.report = std::move(g.reports[k]);
      o.solvedKey = o.error.empty() ? members[k]->key : 0;
      if (members[k]->grommet && o.error.empty() &&
          o.report->crossings.size() == 1 &&
          SeatGrommet(asmDoc, *members[k], o.report->crossings.front()))
        seated++;
      if (unchanged && o.error.empty())
        o.report = nullptr; // its gaps unmeasured: made when asked for
    }
  }
  if (g_trial != nullptr)
    return report;
  // A feature of this assembly no opening reads any more: taken out, unless
  // an opening in error still names its body.
  for (size_t i = 0; i < state.parts.size(); i++) {
    Document* d = SlotDoc(state, i);
    if (d == nullptr || IsRoutePart(state, state.parts[i].id))
      continue;
    const uint64_t slot = state.parts[i].id;
    for (size_t k = d->FeatureCount(); k-- > 0;) {
      const auto* f = dynamic_cast<const OpeningFeature*>(d->GetFeature(k));
      if (f == nullptr || f->assembly != asmSlotId ||
          groups.contains({slot, f->bodyId}) ||
          kept.contains({slot, f->bodyId}))
        continue;
      // An opening that errored before its panel resolved keeps the cut
      // its last solve made.
      bool named = false;
      for (const opening::Cut& c : f->cuts)
        for (const uint64_t id : c.openings)
          if (const Opening* o = asmDoc.FindOpeningById(id);
              o != nullptr && !o->error.empty())
            named = true;
      if (named)
        continue;
      if (WriteFeature(state, *d, asmSlotId, asmName, f->bodyId, {}, 0)) {
        report.written++;
        writtenSlots.insert(slot);
      }
    }
  }
  if (seated > 0 && report.written == 0)
    asmDoc.BumpVersion(); // a grommet moved: resync
  if (report.written > 0) {
    asmDoc.BumpVersion(); // what it places changed shape: resync
    // The assembly's own write asks for no second solve, as a route's does
    // not (docs/assemblies/routing.md#the-route-part).
    if (&asmDoc == state.assembly.get())
      for (const auto& [slotId, version] :
           assembly::SubtreeVersions(asmDoc, parts, assemblies))
        if (writtenSlots.contains(slotId))
          state.solvedPartVersions[slotId] = version;
    LOG_INFO("openings: {} parts written in {:.1f} ms", report.written,
             std::chrono::duration<double, std::milli>(
                 std::chrono::steady_clock::now() - t0)
                 .count());
  }
  return report;
}

void EnsureOpeningReport(AppState& state, AssemblyDocument& asmDoc,
                         uint64_t asmSlotId, Opening& o) {
  if (o.report || !o.error.empty())
    return;
  const assembly::PartResolver parts = PartResolverFor(state);
  const assembly::AssemblyResolver assemblies = AssemblyResolverFor(state);
  auto flat = assembly::Flatten(asmDoc, parts, assemblies);
  if (!flat)
    return;
  // Every opening of its body, solved together (they merge), nothing
  // written.
  std::vector<Resolved> resolved;
  Resolved mine = Resolve(state, asmDoc, asmSlotId, o, *flat);
  if (!mine.error.empty())
    return;
  for (Opening& other : asmDoc.GetOpenings()) {
    Resolved r =
        &other == &o ? mine : Resolve(state, asmDoc, asmSlotId, other, *flat);
    if (r.error.empty() && r.slot == mine.slot && r.body == mine.body)
      resolved.push_back(std::move(r));
  }
  std::vector<Resolved*> members;
  for (Resolved& r : resolved)
    members.push_back(&r);
  const Input input = InputOf(*mine.placed, asmSlotId, mine.body);
  GroupSolve g = SolveGroup(state, asmDoc, asmSlotId, members, input.bodies,
                            input.hash, mine.body);
  if (g.pending)
    return; // a trial's: solved when the edit lands
  const Document* live = PartDocById(state, mine.slot);
  const Body* built = nullptr;
  if (live != nullptr)
    for (const Body& b : live->GetBodies())
      if (b.createdBy == mine.body)
        built = &b;
  // Every one of them that has no report takes its own from this solve, so
  // a panel of several openings is solved once, not once each.
  for (size_t k = 0; k < members.size(); k++) {
    Opening& other = *members[k]->o;
    if (other.report || !other.error.empty())
      continue;
    opening::Report& rep = *g.reports[k];
    if (built != nullptr && g.errors[k].empty())
      MeasureGapsKept(*members[k], g.keys[k], BuiltKey(*live, mine.body),
                      g.sources[k], built->shape, rep);
    other.report = std::move(g.reports[k]);
  }
}

std::string PreviewOpening(AppState& state, const Opening& candidate,
                           const LiveRouteLines& live,
                           std::vector<std::vector<glm::dvec3>>& loops) {
  loops.clear();
  if (!state.assembly)
    return "the active document is not an assembly";
  const AssemblyDocument& a = *state.assembly;
  if (candidate.through.empty())
    return "nothing passes through it yet";
  if (a.FindById(candidate.panelOccurrence) == nullptr)
    return "no panel yet";
  const auto flat =
      assembly::Flatten(a, PartResolverFor(state), AssemblyResolverFor(state));
  if (!flat)
    return "the assembly cannot be walked: " + flat.error();
  // Each route as it runs now: its own solve, or the live run a drag has
  // it on.
  Runs runs;
  for (const OpeningThrough& t : candidate.through) {
    if (t.route == 0)
      continue;
    const Route* r = a.FindRouteById(t.route);
    if (r == nullptr || !r->solved)
      continue; // Resolve names it
    auto s = std::make_shared<route::Solved>(*r->solved);
    if (const auto it = live.find(t.route); it != live.end()) {
      if (it->second.size() == s->branches.size())
        for (size_t b = 0; b < s->branches.size(); b++)
          s->branches[b].samples = it->second[b];
      else if (!it->second.empty() && s->branches.size() == 1)
        s->branches.front().samples = it->second.front();
    }
    runs[t.route] = std::move(s);
  }
  Opening o = candidate;
  Resolved r = Resolve(state, a, ActiveSlotId(state), o, *flat, &runs);
  if (!r.error.empty())
    return r.error;
  // Where things stand only: the union over a study is solved when it is
  // written. Not kept: its key does not say where a dragged run is.
  r.study = nullptr;
  r.key = 0;
  const Input input = InputOf(*r.placed, ActiveSlotId(state), r.body);
  std::vector<Resolved*> members = {&r};
  GroupSolve g = SolveGroup(state, a, ActiveSlotId(state), members,
                            input.bodies, input.hash, r.body);
  if (!g.errors.front().empty())
    return g.errors.front();
  for (const opening::Crossing& c : g.solved.front().crossings) {
    std::vector<glm::dvec3> loop;
    for (const glm::dvec2& q : opening::LoopPath(c.shaped))
      loop.push_back(glm::dvec3(r.world * glm::dvec4(c.plane.From(q), 1.0)));
    loops.push_back(std::move(loop));
  }
  return {};
}

std::string OpeningRefusal(AppState& state, const Opening& o) {
  if (!state.assembly)
    return "the active document is not an assembly: an opening is cut "
           "where parts of one pass through a panel (set_active_part)";
  const AssemblyDocument& a = *state.assembly;
  if (o.through.empty())
    return "nothing passes through it: give `through`, a route or a part";
  if (a.FindById(o.panelOccurrence) == nullptr)
    return "no occurrence " + std::to_string(o.panelOccurrence) +
           " for its panel (list_occurrences)";
  for (const OpeningThrough& t : o.through) {
    if (t.route != 0) {
      if (a.FindRouteById(t.route) == nullptr)
        return "no route " + std::to_string(t.route) + " here (list_routes)";
    } else if (a.FindById(t.occurrenceId) == nullptr) {
      return "no occurrence " + std::to_string(t.occurrenceId) +
             " to let through (list_occurrences)";
    }
  }
  std::vector<double> clearance;
  if (std::string why = Clearances(a, o, clearance); !why.empty())
    return why;
  // Solved on a copy of the assembly, as it would be after the call.
  AssemblyDocument copy = a;
  Opening* trial = copy.FindOpeningById(o.id);
  if (trial == nullptr) {
    copy.GetOpenings().push_back(o);
    trial = &copy.GetOpenings().back();
  } else {
    *trial = o;
  }
  trial->solvedKey = 0;
  trial->report = nullptr;
  trial->error.clear();
  const auto flat = assembly::Flatten(copy, PartResolverFor(state),
                                      AssemblyResolverFor(state));
  if (!flat)
    return "the assembly cannot be walked: " + flat.error();
  Resolved r = Resolve(state, copy, ActiveSlotId(state), *trial, *flat);
  if (!r.error.empty())
    return r.error;
  const Input input = InputOf(*r.placed, ActiveSlotId(state), r.body);
  std::vector<Resolved*> members = {&r};
  GroupSolve g = SolveGroup(state, copy, ActiveSlotId(state), members,
                            input.bodies, input.hash, r.body);
  if (g.pending)
    return {}; // a trial's: refused, if it is, when the edit lands
  if (!g.errors.front().empty())
    return g.errors.front();
  if (g.solved.front().crossings.empty())
    return "nothing it lets through crosses its panel";
  return {};
}

uint64_t AddOpening(AppState& state, Opening o, std::string* error) {
  if (std::string why = OpeningRefusal(state, o); !why.empty()) {
    if (error)
      *error = why;
    return 0;
  }
  const uint64_t asmSlotId = ActiveSlotId(state);
  SnapshotAssembly(state);
  const bool unnamed = o.name.empty();
  const uint64_t id = state.assembly->AddOpening(std::move(o));
  if (unnamed)
    state.assembly->FindOpeningById(id)->name = "Opening " + std::to_string(id);
  (void)SyncRoutes(state, *state.assembly, asmSlotId);
  return id;
}

bool SetOpening(AppState& state, uint64_t id, Opening o, std::string* error) {
  const Opening* old =
      state.assembly ? state.assembly->FindOpeningById(id) : nullptr;
  if (old == nullptr) {
    if (error)
      *error = "no opening " + std::to_string(id) + " here (list_openings)";
    return false;
  }
  o.id = id;
  if (std::string why = OpeningRefusal(state, o); !why.empty()) {
    if (error)
      *error = why;
    return false;
  }
  SnapshotAssembly(state);
  *state.assembly->FindOpeningById(id) = std::move(o); // transient cleared
  state.assembly->BumpVersion();
  (void)SyncRoutes(state, *state.assembly, ActiveSlotId(state));
  return true;
}

bool RemoveOpening(AppState& state, uint64_t id, std::string* error) {
  if (!state.assembly || state.assembly->FindOpeningById(id) == nullptr) {
    if (error)
      *error = "no opening " + std::to_string(id) + " here (list_openings)";
    return false;
  }
  SnapshotAssembly(state);
  (void)state.assembly->RemoveOpening(id);
  (void)SyncRoutes(state, *state.assembly, ActiveSlotId(state));
  return true;
}

} // namespace ui
