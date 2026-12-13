// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/OpeningActions.h"

#include "common/Logger.h"
#include "core/AssemblySolve.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/InputHash.h"
#include "core/Opening.h"
#include "core/features/FlatPatternFeature.h"
#include "core/features/OpeningFeature.h"
#include "core/io/Serialization.h"
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/RouteActions.h"

#include <glm/gtc/matrix_inverse.hpp>

#include <algorithm>
#include <chrono>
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
};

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
  if (before == placed.FeatureCount()) {
    in.bodies = placed.GetBodies();
    return in;
  }
  if (before > 0)
    if (const std::vector<Body>* b = placed.CachedBodiesAfter(before - 1)) {
      in.bodies = *b;
      return in;
    }
  // Not in the regeneration cache (a part whose bodies an open installed
  // from its saved geometry): the history up to it, rebuilt on a copy.
  Document copy(placed);
  copy.SetRollback(static_cast<int>(before));
  in.bodies = copy.GetBodies();
  return in;
}

Resolved Resolve(AppState& state, const AssemblyDocument& asmDoc,
                 uint64_t asmSlot, Opening& o,
                 const std::vector<assembly::FlatInstance>& flat) {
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
      if (!route->solved || !route->error.empty()) {
        r.error = p.what + " does not build" +
                  (route->error.empty() ? std::string{} : ": " + route->error);
        return r;
      }
      const route::Solved& s = *route->solved;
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
  for (const OpeningThrough& t : o.through) {
    if (o.clearanceMm) {
      out.push_back(*o.clearanceMm);
      continue;
    }
    const Route* r = t.route != 0 ? asmDoc.FindRouteById(t.route) : nullptr;
    if (r != nullptr && r->clearanceMm) {
      out.push_back(*r->clearanceMm);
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

// What one group (one body of one part) solves to.
struct GroupSolve {
  std::vector<std::shared_ptr<opening::Report>> reports; // per member
  std::vector<std::string> errors;                       // per member
  std::vector<opening::Solved> solved;                   // per member
  opening::Merged merged;
  bool complete = true; // every member's crossings are in the merge
};

GroupSolve SolveGroup(const AssemblyDocument& asmDoc,
                      const std::vector<Resolved*>& members,
                      const std::vector<Body>& input, uint64_t bodyId) {
  GroupSolve g;
  g.reports.resize(members.size());
  g.errors.resize(members.size());
  g.solved.resize(members.size());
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
    // One ask per thing passing: each its own clearance.
    opening::Solved all;
    for (size_t i = 0; i < m.passing.size() && all.error.empty(); i++) {
      opening::Ask ask;
      ask.panel = body->shape;
      ask.panelName = m.panelName;
      ask.bends = BendsOf(*m.placed, *body);
      if (m.placed->SheetMetal())
        ask.sheetThicknessMm = m.placed->SheetMetal()->thickness;
      ask.passing = {m.passing[i]};
      ask.clearanceMm = clearance[i];
      opening::Solved one = opening::Build(ask);
      if (!one.error.empty())
        all.error = one.error;
      for (opening::Crossing& c : one.crossings)
        all.crossings.push_back(std::move(c));
    }
    if (!all.error.empty()) {
      g.errors[k] = all.error;
      // Its last outline stays: the crossings its last solve found.
      if (m.o->report)
        for (const opening::Crossing& c : m.o->report->crossings)
          all.crossings.push_back(c);
      else
        g.complete = false;
      all.error.clear();
    }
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
    GroupSolve g = SolveGroup(asmDoc, members, input.bodies, bodyId);
    for (size_t k = 0; k < members.size(); k++) {
      Opening& o = *members[k]->o;
      o.error = g.errors[k];
      if (!o.error.empty())
        report.errored++;
    }
    if (g.complete) {
      std::vector<opening::Cut> cuts = g.merged.cuts;
      const bool differs = existing == nullptr
                               ? !cuts.empty()
                               : !opening::SameCuts(existing->cuts, cuts);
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
    for (size_t k = 0; k < members.size(); k++) {
      opening::Report& rep = *g.reports[k];
      if (built != nullptr && g.errors[k].empty())
        for (size_t c = 0; c < rep.crossings.size(); c++) {
          const opening::Crossing& cr = rep.crossings[c];
          const auto& passing = members[k]->passing;
          if (cr.through < passing.size())
            rep.gapMm[c] =
                opening::GapAt(cr, passing[cr.through], built->shape);
        }
      Opening& o = *members[k]->o;
      o.report = std::move(g.reports[k]);
      o.solvedKey = o.error.empty() ? members[k]->key : 0;
    }
  }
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
  GroupSolve g = SolveGroup(asmDoc, members, input.bodies, mine.body);
  const Document* live = PartDocById(state, mine.slot);
  const Body* built = nullptr;
  if (live != nullptr)
    for (const Body& b : live->GetBodies())
      if (b.createdBy == mine.body)
        built = &b;
  for (size_t k = 0; k < members.size(); k++) {
    if (members[k]->o != &o)
      continue;
    opening::Report& rep = *g.reports[k];
    if (built != nullptr && g.errors[k].empty())
      for (size_t c = 0; c < rep.crossings.size(); c++)
        if (rep.crossings[c].through < members[k]->passing.size())
          rep.gapMm[c] = opening::GapAt(
              rep.crossings[c], members[k]->passing[rep.crossings[c].through],
              built->shape);
    o.report = std::move(g.reports[k]);
  }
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
  GroupSolve g = SolveGroup(copy, members, input.bodies, r.body);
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
