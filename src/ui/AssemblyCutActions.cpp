// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/AssemblyCutActions.h"

#include "core/AssemblyCutPush.h"
#include "core/Document.h"
#include "core/features/SketchFeature.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/AssemblyPartEdit.h"
#include "ui/DerivedActions.h" // RefreshLinks
#include "ui/JointTool.h"      // FaceAtPoint

#include <algorithm>
#include <cmath>
#include <set>

namespace ui {

std::vector<std::string> CutNamesOf(AppState& state,
                                    const assembly::FlatInstance& leaf) {
  std::vector<std::string> out;
  for (const assembly::FlatInstance::CutHit& hit : leaf.cuts) {
    const AssemblyDocument* owner =
        hit.level == 0 ? state.assembly.get()
        : hit.level <= leaf.levels.size()
            ? AssemblyDocById(state, leaf.levels[hit.level - 1].assemblyId)
            : nullptr;
    const AssemblyCut* cut =
        owner != nullptr ? owner->FindCutById(hit.cut) : nullptr;
    out.push_back(cut != nullptr && !cut->name.empty()
                      ? cut->name
                      : "cut " + std::to_string(hit.cut));
  }
  return out;
}

std::map<uint64_t, assembly::CutStatus> AssemblyCutStatus(AppState& state) {
  if (!state.assembly)
    return {};
  return assembly::CutsOf(*state.assembly, FlattenActiveAssembly(state));
}

namespace {

std::string NameOf(const AssemblyDocument& a, uint64_t id) {
  const Occurrence* o = a.FindById(id);
  return o == nullptr || o->name.empty() ? "occurrence " + std::to_string(id)
                                         : "'" + o->name + "'";
}

} // namespace

std::string AssemblyCutProblem(AppState& state, const AssemblyCut& cut,
                               uint64_t replacing) {
  if (!state.assembly)
    return "an assembly cut is made in an assembly: switch to its tab";
  const AssemblyDocument& a = *state.assembly;
  if (std::string why = assemblycut::Refusal(cut); !why.empty())
    return why;
  if (cut.on != 0 && a.FindById(cut.on) == nullptr)
    return "`on` names occurrence " + std::to_string(cut.on) +
           ", which is not in this assembly (list_occurrences)";
  for (size_t i = 0; i < cut.targets.size(); i++) {
    const uint64_t t = cut.targets[i];
    if (a.FindById(t) == nullptr)
      return "target " + std::to_string(t) +
             " is not an occurrence of this assembly (list_occurrences)";
    for (size_t k = 0; k < i; k++)
      if (cut.targets[k] == t)
        return "target " + NameOf(a, t) + " is named twice";
  }
  // Where the parts stand: a cut that removes nothing is refused, not kept
  // as a cut that does nothing.
  AssemblyDocument trial = a;
  uint64_t id = replacing;
  if (AssemblyCut* had =
          replacing != 0 ? trial.FindCutById(replacing) : nullptr) {
    AssemblyCut c = cut;
    c.id = replacing;
    *had = std::move(c);
    trial.BumpVersion();
  } else {
    id = trial.AddCut(cut);
  }
  const auto flat = assembly::Flatten(trial, PartResolverFor(state),
                                      AssemblyResolverFor(state));
  if (!flat)
    return flat.error();
  const auto status = assembly::CutsOf(trial, *flat);
  const auto it = status.find(id);
  if (it != status.end() && it->second.leaves.empty())
    return it->second.error;
  return {};
}

uint64_t AddAssemblyCut(AppState& state, AssemblyCut cut, std::string* why) {
  if (std::string problem = AssemblyCutProblem(state, cut); !problem.empty()) {
    if (why)
      *why = problem;
    return 0;
  }
  AssemblyDocument& a = *state.assembly;
  if (cut.name.empty()) {
    int n = 1;
    for (;;) {
      const std::string name = "Cut " + std::to_string(n);
      bool taken = false;
      for (const AssemblyCut& c : a.GetCuts())
        taken = taken || c.name == name;
      if (!taken) {
        cut.name = name;
        break;
      }
      n++;
    }
  }
  SnapshotAssembly(state);
  return a.AddCut(std::move(cut));
}

bool SetAssemblyCut(AppState& state, uint64_t id, AssemblyCut cut,
                    std::string* why) {
  const auto fail = [&](std::string w) {
    if (why)
      *why = std::move(w);
    return false;
  };
  if (!state.assembly)
    return fail("an assembly cut is made in an assembly: switch to its tab");
  const AssemblyCut* had = state.assembly->FindCutById(id);
  if (had == nullptr)
    return fail(std::to_string(id) +
                " is not a cut of this assembly (list_assembly_cuts)");
  cut.id = id;
  if (cut.name.empty())
    cut.name = had->name;
  if (cut == *had)
    return true;
  if (std::string problem = AssemblyCutProblem(state, cut, id);
      !problem.empty())
    return fail(problem);
  SnapshotAssembly(state);
  *state.assembly->FindCutById(id) = std::move(cut);
  state.assembly->BumpVersion();
  return true;
}

bool DeleteAssemblyCut(AppState& state, uint64_t id, std::string* why) {
  if (!state.assembly || state.assembly->FindCutById(id) == nullptr) {
    if (why)
      *why = std::to_string(id) +
             " is not a cut of this assembly (list_assembly_cuts)";
    return false;
  }
  SnapshotAssembly(state);
  state.assembly->RemoveCut(id);
  return true;
}

namespace {

// The non-reference B-Rep volume of a placed part, mm^3.
double SolidVolume(const Document* doc) {
  double v = 0.0;
  if (doc != nullptr)
    for (const Body& b : doc->GetBodies())
      if (!b.reference && !b.IsMesh() && b.shape.IsValid())
        v += b.shape.Volume();
  return v;
}

const assembly::FlatInstance*
TopLeafOf(const std::vector<assembly::FlatInstance>& flat, uint64_t occ) {
  for (const assembly::FlatInstance& f : flat)
    if (f.rootOccurrenceId == occ && f.innerIds.empty())
      return &f;
  return nullptr;
}

std::string SlotName(const AppState& state, uint64_t slotId) {
  for (const PartSlot& s : state.parts)
    if (s.id == slotId)
      return s.name;
  return "part " + std::to_string(slotId);
}

// Two placements of a part cut alike in its frame by a through cut that
// keys from past the part (assemblycut::ToolIn) may see the cut's plane at
// different heights above it. The part's one feature starts on the farthest:
// each placement is then cut through everything under its own plane, and
// the part grown towards it later still is.
void Farther(assemblycut::Tool& kept, const assemblycut::Tool& other) {
  kept.pastPlaneMm = std::min(kept.pastPlaneMm, other.pastPlaneMm);
}

std::string Listed(const std::vector<std::string>& names) {
  std::string out;
  for (size_t i = 0; i < names.size(); i++)
    out += (i == 0 ? "" : i + 1 == names.size() ? " and " : ", ") + names[i];
  return out;
}

} // namespace

PushCutResult PushAssemblyCut(AppState& state, uint64_t id,
                              const std::vector<uint64_t>& targets,
                              bool allPlacements, PushCutWording wording) {
  PushCutResult out;
  const bool gui = wording == PushCutWording::Gui;
  const auto fail = [&](std::string why) {
    out.ok = false;
    out.why = std::move(why);
    out.parts.clear();
    return out;
  };
  if (!state.assembly)
    return fail("an assembly cut is pushed from its assembly: switch to its "
                "tab");
  AssemblyDocument& a = *state.assembly;
  const AssemblyCut* found = a.FindCutById(id);
  if (found == nullptr)
    return fail(std::to_string(id) +
                " is not a cut of this assembly (list_assembly_cuts)");
  const AssemblyCut cut = *found;
  const std::string cutName =
      cut.name.empty() ? "cut " + std::to_string(id) : "'" + cut.name + "'";
  const auto status = AssemblyCutStatus(state);
  const auto st = status.find(id);
  if (st == status.end() || !st->second.error.empty())
    return fail(cutName + " has an error, so there is nothing to push: " +
                (st == status.end() ? std::string("it cuts nothing")
                                    : st->second.error));
  if (std::string why = assemblycut::PushRefusal(cut, gui); !why.empty())
    return fail(cutName + " cannot be pushed into its parts: " + why);
  const assembly::CutStatus& cs = st->second;

  // What it cuts now: the top-level occurrences, in the order it cuts them.
  std::vector<uint64_t> cutRoots;
  for (const assembly::CutLeaf& leaf : cs.leaves)
    if (std::find(cutRoots.begin(), cutRoots.end(), leaf.rootOccurrenceId) ==
        cutRoots.end())
      cutRoots.push_back(leaf.rootOccurrenceId);
  std::vector<std::string> cutNames;
  for (const uint64_t r : cutRoots)
    cutNames.push_back(NameOf(a, r));

  std::vector<uint64_t> pushed = targets;
  for (size_t i = 0; i < pushed.size(); i++) {
    const uint64_t t = pushed[i];
    if (a.FindById(t) == nullptr)
      return fail("target " + std::to_string(t) +
                  " is not an occurrence of this assembly (list_occurrences)");
    for (size_t k = 0; k < i; k++)
      if (pushed[k] == t)
        return fail("target " + NameOf(a, t) + " is named twice");
    if (std::find(cutRoots.begin(), cutRoots.end(), t) == cutRoots.end())
      return fail(cutName + " does not cut " + NameOf(a, t) + ": it cuts " +
                  Listed(cutNames));
  }
  if (pushed.empty())
    pushed = cutRoots;
  for (const uint64_t t : pushed)
    if (a.FindById(t)->refKind == OccurrenceRef::Assembly)
      return fail(NameOf(a, t) +
                  " is a sub-assembly: its parts are pushed from its own "
                  "tab, where every placement of it gets them (name the "
                  "part placements in `targets` to push only those)");

  const std::vector<assembly::FlatInstance> flat = FlattenActiveAssembly(state);
  const assembly::PartResolver resolve = PartResolverFor(state);
  glm::dmat4 planeWorld(1.0);
  if (cut.on != 0)
    planeWorld = OccurrenceFrame(state, *a.FindById(cut.on));

  // The cut in a top-level part placement's own part frame, the outlines
  // that take material from it only; no loops when it takes none.
  const auto toolOf = [&](const assembly::FlatInstance& leaf,
                          assemblycut::Tool& tool) {
    const Document* base = resolve(leaf.partId, leaf.configurationId);
    if (base == nullptr)
      return false;
    if (leaf.mirrored)
      base = &base->Mirrored();
    glm::dvec3 lo(1e300), hi(-1e300);
    for (const Body& b : base->GetBodies()) {
      if (b.reference || b.IsMesh() || !b.shape.IsValid())
        continue;
      glm::dvec3 blo, bhi;
      b.shape.GetBoundingBox(blo, bhi, /*tight=*/true);
      lo = glm::min(lo, blo);
      hi = glm::max(hi, bhi);
    }
    if (lo.x > hi.x ||
        !assemblycut::ToolIn(cut, glm::inverse(leaf.world) * planeWorld, lo, hi,
                             tool))
      return false;
    tool = assemblycut::Reaching(base->GetBodies(), tool, cut.kind);
    if (leaf.mirrored)
      tool = assemblycut::Reflected(tool);
    return !tool.loops.empty();
  };

  // Each pushed part's tools in its frame, one per distinct key.
  struct PartPlan {
    uint64_t partId = 0;
    std::vector<uint64_t> placements;
    std::vector<std::pair<uint64_t, assemblycut::Tool>> tools; // by key
  };
  std::vector<PartPlan> plans;
  std::map<uint64_t, double> before; // placement -> its cut volume
  for (const uint64_t t : pushed) {
    const assembly::FlatInstance* leaf = TopLeafOf(flat, t);
    if (leaf == nullptr || leaf->part == nullptr)
      return fail(NameOf(a, t) + " has no part to push into");
    // Its source and kind are every configuration's: the live part.
    Document* doc = PartDocById(state, leaf->partId);
    if (std::string why = UncuttablePartReason(
            doc, NameOf(a, t) + " (" + SlotName(state, leaf->partId) + ")",
            "cut", "cutting");
        !why.empty())
      return fail(why);
    assemblycut::Tool tool;
    if (!toolOf(*leaf, tool))
      return fail(cutName + " takes nothing from " + NameOf(a, t) +
                  " in its own part's frame");
    const uint64_t key = assemblycut::KeyOf({tool});
    auto plan = std::find_if(plans.begin(), plans.end(), [&](const auto& p) {
      return p.partId == leaf->partId;
    });
    if (plan == plans.end()) {
      plans.push_back({leaf->partId, {}, {}});
      plan = std::prev(plans.end());
    }
    plan->placements.push_back(t);
    const auto same =
        std::find_if(plan->tools.begin(), plan->tools.end(),
                     [&](const auto& kt) { return kt.first == key; });
    if (same == plan->tools.end())
      plan->tools.emplace_back(key, std::move(tool));
    else
      Farther(same->second, tool);
    before[t] = SolidVolume(leaf->part);
  }

  // Every other placement of a pushed part gets the features too. One this
  // cut already cuts the same way in its frame is covered (and leaves the
  // cut with the pushed ones); any other is refused unless allPlacements.
  std::vector<uint64_t> covered;
  for (PartPlan& plan : plans) {
    const auto pushedHere = [&](uint64_t occ) {
      return std::find(plan.placements.begin(), plan.placements.end(), occ) !=
             plan.placements.end();
    };
    std::vector<std::string> mine;
    for (const assembly::FlatInstance& f : flat) {
      // One inside a sub-assembly is its document's, listed below.
      if (f.partId != plan.partId || !f.innerIds.empty() ||
          pushedHere(f.rootOccurrenceId))
        continue;
      if (std::find(cutRoots.begin(), cutRoots.end(), f.rootOccurrenceId) !=
          cutRoots.end()) {
        assemblycut::Tool tool;
        if (toolOf(f, tool) && plan.tools.size() == 1 &&
            assemblycut::KeyOf({tool}) == plan.tools.front().first) {
          Farther(plan.tools.front().second, tool);
          covered.push_back(f.rootOccurrenceId);
          before[f.rootOccurrenceId] = SolidVolume(f.part);
          continue;
        }
      }
      mine.push_back("'" + f.path + "'");
    }
    // The project's other assemblies (and the sub-assemblies this one
    // places) place it too.
    for (const PartSlot& slot : state.parts) {
      if (slot.kind != DocKind::Assembly || !slot.assembly)
        continue;
      for (const Occurrence& o : slot.assembly->GetOccurrences())
        if (o.refKind == OccurrenceRef::Part && o.partId == plan.partId)
          mine.push_back("'" + slot.name + "/" + o.name + "'");
    }
    if (plan.tools.size() > 1 && !allPlacements)
      return fail([&] {
        out.placementsRefusal = true;
        std::vector<std::string> names;
        for (const uint64_t p : plan.placements)
          names.push_back(NameOf(a, p));
        return SlotName(state, plan.partId) +
               " is cut in different places "
               "at " +
               Listed(names) +
               ": pushed, each would carry the "
               "other's cut too. " +
               (gui ? "Cut them one at a time (untick Every part it passes "
                      "through in the Cut tool); Push into every placement, "
                      "below, pushes both cuts into it"
                    : "Push them one at a time, or say all_placements: "
                      "true");
      }());
    if (!mine.empty() && !allPlacements)
      return fail([&] {
        out.placementsRefusal = true;
        return SlotName(state, plan.partId) + " is also placed at " +
               Listed(mine) + ", which " + cutName +
               " does not cut there: the pushed cut would cut it too. " +
               (gui ? "Push into every placement, below, cuts it there as well"
                    : "Push those as well, or say all_placements: true");
      }());
  }

  // The cut after: without what is pushed (and covered).
  std::vector<uint64_t> gone = pushed;
  gone.insert(gone.end(), covered.begin(), covered.end());
  const auto isGone = [&](uint64_t o) {
    return std::find(gone.begin(), gone.end(), o) != gone.end();
  };
  std::vector<uint64_t> left;
  for (const uint64_t o : cut.targets.empty() ? cutRoots : cut.targets)
    if (!isGone(o))
      left.push_back(o);
  // A target that is not cut now stays only while something it cuts does.
  bool anyCut = false;
  for (const uint64_t o : left)
    anyCut = anyCut ||
             std::find(cutRoots.begin(), cutRoots.end(), o) != cutRoots.end();
  if (!anyCut)
    left.clear();

  // The edit: the parts first, then the assembly, one step.
  AssemblyPartEdit edit(state);
  const std::string label =
      "Push " + (cut.name.empty() ? "cut " + std::to_string(id) : cut.name);
  for (const PartPlan& plan : plans) {
    // The features go into the live part, so every configuration has them.
    Document* doc = PartDocById(state, plan.partId);
    PushedCutPart part;
    part.partId = plan.partId;
    part.part = SlotName(state, plan.partId);
    part.placements = plan.placements;
    for (const auto& [key, tool] : plan.tools) {
      assemblycut::PartFeatures pf = assemblycut::FeaturesFor(cut, tool);
      SketchFeature* sk = pf.sketch.get();
      std::vector<BatchFeature> batch;
      batch.push_back({std::move(pf.sketch), nullptr});
      batch.push_back({std::move(pf.cut), [sk](Feature& f) {
                         assemblycut::SetSketchOf(f, sk->GetId());
                       }});
      const size_t from = doc->FeatureCount();
      std::string why;
      edit.Touch(*doc);
      if (!ExecuteFeatureBatch(state, *doc, std::move(batch), label, why)) {
        edit.Abandon();
        return fail("writing " + cutName + " into " + part.part +
                    " failed: " + why);
      }
      for (size_t i = from; i < doc->FeatureCount(); i++)
        part.features.push_back(doc->GetFeature(i)->GetId());
    }
    out.parts.push_back(std::move(part));
  }
  RefreshLinks(state, /*notice=*/false, /*follow=*/true);
  SnapshotAssembly(state);
  if (left.empty()) {
    state.assembly->RemoveCut(id);
    out.cutRemoved = true;
  } else {
    AssemblyCut* now = state.assembly->FindCutById(id);
    now->targets = left;
    state.assembly->BumpVersion();
    out.targetsLeft = left;
  }

  // The outcome: each pushed placement is the solid the cut made of it --
  // or, where its part now carries another placement's cut as well (asked
  // for with allPlacements), no more than that.
  std::set<uint64_t> carriesMore;
  for (const PartPlan& plan : plans)
    if (plan.tools.size() > 1)
      carriesMore.insert(plan.placements.begin(), plan.placements.end());
  const std::vector<assembly::FlatInstance> after =
      FlattenActiveAssembly(state);
  for (const auto& [occ, volume] : before) {
    const assembly::FlatInstance* leaf = TopLeafOf(after, occ);
    const double now = leaf != nullptr ? SolidVolume(leaf->part) : 0.0;
    const double tol = std::max(1e-3, 1e-6 * volume);
    if (carriesMore.count(occ) ? now > volume + tol
                               : std::abs(now - volume) > tol) {
      edit.Abandon();
      char buf[160];
      std::snprintf(buf, sizeof buf,
                    " would be %.6g mm^3 with the part's own cut where the "
                    "assembly cut made it %.6g mm^3",
                    now, volume);
      return fail(NameOf(a, occ) + buf + "; nothing was pushed");
    }
  }
  edit.Commit(label);
  out.ok = true;
  return out;
}

glm::dmat4 OccurrenceFrame(AppState& state, const Occurrence& occ) {
  return assembly::HandedStep(occ.Rigid(), false, occ, PartResolverFor(state))
      .local;
}

bool CutPlaneOnFace(AppState& state, uint64_t occurrence,
                    const std::vector<uint64_t>& innerPath,
                    const glm::dvec3& atMm, opening::Plane& plane,
                    std::string* why) {
  Connector c;
  c.occurrenceId = occurrence;
  c.innerPath = innerPath;
  const FaceAtPointResult face = FaceAtPoint(state, c, atMm);
  glm::dvec3 n = face.normal;
  if (!face.face.IsSet() && !face.candidates.empty())
    n = face.candidates.front().normal; // an edge: the first face there
  else if (!face.face.IsSet()) {
    if (why)
      *why = face.why;
    return false;
  }
  if (!(glm::length(n) > 1e-9)) {
    if (why)
      *why = "the face there has no normal to cut along";
    return false;
  }
  n = glm::normalize(n);
  const glm::dvec3 ref =
      std::abs(n.x) < 0.9 ? glm::dvec3(1, 0, 0) : glm::dvec3(0, 1, 0);
  plane.origin = atMm;
  plane.normal = n;
  plane.xDir = glm::normalize(ref - n * glm::dot(ref, n));
  return true;
}

opening::Plane PlaneIntoCutFrame(AppState& state, uint64_t on,
                                 const opening::Plane& plane) {
  const Occurrence* o =
      on != 0 && state.assembly ? state.assembly->FindById(on) : nullptr;
  if (o == nullptr)
    return plane;
  const glm::dmat4 inv = glm::inverse(OccurrenceFrame(state, *o));
  opening::Plane out;
  out.origin = glm::dvec3(inv * glm::dvec4(plane.origin, 1.0));
  out.normal = glm::normalize(glm::dvec3(inv * glm::dvec4(plane.normal, 0.0)));
  out.xDir = glm::normalize(glm::dvec3(inv * glm::dvec4(plane.xDir, 0.0)));
  return out;
}

opening::Plane PlaneFromCutFrame(AppState& state, const AssemblyCut& cut) {
  const Occurrence* o = cut.on != 0 && state.assembly
                            ? state.assembly->FindById(cut.on)
                            : nullptr;
  if (o == nullptr)
    return cut.plane;
  const glm::dmat4 m = OccurrenceFrame(state, *o);
  opening::Plane out;
  out.origin = glm::dvec3(m * glm::dvec4(cut.plane.origin, 1.0));
  out.normal =
      glm::normalize(glm::dvec3(m * glm::dvec4(cut.plane.normal, 0.0)));
  out.xDir = glm::normalize(glm::dvec3(m * glm::dvec4(cut.plane.xDir, 0.0)));
  return out;
}

} // namespace ui
