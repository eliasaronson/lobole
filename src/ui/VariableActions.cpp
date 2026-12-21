// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/VariableActions.h"
#include "ui/CatalogActions.h"
#include "ui/DerivedActions.h" // RefreshLinks
#include "ui/DocumentSlots.h"
#include "ui/DrawingActions.h"  // RequestDrawingUpdate
#include "ui/FeatureBuildJob.h" // FeatureBuildDoc, AnyFeatureBuildPending
#include "ui/ProjectImport.h"   // the undo of an import
#include "ui/RendererSync.h"
#include "ui/RouteActions.h"

#include "core/SolvedSketches.h"
#include "core/Units.h"
#include "ui/AppActionsInternal.h" // SharedBody / PartRenderCacheStore
#include "ui/CamPanel.h"           // RefreshCamToolpaths (job undo)
#include "ui/CamTool.h"            // RunCamVerification (job undo)
#include "ui/JobActions.h"

#include "imgui.h" // IsAnyItemActive (the undo guard coalesces a drag)         // JobBodies / JobRenderVersion (a job tab)
#include <chrono>
#include <functional>
#include <iterator>
#include <map>
#include <utility>

#include "cad/CADMaterials.h"
#include "cad/CADMeshConverter.h"
#include "cad/FaceSelector.h"
#include "common/Logger.h"
#include "core/AssemblySolve.h"
#include "core/Command.h"
#include "core/ElementHistory.h" // topo::ResolveEdgeOnBody (blend edge picks)
#include "core/Expression.h"
#include "core/Feature.h"
#include "core/MassProps.h"
#include "core/Measure.h"
#include "core/cam/JobDocument.h"
#include "core/drawing/DrawingDimension.h"
#include "core/drawing/DrawingDocument.h"
#include "core/drawing/DrawingExport.h"
#include "core/drawing/DrawingProjection.h"
#include "core/drawing/DrawingRender.h"
#include "core/features/BooleanFeature.h"
#include "core/features/CurveFeature.h"
#include "core/features/DatumAxisFeature.h"
#include "core/features/DatumPlaneFeature.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/FilletFeature.h"
#include "core/features/FrameFeature.h"
#include "core/fem/FemTopo.h"
#include "core/fem/SimDocument.h"
#include "core/io/Autosaver.h"
#include "core/io/GitVault.h"
#include "core/io/ProjectStamp.h"
#include "core/io/RecentProjects.h"
#include "core/io/Serialization.h"
#include "render/Camera.h"
#include "render/FieldRenderer.h"
#include "render/IBLTextures.h"
#include "render/MeshRenderer.h"
#include "render/OutlineRenderer.h"
#include "render/RayTracingRenderer.h"
#include "render/SketchRenderer.h"

#include "core/features/DraftFeature.h"
#include "core/features/LoftFeature.h"
#include "core/features/PatternFeature.h"
#include "core/features/PipeFeature.h"
#include "core/features/RefineFeature.h"
#include "core/features/RevolveFeature.h"
#include "core/features/RibFeature.h"
#include "core/features/ShellFeature.h"
#include "core/features/SketchFeature.h"
#include "core/features/SplitFeature.h"
#include "core/features/SweepFeature.h"
#include "core/features/ThreadFeature.h"
#include "core/fem/FemSolver.h"
#include "core/sketch/SketchProfile.h"
#include "ui/AssemblyActions.h"
#include "ui/CamPlayback.h"   // SyncCamPlayback (SyncRenderersToDocument)
#include "ui/FastenerTool.h"  // SyncFastenerGhost (SyncRenderersToDocument)
#include "ui/FeatureEditor.h" // PickSlot (thread face slot)
#include "ui/Placement.h"
#include "ui/PreviewFeature.h"
#include "ui/SelectionPipeline.h" // ResolveFaceItem (Hole select-first)
#include "ui/SimRunActions.h"     // AdoptStoredSimResults
#include "ui/SimulationActions.h"
#include "ui/SketchInteraction.h" // SketchUVToScreen
#include <nlohmann/json.hpp>

#include "thirdparty/stb_image.h" // stbi_info_from_memory (impl in IBL.cpp)

#include <glm/gtc/matrix_transform.hpp> // glm::translate
#include <glm/gtc/quaternion.hpp>       // glm::mat4_cast

#include <algorithm>
#include <cctype>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <optional>
#include <set>
#include <unordered_map>

// Project-wide variables: the one table every part resolves against, its
// cross-tab undo, and the global undo router that has to decide whether
// Ctrl+Z means the active tab or a project-var edit made on another one.
//
// VariablesPanel.cpp draws them; this is what editing one DOES.
// Declared in ui/VariableActions.h; the layer is described in
// docs/architecture.md#the-ui-actions-layer.

namespace ui {

// ---- Project-wide variables (Phase V) -------------------------------------

namespace {
std::vector<LinkUpdate>& ScopeLinks() {
  static std::vector<LinkUpdate> links;
  return links;
}
} // namespace

std::vector<LinkUpdate> TakeScopeLinkUpdates() {
  std::vector<LinkUpdate> out = std::move(ScopeLinks());
  ScopeLinks().clear();
  return out;
}

namespace {
// The assemblies whose follow-up solve waits for a heavy feature build of a
// part they place, by slot id (PollDeferredAssemblySolves solves them).
std::set<uint64_t>& DeferredSolves() {
  static std::set<uint64_t> slots;
  return slots;
}

// The assemblies whose LOOK -- the solve an open or a tab switch runs on the
// one in front -- waits for such a build. Apart from DeferredSolves because
// no call's answer waits on them: an open answers while its features build.
std::set<uint64_t>& LookDeferredSolves() {
  static std::set<uint64_t> slots;
  return slots;
}

// The name of a part `a` places, anywhere in its subtree, that has a heavy
// feature waiting or building off the frame; empty when none has.
std::string PlacedPartBuilding(AppState& state, const AssemblyDocument& a,
                               const assembly::PartResolver& partById,
                               const assembly::AssemblyResolver& asmById) {
  if (!AnyFeatureBuildPending(state))
    return {};
  for (const auto& [slotId, version] :
       assembly::SubtreeVersions(a, partById, asmById))
    if (const Document* d = FeatureBuildDoc(state, slotId);
        d != nullptr && d->PendingBuild() != nullptr)
      for (const auto& slot : state.parts)
        if (slot.id == slotId)
          return slot.name;
  return {};
}
} // namespace

std::vector<std::string> DeferredAssemblySolves(const AppState& state) {
  std::vector<std::string> names;
  if (DeferredSolves().empty())
    return names;
  for (const auto& slot : state.parts)
    if (DeferredSolves().contains(slot.id))
      names.push_back(slot.name);
  return names;
}

void SolveActiveAssemblyUnlessBuilding(AppState& state) {
  if (!state.assembly)
    return;
  const uint64_t slotId = state.parts[static_cast<size_t>(state.activePart)].id;
  if (const std::string building =
          PlacedPartBuilding(state, *state.assembly, PartResolverFor(state),
                             AssemblyResolverFor(state));
      !building.empty()) {
    if (LookDeferredSolves().insert(slotId).second)
      LOG_INFO("assembly in front is solved once '{}' has built its heavy "
               "features",
               building);
    return;
  }
  (void)SolveActiveAssembly(state);
}

void PollDeferredAssemblySolves(AppState& state) {
  if (DeferredSolves().empty() && LookDeferredSolves().empty())
    return;
  const size_t before = DeferredSolves().size() + LookDeferredSolves().size();
  (void)SolveAssembliesPlacing(state, {});
  const size_t after = DeferredSolves().size() + LookDeferredSolves().size();
  if (after < before)
    LOG_INFO("assemblies: {} solved once the heavy features of the parts "
             "they place landed",
             before - after);
}

std::vector<std::string> PendingAssemblySolves(const AppState& state) {
  std::vector<std::string> names;
  if (DeferredSolves().empty() && LookDeferredSolves().empty())
    return names;
  for (const auto& slot : state.parts)
    if (DeferredSolves().contains(slot.id) ||
        LookDeferredSolves().contains(slot.id))
      names.push_back(slot.name);
  return names;
}

size_t SolveAssembliesPlacing(AppState& state, std::set<uint64_t> changed,
                              bool exprs) {
  // A Frame a mate names moves with whatever placed it, and what is fastened
  // to it follows. Sub-assemblies solve first, and one that solved counts as
  // changed for an assembly placing it.
  const assembly::AssemblyResolver asmById = AssemblyResolverFor(state);
  const assembly::PartResolver partById = PartResolverFor(state);
  std::vector<std::pair<int, size_t>> byDepth; // (nesting depth, slot index)
  {
    std::map<uint64_t, int> depthOf;
    const std::function<int(const AssemblyDocument&, int)> depth =
        [&](const AssemblyDocument& a, int level) -> int {
      int deepest = 0;
      if (level > 8) // a cycle or a runaway: Flatten refuses it elsewhere
        return deepest;
      for (const Occurrence& occ : a.GetOccurrences())
        if (occ.refKind == OccurrenceRef::Assembly)
          if (const AssemblyDocument* sub = asmById(occ.partId)) {
            auto it = depthOf.find(occ.partId);
            const int d =
                it != depthOf.end() ? it->second : depth(*sub, level + 1);
            depthOf[occ.partId] = d;
            deepest = std::max(deepest, d + 1);
          }
      return deepest;
    };
    for (size_t i = 0; i < state.parts.size(); i++)
      if (const AssemblyDocument* a = SlotAssembly(state, i))
        byDepth.push_back({depth(*a, 0), i});
    std::stable_sort(
        byDepth.begin(), byDepth.end(),
        [](const auto& x, const auto& y) { return x.first < y.first; });
  }
  size_t followed = 0;
  for (const auto& [level, i] : byDepth) {
    AssemblyDocument* a = SlotAssembly(state, i);
    const uint64_t slotId = state.parts[i].id;
    const bool exprsMoved =
        exprs && assembly::EvaluateExprs(*a, state.projectSymbols);
    bool follows = DeferredSolves().contains(slotId);
    if (!follows && !exprsMoved && !changed.empty())
      for (const auto& [placed, version] :
           assembly::SubtreeVersions(*a, partById, asmById))
        if (changed.contains(placed)) {
          follows = true;
          break;
        }
    const bool looked = LookDeferredSolves().contains(slotId);
    if (!exprsMoved && !follows && !looked)
      continue;
    // A part it places still builds a heavy feature off the frame: its
    // bodies are those before the feature, so a mate on a face made at or
    // after it would read as broken. Solved when the build lands
    // (docs/assemblies/README.md#assemblies-follow-their-parts).
    if (const std::string building =
            PlacedPartBuilding(state, *a, partById, asmById);
        !building.empty()) {
      if ((exprsMoved || follows) && DeferredSolves().insert(slotId).second)
        LOG_INFO("assembly '{}' is solved once '{}' has built its heavy "
                 "features",
                 state.parts[i].name, building);
      continue;
    }
    DeferredSolves().erase(slotId);
    LookDeferredSolves().erase(slotId);
    followed += follows ? 1 : 0;
    if (a == state.assembly.get()) {
      (void)SolveActiveAssemblyReport(state);
    } else {
      (void)assembly::Solve(*a, partById, asmById);
      a->BumpVersion();
      // Its routes and openings follow the placements that moved.
      (void)SyncRoutes(state, *a, state.parts[i].id);
    }
    changed.insert(state.parts[i].id);
  }
  return followed;
}

namespace {

// Which parts a project-scope sync regenerates.
enum class ProjectScopeParts {
  // Every part: the table's shape changed (a rename, a table, an undo that
  // puts features back, an open), so nothing can be ruled out.
  All,
  // Only the parts that read a project value that moved. A variable's
  // expression is all that changed, and a regeneration is never free on a
  // big project even when it executes nothing: it moves the part's Version,
  // which is what the assembly's tessellation cache keys on, so editing a
  // variable no part read re-meshed every part of the FS car (2192 bodies,
  // 8 s on 8 threads) while every call but ping waited parked behind it
  // (docs/variables/README.md#editing-a-project-variable).
  Readers,
  // An open's: the parts were regenerated by the read against a table the
  // caller hands in; only those reading a value that moved since regenerate.
  // Everything else as All.
  Opened,
};

// The names whose value differs between two evaluations of the table,
// including names only one of them has.
std::vector<std::string> MovedSymbols(const SymbolTable& before,
                                      const SymbolTable& after) {
  std::vector<std::string> moved;
  for (const auto& [name, value] : after) {
    const auto it = before.find(name);
    // `!=` holds for a NaN on either side, so a value that does not
    // evaluate counts as moved.
    if (it == before.end() || it->second != value)
      moved.push_back(name);
  }
  for (const auto& [name, value] : before)
    if (!after.contains(name))
      moved.push_back(name);
  return moved;
}

void SyncProjectScopeFor(AppState& state, ProjectScopeParts which,
                         const SymbolTable* readWith = nullptr) {
  ScopeLinks().clear(); // what THIS edit's gate takes
  const bool narrow = which == ProjectScopeParts::Readers;
  const bool opened = which == ProjectScopeParts::Opened && readWith != nullptr;
  // Re-evaluate the project table (project vars may reference each other — the
  // shared topo-sort orders them), then regenerate the parts against it. A
  // changed project value bakes into each part's feature JSON, so dependent
  // features across all tabs invalidate through the regen cache naturally.
  // The tables' cells are the outermost scope: a variable may read one
  // (bore = lookup("bearings", 6002, "d")), and a part reads them through
  // the project symbols.
  const SymbolTable before = state.projectSymbols;
  SymbolTable cells;
  lookuptable::AddCellSymbols(state.projectTables, cells);
  EvaluateParameterTable(state.projectParameters, state.projectSymbols, &cells,
                         {});
  const std::vector<std::string> moved =
      narrow   ? MovedSymbols(before, state.projectSymbols)
      : opened ? MovedSymbols(*readWith, state.projectSymbols)
               : std::vector<std::string>{};
  // A simulation reading a moved value (or under a full-scope sync such as a
  // rename or table edit) re-checks its study inputs via AdoptStoredSimResults
  // below without forcing unrelated parts to regenerate or bump Version().
  for (size_t i = 0; i < state.parts.size(); i++)
    if (fem::SimDocument* sim = SlotSim(state, i)) {
      if (which != ProjectScopeParts::Readers) {
        sim->InvalidateStudyStamps();
      } else {
        for (const std::string& name : moved)
          if (!sim->FindParameterReferences(name).empty()) {
            sim->InvalidateStudyStamps();
            break;
          }
      }
    }
  // A part reads a moved value through a variable of its own, a feature, a
  // configuration's override or its rules: whatever FindParameterReferences
  // reports, which is what refuses deleting the variable. One that is not
  // yet wired to the project table regenerates whatever it reads.
  const auto reads = [&](Document& d) {
    if (which == ProjectScopeParts::Opened && !opened)
      return true; // no table to compare with: as All
    if (which == ProjectScopeParts::All ||
        (!opened && d.ProjectSymbols() != &state.projectSymbols))
      return true;
    for (const std::string& name : moved)
      if (!d.FindParameterReferences(name).empty())
        return true;
    return false;
  };
  size_t regenerated = 0, parts = 0;
  // The parts whose result the regeneration changed, by slot id: their chain
  // hash moved. An assembly placing one follows it below.
  std::set<uint64_t> changed;
  for (size_t i = 0; i < state.parts.size(); i++) {
    if (Document* d = SlotDoc(state, i)) {
      parts++;
      const bool regenerate = reads(*d);
      d->SetProjectSymbols(&state.projectSymbols);
      d->SetProjectParameters(&state.projectParameters);
      if (regenerate) {
        const size_t tip = d->TipChainHash();
        const uint64_t ver = d->Version();
        d->RegeneratePreservingUnchanged();
        if (d->Version() != ver)
          regenerated++;
        if (d->TipChainHash() != tip || d->Version() != ver)
          changed.insert(state.parts[i].id);
      } else {
        d->RefreshSymbols(); // a new variable is still one it may name
      }
    }
  }
  if (!moved.empty())
    LOG_INFO("project variables: {} value(s) moved, {} of {} part(s) read "
             "them and regenerated",
             moved.size(), regenerated, parts);
  // Every assembly reads the project's variables
  // (docs/assemblies/README.md#numbers-that-are-expressions), and places
  // parts that may have just moved: one whose values moved, or whose
  // problems changed, or that places a part the regeneration above changed,
  // is solved again where they now put it
  // (docs/assemblies/README.md#assemblies-follow-their-parts).
  // The links that copy what moved are taken first -- the edit is their
  // cause -- so no solve below reads a copy behind its source
  // (docs/modeling/derived.md#copies-that-keep-up). Not inside a batch,
  // whose own gate runs before each read.
  if (!(state.document && state.document->InBulkEdit())) {
    std::vector<LinkUpdate> took =
        RefreshLinks(state, /*notice=*/true, /*follow=*/false);
    for (const LinkUpdate& u : took)
      changed.insert(u.partId);
    ScopeLinks().insert(ScopeLinks().end(),
                        std::make_move_iterator(took.begin()),
                        std::make_move_iterator(took.end()));
  }
  const size_t followed = SolveAssembliesPlacing(state, std::move(changed),
                                                 /*exprs=*/true);
  if (followed > 0)
    LOG_INFO("project variables: {} assembly(ies) solved again to follow the "
             "parts they place",
             followed);
  // Every job and drawing reads them too (docs/cam/README.md and
  // docs/drawings/README.md, #numbers-that-are-expressions). A job whose
  // values moved is edited -- unsaved, its verdict no longer current -- and
  // the open one's toolpaths are made again from the new numbers; a drawing
  // whose values moved projects again.
  for (size_t i = 0; i < state.parts.size(); i++) {
    if (cam::JobDocument* j = SlotJob(state, i);
        j != nullptr && cam::EvaluateJobExprs(*j, state.projectSymbols)) {
      if (j == state.job.get()) {
        MarkJobEdited(state);
#ifdef HAVE_CAM
        RefreshCamToolpaths(state);
#endif
      } else {
        j->MarkEdited();
      }
    }
    if (DrawingDocument* d = SlotDrawing(state, i);
        d != nullptr && drawing::EvaluateExprs(*d, state.projectSymbols) &&
        d == state.drawing.get())
      RequestDrawingUpdate(state);
  }
  // A simulation's result whose inputs the new values did not touch is
  // still the answer: the regenerations above moved its subjects' stamps (an
  // open regenerates every part once more, here).
  AdoptStoredSimResults(state);
}

} // namespace

void SyncProjectScope(AppState& state) {
  SyncProjectScopeFor(state, ProjectScopeParts::All);
}

void SyncProjectScopeAfterRead(AppState& state, const SymbolTable& readWith) {
  SyncProjectScopeFor(state, ProjectScopeParts::Opened, &readWith);
}

const Parameter* FindProjectParameter(const AppState& state,
                                      const std::string& name) {
  for (const Parameter& p : state.projectParameters)
    if (p.name == name)
      return &p;
  return nullptr;
}

namespace {

// The part slot whose document is `doc`, 0 when none is.
uint64_t PartIdOf(const AppState& state, const Document& doc) {
  for (size_t i = 0; i < state.parts.size(); i++)
    if (SlotDoc(const_cast<AppState&>(state), i) == &doc)
      return state.parts[i].id;
  return 0;
}

// Whether requirement `r` reads variable `name` in the scope `part` names
// (0: the project's). An `expression` requirement on a part reads that
// part's scope, where a local variable shadows a project one; every other
// expression a requirement holds (a bound) reads the project's.
bool ReadsInScope(const AppState& state, const req::Requirement& r,
                  const std::string& name, uint64_t part) {
  const bool partScope =
      r.Kind() == "expression" && r.measure.contains("document");
  if (part != 0) {
    if (!partScope || r.Document() != part)
      return false;
  } else if (partScope) {
    const auto slot = SlotIndexById(state, r.Document());
    const Document* d =
        slot ? SlotDoc(const_cast<AppState&>(state), *slot) : nullptr;
    if (d != nullptr && d->FindParameter(name) != nullptr)
      return false; // its part's own variable of the name
  }
  return req::ReadsName(r, name);
}

// A variable renamed: every requirement reading it where it means it
// follows, as a feature's expression does.
void RewriteRequirements(AppState& state, const std::string& from,
                         const std::string& to, uint64_t part) {
  bool changed = false;
  for (req::Requirement& r : state.requirements)
    if (ReadsInScope(state, r, from, part))
      changed = req::RenameIn(r, from, to) || changed;
  if (changed) {
    state.requirementsEdits++;
    state.projectMetaDirty = true;
  }
}

// The simulation tabs whose studies read variable `name` in the scope
// `part` names (0: the project's), with their slot index. A simulation of a
// part reads that part's scope, where a local variable shadows a project
// one; a simulation of an assembly, or of a part that is gone, reads the
// project's.
template <class F>
void ForEachSimInScope(AppState& state, const std::string& name, uint64_t part,
                       F&& visit) {
  for (size_t i = 0; i < state.parts.size(); i++) {
    fem::SimDocument* sim = SlotSim(state, i);
    if (sim == nullptr)
      continue;
    const fem::SimSubject& subject = sim->Subject();
    const bool ofPart = subject.kind == fem::SubjectKind::Part;
    if (part != 0) {
      if (!ofPart || subject.docId != part)
        continue;
    } else if (ofPart) {
      const Document* d = PartDocById(state, subject.docId);
      if (d != nullptr && d->FindParameter(name) != nullptr)
        continue; // its part's own variable of the name
    }
    visit(i, *sim);
  }
}

// A variable renamed: every simulation reading it where it means it follows,
// as its subject's features do.
void RewriteSimulations(AppState& state, const std::string& from,
                        const std::string& to, uint64_t part) {
  ForEachSimInScope(state, from, part, [&](size_t, fem::SimDocument& sim) {
    (void)sim.RenameReferences(from, to); // saved; same values
  });
}

std::vector<std::string>
SimulationReferences(AppState& state, const std::string& name, uint64_t part) {
  std::vector<std::string> refs;
  ForEachSimInScope(state, name, part, [&](size_t i, fem::SimDocument& sim) {
    for (const std::string& owner : sim.FindParameterReferences(name))
      refs.push_back(state.parts[i].name + ": " + owner);
  });
  return refs;
}

} // namespace

std::vector<std::string> RequirementReferences(const AppState& state,
                                               const std::string& name,
                                               uint64_t part) {
  std::vector<std::string> refs;
  for (const req::Requirement& r : state.requirements)
    if (ReadsInScope(state, r, name, part))
      refs.push_back("requirement '" + r.name + "'");
  return refs;
}

namespace {
// A project-variable rename in every assembly: its mates, placements,
// relations, studies and the rest (AssemblyDocument::VisitExprs), what
// Document::RewriteProjectVarRefs does for a part's.
void RewriteAssemblyRefs(AppState& state, const std::string& from,
                         const std::string& to) {
  for (size_t i = 0; i < state.parts.size(); i++)
    if (AssemblyDocument* a = SlotAssembly(state, i)) {
      bool changed = false;
      a->VisitExprs([&](const std::string&, const ExprSlot& slot) {
        changed |= RenameInSlot(slot, from, to);
      });
      if (changed)
        a->MarkEdited(); // saved; the values are the same
    }
  // And every job's and drawing's.
  for (size_t i = 0; i < state.parts.size(); i++) {
    bool changed = false;
    const auto rename = [&](const std::string&, const ExprSlot& slot) {
      changed |= RenameInSlot(slot, from, to);
    };
    if (cam::JobDocument* j = SlotJob(state, i)) {
      j->VisitExprs(rename);
      if (changed)
        j->MarkEdited();
    }
    if (DrawingDocument* d = SlotDrawing(state, i)) {
      changed = false;
      d->VisitExprs(rename);
      if (changed)
        d->BumpVersion();
    }
  } // And every simulation's that reads the project's variable.
  RewriteSimulations(state, from, to, 0);
}
} // namespace

namespace {
// A part's own variable renamed on its command stack, and what reads it
// outside the part -- its requirements, the simulations of it -- renamed
// with it: undone and redone as one step, so an undo never leaves a
// simulation's study reading a name the part no longer has.
class RenamePartVariableCommand : public RenameVariableCommand {
public:
  RenamePartVariableCommand(AppState& state, uint64_t partId,
                            std::string oldName, std::string newName)
      : RenameVariableCommand(oldName, newName), m_state(state),
        m_partId(partId), m_old(std::move(oldName)), m_new(std::move(newName)) {
  }

  bool Execute(Document& doc) override {
    if (!RenameVariableCommand::Execute(doc))
      return false;
    Follow(m_old, m_new);
    return true;
  }
  void Undo(Document& doc) override {
    RenameVariableCommand::Undo(doc);
    Follow(m_new, m_old);
  }

private:
  void Follow(const std::string& from, const std::string& to) {
    RewriteRequirements(m_state, from, to, m_partId);
    RewriteSimulations(m_state, from, to, m_partId);
  }
  AppState& m_state;
  uint64_t m_partId;
  std::string m_old, m_new;
};
} // namespace

bool RenamePartVariable(AppState& state, Document& doc,
                        const std::string& oldName,
                        const std::string& newName) {
  return state.commands->Execute(
      std::make_unique<RenamePartVariableCommand>(state, PartIdOf(state, doc),
                                                  oldName, newName),
      doc);
}

bool RemovePartVariable(AppState& state, Document& doc, const std::string& name,
                        std::vector<std::string>* outRefs) {
  std::vector<std::string> refs = doc.FindParameterReferences(name);
  for (std::string& r :
       RequirementReferences(state, name, PartIdOf(state, doc)))
    refs.push_back(std::move(r));
  for (std::string& r : SimulationReferences(state, name, PartIdOf(state, doc)))
    refs.push_back(std::move(r));
  if (!refs.empty()) {
    if (outRefs != nullptr)
      *outRefs = std::move(refs);
    return false;
  }
  return state.commands->Execute(std::make_unique<DeleteVariableCommand>(name),
                                 doc);
}

std::vector<std::string> ProjectVarReferences(AppState& state,
                                              const std::string& name) {
  const auto& engine = ExpressionEngine::Default();
  const auto references = [&](const std::string& text) {
    if (text.empty())
      return false;
    const auto compiled = engine.Compile(text);
    return compiled.has_value() && (*compiled)->Dependencies().contains(name);
  };
  std::vector<std::string> refs;
  for (const Parameter& p : state.projectParameters)
    if (p.name != name && references(p.expression))
      refs.push_back("project variable '" + p.name + "'");
  // A project variable's references span every part (walk all slots, not just
  // the active doc); a part with a same-named LOCAL variable shadows it, so its
  // references belong to the local one and don't block the project delete.
  for (size_t i = 0; i < state.parts.size(); i++) {
    Document* d = SlotDoc(state, i);
    if (d == nullptr || d->FindParameter(name) != nullptr)
      continue;
    for (const std::string& r : d->FindParameterReferences(name))
      refs.push_back(state.parts[i].name + ": " + r);
  }
  // An assembly reads the project's variables (it has none of its own):
  // each mate, placement, relation, study... that reads it, once.
  for (size_t i = 0; i < state.parts.size(); i++)
    if (AssemblyDocument* a = SlotAssembly(state, i)) {
      std::vector<std::string> owners;
      a->VisitExprs([&](const std::string& owner, const ExprSlot& slot) {
        if (SlotReads(slot, name) &&
            std::find(owners.begin(), owners.end(), owner) == owners.end())
          owners.push_back(owner);
      });
      for (const std::string& owner : owners)
        refs.push_back(state.parts[i].name + ": " + owner);
    }
  // A job and a drawing read them the same way.
  for (size_t i = 0; i < state.parts.size(); i++) {
    std::vector<std::string> owners;
    const auto reads = [&](const std::string& owner, const ExprSlot& slot) {
      if (SlotReads(slot, name) &&
          std::find(owners.begin(), owners.end(), owner) == owners.end())
        owners.push_back(owner);
    };
    if (cam::JobDocument* j = SlotJob(state, i))
      j->VisitExprs(reads);
    if (DrawingDocument* d = SlotDrawing(state, i))
      d->VisitExprs(reads);
    for (const std::string& owner : owners)
      refs.push_back(state.parts[i].name + ": " + owner);
  }
  // A simulation's studies and mesh read it as a part's features do.
  for (std::string& r : SimulationReferences(state, name, 0))
    refs.push_back(std::move(r));
  // A requirement that reads it: deleting the variable would leave the
  // requirement unresolved, so it is refused like a feature's reference.
  for (std::string& r : RequirementReferences(state, name, 0))
    refs.push_back(std::move(r));
  return refs;
}

namespace {
// The features an entry names, as they stand now: what the opposite entry
// (redo for an undo, undo for a redo) puts back.
std::vector<ProjectVarSnapshot::FeatureState>
CurrentFeatureStates(AppState& state,
                     const std::vector<ProjectVarSnapshot::FeatureState>& of) {
  std::vector<ProjectVarSnapshot::FeatureState> out;
  for (const ProjectVarSnapshot::FeatureState& f : of)
    // the live part: its authored features, not a placement of it
    if (Document* d = PartDocById(state, f.partId))
      if (const Feature* feature = d->FindFeatureById(f.featureId))
        out.push_back(
            {f.partId, f.featureId, DocumentIO::FeatureToJson(*feature)});
  return out;
}

std::vector<ProjectVarSnapshot::PartParamState> CurrentPartParamStates(
    AppState& state,
    const std::vector<ProjectVarSnapshot::PartParamState>& of) {
  std::vector<ProjectVarSnapshot::PartParamState> out;
  for (const ProjectVarSnapshot::PartParamState& pp : of)
    // The entry's parameters as they stand now, not a configured copy's:
    // the live part: its authored parameters
    if (Document* d = PartDocById(state, pp.partId)) {
      ProjectVarSnapshot::PartParamState now{pp.partId, {}};
      for (const Parameter& p : pp.params)
        if (const Parameter* cur = d->FindParameter(p.name))
          now.params.push_back(*cur);
      out.push_back(std::move(now));
    }
  return out;
}

// Applies a project-var undo/redo snapshot: put back the features and any
// cross-tab part-local parameter tables it names, replay the cross-part
// reference rewrite (rename only), restore the project table, regenerate all.
void ApplyProjectVarSnapshot(AppState& state, const ProjectVarSnapshot& s) {
  if (s.layout) { // a tab edit: the names and folders, and nothing else
    ApplyTabLayout(state, *s.layout);
    return;
  }
  // An import from another project, taken out or put back whole. What it
  // brought is read by nothing else (ImportStillUsedBy is asked first), so
  // no other document regenerates.
  if (s.imported) {
    const bool here = !s.imported->here;
    if (!here)
      MoveImported(state, *s.imported, false);
    state.projectParameters = s.params;
    state.projectTables = s.tables;
    state.projectTemplates = s.templates;
    state.projectRouteTypes = s.routeTypes;
    SymbolTable cells;
    lookuptable::AddCellSymbols(state.projectTables, cells);
    EvaluateParameterTable(state.projectParameters, state.projectSymbols,
                           &cells, {});
    for (size_t i = 0; i < state.parts.size(); i++)
      if (Document* d = SlotDoc(state, i))
        d->RefreshSymbols();
    if (here)
      MoveImported(state, *s.imported, true);
    return;
  }
  // A part whose features come back regenerates ONCE, after the project
  // table is evaluated: the guards defer it past SyncProjectScope, so a
  // feature reading a variable this entry restores never sees the old table.
  std::vector<std::unique_ptr<Document::BulkEdit>> guards;
  std::set<Document*> guarded;
  for (const auto& [part, sketches] : s.solved)
    if (Document* d = PartDocById(state, part)) // the live part's sketches
      sketches->PutBack(*d, /*lastEdit=*/false);
  for (const ProjectVarSnapshot::FeatureState& f : s.features) {
    // the live part: its authored features, not a placement of it
    Document* d = PartDocById(state, f.partId);
    size_t index = 0;
    if (d == nullptr || d->FindFeatureById(f.featureId, &index) == nullptr)
      continue;
    if (guarded.insert(d).second)
      guards.push_back(std::make_unique<Document::BulkEdit>(*d));
    d->ReplaceFeature(index, DocumentIO::FeatureFromJson(f.json));
  }
  for (const ProjectVarSnapshot::PartParamState& pp : s.partParams) {
    // the live part: restore its local parameters before SyncProjectScope
    if (Document* d = PartDocById(state, pp.partId)) {
      // Only the variables the entry names: the rest of the table keeps
      // whatever was done to it since.
      std::vector<Parameter> table = d->GetParameters();
      for (const Parameter& p : pp.params)
        for (Parameter& t : table)
          if (t.name == p.name)
            t = p;
      d->SetParametersRaw(std::move(table));
      d->RefreshSymbols();
    }
  }
  if (!s.docRefFrom.empty()) {
    for (size_t i = 0; i < state.parts.size(); i++)
      if (Document* d = SlotDoc(state, i))
        d->RewriteProjectVarRefs(s.docRefFrom, s.docRefTo);
    RewriteAssemblyRefs(state, s.docRefFrom, s.docRefTo);
    RewriteRequirements(state, s.docRefFrom, s.docRefTo, 0);
  }
  state.projectParameters = s.params;
  state.projectTables = s.tables;
  state.projectTemplates = s.templates;
  state.projectRouteTypes = s.routeTypes;
  SyncProjectScope(state);
}
// Pushes a project-var undo entry capturing the PRE-edit table (restored on
// undo) plus the reference rewrite undo must replay across parts (empty for
// set/delete; the reverse rename for a rename). Clears the redo stack.
void PushProjectVarUndo(AppState& state, std::vector<Parameter> preEdit,
                        std::string undoRefFrom, std::string undoRefTo) {
  ProjectVarSnapshot s;
  s.params = std::move(preEdit);
  s.tables = state.projectTables;
  s.templates = state.projectTemplates;
  s.routeTypes = state.projectRouteTypes;
  s.stamp = NextActionStamp();
  s.docRefFrom = std::move(undoRefFrom);
  s.docRefTo = std::move(undoRefTo);
  // Not a part in a BulkEdit (a batch): its sketches move once that ends.
  for (const PartSlot& slot : state.parts)
    if (const Document* d = PartDocById(state, slot.id);
        d != nullptr && !d->InBulkEdit())
      if (SolvedSketches at = SolvedSketches::Before(*d); !at.sketches.empty())
        s.solved[slot.id] = std::make_shared<SolvedSketches>(std::move(at));
  state.projectVarHistory.undo.push_back(std::move(s));
  state.projectVarHistory.redo.clear();
  // The project's own content, saved in no document: a variable nothing
  // reads regenerates no part, so no stamp said it was unsaved.
  state.projectMetaDirty = true;
}

// The edit the last entry undoes has regenerated the parts: the entry keeps
// the sketches it moved.
void SettleUndoSketches(AppState& state) {
  auto& solved = state.projectVarHistory.undo.back().solved;
  std::erase_if(solved, [&](auto& entry) {
    const Document* d = PartDocById(state, entry.first);
    if (d == nullptr || d->InBulkEdit())
      return true;
    SolvedSketches now = *entry.second;
    now.Settle(*d);
    entry.second = std::make_shared<SolvedSketches>(std::move(now));
    return entry.second->sketches.empty();
  });
}

bool ApplyProjectVarUpdates(AppState& state,
                            const std::vector<ProjectVarUpdate>& updates) {
  if (updates.empty())
    return false;
  for (const ProjectVarUpdate& u : updates)
    if (!ExpressionEngine::Default().IsValidParameterName(u.name))
      return false;
  PushProjectVarUndo(state, state.projectParameters, {}, {});
  for (const ProjectVarUpdate& u : updates) {
    const auto it = std::find_if(
        state.projectParameters.begin(), state.projectParameters.end(),
        [&](const Parameter& p) { return p.name == u.name; });
    if (it != state.projectParameters.end()) {
      it->expression = u.expression;
      if (u.comment.has_value())
        it->comment = *u.comment;
    } else {
      state.projectParameters.push_back(
          {u.name, u.expression, u.comment.value_or(""), 0.0, {}});
    }
  }
  SyncProjectScopeFor(state, ProjectScopeParts::Readers);
  SettleUndoSketches(state);
  return true;
}
} // namespace

void PushProjectVarUndoWithFeatures(
    AppState& state, std::vector<ProjectVarSnapshot::FeatureState> features) {
  PushProjectVarUndo(state, state.projectParameters, {}, {});
  state.projectVarHistory.undo.back().features = std::move(features);
  // Nothing settles this entry's sketches: the features it names hold them.
  state.projectVarHistory.undo.back().solved.clear();
}

bool SetProjectVariable(AppState& state, const std::string& name,
                        const std::string& expression,
                        const std::string& comment) {
  return ApplyProjectVarUpdates(state, {{name, expression, comment}});
}

bool SetProjectVariables(AppState& state,
                         const std::vector<ProjectVarUpdate>& updates) {
  return ApplyProjectVarUpdates(state, updates);
}

bool RemoveProjectVariable(AppState& state, const std::string& name,
                           std::vector<std::string>* outRefs) {
  const auto it = std::find_if(
      state.projectParameters.begin(), state.projectParameters.end(),
      [&](const Parameter& p) { return p.name == name; });
  if (it == state.projectParameters.end())
    return false;
  std::vector<std::string> refs = ProjectVarReferences(state, name);
  if (!refs.empty()) {
    if (outRefs != nullptr)
      *outRefs = std::move(refs);
    return false;
  }
  PushProjectVarUndo(state, state.projectParameters, {}, {});
  state.projectParameters.erase(std::find_if(
      state.projectParameters.begin(), state.projectParameters.end(),
      [&](const Parameter& p) { return p.name == name; }));
  // Refused above while anything reads it, so only a part reading it
  // through a same-named variable of its own (which shadows it) could.
  SyncProjectScopeFor(state, ProjectScopeParts::Readers);
  SettleUndoSketches(state);
  return true;
}

bool RenameProjectVariable(AppState& state, const std::string& oldName,
                           const std::string& newName) {
  if (FindProjectParameter(state, oldName) == nullptr ||
      FindProjectParameter(state, newName) != nullptr ||
      !ExpressionEngine::Default().IsValidParameterName(newName)) {
    return false;
  }
  // Undo restores the pre-edit table AND reverses the ref rewrite (newName ->
  // oldName) across every part.
  PushProjectVarUndo(state, state.projectParameters, newName, oldName);
  const auto& engine = ExpressionEngine::Default();
  for (Parameter& p : state.projectParameters) {
    if (p.name == oldName)
      p.name = newName;
    p.expression = engine.RenameIdentifier(p.expression, oldName, newName);
  }
  for (size_t i = 0; i < state.parts.size(); i++)
    if (Document* d = SlotDoc(state, i))
      d->RewriteProjectVarRefs(oldName, newName);
  RewriteAssemblyRefs(state, oldName, newName);
  RewriteRequirements(state, oldName, newName, 0);
  SyncProjectScope(state);
  SettleUndoSketches(state);
  return true;
}

std::string SetProjectTable(AppState& state, lookuptable::Table table) {
  if (std::string why = lookuptable::Validate(table); !why.empty())
    return why;
  PushProjectVarUndo(state, state.projectParameters, {}, {});
  auto it = std::find_if(
      state.projectTables.begin(), state.projectTables.end(),
      [&](const lookuptable::Table& t) { return t.name == table.name; });
  if (it != state.projectTables.end())
    *it = std::move(table);
  else
    state.projectTables.push_back(std::move(table));
  SyncProjectScope(state);
  SettleUndoSketches(state);
  return {};
}

bool ExprReadsTable(const std::string& text, const std::string& name) {
  // A reference is a lookup whose table is this one, by its quoted name:
  // the text holds "name" or 'name' right after lookup( -- the parser's
  // own rule for a table, read without compiling every expression.
  for (size_t at = text.find("lookup"); at != std::string::npos;
       at = text.find("lookup", at + 1)) {
    size_t i = at + 6;
    while (i < text.size() && std::isspace(static_cast<unsigned char>(text[i])))
      i++;
    if (i >= text.size() || text[i] != '(')
      continue;
    i++;
    while (i < text.size() && std::isspace(static_cast<unsigned char>(text[i])))
      i++;
    if (i < text.size() && (text[i] == '"' || text[i] == '\'') &&
        text.compare(i + 1, name.size(), name) == 0 &&
        i + 1 + name.size() < text.size() &&
        text[i + 1 + name.size()] == text[i])
      return true;
  }
  return false;
}

std::vector<std::string> ProjectTableReferences(AppState& state,
                                                const std::string& name) {
  const auto references = [&](const std::string& text) {
    return ExprReadsTable(text, name);
  };
  std::vector<std::string> refs;
  for (const Parameter& p : state.projectParameters)
    if (references(p.expression))
      refs.push_back("project variable '" + p.name + "'");
  for (size_t i = 0; i < state.parts.size(); i++) {
    Document* d = SlotDoc(state, i);
    if (d == nullptr)
      continue;
    for (const Parameter& p : d->GetParameters())
      if (references(p.expression))
        refs.push_back(state.parts[i].name + ": variable '" + p.name + "'");
    std::string last; // each feature and study once
    d->ForEachExprText([&](const std::string& owner, const std::string& text) {
      if (owner != last && references(text)) {
        refs.push_back(state.parts[i].name + ": " + owner);
        last = owner;
      }
    });
  }
  for (size_t i = 0; i < state.parts.size(); i++)
    if (AssemblyDocument* a = SlotAssembly(state, i)) {
      std::string last; // each owner once
      a->VisitExprs([&](const std::string& owner, const ExprSlot& slot) {
        if (owner != last && slot.Bound() && references(slot.Expr())) {
          refs.push_back(state.parts[i].name + ": " + owner);
          last = owner;
        }
      });
    }
  for (size_t i = 0; i < state.parts.size(); i++) {
    std::string last; // each owner once
    const auto reads = [&](const std::string& owner, const ExprSlot& slot) {
      if (owner != last && slot.Bound() && references(slot.Expr())) {
        refs.push_back(state.parts[i].name + ": " + owner);
        last = owner;
      }
    };
    if (cam::JobDocument* j = SlotJob(state, i))
      j->VisitExprs(reads);
    if (DrawingDocument* d = SlotDrawing(state, i))
      d->VisitExprs(reads);
  }
  for (const req::Requirement& r : state.requirements)
    if (req::ReadsTable(r, name))
      refs.push_back("requirement '" + r.name + "'");
  return refs;
}

std::string RemoveProjectTable(AppState& state, const std::string& name) {
  const auto it =
      std::find_if(state.projectTables.begin(), state.projectTables.end(),
                   [&](const lookuptable::Table& t) { return t.name == name; });
  if (it == state.projectTables.end()) {
    std::string names;
    for (const lookuptable::Table& t : state.projectTables)
      names += (names.empty() ? "" : ", ") + t.name;
    return "no table '" + name + "' -- " +
           (names.empty() ? std::string("this project has no tables")
                          : "the tables are " + names);
  }
  if (std::vector<std::string> refs = ProjectTableReferences(state, name);
      !refs.empty()) {
    std::string list;
    for (const std::string& r : refs)
      list += (list.empty() ? "" : "; ") + r;
    return "table '" + name + "' is read by " + list + " -- change those first";
  }
  PushProjectVarUndo(state, state.projectParameters, {}, {});
  state.projectTables.erase(it);
  SyncProjectScope(state);
  SettleUndoSketches(state);
  return {};
}

namespace {
ProjectVarSnapshot InvertProjectSnapshot(AppState& state,
                                         const ProjectVarSnapshot& entry) {
  ProjectVarSnapshot inv;
  if (entry.layout) {
    inv.stamp = entry.stamp;
    inv.layout = CaptureTabLayout(state);
    return inv;
  }
  inv.imported = entry.imported;
  inv.params = state.projectParameters;
  inv.tables = state.projectTables;
  inv.templates = state.projectTemplates;
  inv.routeTypes = state.projectRouteTypes;
  inv.stamp = entry.stamp;
  inv.docRefFrom = entry.docRefTo;
  inv.docRefTo = entry.docRefFrom;
  inv.features = CurrentFeatureStates(state, entry.features);
  inv.partParams = CurrentPartParamStates(state, entry.partParams);
  for (const auto& [part, sketches] : entry.solved)
    inv.solved[part] = std::make_shared<SolvedSketches>(sketches->Reversed());
  return inv;
}
} // namespace

bool UndoProjectVars(AppState& state, std::string* why) {
  if (state.projectVarHistory.undo.empty())
    return false;
  // An import something else has come to use stays, its entry with it: taken
  // out, it would leave an assembly placing nothing.
  if (const ProjectVarSnapshot& top = state.projectVarHistory.undo.back();
      top.imported)
    if (const std::vector<std::string> used =
            ImportStillUsedBy(state, *top.imported, top);
        !used.empty()) {
      std::string list;
      for (size_t i = 0; i < used.size() && i < 3; i++)
        list += (list.empty() ? "" : ", ") + used[i];
      if (used.size() > 3)
        list += " and " + std::to_string(used.size() - 3) + " more";
      LOG_WARN("undo refused: the import is used by {}", list);
      if (why != nullptr)
        *why = "the last change is an import from another project, and " +
               list + (used.size() == 1 ? " uses" : " use") +
               " what it brought; remove that first";
      return false;
    }
  ProjectVarSnapshot entry = std::move(state.projectVarHistory.undo.back());
  state.projectVarHistory.undo.pop_back();
  state.projectVarHistory.redo.push_back(InvertProjectSnapshot(state, entry));
  ApplyProjectVarSnapshot(state, entry);
  state.projectMetaDirty = true;
  return true;
}

bool RedoProjectVars(AppState& state, std::string* why) {
  if (state.projectVarHistory.redo.empty())
    return false;
  // A tab made since (add_part is no undo step) may have taken a name the
  // import would bring back.
  if (const ProjectVarSnapshot& top = state.projectVarHistory.redo.back();
      top.imported && !top.imported->here)
    for (const PartSlot& held : top.imported->held)
      if (std::any_of(state.parts.begin(), state.parts.end(),
                      [&](const PartSlot& s) { return s.name == held.name; })) {
        LOG_WARN("redo refused: '{}' is another tab's name now", held.name);
        if (why != nullptr)
          *why = "it would bring back the document '" + held.name +
                 "', and another has that name now; rename that one first";
        return false;
      }
  ProjectVarSnapshot entry = std::move(state.projectVarHistory.redo.back());
  state.projectVarHistory.redo.pop_back();
  state.projectVarHistory.undo.push_back(InvertProjectSnapshot(state, entry));
  ApplyProjectVarSnapshot(state, entry);
  state.projectMetaDirty = true;
  return true;
}

// ---- Global undo routing (Phase V) ----------------------------------------
// A project-variable edit spans every tab, so it can't ride any one document's
// CommandStack. Rather than merge the (separate, per-tab) stacks, every
// undoable action is stamped from one monotonic action clock (NextActionStamp);
// the global Undo/Redo route to whichever source holds the most recent stamp.
// This keeps each per-tab stack intact and correct while making Ctrl+Z undo the
// user's genuinely-last action even when it crossed into project scope.

namespace {
uint64_t ActiveTabTopUndoStamp(const AppState& state) {
  if (state.assembly)
    return state.assemblyHistory.undoStamps.empty()
               ? 0
               : state.assemblyHistory.undoStamps.back();
  if (state.drawing)
    return state.drawingHistory.undoStamps.empty()
               ? 0
               : state.drawingHistory.undoStamps.back();
  if (state.job)
    return state.jobHistory.undoStamps.empty()
               ? 0
               : state.jobHistory.undoStamps.back();
  if (state.sim)
    return state.simHistory.undoStamps.empty()
               ? 0
               : state.simHistory.undoStamps.back();
  return state.commands ? state.commands->TopUndoStamp() : 0;
}
uint64_t ActiveTabTopRedoStamp(const AppState& state) {
  if (state.assembly)
    return state.assemblyHistory.redoStamps.empty()
               ? 0
               : state.assemblyHistory.redoStamps.back();
  if (state.drawing)
    return state.drawingHistory.redoStamps.empty()
               ? 0
               : state.drawingHistory.redoStamps.back();
  if (state.job)
    return state.jobHistory.redoStamps.empty()
               ? 0
               : state.jobHistory.redoStamps.back();
  if (state.sim)
    return state.simHistory.redoStamps.empty()
               ? 0
               : state.simHistory.redoStamps.back();
  return state.commands ? state.commands->TopRedoStamp() : 0;
}
void ActiveTabUndo(AppState& state) {
  if (state.assembly)
    UndoAssembly(state);
  else if (state.drawing)
    UndoDrawing(state);
  else if (state.job)
    UndoJob(state);
  else if (state.sim)
    UndoSim(state);
  else if (state.commands && state.commands->CanUndo())
    state.commands->Undo(*state.document);
}
void ActiveTabRedo(AppState& state) {
  if (state.assembly)
    RedoAssembly(state);
  else if (state.drawing)
    RedoDrawing(state);
  else if (state.job)
    RedoJob(state);
  else if (state.sim)
    RedoSim(state);
  else if (state.commands && state.commands->CanRedo())
    state.commands->Redo(*state.document);
}
} // namespace

bool CanGlobalUndo(const AppState& state) {
  return !state.catalogHistory.undo.empty() ||
         !state.projectVarHistory.undo.empty() ||
         ActiveTabTopUndoStamp(state) != 0;
}
bool CanGlobalRedo(const AppState& state) {
  return !state.catalogHistory.redo.empty() ||
         !state.projectVarHistory.redo.empty() ||
         ActiveTabTopRedoStamp(state) != 0;
}
void GlobalUndo(AppState& state, std::string* why) {
  const uint64_t proj = state.projectVarHistory.undo.empty()
                            ? 0
                            : state.projectVarHistory.undo.back().stamp;
  const uint64_t catalogStamp = state.catalogHistory.undo.empty()
                                    ? 0
                                    : state.catalogHistory.undo.back().stamp;
  if (catalogStamp > proj && catalogStamp > ActiveTabTopUndoStamp(state)) {
    UndoCatalog(state);
    return;
  }
  // Undo the most recent action: the larger stamp wins (stamps are unique).
  if (proj != 0 && proj > ActiveTabTopUndoStamp(state))
    UndoProjectVars(state, why);
  else
    ActiveTabUndo(state);
}
void GlobalRedo(AppState& state, std::string* why) {
  uint64_t proj = state.projectVarHistory.redo.empty()
                      ? UINT64_MAX
                      : state.projectVarHistory.redo.back().stamp;
  uint64_t tab = ActiveTabTopRedoStamp(state);
  if (tab == 0)
    tab = UINT64_MAX;
  const uint64_t catalogStamp = state.catalogHistory.redo.empty()
                                    ? UINT64_MAX
                                    : state.catalogHistory.redo.back().stamp;
  if (catalogStamp < proj && catalogStamp < tab) {
    RedoCatalog(state);
    return;
  }
  if (proj == UINT64_MAX && tab == UINT64_MAX)
    return;
  // Redo the action undone most recently: the SMALLER redo-top stamp wins.
  if (proj < tab)
    RedoProjectVars(state, why);
  else
    ActiveTabRedo(state);
}

namespace {
std::string TrimAscii(std::string_view sv) {
  size_t a = 0;
  size_t b = sv.size();
  auto ws = [](unsigned char c) {
    return c == ' ' || c == '\t' || c == '\r' || c == '\n';
  };
  while (a < b && ws(static_cast<unsigned char>(sv[a])))
    a++;
  while (b > a && ws(static_cast<unsigned char>(sv[b - 1])))
    b--;
  return std::string(sv.substr(a, b - a));
}

bool IsConstantExpression(const std::string& expr) {
  if (expr.empty())
    return true;
  const auto parsed = ExpressionEngine::Default().Compile(expr);
  return parsed.has_value() && (*parsed)->Dependencies().empty();
}
} // namespace

// A variable a drag may overwrite with a number: its expression is a number
// (with a unit, perhaps) and nothing else. `2*50` and `wheelbase/2 + 10`
// are not: the drag would replace what was written with what it evaluates to.
static bool IsPlainNumber(const std::string& expr) {
  const std::string t = TrimAscii(expr);
  if (t.empty() || !IsConstantExpression(t))
    return false;
  size_t i = 0;
  if (t[i] == '-' || t[i] == '+')
    i++;
  bool digits = false;
  while (i < t.size() &&
         (std::isdigit(static_cast<unsigned char>(t[i])) || t[i] == '.')) {
    digits = true;
    i++;
  }
  if (!digits)
    return false;
  if (i < t.size() && (t[i] == 'e' || t[i] == 'E')) {
    size_t j = i + 1;
    if (j < t.size() && (t[j] == '-' || t[j] == '+'))
      j++;
    if (j < t.size() && std::isdigit(static_cast<unsigned char>(t[j]))) {
      i = j;
      while (i < t.size() && std::isdigit(static_cast<unsigned char>(t[i])))
        i++;
    }
  }
  while (i < t.size() && t[i] == ' ')
    i++;
  for (; i < t.size(); i++) // a unit: letters only
    if (!std::isalpha(static_cast<unsigned char>(t[i])))
      return false;
  return true;
}

FrameGizmoBinding InspectFrameOriginBinding(const AppState& state,
                                            const Document& doc,
                                            const FrameFeature& fr) {
  return InspectFrameOriginBinding(state, doc, fr, doc.ActiveConfig());
}

FrameGizmoBinding
InspectFrameOriginBinding(const AppState& state, const Document& doc,
                          const FrameFeature& fr,
                          const Configuration* configuration) {
  FrameGizmoBinding out;
  if (!fr.GetError().empty())
    return out;
  std::array<std::string, 3> exprs;
  if (fr.kind == FrameKind::Explicit) {
    exprs = {fr.originExpr[0], fr.originExpr[1], fr.originExpr[2]};
    out.origin = fr.Origin();
  } else if (fr.kind == FrameKind::Through && fr.throughOrigin.frameId == 0) {
    exprs = fr.throughOrigin.expr;
    out.origin = fr.throughOrigin.at;
  } else {
    return out;
  }

  static constexpr const char* kAxisLabel[3] = {"X", "Y", "Z"};
  bool anyUnlocked = false;
  bool anyExpr = false;
  for (int i = 0; i < 3; i++) {
    FrameAxisBinding& ax = out.axes[static_cast<size_t>(i)];
    const std::string trimmed = TrimAscii(exprs[static_cast<size_t>(i)]);
    if (!trimmed.empty())
      anyExpr = true;
    ax.value = out.origin[i];
    if (trimmed.empty()) {
      ax.lockReason = std::string(kAxisLabel[i]) +
                      " locked: constant literal (not bound to a variable)";
      continue;
    }
    if (ExpressionEngine::Default().IsValidParameterName(trimmed)) {
      const Parameter* local = doc.FindParameter(trimmed);
      const Parameter* project =
          local ? nullptr : FindProjectParameter(state, trimmed);
      const Parameter* var = local ? local : project;
      const std::string label = std::string(kAxisLabel[i]) + " locked: ";
      if (var == nullptr) {
        ax.lockReason = label + "variable '" + trimmed + "' is undefined";
        continue;
      }
      if (configuration != nullptr) {
        const auto& ov = configuration->parameterOverrides;
        if (std::any_of(ov.begin(), ov.end(),
                        [&](const auto& o) { return o.first == trimmed; })) {
          ax.lockReason = label + "configuration '" + configuration->name +
                          "' overrides '" + trimmed +
                          "' (edit it there, or show the base)";
          continue;
        }
      }
      if (!IsPlainNumber(var->expression)) {
        ax.lockReason = label + "variable '" + trimmed + "' is '" +
                        var->expression +
                        "', not a number (a drag would replace it)";
        continue;
      }
      ax.unlocked = true;
      ax.varName = trimmed;
      ax.isProject = local == nullptr;
      anyUnlocked = true;
      continue;
    }
    if (IsConstantExpression(trimmed)) {
      ax.lockReason = std::string(kAxisLabel[i]) +
                      " locked: constant literal '" + trimmed +
                      "' (not a variable)";
    } else {
      ax.lockReason = std::string(kAxisLabel[i]) + " locked: expression '" +
                      trimmed + "' is not a bare variable name";
    }
  }
  out.eligible = doc.IsReference() || anyUnlocked || anyExpr;
  return out;
}

bool CommitFrameVarUpdates(
    AppState& state, uint64_t partId,
    const std::vector<std::pair<std::string, std::string>>& edits) {
  if (edits.empty())
    return false;
  // the live part: edits write the authored document, not a configured copy
  Document* partDoc =
      partId == 0 ? state.document.get() : PartDocById(state, partId);
  if (partDoc == nullptr)
    return false;
  uint64_t slotId = partId;
  if (slotId == 0 && state.activePart >= 0 &&
      static_cast<size_t>(state.activePart) < state.parts.size())
    slotId = state.parts[static_cast<size_t>(state.activePart)].id;

  std::vector<ProjectVarUpdate> projectEdits;
  std::vector<std::pair<std::string, std::string>> localEdits;
  for (const auto& [name, expr] : edits) {
    if (!ExpressionEngine::Default().IsValidParameterName(name))
      return false;
    if (partDoc->FindParameter(name) != nullptr)
      localEdits.push_back({name, expr});
    else if (FindProjectParameter(state, name) != nullptr)
      projectEdits.push_back({name, expr, std::nullopt});
    else
      return false; // a drag never makes a variable
  }
  // What undo puts back: the part-local variables this edit writes, and
  // nothing else of the part's table (a later edit to another stays).
  ProjectVarSnapshot::PartParamState localBefore{slotId, {}};
  for (const auto& [name, expr] : localEdits)
    localBefore.params.push_back(*partDoc->FindParameter(name));

  if (!projectEdits.empty() && localEdits.empty())
    return SetProjectVariables(state, projectEdits);

  const auto solveFollowers = [&]() {
    if (slotId == 0)
      return;
    std::set<uint64_t> changed{slotId};
    for (const LinkUpdate& u :
         RefreshLinks(state, /*notice=*/true, /*follow=*/false))
      changed.insert(u.partId);
    SolveAssembliesPlacing(state, std::move(changed), false);
  };

  if (!projectEdits.empty()) {
    PushProjectVarUndo(state, state.projectParameters, {}, {});
    if (slotId != 0 && !localBefore.params.empty())
      state.projectVarHistory.undo.back().partParams.push_back(localBefore);
    for (const ProjectVarUpdate& u : projectEdits) {
      const auto it = std::find_if(
          state.projectParameters.begin(), state.projectParameters.end(),
          [&](const Parameter& p) { return p.name == u.name; });
      if (it != state.projectParameters.end())
        it->expression = u.expression;
      else
        state.projectParameters.push_back({u.name, u.expression, "", 0.0, {}});
    }
    {
      Document::BulkEdit bulk(*partDoc);
      for (const auto& [name, expr] : localEdits) {
        const Parameter* cur = partDoc->FindParameter(name);
        partDoc->SetParameter(name, expr, cur ? cur->comment : std::string{});
      }
    }
    SyncProjectScope(state);
    SettleUndoSketches(state);
    return true;
  }

  if (state.document.get() == partDoc && state.commands) {
    const size_t depth = state.commands->UndoDepth();
    for (const auto& [name, expr] : localEdits) {
      const Parameter* cur = partDoc->FindParameter(name);
      state.commands->Execute(
          std::make_unique<SetVariableCommand>(
              name, expr, cur ? cur->comment : std::string{}),
          *partDoc);
    }
    state.commands->CoalesceSince(depth, "Move frame");
    solveFollowers();
    return true;
  }

  PushProjectVarUndo(state, state.projectParameters, {}, {});
  if (slotId != 0)
    state.projectVarHistory.undo.back().partParams.push_back(localBefore);
  {
    Document::BulkEdit bulk(*partDoc);
    for (const auto& [name, expr] : localEdits) {
      const Parameter* cur = partDoc->FindParameter(name);
      partDoc->SetParameter(name, expr, cur ? cur->comment : std::string{});
    }
  }
  SettleUndoSketches(state);
  solveFollowers();
  return true;
}

bool ApplyVariableEdits(AppState& state,
                        const std::vector<BatchVariableEdit>& edits) {
  if (edits.empty())
    return false;
  std::vector<ProjectVarUpdate> projectEdits;
  std::vector<BatchVariableEdit> localEdits;
  for (const BatchVariableEdit& e : edits) {
    if (!ExpressionEngine::Default().IsValidParameterName(e.name))
      return false;
    if (e.part == 0) {
      // Sets what is there; a variable gone since is not made again.
      if (std::none_of(state.projectParameters.begin(),
                       state.projectParameters.end(),
                       [&](const Parameter& p) { return p.name == e.name; }))
        return false;
      projectEdits.push_back({e.name, e.expression, std::nullopt});
    } else {
      const Document* pd = PartDocById(state, e.part);
      if (pd == nullptr || pd->FindParameter(e.name) == nullptr)
        return false;
      localEdits.push_back(e);
    }
  }
  if (localEdits.empty())
    return ApplyProjectVarUpdates(state, projectEdits);

  PushProjectVarUndo(state, state.projectParameters, {}, {});
  // Each part's variables this edit writes, as they stand: what undo puts
  // back, and nothing else of the part's table.
  std::set<uint64_t> localSlots;
  std::map<uint64_t, ProjectVarSnapshot::PartParamState> localBefore;
  for (const BatchVariableEdit& e : localEdits) {
    localSlots.insert(e.part);
    auto& pp = localBefore[e.part];
    pp.partId = e.part;
    if (const Parameter* cur =
            PartDocById(state, e.part)->FindParameter(e.name))
      pp.params.push_back(*cur);
  }
  for (auto& [part, pp] : localBefore)
    state.projectVarHistory.undo.back().partParams.push_back(std::move(pp));

  for (const ProjectVarUpdate& u : projectEdits) {
    const auto it = std::find_if(
        state.projectParameters.begin(), state.projectParameters.end(),
        [&](const Parameter& p) { return p.name == u.name; });
    if (it != state.projectParameters.end())
      it->expression = u.expression;
  }

  {
    std::vector<std::unique_ptr<Document::BulkEdit>> guards;
    for (const uint64_t sid : localSlots)
      guards.push_back(
          std::make_unique<Document::BulkEdit>(*PartDocById(state, sid)));
    for (const BatchVariableEdit& e : localEdits) {
      Document* partDoc = PartDocById(state, e.part);
      const Parameter* cur = partDoc->FindParameter(e.name);
      partDoc->SetParameter(e.name, e.expression, cur ? cur->comment : "");
    }
  }

  if (!projectEdits.empty())
    SyncProjectScope(state);
  SettleUndoSketches(state);

  std::set<uint64_t> changed = std::move(localSlots);
  for (const LinkUpdate& u :
       RefreshLinks(state, /*notice=*/true, /*follow=*/false))
    changed.insert(u.partId);
  SolveAssembliesPlacing(state, std::move(changed), /*exprs=*/false);
  return true;
}

bool ParseCoordVarName(std::string_view name, std::string_view& prefixOut,
                       int& axisOut) {
  if (name.size() <= 2)
    return false;
  const std::string_view tail = name.substr(name.size() - 2);
  if (tail == "_x")
    axisOut = 0;
  else if (tail == "_y")
    axisOut = 1;
  else if (tail == "_z")
    axisOut = 2;
  else
    return false;
  prefixOut = name.substr(0, name.size() - 2);
  return true;
}

} // namespace ui
