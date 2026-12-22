// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/AssemblyActions.h"
#include "cad/MeshShape.h"
#include "core/features/ImportFeature.h"
#include "ui/BodyAppearance.h"
#include "ui/DerivedActions.h" // AuditPartRead
#include "ui/DisplayPose.h"
#include "ui/MotionActions.h"
#include "ui/RouteActions.h"
#include "ui/RouteTool.h"
#include "ui/SpringActions.h"

#include "core/cam/CamToolpath.h" // StockBounds (the placement snap)
#include "imgui.h" // KeyCtrl: the placement drag snaps unless Ctrl says free
#include "ui/CamPanel.h" // ActiveCamSetup, RefreshCamToolpaths (the placement gizmo)
#include "ui/CamTool.h"  // RunCamVerification
#include "ui/DocumentSlots.h"
#include "ui/DrawingActions.h" // ConfiguredPartDocument
#include "ui/JobActions.h"     // JobPlacedBodies
#include "ui/ProjectActions.h"
#include "ui/SelectionPipeline.h"
#include "ui/ViewActions.h"

#include "ui/FeatureEditor.h" // PickSlot, kMateSessionSlot (U7c mate slots)

#include "cad/CADKernel.h" // CADKernel::ImportedModel (import)
#include "cad/CADMaterials.h"
#include "cad/CADMeshConverter.h"
#include "cad/FaceSelector.h"
#include "common/Logger.h"
#include "core/AssemblySolve.h"
#include "core/Command.h"
#include "core/Feature.h"
#include "core/MassProps.h"
#include "core/Measure.h"
#include "core/drawing/DrawingCallout.h"
#include "core/drawing/DrawingDimension.h"
#include "core/drawing/DrawingExport.h"
#include "core/drawing/DrawingProjection.h"
#include "core/drawing/DrawingRender.h"
#include "core/features/BooleanFeature.h"
#include "core/features/DatumAxisFeature.h"
#include "core/features/DatumPlaneFeature.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/FastenerFeature.h"
#include "core/features/FilletFeature.h"
#include "core/features/HoleFeature.h"
#include "core/io/Autosaver.h"
#include "core/io/GitVault.h"
#include "core/io/ImportAssembly.h"
#include "core/io/Serialization.h"
#include "core/parts/AxisStack.h"
#include "core/parts/FastenerProfile.h"
#include "core/parts/FastenerTable.h"
#include "render/Camera.h"
#include "render/FieldRenderer.h"
#include "render/IBLTextures.h"
#include "render/MeshRenderer.h"
#include "render/OutlineRenderer.h"
#include "render/RayTracingRenderer.h"
#include "render/SketchRenderer.h"
#include "render/VulkanCommon.h"
#include "ui/DragMath.h"

#include "core/features/PatternFeature.h"
#include "core/features/RevolveFeature.h"
#include "core/features/SketchFeature.h"
#include "core/sketch/SketchProfile.h"
#include "ui/PreviewFeature.h"
#include "ui/SketchInteraction.h" // SketchUVToScreen
#include <nlohmann/json.hpp>

#include <glm/gtc/matrix_transform.hpp> // glm::translate
#include <glm/gtc/quaternion.hpp>       // glm::mat4_cast

#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include <algorithm>
#include <cfloat>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <set>
#include <unordered_map>
#include <unordered_set>

#include <OSD.hxx>              // per-thread signal handler (prewarm workers)
#include <Standard_Failure.hxx> // ...and what it converts faults into

#include <atomic>
#include <thread>

namespace ui {

namespace {
void PushSnapshot(std::vector<AssemblySnapshot>& steps, AssemblyDocument& doc) {
  steps.push_back(
      AssemblySnapshot(doc, steps.empty() ? nullptr : &steps.back()));
}
} // namespace

void SnapshotAssembly(AppState& state) {
  if (!state.assembly)
    return;
  // One log line per undo step: the session's activity journal
  // (docs/architecture.md#crashes-and-stalls).
  LOG_INFO("edit: assembly");
  PushSnapshot(state.assemblyHistory.undo, *state.assembly);
  state.assemblyHistory.undoStamps.push_back(NextActionStamp());
  state.assemblyHistory.redo.clear();
  state.assemblyHistory.redoStamps.clear();
}

void SetAssemblyUnits(AppState& state, const units::System& units) {
  if (!state.assembly || state.assembly->Units() == units)
    return;
  SnapshotAssembly(state);
  state.assembly->SetUnits(units);
}

void DropAssemblySnapshot(AppState& state) {
  if (state.assemblyHistory.undo.empty())
    return;
  state.assemblyHistory.undo.pop_back();
  state.assemblyHistory.undoStamps.pop_back();
}

namespace {
// The part slots `asmDoc`'s routes write.
std::set<uint64_t> RoutePartsOf(const AssemblyDocument& asmDoc) {
  std::set<uint64_t> out;
  for (const Route& r : asmDoc.GetRoutes())
    out.insert(r.partId);
  for (const Spring& sp : asmDoc.GetSprings()) // written by the sync too
    out.insert(sp.partId);
  return out;
}
} // namespace

namespace {
// A snapshot keeps the version and save stamp it was taken at, which later
// edits may have passed and a save may have recorded: restored as it is, an
// undo can land on the saved stamp and read clean. So a restore moves both
// past the current ones (RestoreJob's rule).
void RestoreAssembly(AppState& state, AssemblyDocument restored) {
  const uint64_t current = state.assembly->Version();
  const uint64_t currentStamp = state.assembly->SaveStamp();
  while (restored.Version() <= current || restored.SaveStamp() <= currentStamp)
    restored.BumpVersion();
  *state.assembly = std::move(restored);
  // A snapshot's bound values are those of its day: one a variable has
  // moved since is applied again, and only then does the restored pose
  // re-solve (docs/assemblies/README.md#numbers-that-are-expressions).
  // A route's part follows the restored routes: made again for one the
  // step brought back, deleted for one it took away, and rewritten where
  // its run differs (docs/assemblies/routing.md#undo).
  const uint64_t slot = state.parts[static_cast<size_t>(state.activePart)].id;
  RestoreRouteParts(state, *state.assembly, slot);
  RestoreSpringParts(state, *state.assembly, slot);
  if (assembly::EvaluateExprs(*state.assembly, state.projectSymbols)) {
    (void)SolveActiveAssemblyReport(state);
  } else {
    (void)SyncRoutes(state, *state.assembly, slot);
    (void)SyncSprings(state, *state.assembly, slot);
  }
}
} // namespace

namespace {
// The part edits made as part of assembly step `stamp`, undone (`undo`) or
// redone on each part's own stack -- each only while it is that stack's top,
// so one already taken back in the part's tab is not taken twice. After the
// step's own snapshot is taken and before the assembly is restored, so the
// restored pose solves against these parts.
void StepPartEdits(AppState& state, uint64_t stamp, bool undo) {
  const auto it = state.assemblyHistory.partSteps.find(stamp);
  if (it == state.assemblyHistory.partSteps.end())
    return;
  bool any = false;
  const auto& steps = it->second;
  for (size_t k = 0; k < steps.size(); k++) {
    const auto& [slotId, partStamp] =
        undo ? steps[steps.size() - 1 - k] : steps[k];
    for (size_t i = 0; i < state.parts.size(); i++) {
      PartSlot& slot = state.parts[i];
      if (slot.id != slotId)
        continue;
      // The open tab's document and stack live in AppState while it is open.
      const bool open = static_cast<int>(i) == state.activePart;
      Document* doc = open ? state.document.get() : slot.doc.get();
      CommandStack* cs = open ? state.commands.get() : slot.commands.get();
      if (doc == nullptr || cs == nullptr)
        continue;
      if (undo && cs->TopUndoStamp() == partStamp) {
        cs->Undo(*doc);
      } else if (!undo && cs->TopRedoStamp() == partStamp) {
        cs->Redo(*doc);
      } else {
        continue;
      }
      doc->Regenerate();
      any = true;
    }
  }
  if (any)
    RefreshLinks(state, /*notice=*/false, /*follow=*/true);
}
} // namespace

bool UndoAssembly(AppState& state) {
  if (!state.assembly || state.assemblyHistory.undo.empty())
    return false;
  LOG_INFO("undo: assembly");
  PushSnapshot(state.assemblyHistory.redo, *state.assembly);
  StepPartEdits(state, state.assemblyHistory.undoStamps.back(), true);
  state.assemblyHistory.redoStamps.push_back(
      state.assemblyHistory.undoStamps.back());
  state.assemblyHistory.undoStamps.pop_back();
  RestoreAssembly(state, state.assemblyHistory.undo.back().Restore());
  state.assemblyHistory.undo.pop_back();
  state.gpu.syncedDocumentVersion =
      UINT64_MAX; // restored state may share a version
  return true;
}

bool RedoAssembly(AppState& state) {
  if (!state.assembly || state.assemblyHistory.redo.empty())
    return false;
  LOG_INFO("redo: assembly");
  PushSnapshot(state.assemblyHistory.undo, *state.assembly);
  StepPartEdits(state, state.assemblyHistory.redoStamps.back(), false);
  state.assemblyHistory.undoStamps.push_back(
      state.assemblyHistory.redoStamps.back());
  state.assemblyHistory.redoStamps.pop_back();
  RestoreAssembly(state, state.assemblyHistory.redo.back().Restore());
  state.assemblyHistory.redo.pop_back();
  state.gpu.syncedDocumentVersion = UINT64_MAX;
  return true;
}

bool IsOccurrenceSelected(const AppState& state, uint64_t occId) {
  return state.selection.Has({SelectionItem::Kind::Occurrence, occId, {}});
}

int DeleteSelectedOccurrences(AppState& state, bool takeSnapshot) {
  // One snapshot and one solve for the whole batch: undoing a five-part
  // deletion should be one Ctrl+Z, not five, and re-solving between removals
  // would run the mate solver against half-deleted state.
  if (state.assembly == nullptr)
    return 0;
  const std::vector<uint64_t> doomed = SelectedOccurrenceIds(state);
  if (doomed.empty())
    return 0;
  if (takeSnapshot)
    SnapshotAssembly(state);
  int removed = 0;
  for (const uint64_t id : doomed) {
    // Whatever rides on it goes with it. A screw whose plate is gone is not a
    // screw, and leaving it behind reintroduces exactly the floating hardware
    // attaching it was for (docs/parts/README.md).
    std::vector<uint64_t> riders;
    for (const Occurrence& o : state.assembly->GetOccurrences())
      if (o.attachedTo == id)
        riders.push_back(o.id);
    for (const uint64_t rider : riders)
      if (state.assembly->RemoveOccurrence(rider))
        removed++;
    if (state.assembly->RemoveOccurrence(id))
      removed++;
  }
  SelectOccurrence(state, 0);
  if (removed > 0)
    SolveActiveAssembly(state); // a mate referencing one now dangles/frees
  return removed;
}

int SetOccurrencesVisible(AppState& state, const std::vector<uint64_t>& ids,
                          bool visible) {
  if (state.assembly == nullptr || ids.empty())
    return 0;
  // Snapshot ONCE, and only if something will actually change: a Show over an
  // already-visible selection should not leave an undo step that does nothing
  // when you press Ctrl+Z.
  int changed = 0;
  for (const uint64_t id : ids) {
    const Occurrence* o = state.assembly->FindById(id);
    if (o != nullptr && o->visible != visible)
      changed++;
  }
  if (changed == 0)
    return 0;
  SnapshotAssembly(state);
  for (const uint64_t id : ids) {
    Occurrence* o = state.assembly->FindById(id);
    if (o != nullptr)
      o->visible = visible;
  }
  // The version is what the renderer resyncs against; no solve, because
  // visibility is not an input to one.
  state.assembly->BumpVersion();
  return changed;
}

bool SelectionWouldHide(const AppState& state) {
  if (state.assembly == nullptr)
    return false;
  for (const uint64_t id : SelectedOccurrenceIds(state)) {
    const Occurrence* o = state.assembly->FindById(id);
    if (o != nullptr && o->visible)
      return true;
  }
  return false;
}

int ToggleSelectedOccurrencesVisible(AppState& state) {
  const std::vector<uint64_t> ids = SelectedOccurrenceIds(state);
  return SetOccurrencesVisible(state, ids, !SelectionWouldHide(state));
}

int ShowAllOccurrences(AppState& state) {
  if (state.assembly == nullptr)
    return 0;
  std::vector<uint64_t> hidden;
  for (const Occurrence& o : state.assembly->GetOccurrences())
    if (!o.visible)
      hidden.push_back(o.id);
  return SetOccurrencesVisible(state, hidden, true);
}

void SelectOccurrence(AppState& state, uint64_t occId) {
  // Occurrence items replace only their own kind (a selected mate stays, as
  // with the old separate fields). Highlights are applied by the per-frame
  // Selection projection (SyncSelectionHighlights), not here.
  auto& items = state.selection.items;
  items.erase(std::remove_if(items.begin(), items.end(),
                             [](const SelectionItem& it) {
                               return it.kind ==
                                      SelectionItem::Kind::Occurrence;
                             }),
              items.end());
  if (occId != 0)
    items.push_back({SelectionItem::Kind::Occurrence, occId, {}});
}

bool EnterInContextEdit(AppState& state, uint64_t occurrenceId) {
  if (!state.assembly)
    return false;
  const Occurrence* occ = state.assembly->FindById(occurrenceId);
  if (!occ)
    return false;
  // The part tab draws the part as modelled; around the opposite hand its
  // context would be the mirror image of the assembly. Edit it through an
  // occurrence of it as modelled: the mirrored one follows.
  if (occ->mirror)
    return false;
  std::optional<size_t> partIndex;
  for (size_t i = 0; i < state.parts.size(); i++)
    if (state.parts[i].kind == DocKind::Part &&
        state.parts[i].id == occ->partId)
      partIndex = i;
  if (!partIndex)
    return false; // dangling part reference
  const uint64_t asmSlotId = state.parts[state.activePart].id;
  SetActivePart(state, *partIndex); // clears inContext; re-arm after
  state.inContext = {asmSlotId, occurrenceId};
  return true;
}

assembly::SolveReport SolveActiveAssemblyReport(AppState& state,
                                                const assembly::Driven& driven,
                                                bool diagnose) {
  if (!state.assembly)
    return {};
  const assembly::PartResolver resolve = PartResolverFor(state);
  // What the solve may move, before it: a solve that moves nothing (the
  // one a tab switch or an open runs) must not leave the project unsaved.
  // Taken BEFORE the riders are bound below: binding re-derives a rider's
  // pose from its parent a few ULP off the saved bits, and the solve then
  // puts it back on them (PoseToWrite) -- compared after the bind, that
  // return read as a move, and the first look at an assembly with an
  // unseated washer marked the project unsaved and autosaved a copy of it
  // identical to the saved one
  // (docs/versioning/README.md#autosave-and-recovery).
  std::vector<std::pair<glm::dvec3, glm::dquat>> placedBefore;
  for (const Occurrence& o : state.assembly->GetOccurrences())
    placedBefore.emplace_back(o.position, o.orientation);
  const uint64_t stampBefore = state.assembly->SaveStamp();
  // A rider from before v157 rides its part's frame: seat it in the hole
  // under it once, so it follows from here on
  // (docs/parts/README.md#attached-and-mated). A no-op once looked at.
  assembly::BindRidersToHoles(*state.assembly, resolve,
                              AssemblyResolverFor(state));
  const assembly::SolveReport rep = assembly::Solve(
      *state.assembly, resolve, AssemblyResolverFor(state), driven, diagnose);
  bool moved = state.assembly->SaveStamp() != stampBefore ||
               state.assembly->GetOccurrences().size() != placedBefore.size();
  for (size_t i = 0; !moved && i < placedBefore.size(); i++) {
    const Occurrence& o = state.assembly->GetOccurrences()[i];
    moved = o.position != placedBefore[i].first ||
            o.orientation != placedBefore[i].second;
  }
  // Solved transforms changed → renderer resync; unchanged, the renderers
  // still resync (a part below may have rebuilt), the saved state did not.
  if (moved)
    state.assembly->BumpVersion();
  else
    state.assembly->BumpRenderVersion();
  // Routes after the mates, so they follow them
  // (docs/assemblies/routing.md#where-the-solve-runs). No routes: one test.
  // While the gizmo drags a mate, the routes are re-solved live as lines
  // (UpdateLiveRoutes) and swept once at release: a drag never sweeps.
  // The openings follow them (docs/assemblies/routing.md#openings), and an
  // assembly with neither pays a test.
  if (!RoutesHeldForDrag(state) && !RouteSyncIsHeld())
    (void)SyncRoutes(state, *state.assembly,
                     state.parts[static_cast<size_t>(state.activePart)].id);
  // Springs follow their ends (docs/assemblies/README.md#springs): one
  // test for an assembly with none.
  (void)SyncSprings(state, *state.assembly,
                    state.parts[static_cast<size_t>(state.activePart)].id);
  // Stamp the referenced parts' versions (A4): AssemblyPartsStale compares
  // against these, so a later part edit re-solves on tab activation. Stamped
  // at solve (not render sync) so propagation also works headless.
  //
  // A5: TRANSITIVELY. Resolving through PartDocById alone returns null for an
  // assembly reference, so a sub-assembly never read as stale and the top tab
  // kept rendering yesterday's geometry after an edit inside it — a
  // correct-looking wrong answer. SubtreeVersions stamps every part below,
  // plus each nested assembly's own version (moving an occurrence inside a
  // sub changes no part at all, and must still restale the top).
  state.solvedPartVersions.clear();
  const std::set<uint64_t> routeParts = RoutePartsOf(*state.assembly);
  for (const auto& [slotId, version] : assembly::SubtreeVersions(
           *state.assembly, PartResolverFor(state), AssemblyResolverFor(state)))
    if (!routeParts.contains(slotId))
      state.solvedPartVersions[slotId] = version;
  return rep;
}

int SolveActiveAssembly(AppState& state) {
  return SolveActiveAssemblyReport(state).erroredMates;
}

int SolveActiveAssemblyDriven(AppState& state, uint64_t mateId, MateDof dof,
                              bool diagnose,
                              const std::vector<uint64_t>& path) {
  return SolveActiveAssemblyReport(state, {mateId, dof, path}, diagnose)
      .erroredMates;
}

namespace {
bool StaleAgainst(AppState& state, const AssemblyDocument& asmDoc,
                  const std::unordered_map<uint64_t, uint64_t>& solved) {
  // A route part is the routes' output, rewritten by the solve itself: its
  // version never asks for another solve
  // (docs/assemblies/routing.md#the-route-part).
  const std::set<uint64_t> routeParts = RoutePartsOf(asmDoc);
  for (const auto& [slotId, version] : assembly::SubtreeVersions(
           asmDoc, PartResolverFor(state), AssemblyResolverFor(state))) {
    if (routeParts.contains(slotId))
      continue;
    const auto it = solved.find(slotId);
    if (it == solved.end() || it->second != version)
      return true; // never stamped, or something below regenerated since
  }
  return false;
}
} // namespace

bool AssemblyPartsStale(AppState& state) {
  return state.assembly &&
         StaleAgainst(state, *state.assembly, state.solvedPartVersions);
}

bool SlotAssemblyStale(AppState& state, size_t i) {
  const AssemblyDocument* a = SlotAssembly(state, i);
  if (a == nullptr)
    return false;
  return StaleAgainst(state, *a,
                      a == state.assembly.get()
                          ? state.solvedPartVersions
                          : state.parts[i].solvedPartVersions);
}

namespace {
// A body's export appearance: the colour the viewport resolves
// (ui/BodyAppearance.h, so an appearance override and an imported colour
// survive), with the material's PBR when one applies and a neutral plastic
// when not.
void FillItemAppearance(const Body& body, size_t& palette,
                        MeshExport::Item& item) {
  const BodyLook look = ResolveBodyLook(body, palette);
  item.baseColor = look.Color();
  item.metallic = look.hasMaterial ? look.mat.metallic : 0.0f;
  item.roughness = look.hasMaterial ? look.mat.roughness : 0.5f;
  // Faces with looks of their own (v164), over the body's.
  for (const auto& [index, fa] : body.faceAppearances) {
    const BodyLook face = ResolveFaceLook(look, fa.look);
    item.faces.push_back(
        {index, face.Color(), face.mat.metallic, face.mat.roughness});
  }
}
} // namespace

std::vector<MeshExport::Item> BuildVisualExportItems(AppState& state) {
  std::vector<MeshExport::Item> items;
  if (state.assembly) {
    // One item per (occurrence × body) at the occurrence's SOLVED placement
    // (never exploded — an export is the real assembly). Occurrences of one
    // part reuse the part's shapes, so the shared TShapes let the writers
    // instance the geometry rather than copy it.
    for (const assembly::FlatInstance& inst : FlattenActiveAssembly(state)) {
      if (!inst.visible)
        continue;
      // Seeded from the PART, as the assembly renderer seeds it: every
      // occurrence of a part is the colour it is on screen.
      size_t palette = static_cast<size_t>(inst.partId);
      const auto& bodies = inst.part->GetBodies();
      for (size_t bi = 0; bi < bodies.size(); bi++) {
        if ((!bodies[bi].shape.IsValid() && !bodies[bi].IsMesh()) ||
            bodies[bi].reference)
          continue; // a derived ghost is another part's geometry
        MeshExport::Item item;
        // A mesh body as its own triangles, which the writers take whole
        // (docs/interchange/README.md#mesh-bodies).
        item.shape = bodies[bi].IsMesh()
                         ? cad::TriangulationShape(*bodies[bi].mesh)
                         : bodies[bi].shape;
        // The tree path names the item ("Gangway/Board 03"), which is what a
        // glTF consumer needs to tell two identical boards apart.
        const std::string label =
            inst.path.empty() ? ("occ" + std::to_string(inst.rootOccurrenceId))
                              : inst.path;
        item.name = bodies.size() > 1 ? label + "-" + bodies[bi].name : label;
        item.occurrence = std::to_string(inst.rootOccurrenceId);
        for (uint64_t id : inst.innerIds)
          item.occurrence += "/" + std::to_string(id);
        item.transform = inst.world; // solved, not exploded
        FillItemAppearance(bodies[bi], palette, item);
        items.push_back(std::move(item));
      }
    }
  } else if (state.document) {
    size_t palette = 0; // the part tab's count, over every body it lists
    for (const Body& body : state.document->GetBodies()) {
      MeshExport::Item item;
      FillItemAppearance(body, palette, item);
      if ((!body.shape.IsValid() && !body.IsMesh()) || body.reference)
        continue; // a derived ghost is another part's geometry
      item.shape =
          body.IsMesh() ? cad::TriangulationShape(*body.mesh) : body.shape;
      item.name = body.name;
      items.push_back(std::move(item));
    }
  }
  return items;
}

bool ImportStepAsAssembly(AppState& state, const std::string& stepPath,
                          std::string* error, interchange::UpAxis up,
                          double turnDeg, interchange::UpDecision* decided,
                          std::string* warning) {
  CADKernel::ImportedModel model;
  if (!interchange::LoadStructured(stepPath, model)) {
    if (error)
      *error = "could not read '" + stepPath + "' as STEP or IGES";
    LOG_WARN("Assembly import: could not read '{}' as STEP or IGES", stepPath);
    return false;
  }
  return ImportStepAsAssembly(state, model, stepPath, error, up, turnDeg,
                              decided, warning);
}

bool ImportStepAsAssembly(AppState& state,
                          const CADKernel::ImportedModel& model,
                          const std::string& stepPath, std::string* error,
                          interchange::UpAxis up, double turnDeg,
                          interchange::UpDecision* decided,
                          std::string* warning) {
  const auto fail = [&](const std::string& msg) {
    if (error)
      *error = msg;
    LOG_WARN("Assembly import: {}", msg);
    return false;
  };
  // Part geometry extracts as .brep sidecars. A saved project keeps them in
  // its own folder (self-contained, versionable); before the first save they
  // stage under the app state dir and the next SaveProject adopts them into
  // the project (AdoptStagedImports).
  const std::string asmName = std::filesystem::path(stepPath).stem().string();
  const std::filesystem::path importRoot =
      state.projectPath.empty()
          ? std::filesystem::path(Autosaver::StateDir()) / "import-staging"
          : std::filesystem::path(state.projectPath) / "imported";
  // A unique subfolder per import: different files can share product names,
  // and re-importing a changed file must not overwrite .breps that earlier
  // features still read.
  std::filesystem::path destDir = importRoot / asmName;
  for (int n = 2; std::filesystem::exists(destDir); n++)
    destDir = importRoot / (asmName + "-" + std::to_string(n));
  const interchange::AssemblyImportPlan plan =
      interchange::BuildAssemblyImportPlan(model, stepPath, destDir.string(),
                                           nullptr, up, turnDeg);
  if (!plan.error.empty())
    return fail(plan.error);
  if (decided != nullptr)
    *decided = plan.up;
  if (warning != nullptr)
    *warning = plan.warning;

  // Materialize: one part tab per product, then the assembly. Split into the
  // two steps below so the BACKGROUND import (ui/ImportJob.cpp) can run them a
  // slice per frame and keep its progress modal alive — same code, same order,
  // just spread over frames.
  std::vector<uint64_t> partIds;
  for (const interchange::PlannedPart& p : plan.parts)
    partIds.push_back(MaterializeImportedPart(state, p, asmName));
  MaterializeImportedAssembly(state, plan, asmName, partIds);

  LOG_INFO("Imported '{}' as assembly: {} parts, {} occurrences", stepPath,
           plan.parts.size(), plan.occurrences.size());
  return true;
}

uint64_t MaterializeImportedPart(AppState& state,
                                 const interchange::PlannedPart& p,
                                 const std::string& asmName) {
  // An ImportFeature on the extracted sidecar. Deliberately not undoable — it
  // creates a document, like File > Open. The parts land in a tab-bar folder
  // named after the assembly so a 100-part import is one flyout, not 100 tabs.
  AddPart(state, p.name);
  PartSlot& slot = state.parts[static_cast<size_t>(state.activePart)];
  slot.folder = asmName;
  CreateFolder(state, asmName); // register (idempotent) so saves know it
  // One Import a body: each names its body and carries its colour, and
  // several share the part's centred frame (keepOrigin), so they stay where
  // the file has them.
  for (const interchange::PlannedBody& b : p.bodies) {
    auto feature = std::make_unique<ImportFeature>(b.name, b.brepPath);
    feature->hasColor = b.hasColor;
    feature->color = b.color;
    feature->upAxis = p.upAxis; // explicit: a .brep has no header to read
    feature->turnDeg = p.turnDeg;
    feature->keepOrigin = p.keepOrigin;
    state.document->AddFeature(std::move(feature));
  }
  return slot.id;
}

void MaterializeImportedAssembly(AppState& state,
                                 const interchange::AssemblyImportPlan& plan,
                                 const std::string& asmName,
                                 const std::vector<uint64_t>& partIds) {
  AddAssembly(state, asmName);
  bool first = true;
  for (const interchange::PlannedOccurrence& o : plan.occurrences) {
    if (o.part >= partIds.size())
      continue; // a part that failed to materialize takes its occurrences
    Occurrence occ;
    occ.partId = partIds[o.part];
    occ.name = o.name;
    occ.position = o.position;
    occ.orientation = o.orientation;
    occ.mirror = o.mirror; // the other hand
                           // (docs/assemblies/README.md#mirrored-occurrences)
    occ.fixed = first;     // the first occurrence anchors, as insert-part does
    first = false;
    state.assembly->AddOccurrence(occ);
  }
  state.assembly->BumpVersion();
  FitCameraToDocument(state);
}

// ---------------------------------------------------------------------------
// Occurrence placement and part lookup, from AppActions.cpp
// (docs/architecture.md#the-ui-actions-layer). They were in
// the monolith because the lifecycle and drawing code needed them too;
// AppActionsInternal.h keeps declaring the two that still cross a file, and
// they are defined here now, with the assembly they describe.

// An occurrence's placement as a model matrix (translate ∘ rotate).
glm::dmat4 OccurrenceMatrix(const Occurrence& o) { return o.Rigid(); }

// Exploded-view display (A4): the occurrence's factor-scaled world offset in
// the active exploded view (zero when none / no step). PURE VIEW STATE —
// composed into rendered/picked transforms only, never into the document.
glm::dvec3 ExplodeOffset(const AppState& state, uint64_t occId) {
  if (!state.activeExplodedView || !state.assembly)
    return glm::dvec3(0.0);
  const ExplodedView* v =
      state.assembly->FindExplodedViewById(state.activeExplodedView);
  if (!v)
    return glm::dvec3(0.0);
  for (const ExplodeStep& s : v->steps)
    if (s.path.empty() && s.occurrenceId == occId)
      return s.offset * double(state.explodeFactor);
  return glm::dvec3(0.0);
}

glm::dvec3 ExplodeInnerOffset(const AppState& state, uint64_t occId,
                              const std::vector<uint64_t>& innerPath) {
  if (innerPath.empty() || !state.activeExplodedView || !state.assembly)
    return glm::dvec3(0.0);
  // Only a FLEXIBLE unit's parts explode one by one; a rigid one is a block.
  const Occurrence* unit = state.assembly->FindById(occId);
  if (unit == nullptr || !unit->flexible)
    return glm::dvec3(0.0);
  const ExplodedView* v =
      state.assembly->FindExplodedViewById(state.activeExplodedView);
  if (!v)
    return glm::dvec3(0.0);
  for (const ExplodeStep& s : v->steps)
    if (s.path.size() == 1 && s.path.front() == occId &&
        s.occurrenceId == innerPath.front())
      return s.offset * double(state.explodeFactor);
  return glm::dvec3(0.0);
}

// What an occurrence renders (and picks) at: the solved placement, displaced
// by the active exploded view.
glm::dmat4 DisplayMatrix(const AppState& state, const Occurrence& o) {
  // Motion playback (docs/ui/panels.md#assembly-tab-the-model-panel): the pose
  // a run recorded stands in for the solved placement, for display only.
  glm::dmat4 played;
  // A spring stretches between its ends' played positions.
  if (SpringPlaybackWorld(state, o, played))
    return glm::translate(glm::dmat4(1.0), ExplodeOffset(state, o.id)) * played;
  if (MotionPlaybackWorld(state, o.id, played) ||
      DisplayPoseTop(state, o.id, played))
    return glm::translate(glm::dmat4(1.0), ExplodeOffset(state, o.id)) * played;
  return glm::translate(glm::dmat4(1.0), ExplodeOffset(state, o.id)) *
         OccurrenceMatrix(o);
}

glm::dmat4 DisplayMatrixOf(const AppState& state, const Occurrence& o) {
  return DisplayMatrix(state, o);
}

// The part document an occurrence references, by stable id (active or stashed).
Document* PartDocById(AppState& state, uint64_t partId) {
  for (size_t i = 0; i < state.parts.size(); i++)
    if (state.parts[i].kind == DocKind::Part && state.parts[i].id == partId) {
      Document* doc = SlotDoc(state, i);
      // Handed to another document to read: it must have passed a gate
      // (docs/modeling/derived.md#nothing-may-miss-a-gate). Checked only
      // while the audit is on (the GUI suite, the smokes).
      if (doc != nullptr)
        AuditPartRead(state, *doc);
      return doc;
    }
  return nullptr;
}

// The ASSEMBLY document an occurrence references (A5), by the same stable slot
// id — an occurrence's `partId` resolves against parts or assemblies
// depending on its refKind. Null when the id is not an assembly slot.
AssemblyDocument* AssemblyDocById(AppState& state, uint64_t slotId) {
  for (size_t i = 0; i < state.parts.size(); i++)
    if (state.parts[i].kind == DocKind::Assembly && state.parts[i].id == slotId)
      return SlotAssembly(state, i);
  return nullptr;
}

// The two resolvers Flatten wants, bound to this AppState. Every walker that
// needs the leaf parts of the active assembly goes through here, so none of
// them has to know how slots are stored.
assembly::PartResolver PartResolverFor(AppState& state) {
  return [&state](uint64_t id, uint64_t configuration) -> const Document* {
    return configuration == 0
               ? PartDocById(state, id)
               : ConfiguredPartDocument(state, id, configuration);
  };
}
const Document* OccurrencePartDoc(AppState& state, const Occurrence& occ) {
  return assembly::PlacedPartOf(PartResolverFor(state), occ);
}

const Document* MeshPartDoc(AppState& state, const DocumentRenderMesh& mesh,
                            const Occurrence& occ) {
  // A leaf the assembly cuts is drawn from its cut copy, so its faces are
  // named there (docs/assemblies/README.md#assembly-cuts): the leaf drawn
  // with this key, found again.
  if (mesh.leafCutKey != 0)
    for (const assembly::FlatInstance& inst : FlattenActiveAssembly(state))
      if (inst.cutKey == mesh.leafCutKey &&
          inst.rootOccurrenceId == mesh.occurrenceId &&
          inst.innerIds == mesh.innerPath)
        return inst.part;
  return mesh.leafPartId != 0 ? [&]() -> const Document* {
    const Document* part =
        PartResolverFor(state)(mesh.leafPartId, mesh.leafConfiguration);
    return part != nullptr && mesh.leafMirrored ? &part->Mirrored() : part;
  }()
                              : OccurrencePartDoc(state, occ);
}

assembly::AssemblyResolver AssemblyResolverFor(AppState& state) {
  return [&state](uint64_t id) -> const AssemblyDocument* {
    return AssemblyDocById(state, id);
  };
}

double ConstantAsItStands(AppState& state, const Relation& r) {
  double k = 0.0;
  for (const RelationTerm& t : r.terms)
    k += t.coefficient * assembly::MateDofAt(*state.assembly, t.path, t.mate,
                                             t.dof, AssemblyResolverFor(state))
                             .value_or(0.0);
  return k;
}

// The leaf parts of the active assembly, placed. Empty (with the reason
// logged once) when the tree cannot be walked — a cycle, or nesting past the
// depth cap. Callers render/aggregate what they get; refusing to draw
// anything at all would hide the model AND the message.
std::vector<Body> OccurrenceSubtreeBodies(AppState& state,
                                          uint64_t rootOccurrenceId) {
  std::vector<Body> out;
  for (const assembly::FlatInstance& inst : FlattenActiveAssembly(state)) {
    if (!inst.visible || inst.rootOccurrenceId != rootOccurrenceId)
      continue;
    for (const Body& b : inst.part->GetBodies()) {
      if (b.reference)
        continue; // a derived ghost is not the occurrence's matter
      Body nb = b;
      nb = PlacedBody(b, inst.world);
      out.push_back(std::move(nb));
    }
  }
  return out;
}

const Occurrence* OccurrenceAtChain(AppState& state,
                                    const AssemblyDocument& top,
                                    const std::vector<uint64_t>& chain,
                                    std::string* why, bool* flexible) {
  return assembly::OccurrenceAtChain(top, chain, AssemblyResolverFor(state),
                                     why, flexible);
}

std::vector<Body> OccurrenceChainBodies(AppState& state,
                                        const std::vector<uint64_t>& chain) {
  if (!state.assembly)
    return {};
  if (chain.size() == 1)
    return OccurrenceSubtreeBodies(state, chain.front());
  return assembly::OccurrenceChainBodies(*state.assembly,
                                         PartResolverFor(state),
                                         AssemblyResolverFor(state), chain);
}

std::vector<Body> OccurrenceChainVolume(AppState& state,
                                        const std::vector<uint64_t>& chain) {
  std::vector<Body> out = OccurrenceChainBodies(state, chain);
  if (!out.empty() || !state.assembly)
    return out;
  return assembly::OccurrenceChainBodies(
      *state.assembly, PartResolverFor(state), AssemblyResolverFor(state),
      chain, /*referenceEnvelopes=*/true);
}

std::vector<assembly::FlatInstance> FlattenActiveAssembly(AppState& state) {
  if (!state.assembly)
    return {};
  auto flat = assembly::Flatten(*state.assembly, PartResolverFor(state),
                                AssemblyResolverFor(state));
  if (!flat) {
    LOG_ERROR("Assembly cannot be walked: {}", flat.error());
    return {};
  }
  return *flat;
}

} // namespace ui
