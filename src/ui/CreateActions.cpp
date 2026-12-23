// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/CreateActions.h"
#include "core/features/ImportFeature.h"
#include "ui/RendererSync.h"
#include "ui/SketchToolbar.h" // ClosedProfileSketch (a base flange takes one)

#include "core/Units.h"
#include "ui/AppActionsInternal.h" // SharedBody / PartRenderCacheStore
#include "ui/CamPanel.h"           // RefreshCamToolpaths (job undo)
#include "ui/CamTool.h"            // RunCamVerification (job undo)
#include "ui/JobActions.h"

#include "imgui.h" // IsAnyItemActive (the undo guard coalesces a drag)         // JobBodies / JobRenderVersion (a job tab)
#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>

#include "cad/CADMaterials.h"
#include "cad/CADMeshConverter.h"
#include "cad/FaceSelector.h"
#include "common/Logger.h"
#include "core/AssemblySolve.h"
#include "core/Command.h"
#include "core/DatumFrame.h"
#include "core/ElementHistory.h" // topo::ResolveEdgeOnBody (blend edge picks)
#include "core/Expression.h"
#include "core/Feature.h"
#include "core/MassProps.h"
#include "core/Measure.h"
#include "core/PrintAllowance.h"
#include "core/SweepCrossing.h" // PathSelfApproach (the Pipe's default size)
#include "core/drawing/DrawingDimension.h"
#include "core/drawing/DrawingExport.h"
#include "core/drawing/DrawingProjection.h"
#include "core/drawing/DrawingRender.h"
#include "core/features/BaseFlangeFeature.h"
#include "core/features/BooleanFeature.h"
#include "core/features/ConvexHullFeature.h"
#include "core/features/CornerReliefFeature.h"
#include "core/features/CradleFeature.h"
#include "core/features/CurveFeature.h"
#include "core/features/DatumAxisFeature.h"
#include "core/features/DatumPlaneFeature.h"
#include "core/features/EdgeFlangeFeature.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/FilletFeature.h"
#include "core/features/FlatPatternFeature.h"
#include "core/features/FoldFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/HemFeature.h"
#include "core/features/JogFeature.h"
#include "core/features/NormalCutFeature.h"
#include "core/features/RefoldFeature.h"
#include "core/features/SweptVolumeFeature.h"
#include "core/features/TemplateFeature.h"
#include "core/features/UnfoldFeature.h"
#include "core/fem/FemTopo.h"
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

#include "core/DirectEdit.h"
#include "core/ThreadStandards.h"
#include "core/features/CamProfileFeature.h"
#include "core/features/DeleteFaceFeature.h"
#include "core/features/DraftFeature.h"
#include "core/features/LoftFeature.h"
#include "core/features/MoveFaceFeature.h"
#include "core/features/OffsetFaceFeature.h"
#include "core/features/PatternFeature.h"
#include "core/features/PipeFeature.h"
#include "core/features/RefineFeature.h"
#include "core/features/ReplaceFaceFeature.h"
#include "core/features/RevolveFeature.h"
#include "core/features/RibFeature.h"
#include "core/features/ShellFeature.h"
#include "core/features/SketchFeature.h"
#include "core/features/SnapHookFeature.h"
#include "core/features/SplitFeature.h"
#include "core/features/SweepFeature.h"
#include "core/features/ThreadFeature.h"
#include "core/features/WormFeature.h"
#include "core/mesh/ReadRound.h"
#include "core/mesh/ReadThread.h"
#include "core/sketch/SketchCandidates.h"
#include "core/sketch/SketchProfile.h"
#include "ui/AssemblyActions.h"
#include "ui/CamPlayback.h"    // SyncCamPlayback (SyncRenderersToDocument)
#include "ui/DerivedActions.h" // TakeSweep
#include "ui/FastenerTool.h"   // SyncFastenerGhost (SyncRenderersToDocument)
#include "ui/FeatureEditor.h"  // PickSlot (thread face slot)
#include "ui/Placement.h"
#include "ui/PreviewFeature.h"
#include "ui/PrimitiveTool.h"
#include "ui/SceneOverlays.h"     // DatumHalfExtent
#include "ui/SelectionPipeline.h" // ResolveFaceItem (Hole select-first)
#include "ui/SimulationActions.h"
#include "ui/SketchInteraction.h" // SketchUVToScreen
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <TopoDS.hxx>
#include <nlohmann/json.hpp>

#include "thirdparty/stb_image.h" // stbi_info_from_memory (impl in IBL.cpp)

#include <glm/gtc/matrix_transform.hpp> // glm::translate
#include <glm/gtc/quaternion.hpp>       // glm::mat4_cast

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <optional>
#include <set>
#include <unordered_map>

// The creation tools: what a Box, a Loft, a Pattern or a Hole IS when the
// toolbar asks for one with no arguments.
//
// Every default here is derived from what it acts on -- the document's
// reach, the newest body's bbox, the last closed sketch -- never a literal.
// The defaults/* GUI suite enforces exactly that, so this file is what that
// suite is about (docs/ui/tool-sessions.md#defaults-and-refusals).
// Declared in ui/CreateActions.h; the layer is described in
// docs/architecture.md#the-ui-actions-layer.

namespace ui {

namespace {
std::string NextName(const AppState& state, const char* base) {
  const int n =
      state.document ? static_cast<int>(state.document->FeatureCount()) + 1 : 1;
  return std::string(base) + " " + std::to_string(n);
}
} // namespace

double RoundDown125(double raw) { return Round125Down(raw); }

namespace {
// The body a body-op tool should default to: the most recent producer, as
// Pattern/Boolean do -- else the newest body there is, whatever made it (a
// sweep, a template, a derived part: none of them is a "producer", and a
// tool that measured nothing on a part made only of them opened at a
// literal). 0 when the document has no body.
uint64_t NewestBody(const AppState& state) {
  auto producers =
      BodyProducers(*state.document, state.document->FeatureCount());
  for (auto it = producers.rbegin(); it != producers.rend(); ++it)
    for (const Body& b : state.document->GetBodies())
      if (b.createdBy == it->first && b.shape.IsValid())
        return it->first;
  const auto& bodies = state.document->GetBodies();
  for (auto it = bodies.rbegin(); it != bodies.rend(); ++it)
    if (it->shape.IsValid())
      return it->createdBy;
  return producers.empty() ? 0 : producers.back().first;
}

// The body a tool will act on before anything is picked: the one a
// pre-selected element of `kind` belongs to (the seed names it), else the
// newest.
uint64_t TargetBody(const AppState& state, SelectionItem::Kind kind) {
  for (const SelectionItem& item : state.selection.items)
    if (item.kind == kind && item.element.featureId != 0)
      return item.element.featureId;
  return NewestBody(state);
}

// The world box of the bodies `bodyId` made; nullopt when it made none.
std::optional<std::pair<glm::dvec3, glm::dvec3>> BodyBox(const AppState& state,
                                                         uint64_t bodyId) {
  glm::dvec3 lo(DBL_MAX), hi(-DBL_MAX);
  bool any = false;
  for (const Body& b : state.document->GetBodies()) {
    if (b.createdBy != bodyId || !b.shape.IsValid())
      continue;
    glm::dvec3 bmin, bmax;
    BodyBounds(b, bmin, bmax, /*tight=*/true);
    lo = glm::min(lo, bmin);
    hi = glm::max(hi, bmax);
    any = true;
  }
  if (!any)
    return std::nullopt;
  return std::make_pair(lo, hi);
}
} // namespace

// The primitives stand on something: each arms a face/plane pick, and the
// pick opens the preview (ui/PrimitiveTool.h). They no longer make the stored
// Box/Sphere/Cylinder features, which kept a world position nothing followed.
void CreateBox(AppState& state) {
  StartPrimitiveTool(state, primitive::Kind::Box);
}

void CreateSphere(AppState& state) {
  StartPrimitiveTool(state, primitive::Kind::Sphere);
}

void CreateCylinder(AppState& state) {
  StartPrimitiveTool(state, primitive::Kind::Cylinder);
}

void CreateDatumPlane(AppState& state) {
  auto dp = std::make_unique<DatumPlaneFeature>(NextName(state, "Plane"),
                                                DatumPlaneKind::Offset);
  // Build on the selected datum if one is selected, else the XY base plane.
  if (auto* parent = dynamic_cast<DatumPlaneFeature*>(SelectedFeature(state)))
    dp->parentId = parent->GetId();

  // Clear of the model, along the PARENT's normal — not a fixed 2.0, which
  // is right only for a 2-unit box and lands on a face, inside a part, or
  // out of sight for anything else. (A plane coincident with a face is the
  // pathological case: it looks placed and refuses to cut.) A margin of a
  // quarter of the model's own extent keeps it visibly separate at any size.
  if (const auto parentPlane =
          ResolvePlaneForTool(state, dp->parentId, dp->basePlane)) {
    const glm::dvec3 n = parentPlane->GetNormal();
    const glm::dvec3 o = parentPlane->GetOrigin();
    double lo = std::numeric_limits<double>::max();
    double hi = std::numeric_limits<double>::lowest();
    for (const Body& b :
         state.document ? state.document->GetBodies() : std::vector<Body>{}) {
      glm::dvec3 bmin, bmax;
      BodyBounds(b, bmin, bmax);
      for (int c = 0; c < 8; c++) {
        const glm::dvec3 corner((c & 1) ? bmax.x : bmin.x,
                                (c & 2) ? bmax.y : bmin.y,
                                (c & 4) ? bmax.z : bmin.z);
        const double d = glm::dot(corner - o, n);
        lo = std::min(lo, d);
        hi = std::max(hi, d);
      }
    }
    if (hi > lo)
      dp->offset = hi + 0.25 * (hi - lo);
    // else: an empty document has no size to derive from, so the feature's
    // own default (a base-plane grid square) stands.
  }
  BeginPreviewFeature(state, std::move(dp));
}

void CreateDatumAxis(AppState& state) {
  auto ax = std::make_unique<DatumAxisFeature>(NextName(state, "Axis"),
                                               DatumAxisKind::TwoPoints);
  // Along X through the middle of the part it is for -- through the world
  // origin, an axis missed any part not built there -- and as long as the
  // part is wide (two points only name a line; the drawn length is the
  // scene's, DatumHalfExtent). The origin in an empty part.
  ax->p0 = glm::dvec3(0.0);
  double length = double(DatumHalfExtent(state));
  if (state.document)
    if (const auto box =
            BodyBox(state, TargetBody(state, SelectionItem::Kind::Body))) {
      ax->p0 = 0.5 * (box->first + box->second);
      if (box->second.x - box->first.x > 0.0)
        length = box->second.x - box->first.x;
    }
  ax->p1 = ax->p0 + glm::dvec3(length, 0.0, 0.0);
  BeginPreviewFeature(state, std::move(ax));
}

void CreateFrame(AppState& state) {
  // The part origin, Z up: the one frame every part has, and the identity
  // no unit has to be guessed for. What was picked first says which frame
  // it is (docs/modeling/README.md#frames-in-the-editor): faces or edges a
  // frame from them, a Frame one offset from it -- the seed fills the slot.
  // With nothing picked, the origin waits for the first click.
  FrameKind kind = FrameKind::Explicit;
  for (const SelectionItem& it : state.selection.items) {
    if (it.kind == SelectionItem::Kind::Face ||
        it.kind == SelectionItem::Kind::Edge) {
      kind = FrameKind::FromElement;
      break;
    }
    if (it.kind == SelectionItem::Kind::Feature && state.document &&
        dynamic_cast<const FrameFeature*>(
            datumframe::FindById(*state.document, it.id)) != nullptr)
      kind = FrameKind::Offset;
  }
  auto fr = std::make_unique<FrameFeature>(NextName(state, "Frame"), kind);
  const uint64_t id = BeginPreviewFeature(state, std::move(fr));
  if (kind == FrameKind::Explicit && !state.slotPick.Active())
    if (const Feature* made = state.document->FindFeatureById(id))
      ArmSlot(state, *made, PickSlot::FrameOrigin);
}

namespace {
// Ids of earlier features usable as a sweep/loft profile or section (closed
// sketches) resp. as a path/guide (a sketch chain or a Curve3D). Used to seed
// Create* defaults; the editors offer the full combo.
// The most recent sketch with a CLOSED loop. "The most recent sketch" (what
// this used to be, despite the comment above) seeded a sweep's profile with
// whatever was drawn last — which is the path the user just drew, so the
// sweep opened reporting "profile has no single closed loop". Found by the
// U10 defaults gate.
uint64_t LastClosedSketchId(const AppState& state) {
  if (!state.document)
    return 0;
  for (size_t i = state.document->FeatureCount(); i-- > 0;) {
    auto* sk = dynamic_cast<SketchFeature*>(state.document->GetFeature(i));
    if (sk != nullptr && !sketch::BuildLoops(sk->entities).empty())
      return sk->GetId();
  }
  return 0;
}
// The most recent thing a sweep/pipe can follow: a 3D curve, or a sketch with
// an open chain. `exclude` keeps a sweep from using its own profile as the
// path when one sketch happens to qualify as both.
uint64_t LastPathId(const AppState& state, uint64_t exclude = 0) {
  if (!state.document)
    return 0;
  for (size_t i = state.document->FeatureCount(); i-- > 0;) {
    Feature* f = state.document->GetFeature(i);
    if (f->GetId() == exclude)
      continue;
    if (dynamic_cast<CurveFeature*>(f))
      return f->GetId();
    if (auto* sk = dynamic_cast<SketchFeature*>(f)) {
      if (!sketch::BuildOpenPathWire(sk->plane, sk->entities).IsNull())
        return sk->GetId();
    }
  }
  return 0;
}
} // namespace

void CreateCurve3D(AppState& state) {
  // Default to a helix: it needs no references and is valid immediately, so the
  // preview shows a real curve. The editor switches kind / edits points.
  auto cv = std::make_unique<CurveFeature>(NextName(state, "Curve"),
                                           Curve3DKind::Helix);
  cv->turns = 4.0;
  // Up the middle of the part, inside its footprint and as tall as it is:
  // a helix is drawn to be a spring, a thread or a sweep path ON this part.
  // In an empty part, sized like everything else the empty scene holds.
  const auto box =
      state.document
          ? BodyBox(state, TargetBody(state, SelectionItem::Kind::Body))
          : std::nullopt;
  const glm::dvec3 ext = box ? box->second - box->first : glm::dvec3(0.0);
  if (box && ext.x > 0.0 && ext.y > 0.0 && ext.z > 0.0) {
    const glm::dvec3 c = 0.5 * (box->first + box->second);
    cv->axisOrigin = glm::dvec3(c.x, c.y, box->first.z);
    cv->axisDir = glm::dvec3(0.0, 0.0, 1.0);
    cv->radius = RoundDown125(0.5 * std::min(ext.x, ext.y));
    cv->pitch = RoundDown125(ext.z / cv->turns);
  } else {
    const double half = double(DatumHalfExtent(state));
    cv->radius = RoundDown125(half);
    cv->pitch = RoundDown125(half / 2.0);
  }
  BeginPreviewFeature(state, std::move(cv));
}

void CreatePipe(AppState& state) {
  // Seed the path with the most recent curve/sketch (if any); the editor's
  // path combo lets the user change it.
  // Its outside diameter a tenth of the path's length: a tube that reads as
  // one along any path, where a fixed 2 mm was a hair along a 900 mm one.
  //
  // And no wider than the path's tightest bend: a tube whose radius passes
  // the bend's folds its inside through itself, and the Pipe refuses it (a
  // helix of radius 2 took a 5 mm tube). The bend read off the curve's own
  // polyline, each three points' circle.
  //
  // Nor wider than the path, coming back, leaves room for: the turns of a
  // helix stand its pitch apart, and a tube over the pitch runs through the
  // turn before it, which the Pipe refuses as well (a default helix of pitch
  // 1 took a 2 mm tube). Read as the Pipe reads it
  // (sweepcheck::PathSelfApproach), so the default is one it builds.
  const uint64_t path = LastPathId(state);
  double length = 0.0;
  double tightest = std::numeric_limits<double>::infinity();
  TopoDS_Wire wire;
  if (state.document != nullptr)
    if (Feature* f = state.document->FindFeatureById(path)) {
      if (auto* cv = dynamic_cast<CurveFeature*>(f)) {
        const TopoDS_Shape& shape = cv->EdgeShape().GetShape();
        if (!shape.IsNull() && shape.ShapeType() == TopAbs_WIRE)
          wire = TopoDS::Wire(shape);
        else if (!shape.IsNull() && shape.ShapeType() == TopAbs_EDGE)
          wire = BRepBuilderAPI_MakeWire(TopoDS::Edge(shape)).Wire();
        const auto& poly = cv->Polyline();
        for (size_t i = 1; i < poly.size(); i++)
          length += glm::length(poly[i] - poly[i - 1]);
        for (size_t i = 1; i + 1 < poly.size(); i++) {
          const glm::dvec3 a(poly[i - 1]), b(poly[i]), c(poly[i + 1]);
          const double twiceArea = glm::length(glm::cross(b - a, c - a));
          if (twiceArea > 1e-12)
            tightest =
                std::min(tightest, glm::length(b - a) * glm::length(c - b) *
                                       glm::length(c - a) / (2.0 * twiceArea));
        }
      } else if (auto* sk = dynamic_cast<SketchFeature*>(f)) {
        wire = sketch::BuildOpenPathWire(sk->plane, sk->entities);
        if (!wire.IsNull()) {
          GProp_GProps props;
          BRepGProp::LinearProperties(wire, props);
          length = props.Mass();
        }
      }
    }
  // No path yet: the tool refuses until one is picked, and the size is the
  // scene's until then.
  double diameter = RoundDown125(
      length > 0.0 ? length / 10.0 : 0.25 * double(DatumHalfExtent(state)));
  if (std::isfinite(tightest) && diameter > tightest)
    diameter = RoundDown125(tightest); // a radius of half the bend's
  // A thinner tube asks about nearer stretches of the path (the pair must
  // lie further apart along it than pi r), so it is asked again.
  for (int i = 0; i < 4 && !wire.IsNull() && diameter > 0.0; i++) {
    const auto self = sweepcheck::PathSelfApproach(wire, 0.5 * diameter);
    if (!self)
      break;
    diameter = RoundDown125(0.9 * self->distance);
  }

  auto pi =
      std::make_unique<PipeFeature>(NextName(state, "Pipe"), path, diameter);
  BeginPreviewFeature(state, std::move(pi));
}

void CreateSweep(AppState& state) {
  // Profile = the latest CLOSED sketch, path = the latest open chain or curve
  // that is not that profile; both editable in the dialog's combos.
  const uint64_t profile = LastClosedSketchId(state);
  BeginPreviewFeature(
      state, std::make_unique<SweepFeature>(NextName(state, "Sweep"), profile,
                                            LastPathId(state, profile)));
}

void CreateLoft(AppState& state) {
  // Start empty; the editor's "Add section" combo collects 2+ profiles (and an
  // optional path + guide for a guided loft).
  BeginPreviewFeature(state,
                      std::make_unique<LoftFeature>(NextName(state, "Loft"),
                                                    std::vector<uint64_t>{}));
}

namespace {
// Does this feature create a body (vs. modify or produce none)?
bool ProducesBody(const Feature& f) {
  if (dynamic_cast<const BoxFeature*>(&f) ||
      dynamic_cast<const SphereFeature*>(&f) ||
      dynamic_cast<const CylinderFeature*>(&f) ||
      dynamic_cast<const ImportFeature*>(&f) ||
      dynamic_cast<const BooleanFeature*>(&f)) {
    return true;
  }
  if (auto* e = dynamic_cast<const ExtrudeFeature*>(&f)) {
    return e->mode == ExtrudeMode::NewBody;
  }
  if (auto* r = dynamic_cast<const RevolveFeature*>(&f)) {
    return r->mode == ExtrudeMode::NewBody;
  }
  // A base flange is a new body like a primitive is, so every body-op tool
  // that defaults to "the most recent producer" can reach it. Leaving it out
  // is not a missing feature but a silently wrong DEFAULT: the flat pattern
  // opened pointing at a body that did not exist.
  if (dynamic_cast<const BaseFlangeFeature*>(&f))
    return true;
  return false;
}
} // namespace

size_t SketchFeatureCount(const Document& doc) {
  size_t n = 0;
  for (const auto& f : doc.GetFeatures())
    if (dynamic_cast<const SketchFeature*>(f.get()))
      n++;
  return n;
}

bool HasCurveOrSketch(const Document& doc) {
  for (const auto& f : doc.GetFeatures())
    if (dynamic_cast<const SketchFeature*>(f.get()) ||
        dynamic_cast<const CurveFeature*>(f.get()))
      return true;
  return false;
}

std::vector<std::pair<uint64_t, std::string>>
BodyProducers(const Document& doc, size_t beforeIndex) {
  std::vector<std::pair<uint64_t, std::string>> out;
  const auto& features = doc.GetFeatures();
  for (size_t i = 0; i < beforeIndex && i < features.size(); i++) {
    if (ProducesBody(*features[i])) {
      out.emplace_back(features[i]->GetId(), features[i]->GetName());
    }
  }
  return out;
}

void CreateBoolean(AppState& state) {
  if (!state.document) {
    return;
  }
  auto producers =
      BodyProducers(*state.document, state.document->FeatureCount());
  if (producers.size() < 2) {
    return; // the menu gates this, but guard anyway
  }
  // Default: the two most-recent producers, older as Target so subtract reads
  // as "the earlier body minus the newer one".
  const uint64_t tool = producers.back().first;
  const uint64_t target = producers[producers.size() - 2].first;
  BeginPreviewFeature(
      state, std::make_unique<BooleanFeature>(NextName(state, "Boolean"),
                                              target, tool, BooleanOp::Union));
}

void CreateCradle(AppState& state) {
  if (!state.document)
    return;
  auto producers =
      BodyProducers(*state.document, state.document->FeatureCount());
  if (producers.size() < 2)
    return; // the menu gates this, but guard anyway
  // The scan: the newest body that is a mesh, else the newest body; the
  // block: the newest other one. Picks replace either.
  uint64_t tool = producers.back().first;
  const auto& bodies = state.document->GetBodies();
  for (auto it = bodies.rbegin(); it != bodies.rend(); ++it)
    if (it->IsMesh() && !it->reference) {
      tool = it->createdBy;
      break;
    }
  uint64_t target = 0;
  for (auto it = producers.rbegin(); it != producers.rend(); ++it)
    if (it->first != tool) {
      target = it->first;
      break;
    }
  // The clearance and resolution stay unset: the print process's gap and
  // half of it, refused visibly without a process.
  BeginPreviewFeature(state, std::make_unique<CradleFeature>(
                                 NextName(state, "Cradle"), target, tool));
}

void SweepDefaults(AppState& state, SweptVolumeFeature& f, uint64_t assembly) {
  f.assembly = assembly;
  f.studies.clear();
  f.of.clear();
  f.frame.clear();
  const AssemblyDocument* a = AssemblyDocById(state, assembly);
  if (a == nullptr)
    return;
  for (const MotionStudy& study : a->GetMotionStudies()) {
    f.studies.push_back(study.id);
    // What it drives: the placed side of its mate, else the other, when
    // that side is not fixed (a mate inside a placement moves that one).
    const Mate* mate =
        study.driverPath.empty() ? a->FindMateById(study.driverMate) : nullptr;
    uint64_t moved = study.driverPath.empty() ? 0 : study.driverPath.front();
    // Not an occurrence of this part: a part cannot hold its own sweep.
    const Document* host = state.document.get();
    if (mate != nullptr)
      for (uint64_t side : {mate->b.occurrenceId, mate->a.occurrenceId}) {
        const Occurrence* o = a->FindById(side);
        if (o == nullptr || o->fixed)
          continue;
        // the live part: only which part it is, never its geometry
        if (PartDocById(state, o->partId) != host) {
          moved = side;
          break;
        }
      }
    if (moved != 0 && std::find(f.of.begin(), f.of.end(),
                                std::vector<uint64_t>{moved}) == f.of.end())
      f.of.push_back({moved});
  }
}

void RetakeSweep(AppState& state, SweptVolumeFeature& f) {
  if (!state.document)
    return;
  f.refusal.clear();
  if (const std::string why = TakeSweep(state, f, *state.document);
      !why.empty()) {
    f.refusal = why;
    f.asset.clear();
    f.sourceKey = 0;
  }
}

void CreateSweptVolume(AppState& state) {
  if (!state.document)
    return;
  auto f = std::make_unique<SweptVolumeFeature>(NextName(state, "Swept"));
  for (const PartSlot& slot : state.parts)
    if (slot.kind == DocKind::Assembly) {
      const AssemblyDocument* a = AssemblyDocById(state, slot.id);
      if (a != nullptr && !a->GetMotionStudies().empty()) {
        SweepDefaults(state, *f, slot.id);
        break;
      }
    }
  // Taken only when it names what to sweep: an incomplete one says what it
  // lacks (WhyIncomplete), which is what the window shows.
  if (f->WhyIncomplete().empty())
    RetakeSweep(state, *f);
  // The clearance: the part's print gap a side, as a Cradle's, over the
  // swept bodies' size; else none, the swept surface itself.
  const auto& print = state.document->PrintProcess();
  if (const auto swept = f->Snapshot(); print && swept) {
    double basic = 0.0;
    for (const motion::SweptBody& b : *swept) {
      glm::dvec3 lo, hi;
      b.mesh->Bounds(lo, hi);
      basic = std::max({basic, hi.x - lo.x, hi.y - lo.y, hi.z - lo.z});
    }
    std::string why;
    const auto gap =
        printfit::ForBasic(*print, printfit::Printed::Gap, basic, &why);
    if (gap && gap->allowanceMm > 0.0) {
      f->hasClearance = true;
      f->clearanceMm = ExprValue{gap->allowanceMm / 2.0};
    }
  }
  BeginPreviewFeature(state, std::move(f));
}

void CreateConvexHull(AppState& state) {
  if (!state.document)
    return;
  std::vector<uint64_t> sources;
  const auto pushUnique = [&](uint64_t id) {
    if (id == 0)
      return;
    if (std::find(sources.begin(), sources.end(), id) == sources.end())
      sources.push_back(id);
  };
  for (const SelectionItem& item : state.selection.items) {
    if (item.kind == SelectionItem::Kind::Body) {
      pushUnique(item.id);
    } else if (item.kind == SelectionItem::Kind::Face ||
               item.kind == SelectionItem::Kind::Edge) {
      pushUnique(item.element.featureId);
    } else if (item.kind == SelectionItem::Kind::Feature) {
      const Feature* f = state.document->FindFeatureById(item.id);
      if (!f)
        continue;
      if (dynamic_cast<const SketchFeature*>(f) != nullptr ||
          dynamic_cast<const FrameFeature*>(f) != nullptr) {
        pushUnique(item.id);
        continue;
      }
      for (const Body& b : state.document->GetBodies()) {
        if (b.createdBy == item.id) {
          pushUnique(item.id);
          break;
        }
      }
    }
  }
  if (sources.empty()) {
    state.sketchEdit.actionMsg =
        "Convex hull: select one or more bodies, sketches or frames first.";
    return;
  }
  BeginPreviewFeature(
      state, std::make_unique<ConvexHullFeature>(NextName(state, "ConvexHull"),
                                                 std::move(sources)));
}

void CreateMirror(AppState& state) {
  if (!state.document) {
    return;
  }
  auto producers =
      BodyProducers(*state.document, state.document->FeatureCount());
  if (producers.empty()) {
    return;
  }
  auto mir = std::make_unique<PatternFeature>(
      NextName(state, "Mirror"), PatternKind::Mirror, producers.back().first);
  mir->basePlane = PlaneType::YZ; // reflect across x by default
  BeginPreviewFeature(state, std::move(mir));
}

void CreatePattern(AppState& state) {
  if (!state.document) {
    return;
  }
  auto producers =
      BodyProducers(*state.document, state.document->FeatureCount());
  if (producers.empty()) {
    return;
  }
  auto pat = std::make_unique<PatternFeature>(
      NextName(state, "Pattern"), PatternKind::Linear, producers.back().first);
  pat->axis.kind = AxisRef::Kind::X;
  pat->count = 3;
  // The spacing clears the source along the pattern's direction, half its
  // own extent between copies -- a fixed constant made copies of anything
  // wider than it overlap and fuse into one blob, which read as "the
  // pattern did nothing". With no source body there is nothing to repeat:
  // the spacing stays 0 and the preview refuses, naming the source.
  pat->spacing = 0.0;
  if (const auto box = BodyBox(state, pat->sourceId)) {
    const glm::dvec3 ext = box->second - box->first;
    pat->spacing = 1.5 * ext.x; // the X axis it opens along
  }
  BeginPreviewFeature(state, std::move(pat));
}

namespace {
// A tenth of the body's thinnest extent, rounded down to 1, 2 or 5 x 10^n so
// the field reads as a number a person would type. The thinnest extent bounds
// what a blend or a wall can be on that body; a tenth leaves room for the
// smaller faces it meets. nullopt when there is no body to measure -- and
// then the tool does not open: it acts on a body, and a size made up for
// one that is not there is a literal (the toolbar gates on a body, so this
// is the guard behind the gate).
std::optional<double> SizeFromBody(const AppState& state, uint64_t bodyId) {
  const auto box = BodyBox(state, bodyId);
  if (!box)
    return std::nullopt;
  const glm::dvec3 ext = box->second - box->first;
  const double thinnest = std::min({ext.x, ext.y, ext.z});
  if (!(thinnest > 0.0))
    return std::nullopt;
  return RoundDown125(thinnest / 10.0);
}

// A shell's wall from the body's thinnest wall (ThinnestWall), a tenth of
// it rounded down to 1, 2 or 5 x 10^n: on a body already thin-walled the
// bounding box is not the wall, and a tenth of the box broke through it.
// SizeFromBody where no wall measures.
std::optional<double> SizeFromWall(const AppState& state, uint64_t bodyId) {
  for (const Body& b : state.document->GetBodies()) {
    if (b.createdBy != bodyId || !b.shape.IsValid())
      continue;
    const auto wall = ThinnestWall(b);
    if (!wall || !(*wall > 0.0))
      break;
    return RoundDown125(*wall / 10.0);
  }
  return SizeFromBody(state, bodyId);
}

// Shared by CreateFillet/CreateChamfer: start the preview and arm the edge
// slot so viewport clicks collect edges on the pending feature.
void CreateEdgeBlend(AppState& state, EdgeBlendOp op) {
  if (!state.document || state.document->GetBodies().empty()) {
    return; // the menu gates this, but guard anyway
  }
  const char* base = op == EdgeBlendOp::Chamfer ? "Chamfer" : "Fillet";
  const auto size =
      SizeFromBody(state, TargetBody(state, SelectionItem::Kind::Edge));
  if (!size)
    return;
  // BeginPreviewFeature seeds pre-selected edges and arms the edge slot.
  BeginPreviewFeature(
      state, std::make_unique<FilletFeature>(
                 NextName(state, base), std::vector<ElementRef>{}, *size, op));
}
} // namespace

void CreateFillet(AppState& state) {
  CreateEdgeBlend(state, EdgeBlendOp::Fillet);
}

void CreateChamfer(AppState& state) {
  CreateEdgeBlend(state, EdgeBlendOp::Chamfer);
}

void CreateWorm(AppState& state) {
  if (!state.document || state.document->GetBodies().empty())
    return;
  BeginPreviewFeature(state, std::make_unique<WormFeature>(
                                 NextName(state, "Worm"), ElementRef{}));
}

void CreateCamProfile(AppState& state) {
  if (!state.document || state.document->GetBodies().empty())
    return;
  BeginPreviewFeature(state, std::make_unique<CamProfileFeature>(
                                 NextName(state, "Cam"), ElementRef{}));
}

// A snap hook grows from a flat face: the face is the pick (a selected one
// seeds it), and what it derives it derives from that face, its catch and
// the part's print (docs/modeling/README.md#snap-hook).
void CreateSnapHook(AppState& state) {
  if (!state.document || state.document->GetBodies().empty())
    return;
  BeginPreviewFeature(state, std::make_unique<SnapHookFeature>(
                                 NextName(state, "Snap hook"), ElementRef{}));
}

void CreateWormWheel(AppState& state) {
  if (!state.document || state.document->GetBodies().empty())
    return;
  BeginPreviewFeature(state, std::make_unique<WormWheelFeature>(
                                 NextName(state, "Worm wheel"), ElementRef{}));
}

void CreateThread(AppState& state) {
  if (!state.document || state.document->GetBodies().empty())
    return;
  // BeginPreviewFeature seeds a pre-selected face and arms the face slot.
  BeginPreviewFeature(
      state, std::make_unique<ThreadFeature>(NextName(state, "Thread"),
                                             ElementRef{}, "M8", 1.25));
}

void CreateShell(AppState& state) {
  if (!state.document || state.document->GetBodies().empty())
    return;
  // The wall from the body's own thinnest wall: thin enough that OCC
  // accepts the offset on that body, at any scale and on a body already
  // hollow. A pre-selected open face names the body (the seed overrides
  // bodyId), so size from that one.
  const uint64_t body = TargetBody(state, SelectionItem::Kind::Face);
  const auto wall = SizeFromWall(state, body);
  if (!wall)
    return;
  BeginPreviewFeature(state, std::make_unique<ShellFeature>(
                                 NextName(state, "Shell"), NewestBody(state),
                                 std::vector<ElementRef>{}, *wall));
}

void CreateDraft(AppState& state) {
  if (!state.document || state.document->GetBodies().empty())
    return;
  // The angle from the body it will taper (a pre-selected face names it,
  // else the newest) about the neutral plane it opens with: a literal moved
  // a long body's far face past its own wall.
  const uint64_t target = TargetBody(state, SelectionItem::Kind::Face);
  std::optional<double> angle;
  for (const Body& b : state.document->GetBodies())
    if (b.createdBy == target && b.shape.IsValid() &&
        (angle = DefaultDraftAngleDeg(b, PlaneType::XY, ThinnestWall(b))))
      break;
  if (!angle)
    return; // no extent to measure: the tool acts on a body
  // bodyId stays 0: Draft has no body slot, so the first face pick names it.
  BeginPreviewFeature(
      state, std::make_unique<DraftFeature>(NextName(state, "Draft"), 0,
                                            std::vector<ElementRef>{}, *angle));
}

namespace {

const Body* BodyCreatedBy(const AppState& state, uint64_t id,
                          const std::string& face) {
  const Body* b =
      directedit::BodyHolding(state.document->GetBodies(), id, face);
  return b != nullptr && b->shape.IsValid() ? b : nullptr;
}

// The faces the selection holds, in order: what a direct edit seeds from.
std::vector<ElementRef> SelectedFaces(const AppState& state) {
  std::vector<ElementRef> out;
  for (const SelectionItem& item : state.selection.items)
    if (item.kind == SelectionItem::Kind::Face && item.element.featureId != 0)
      out.push_back(item.element);
  return out;
}

} // namespace

double SizeFromFace(const AppState& state, const ElementRef& face,
                    double fallback) {
  if (!state.document)
    return fallback;
  const Body* body = BodyCreatedBy(state, face.featureId, face.name);
  if (body == nullptr)
    return fallback;
  const auto at = body->elementMap.Resolve(face.name);
  double reach = directedit::ThinnestExtent(*body);
  if (at)
    if (const auto in = Measure::FaceInsetAt(*body, *at); in && in->hasInset)
      reach = std::min(reach, in->inset);
  if (!(reach > 0.0))
    return fallback;
  return RoundDown125(reach / 10.0);
}

namespace {

std::vector<const mesh::TriMesh*> ScanMeshes(const std::vector<Body>& bodies) {
  std::vector<const mesh::TriMesh*> out;
  for (const Body& b : bodies)
    if (b.IsMesh() && b.mesh != nullptr && !b.mesh->triangles.empty())
      out.push_back(b.mesh.get());
  return out;
}

} // namespace

std::optional<double> BlendFromScan(const std::vector<Body>& bodies,
                                    const ElementRef& edge, bool chamfer) {
  const std::vector<const mesh::TriMesh*> scans = ScanMeshes(bodies);
  if (scans.empty())
    return std::nullopt;
  const auto box = Measure::ElementBounds(bodies, edge);
  if (!box)
    return std::nullopt;
  const mesh::RoundReading r =
      mesh::ReadRound(scans, 0.5 * (box->min + box->max));
  if (!r.ok)
    return std::nullopt;
  const double step = sketch::StepsFor(units::Length::Millimetre).radiusStep;
  if (!chamfer && r.verdict == mesh::EdgeReading::Round && r.radiusMm > 0.0) {
    const double nominal = std::round(r.radiusMm / step) * step;
    return nominal > 0.0 && std::abs(r.radiusMm - nominal) <= 3.0 * r.sigmaMm
               ? nominal
               : r.radiusMm;
  }
  if (chamfer && r.verdict == mesh::EdgeReading::Chamfer) {
    const double d = 0.5 * (r.chamferMm[0] + r.chamferMm[1]);
    return d > 0.0 ? std::optional<double>(d) : std::nullopt;
  }
  return std::nullopt;
}

std::optional<ScanThread> ThreadFromScan(const std::vector<Body>& bodies,
                                         const ElementRef& face) {
  const std::vector<const mesh::TriMesh*> scans = ScanMeshes(bodies);
  if (scans.empty())
    return std::nullopt;
  const auto el = Measure::Describe(bodies, face);
  const auto box = Measure::ElementBounds(bodies, face);
  if (!el || !box || el->shape != "cylinder" || !el->hasRadius || !el->hasAxis)
    return std::nullopt;
  // A point on the face: its box's middle (on the axis) out by its radius.
  const glm::dvec3 axis = glm::normalize(el->axis);
  glm::dvec3 side = glm::cross(axis, glm::dvec3(1.0, 0.0, 0.0));
  if (glm::length(side) < 0.1)
    side = glm::cross(axis, glm::dvec3(0.0, 1.0, 0.0));
  const glm::dvec3 at =
      0.5 * (box->min + box->max) + glm::normalize(side) * el->radius;
  const mesh::ThreadReading t = mesh::ReadThread(scans, at);
  if (!t.ok)
    return std::nullopt;
  std::string name = t.nearest;
  if (const size_t lh = name.find(" LH"); lh != std::string::npos)
    name.erase(lh);
  const auto row = threads::Lookup(name);
  if (!row)
    return std::nullopt;
  return ScanThread{row->designation, row->pitch, t.rightHand};
}

std::string ThreadForFace(const AppState& state, const ElementRef& face) {
  if (!state.document)
    return {};
  const auto el = Measure::Describe(state.document->GetBodies(), face);
  if (!el || el->shape != "cylinder" || !el->hasRadius || !(el->radius > 0.0))
    return {};
  const double d = 2.0 * el->radius;
  // A boss is its major diameter, a hole its tap drill: the nearer of the
  // two names the size, from the coarse metric rows (no written pitch).
  std::string best;
  double bestGap = DBL_MAX;
  for (const threads::Standard& row : threads::All()) {
    if (row.series != threads::Series::Metric ||
        row.designation.find('x') != std::string::npos)
      continue;
    const double gap = std::min(std::abs(row.majorDia - d),
                                std::abs(threads::TapDrill(row) - d));
    if (gap < bestGap) {
      bestGap = gap;
      best = row.designation;
    }
  }
  return best;
}

glm::dvec3 DefaultFaceMove(const AppState& state,
                           const std::vector<ElementRef>& faces) {
  if (!state.document)
    return glm::dvec3(0.0);
  const uint64_t id = faces.empty()
                          ? TargetBody(state, SelectionItem::Kind::Face)
                          : faces.front().featureId;
  const Body* body =
      BodyCreatedBy(state, id, faces.empty() ? "" : faces.front().name);
  if (body == nullptr)
    return glm::dvec3(0.0);
  std::vector<int> indices;
  for (const ElementRef& f : faces)
    if (const auto at = body->elementMap.Resolve(f.name))
      indices.push_back(*at);
  const auto host = directedit::HostNormal(*body, indices);
  glm::dvec3 lo, hi;
  body->shape.GetBoundingBox(lo, hi, /*tight=*/true);
  const glm::dvec3 ext = hi - lo;
  int axis = -1;
  for (int a = 0; a < 3; a++) {
    // In the host's plane: an axis the host's normal is not along.
    if (host && std::abs((*host)[a]) > 0.5)
      continue;
    if (axis < 0 || ext[a] > ext[axis])
      axis = a;
  }
  if (axis < 0 || !(ext[axis] > 0.0))
    return glm::dvec3(0.0);
  glm::dvec3 out(0.0);
  out[axis] = RoundDown125(ext[axis] / 10.0);
  return out;
}

void CreateDeleteFace(AppState& state) {
  if (!state.document || state.document->GetBodies().empty())
    return;
  // bodyId stays 0: the first face pick (or the seeded selection) names it.
  BeginPreviewFeature(
      state, std::make_unique<DeleteFaceFeature>(NextName(state, "Delete face"),
                                                 0, std::vector<ElementRef>{}));
}

void CreateOffsetFace(AppState& state) {
  if (!state.document || state.document->GetBodies().empty())
    return;
  // From the face when one is selected (the seed then re-derives it the
  // same way), else from the body the tool will most likely act on.
  const std::vector<ElementRef> pre = SelectedFaces(state);
  const auto fromBody =
      SizeFromBody(state, TargetBody(state, SelectionItem::Kind::Face));
  if (!fromBody)
    return;
  const double size =
      pre.empty() ? *fromBody : SizeFromFace(state, pre.front(), *fromBody);
  BeginPreviewFeature(state, std::make_unique<OffsetFaceFeature>(
                                 NextName(state, "Offset face"), 0,
                                 std::vector<ElementRef>{}, size));
}

void CreateMoveFace(AppState& state) {
  if (!state.document || state.document->GetBodies().empty())
    return;
  BeginPreviewFeature(state, std::make_unique<MoveFaceFeature>(
                                 NextName(state, "Move face"), 0,
                                 std::vector<ElementRef>{},
                                 DefaultFaceMove(state, SelectedFaces(state))));
}

void CreateReplaceFace(AppState& state) {
  if (!state.document || state.document->GetBodies().empty())
    return;
  // No numeric default: the target IS the parameter, and the tool refuses
  // until one is picked.
  BeginPreviewFeature(state,
                      std::make_unique<ReplaceFaceFeature>(
                          NextName(state, "Replace face"), 0, ElementRef{}));
}

void CreateBaseFlange(AppState& state) {
  if (!state.document)
    return;
  SketchFeature* sk = ClosedProfileSketch(state);
  if (sk == nullptr)
    return;
  // No thickness argument: the wall is one gauge, and the gauge is the
  // document's. With no rules set the feature refuses visibly rather than
  // inventing a millimetre
  // (docs/conventions.md#defaults-derive-from-what-they-act-on).
  BeginPreviewFeature(state, std::make_unique<BaseFlangeFeature>(
                                 NextName(state, "Base flange"), sk->GetId()));
}

void CreateEdgeFlange(AppState& state) {
  if (!state.document || state.document->GetBodies().empty())
    return;
  // The wall's default length is the shortest one the brake can make: half a
  // die opening (8t, the air-bending default) plus a thickness. Derived from
  // the stock, so it changes with the gauge and never lands under what
  // check_sheet_metal will ask for. With no stock declared there is no
  // length to derive: 0, and the preview refuses naming the rules, as a
  // base flange does.
  double wall = 0.0;
  if (const auto& rules = state.document->SheetMetal())
    wall = 5.0 * rules->thickness;
  auto flange = std::make_unique<EdgeFlangeFeature>(
      NextName(state, "Flange"), std::vector<ElementRef>{}, wall, 90.0);
  BeginPreviewFeature(state, std::move(flange));
}

void CreateFlatPattern(AppState& state) {
  if (!state.document || state.document->GetBodies().empty())
    return;
  BeginPreviewFeature(state,
                      std::make_unique<FlatPatternFeature>(
                          NextName(state, "Flat pattern"), NewestBody(state)));
}

void CreateUnfold(AppState& state) {
  if (!state.document || state.document->GetBodies().empty())
    return;
  BeginPreviewFeature(state, std::make_unique<UnfoldFeature>(
                                 NextName(state, "Unfold"), NewestBody(state)));
}

void CreateRefold(AppState& state) {
  if (!state.document)
    return;
  // The Unfold to close is the most recent one still OPEN — the one whose
  // creases are flat on a body right now. Anything older is either closed
  // already or would fold up underneath a newer flat, which is not what a
  // "fold it back" button means.
  uint64_t target = 0;
  for (const Body& body : state.document->GetBodies())
    for (const BendRegion& b : body.bends)
      if (b.flat && b.unfoldedBy != 0) {
        const Feature* f = state.document->FindFeatureById(b.unfoldedBy);
        if (f != nullptr && f->TypeName() == "Unfold")
          target = std::max(target, b.unfoldedBy);
      }
  BeginPreviewFeature(state, std::make_unique<RefoldFeature>(
                                 NextName(state, "Refold"), target));
}

void CreateHem(AppState& state) {
  if (!state.document || state.document->GetBodies().empty())
    return;
  double ret = 0.0; // no stock, no return: refused naming the rules
  if (const auto& rules = state.document->SheetMetal())
    ret = 4.0 * rules->thickness;
  BeginPreviewFeature(
      state, std::make_unique<HemFeature>(NextName(state, "Hem"),
                                          std::vector<ElementRef>{}, ret));
}

void CreateJog(AppState& state) {
  if (!state.document)
    return;
  uint64_t line = 0;
  for (const auto& f : state.document->GetFeatures()) {
    const auto* sk = dynamic_cast<const SketchFeature*>(f.get());
    if (sk == nullptr)
      continue;
    int lines = 0;
    for (const sketch::Entity& e : sk->entities)
      if (const auto* l = std::get_if<sketch::Line>(&e);
          l != nullptr && !l->construction)
        ++lines;
    if (lines == 1)
      line = sk->GetId();
  }
  // The least height the two bends allow, and one thickness of wall
  // between them — derived from the stock, never a literal millimetre (0
  // with none declared: the preview refuses naming the rules).
  double height = 0.0;
  if (const auto& rules = state.document->SheetMetal())
    height = 2.0 * rules->EffectiveBendRadius() + 2.0 * rules->thickness;
  BeginPreviewFeature(state, std::make_unique<JogFeature>(
                                 NextName(state, "Jog"), line, height));
}

void CreateFold(AppState& state) {
  if (!state.document)
    return;
  // The newest one-line sketch, as a jog takes. Nothing else is set: the
  // radius is the rules' (0 = theirs), the side is resolved from the sheet
  // the first time the fold sees it, and with no stock declared the preview
  // refuses naming the rules.
  uint64_t line = 0;
  for (const auto& f : state.document->GetFeatures()) {
    const auto* sk = dynamic_cast<const SketchFeature*>(f.get());
    if (sk == nullptr)
      continue;
    int lines = 0, others = 0;
    for (const sketch::Entity& e : sk->entities) {
      if (const auto* l = std::get_if<sketch::Line>(&e)) {
        if (!l->construction)
          ++lines;
      } else if (!std::holds_alternative<sketch::Point>(e)) {
        ++others;
      }
    }
    if (lines == 1 && others == 0)
      line = sk->GetId();
  }
  BeginPreviewFeature(
      state, std::make_unique<FoldFeature>(NextName(state, "Fold"), line));
}

void CreateNormalCut(AppState& state) {
  if (!state.document || state.document->GetBodies().empty())
    return;
  BeginPreviewFeature(state, std::make_unique<NormalCutFeature>(
                                 NextName(state, "Normal cut"), 0));
}

void CreateCornerRelief(AppState& state) {
  if (!state.document || state.document->GetBodies().empty())
    return;
  BeginPreviewFeature(state,
                      std::make_unique<CornerReliefFeature>(
                          NextName(state, "Corner relief"), NewestBody(state)));
}

std::optional<SketchPlane>
ResolvePlaneForTool(AppState& state, uint64_t datumId, PlaneType basePlane) {
  if (!state.document)
    return std::nullopt;
  if (datumId == 0)
    return SketchPlane(basePlane);
  for (const auto& f : state.document->GetFeatures()) {
    if (f && f->GetId() == datumId) {
      if (auto* dp = dynamic_cast<DatumPlaneFeature*>(f.get()))
        return dp->OutputPlane();
      return std::nullopt;
    }
  }
  return std::nullopt;
}

void RecenterSplitOffset(AppState& state, SplitFeature& split) {
  if (!state.document || !split.offset.expr.empty())
    return; // an expression is the user's, not ours to overwrite
  const auto plane = ResolvePlaneForTool(state, split.datumId, split.basePlane);
  if (!plane)
    return;
  // What to measure against depends on whether the split is CURRENTLY
  // cutting: on success the source body is gone, replaced by pieces stamped
  // with this feature's id (together they are the source); on failure the
  // source is still there untouched. Take the bounds over either, or a plane
  // change from a working split would find nothing to center on.
  glm::dvec3 bmin(std::numeric_limits<double>::max());
  glm::dvec3 bmax(std::numeric_limits<double>::lowest());
  bool found = false;
  for (const Body& b : state.document->GetBodies()) {
    if (b.createdBy != split.bodyId && b.createdBy != split.GetId())
      continue;
    glm::dvec3 lo, hi;
    BodyBounds(b, lo, hi);
    bmin = glm::min(bmin, lo);
    bmax = glm::max(bmax, hi);
    found = true;
  }
  if (found)
    split.offset =
        CenteredSplitOffset(plane->GetOrigin(), plane->GetNormal(), bmin, bmax);
}

void CreateSplit(AppState& state) {
  if (!state.document || state.document->GetBodies().empty())
    return;
  auto split = std::make_unique<SplitFeature>(NextName(state, "Split"),
                                              NewestBody(state));
  // A plane through the origin misses any body that does not sit there, and
  // the feature would fail before the user has touched anything. Land the
  // knife mid-body instead — along the PLANE'S normal, not along z: the same
  // derivation runs again whenever the plane changes (RecenterSplitOffset),
  // because an offset only means something relative to a given plane.
  RecenterSplitOffset(state, *split);
  BeginPreviewFeature(state, std::move(split));
}

void CreateRefine(AppState& state) {
  if (!state.document || state.document->GetBodies().empty())
    return;
  BeginPreviewFeature(state, std::make_unique<RefineFeature>(
                                 NextName(state, "Refine"), NewestBody(state)));
}

void AppendThreadOverlays(AppState& state, std::vector<LineVertex3D>& lines) {
  if (!state.document)
    return;
  const glm::vec3 col(0.82f, 0.74f, 0.45f); // muted brass, drafting-thin
  for (size_t i = 0; i < state.document->FeatureCount(); i++) {
    auto* th = dynamic_cast<ThreadFeature*>(state.document->GetFeature(i));
    // A modelled thread that cut its groove shows it as geometry; drawing
    // the convention over the real flanks would only hide them.
    if (th == nullptr || !th->overlay.valid || th->overlay.cut ||
        th->IsSuppressed())
      continue;
    const auto& ov = th->overlay;
    const glm::vec3 ref =
        std::abs(ov.dir.y) < 0.9f ? glm::vec3(0, 1, 0) : glm::vec3(1, 0, 0);
    const glm::vec3 b1 = glm::normalize(glm::cross(ov.dir, ref));
    const glm::vec3 b2 = glm::cross(ov.dir, b1);
    // Dashed thread-depth circle at each end of the span: 36 segments,
    // two drawn + one skipped.
    for (const float v : {ov.v0, ov.v1}) {
      const glm::vec3 c = ov.origin + ov.dir * v;
      for (int s = 0; s < 36; s++) {
        if (s % 3 == 2)
          continue;
        const float a0 = (float)s / 36.0f * glm::two_pi<float>();
        const float a1 = (float)(s + 1) / 36.0f * glm::two_pi<float>();
        lines.push_back(LineVertex(
            c + (std::cos(a0) * b1 + std::sin(a0) * b2) * ov.radius, col));
        lines.push_back(LineVertex(
            c + (std::cos(a1) * b1 + std::sin(a1) * b2) * ov.radius, col));
      }
    }
    // Two dashed crest lines along the span (±b1), thread-depth radius.
    const float span = ov.v1 - ov.v0;
    const int dashes = std::max(2, (int)(span / (1.5f * 1.0f)));
    for (const float side : {1.0f, -1.0f}) {
      const glm::vec3 off = b1 * (side * ov.radius);
      for (int dsh = 0; dsh < dashes; dsh++) {
        const float t0 = ov.v0 + span * (dsh + 0.15f) / dashes;
        const float t1 = ov.v0 + span * (dsh + 0.85f) / dashes;
        lines.push_back(LineVertex(ov.origin + ov.dir * t0 + off, col));
        lines.push_back(LineVertex(ov.origin + ov.dir * t1 + off, col));
      }
    }
  }
}

void CreateRib(AppState& state) {
  if (!state.document || state.document->GetBodies().empty())
    return;
  // The profile: the selected sketch if it has an open chain, else the most
  // recent sketch that does.
  const auto openSketch = [&](Feature* f) -> SketchFeature* {
    auto* sk = dynamic_cast<SketchFeature*>(f);
    if (sk == nullptr)
      return nullptr;
    return sketch::BuildOpenPathWire(sk->plane, sk->entities).IsNull() ? nullptr
                                                                       : sk;
  };
  SketchFeature* profile = openSketch(SelectedFeature(state));
  for (size_t i = state.document->FeatureCount(); profile == nullptr && i > 0;
       i--)
    profile = openSketch(state.document->GetFeature(i - 1));
  if (profile == nullptr)
    return; // no open profile anywhere: nothing to rib (menu gates this)
  // A web as thick as a blend on the body it grows onto would be big.
  const auto thickness =
      SizeFromBody(state, TargetBody(state, SelectionItem::Kind::Body));
  if (!thickness)
    return;
  BeginPreviewFeature(
      state, std::make_unique<RibFeature>(NextName(state, "Rib"),
                                          profile->GetId(), *thickness));
}

void StartNewSketch(AppState& state) {
  state.sketchEdit = SketchEditState{};
  state.sketchEdit.pickingPlane = true;
}

void StartHoleTool(AppState& state) {
  if (!state.document || state.document->GetBodies().empty())
    return; // a hole is a cut: nothing to cut into yet
  // Select-first (U7b): one planar face already picked IS the face to drill.
  std::string refusal;
  if (const SelectionItem* item =
          state.selection.First(SelectionItem::Kind::Face)) {
    uint32_t meshId = 0, faceIndex = 0;
    if (ResolveFaceItem(state, *item, meshId, faceIndex)) {
      if (BeginHoleSketchOnFace(state, meshId, faceIndex))
        return; // straight to placing centres
      refusal = "Hole: that face is curved - pick a flat one.";
    }
  }
  state.sketchEdit = SketchEditState{}; // reset FIRST, then arm
  state.sketchEdit.pickingPlane = true;
  state.sketchEdit.purpose = SketchPurpose::Hole;
  state.sketchEdit.actionMsg = refusal;
}

// The Hole pattern tool (docs/modeling/holes-and-threads.md#in-the-gui): the
// Hole tool's flow, standing on an anchor. A flat face picked in the
// viewport, or a Frame or DatumPlane row in the tree, opens the centre
// session on it; Enter makes the pattern and a Hole on it. A part with no
// flat face and no Frame has nothing to stand a pattern on: the tool says
// so where its pick would be, and nothing changes.
void StartHolePatternTool(AppState& state) {
  if (!state.document)
    return;
  state.patternCopy = {}; // the tool draws its own layout until told

  // A Frame a Template instance publishes is an anchor as the part's own.
  bool anchor = !datumframe::Frames(*state.document).empty();
  for (const auto& f : state.document->GetFeatures())
    anchor =
        anchor || (datumframe::IsAnchor(*f) &&
                   dynamic_cast<const DatumAxisFeature*>(f.get()) == nullptr);
  for (const Body& b : state.document->GetBodies()) {
    if (anchor || b.reference || !b.shape.IsValid())
      break;
    for (const auto& [idx, name] : b.elementMap.names) {
      (void)name;
      glm::dvec3 c, n, u;
      if (b.shape.FacePlane(idx, c, n, u)) {
        anchor = true;
        break;
      }
    }
  }
  // Select-first: a picked Frame -- the part's own or a published one --
  // is the anchor.
  const Feature* pickedFrame = nullptr;
  if (const SelectionItem* item =
          state.selection.First(SelectionItem::Kind::Feature))
    pickedFrame = dynamic_cast<const FrameFeature*>(
        datumframe::FindById(*state.document, item->id));
  std::string refusal;
  if (!anchor) {
    refusal = "Hole pattern: this part has no flat face and no Frame to stand "
              "a pattern on - model the part, or add a Frame, first.";
  } else if (pickedFrame != nullptr) {
    state.sketchEdit = SketchEditState{};
    state.sketchEdit.pickingPlane = true;
    state.sketchEdit.purpose = SketchPurpose::HolePattern;
    (void)HolePatternOnFrame(state, pickedFrame->GetId()); // or says why
    return;
  } else if (const SelectionItem* item =
                 state.selection.First(SelectionItem::Kind::Face)) {
    // Select-first, as the Hole tool: a picked flat face is the anchor.
    uint32_t meshId = 0, faceIndex = 0;
    if (ResolveFaceItem(state, *item, meshId, faceIndex)) {
      if (BeginHoleSketchOnFace(state, meshId, faceIndex,
                                SketchPurpose::HolePattern))
        return;
      refusal = "Hole pattern: that face is curved - pick a flat one, or a "
                "Frame in the tree.";
    }
  }
  state.sketchEdit = SketchEditState{};
  state.sketchEdit.pickingPlane = true;
  state.sketchEdit.purpose = SketchPurpose::HolePattern;
  state.sketchEdit.actionMsg = refusal;
}

std::string HolePatternOnFrame(AppState& state, uint64_t frameId) {
  if (!state.document)
    return "Hole pattern: no part is active";
  const auto* fr = dynamic_cast<const FrameFeature*>(
      datumframe::FindById(*state.document, frameId));
  std::string why;
  if (fr == nullptr) {
    // One a Template instance would publish: the words its {instance,
    // name} is refused with (datumframe::UnpublishedFrames).
    for (const datumframe::Unpublished& u :
         datumframe::UnpublishedFrames(*state.document)) {
      bool owns = false;
      if (const auto* t = dynamic_cast<const TemplateFeature*>(
              state.document->FindFeatureById(u.instance)))
        t->VisitOwnedIds([&](uint64_t o) { owns = owns || o == frameId; });
      if (owns)
        why = "Hole pattern: " + u.why;
    }
    if (why.empty())
      why = "Hole pattern: frame " + std::to_string(frameId) +
            " is no Frame of this part";
  } else if (!fr->GetError().empty()) {
    why = "Hole pattern: frame '" + fr->GetName() +
          "' did not resolve: " + fr->GetError();
  } else if (state.patternCopy.patternId != 0) {
    // From another part: the chosen pattern copied onto the Frame.
    why = BeginPatternCopy(state, nullptr, nullptr, frameId);
  } else {
    state.sketchEdit.pickingPlane = false;
    const int n = static_cast<int>(state.document->FeatureCount()) + 1;
    BeginSketchOnFrame(state, *fr, "Pattern points " + std::to_string(n),
                       SketchPurpose::HolePattern);
  }
  if (!why.empty())
    state.sketchEdit.actionMsg = why;
  return why;
}

} // namespace ui
