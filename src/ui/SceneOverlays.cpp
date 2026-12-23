// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/SceneOverlays.h"
#include "ui/RendererSync.h"

#include "core/Units.h"
#include "ui/AppActionsInternal.h" // SharedBody / PartRenderCacheStore
#include "ui/AssemblyActions.h"    // FlattenActiveAssembly
#include "ui/CamPanel.h"           // RefreshCamToolpaths (job undo)
#include "ui/CamTool.h"            // RunCamVerification (job undo)
#include "ui/JobActions.h"

#include "imgui.h" // IsAnyItemActive (the undo guard coalesces a drag)         // JobBodies / JobRenderVersion (a job tab)
#include <chrono>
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
#include "core/Handedness.h"
#include "core/MassProps.h"
#include "core/Measure.h"
#include "core/drawing/DrawingDimension.h"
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
#include "core/features/HolePatternFeature.h"
#include "core/features/TemplateFeature.h"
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
#include "core/sketch/SketchProfile.h"
#include "ui/AssemblyActions.h"
#include "ui/CamPlayback.h"   // SyncCamPlayback (SyncRenderersToDocument)
#include "ui/FastenerTool.h"  // SyncFastenerGhost (SyncRenderersToDocument)
#include "ui/FeatureEditor.h" // PickSlot (thread face slot)
#include "ui/Placement.h"
#include "ui/PreviewFeature.h"
#include "ui/SelectionPipeline.h" // ResolveFaceItem (Hole select-first)
#include "ui/SimulationActions.h"
#include "ui/SketchInteraction.h" // SketchUVToScreen
#include "ui/SketchOverlay.h"     // AppendPrimLine, AppendPrimDot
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

// The line geometry the 3D scene draws that is not a body: the datum planes
// and their grid, the origin gizmo, the centre-of-mass marker, datum axes,
// frames, and 3D curves.
//
// Overlays.cpp is the neighbouring half and says where the line was drawn:
// text and pills go on ImGui's foreground draw list, and THIS is the vertex
// geometry the renderers consume, which needs no ImGui at all.
// Declared in ui/SceneOverlays.h; the layer is described in
// docs/architecture.md#the-ui-actions-layer.

namespace ui {

namespace {

constexpr glm::vec3 kActiveSketchColor{0.55f, 0.85f, 1.00f};
} // namespace

// Hoisted to `ui` scope by the stage-3 split: SketchOverlay.cpp draws the
// ACTIVE sketch and this file draws every other one, and both want the same
// entity-to-line-vertices walk. Declared in AppActionsInternal.h.

// LineVertex lived here as a second copy of the inline one in
// AppActionsInternal.h — harmless while this TU did not include that header,
// ambiguous the moment it did. The header's is the one every other
// AppActions* TU already uses.

// Appends a sketch feature's entities as world-space line segments.
void AppendSketchLines(const SketchFeature& sk, const glm::vec3& color,
                       std::vector<LineVertex3D>& out) {
  for (const auto& entity : sk.entities) {
    // Points render as a small world-space cross
    if (std::holds_alternative<sketch::Point>(entity)) {
      const glm::vec3 c =
          sk.plane.PlaneToWorld(std::get<sketch::Point>(entity).p);
      const glm::vec3 u = glm::vec3(sk.plane.GetUAxis()) * 0.05f;
      const glm::vec3 v = glm::vec3(sk.plane.GetVAxis()) * 0.05f;
      out.push_back(LineVertex(c - u, color));
      out.push_back(LineVertex(c + u, color));
      out.push_back(LineVertex(c - v, color));
      out.push_back(LineVertex(c + v, color));
      continue;
    }
    for (const std::vector<glm::dvec2>& poly :
         sketch::TessellateEntityPolylines(entity)) {
      for (size_t i = 0; i + 1 < poly.size(); i++) {
        out.push_back(LineVertex(sk.plane.PlaneToWorld(poly[i]), color));
        out.push_back(LineVertex(sk.plane.PlaneToWorld(poly[i + 1]), color));
      }
    }
  }
}

namespace {
// How far the document's own geometry gets from the world origin. The
// bounding box behind this is an OCC pass per body (BRepBndLib, no
// triangulation), and reference geometry asks for it every frame the planes
// are up, so the answer is cached against the document's version.
float DocumentReach(AppState& state) {
  if (const Document* doc = state.document.get()) {
    if (state.sceneReachAsm == nullptr && doc == state.sceneReachDoc &&
        doc->Version() == state.sceneReachVersion)
      return state.sceneReach;
    float reach = 0.0f;
    for (const auto& body : doc->GetBodies()) {
      glm::dvec3 mn, mx;
      BodyBounds(body, mn, mx);
      for (int i = 0; i < 3; i++)
        reach =
            std::max({reach, float(std::abs(mn[i])), float(std::abs(mx[i]))});
    }
    state.sceneReachDoc = doc;
    state.sceneReachAsm = nullptr;
    state.sceneReachVersion = doc->Version();
    state.sceneReach = reach;
    return reach;
  }
  if (const AssemblyDocument* asmDoc = state.assembly.get()) {
    const bool showRef = EffectiveShowReferenceGeometry(state);
    if (asmDoc == state.sceneReachAsm &&
        asmDoc->Version() == state.sceneReachVersion &&
        showRef == state.sceneReachShowRef)
      return state.sceneReach;
    float reach = 0.0f;
    for (const assembly::FlatInstance& inst : FlattenActiveAssembly(state)) {
      if (!inst.visible || inst.part == nullptr)
        continue;
      if (inst.part->IsReference() && !showRef)
        continue;
      for (const Body& body : inst.part->GetBodies()) {
        if (body.reference && !inst.part->IsReference())
          continue;
        glm::dvec3 mn, mx;
        BodyBounds(body, mn, mx);
        for (int c = 0; c < 8; c++) {
          const glm::dvec3 corner((c & 1) ? mx.x : mn.x, (c & 2) ? mx.y : mn.y,
                                  (c & 4) ? mx.z : mn.z);
          const glm::dvec3 w = glm::dvec3(inst.world * glm::dvec4(corner, 1.0));
          for (int i = 0; i < 3; i++)
            reach = std::max(reach, float(std::abs(w[i])));
        }
      }
      if (inst.part->IsReference()) {
        for (size_t i = 0; i < inst.part->FeatureCount(); i++) {
          if (inst.part->EffectiveSuppressed(i))
            continue;
          const auto* fr =
              dynamic_cast<const FrameFeature*>(inst.part->GetFeature(i));
          if (!fr || !fr->GetError().empty())
            continue;
          glm::dmat4 fm = datumframe::Matrix(*fr);
          if (inst.mirrored)
            fm = hand::MirroredFrame(fm);
          const glm::dvec3 o = glm::dvec3((inst.world * fm)[3]);
          for (int k = 0; k < 3; k++)
            reach = std::max(reach, float(std::abs(o[k])));
        }
      }
    }
    state.sceneReachDoc = nullptr;
    state.sceneReachAsm = asmDoc;
    state.sceneReachVersion = asmDoc->Version();
    state.sceneReachShowRef = showRef;
    state.sceneReach = reach;
    return reach;
  }
  return 0.0f;
}

// The next 1-2-5 step at or above `raw` — the decade ladder a ruler uses, so
// a cell is always a number you can count in.
float NiceStep(float raw) {
  const float mag =
      std::pow(10.0f, std::floor(std::log10(std::max(raw, 1e-4f))));
  const float n = raw / mag;
  return mag * (n <= 1.0f ? 1.0f : n <= 2.0f ? 2.0f : n <= 5.0f ? 5.0f : 10.0f);
}
} // namespace

float ScenePlaneHalfExtent(AppState& state) {
  // Just past the geometry: a plane you sketch on wants to reach the part's
  // silhouette, not stop inside it.
  return std::max(kDefaultPlaneHalfExtent, 1.1f * DocumentReach(state));
}

SketchGridMetrics SketchGridFor(AppState& state, const SketchFeature& sketch) {
  float reach = 0.0f;
  for (const sketch::Entity& e : sketch.entities)
    for (const glm::vec2& p : sketch::TessellateEntity(e))
      reach = std::max({reach, std::abs(p.x), std::abs(p.y)});
  SketchGridMetrics g;
  g.half = std::max({kSketchBackgroundHalfExtent, 1.25f * reach,
                     ScenePlaneHalfExtent(state)});
  // ~50 cells from the origin out, whatever the scale: the 50 mm default
  // background keeps exactly its old 1 mm cells.
  g.step = NiceStep(g.half / 50.0f);
  return g;
}

// Builds translucent quads for the three default planes (Front/Top/Right),
// tinted by axis; the hovered plane (0/1/2, -1 = none) is brighter.
std::vector<LineVertex3D> BuildPlaneQuads(bool show, int hoveredPlane,
                                          float half) {
  std::vector<LineVertex3D> quads;
  if (!show)
    return quads;

  const float s = half;
  struct PlaneDef {
    glm::vec3 u, v;
    glm::vec3 color;
  };
  const PlaneDef defs[3] = {
      {{1, 0, 0}, {0, 1, 0}, {0.35f, 0.45f, 0.75f}}, // XY (Top)
      {{1, 0, 0}, {0, 0, 1}, {0.40f, 0.65f, 0.45f}}, // XZ (Front)
      {{0, 1, 0}, {0, 0, 1}, {0.70f, 0.40f, 0.42f}}, // YZ (Right)
  };
  for (int i = 0; i < 3; i++) {
    glm::vec3 color = defs[i].color * (i == hoveredPlane ? 2.0f : 1.0f);
    glm::vec3 a = -defs[i].u * s - defs[i].v * s;
    glm::vec3 b = defs[i].u * s - defs[i].v * s;
    glm::vec3 c = defs[i].u * s + defs[i].v * s;
    glm::vec3 d = -defs[i].u * s + defs[i].v * s;
    for (const glm::vec3& p : {a, b, c, a, c, d}) {
      quads.push_back(LineVertex(p, color));
    }
  }
  return quads;
}

void AppendPlaneQuad(const SketchPlane& plane, const glm::vec3& color,
                     float half, std::vector<LineVertex3D>& quads) {
  const glm::vec3 o = plane.GetOrigin();
  const glm::vec3 u = glm::vec3(plane.GetUAxis()) * half;
  const glm::vec3 v = glm::vec3(plane.GetVAxis()) * half;
  glm::vec3 a = o - u - v, b = o + u - v, c = o + u + v, d = o - u + v;
  for (const glm::vec3& p : {a, b, c, a, c, d}) {
    quads.push_back(LineVertex(p, color));
  }
}

std::array<SketchGridLevel, 3> SketchGridLevels(float step, float pixelsPerMm) {
  // Under kGonePx apart a level is not drawn; from there it strengthens
  // to kFullAlpha at kFullPx. The root makes a level readable soon after it
  // appears while leaving the coarser one above it clearly stronger.
  constexpr float kGonePx = 6.0f, kFullPx = 100.0f, kFullAlpha = 0.55f;
  std::array<SketchGridLevel, 3> levels;
  float s = step;
  for (SketchGridLevel& level : levels) {
    const float t = std::clamp(
        (s * pixelsPerMm - kGonePx) / (kFullPx - kGonePx), 0.0f, 1.0f);
    level = {s, kFullAlpha * std::sqrt(t)};
    s *= 5.0f;
  }
  return levels;
}

float SketchPlanePixelsPerMm(AppState& state, const SketchPlane& plane) {
  if (!state.camera)
    return 0.0f;
  // The point of the plane under what the view looks at: the sketch's own
  // origin can be off screen, where a perspective view's scale is another.
  const glm::dvec3 o = plane.GetOrigin();
  const glm::dvec3 u = plane.GetUAxis(), v = plane.GetVAxis();
  const glm::dvec3 d = glm::dvec3(state.camera->GetTarget()) - o;
  const glm::dvec3 at = o + u * glm::dot(d, u) + v * glm::dot(d, v);
  const glm::vec2 s0 = WorldToScreen(state, glm::vec3(at));
  return std::max(glm::length(WorldToScreen(state, glm::vec3(at + u)) - s0),
                  glm::length(WorldToScreen(state, glm::vec3(at + v)) - s0));
}

void AppendSketchGrid(const SketchPlane& plane,
                      const SketchGridMetrics& metrics, float pixelsPerMm,
                      std::vector<LineVertex3D>& axes,
                      std::vector<LineVertex3D>& grid,
                      std::vector<SketchGridBatch>& batches) {
  const float step = metrics.step;
  const int half =
      std::max(1, static_cast<int>(std::lround(metrics.half / step)));
  // One colour for every level: blended, it lightens the dark background
  // and darkens a light face, each by a little.
  const glm::vec3 color(0.50f, 0.57f, 0.70f);
  const glm::vec3 uAxisColor(0.85f, 0.40f, 0.42f); // red = U (like X)
  const glm::vec3 vAxisColor(0.45f, 0.80f, 0.50f); // green = V (like Y)

  auto world = [&](float u, float v) {
    return plane.PlaneToWorld(glm::vec2(u, v));
  };
  const float extent = half * step;
  axes.push_back(LineVertex(world(0, -extent), vAxisColor));
  axes.push_back(LineVertex(world(0, extent), vAxisColor));
  axes.push_back(LineVertex(world(-extent, 0), uAxisColor));
  axes.push_back(LineVertex(world(extent, 0), uAxisColor));

  // A line belongs to the coarsest level it lies on. The border is drawn
  // with the coarsest, so the sheet has an edge at every zoom.
  const auto levels = SketchGridLevels(step, pixelsPerMm);
  for (size_t k = 0; k < levels.size(); k++) {
    if (levels[k].alpha < 0.02f)
      continue;
    const size_t before = grid.size();
    for (int i = -half; i <= half; i++) {
      const bool border = i == -half || i == half;
      const size_t level = border || i % 25 == 0 ? 2 : i % 5 == 0 ? 1 : 0;
      if (i == 0 || level != k)
        continue;
      const float t = i * step;
      grid.push_back(LineVertex(world(t, -extent), color));
      grid.push_back(LineVertex(world(t, extent), color));
      grid.push_back(LineVertex(world(-extent, t), color));
      grid.push_back(LineVertex(world(extent, t), color));
    }
    if (grid.size() > before)
      batches.push_back(
          {static_cast<uint32_t>(grid.size() - before), levels[k].alpha});
  }
}

void AppendOriginGizmo(const AppState& state,
                       std::vector<LineVertex3D>& lines) {
  // 0.065 of the orbit distance is the 1.5 mm arrow the empty workspace has
  // always drawn (it opens at ~22 mm out), and it stays that arrow on a part
  // a thousand times the size.
  const float L = state.camera
                      ? std::max(0.065f * state.camera->ViewDistance(), 0.1f)
                      : 1.5f;
  const float h = L * 0.147f; // arrowhead, in the same proportion as before
  struct Axis {
    glm::vec3 dir, side, color;
  };
  const Axis axes[3] = {
      {{1, 0, 0}, {0, 1, 0}, {0.90f, 0.32f, 0.32f}}, // X red
      {{0, 1, 0}, {1, 0, 0}, {0.35f, 0.82f, 0.38f}}, // Y green
      {{0, 0, 1}, {1, 0, 0}, {0.38f, 0.55f, 0.95f}}, // Z blue
  };
  for (const Axis& a : axes) {
    const glm::vec3 tip = a.dir * L;
    lines.push_back(LineVertex(glm::vec3(0.0f), a.color));
    lines.push_back(LineVertex(tip, a.color));
    // Two-line arrowhead in the axis/side plane
    lines.push_back(LineVertex(tip, a.color));
    lines.push_back(LineVertex(tip - a.dir * h + a.side * h, a.color));
    lines.push_back(LineVertex(tip, a.color));
    lines.push_back(LineVertex(tip - a.dir * h - a.side * h, a.color));
  }
}

void AppendCogMarker(const AppState& state, std::vector<LineVertex3D>& lines) {
  if (!state.showCog)
    return;
  // A small screen-stable 3-axis cross at the center of mass. Drawn in the
  // no-depth gizmo channel so it stays visible inside solid geometry.
  const float L = state.camera
                      ? std::max(0.05f * state.camera->ViewDistance(), 0.1f)
                      : 1.0f;
  const glm::vec3 c = state.cogWorld;
  const glm::vec3 col(0.98f, 0.80f, 0.20f); // amber, distinct from the axes
  const glm::vec3 ax[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  for (const glm::vec3& a : ax) {
    lines.push_back(LineVertex(c - a * L, col));
    lines.push_back(LineVertex(c + a * L, col));
  }
}

void AppendMassItemMarkers(AppState& state, std::vector<LineVertex3D>& lines) {
  if (!state.assembly || state.assembly->GetMassItems().empty())
    return;
  // Where each stands, walked again only when the assembly changes.
  static const AssemblyDocument* cachedFor = nullptr;
  static uint64_t cachedVersion = ~0ull, cachedStamp = ~0ull;
  static std::vector<glm::vec3> at;
  const AssemblyDocument& a = *state.assembly;
  if (cachedFor != &a || cachedVersion != a.Version() ||
      cachedStamp != a.SaveStamp()) {
    cachedFor = &a;
    cachedVersion = a.Version();
    cachedStamp = a.SaveStamp();
    at.clear();
    const std::vector<assembly::FlatInstance> flat =
        FlattenActiveAssembly(state);
    for (const MassItem& item : a.GetMassItems())
      if (const auto w = assembly::MassItemWorld(item, flat))
        at.push_back(glm::vec3(*w));
  }
  const float L = state.camera
                      ? std::max(0.03f * state.camera->ViewDistance(), 0.1f)
                      : 1.0f;
  const glm::vec3 col(0.80f, 0.45f, 0.95f); // violet, beside the amber CoG
  const glm::vec3 ax[3] = {{L, 0, 0}, {0, L, 0}, {0, 0, L}};
  for (const glm::vec3& c : at)
    for (int i = 0; i < 3; i++)
      for (int k = i + 1; k < 3; k++)
        for (const float s1 : {1.0f, -1.0f}) {
          // An octahedron's edges: each pair of axis tips joined.
          lines.push_back(LineVertex(c + ax[i], col));
          lines.push_back(LineVertex(c + s1 * ax[k], col));
          lines.push_back(LineVertex(c - ax[i], col));
          lines.push_back(LineVertex(c + s1 * ax[k], col));
        }
}

// Whether datum quads should render this frame. Unlike base planes, datums are
// user-created reference geometry, so they follow showPlanes but do NOT
// auto-hide once bodies exist; always shown while picking a plane.
bool DatumPlanesVisible(const AppState& state) {
  return state.sketchEdit.pickingPlane || state.sketchEdit.IsEditing() ||
         state.showPlanes;
}

void AppendDatumPlaneQuads(AppState& state, std::vector<LineVertex3D>& quads) {
  if (!state.document || !DatumPlanesVisible(state))
    return;
  const glm::vec3 kDatumTint(0.85f, 0.62f, 0.28f); // amber, distinct from bases
  const float half = DatumHalfExtent(state);
  for (size_t i = 0; i < state.document->FeatureCount(); i++) {
    auto* dp = dynamic_cast<DatumPlaneFeature*>(state.document->GetFeature(i));
    if (!dp)
      continue;
    const bool emphasized = dp->GetId() == state.sketchEdit.hoveredDatumId ||
                            dp->GetId() == state.pendingFeatureId ||
                            dp->GetId() == SelectedFeatureId(state);
    // Over the part, not round the world origin: a plane offset clear of a
    // part built away from the origin was drawn where the part is not.
    const SketchPlane plane = dp->OutputPlane();
    const SketchPlane over(DatumQuadCentre(state, *dp, i), plane.GetNormal(),
                           plane.GetUAxis());
    AppendPlaneQuad(over, kDatumTint * (emphasized ? 1.8f : 1.0f), half, quads);
  }
}

void AppendDatumAxisLines(AppState& state, std::vector<LineVertex3D>& lines) {
  if (!state.document || !DatumPlanesVisible(state))
    return;
  const glm::vec3 kAxisTint(0.90f, 0.75f, 0.35f); // brighter amber than planes
  const float half = DatumHalfExtent(state);      // half the drawn length
  for (size_t i = 0; i < state.document->FeatureCount(); i++) {
    auto* da = dynamic_cast<DatumAxisFeature*>(state.document->GetFeature(i));
    if (!da)
      continue;
    const bool emphasized = da->GetId() == state.pendingFeatureId ||
                            da->GetId() == SelectedFeatureId(state);
    const glm::vec3 c = kAxisTint * (emphasized ? 1.4f : 1.0f);
    const glm::vec3 o = da->Origin();
    const glm::vec3 d = da->Direction();
    lines.push_back(LineVertex(o - d * half, c));
    lines.push_back(LineVertex(o + d * half, c));
  }
}

float DatumHalfExtent(AppState& state) {
  // A datum has always been the smaller, secondary reference (3 against a
  // base plane's 8); the ratio stays now that both are derived.
  return (3.0f / kDefaultPlaneHalfExtent) * ScenePlaneHalfExtent(state);
}

glm::dvec3 DatumQuadCentre(AppState& state, const DatumPlaneFeature& datum,
                           size_t index) {
  const SketchPlane plane = datum.OutputPlane();
  const glm::dvec3 o = plane.GetOrigin();
  if (!state.document)
    return o;
  // The bodies BEFORE the datum: what it was placed against. Not the
  // document's whole, which would move the quad whenever anything later is
  // suppressed or edited.
  if (index == 0)
    return o;
  const std::vector<Body>* before =
      state.document->CachedBodiesAfter(index - 1);
  if (before == nullptr)
    return o;
  glm::dvec3 lo(DBL_MAX), hi(-DBL_MAX);
  bool any = false;
  for (const Body& b : *before) {
    if (!b.shape.IsValid())
      continue;
    glm::dvec3 bmin, bmax;
    BodyBounds(b, bmin, bmax); // memoized on the shape
    lo = glm::min(lo, bmin);
    hi = glm::max(hi, bmax);
    any = true;
  }
  if (!any)
    return o;
  const glm::dvec3 n = plane.GetNormal();
  const glm::dvec3 c = 0.5 * (lo + hi);
  return c - n * glm::dot(c - o, n);
}

float FrameTriadLength(AppState& state) {
  // Half a datum's half-extent: a triad is a point of reference, not a
  // surface, so it reads smaller -- and it scales with the scene the way
  // the datums do.
  return 0.5f * DatumHalfExtent(state);
}

// A hole pattern (docs/modeling/holes-and-threads.md#in-the-gui): a centre
// mark and a short axis out of the part per hole, and its joint frame's
// triad -- the joint's layout, drawn whether or not datums are shown.
static void AppendHolePatternLines(AppState& state,
                                   std::vector<LineVertex3D>& lines) {
  const float len = FrameTriadLength(state);
  for (size_t i = 0; i < state.document->FeatureCount(); i++) {
    auto* hp = dynamic_cast<HolePatternFeature*>(state.document->GetFeature(i));
    if (!hp || !hp->GetError().empty() || hp->IsSuppressed())
      continue;
    const bool emphasized = hp->GetId() == state.pendingFeatureId ||
                            hp->GetId() == state.pendingCompanionId ||
                            hp->GetId() == SelectedFeatureId(state);
    const float k = emphasized ? 1.4f : 1.0f;
    const glm::dmat4& m = hp->JointFrame();
    const glm::vec3 x(m[0]), y(m[1]), z(m[2]), o(m[3]);
    const glm::vec3 tints[3] = {glm::vec3(0.90f, 0.30f, 0.30f),
                                glm::vec3(0.35f, 0.85f, 0.35f),
                                glm::vec3(0.35f, 0.55f, 1.00f)};
    const glm::vec3 axes[3] = {x, y, z};
    for (int a = 0; a < 3; a++) {
      lines.push_back(LineVertex(o, tints[a] * k));
      lines.push_back(LineVertex(o + axes[a] * len, tints[a] * k));
    }
    const glm::vec3 mark = glm::vec3(1.0f, 0.75f, 0.30f) * k;
    const float r = 0.25f * len;
    for (const PatternHole& h : hp->Holes()) {
      const glm::vec3 c(h.position);
      lines.push_back(LineVertex(c - x * r, mark));
      lines.push_back(LineVertex(c + x * r, mark));
      lines.push_back(LineVertex(c - y * r, mark));
      lines.push_back(LineVertex(c + y * r, mark));
      lines.push_back(LineVertex(c - z * r, mark));
      lines.push_back(LineVertex(c + z * (2.0f * r), mark));
    }
  }
}

glm::dvec3 FramePreviewDeltaFor(const AppState& state, uint64_t occId,
                                const std::vector<uint64_t>& innerPath,
                                uint64_t frameId) {
  const auto& g = state.gizmoDrag;
  if (!g.active || g.frameId == 0 || g.frameId != frameId ||
      g.frameOccId != occId || g.frameInnerPath != innerPath)
    return glm::dvec3(0.0);
  return g.framePreviewDelta;
}

std::vector<FrameTriadInfo> VisibleFrameTriads(AppState& state) {
  std::vector<FrameTriadInfo> out;
  if (state.document) {
    if (!DatumPlanesVisible(state))
      return out;
    const uint64_t selId = SelectedFeatureId(state);
    for (size_t i = 0; i < state.document->FeatureCount(); i++) {
      const auto* fr =
          dynamic_cast<const FrameFeature*>(state.document->GetFeature(i));
      if (!fr || !fr->GetError().empty())
        continue;
      const glm::dvec3 delta = FramePreviewDeltaFor(state, 0, {}, fr->GetId());
      glm::dmat4 m = datumframe::Matrix(*fr);
      m[3] = glm::dvec4(glm::dvec3(m[3]) + delta, 1.0);
      const bool hovered = state.pick.hoverFrameOcc == 0 &&
                           state.pick.hoverFrameId == fr->GetId();
      FrameTriadInfo info;
      info.frameId = fr->GetId();
      info.doc = state.document.get();
      info.worldFrame = m;
      info.emphasized = hovered || fr->GetId() == state.pendingFeatureId ||
                        fr->GetId() == selId;
      out.push_back(std::move(info));
    }
    // The Frames its Template instances publish
    // (docs/modeling/templates.md#published-frames): hovered and picked as
    // the part's own are. An instance off or in error publishes none.
    for (size_t i = 0; i < state.document->FeatureCount(); i++) {
      const auto* t =
          dynamic_cast<const TemplateFeature*>(state.document->GetFeature(i));
      if (t == nullptr || state.document->EffectiveSuppressed(i))
        continue;
      for (const FrameFeature* fr : t->PublishedFrames()) {
        if (!fr->GetError().empty())
          continue;
        FrameTriadInfo info;
        info.frameId = fr->GetId();
        info.doc = state.document.get();
        info.worldFrame = datumframe::Matrix(*fr);
        info.emphasized = (state.pick.hoverFrameOcc == 0 &&
                           state.pick.hoverFrameId == fr->GetId()) ||
                          fr->GetId() == selId;
        out.push_back(std::move(info));
      }
    }
    return out;
  }
  if (!state.assembly)
    return out;
  const bool showRef = EffectiveShowReferenceGeometry(state);
  // Memoize the subset of placed reference-part instances against the
  // assembly and slot document versions: assemblies with hundreds of parts and
  // zero reference parts (like the FS car) otherwise pay a full tree flatten
  // multiple times every frame during draw and hover picking. The memo keeps
  // WHICH instances, never their documents: an instance placed in a
  // configuration the part does not have active reads a configured copy
  // (state.configuredSources), which an edit to that configuration replaces
  // without moving any version here, so each one is resolved again below.
  struct RefInstancesMemo {
    uint64_t projectGeneration = 0;
    const AssemblyDocument* asmDoc = nullptr;
    uint64_t stamp = ~0ull;
    std::vector<assembly::FlatInstance> refs;
    // Each one's root placement when it was flattened: a drag moves the
    // root without moving any version above, and the triads follow it
    // live (the leaf's world is rebased on the root's matrix now).
    std::vector<glm::dmat4> rootAt;
  };
  static RefInstancesMemo s_refMemo;
  uint64_t refStamp = state.assembly->Version() * 0x9E3779B97F4A7C15ull + 1;
  for (size_t i = 0; i < state.parts.size(); i++) {
    uint64_t s = 0;
    if (const Document* d = SlotDoc(state, i))
      s = (((d->Version() * 0x9E3779B97F4A7C15ull) ^ d->InstanceId() ^
            (d->ConfigurationsRevision() << 32))
           << 1) |
          (d->IsReference() ? 1ull : 0ull);
    else if (const AssemblyDocument* a = SlotAssembly(state, i))
      s = a->Version() * 37ull + 1;
    refStamp = (refStamp * 1099511628211ull) ^ (s + state.parts[i].id);
  }
  if (s_refMemo.projectGeneration != state.projectGeneration ||
      s_refMemo.asmDoc != state.assembly.get() || s_refMemo.stamp != refStamp) {
    s_refMemo.projectGeneration = state.projectGeneration;
    s_refMemo.asmDoc = state.assembly.get();
    s_refMemo.stamp = refStamp;
    s_refMemo.refs.clear();
    s_refMemo.rootAt.clear();
    for (assembly::FlatInstance& inst : FlattenActiveAssembly(state)) {
      if (inst.visible && inst.part != nullptr && inst.part->IsReference()) {
        inst.part = nullptr; // resolved where it is read: see above
        const Occurrence* root =
            state.assembly->FindById(inst.rootOccurrenceId);
        s_refMemo.rootAt.push_back(root ? OccurrenceMatrix(*root)
                                        : glm::dmat4(1.0));
        s_refMemo.refs.push_back(std::move(inst));
      }
    }
  }
  const assembly::PartResolver resolve = PartResolverFor(state);
  for (size_t k = 0; showRef && k < s_refMemo.refs.size(); k++) {
    const assembly::FlatInstance& inst = s_refMemo.refs[k];
    const Occurrence* rootOcc = state.assembly->FindById(inst.rootOccurrenceId);
    if (rootOcc == nullptr)
      continue;
    const glm::dmat4 rootNow = OccurrenceMatrix(*rootOcc);
    const glm::dmat4 world =
        rootNow == s_refMemo.rootAt[k]
            ? inst.world
            : rootNow * glm::inverse(s_refMemo.rootAt[k]) * inst.world;
    const Document* part = resolve(inst.partId, inst.configurationId);
    if (part != nullptr && inst.mirrored)
      part = &part->Mirrored();
    if (part == nullptr || !part->IsReference())
      continue;
    const glm::dmat4 leafWorld =
        DrawnLeafWorld(state, *rootOcc, world, inst.innerIds);
    const bool selectedOcc = state.selection.Has(
        SelectionItem{SelectionItem::Kind::Occurrence, inst.rootOccurrenceId});
    // The part's own Frames, and those its Template instances publish
    // (docs/modeling/templates.md#published-frames).
    std::vector<const FrameFeature*> frames;
    for (size_t i = 0; i < part->FeatureCount(); i++) {
      if (part->EffectiveSuppressed(i))
        continue;
      if (const auto* fr =
              dynamic_cast<const FrameFeature*>(part->GetFeature(i)))
        frames.push_back(fr);
      else if (const auto* t =
                   dynamic_cast<const TemplateFeature*>(part->GetFeature(i)))
        for (const FrameFeature* p : t->PublishedFrames())
          frames.push_back(p);
    }
    for (const FrameFeature* fr : frames) {
      if (!fr->GetError().empty())
        continue;
      const glm::dvec3 delta = FramePreviewDeltaFor(
          state, inst.rootOccurrenceId, inst.innerIds, fr->GetId());
      glm::dmat4 frameM = datumframe::Matrix(*fr);
      frameM[3] = glm::dvec4(glm::dvec3(frameM[3]) + delta, 1.0);
      if (inst.mirrored)
        frameM = hand::MirroredFrame(frameM);
      SelectionItem selRef{SelectionItem::Kind::RefFrame, inst.rootOccurrenceId,
                           ElementRef{fr->GetId(), ""}};
      selRef.innerPath = inst.innerIds;
      const bool selectedRef = state.selection.Has(selRef);
      const bool hoveredRef =
          state.pick.hoverFrameOcc == inst.rootOccurrenceId &&
          state.pick.hoverFrameId == fr->GetId() &&
          state.pick.hoverFrameInnerPath == inst.innerIds;
      FrameTriadInfo info;
      info.occurrenceId = inst.rootOccurrenceId;
      info.innerPath = inst.innerIds;
      info.frameId = fr->GetId();
      info.partId = inst.partId;
      info.configurationId = inst.configurationId;
      info.doc = part;
      info.mirrored = inst.mirrored;
      info.leafWorld = leafWorld;
      info.worldFrame = leafWorld * frameM;
      info.emphasized = selectedOcc || selectedRef || hoveredRef;
      out.push_back(std::move(info));
    }
  }
  // While the mate tool picks, a Frame of any placed part is a connector
  // (docs/assemblies/README.md#gui): its own and
  // those its Template instances publish. A car has a hundred, so a triad is
  // drawn -- and offered -- only while the cursor is near it, as the Route
  // command's ports are. Listed once per document state, as above.
  if (state.mateTool.active && state.camera && ImGui::IsMousePosValid() &&
      state.viewportSize.y > 0.0f) {
    struct MateFramesMemo {
      uint64_t projectGeneration = 0;
      const AssemblyDocument* asmDoc = nullptr;
      uint64_t stamp = ~0ull;
      bool showRef = false;
      struct Row {
        FrameTriadInfo info; // doc not kept: see the memo above
        glm::dmat4 frameM{1.0};
        glm::dmat4 rootAt{1.0};
      };
      std::vector<Row> rows;
    };
    static MateFramesMemo s_mate;
    if (s_mate.projectGeneration != state.projectGeneration ||
        s_mate.asmDoc != state.assembly.get() || s_mate.stamp != refStamp ||
        s_mate.showRef != showRef) {
      s_mate.projectGeneration = state.projectGeneration;
      s_mate.asmDoc = state.assembly.get();
      s_mate.stamp = refStamp;
      s_mate.showRef = showRef;
      s_mate.rows.clear();
      for (const assembly::FlatInstance& inst : FlattenActiveAssembly(state)) {
        if (!inst.visible || inst.part == nullptr ||
            inst.part->AssemblyOutput() ||
            (showRef && inst.part->IsReference())) // listed above
          continue;
        const Occurrence* root =
            state.assembly->FindById(inst.rootOccurrenceId);
        if (root == nullptr ||
            state.assembly->OccurrenceSuppressed(inst.rootOccurrenceId))
          continue;
        for (const Feature* f : datumframe::Frames(*inst.part)) {
          if (!f->GetError().empty())
            continue;
          MateFramesMemo::Row row;
          row.info.occurrenceId = inst.rootOccurrenceId;
          row.info.innerPath = inst.innerIds;
          row.info.frameId = f->GetId();
          row.info.partId = inst.partId;
          row.info.configurationId = inst.configurationId;
          row.info.mirrored = inst.mirrored;
          row.info.leafWorld = inst.world;
          row.info.label = (inst.path.empty() ? root->name : inst.path) + ": " +
                           datumframe::DisplayName(*inst.part, f->GetId());
          row.frameM = datumframe::Matrix(*f);
          if (inst.mirrored)
            row.frameM = hand::MirroredFrame(row.frameM);
          row.rootAt = OccurrenceMatrix(*root);
          s_mate.rows.push_back(std::move(row));
        }
      }
    }
    const glm::vec2 mouse(ImGui::GetIO().MousePos.x, ImGui::GetIO().MousePos.y);
    const glm::vec3 eye = state.camera->GetPosition();
    const glm::vec3 forward = state.camera->GetForward();
    const float len = FrameTriadLength(state);
    const float slack = 1.0f * ImGui::GetFontSize();
    for (const MateFramesMemo::Row& row : s_mate.rows) {
      const Occurrence* root = state.assembly->FindById(row.info.occurrenceId);
      if (root == nullptr)
        continue;
      const glm::dmat4 rootNow = OccurrenceMatrix(*root);
      const glm::dmat4 world =
          rootNow == row.rootAt
              ? row.info.leafWorld
              : rootNow * glm::inverse(row.rootAt) * row.info.leafWorld;
      const glm::dmat4 m = world * row.frameM;
      const glm::vec3 o(m[3]);
      if (glm::dot(o - eye, forward) <= 0.0f)
        continue; // behind the camera
      // Near: within the triad's own length on screen, and a little.
      const glm::vec2 at = WorldToScreen(state, o);
      float reach = 0.0f;
      for (int a = 0; a < 3; a++) {
        const glm::vec3 tip =
            o + glm::normalize(glm::vec3(glm::dvec3(m[a]))) * len;
        reach = std::max(reach, glm::length(WorldToScreen(state, tip) - at));
      }
      if (glm::length(at - mouse) > reach + slack)
        continue;
      FrameTriadInfo info = row.info;
      info.leafWorld = world;
      info.worldFrame = m;
      info.emphasized = state.pick.hoverFrameOcc == info.occurrenceId &&
                        state.pick.hoverFrameId == info.frameId &&
                        state.pick.hoverFrameInnerPath == info.innerPath;
      out.push_back(std::move(info));
    }
  }
  return out;
}

std::string FrameTriadLabel(AppState& state, const FrameTriadInfo& t) {
  if (!t.label.empty())
    return t.label;
  if (t.doc == nullptr)
    return {};
  const std::string name = datumframe::DisplayName(*t.doc, t.frameId);
  if (t.occurrenceId == 0 || !state.assembly)
    return name;
  const Occurrence* occ = state.assembly->FindById(t.occurrenceId);
  return (occ != nullptr ? occ->name + ": " : std::string()) + name;
}

void AppendFrameLines(AppState& state, std::vector<LineVertex3D>& lines) {
  const glm::vec3 tints[3] = {glm::vec3(0.90f, 0.30f, 0.30f),
                              glm::vec3(0.35f, 0.85f, 0.35f),
                              glm::vec3(0.35f, 0.55f, 1.00f)};
  if (state.document)
    AppendHolePatternLines(state, lines);
  const std::vector<FrameTriadInfo> triads = VisibleFrameTriads(state);
  if (triads.empty())
    return;
  const float len = FrameTriadLength(state);
  for (const FrameTriadInfo& t : triads) {
    const float k = t.emphasized ? 1.4f : 1.0f;
    const glm::vec3 o(t.worldFrame[3]);
    const glm::vec3 axes[3] = {glm::vec3(t.worldFrame[0]),
                               glm::vec3(t.worldFrame[1]),
                               glm::vec3(t.worldFrame[2])};
    for (int a = 0; a < 3; a++) {
      lines.push_back(LineVertex(o, tints[a] * k));
      lines.push_back(LineVertex(o + axes[a] * len, tints[a] * k));
    }
  }
}

void AppendCurve3DLines(AppState& state, std::vector<LineVertex3D>& lines) {
  if (!state.document)
    return;
  const glm::vec3 kCurveTint(0.45f, 0.85f, 1.0f); // cyan, distinct from datums
  // A curve another feature is BUILT FROM is construction, not result. Drawn
  // regardless, six helices swept into a barley twist stayed on screen over
  // the part they had already become -- and ran far past it, because each
  // one starts a fraction of a pitch early to phase the flute it cuts. The
  // same auto-hide a plane gets once the part has geometry, for the same
  // reason: the thing you are looking at is the part.
  //
  // `VisitFeatureRefs` IS the dependency graph (it is pure virtual, and
  // test_conventions fails a feature that does not implement it), so this
  // cannot drift out of step with what actually consumes a curve.
  std::set<uint64_t> consumed;
  for (size_t i = 0; i < state.document->FeatureCount(); i++)
    state.document->GetFeature(i)->VisitFeatureRefs(
        [&consumed](uint64_t id) { consumed.insert(id); });
  for (size_t i = 0; i < state.document->FeatureCount(); i++) {
    auto* cv = dynamic_cast<CurveFeature*>(state.document->GetFeature(i));
    if (!cv)
      continue;
    // ...unless it is the one being worked on, which is the whole reason to
    // be able to see a curve at all.
    if (consumed.count(cv->GetId()) != 0 &&
        cv->GetId() != state.pendingFeatureId &&
        cv->GetId() != SelectedFeatureId(state))
      continue;
    const auto& poly = cv->Polyline();
    if (poly.size() < 2)
      continue;
    const bool emphasized = cv->GetId() == state.pendingFeatureId ||
                            cv->GetId() == SelectedFeatureId(state);
    const glm::vec3 c = kCurveTint * (emphasized ? 1.3f : 1.0f);
    for (size_t k = 1; k < poly.size(); k++) {
      lines.push_back(LineVertex(poly[k - 1], c));
      lines.push_back(LineVertex(poly[k], c));
    }
  }
}

bool EffectivePlaneVisibility(const AppState& state) {
  if (state.sketchEdit.pickingPlane || state.sketchEdit.IsEditing())
    return true;
  const bool hasBodies = state.document && !state.document->GetBodies().empty();
  return state.showPlanes && !hasBodies; // auto-hide once the part has geometry
}

uint64_t SightOverlayStamp(AppState& state) {
  uint64_t h = 14695981039346656037ULL;
  const auto mix = [&h](uint64_t v) {
    h ^= v;
    h *= 1099511628211ULL;
  };
  if (state.assembly) {
    mix(reinterpret_cast<uintptr_t>(state.assembly.get()));
    mix(state.assembly->Version());
  }
  for (size_t i = 0; i < state.parts.size(); i++) {
    mix(state.parts[i].id);
    if (state.parts[i].kind == DocKind::Part) {
      if (const Document* d = SlotDoc(state, i)) {
        mix(d->InstanceId());
        mix(PartStamp(*d));
      }
    } else if (state.parts[i].kind == DocKind::Assembly) {
      if (const AssemblyDocument* a = SlotAssembly(state, i)) {
        mix(reinterpret_cast<uintptr_t>(a));
        mix(a->Version());
      }
    }
  }
  return h;
}

void DropStaleSightOverlay(AppState& state) {
  AppState::SightOverlayState& o = state.sightOverlay;
  if (o.lines.empty() && o.blockerChains.empty())
    return;
  if (o.stamp != SightOverlayStamp(state))
    o = {};
}

void AppendSightOverlay(AppState& state, std::vector<PrimVertex>& out) {
  DropStaleSightOverlay(state);
  if (!state.assembly || state.sightOverlay.lines.empty())
    return;
  if (state.activePart < 0 ||
      static_cast<size_t>(state.activePart) >= state.parts.size() ||
      state.parts[state.activePart].id != state.sightOverlay.assemblyId)
    return;
  constexpr glm::vec4 kBlocked{0.95f, 0.20f, 0.20f, 0.95f};
  constexpr glm::vec4 kBlockedTail{0.95f, 0.20f, 0.20f, 0.45f};
  constexpr glm::vec4 kHitDot{1.00f, 0.30f, 0.20f, 1.00f};
  for (const AppState::SightOverlayState::Line& l : state.sightOverlay.lines) {
    if (l.blocked && l.hit) {
      AppendPrimLine(l.from, *l.hit, 2.4f, kBlocked, out);
      AppendPrimLine(*l.hit, l.to, 1.8f, kBlockedTail, out);
      AppendPrimDot(*l.hit, 4.2f, kHitDot, out);
    } else {
      AppendPrimLine(l.from, l.to, 2.4f, kBlocked, out);
    }
    AppendPrimDot(l.from, 2.6f, kBlocked, out);
    AppendPrimDot(l.to, 2.6f, kBlocked, out);
  }
}

} // namespace ui
