// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/ViewActions.h"
#include "ui/DocumentSlots.h" // SimSubjectBodies (a simulation tab)
#include "ui/RendererSync.h"

#include "core/Units.h"
#include "ui/AppActionsInternal.h" // SharedBody / PartRenderCacheStore
#include "ui/BackgroundJobs.h"
#include "ui/CamPanel.h" // RefreshCamToolpaths (job undo)
#include "ui/CamTool.h"  // RunCamVerification (job undo)
#include "ui/JobActions.h"

#include "imgui.h" // IsAnyItemActive (the undo guard coalesces a drag)         // JobBodies / JobRenderVersion (a job tab)
#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <thread>
#include <unordered_set>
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
#include "core/Parallel.h"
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

// What the camera looks at, and what is cut away: fitting to a document, a
// selection or a box, and the section views -- their planes, their source
// face picks, and the filled cap meshes a cut leaves behind.
// Declared in ui/ViewActions.h; the layer is described in
// docs/architecture.md#the-ui-actions-layer.

namespace ui {

namespace {
// The part of the viewport a fit frames the model in, in the main viewport's
// space: the largest rectangle nothing draws over, or the whole viewport
// when that rectangle is a sliver (docs/ui/README.md#viewport).
glm::vec4 FitFrameRect(const AppState& state) {
  const glm::vec4 view(state.viewportPos.x, state.viewportPos.y,
                       state.viewportPos.x + state.viewportSize.x,
                       state.viewportPos.y + state.viewportSize.y);
  // A sheet capture (render_sheet's tiles) hides the viewport chrome, so the
  // tiles get the whole frame, as a still does.
  if (state.sheetCapture || !(state.viewportSize.x > 1.0f) ||
      !(state.viewportSize.y > 1.0f))
    return view;
  std::vector<glm::vec4> obstacles = state.viewportObstacles;
  // The tool window counts only while a session is OPEN, asked of the
  // session state rather than of the rect: the remote `fit_view` runs before
  // the UI draws, so the rect is always a frame behind, and a just-closed
  // window kept shoving the model aside. CAM's verb window counts too; it
  // was missing from this list once, and fitting with the verbs open parked
  // the model under the window asking you to click it.
  const bool toolWindowOpen = HasPendingFeature(state) ||
                              state.editFeatureId != 0 ||
                              state.measure.active || state.dimTool.active ||
                              state.mateTool.active || state.camToolOpen;
  const glm::vec4& tw = state.toolWindowRect;
  if (toolWindowOpen && tw.z > tw.x && tw.w > tw.y)
    obstacles.push_back(tw);
  const glm::vec4 free = LargestFreeRect(view, obstacles);
  // A model fitted into a sliver is worse than one a movable window partly
  // covers. Half the viewport each way: a fraction, so it holds at any size.
  constexpr float kFloor = 0.5f;
  if (free.z - free.x < kFloor * state.viewportSize.x ||
      free.w - free.y < kFloor * state.viewportSize.y)
    return view;
  return free;
}

// Aim the camera at a world-space box: the shared tail of the document and
// selection fits.
void FitCameraToBox(AppState& state, const glm::vec3& min, const glm::vec3& max,
                    float forAspect = 0.0f) {
  // Any fit is the framing now; one an open left pending would undo it.
  state.cameraFit.pending = false;
  const glm::vec3 center = (min + max) * 0.5f;

  // The vertical half-FOV is the lens's; the horizontal one is
  // tan(fovY/2)*aspect, so in a portrait-ish viewport (aspect < 1 — e.g. the
  // central region of a tall tiled window) the width is what gates the fit. The
  // old radius*2.5 constant was exactly the vertical fit for the 45-degree FOV
  // and silently assumed a landscape viewport.
  Camera& cam = *state.camera;
  const float tanHalfV = std::tan(0.5f * glm::radians(cam.GetFOV()));
  // The aspect of the picture being framed, which is NOT always the
  // viewport's: `render_still` projects with the size it was asked for
  // (RendererSync's MakeStillDesc), so a fit solved for the viewport crops
  // the still whenever the two differ — a fifth of a 210 mm panel in frame
  // at 400x1100, correctly projected and framed for a different picture
  // (docs/rendering/still-render.md#framing).
  float aspect = forAspect > 0.0f ? forAspect : cam.GetAspectRatio();
  if (!(aspect > 0.0f))
    aspect = 1.0f;
  const float tanHalfHFull = tanHalfV * aspect;

  // The sub-rectangle of the frame the model goes in: its centre `c` and
  // half-extents `h` in NDC (y up, each half-extent at most 1). Things draw
  // over the viewport — the tool window, the view cube, CAM's windows — and
  // fitting into the whole of it parked the model underneath them, the very
  // window asking you to click it among them (U10). A still (`forAspect`)
  // has no overlays and gets the whole frame.
  glm::vec2 c(0.0f), h(1.0f);
  if (forAspect <= 0.0f) {
    const glm::vec4 r = FitFrameRect(state);
    const glm::vec2 vp = state.viewportPos, vs = state.viewportSize;
    if (vs.x > 1.0f && vs.y > 1.0f) {
      c = glm::vec2(((r.x + r.z) * 0.5f - vp.x) / vs.x * 2.0f - 1.0f,
                    1.0f - ((r.y + r.w) * 0.5f - vp.y) / vs.y * 2.0f);
      h = glm::vec2((r.z - r.x) / vs.x, (r.w - r.y) / vs.y);
    }
  }
  // The sub-frame is an OFF-AXIS frustum: its centre ray leaves the eye at
  // (kx, ky) in tangent units, and its half-angles are the frame's scaled
  // by h. Solved about a point Q on that ray, a corner w = P - Q lands at
  //   x' = w . (right - kx fwd) / ((d + w . fwd) tH)
  // in the sub-frame, which is the centred fit's formula with the right and
  // up axes sheared — independent of d, so the exact standoff below holds
  // for the sub-frame too and no corner can leave it. The camera then aims
  // at A = Q - d (kx right + ky up), which puts Q's ray where c is.
  const float kx = c.x * tanHalfHFull, ky = c.y * tanHalfV;
  // The floor is for a sliver of a frame, whatever the lens.
  const float kFloor = 0.05f * cam.LensScale();
  const float tanHalfH = std::max(tanHalfHFull * h.x, kFloor);
  const float tanHalfSubV = std::max(tanHalfV * h.y, kFloor);

  // Fit the box AS IT PROJECTS, not its bounding sphere. The sphere is drawn
  // on the box's DIAGONAL, so anything that is not a cube got framed by a
  // circle it never fills: the smart-speaker panel (1122 x 210 x 16) opened
  // at half the viewport height with the rest empty, and every real part
  // needed a scroll-wheel nudge before you could work on it.
  const float kMargin = 1.05f; // a hair of air around the silhouette
  const glm::vec3 corners[8] = {{min.x, min.y, min.z}, {max.x, min.y, min.z},
                                {min.x, max.y, min.z}, {max.x, max.y, min.z},
                                {min.x, min.y, max.z}, {max.x, min.y, max.z},
                                {min.x, max.y, max.z}, {max.x, max.y, max.z}};
  // Fitting never changes which way you look: the basis is fixed.
  const glm::vec3 fwd = cam.GetForward();
  const glm::vec3 right = cam.GetRight();
  const glm::vec3 up = cam.GetUp();
  const glm::vec3 rightS = right - kx * fwd; // the sheared axes
  const glm::vec3 upS = up - ky * fwd;

  // The standoff at which no corner leaves the sub-frame, for the sub-aim Q.
  // Exact, so it can never cut the model: a corner that leans f toward the
  // camera sees the frame at (D - f), which is what makes the near end of a
  // long part govern.
  const auto standoff = [&](const glm::vec3& q) {
    float d = 1.0f;
    for (const glm::vec3& corner : corners) {
      const glm::vec3 v = corner - q;
      const float toward = -glm::dot(v, fwd);
      d = std::max(
          {d, kMargin * std::abs(glm::dot(v, rightS)) / tanHalfH + toward,
           kMargin * std::abs(glm::dot(v, upS)) / tanHalfSubV + toward});
    }
    return d;
  };
  // Where the box lands in the sub-frame, in its own NDC, from that standoff.
  const auto projectedCentre = [&](const glm::vec3& q, float d) {
    const glm::vec3 eye = q - d * (fwd + kx * right + ky * up);
    float xMin = FLT_MAX, xMax = -FLT_MAX, yMin = FLT_MAX, yMax = -FLT_MAX;
    for (const glm::vec3& corner : corners) {
      const glm::vec3 v = corner - eye;
      const float depth = std::max(glm::dot(v, fwd), 1e-3f);
      const float x = (glm::dot(v, right) / depth - kx) / tanHalfH;
      const float y = (glm::dot(v, up) / depth - ky) / tanHalfSubV;
      xMin = std::min(xMin, x);
      xMax = std::max(xMax, x);
      yMin = std::min(yMin, y);
      yMax = std::max(yMax, y);
    }
    return glm::vec2((xMin + xMax) * 0.5f, (yMin + yMax) * 0.5f);
  };

  // Aim and standoff are solved TOGETHER, because in perspective the
  // projected centroid of a box is not its 3D centre — the near corner swings
  // wide. Aiming at the centre and standing off far enough for the worst
  // corner left the part hugging one side with the fit "correct" and half the
  // screen empty (57% of the viewport for a speaker panel; 85% once centred).
  // Each round slides the aim to where the box actually lands and takes the
  // exact standoff for it, so the frame only ever tightens and no round of
  // this can crop the model. It is a PAN, not a re-aim: solving it with
  // SetTarget walked the speaker panel through 60 degrees of orbit while
  // "fitting" it.
  glm::vec3 q = center;
  float distance = 1.0f;
  for (int iter = 0; iter < 3; iter++) {
    distance = standoff(q);
    const glm::vec2 off = projectedCentre(q, distance);
    q += right * (off.x * tanHalfH * distance) +
         up * (off.y * tanHalfSubV * distance);
  }
  distance = standoff(q);
  const glm::vec3 aim = q - distance * (kx * right + ky * up);
  cam.SetPivot(aim); // slides the view; SetTarget would rotate it
  // Past the zoom-out limit when the model or the lens asks for it: held to
  // the limit, the fit would crop.
  cam.AllowDistance(distance);
  cam.SetDistance(distance);
}
} // namespace

glm::vec4 LargestFreeRect(const glm::vec4& view,
                          const std::vector<glm::vec4>& obstacles) {
  // Clipped to the view; what is left of each must have an area.
  std::vector<glm::vec4> clipped;
  std::vector<float> xs{view.x, view.z}, ys{view.y, view.w};
  for (const glm::vec4& o : obstacles) {
    const glm::vec4 r(std::max(o.x, view.x), std::max(o.y, view.y),
                      std::min(o.z, view.z), std::min(o.w, view.w));
    if (!std::isfinite(r.x) || !std::isfinite(r.y) || !std::isfinite(r.z) ||
        !std::isfinite(r.w) || !(r.z > r.x) || !(r.w > r.y))
      continue;
    clipped.push_back(r);
    xs.insert(xs.end(), {r.x, r.z});
    ys.insert(ys.end(), {r.y, r.w});
  }
  if (clipped.empty())
    return view;
  std::sort(xs.begin(), xs.end());
  xs.erase(std::unique(xs.begin(), xs.end()), xs.end());
  std::sort(ys.begin(), ys.end());
  ys.erase(std::unique(ys.begin(), ys.end()), ys.end());
  const auto overlaps = [](const glm::vec4& a, const glm::vec4& b) {
    return std::min(a.z, b.z) > std::max(a.x, b.x) &&
           std::min(a.w, b.w) > std::max(a.y, b.y);
  };
  glm::vec4 best(view.x, view.y, view.x, view.y);
  float bestArea = 0.0f;
  for (size_t i = 0; i < xs.size(); i++)
    for (size_t j = i + 1; j < xs.size(); j++)
      for (size_t k = 0; k < ys.size(); k++)
        for (size_t l = k + 1; l < ys.size(); l++) {
          const glm::vec4 r(xs[i], ys[k], xs[j], ys[l]);
          const float area = (r.z - r.x) * (r.w - r.y);
          if (area <= bestArea)
            continue;
          if (std::none_of(
                  clipped.begin(), clipped.end(),
                  [&](const glm::vec4& o) { return overlaps(r, o); })) {
            best = r;
            bestArea = area;
          }
        }
  return best;
}

namespace {
// How a scene is bounded: by the cheap boxes, by the exact ones (computed
// where missing), or by the exact ones where the shape already holds one
// and the cheap ones elsewhere -- what a finish on the frame reads, which
// computes nothing (FitCameraOnOpen).
enum class BoundsMode { Loose, Tight, KnownTight };

bool SceneBounds(AppState& state, glm::vec3& outMin, glm::vec3& outMax,
                 BoundsMode mode) {
  const bool tight = mode == BoundsMode::Tight;
  const auto bodyBounds = [mode](const Body& body, glm::dvec3& lo,
                                 glm::dvec3& hi) {
    BodyBounds(body, lo, hi,
               mode == BoundsMode::Tight || (mode == BoundsMode::KnownTight &&
                                             body.shape.HasTightBox()));
  };
  glm::dvec3 min(DBL_MAX), max(-DBL_MAX);
  bool any = false;
  if (state.assembly) {
    // Every visible leaf part of the tree, placed (A5). Bounding only the
    // top level would put a new section's default cut, and the camera, in
    // the wrong place for a nested model.
    const bool showRef = EffectiveShowReferenceGeometry(state);
    const std::vector<assembly::FlatInstance> flat =
        FlattenActiveAssembly(state);
    if (tight) {
      // Each part's bodies once, on every core: the camera fit on opening
      // a 317-part car bounded them one by one, 98% of the open
      // (docs/assemblies/README.md#opening-a-big-assembly). The loop below
      // then reads memos.
      std::vector<const CADShape*> shapes;
      for (const assembly::FlatInstance& inst : flat)
        if (inst.visible && inst.part != nullptr &&
            (showRef || !inst.part->IsReference()))
          for (const Body& body : inst.part->GetBodies())
            if (!body.IsMesh() &&
                !(body.reference && !inst.part->IsReference()))
              shapes.push_back(&body.shape);
      CADShape::WarmTightBoxes(shapes);
    }
    for (const assembly::FlatInstance& inst : flat) {
      if (!inst.visible || inst.part == nullptr)
        continue;
      const Document* part = inst.part;
      const bool isRef = part->IsReference();
      if (isRef && !showRef)
        continue;
      // The top-level occurrence's explode offset moves the whole subtree,
      // so exploded extents are bounded too.
      const glm::dmat4 xf =
          glm::translate(glm::dmat4(1.0),
                         ExplodeOffset(state, inst.rootOccurrenceId) +
                             ExplodeInnerOffset(state, inst.rootOccurrenceId,
                                                inst.innerIds)) *
          inst.world;
      for (const auto& body : part->GetBodies()) {
        if (body.reference && !isRef)
          continue;
        glm::dvec3 bmin, bmax;
        bodyBounds(body, bmin, bmax);
        for (int c = 0; c < 8; c++) { // transform all 8 corners
          const glm::dvec3 corner((c & 1) ? bmax.x : bmin.x,
                                  (c & 2) ? bmax.y : bmin.y,
                                  (c & 4) ? bmax.z : bmin.z);
          const glm::dvec3 w = glm::dvec3(xf * glm::dvec4(corner, 1.0));
          min = glm::min(min, w);
          max = glm::max(max, w);
          any = true;
        }
      }
      if (isRef) {
        for (size_t fi = 0; fi < part->FeatureCount(); fi++) {
          if (part->EffectiveSuppressed(fi))
            continue;
          const auto* fr =
              dynamic_cast<const FrameFeature*>(part->GetFeature(fi));
          if (!fr || !fr->GetError().empty())
            continue;
          glm::dmat4 fm = datumframe::Matrix(*fr);
          if (inst.mirrored)
            fm = hand::MirroredFrame(fm);
          const glm::dvec3 o = glm::dvec3((xf * fm)[3]);
          min = glm::min(min, o);
          max = glm::max(max, o);
          any = true;
        }
      }
    }
  } else if (state.document) {
    if (tight) {
      std::vector<const CADShape*> shapes;
      for (const Body& body : state.document->GetBodies())
        if (!body.IsMesh() &&
            !(state.suppressReferenceGeometry && body.reference))
          shapes.push_back(&body.shape);
      CADShape::WarmTightBoxes(shapes);
    }
    for (const auto& body : state.document->GetBodies()) {
      if (state.suppressReferenceGeometry && body.reference)
        continue;
      glm::dvec3 bmin, bmax;
      bodyBounds(body, bmin, bmax);
      min = glm::min(min, bmin);
      max = glm::max(max, bmax);
      any = true;
    }
  } else if (state.job) {
    // A job tab draws the parts LAID OUT, so the camera has to frame the
    // layout rather than one part -- otherwise the first look at a sheet is
    // from inside whichever part happens to sit at the origin. Their TIGHT
    // boxes, which the placed bodies already hold (JobPlacedBodies warms
    // them): the conservative one bounds a turned blank's B-splines by their
    // control points, and the chess jig's view was framed round a piece that
    // much bigger than it is, the jig pushed up against the top edge.
    for (const Body& body : JobPlacedBodies(state)) {
      glm::dvec3 bmin, bmax;
      BodyBounds(body, bmin, bmax, /*tight=*/true);
      min = glm::min(min, bmin);
      max = glm::max(max, bmax);
      any = true;
    }
    // ...and the stock they are cut from, which is drawn round them and is
    // what a person is setting up.
    glm::dvec3 stockLo(0.0), stockHi(0.0);
    if (CamStockBox(state, stockLo, stockHi)) {
      min = glm::min(min, glm::dvec3(stockLo));
      max = glm::max(max, glm::dvec3(stockHi));
      any = true;
    }
    // ...and what holds them, which is drawn too. The MODEL shape's box
    // (memoized on it) with the fixture's transform applied to its corners,
    // as the assembly branch does: a transformed copy would be a new shape
    // with a cold memo, bounded afresh on every call.
    if (const cam::Setup* setup = ActiveJobSetup(state))
      for (const cam::Fixture& f : setup->fixtures) {
        const glm::dmat4 xf(cam::FixtureTransform(f));
        // A part's bodies by reference (this runs every frame under the
        // section tool, and a Body copy carries its element map); a box is
        // one small cached shape.
        const Document* doc =
            f.IsBox() ? nullptr : JobSourceDocument(state, f.sourceDocId);
        const std::vector<Body> box =
            f.IsBox() ? FixtureModelBodies(state, f) : std::vector<Body>{};
        for (const Body& body : doc != nullptr ? doc->GetBodies() : box) {
          if (body.reference || !body.shape.IsValid())
            continue;
          glm::dvec3 bmin, bmax;
          BodyBounds(body, bmin, bmax, /*tight=*/true);
          for (int c = 0; c < 8; c++) {
            const glm::dvec3 corner((c & 1) ? bmax.x : bmin.x,
                                    (c & 2) ? bmax.y : bmin.y,
                                    (c & 4) ? bmax.z : bmin.z);
            const glm::dvec3 w = glm::dvec3(xf * glm::dvec4(corner, 1.0));
            min = glm::min(min, w);
            max = glm::max(max, w);
            any = true;
          }
        }
      }
  } else if (state.sim) {
    // A simulation tab draws its subject, already placed (SimSubjectBodies).
    for (const Body& body : SimSubjectBodies(state)) {
      glm::dvec3 bmin, bmax;
      bodyBounds(body, bmin, bmax);
      min = glm::min(min, bmin);
      max = glm::max(max, bmax);
      any = true;
    }
  }
  // The camera and the section tool take float; the box narrows here.
  outMin = glm::vec3(min);
  outMax = glm::vec3(max);
  return any;
}
} // namespace

bool VisibleSceneBounds(AppState& state, glm::vec3& outMin, glm::vec3& outMax,
                        bool tight) {
  return SceneBounds(state, outMin, outMax,
                     tight ? BoundsMode::Tight : BoundsMode::Loose);
}

namespace {
// 0 = XY (cut along Z), 1 = XZ (along Y), 2 = YZ (along X).
glm::vec3 SectionNormal(int basePlane) {
  switch (basePlane) {
  case 1:
    return {0, 1, 0};
  case 2:
    return {1, 0, 0};
  default:
    return {0, 0, 1};
  }
}
} // namespace

float CenteredSectionOffset(AppState& state, int basePlane) {
  glm::vec3 min, max;
  if (!VisibleSceneBounds(state, min, max))
    return 0.0f;
  return glm::dot((min + max) * 0.5f, SectionNormal(basePlane));
}

namespace {

// The source plane a section cuts along, BEFORE its offset and tilt: a base
// plane through the origin, a datum plane, or a picked planar face — the
// latter two resolved live against the document, so moving the datum or
// editing the face moves the cut with it (P2).
struct SectionFrame {
  glm::vec3 origin{0.0f};
  glm::vec3 normal{0.0f, 0.0f, 1.0f};
  glm::vec3 u{1.0f, 0.0f, 0.0f}; // in-plane axes, for the tilt
  glm::vec3 v{0.0f, 1.0f, 0.0f};
};

// A right-handed in-plane basis for a normal. Any choice is arbitrary; this
// one is stable (no flipping as the normal rotates through an axis), which
// matters because the tilt angles are expressed in it.
void PlaneBasis(const glm::vec3& n, glm::vec3& u, glm::vec3& v) {
  const glm::vec3 pick =
      std::abs(n.y) < 0.9f ? glm::vec3(0, 1, 0) : glm::vec3(1, 0, 0);
  u = glm::normalize(glm::cross(pick, n));
  v = glm::cross(n, u);
}

SectionFrame SectionSourceFrame(const AppState& state,
                                const AppState::SectionView& s,
                                bool* resolved = nullptr) {
  SectionFrame f;
  if (resolved != nullptr)
    *resolved = true;
  f.normal = SectionNormal(s.basePlane);

  Document* doc = state.document.get();
  if (doc != nullptr && s.face.IsSet()) {
    // A picked planar face. Not found (an edit removed it, or the tab is an
    // assembly with no part document) falls back to the base plane rather
    // than dropping the cut — a section that silently stops cutting reads as
    // a rendering bug.
    for (const Body& body : doc->GetBodies()) {
      if (body.createdBy != s.face.featureId)
        continue;
      const std::optional<int> idx = body.elementMap.Resolve(s.face.name);
      glm::dvec3 origin(0.0), normal(0.0), uAxis(0.0);
      if (idx && body.shape.FacePlane(*idx, origin, normal, uAxis)) {
        f.origin = origin;
        f.normal = glm::normalize(normal);
        f.u = glm::normalize(uAxis);
        f.v = glm::cross(f.normal, f.u);
        return f;
      }
    }
  } else if (doc != nullptr && s.planeId != 0) {
    for (size_t i = 0; i < doc->FeatureCount(); i++) {
      const auto* dp = dynamic_cast<DatumPlaneFeature*>(doc->GetFeature(i));
      if (dp == nullptr || dp->GetId() != s.planeId)
        continue;
      const SketchPlane& p = dp->OutputPlane();
      f.origin = p.GetOrigin();
      f.normal = glm::normalize(p.GetNormal());
      f.u = glm::normalize(p.GetUAxis());
      f.v = glm::cross(f.normal, f.u);
      return f;
    }
  }

  // A named source that did not resolve: the datum was deleted or replaced,
  // the face is gone, or this is an assembly tab, where a part's datum plane
  // has no meaning. The caller stops the cut rather than quietly cutting
  // somewhere else — see SectionSourceResolved.
  if (resolved != nullptr && (s.planeId != 0 || s.face.IsSet()))
    *resolved = false;
  PlaneBasis(f.normal, f.u, f.v);
  return f;
}

} // namespace

glm::vec4 SectionPlaneOf(const AppState& state,
                         const AppState::SectionView& s) {
  const SectionFrame f = SectionSourceFrame(state, s);

  // Offset first, along the SOURCE normal, then tilt about that offset point
  // — so dragging the arrow slides the cut and the angles pivot it, instead
  // of the two interacting.
  const glm::vec3 anchor = f.origin + f.normal * s.offset;
  glm::vec3 n = f.normal;
  if (s.tiltU != 0.0f)
    n = glm::angleAxis(glm::radians(s.tiltU), f.u) * n;
  if (s.tiltV != 0.0f)
    n = glm::angleAxis(glm::radians(s.tiltV), f.v) * n;
  n = glm::normalize(n);

  const float d = glm::dot(anchor, n);
  // Reverse keeps the other side: the same surface, the opposite half-space,
  // which is exactly {-n, -d}.
  return s.reverse ? glm::vec4(-n, -d) : glm::vec4(n, d);
}

void ArmSectionFacePick(AppState& state, uint64_t sectionId) {
  state.sectionActiveId = sectionId;
  state.slotPick = {kSectionToolSlot, static_cast<int>(PickSlot::SectionFace),
                    SelectionKindBit(SelectionItem::Kind::Face),
                    /*multi=*/false, "Pick a planar face to cut along"};
}

void SectionFacePicked(AppState& state, const SelectionItem& item) {
  AppState::SectionView* sec = FindSection(state, state.sectionActiveId);
  if (sec == nullptr || !item.element.IsSet()) {
    state.slotPick.miss = "that is not a face this cut can use";
    return;
  }
  // Refuse a curved face rather than cutting along some arbitrary tangent
  // plane: FacePlane only answers for planar faces, and a section along a
  // cylinder is not a thing the user can have meant.
  bool planar = false;
  if (state.document != nullptr) {
    for (const Body& body : state.document->GetBodies()) {
      if (body.createdBy != item.element.featureId)
        continue;
      const std::optional<int> idx = body.elementMap.Resolve(item.element.name);
      glm::dvec3 o(0.0), n(0.0), u(0.0);
      planar = idx && body.shape.FacePlane(*idx, o, n, u);
      break;
    }
  }
  if (!planar) {
    state.slotPick.miss = "that face is not planar — pick a flat one";
    return;
  }
  sec->face = item.element;
  sec->planeId = 0;
  // The offset is measured from the new source, so an offset that meant
  // "40 mm above the origin" must not survive as "40 mm off this face".
  sec->offset = 0.0f;
  state.slotPick = {};
}

bool SectionSourceResolved(const AppState& state,
                           const AppState::SectionView& s) {
  bool resolved = true;
  SectionSourceFrame(state, s, &resolved);
  return resolved;
}

std::optional<glm::vec4> SketchSlicePlane(const AppState& state) {
  if (!state.sketchSlice || state.sketchEdit.activeSketchId == 0 ||
      state.document == nullptr || state.camera == nullptr)
    return std::nullopt;
  const SketchFeature* sk = nullptr;
  for (const auto& f : state.document->GetFeatures())
    if (f->GetId() == state.sketchEdit.activeSketchId) {
      sk = dynamic_cast<const SketchFeature*>(f.get());
      break;
    }
  if (sk == nullptr)
    return std::nullopt;

  // Remove the half TOWARD the camera. The clip convention here is not the
  // GL one: mesh.vert writes a plain varying and the fragment stage discards
  // where dot(n, p) - w is POSITIVE (which is also why a disabled slot is
  // -1e9), so the normal points at the half that goes away — it must oppose
  // the view direction, not follow it.
  //
  // Camera-relative rather than fixed to the sketch normal because orbiting
  // to the far side of the plane would otherwise cut away everything you can
  // see instead of revealing it; Inventor's Slice Graphics and Fusion's Slice
  // both follow the view for the same reason. Edge-on (facing ~ 0) there is
  // no near half to speak of and either answer is as good.
  const glm::vec3 n0 = glm::normalize(sk->plane.GetNormal());
  const float facing = glm::dot(n0, state.camera->GetForward());
  const glm::vec3 n = facing > 0.0f ? -n0 : n0;
  return glm::vec4(n, glm::dot(glm::vec3(sk->plane.GetOrigin()), n));
}

ClipPlaneArray SectionPlanes(const AppState& state) {
  ClipPlaneArray planes = NoClipPlanes();
  size_t slot = 0;
  for (const AppState::SectionView& s : state.sections) {
    if (!s.visible || slot >= planes.size())
      continue;
    // A cut whose source vanished STOPS, and the tool row says so. Cutting
    // along the base plane instead would move the cut without telling
    // anyone, which is the worse of the two failures.
    if (!SectionSourceResolved(state, s))
      continue;
    planes[slot++] = SectionPlaneOf(state, s);
  }
  // The sketch slice rides in the last free slot rather than in the section
  // list, so it cannot be edited or deleted as if it were a cut the user set
  // up. Passing through here is what gives it filled cut faces for free —
  // AppendSectionCaps reads this array, not state.sections. With all four
  // slots spoken for it does not silently not slice; CanSketchSlice() is
  // false and the toolbar says why.
  if (slot < planes.size())
    if (const auto slice = SketchSlicePlane(state))
      planes[slot++] = *slice;
  return planes;
}

bool CanSketchSlice(const AppState& state) {
  size_t used = 0;
  for (const AppState::SectionView& s : state.sections)
    if (s.visible && SectionSourceResolved(state, s))
      used++;
  return used < static_cast<size_t>(kMaxClipPlanes);
}

bool SectionActive(const AppState& state) {
  for (const AppState::SectionView& s : state.sections)
    if (s.visible)
      return true;
  // The sketch slice is a cut like any other to everything downstream of
  // here (cap fills, the "sectioned" state the exporters refuse on).
  return SketchSlicePlane(state).has_value();
}

AppState::SectionView* FindSection(AppState& state, uint64_t id) {
  for (AppState::SectionView& s : state.sections)
    if (s.id == id)
      return &s;
  return nullptr;
}

uint64_t AddSection(AppState& state, int basePlane) {
  if (state.sections.size() >= static_cast<size_t>(kMaxClipPlanes))
    return 0; // the renderer carries four; see render/ClipPlanes.h
  AppState::SectionView s;
  s.id = state.nextSectionId++;
  s.basePlane = basePlane;
  // Through the middle of what the tab shows, so a new section always cuts
  // something. Zero would be the world origin, which for a model built
  // anywhere else removes everything or nothing.
  s.offset = CenteredSectionOffset(state, basePlane);
  state.sections.push_back(s);
  state.sectionActiveId = s.id;
  return s.id;
}

void RemoveSection(AppState& state, uint64_t id) {
  std::erase_if(state.sections,
                [&](const AppState::SectionView& s) { return s.id == id; });
  if (state.sectionActiveId == id)
    state.sectionActiveId = state.sections.empty() ? 0 : state.sections[0].id;
}

void ClearSections(AppState& state) {
  state.sections.clear();
  state.sectionActiveId = 0;
}

void FitCameraToDocument(AppState& state, float forAspect) {
  if (!state.camera)
    return;
  glm::vec3 min, max;
  if (!VisibleSceneBounds(state, min, max, /*tight=*/true))
    return;
  FitCameraToBox(state, min, max, forAspect);
}

namespace {
// A visible part body whose exact box the open's fit wants, bounded on a
// worker (FitCameraOnOpen).
struct FitWarmItem {
  CADShape key; // a handle on the document's shape: keeps it alive
  glm::dvec3 lo{0.0}, hi{0.0};
  bool ok = false;
};
// Fewer bodies than this without an exact box are bounded on the frame, as
// before: the job is for the big assembly, whose bounding was a second.
constexpr size_t kFitWarmMinBodies = 48;
// How many rounds the job runs before the finish frames on what it has:
// a round finds the bodies that appeared while the one before ran (the
// routes an open solves off the frame rewrite their parts), and a model
// that keeps changing is framed on the cheap boxes where it has no exact
// one rather than bounded on the frame.
constexpr int kFitWarmRounds = 3;
// A quarter of the cores: the open also starts the tessellation job (half
// of them, at most 8), and the frame needs one. On every core the two jobs
// starved the main thread -- a 0.5 s frame where the open's own had gone.
size_t kFitWarmThreads() {
  return std::max<size_t>(1, std::thread::hardware_concurrency() / 4);
}

// The visible part bodies of the assembly in front -- or the bodies of the
// part in front -- with no exact box on THE DOCUMENT'S OWN shape, each shape
// once. A part of thousands of bodies (a car imported from one STEP) was
// bounded on the frame by the open's fit.
std::vector<const CADShape*> ShapesWithoutTightBox(AppState& state) {
  std::vector<const CADShape*> out;
  std::unordered_set<const void*> seen;
  if (!state.assembly) {
    if (state.document)
      for (const Body& body : state.document->GetBodies())
        if (!body.IsMesh() && body.shape.IsValid() &&
            !body.shape.HasTightBox() && seen.insert(&body.shape).second)
          out.push_back(&body.shape);
    return out;
  }
  const bool showRef = EffectiveShowReferenceGeometry(state);
  for (const assembly::FlatInstance& inst : FlattenActiveAssembly(state))
    if (inst.visible && inst.part != nullptr &&
        (showRef || !inst.part->IsReference()))
      for (const Body& body : inst.part->GetBodies())
        if (!body.IsMesh() && !(body.reference && !inst.part->IsReference()) &&
            body.shape.IsValid() && !body.shape.HasTightBox() &&
            seen.insert(&body.shape).second)
          out.push_back(&body.shape);
  return out;
}

void StartFitWarm(AppState& state, std::vector<CADShape> missing,
                  const glm::vec3& eye, const glm::vec3& target, uint64_t asmId,
                  int round, double secondsBefore);
} // namespace

void FitCameraOnOpen(AppState& state) {
  if (!state.camera)
    return;
  // Where nothing can draw (no capture installed, or a --headless instance
  // whose renderer cannot be had: LOBOLE_RENDERER=none, a failed bring-up),
  // no framing is ever looked at: the cheap boxes do. Bounding every body
  // exactly held the FS car's open 4-8 s on the frame for nobody
  // (docs/assemblies/README.md#opening-a-big-assembly).
  if (state.window == nullptr &&
      ((!state.captureRaster && !state.beginFrameCapture) ||
       state.renderer.state == "unavailable")) {
    glm::vec3 lo, hi;
    if (VisibleSceneBounds(state, lo, hi, /*tight=*/false))
      FitCameraToBox(state, lo, hi);
    return;
  }
  // A --headless instance that can draw frames on the cheap boxes too, and
  // owes the exact fit to the first look: a capture, a still, a face pick, a
  // relative camera move (SettleCameraFit). Bounding every body exactly
  // before the open answered was most of a big assembly's open on every
  // agent instance, picture or none -- 0.68 s of the OM615's where 0.21 s
  // had been (docs/rendering/README.md#the-camera-fit-waits-for-a-look).
  if (state.window == nullptr) {
    glm::vec3 lo, hi;
    if (!VisibleSceneBounds(state, lo, hi, /*tight=*/false))
      return;
    FitCameraToBox(state, lo, hi);
    const Camera& cam = *state.camera;
    AppState::PendingCameraFit& fit = state.cameraFit;
    fit.pending = true;
    fit.slotId =
        state.activePart >= 0 &&
                static_cast<size_t>(state.activePart) < state.parts.size()
            ? state.parts[state.activePart].id
            : 0;
    fit.pivot = cam.GetTarget();
    fit.forward = cam.GetForward();
    fit.up = cam.GetUp();
    fit.distance = cam.GetDistance();
    fit.aspect = cam.GetAspectRatio();
    return;
  }
  // A frame waits on the fit, so a big assembly's exact boxes are bounded
  // off it.
  std::vector<CADShape> missing;
  for (const CADShape* s : ShapesWithoutTightBox(state))
    missing.push_back(*s);
  if (missing.size() < kFitWarmMinBodies) {
    FitCameraToDocument(state);
    return;
  }
  // Framed now on the boxes that cost nothing (B-splines by their control
  // points, a little generous), and again on the exact ones when a worker
  // has them -- unless the camera was moved meanwhile, when the framing is
  // the user's. The exact boxes were the open's own frame, ~1 s on the FS
  // car (docs/assemblies/README.md#opening-a-big-assembly).
  glm::vec3 lo, hi;
  if (!VisibleSceneBounds(state, lo, hi, /*tight=*/false))
    return;
  FitCameraToBox(state, lo, hi);
  const uint64_t asmId =
      state.activePart >= 0 &&
              static_cast<size_t>(state.activePart) < state.parts.size()
          ? state.parts[state.activePart].id
          : 0;
  StartFitWarm(state, std::move(missing), state.camera->GetPosition(),
               state.camera->GetTarget(), asmId, 1, 0.0);
}

namespace {
// Is the open's tab in front? Another tab (one with nothing to frame, so its
// arrival fitted nothing) keeps the mark for when the open's comes back, as
// the camera kept the open's framing when it was made at once.
bool CameraFitTabInFront(const AppState& state) {
  const uint64_t front =
      state.activePart >= 0 &&
              static_cast<size_t>(state.activePart) < state.parts.size()
          ? state.parts[state.activePart].id
          : 0;
  return front == state.cameraFit.slotId;
}
// Has the camera moved since the open framed it (a script's set_camera, a
// sketch aligned to its plane)? Then the framing is the mover's, as the
// windowed finish keeps it.
bool CameraMovedSinceOpen(const AppState& state) {
  const AppState::PendingCameraFit& fit = state.cameraFit;
  const Camera& cam = *state.camera;
  const auto same = [](const glm::vec3& a, const glm::vec3& b) {
    return glm::length(a - b) <= 1e-5f * (1.0f + glm::length(b));
  };
  return !(same(cam.GetTarget(), fit.pivot) &&
           same(cam.GetForward(), fit.forward) && same(cam.GetUp(), fit.up) &&
           std::abs(cam.GetDistance() - fit.distance) <=
               1e-5f * (1.0f + fit.distance));
}
} // namespace

bool CameraFitPending(const AppState& state) {
  return state.cameraFit.pending && state.camera != nullptr &&
         CameraFitTabInFront(state) && !CameraMovedSinceOpen(state);
}

void SettleCameraFit(AppState& state) {
  if (!state.cameraFit.pending)
    return;
  if (state.camera == nullptr || CameraMovedSinceOpen(state)) {
    state.cameraFit.pending = false;
    return;
  }
  if (!CameraFitTabInFront(state))
    return;
  state.cameraFit.pending = false;
  // At the aspect the open fitted for: a look that changes it (a capture at
  // its own size) changes it AFTER the open's framing, as it did when the
  // open framed exactly.
  Camera& cam = *state.camera;
  const float aspect = cam.GetAspectRatio();
  const bool restore = aspect != state.cameraFit.aspect;
  if (restore)
    cam.SetAspectRatio(state.cameraFit.aspect);
  FitCameraToDocument(state);
  if (restore)
    cam.SetAspectRatio(aspect);
}

void DropCameraFit(AppState& state) { state.cameraFit.pending = false; }

namespace {
void StartFitWarm(AppState& state, std::vector<CADShape> missing,
                  const glm::vec3& eye, const glm::vec3& target, uint64_t asmId,
                  int round, double secondsBefore) {
  constexpr const char* kKind = "fit-warm";
  CancelBackgroundJobs(state, kKind);
  auto items = std::make_shared<std::vector<FitWarmItem>>();
  items->reserve(missing.size());
  for (CADShape& shape : missing)
    items->push_back({std::move(shape)});
  auto job = std::make_unique<BackgroundJob>();
  job->kind = kKind;
  job->label = state.assembly ? "Framing the assembly" : "Framing the part";
  job->cancellable = false;
  BackgroundJob* raw = job.get();
  job->thread = std::thread([items, raw] {
    // Each worker bounds a deep copy (DetachedUnlocated): the frame runs
    // meanwhile and may mesh or cut the document's shape, which writes to
    // it (docs/inspect/README.md#query-booleans-are-non-destructive).
    std::atomic<size_t> done{0};
    parallel::For(
        items->size(),
        [&](size_t k) {
          ArmOccSignalHandlers();
          if (raw->cancel.load())
            return;
          FitWarmItem& w = (*items)[k];
          try {
            const CADShape copy = w.key.DetachedUnlocated().LocatedLike(w.key);
            if (copy.IsValid()) {
              copy.ExactBoxUnmemoized(w.lo, w.hi);
              w.ok = true;
            }
          } catch (...) {
            w.ok = false; // left to the next ask, which computes it
          }
          raw->fraction.store(static_cast<double>(done.fetch_add(1) + 1) /
                              static_cast<double>(items->size()));
        },
        kFitWarmThreads());
    raw->done.store(true); // last
  });
  job->finish = [items, raw, eye, target, asmId, round,
                 secondsBefore](AppState& st) -> bool {
    if (raw->cancel.load())
      return true;
    const double seconds =
        secondsBefore + std::chrono::duration<double>(
                            std::chrono::steady_clock::now() - raw->started)
                            .count();
    const bool sameTab = (st.assembly || st.document) && st.activePart >= 0 &&
                         static_cast<size_t>(st.activePart) < st.parts.size() &&
                         st.parts[st.activePart].id == asmId;
    // The boxes go onto the DOCUMENT'S shapes, found by identity and
    // placement. Remembered only on the job's handles, they reached the
    // documents through the shared memo, which holds 1024: on the FS car
    // (2137 bodies) the rest were bounded again here, on the frame, 2 to
    // 6 s (docs/assemblies/README.md#opening-a-big-assembly).
    std::map<std::pair<const void*, uint64_t>, const FitWarmItem*> byShape;
    for (const FitWarmItem& w : *items)
      if (w.ok) {
        CADShape::RememberTightBox(w.key, w.lo, w.hi); // the shared memo too
        byShape[{w.key.GeometryId(), w.key.PlacementId()}] = &w;
      }
    size_t remembered = 0;
    std::vector<CADShape> still;
    if (sameTab)
      for (const CADShape* s : ShapesWithoutTightBox(st)) {
        const auto it = byShape.find({s->GeometryId(), s->PlacementId()});
        if (it != byShape.end() && s->SameGeometryAs(it->second->key)) {
          CADShape::RememberTightBox(*s, it->second->lo, it->second->hi);
          remembered++;
        } else {
          still.push_back(*s);
        }
      }
    const bool untouched = st.camera &&
                           glm::length(st.camera->GetPosition() - eye) <=
                               1e-5f * (1.0f + glm::length(eye)) &&
                           glm::length(st.camera->GetTarget() - target) <=
                               1e-5f * (1.0f + glm::length(target));
    if (!sameTab || !untouched) {
      LOG_INFO("Framing off the frame: {} bodies bounded in {:.2f} "
               "s (the {}: kept)",
               remembered, seconds,
               sameTab ? "camera had moved" : "tab had changed");
      return true;
    }
    // Bodies that appeared while it ran have no box yet: another round on
    // the worker, not a bounding here.
    if (!still.empty() && round < kFitWarmRounds) {
      LOG_INFO("Framing off the frame: {} bodies bounded, {} new "
               "since, bounding those (round {})",
               remembered, still.size(), round + 1);
      StartFitWarm(st, std::move(still), eye, target, asmId, round + 1,
                   seconds);
      return true;
    }
    // Every box read is a memo now, or a cheap box where a body has none:
    // nothing is bounded on the frame.
    glm::vec3 lo, hi;
    if (SceneBounds(st, lo, hi, BoundsMode::KnownTight))
      FitCameraToBox(st, lo, hi);
    LOG_INFO("Framed off the frame: {} bodies bounded in {:.2f} s{}",
             remembered, seconds,
             still.empty() ? ""
                           : " (" + std::to_string(still.size()) +
                                 " framed on their cheap boxes)");
    return true;
  };
  StartBackgroundJob(state, std::move(job));
}
} // namespace

void FitCameraToWorldBox(AppState& state, const glm::vec3& min,
                         const glm::vec3& max) {
  FitCameraToBox(state, min, max);
}

void FitCameraToSelection(AppState& state) {
  if (!state.camera)
    return;
  glm::vec3 min(FLT_MAX), max(-FLT_MAX);
  bool any = false;
  const auto addBox = [&](const glm::vec3& bmin, const glm::vec3& bmax,
                          const glm::mat4& xf) {
    for (int c = 0; c < 8; c++) { // transform all 8 corners
      const glm::vec3 corner((c & 1) ? bmax.x : bmin.x,
                             (c & 2) ? bmax.y : bmin.y,
                             (c & 4) ? bmax.z : bmin.z);
      const glm::vec3 w = glm::vec3(xf * glm::vec4(corner, 1.0f));
      min = glm::min(min, w);
      max = glm::max(max, w);
      any = true;
    }
  };
  // A feature's or body's geometry: the document bodies it created.
  const auto addBodiesOf = [&](uint64_t createdBy) {
    if (!state.document)
      return;
    for (const auto& body : state.document->GetBodies()) {
      if (body.createdBy != createdBy)
        continue;
      glm::dvec3 bmin, bmax;
      BodyBounds(body, bmin, bmax);
      addBox(bmin, bmax, glm::mat4(1.0f));
    }
  };
  for (const SelectionItem& it : state.selection.items) {
    switch (it.kind) {
    case SelectionItem::Kind::Face:
    case SelectionItem::Kind::Edge: {
      // Assembly picks carry their occurrence in `id` (0 = part context):
      // resolve against the part's bodies, place by the display transform.
      const std::vector<Body>* bodies = nullptr;
      glm::mat4 xf(1.0f);
      if (it.id != 0 && state.assembly) {
        const Occurrence* occ = state.assembly->FindById(it.id);
        const Document* part = occ ? OccurrencePartDoc(state, *occ) : nullptr;
        if (!part)
          break;
        bodies = &part->GetBodies();
        xf = DisplayMatrix(state, *occ);
      } else if (state.document) {
        bodies = &state.document->GetBodies();
      }
      if (bodies == nullptr)
        break;
      if (const auto b = Measure::ElementBounds(*bodies, it.element))
        addBox(b->min, b->max, xf);
      break;
    }
    case SelectionItem::Kind::Body:
    case SelectionItem::Kind::Feature:
      addBodiesOf(it.id);
      break;
    case SelectionItem::Kind::Occurrence: {
      if (!state.assembly)
        break;
      const Occurrence* occ = state.assembly->FindById(it.id);
      const Document* part = occ ? OccurrencePartDoc(state, *occ) : nullptr;
      if (!part)
        break;
      const glm::mat4 xf = DisplayMatrix(state, *occ);
      for (const auto& body : part->GetBodies()) {
        glm::dvec3 bmin, bmax;
        BodyBounds(body, bmin, bmax);
        addBox(bmin, bmax, xf);
      }
      break;
    }
    default:
      break; // mates/regions have no zoomable extent
    }
  }
  // Nothing selected (or nothing resolved): fit the whole document instead —
  // the natural meaning of "zoom to selection" with an empty selection.
  if (!any) {
    FitCameraToDocument(state);
    return;
  }
  FitCameraToBox(state, min, max);
}

// Muted, theme-matched palette cycled per body so bodies/parts read apart.
// External linkage (declared in AppActionsInternal.h): the assembly
// renderers moved to AssemblyActions.cpp still cycle this shared palette.
extern const glm::vec3 kBodyPalette[] = {
    {0.58f, 0.66f, 0.78f}, // steel blue
    {0.80f, 0.62f, 0.42f}, // amber
    {0.55f, 0.74f, 0.62f}, // sage
    {0.76f, 0.58f, 0.70f}, // mauve
    {0.72f, 0.72f, 0.55f}, // olive
};

namespace {
// Section caps (I3 v2, C4): builds a filled cut face for each body that meets
// the active section plane and adds it as an opaque instance, so the
// sectioned part reads solid instead of hollow. The cap sits ON the plane; it
// is nudged to the kept side (`-normal`) so the global shader clip doesn't
// discard it, its winding is made consistent so back-face culling can't hide
// it, and its normal faces the viewer for correct lighting. Cap instance ids
// go in state.gpu.sectionCapMeshes (removed on the next resync).
} // namespace

void AppendCapMeshes(AppState& state, const std::vector<CADShape>& caps,
                     const std::vector<glm::vec3>& colors, const glm::mat4& xf,
                     const glm::vec3& worldNormal,
                     const std::vector<float>& alphas, uint64_t occurrenceId) {
  const glm::vec3 n = worldNormal;
  const float eps = 1e-3f; // nudge to the kept side; invisible at mm scale
  for (size_t bi = 0; bi < caps.size(); bi++) {
    if (!caps[bi].IsValid())
      continue;
    CADShape::Mesh cm = caps[bi].GenerateMesh();
    if (cm.vertices.empty())
      continue;
    std::vector<Vertex3D> base = CADMeshConverter::ConvertCADMeshToVertices(cm);
    // The caps are computed in the body's own space; an occurrence places
    // them. Baked into the vertices rather than carried as an instance
    // transform because the nudge and the winding below are decided in WORLD
    // space, against the plane.
    for (Vertex3D& v : base)
      v.position = glm::vec3(xf * glm::vec4(v.position, 1.0f));
    // Double-sided: the cut is viewed from the open (removed) side, but the
    // user can orbit either way, so emit both faces. Front copy carries +n,
    // back copy -n; back-face culling then draws exactly the side facing the
    // camera, correctly lit, from whichever side. Both are nudged onto the
    // kept half so the global shader clip keeps them.
    std::vector<Vertex3D> vs;
    vs.reserve(base.size() * 2);
    for (const Vertex3D& v : base) {
      Vertex3D f = v;
      f.normal = n;
      f.position -= n * eps;
      vs.push_back(f);
    }
    for (const Vertex3D& v : base) {
      Vertex3D b = v;
      b.normal = -n;
      b.position -= n * eps;
      vs.push_back(b);
    }
    const uint32_t half = static_cast<uint32_t>(base.size());
    std::vector<uint32_t> idx;
    idx.reserve(cm.indices.size() * 2);
    for (size_t t = 0; t + 2 < cm.indices.size(); t += 3) {
      const uint32_t a = cm.indices[t], b = cm.indices[t + 1],
                     c = cm.indices[t + 2];
      const glm::vec3& p0 = base[a].position;
      const glm::vec3& p1 = base[b].position;
      const glm::vec3& p2 = base[c].position;
      // Order the +n copy so its geometric winding front-faces +n.
      const bool flip = glm::dot(glm::cross(p1 - p0, p2 - p0), n) < 0.0f;
      const uint32_t f1 = flip ? c : b, f2 = flip ? b : c;
      idx.push_back(a);
      idx.push_back(f1);
      idx.push_back(f2);
      // The -n copy is the opposite winding, on the second vertex block.
      idx.push_back(half + a);
      idx.push_back(half + f2);
      idx.push_back(half + f1);
    }
    const uint32_t capId = state.meshRenderer->AddMesh(vs, idx);
    state.meshRenderer->SetMeshColor(
        capId, bi < colors.size() ? colors[bi] : glm::vec3(0.7f));
    // A cut glass body's cap is glass too — see-through at the body's own
    // alpha — not an opaque lid over the cut (after the colour, which
    // resets the alpha).
    if (bi < alphas.size() && alphas[bi] < 1.0f)
      state.meshRenderer->SetInstanceGlass(capId, alphas[bi]);
    state.gpu.sectionCapMeshes.push_back({capId, occurrenceId, bi});
  }
}

// Hoisted out of the anonymous namespace by the stage-3 split:
// SyncDocumentRenderers draws these caps and now lives in
// RendererSync.cpp, so the declaration is in AppActionsInternal.h.

void AppendSectionCaps(AppState& state, const std::vector<Body>& bodies,
                       const std::vector<glm::vec3>& bodyColors) {
  std::vector<Body> filtered;
  std::vector<glm::vec3> filteredColors;
  const std::vector<Body>* usedBodies = &bodies;
  const std::vector<glm::vec3>* usedColors = &bodyColors;
  if (state.suppressReferenceGeometry) {
    filtered.reserve(bodies.size());
    filteredColors.reserve(bodyColors.size());
    for (size_t i = 0; i < bodies.size(); i++) {
      if (bodies[i].reference)
        continue;
      filtered.push_back(bodies[i]);
      filteredColors.push_back(i < bodyColors.size() ? bodyColors[i]
                                                     : glm::vec3(0.7f));
    }
    usedBodies = &filtered;
    usedColors = &filteredColors;
  }
  const ClipPlaneArray planes = SectionPlanes(state);
  std::vector<float> alphas;
  alphas.reserve(usedBodies->size());
  for (const Body& b : *usedBodies)
    alphas.push_back(CADMaterials::ViewportAlpha(
        CADMaterials::MaterialLibrary::GetMaterialOrDefault(b.material)));
  for (size_t i = 0; i < planes.size(); i++) {
    const glm::vec3 nRaw(planes[i]);
    if (glm::length(nRaw) < 1e-6f)
      continue;
    const glm::vec3 n = glm::normalize(nRaw);
    const glm::vec3 planeOrigin = n * planes[i].w; // dot(origin,n) = w
    // Every OTHER section trims this cap; without that, two cuts leave each
    // other's fill hanging in space past the corner.
    std::vector<glm::dvec4> trim;
    for (size_t j = 0; j < planes.size(); j++)
      if (j != i && glm::length(glm::vec3(planes[j])) > 1e-6f)
        trim.push_back(planes[j]);
    AppendCapMeshes(state,
                    Measure::SectionCaps(*usedBodies, planeOrigin, n, trim,
                                         &state.sectionCapCache),
                    *usedColors, glm::mat4(1.0f), n, alphas);
  }
}

} // namespace ui
