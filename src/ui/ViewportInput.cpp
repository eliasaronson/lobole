// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/ViewportInput.h"
#include "ui/AlignTool.h"
#include "ui/AssemblyActions.h"
#include "ui/AttachTool.h"
#include "ui/DrawingPanel.h"
#include "ui/FitTool.h"
#include "ui/ListSelection.h"
#include "ui/PatternMateActions.h"
#include "ui/RouteTool.h"
#include "ui/ScanCompareTool.h"
#include "ui/SimulationActions.h"
#include "ui/StudyPanel.h"

#include "cad/FaceSelector.h"
#include "common/Logger.h"
#include "render/Camera.h"
#include "render/MeshRenderer.h"
#include "ui/DragMath.h"      // GizmoScale — the click's grab radius
#include "ui/FeatureEditor.h" // kMateSessionSlot (U7c)
#include "ui/PreviewFeature.h"
#include "ui/PreviewHandles.h"
#include "ui/PrimitiveTool.h"
#include "ui/SelectionPipeline.h"
#include "ui/SketchInteraction.h"
#include "ui/TerminalPanel.h"
#include "ui/ViewActions.h" // VisibleSceneBounds
#include "ui/ViewportHandle.h"

#include "imgui.h"

#include <optional>

namespace ui {

namespace {

// Which handle is under the cursor, recomputed every frame that no drag is
// running (docs/ui/viewport-handles.md). Before this, the handle hit test ran
// ONLY on click, so nothing could know what the pointer was over until the
// button went down — which is exactly the feedback that was missing.
bool RouteGizmoInput(AppState& state, bool overViewport) {
  const ImGuiIO& io = ImGui::GetIO();
  const bool clicked =
      overViewport && ImGui::IsMouseClicked(ImGuiMouseButton_Left);
  const bool down = ImGui::IsMouseDown(ImGuiMouseButton_Left);
  const bool released = ImGui::IsMouseReleased(ImGuiMouseButton_Left);
  const bool hovered =
      overViewport && OwnerOf(state.hoveredHandle) == HandleOwner::Gizmo;
  if (!state.gizmoDrag.active && !clicked && !hovered)
    return false;
  const Ray ray = state.faceSelector->ScreenToWorldRay(
      io.MousePos.x - state.viewportPos.x, io.MousePos.y - state.viewportPos.y,
      static_cast<int>(state.viewportSize.x),
      static_cast<int>(state.viewportSize.y), *state.camera);
  return HandleGizmoInput(state, ray, clicked, down, released);
}

// Routes a click/drag to the direct-manipulation handles (the pending
// feature's, and the active section's). Returns true when it consumed the
// event.
//
// Called from BOTH the assembly branch and the part path: the section arrow
// is the one handle that exists on an assembly tab, and this block used to
// live only in the part path, so dragging it there fell through to the picker
// — it highlighted on hover and then did nothing.
bool RouteHandleInput(AppState& state, bool overViewport) {
  if (!HasViewportHandle(state))
    return false;
  const ImGuiIO& io = ImGui::GetIO();
  const bool clicked =
      overViewport && ImGui::IsMouseClicked(ImGuiMouseButton_Left);
  const bool down = ImGui::IsMouseDown(ImGuiMouseButton_Left);
  const bool released = ImGui::IsMouseReleased(ImGuiMouseButton_Left);
  if (!state.handleDrag.active && !clicked)
    return false;
  if (!state.faceSelector || !state.camera)
    return false;
  Ray ray = state.faceSelector->ScreenToWorldRay(
      io.MousePos.x - state.viewportPos.x, io.MousePos.y - state.viewportPos.y,
      static_cast<int>(state.viewportSize.x),
      static_cast<int>(state.viewportSize.y), *state.camera);
  return HandlePreviewHandleInput(state, ray, clicked, down, released);
}

void UpdateHandleHover(AppState& state, bool overViewport) {
  const bool dragging = state.handleDrag.active || state.gizmoDrag.active;
  if (dragging || !overViewport || state.viewportHandles.empty() ||
      !state.camera || !state.faceSelector) {
    if (!dragging)
      state.hoveredHandle = 0;
    return;
  }
  const ImGuiIO& io = ImGui::GetIO();
  const Ray ray = state.faceSelector->ScreenToWorldRay(
      io.MousePos.x - state.viewportPos.x, io.MousePos.y - state.viewportPos.y,
      static_cast<int>(state.viewportSize.x),
      static_cast<int>(state.viewportSize.y), *state.camera);
  // The same grab radius the click uses, so the highlight cannot promise a
  // grab the click would miss.
  const int hit =
      HitTestHandles(state.viewportHandles, ray, 0.14f * GizmoScale(state));
  state.hoveredHandle =
      hit >= 0 ? state.viewportHandles[static_cast<size_t>(hit)].id : 0;
}

Ray ViewportRay(const AppState& state, glm::vec2 mouse) {
  return state.faceSelector->ScreenToWorldRay(
      mouse.x - state.viewportPos.x, mouse.y - state.viewportPos.y,
      static_cast<int>(state.viewportSize.x),
      static_cast<int>(state.viewportSize.y), *state.camera);
}

// The world point a zoom at screen position `mouse` should hold still
// (docs/ui/README.md#viewport): the surface under it, or, over empty space,
// where its ray meets the plane through the pivot facing the camera. nullopt
// when zoom-to-cursor is off or there is no picker, and the zoom heads for the
// pivot as it always did. `onSurface` says which of the two it is.
struct ZoomAnchorPoint {
  glm::vec3 point;
  bool onSurface = false;
};
std::optional<ZoomAnchorPoint> ZoomAnchor(const AppState& state, ImVec2 mouse) {
  if (!state.settings.zoomToCursor || !state.faceSelector)
    return std::nullopt;
  const Camera& cam = *state.camera;
  const Ray ray = ViewportRay(state, glm::vec2(mouse.x, mouse.y));
  if (const RayHit hit = state.faceSelector->PickFace(ray); hit.hit)
    return ZoomAnchorPoint{hit.point, true};
  const glm::vec3 f = cam.GetForward();
  const float along = glm::dot(ray.direction, f);
  if (along <= 1e-6f)
    return std::nullopt;
  const float t = glm::dot(cam.GetTarget() - ray.origin, f) / along;
  return ZoomAnchorPoint{ray.origin + ray.direction * t, false};
}

void ZoomAt(AppState& state, double delta, ImVec2 mouse) {
  const auto anchor = ZoomAnchor(state, mouse);
  if (!anchor) {
    state.camera->Zoom(delta);
    return;
  }
  state.camera->ZoomAbout(delta, anchor->point);
  // On a surface, the pivot goes onto it too (the view does not move): the
  // proportional scaling alone left it at its old depth, wherever that was,
  // and every zoom away from the centre slid it further off the model.
  if (anchor->onSurface)
    state.camera->ReseatPivot(anchor->point);
}

} // namespace

glm::vec3 OrbitCentreAt(AppState& state, glm::vec2 at) {
  const glm::vec3 pivot = state.camera->GetTarget();
  const std::string& mode = state.settings.navOrbitCentre;
  if (mode == "screen")
    return pivot;
  if (mode == "cursor" && state.faceSelector)
    if (const RayHit hit = state.faceSelector->PickFace(ViewportRay(state, at));
        hit.hit)
      return hit.point;
  // `model`, or `cursor` over empty space. settings::ApplyJson and Load
  // refuse any other value, so there is nothing else to meet here.
  glm::vec3 lo, hi;
  if (VisibleSceneBounds(state, lo, hi))
    return (lo + hi) * 0.5f;
  return pivot; // an empty tab has no model to turn about
}

RayHit SurfaceUnderCursor(const AppState& state) {
  const ImGuiIO& io = ImGui::GetIO();
  if (!state.faceSelector || !state.camera || io.WantCaptureMouse)
    return {};
  return state.faceSelector->PickFace(
      ViewportRay(state, glm::vec2(io.MousePos.x, io.MousePos.y)));
}

void AlignToSurfacePoint(AppState& state, const RayHit& hit) {
  if (!hit.hit || !state.camera)
    return;
  glm::vec3 n = glm::normalize(hit.normal);
  if (state.faceSelector) {
    // The face's own normal, when the triangle hit says the face is flat
    // there: the triangle's is the same to float noise, and a flat face is
    // faced exactly, as the centroid alignment did.
    const glm::vec3 faceN =
        state.faceSelector->GetFaceNormal(hit.meshId, hit.faceIndex);
    if (glm::dot(faceN, n) > 0.9999f)
      n = glm::normalize(faceN);
  }
  // Seen from behind (from inside a bore, say), look from where we are.
  if (glm::dot(n, state.camera->GetPosition() - hit.point) < 0.0f)
    n = -n;
  state.camera->AlignToFace(hit.point, n);
}

const mousenav::NavMap& CurrentNavMap(const AppState& state) {
  // The rows are validated together wherever they are set (settings::
  // ApplyJson, Load, the Preferences window), so Build cannot fail on them;
  // if it ever did, an EMPTY table navigates nothing, visibly, rather than
  // a guess.
  static mousenav::Rows rows;
  static mousenav::NavMap map;
  static bool built = false;
  const mousenav::Rows now = state.settings.NavRows();
  if (!built || now != rows) {
    rows = now;
    std::string error;
    if (std::optional<mousenav::NavMap> m =
            mousenav::NavMap::Build(rows, &error))
      map = std::move(*m);
    else {
      map = {};
      LOG_WARN("Mouse navigation: {}", error);
    }
    built = true;
  }
  return map;
}

void HandleViewportInput(AppState& state) {
  // A drawing tab drives a 2D sheet, not the orbit camera.
  if (state.drawing) {
    HandleSheetInput(state);
    return;
  }
  if (!state.camera)
    return;

  // The pick pipeline re-sets this when it runs; consumed frames (sketch,
  // assembly) must not leave a stale edge-hover preview behind.
  state.pick.edgeHover = false;

  ImGuiIO& io = ImGui::GetIO();
  // With the passthru central dock node, WantCaptureMouse is true over
  // panels/menus and false over the 3D viewport.
  const bool overViewport = !io.WantCaptureMouse;

  // Preferences > Navigation: the speeds, read every frame so a change in
  // the window applies to the next drag.
  state.camera->SetOrbitSpeed(state.settings.navOrbitSpeed);
  state.camera->SetPanSpeed(state.settings.navPanSpeed);
  state.camera->SetZoomSpeed(state.settings.navZoomSpeed);
  const mousenav::NavMap& nav = CurrentNavMap(state);

  // Scroll: plain vertical = zoom; Shift = pan (trackpad two-finger pan); a
  // horizontal wheel/swipe always pans sideways (only trackpads emit it).
  if (overViewport && (io.MouseWheel != 0.0f || io.MouseWheelH != 0.0f)) {
    const double wheelPanPx = 30.0; // one wheel notch ≈ 30 px of drag
    if (io.KeyShift) {
      state.camera->Pan(io.MouseWheelH * wheelPanPx,
                        -io.MouseWheel * wheelPanPx);
    } else {
      if (io.MouseWheelH != 0.0f)
        state.camera->Pan(io.MouseWheelH * wheelPanPx, 0.0);
      // Away from you zooms in, unless the preference turns it round.
      const double wheel =
          state.settings.navInvertWheel ? -io.MouseWheel : io.MouseWheel;
      if (wheel != 0.0)
        ZoomAt(state, -wheel * 2.0, io.MousePos); // gentler per-notch step
    }
  }

  // Navigation drags, from the gesture table (Preferences > Navigation,
  // core/io/MouseNav.h): a press of a button anything is bound to starts a
  // drag over the viewport, which keeps tracking until release even if the
  // cursor crosses a panel. What it DOES is asked again every frame, so a
  // key pressed mid-drag switches it (Ctrl mid-drag: pan, by default). A
  // left button navigates only with Alt held at the press; Alt is then the
  // button's own and the click never reaches picking.
  if (!state.viewportNavHeld && overViewport) {
    for (const ImGuiMouseButton b :
         {ImGuiMouseButton_Middle, ImGuiMouseButton_Right,
          ImGuiMouseButton_Left}) {
      if (!ImGui::IsMouseClicked(b) ||
          !nav.Navigates(static_cast<mousenav::Button>(b), io.KeyAlt))
        continue;
      state.viewportNavHeld = true;
      state.viewportDragButton = b;
      state.viewportDragLeft = b == ImGuiMouseButton_Left;
      state.camera->StopAnimation();
      break;
    }
  }
  if (state.viewportNavHeld && ImGui::IsMouseReleased(state.viewportDragButton))
    state.viewportNavHeld = false;
  state.viewportDrag =
      state.viewportNavHeld
          ? nav.ActionFor(
                static_cast<mousenav::Button>(state.viewportDragButton),
                io.KeyCtrl, io.KeyShift, state.viewportDragLeft || io.KeyAlt)
          : ViewportDrag::None;
  // The orbit's centre is chosen once, where the drag starts orbiting (the
  // press, unless a key held at the press made it something else first),
  // and held until it stops: re-picking under a moving cursor would make the
  // model swim.
  if (state.viewportDrag == ViewportDrag::Orbit) {
    if (!state.orbitCentre)
      state.orbitCentre =
          OrbitCentreAt(state, glm::vec2(io.MousePos.x, io.MousePos.y));
  } else {
    state.orbitCentre.reset();
  }

  // The right button is also a click (an occurrence's menu, the sketch
  // dimension menu), so its drag moves nothing until it passes the drag
  // threshold: a click must not nudge the view.
  const bool rightClickSoFar =
      state.viewportDragButton == ImGuiMouseButton_Right &&
      io.MouseDragMaxDistanceSqr[ImGuiMouseButton_Right] <
          io.MouseDragThreshold * io.MouseDragThreshold;
  if ((io.MouseDelta.x != 0.0f || io.MouseDelta.y != 0.0f) &&
      !rightClickSoFar) {
    switch (state.viewportDrag) {
    case ViewportDrag::Orbit:
      state.camera->OrbitAbout(*state.orbitCentre, io.MouseDelta.x,
                               io.MouseDelta.y);
      break;
    case ViewportDrag::Pan:
      state.camera->Pan(io.MouseDelta.x, io.MouseDelta.y);
      break;
    case ViewportDrag::Zoom:
      // Anchored where the button went down: that point stays on its pixel,
      // so the same position finds the same line every frame.
      ZoomAt(state, io.MouseDelta.y * 0.05, // drag down = zoom out
             io.MouseClickedPos[state.viewportDragButton]);
      break;
    case ViewportDrag::Roll:
      state.camera->Roll(io.MouseDelta.x);
      break;
    case ViewportDrag::None:
      break;
    }
  }

  // An Alt+left navigation drag owns the left button — stop here so the click
  // can't leak into the sketch / picking handlers below.
  if (state.viewportNavHeld && state.viewportDragLeft)
    return;

  // CAD keyboard navigation (when the UI isn't capturing keys):
  // arrows rotate (Shift = 90 degree steps), Ctrl+arrows pan, Alt+left/right
  // roll, Z / Shift+Z zoom out/in
  if (!io.WantCaptureKeyboard && !TerminalCapturesKeys(state)) {
    // 15 degrees per press (90 with Shift), whatever the orbit speed: the
    // camera turns a "pixel" into its orbit rate, so divide by that.
    const double step = (io.KeyShift ? 1.5707963 : 0.2617994) /
                        state.camera->GetOrbitSensitivity();
    const double panStep = 40.0;

    auto arrow = [&](ImGuiKey key, double dx, double dy) {
      if (!ImGui::IsKeyPressed(key))
        return;
      if (io.KeyCtrl) {
        state.camera->Pan(dx * panStep, dy * panStep);
      } else if (io.KeyAlt) {
        if (dx != 0.0)
          state.camera->Roll(dx * 26.0);
      } else {
        // About what the preference names, taken at the viewport's centre:
        // the keyboard has no cursor to point with.
        const glm::vec3 centre = OrbitCentreAt(
            state,
            glm::vec2(state.viewportPos.x + 0.5f * state.viewportSize.x,
                      state.viewportPos.y + 0.5f * state.viewportSize.y));
        state.camera->OrbitAbout(centre, dx * step, dy * step);
      }
    };
    arrow(ImGuiKey_LeftArrow, -1.0, 0.0);
    arrow(ImGuiKey_RightArrow, 1.0, 0.0);
    arrow(ImGuiKey_UpArrow, 0.0, -1.0);
    arrow(ImGuiKey_DownArrow, 0.0, 1.0);
    // (No Z zoom key: it fired alongside Ctrl+Z / Ctrl+Shift+Z undo/redo.
    // Zoom is the wheel/trackpad; F fits.)
  }

  // The view/model keymap (F, Shift+F, N, S, Shift+P, Shift+1..7) moved to
  // the one command table — ui::DispatchShortcuts, called from DrawUI. The
  // arrow-key navigation above stays here: it is a held-modifier gesture
  // against the camera, not a command, and it is not rebindable
  // (docs/ui/keybindings.md).

  // Sketch plane-picking / drawing consumes the viewport when active
  if (HandleSketchViewport(state, glm::vec2(io.MousePos.x, io.MousePos.y),
                           overViewport)) {
    return;
  }

  // Armed-tool LIFECYCLE only (U1c) — picking itself flows through the
  // selection pipeline below, filtered by whichever tool is armed. Escape
  // disarms in the same priority order the tools pick in; one press feeds
  // exactly one consumer (escUsed also keeps the pipeline's Escape-clears
  // from firing on the same press).
  bool escUsed = false;
  const bool esc = !io.WantTextInput && ImGui::IsKeyPressed(ImGuiKey_Escape);
  if (state.handleDrag.active && esc) {
    // Escape aborts a handle drag only — the preview itself survives.
    AbortPreviewHandleDrag(state);
    escUsed = true;
  } else if (state.gizmoDrag.active && state.gizmoDrag.frameId != 0 && esc) {
    CancelFrameGizmoDrag(state);
    escUsed = true;
  } else if (state.primitive.dragging && esc) {
    AbortPrimitiveDrag(state); // the same for the primitive's ghost
    escUsed = true;
  } else if (state.slotPick.Active()) {
    // The session's own answer, from the ONE table that also routes its picks
    // (ToolSession in FeatureEditor.h). This used to be a second chain of
    // sentinels here, and a session missing from it was disarmed the same
    // frame it was armed — silently, so the tool merely appeared to ignore
    // clicks.
    const ToolSession* session = ToolSessionFor(state.slotPick.featureId);
    const bool valid = session != nullptr
                           ? session->alive(state)
                           : (state.document != nullptr &&
                              state.document->FindFeatureById(
                                  state.slotPick.featureId) != nullptr);
    if (!valid) {
      state.slotPick = {}; // the slot ends with its feature/session
    } else if (esc && state.slotPick.featureId == kAttachToolSlot) {
      CloseAttachTool(state); // nothing is made until Attach: Esc cancels
      escUsed = true;
    } else if (esc) {
      state.slotPick = {};
      escUsed = true;
    }
  } else if (AttachToolOpen(state) && esc) {
    CloseAttachTool(state); // every pick in, Attach not pressed
    escUsed = true;
  } else if (state.alignTool.open && esc) {
    CancelAlignTool(state); // puts the import back where it stood
    escUsed = true;
  } else if (state.fitTool.open && esc) {
    CancelFitTool(state);
    escUsed = true;
  } else if (state.scanCompareTool.open && esc) {
    CancelScanCompareTool(state); // the map goes with it
    escUsed = true;
  } else if (state.editFeatureId != 0 && esc) {
    state.editFeatureId = 0; // Escape closes the editor session
    escUsed = true;
  } else if (state.measure.active && esc) {
    state.measure = MeasureState{}; // Escape exits (clears pair + readout)
    escUsed = true;
  } else if (state.simulation.IsActive() && esc &&
             (state.simulation.tool != SimulationState::Tool::None ||
              state.simulation.focus.kind !=
                  SimulationState::Focus::Kind::None)) {
    // Escape disarms the armed tool, else puts the tool window away; with
    // neither, it clears the selection below, as on a drawing or a job tab.
    // A simulation is a tab: it is left as any tab is, never by Escape.
    if (state.simulation.tool != SimulationState::Tool::None)
      state.simulation.tool = SimulationState::Tool::None;
    else
      state.simulation.focus = {};
    escUsed = true;
  }

  if (!state.faceSelector || !state.meshRenderer)
    return;

  // Delete removes the selection — features on a part tab, occurrences on
  // an assembly tab, operations on a job tab (ListSelection.h: one verb for
  // every list). HERE rather than in the keymap, deliberately: Escape, Enter,
  // Delete and the arrows resolve against armed tools, previews and text
  // fields across ~15 call sites, so they are modal verbs rather than
  // rebindable commands (Keymap.h says so). Which means this must yield to
  // everything that could also want it — a mate session being picked into,
  // an armed slot, a typing field, a sketch being edited (its entities own
  // Delete, SketchInteraction), an open feature editor — and it does, by
  // asking last.
  if (ImGui::IsKeyPressed(ImGuiKey_Delete) && !ImGui::GetIO().WantTextInput &&
      !state.slotPick.Active() && !state.mateTool.active &&
      !state.fastenerTool.open && !state.bearingTool.open &&
      !state.jointTool.open && !PatternMateToolOpen(state) &&
      !RouteToolOpen(state) && !AttachToolOpen(state) &&
      !state.sketchEdit.IsEditing() && state.editFeatureId == 0) {
    DeleteSelection(state);
  }

  // Assembly tab: occurrences select through the pipeline; double-click
  // enters the referenced part in context (assembly ghosted, A4). Mate
  // connector picks flow through the pipeline too (U7c: Kind::Connector).
  if (state.assembly) {
    // Escape cancels an in-progress mate session (after the armed-slot
    // branch above disarmed the slot: the usual two-step cascade).
    if (state.mateTool.active && esc && !escUsed) {
      CancelMateTool(state);
      escUsed = true;
    }

    UpdateHandleHover(state, overViewport);

    // The Route command's ports and the via handles
    // (docs/assemblies/routing.md#in-the-gui): before the gizmo, so a port
    // at a part's origin is the port, and a drag in progress keeps the mouse.
    if (HandleRouteInput(state, overViewport))
      return;

    // The drag gizmo gets first shot: a live drag continues even off-viewport,
    // and a click on a handle starts one (consuming the click so it doesn't
    // also re-select). Built each frame from the current mouse ray.
    if (RouteGizmoInput(state, overViewport))
      return;

    // The section arrow, which is the only direct-manipulation handle an
    // assembly tab has. After the gizmo (the assembly's own handle wins a
    // tie) and before selection, or the click reaches the picker and selects
    // whatever part sits behind the arrow.
    if (RouteHandleInput(state, overViewport))
      return;

    // Double-click enters in context: the first click of the pair already
    // selected the occurrence via the pipeline; consume the second so it
    // doesn't also cycle. Not while measuring — those clicks are picks.
    if (overViewport && !state.measure.active &&
        ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) {
      if (const uint64_t occId = SelectedOccurrenceId(state))
        EnterInContextEdit(state, occId);
      return;
    }

    HandleSelectionInput(state, overViewport, /*allowEscapeClear=*/!escUsed);
    return;
  }

  // A JOB tab's one handle is the placement gizmo on the selected part
  // (docs/cam/gui.md#gizmos): first shot at clicks, like the assembly's
  // above, and a miss falls through to picking.
  if (state.job) {
    UpdateHandleHover(state, overViewport);
    if (RouteGizmoInput(state, overViewport))
      return;
  }

  UpdateHandleHover(state, overViewport);

  // Direct-manipulation handles: first shot at clicks, exactly like the
  // assembly gizmo above — a live drag continues even off-viewport, a hit
  // consumes the click, and a miss falls through to the pipeline so armed
  // slots / picking are untouched.
  //
  // Asks the handle layer whether a handle EXISTS rather than testing for a
  // pending feature: the section arrow belongs to no feature, and this gate
  // used to route every attempt to drag it into the picker, which selected
  // whatever part was behind the arrow.
  // Simulation force arrows first: in simulation mode they are the handles
  // on screen, and a missed grab must still fall through to face picking
  // (that is how a load gets placed at all).
  if (state.simulation.IsActive() && state.camera && state.faceSelector) {
    const bool clicked =
        overViewport && ImGui::IsMouseClicked(ImGuiMouseButton_Left);
    if (state.simulation.loadDrag.active || clicked) {
      const ImGuiIO& io2 = ImGui::GetIO();
      Ray ray = state.faceSelector->ScreenToWorldRay(
          io2.MousePos.x - state.viewportPos.x,
          io2.MousePos.y - state.viewportPos.y,
          static_cast<int>(state.viewportSize.x),
          static_cast<int>(state.viewportSize.y), *state.camera);
      if (HandleLoadDragInput(state, ray, clicked,
                              ImGui::IsMouseDown(ImGuiMouseButton_Left),
                              ImGui::IsMouseReleased(ImGuiMouseButton_Left)))
        return;
    }
  }

  if (RouteGizmoInput(state, overViewport))
    return;

  if (RouteHandleInput(state, overViewport))
    return;

  // A primitive's ghost drags in its reference's frame
  // (ui/PrimitiveTool.h). After the handles, so its height arrow wins.
  if (HandlePrimitiveDragInput(state, overViewport))
    return;

  // The unified pick pipeline (U1b/U1c): default selection — edges/faces/
  // bodies, hover preview, Ctrl multi-select, same-spot cycling — or, while
  // a tool is armed, its filtered pick routed to that tool.
  HandleSelectionInput(state, overViewport, /*allowEscapeClear=*/!escUsed);
}

} // namespace ui
