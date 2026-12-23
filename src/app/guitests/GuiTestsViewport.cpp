// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "app/GuiTests.h" // GuiTestCaptureDir
#include "app/guitests/GuiTestsCommon.h"
#include "cad/CADKernel.h"
#include "cad/FaceSelector.h"
#include "common/ChildProcess.h" // CurrentPid
#include "core/Angles.h"
#include "core/Command.h"
#include "core/features/ImportFeature.h"
#include "core/features/RevolveFeature.h"
#include "core/sketch/SectionTrace.h"
#include "core/sketch/SketchCandidates.h"
#include "ui/AssemblyActions.h"
#include "ui/Commands.h"
#include "ui/DocumentSlots.h"
#include "ui/ListSelection.h"
#include "ui/MeasureActions.h"
#include "ui/MeasureOverlay.h"
#include "ui/PreviewHandles.h"
#include "ui/ProjectActions.h"
#include "ui/SceneOverlays.h"
#include "ui/SelectionPipeline.h"
#include "ui/SimulationActions.h"
#include "ui/VariableActions.h" // GlobalUndo
#include "ui/ViewActions.h"
#include "ui/ViewportHandleDraw.h"
#include "ui/ViewportInput.h" // SurfaceUnderCursor

#include "core/io/MouseNav.h"
#include "core/io/Settings.h"
#include "render/Camera.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <optional>
#include <random>

// Viewport GUI tests, carved out of the single 8,036-line RegisterGuiTests.
//
// Test names and categories are UNCHANGED: tools/gui-tests-xvfb.sh builds its
// shard partition from the binary's own --gui-test-list and asserts every
// listed test ran, so a case renamed or lost in the split fails the runner
// loudly instead of silently disappearing.
namespace {

// Preferences > Navigation, through the path set_settings takes.
void SetNav(const nlohmann::json& j) {
  std::string error;
  IM_CHECK_NO_RET(settings::ApplyJson(s_App->settings, j, &error));
  if (!error.empty())
    IM_ERRORF_NOHDR("%s", error.c_str());
}

// A point of the viewport with nothing under it (left of centre, clear of
// the controls overlay in the bottom corner): a gesture that navigates
// nothing reaches picking instead, and must find nothing there to act on.
ImVec2 EmptyViewportPoint() {
  return ImVec2(s_App->viewportPos.x + s_App->viewportSize.x * 0.25f,
                s_App->viewportPos.y + s_App->viewportSize.y * 0.35f);
}

// Makes one gesture -- `gesture` as the settings rows spell it -- as a drag
// of (dx, dy) pixels from `from`.
void DragGesture(ImGuiTestContext* ctx, const mousenav::Gesture& g, ImVec2 from,
                 float dx = 80.0f, float dy = 50.0f) {
  ImGuiKeyChord mods = 0;
  if (g.button == mousenav::Button::Left)
    mods |= ImGuiMod_Alt;
  if (g.mod == mousenav::Mod::Ctrl)
    mods |= ImGuiMod_Ctrl;
  else if (g.mod == mousenav::Mod::Shift)
    mods |= ImGuiMod_Shift;
  else if (g.mod == mousenav::Mod::Alt)
    mods |= ImGuiMod_Alt;
  const int button = static_cast<int>(g.button);
  ctx->MouseMoveToPos(from);
  if (mods != 0)
    ctx->KeyDown(mods);
  ctx->MouseDown(button);
  ctx->MouseMoveToPos(ImVec2(from.x + dx, from.y + dy));
  ctx->MouseUp(button);
  if (mods != 0)
    ctx->KeyUp(mods);
  ctx->Yield(2);
}

// What a camera change WAS, from the four things that tell them apart:
// orbit turns the view direction, pan moves the target, zoom changes the
// distance, roll turns only the up vector.
struct CameraPose {
  glm::vec3 forward, up, target;
  float distance;
};
CameraPose Pose() {
  const Camera& c = *s_App->camera;
  return {c.GetForward(), c.GetUp(), c.GetTarget(), c.GetDistance()};
}
mousenav::Action WhatChanged(const CameraPose& a, const CameraPose& b) {
  const bool turned = glm::length(a.forward - b.forward) > 1e-3f;
  const bool moved = glm::length(a.target - b.target) > 1e-4f * a.distance;
  const bool zoomed = std::abs(a.distance - b.distance) > 1e-3f * a.distance;
  const bool rolled = glm::length(a.up - b.up) > 1e-3f;
  if (turned && !zoomed)
    return mousenav::Action::Orbit;
  if (zoomed && !turned)
    return mousenav::Action::Zoom;
  if (moved && !turned && !zoomed && !rolled)
    return mousenav::Action::Pan;
  if (rolled && !turned && !zoomed && !moved)
    return mousenav::Action::Roll;
  if (!turned && !moved && !zoomed && !rolled)
    return mousenav::Action::None;
  return static_cast<mousenav::Action>(99); // a mixture: a bug either way
}

// A plate modelled away from the origin, framed, with its box: what the
// rotation-centre tests turn about.
struct FramedPlate {
  glm::vec3 lo, hi;
  glm::vec3 Centre() const { return 0.5f * (lo + hi); }
  float Size() const { return glm::length(hi - lo); }
  bool Holds(const glm::vec3& p, float slack) const {
    return glm::all(glm::greaterThanEqual(p, lo - slack)) &&
           glm::all(glm::lessThanEqual(p, hi + slack));
  }
};
FramedPlate FramePlate(ImGuiTestContext* ctx) {
  ctx->SetRef("//##MainMenuBar");
  Doc()->AddFeature(std::make_unique<BoxFeature>(
      "Plate", glm::vec3(200, 100, 50), 60, 40, 12));
  ctx->Yield(2);
  ui::FitCameraToDocument(*s_App);
  s_App->camera->FinishAnimation();
  ctx->Yield(4);
  FramedPlate plate;
  IM_CHECK_NO_RET(ui::VisibleSceneBounds(*s_App, plate.lo, plate.hi));
  return plate;
}

// Presses the default rotate button at `at`, moves by (dx, dy), and reports
// the orbit centre the app held while the drag was on.
std::optional<glm::vec3> OrbitDrag(ImGuiTestContext* ctx, ImVec2 at,
                                   float dx = 60.0f, float dy = 30.0f) {
  ctx->MouseMoveToPos(at);
  ctx->MouseDown(ImGuiMouseButton_Middle);
  ctx->MouseMoveToPos(ImVec2(at.x + dx * 0.5f, at.y + dy * 0.5f));
  const std::optional<glm::vec3> centre = s_App->orbitCentre;
  ctx->MouseMoveToPos(ImVec2(at.x + dx, at.y + dy));
  ctx->MouseUp(ImGuiMouseButton_Middle);
  ctx->Yield(2);
  return centre;
}

bool OnScreen(const glm::vec3& p) {
  const ImVec2 w = WorldToWindow(p);
  const glm::vec2 vp = s_App->viewportPos, vs = s_App->viewportSize;
  return glm::dot(p - s_App->camera->GetPosition(),
                  s_App->camera->GetForward()) > 0.0f &&
         w.x >= vp.x && w.y >= vp.y && w.x <= vp.x + vs.x && w.y <= vp.y + vs.y;
}

} // namespace

void RegisterViewportGuiTests(ImGuiTestEngine* engine) {
  ImGuiTest* t = nullptr;
  (void)t;
  t = IM_REGISTER_TEST(engine, "viewport", "middle_drag_rotates_camera");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);

    const glm::vec3 posBefore = s_App->camera->GetPosition();
    const float distBefore = s_App->camera->GetDistance();

    ImVec2 size = ImGui::GetMainViewport()->Size;
    ImVec2 center(size.x * 0.5f, size.y * 0.5f);
    ctx->MouseMoveToPos(center);
    ctx->MouseDown(ImGuiMouseButton_Middle);
    ctx->MouseMoveToPos(ImVec2(center.x + 80.0f, center.y + 50.0f));
    ctx->MouseUp(ImGuiMouseButton_Middle);
    ctx->Yield();

    const glm::vec3 posAfter = s_App->camera->GetPosition();
    IM_CHECK(glm::length(posAfter - posBefore) > 0.1f);
    // Rotation keeps the distance to the target
    IM_CHECK(std::abs(s_App->camera->GetDistance() - distBefore) <
             0.05f * distBefore);
  };

  t = IM_REGISTER_TEST(engine, "viewport", "ctrl_middle_drag_pans_camera");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const glm::vec3 targetBefore = s_App->camera->GetTarget();

    ImVec2 size = ImGui::GetMainViewport()->Size;
    ImVec2 center(size.x * 0.5f, size.y * 0.5f);
    ctx->MouseMoveToPos(center);
    ctx->KeyDown(ImGuiMod_Ctrl);
    ctx->MouseDown(ImGuiMouseButton_Middle);
    ctx->MouseMoveToPos(ImVec2(center.x + 100.0f, center.y + 60.0f));
    ctx->MouseUp(ImGuiMouseButton_Middle);
    ctx->KeyUp(ImGuiMod_Ctrl);
    ctx->Yield();

    // Pan moves the orbit target
    IM_CHECK(glm::length(s_App->camera->GetTarget() - targetBefore) > 0.05f);
  };

  t = IM_REGISTER_TEST(engine, "viewport", "ctrl_mid_drag_switches_to_pan");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    // Pressing Ctrl after the middle button is already down must switch the
    // drag from rotate to pan
    const glm::vec3 targetBefore = s_App->camera->GetTarget();

    ImVec2 size = ImGui::GetMainViewport()->Size;
    ImVec2 center(size.x * 0.5f, size.y * 0.5f);
    ctx->MouseMoveToPos(center);
    ctx->MouseDown(ImGuiMouseButton_Middle); // starts as rotate
    ctx->KeyDown(ImGuiMod_Ctrl);             // ...now becomes pan
    ctx->MouseMoveToPos(ImVec2(center.x + 90.0f, center.y + 50.0f));
    ctx->MouseUp(ImGuiMouseButton_Middle);
    ctx->KeyUp(ImGuiMod_Ctrl);
    ctx->Yield();

    IM_CHECK(glm::length(s_App->camera->GetTarget() - targetBefore) > 0.05f);
  };

  t = IM_REGISTER_TEST(engine, "viewport", "scroll_zooms");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const float distBefore = s_App->camera->GetDistance();

    ImVec2 size = ImGui::GetMainViewport()->Size;
    ctx->MouseMoveToPos(ImVec2(size.x * 0.5f, size.y * 0.5f));
    ctx->MouseWheelY(2.0f); // scroll up = zoom in
    ctx->Yield();

    IM_CHECK(s_App->camera->GetDistance() < distBefore);
  };

  // Trackpad navigation: Alt+left-drag orbits (middle-button substitute) and
  // the click never reaches picking; Shift+scroll pans instead of zooming.
  t = IM_REGISTER_TEST(engine, "viewport", "alt_left_drag_orbits");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    s_App->camera->StopAnimation();
    ctx->Yield();
    const glm::vec3 posBefore = s_App->camera->GetPosition();
    const float distBefore = s_App->camera->GetDistance();

    ImVec2 size = ImGui::GetMainViewport()->Size;
    ImVec2 center(size.x * 0.5f, size.y * 0.5f);
    ctx->MouseMoveToPos(center);
    ctx->KeyDown(ImGuiMod_Alt);
    ctx->MouseDown(ImGuiMouseButton_Left);
    ctx->MouseMoveToPos(ImVec2(center.x + 80.0f, center.y + 50.0f));
    ctx->MouseUp(ImGuiMouseButton_Left);
    ctx->KeyUp(ImGuiMod_Alt);
    ctx->Yield();

    IM_CHECK(glm::length(s_App->camera->GetPosition() - posBefore) > 0.1f);
    IM_CHECK(std::abs(s_App->camera->GetDistance() - distBefore) <
             0.05f * distBefore);
    IM_CHECK(s_App->viewportDrag == ui::ViewportDrag::None); // drag ended
  };

  // Right-drag navigates like the middle button (no-middle-button / trackpad
  // path): plain orbits, +Ctrl pans. Left stays selection.
  t = IM_REGISTER_TEST(engine, "viewport", "right_drag_orbits");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    s_App->camera->StopAnimation();
    ctx->Yield();
    const glm::vec3 posBefore = s_App->camera->GetPosition();
    const float distBefore = s_App->camera->GetDistance();

    ImVec2 size = ImGui::GetMainViewport()->Size;
    ImVec2 center(size.x * 0.5f, size.y * 0.5f);
    ctx->MouseMoveToPos(center);
    ctx->MouseDown(ImGuiMouseButton_Right);
    ctx->MouseMoveToPos(ImVec2(center.x + 80.0f, center.y + 50.0f));
    ctx->MouseUp(ImGuiMouseButton_Right);
    ctx->Yield();

    // Orbit moved the eye but kept the distance (not a zoom), and the drag
    // released cleanly on the right button.
    IM_CHECK(glm::length(s_App->camera->GetPosition() - posBefore) > 0.1f);
    IM_CHECK(std::abs(s_App->camera->GetDistance() - distBefore) <
             0.05f * distBefore);
    IM_CHECK(s_App->viewportDrag == ui::ViewportDrag::None);

    // +Ctrl mid-scheme = pan: moves the orbit target, keeps distance.
    const glm::vec3 targetBefore = s_App->camera->GetTarget();
    ctx->MouseMoveToPos(center);
    ctx->KeyDown(ImGuiMod_Ctrl);
    ctx->MouseDown(ImGuiMouseButton_Right);
    ctx->MouseMoveToPos(ImVec2(center.x + 60.0f, center.y));
    ctx->MouseUp(ImGuiMouseButton_Right);
    ctx->KeyUp(ImGuiMod_Ctrl);
    ctx->Yield();
    IM_CHECK(glm::length(s_App->camera->GetTarget() - targetBefore) > 0.01f);
    IM_CHECK(s_App->viewportDrag == ui::ViewportDrag::None);
  };

  t = IM_REGISTER_TEST(engine, "viewport", "shift_scroll_pans");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const glm::vec3 targetBefore = s_App->camera->GetTarget();
    const float distBefore = s_App->camera->GetDistance();

    ImVec2 size = ImGui::GetMainViewport()->Size;
    ctx->MouseMoveToPos(ImVec2(size.x * 0.5f, size.y * 0.5f));
    ctx->KeyDown(ImGuiMod_Shift);
    ctx->MouseWheelY(2.0f);
    ctx->KeyUp(ImGuiMod_Shift);
    ctx->Yield();

    // Pan moves the orbit target and keeps the distance.
    IM_CHECK(glm::length(s_App->camera->GetTarget() - targetBefore) > 0.01f);
    IM_CHECK(std::abs(s_App->camera->GetDistance() - distBefore) <
             0.01f * distBefore);
  };

  // Every preset (Preferences > Navigation): each gesture it binds does that
  // action to the camera, and each it does not bind does nothing at all.
  // Driven through the same input a hand makes, from an empty spot of the
  // viewport so an unbound left gesture's click finds nothing to pick.
  t = IM_REGISTER_TEST(engine, "viewport", "every_preset_drives_its_gestures");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->Yield();
    // Anchored zoom also slides the target; the centre keeps the test about
    // WHICH action ran.
    SetNav({{"zoom_to_cursor", false}});
    for (const mousenav::Preset& preset : mousenav::Presets()) {
      SetNav({{"nav_preset", preset.name}});
      ctx->Yield();
      const mousenav::NavMap map = *mousenav::NavMap::Build(preset.rows);
      for (const char* text : mousenav::AcceptedGestures()) {
        const mousenav::Gesture g = *mousenav::ParseGesture(text);
        const mousenav::Action want = map.ActionFor(
            g.button, g.mod == mousenav::Mod::Ctrl,
            g.mod == mousenav::Mod::Shift,
            g.button == mousenav::Button::Left || g.mod == mousenav::Mod::Alt);
        s_App->camera->StopAnimation();
        const CameraPose before = Pose();
        DragGesture(ctx, g, EmptyViewportPoint());
        s_App->camera->FinishAnimation();
        const mousenav::Action got = WhatChanged(before, Pose());
        if (got != want)
          IM_ERRORF_NOHDR(
              "%s: %s did %s, bound to %s", preset.name, text,
              got == mousenav::Action::None ? "nothing"
                                            : mousenav::ActionLabel(got),
              want == mousenav::Action::None ? "nothing"
                                             : mousenav::ActionLabel(want));
        IM_CHECK(s_App->viewportDrag == ui::ViewportDrag::None);
        IM_CHECK(!s_App->viewportNavHeld);
        s_App->selection.Clear();
      }
    }
  };

  // The wheel's direction and the three speeds (Preferences > Navigation):
  // inverted, the same notch zooms the other way; at 2x, the same drag
  // turns, slides or zooms twice as far.
  t = IM_REGISTER_TEST(engine, "viewport", "wheel_inverts_and_speeds_scale");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->Yield();
    SetNav({{"zoom_to_cursor", false}});
    const ImVec2 at = EmptyViewportPoint();
    const Camera home = *s_App->camera;

    ctx->MouseMoveToPos(at);
    float d0 = s_App->camera->GetDistance();
    ctx->MouseWheelY(1.0f);
    ctx->Yield();
    IM_CHECK(s_App->camera->GetDistance() < d0); // away from you: in
    SetNav({{"nav_invert_wheel", true}});
    d0 = s_App->camera->GetDistance();
    ctx->MouseWheelY(1.0f);
    ctx->Yield();
    IM_CHECK(s_App->camera->GetDistance() > d0); // inverted: out
    SetNav({{"nav_invert_wheel", false}});

    // One drag at 1x and the same at 2x, each from the same camera.
    const auto measure = [&](const char* gesture, auto&& amount) {
      *s_App->camera = home;
      const CameraPose a = Pose();
      DragGesture(ctx, *mousenav::ParseGesture(gesture), at, 40.0f, 25.0f);
      return amount(a, Pose());
    };
    const auto angle = [](const CameraPose& a, const CameraPose& b) {
      return std::acos(std::clamp(glm::dot(a.forward, b.forward), -1.0f, 1.0f));
    };
    const auto slide = [](const CameraPose& a, const CameraPose& b) {
      return glm::length(a.target - b.target);
    };
    const auto zoom = [](const CameraPose& a, const CameraPose& b) {
      return std::abs(std::log(b.distance / a.distance));
    };
    const float orbit1 = measure("middle", angle);
    const float pan1 = measure("ctrl+middle", slide);
    const float zoom1 = measure("shift+middle", zoom);
    SetNav({{"nav_orbit_speed", 2.0},
            {"nav_pan_speed", 2.0},
            {"nav_zoom_speed", 2.0}});
    const float orbit2 = measure("middle", angle);
    const float pan2 = measure("ctrl+middle", slide);
    const float zoom2 = measure("shift+middle", zoom);
    IM_CHECK(orbit1 > 0.0f && pan1 > 0.0f && zoom1 > 0.0f);
    IM_CHECK(std::abs(orbit2 / orbit1 - 2.0f) < 0.1f);
    IM_CHECK(std::abs(pan2 / pan1 - 2.0f) < 0.1f);
    // Zoom compounds per frame, so twice the rate is close to, not exactly,
    // twice the log of the distance.
    IM_CHECK(std::abs(zoom2 / zoom1 - 2.0f) < 0.2f);
    *s_App->camera = home;
  };

  // The rotation centre (Preferences > Navigation, docs/ui/README.md
  // #viewport). The reported sequence: zoom out off-centre a few notches,
  // rotate, zoom back in on the model, rotate. The pivot used to be scaled
  // about every zoom anchor and left wherever that put it -- 120 m from a
  // car, so the next rotation threw the model off screen.
  t = IM_REGISTER_TEST(engine, "viewport", "orbit_turns_about_the_model");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const FramedPlate plate = FramePlate(ctx);
    const glm::vec2 vp = s_App->viewportPos, vs = s_App->viewportSize;
    // The left edge, half way down: clear of the toolbar, the tool window
    // and the view cube.
    const ImVec2 side(vp.x + 0.06f * vs.x, vp.y + 0.5f * vs.y);
    ctx->MouseMoveToPos(side);
    for (int i = 0; i < 6; i++) {
      ctx->MouseWheelY(-1.0f); // toward you: out
      ctx->Yield();
    }
    IM_CHECK(!ui::SurfaceUnderCursor(*s_App).hit); // empty space there now

    // Over empty space it turns about the model's centre...
    const std::optional<glm::vec3> first = OrbitDrag(ctx, side);
    IM_CHECK_SILENT(first.has_value());
    IM_CHECK(glm::length(*first - plate.Centre()) < 1e-3f * plate.Size());
    IM_CHECK(OnScreen(plate.Centre()));
    IM_CHECK(!s_App->orbitCentre); // let go: no centre, so no marker

    // ...zoomed back in on the plate, about the point on it under the cursor.
    const ImVec2 onPlate = WorldToWindow(plate.Centre());
    ctx->MouseMoveToPos(onPlate);
    const RayHit hit = ui::SurfaceUnderCursor(*s_App);
    IM_CHECK_SILENT(hit.hit);
    for (int i = 0; i < 6; i++) {
      ctx->MouseWheelY(1.0f);
      ctx->Yield();
    }
    const std::optional<glm::vec3> second = OrbitDrag(ctx, onPlate);
    IM_CHECK_SILENT(second.has_value());
    ctx->LogInfo("centre %.2f %.2f %.2f, box %.1f %.1f %.1f .. %.1f %.1f %.1f",
                 second->x, second->y, second->z, plate.lo.x, plate.lo.y,
                 plate.lo.z, plate.hi.x, plate.hi.y, plate.hi.z);
    IM_CHECK(plate.Holds(*second, 1e-3f * plate.Size()));
    IM_CHECK(glm::length(*second - hit.point) < 1e-2f * plate.Size());
    IM_CHECK(OnScreen(*second));
    IM_CHECK(OnScreen(plate.Centre()));
    // The camera's own pivot came onto the plate's depth with the zoom, so
    // it is near the model rather than stranded beside it.
    IM_CHECK(glm::length(s_App->camera->GetTarget() - plate.Centre()) <
             plate.Size());
  };

  // `model`: always the centre of what the tab shows, even with the cursor
  // on a face.
  t = IM_REGISTER_TEST(engine, "viewport", "orbit_centre_model_mode");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const FramedPlate plate = FramePlate(ctx);
    SetNav({{"nav_orbit_centre", "model"}});
    const ImVec2 onPlate = WorldToWindow(
        glm::mix(plate.Centre(), plate.hi, 0.6f)); // off-centre, on the plate
    ctx->MouseMoveToPos(onPlate);
    IM_CHECK(ui::SurfaceUnderCursor(*s_App).hit);
    const std::optional<glm::vec3> c = OrbitDrag(ctx, onPlate);
    IM_CHECK_SILENT(c.has_value());
    IM_CHECK(glm::length(*c - plate.Centre()) < 1e-3f * plate.Size());
    IM_CHECK(OnScreen(plate.Centre()));
  };

  // `screen`: the camera's own pivot, as before -- which a zoom anchored on
  // the plate now puts at the plate's depth without moving the view.
  t = IM_REGISTER_TEST(engine, "viewport", "orbit_centre_screen_mode");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const FramedPlate plate = FramePlate(ctx);
    SetNav({{"nav_orbit_centre", "screen"}});
    const ImVec2 onPlate =
        WorldToWindow(glm::mix(plate.Centre(), plate.lo, 0.5f));
    ctx->MouseMoveToPos(onPlate);
    const RayHit hit = ui::SurfaceUnderCursor(*s_App);
    IM_CHECK_SILENT(hit.hit);
    ctx->MouseWheelY(1.0f);
    ctx->Yield();
    const Camera& cam = *s_App->camera;
    IM_CHECK(std::abs(glm::dot(cam.GetTarget() - hit.point, cam.GetForward())) <
             1e-3f * plate.Size());
    const glm::vec3 pivot = cam.GetTarget();
    const glm::vec2 vp = s_App->viewportPos, vs = s_App->viewportSize;
    const std::optional<glm::vec3> c =
        OrbitDrag(ctx, ImVec2(vp.x + 0.06f * vs.x, vp.y + 0.5f * vs.y));
    IM_CHECK_SILENT(c.has_value());
    IM_CHECK(glm::length(*c - pivot) < 1e-4f * plate.Size());
  };

  // The preference through set_settings' path: each value kept, a wrong one
  // refused by name with the old value left in place.
  t = IM_REGISTER_TEST(engine, "viewport", "orbit_centre_preference");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->Yield();
    IM_CHECK_EQ(s_App->settings.navOrbitCentre, std::string("cursor"));
    SetNav({{"nav_orbit_centre", "model"}});
    settings::Settings copy;
    std::string error;
    IM_CHECK(
        settings::ApplyJson(copy, settings::ToJson(s_App->settings), &error));
    IM_CHECK_EQ(copy.navOrbitCentre, std::string("model"));
    IM_CHECK(!settings::ApplyJson(s_App->settings,
                                  {{"nav_orbit_centre", "middle"}}, &error));
    IM_CHECK(error.find("nav_orbit_centre") != std::string::npos);
    IM_CHECK_EQ(s_App->settings.navOrbitCentre, std::string("model"));
  };

  // Shift+click faces the face AT THE POINT clicked, so the pivot is that
  // point, not the face's centroid.
  t = IM_REGISTER_TEST(engine, "view", "shift_click_aligns_at_the_point");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const FramedPlate plate = FramePlate(ctx);
    const ImVec2 at = WorldToWindow(glm::mix(plate.Centre(), plate.hi, 0.5f));
    ctx->MouseMoveToPos(at);
    const RayHit hit = ui::SurfaceUnderCursor(*s_App);
    IM_CHECK_SILENT(hit.hit);
    ctx->KeyDown(ImGuiMod_Shift);
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->KeyUp(ImGuiMod_Shift);
    s_App->camera->FinishAnimation();
    ctx->Yield(2);
    const Camera& cam = *s_App->camera;
    IM_CHECK(glm::length(cam.GetTarget() - hit.point) < 1e-3f * plate.Size());
    // Looking straight down the face's normal.
    IM_CHECK(glm::dot(cam.GetForward(), -glm::normalize(hit.normal)) > 0.999f);
  };

  // Entering simulation or sketch mode drops an armed measure tool — it owns
  // the viewport while active and those modes have no toggle to disarm it.
  t = IM_REGISTER_TEST(engine, "measure", "cleared_on_mode_entry");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);

    s_App->measure.active = true;
    ui::EnterSimulation(*s_App);
    ctx->Yield();
    IM_CHECK(!s_App->measure.active);
    ui::ExitSimulation(*s_App);
    ctx->Yield();

    s_App->measure.active = true;
    ctx->SetRef("//##MainMenuBar");
    EnterSketchOnPlane(ctx, 0);
    ctx->Yield();
    IM_CHECK(!s_App->measure.active);
    s_App->sketchEdit = ui::SketchEditState{}; // leave sketch edit
    // Entering the sketch aligned the camera with an animation; don't leak it
    // into the next test's camera framing (it overrides setters until done).
    s_App->camera->StopAnimation();
    ctx->Yield();
  };

  // The report this workstream started from: two edges meeting at a corner
  // measured "Distance: 0.000 mm (nearest) / dx 0 dy 0 dz 0". True, and
  // useless — they touch, and the question was the 90 degrees between them.
  // The readout computes both and leads with whichever is not degenerate.
  t = IM_REGISTER_TEST(engine, "measure", "touching_leads_with_the_angle");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx); // 2x2x2 at the origin
    const uint64_t id = Doc()->GetFeature(0)->GetId();

    // Two ADJACENT faces of the box: they share an edge, so the minimum
    // distance between them is exactly zero and the angle is the answer.
    const Body& body = Doc()->GetBodies()[0];
    std::string px, py, nx;
    for (const auto& [idx, name] : body.elementMap.names) {
      const auto f = Measure::DescribeFaceAt(body, idx);
      if (!f)
        continue;
      if (f->normal.x > 0.99f)
        px = name;
      else if (f->normal.x < -0.99f)
        nx = name;
      else if (f->normal.y > 0.99f)
        py = name;
    }
    IM_CHECK(!px.empty() && !py.empty() && !nx.empty());

    s_App->measure = ui::MeasureState{};
    s_App->measure.active = true;
    s_App->measure.picked.push_back(
        ui::MeasureState::Element::OfFace(ElementRef{id, px}));
    s_App->measure.picked.push_back(
        ui::MeasureState::Element::OfFace(ElementRef{id, py}));
    ui::UpdateMeasureReadout(*s_App);
    ctx->Yield();
    const std::string touching = s_App->measure.readout;
    // The angle comes FIRST, and the zero is labelled as contact rather than
    // presented as a measurement.
    IM_CHECK(touching.rfind("Angle:", 0) == 0);
    IM_CHECK(touching.find("90") != std::string::npos);
    IM_CHECK(touching.find("perpendicular") != std::string::npos);
    IM_CHECK(touching.find("touching") != std::string::npos);
    IM_CHECK(touching.find("(nearest)") == std::string::npos);
    // Three zero deltas are a line that says nothing; it is suppressed.
    IM_CHECK(touching.find("dx ") == std::string::npos);

    // Two OPPOSITE faces: 2 mm apart and parallel, so the distance leads and
    // is labelled parallel — for parallel elements the minimum separation IS
    // the separation, everywhere, not "the nearest of many".
    s_App->measure.picked[1] =
        ui::MeasureState::Element::OfFace(ElementRef{id, nx});
    ui::UpdateMeasureReadout(*s_App);
    ctx->Yield();
    const std::string apart = s_App->measure.readout;
    IM_CHECK(apart.rfind("Distance:", 0) == 0);
    IM_CHECK(apart.find("(parallel)") != std::string::npos);
    IM_CHECK(apart.find("dx ") != std::string::npos); // the breakdown is back
    IM_CHECK(apart.find("Angle:") != std::string::npos); // still reported
    IM_CHECK(apart.find("180") != std::string::npos);    // outward normals

    s_App->measure = ui::MeasureState{};
  };

  // Phase 4c: a corner is measurable, and it is the one measurable that is a
  // POINT — which is what point picking was ever wanted for. Named by the two
  // edges meeting there, because the ElementMap names faces and edges and not
  // vertices, so a raw vertex would be the only measurement here that does
  // not survive a regen.
  t = IM_REGISTER_TEST(engine, "measure", "a_corner_is_a_measurable_point");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx); // 2x2x2 at the origin
    const uint64_t id = Doc()->GetFeature(0)->GetId();
    const Body& body = Doc()->GetBodies()[0];

    // Two corners of the same face, from the kernel's own enumeration.
    std::vector<CADShape::FaceCorner> corners;
    body.shape.FaceCorners(0, corners);
    IM_CHECK_EQ(corners.size(), (size_t)4);
    const auto refsFor = [&](const CADShape::FaceCorner& c) {
      const std::string* a = body.elementMap.EdgeNameOf(c.edgeA);
      const std::string* b = body.elementMap.EdgeNameOf(c.edgeB);
      return std::pair<ElementRef, ElementRef>{ElementRef{id, a ? *a : ""},
                                               ElementRef{id, b ? *b : ""}};
    };
    // The two furthest apart on that face — a face diagonal.
    size_t bi = 0, bj = 1;
    float farthest = 0.0f;
    for (size_t i = 0; i < corners.size(); i++)
      for (size_t j = i + 1; j < corners.size(); j++) {
        const float d = glm::distance(corners[i].point, corners[j].point);
        if (d > farthest) {
          farthest = d;
          bi = i;
          bj = j;
        }
      }

    s_App->measure = ui::MeasureState{};
    s_App->measure.active = true;
    const auto ra = refsFor(corners[bi]);
    const auto rb = refsFor(corners[bj]);
    s_App->measure.picked.push_back(
        ui::MeasureState::Element::OfCorner(ra.first, ra.second));
    ui::UpdateMeasureReadout(*s_App);
    ctx->Yield();
    // ONE corner reports a coordinate — the thing no face or edge can say,
    // and the whole reason anyone asked for point picking.
    IM_CHECK(s_App->measure.readout.rfind("At ", 0) == 0);
    IM_CHECK(ui::MeasureElementLabel(*s_App, s_App->measure.picked[0]) ==
             "corner");

    s_App->measure.picked.push_back(
        ui::MeasureState::Element::OfCorner(rb.first, rb.second));
    ui::UpdateMeasureReadout(*s_App);
    ctx->Yield();
    // A 2x2 face's diagonal.
    IM_CHECK(s_App->measure.readout.find("Distance:") != std::string::npos);
    IM_CHECK_LE(std::abs(glm::distance(s_App->measure.dimension.a,
                                       s_App->measure.dimension.b) -
                         farthest),
                1e-3f);
    // ...and it draws, like every other measurement.
    std::vector<PrimVertex> prims;
    ui::AppendMeasureOverlay(*s_App, prims);
    IM_CHECK(!prims.empty());

    // A corner is a POINT, so every distance kind agrees about it — there is
    // no near end and far end of a point to disagree over.
    const float minD =
        glm::distance(s_App->measure.dimension.a, s_App->measure.dimension.b);
    for (const auto kind :
         {Measure::DistanceKind::Maximum, Measure::DistanceKind::Centres}) {
      s_App->measure.distanceKind = kind;
      ui::UpdateMeasureReadout(*s_App);
      ctx->Yield();
      IM_CHECK_LE(std::abs(glm::distance(s_App->measure.dimension.a,
                                         s_App->measure.dimension.b) -
                           minD),
                  1e-3f);
    }
    s_App->measure.distanceKind = Measure::DistanceKind::Minimum;

    // Two edges that do not meet resolve to nothing, and the tool says so
    // rather than measuring from a point it invented.
    s_App->measure.picked.clear();
    s_App->measure.picked.push_back(ui::MeasureState::Element::OfCorner(
        ra.first, ElementRef{id, "not-an-edge"}));
    ui::UpdateMeasureReadout(*s_App);
    ctx->Yield();
    IM_CHECK(s_App->measure.readout.find("no longer meet") !=
             std::string::npos);

    s_App->measure = ui::MeasureState{};
    ctx->Yield();
  };

  // M6: measuring stops being read-only. The point of measuring a gap is
  // usually to make something else depend on it.
  t = IM_REGISTER_TEST(engine, "measure", "copy_and_make_a_variable");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx); // 2x2x2 at the origin
    const uint64_t id = Doc()->GetFeature(0)->GetId();
    const Body& body = Doc()->GetBodies()[0];
    std::string px, nx;
    for (const auto& [idx, name] : body.elementMap.names) {
      const auto f = Measure::DescribeFaceAt(body, idx);
      if (!f)
        continue;
      if (f->normal.x > 0.99f)
        px = name;
      else if (f->normal.x < -0.99f)
        nx = name;
    }
    IM_CHECK(!px.empty() && !nx.empty());

    s_App->measure = ui::MeasureState{};
    s_App->measure.active = true;
    s_App->measure.picked.push_back(
        ui::MeasureState::Element::OfFace(ElementRef{id, px}));
    s_App->measure.picked.push_back(
        ui::MeasureState::Element::OfFace(ElementRef{id, nx}));
    ui::UpdateMeasureReadout(*s_App);
    ctx->Yield();

    // The NUMBER and its unit, with no sentence around it — what gets pasted
    // into a dimension field, which parses it as an expression. The unit has
    // to be there: the number is in the reader's DISPLAY unit and a bare one
    // is read as storage, so on an inch document "1" meant 1 mm, not 25.4.
    const std::string copied = ui::MeasuredValueForClipboard(*s_App);
    IM_CHECK_STR_EQ(copied.c_str(), "2mm");

    // ...and the same number as a variable, in STORAGE units, so it does not
    // change meaning when the document's display units do.
    std::string why;
    IM_CHECK(ui::CreateVariableFromMeasurement(*s_App, "gap", &why));
    ctx->Yield(2);
    const Parameter* gap = nullptr;
    for (const Parameter& pv : s_App->projectParameters)
      if (pv.name == "gap")
        gap = &pv;
    IM_CHECK(gap != nullptr);
    IM_CHECK_STR_EQ(gap->expression.c_str(), "2");

    // Nothing measured: refused with a reason, not a variable holding zero.
    s_App->measure.picked.clear();
    ui::UpdateMeasureReadout(*s_App);
    ctx->Yield();
    IM_CHECK(ui::MeasuredValueForClipboard(*s_App).empty());
    IM_CHECK(!ui::CreateVariableFromMeasurement(*s_App, "nothing", &why));
    IM_CHECK(why.find("Measure two things") != std::string::npos);
    // ...and so is a nameless one, and one the expression engine will not
    // accept as a name.
    IM_CHECK(!ui::CreateVariableFromMeasurement(*s_App, "", &why));
    s_App->measure.picked.push_back(
        ui::MeasureState::Element::OfFace(ElementRef{id, px}));
    s_App->measure.picked.push_back(
        ui::MeasureState::Element::OfFace(ElementRef{id, nx}));
    ui::UpdateMeasureReadout(*s_App);
    ctx->Yield();
    IM_CHECK(!ui::CreateVariableFromMeasurement(*s_App, "2bad name", &why));
    IM_CHECK(why.find("usable variable name") != std::string::npos);

    s_App->measure = ui::MeasureState{};
    ctx->Yield();
  };

  // M5: whole parts measure. "How far apart are these two parts" is the most
  // natural question in an assembly; Measure::ContactBetween has answered it
  // since I4 for the interference report, and the tool's armed kinds were
  // Face|Edge, so the pick was simply refused.
  t = IM_REGISTER_TEST(engine, "measure", "whole_bodies_and_parts");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx); // 2x2x2 at the origin
    const uint64_t id = Doc()->GetFeature(0)->GetId();

    // A whole BODY on a part tab, seeded from the tree selection — which is
    // how you name a body when a viewport click would land on a face.
    s_App->measure = ui::MeasureState{};
    s_App->selection.Clear();
    s_App->selection.items.push_back({ui::SelectionItem::Kind::Body, id, {}});
    ctx->SetRef("//##DockHost");
    ctx->ItemClick("**/###tb_measure");
    ctx->Yield();
    IM_CHECK_EQ(s_App->measure.picked.size(), (size_t)1);
    IM_CHECK(s_App->measure.picked[0].Whole());
    // A whole part reports what a part HAS, not what one face of it is.
    IM_CHECK(s_App->measure.readout.find("Volume:") != std::string::npos);
    IM_CHECK(s_App->measure.readout.find("Bounding box:") != std::string::npos);
    IM_CHECK(ui::MeasureElementLabel(*s_App, s_App->measure.picked[0])
                 .find("(body)") != std::string::npos);

    // Two whole occurrences on an assembly tab, 10 apart.
    const uint64_t partSlotId = s_App->parts[0].id;
    ui::AddAssembly(*s_App, "Asm");
    ctx->Yield();
    IM_CHECK(s_App->assembly != nullptr);
    Occurrence o1;
    o1.partId = partSlotId;
    o1.fixed = true;
    const uint64_t occ1 = s_App->assembly->AddOccurrence(o1);
    Occurrence o2;
    o2.partId = partSlotId;
    o2.position = glm::vec3(10.0f, 0.0f, 0.0f);
    const uint64_t occ2 = s_App->assembly->AddOccurrence(o2);
    s_App->assembly->BumpVersion();
    ctx->Yield(3);

    s_App->measure = ui::MeasureState{};
    s_App->measure.active = true;
    s_App->measure.picked.push_back(
        ui::MeasureState::Element::OfOccurrence(occ1));
    s_App->measure.picked.push_back(
        ui::MeasureState::Element::OfOccurrence(occ2));
    ui::UpdateMeasureReadout(*s_App);
    ctx->Yield();
    // Two 2 mm cubes 10 apart: 8 mm of clear air between them.
    IM_CHECK(s_App->measure.readout.find("Distance:") != std::string::npos);
    IM_CHECK(s_App->measure.readout.find("8 mm") != std::string::npos);
    // No angle: a whole part points every way at once, so there is no
    // direction to take one against — and none is claimed.
    IM_CHECK(s_App->measure.readout.find("Angle:") == std::string::npos);
    std::vector<PrimVertex> prims;
    ui::AppendMeasureOverlay(*s_App, prims);
    IM_CHECK(!prims.empty());

    // Move one INTO the other: a clash reports as a clash. "0 mm apart"
    // describes a clash and a touch identically, and they are not the same.
    Occurrence* moved = s_App->assembly->FindById(occ2);
    IM_CHECK(moved != nullptr);
    moved->position = glm::vec3(1.0f, 0.0f, 0.0f);
    s_App->assembly->BumpVersion();
    ctx->Yield(3);
    ui::UpdateMeasureReadout(*s_App);
    ctx->Yield();
    IM_CHECK(s_App->measure.readout.rfind("CLASH", 0) == 0);
    IM_CHECK(s_App->measure.readout.find("overlapping by") !=
             std::string::npos);

    s_App->measure = ui::MeasureState{};
    s_App->selection.Clear();
    ctx->Yield();
  };

  // M4b/M4c: measure joins the selection model, and says what you picked in
  // words. Every other tool has seeded from the selection since U7b;
  // ToggleMeasure opened with `s.measure = MeasureState{}`, which DISCARDS
  // the selection rather than consuming it, so selecting two faces and
  // hitting the shortcut made you click both again.
  t = IM_REGISTER_TEST(engine, "measure", "seeds_from_selection_and_names");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx); // 2x2x2 at the origin
    const uint64_t id = Doc()->GetFeature(0)->GetId();
    const Body& body = Doc()->GetBodies()[0];
    std::string top, side, anEdge;
    for (const auto& [idx, name] : body.elementMap.names) {
      const auto f = Measure::DescribeFaceAt(body, idx);
      if (!f)
        continue;
      if (glm::dot(glm::dvec3(f->normal), conv::kWorldUp) > 0.99)
        top = name;
      else if (f->normal.x > 0.99f)
        side = name;
    }
    for (const auto& [idx, name] : body.elementMap.edgeNames) {
      (void)idx;
      anEdge = name;
      break;
    }
    IM_CHECK(!top.empty() && !side.empty() && !anEdge.empty());

    // Select two faces the ordinary way, THEN arm measure.
    s_App->measure = ui::MeasureState{};
    s_App->selection.Clear();
    s_App->selection.items.push_back(
        {ui::SelectionItem::Kind::Face, 0, ElementRef{id, top}});
    s_App->selection.items.push_back(
        {ui::SelectionItem::Kind::Face, 0, ElementRef{id, side}});
    // Through the toolbar button, which is the path a person takes.
    ctx->SetRef("//##DockHost");
    ctx->ItemClick("**/###tb_measure");
    ctx->Yield();
    IM_CHECK(s_App->measure.active);
    IM_CHECK_EQ(s_App->measure.picked.size(), (size_t)2);
    IM_CHECK(!s_App->measure.readout.empty());
    // Pick ORDER is what makes one of them `a` and the other `b`, and the
    // selection set has always preserved it.
    IM_CHECK_STR_EQ(s_App->measure.picked[0].ref.name.c_str(), top.c_str());
    IM_CHECK_STR_EQ(s_App->measure.picked[1].ref.name.c_str(), side.c_str());

    // M4c: the rows are readable. The stable name is the identity and the
    // tooltip; it is not what a person is asked to read.
    const std::string label =
        ui::MeasureElementLabel(*s_App, s_App->measure.picked[0]);
    IM_CHECK(label.find("top face") != std::string::npos);
    IM_CHECK(label.find("/face") == std::string::npos); // no toponame
    const std::string edgeLabel = ui::MeasureElementLabel(
        *s_App, ui::MeasureState::Element::OfEdge(ElementRef{id, anEdge}));
    IM_CHECK(edgeLabel.find("edge") != std::string::npos);
    IM_CHECK(edgeLabel.find(";U") == std::string::npos);

    // Toggling off and on again with nothing selected starts empty — the
    // seed consumes a selection, it does not invent one.
    ctx->ItemClick("**/###tb_measure"); // off
    s_App->selection.Clear();
    ctx->ItemClick("**/###tb_measure"); // on
    ctx->Yield();
    IM_CHECK_EQ(s_App->measure.picked.size(), (size_t)0);

    s_App->measure = ui::MeasureState{};
    s_App->selection.Clear();
    ctx->Yield();
  };

  // M4: a measurement you can keep, a distance that says WHICH distance it
  // is, and a third pick that adds up instead of being refused.
  t = IM_REGISTER_TEST(engine, "measure", "pin_qualifiers_and_totals");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx); // 2x2x2 at the origin
    const uint64_t id = Doc()->GetFeature(0)->GetId();
    const Body& body = Doc()->GetBodies()[0];
    std::string px, nx;
    for (const auto& [idx, name] : body.elementMap.names) {
      const auto f = Measure::DescribeFaceAt(body, idx);
      if (!f)
        continue;
      if (f->normal.x > 0.99f)
        px = name;
      else if (f->normal.x < -0.99f)
        nx = name;
    }
    IM_CHECK(!px.empty() && !nx.empty());

    s_App->measure = ui::MeasureState{};
    s_App->measure.active = true;
    s_App->measure.picked.push_back(
        ui::MeasureState::Element::OfFace(ElementRef{id, px}));
    s_App->measure.picked.push_back(
        ui::MeasureState::Element::OfFace(ElementRef{id, nx}));
    ui::UpdateMeasureReadout(*s_App);
    ctx->Yield();
    // Opposite faces of a 2 mm box: 2 apart at the closest, and the readout
    // names which distance that is.
    IM_CHECK(s_App->measure.readout.find("(parallel)") != std::string::npos);

    // Maximum is a different number and says so. This is the clearance
    // question, and a minimum-only tool answers it plausibly and wrongly.
    s_App->measure.distanceKind = Measure::DistanceKind::Maximum;
    ui::UpdateMeasureReadout(*s_App);
    ctx->Yield();
    IM_CHECK(s_App->measure.readout.find("(maximum)") != std::string::npos);
    const float farDist =
        glm::distance(s_App->measure.dimension.a, s_App->measure.dimension.b);
    s_App->measure.distanceKind = Measure::DistanceKind::Centres;
    ui::UpdateMeasureReadout(*s_App);
    ctx->Yield();
    IM_CHECK(s_App->measure.readout.find("(centre to centre)") !=
             std::string::npos);
    const float mid =
        glm::distance(s_App->measure.dimension.a, s_App->measure.dimension.b);
    IM_CHECK(farDist > mid); // corner-to-corner beats centre-to-centre

    // Pin it: the measurement is kept, the picks are cleared for the next
    // one, and the tool stays armed.
    ui::PinMeasurement(*s_App);
    ctx->Yield();
    IM_CHECK_EQ(s_App->measure.pinned.size(), (size_t)1);
    IM_CHECK_EQ(s_App->measure.picked.size(), (size_t)0);
    IM_CHECK(s_App->measure.active);
    // A pin keeps the qualifier it was TAKEN with, not whatever the live
    // control says later.
    IM_CHECK(s_App->measure.pinned[0].kind == Measure::DistanceKind::Centres);
    s_App->measure.distanceKind = Measure::DistanceKind::Minimum;

    // ...and it draws.
    std::vector<PrimVertex> prims;
    ui::AppendMeasureOverlay(*s_App, prims);
    IM_CHECK(!prims.empty());

    // Three picks TOTAL instead of refusing. "3 elements selected - keep two
    // for a distance" was a refusal with no reason and no alternative; weld
    // length and coating area are real questions a pair cannot answer.
    std::vector<std::string> edges;
    for (const auto& [idx, name] : body.elementMap.edgeNames) {
      (void)idx;
      edges.push_back(name);
      if (edges.size() == 3)
        break;
    }
    IM_CHECK_EQ(edges.size(), (size_t)3);
    for (const std::string& n : edges)
      s_App->measure.picked.push_back(
          ui::MeasureState::Element::OfEdge(ElementRef{id, n}));
    ui::UpdateMeasureReadout(*s_App);
    ctx->Yield();
    IM_CHECK(s_App->measure.readout.find("Total length of 3 edges") !=
             std::string::npos);

    // A face mixed in refuses, and says why an area plus a length is not a
    // quantity rather than printing one of them.
    s_App->measure.picked.push_back(
        ui::MeasureState::Element::OfFace(ElementRef{id, px}));
    ui::UpdateMeasureReadout(*s_App);
    ctx->Yield();
    IM_CHECK(s_App->measure.readout.find("do not add up") != std::string::npos);

    // Deleting the measured geometry drops the pin rather than leaving a
    // stale dimension over a model that no longer has that face.
    s_App->measure.picked.clear();
    s_App->commands->Execute(std::make_unique<RemoveFeatureCommand>(0), *Doc());
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->measure.pinned.size(), (size_t)0);

    s_App->measure = ui::MeasureState{};
    ctx->Yield();
  };

  // M3: the element under the cursor is measured live, against what is
  // already picked, and drawn dimmed — so you can sweep a face and read the
  // gap without committing, and see what a click is about to give you.
  //
  // This is GUI-only by nature: it exists under a hovering cursor, and an
  // RPC cannot leave one there (the test engine hands the mouse back to the
  // real pointer the moment its action ends). So the test IS the
  // verification, not a stand-in for one.
  t = IM_REGISTER_TEST(engine, "measure", "hover_previews_before_the_click");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx); // 2x2x2 at the origin
    glm::dvec3 mn, mx;
    Doc()->GetBodies()[0].shape.GetBoundingBox(mn, mx);
    const glm::vec3 c = (mn + mx) * 0.5;

    // Look down at the top face from a slight angle so it is clear to hit.
    s_App->camera->StopAnimation();
    s_App->camera->SetTarget(c);
    s_App->camera->SetUp(glm::vec3(0, 1, 0));
    s_App->camera->SetPosition(c + glm::normalize(glm::vec3(0.4f, 1.0f, 0.5f)) *
                                       float(glm::length(mx - mn)) * 5.0f);
    ctx->Yield();

    s_App->measure = ui::MeasureState{};
    s_App->measure.active = true;
    ctx->Yield();

    // Nothing picked: hovering reads out that element's OWN measure. The
    // cheapest possible "what is this", and it costs no click.
    const glm::vec3 top(c.x, mx.y, c.z);
    ctx->MouseMoveToPos(WorldToWindow(top));
    ctx->Yield(2);
    IM_CHECK(s_App->measure.hover.has);
    IM_CHECK(!s_App->measure.hover.readout.empty());
    IM_CHECK(s_App->measure.hover.readout.find("area") != std::string::npos);
    IM_CHECK(s_App->measure.picked.empty()); // hovering commits nothing

    // The cached key means a stationary cursor recomputes nothing. Clear the
    // answer by hand and yield: an unchanged key must leave it cleared.
    s_App->measure.hover.readout = "SENTINEL";
    ctx->Yield(2);
    IM_CHECK_STR_EQ(s_App->measure.hover.readout.c_str(), "SENTINEL");

    // Commit that one, then hover a DIFFERENT face: the preview becomes the
    // pair measurement, with a drawable dimension, still without a click.
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield();
    IM_CHECK_EQ(s_App->measure.picked.size(), (size_t)1);

    const glm::vec3 side(mx.x, c.y, c.z);
    ctx->MouseMoveToPos(WorldToWindow(side));
    ctx->Yield(2);
    IM_CHECK(s_App->measure.hover.has);
    IM_CHECK(!s_App->measure.hover.readout.empty());
    // Two adjacent faces of a box: touching, so the preview leads with the
    // angle exactly as the committed readout would.
    IM_CHECK(s_App->measure.hover.readout.rfind("Angle:", 0) == 0);
    IM_CHECK_EQ(s_App->measure.picked.size(), (size_t)1); // still uncommitted

    // The preview is DRAWN, and it is drawn as well as the committed
    // measurement rather than instead of it.
    std::vector<PrimVertex> prims;
    ui::AppendMeasureOverlay(*s_App, prims);
    IM_CHECK(!prims.empty());

    // Hovering something already picked previews nothing: measuring an
    // element against itself is a zero nobody asked for.
    ctx->MouseMoveToPos(WorldToWindow(top));
    ctx->Yield(2);
    IM_CHECK(s_App->measure.hover.readout.empty());

    s_App->measure = ui::MeasureState{};
    ctx->Yield();
  };

  // ...and so does a tab switch. A measured element is an ElementRef into the
  // document that was on screen; carried to another tab it resolves against
  // nothing, while the readout keeps displaying the old distance over
  // geometry that was never measured. ResetActiveTabUiState cleared the
  // selection, slot picks, sketch edit and simulation mode, and missed this.
  t = IM_REGISTER_TEST(engine, "measure", "cleared_on_tab_switch");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    const uint64_t boxId = Doc()->GetFeature(0)->GetId();

    s_App->measure.active = true;
    s_App->measure.picked.push_back(
        ui::MeasureState::Element::OfFace(ElementRef{boxId, "1/face0"}));
    s_App->measure.picked.push_back(
        ui::MeasureState::Element::OfFace(ElementRef{boxId, "1/face1"}));
    ui::UpdateMeasureReadout(*s_App);
    ctx->Yield();
    IM_CHECK(!s_App->measure.readout.empty()); // it measured something

    ui::AddPart(*s_App, "Part 2");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->measure.picked.size(), (size_t)0);
    IM_CHECK(s_App->measure.readout.empty());
    IM_CHECK(!s_App->measure.hasDistanceLine);
  };

  // Simulation is the one workspace that emits numbers a person would act on,
  // and its setup defaults were world literals: gravity along -Z (sideways,
  // since world up is +Y), a force direction chosen before the face was
  // picked, and a magnitude of 0 N that places a load doing nothing.

#ifdef HAVE_CAM
  t = IM_REGISTER_TEST(engine, "view", "standard_views_keep_the_pivot");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    // Modelled well away from the origin, which is where this went wrong.
    Doc()->AddFeature(std::make_unique<BoxFeature>(
        "Plate", glm::vec3(200, 100, 50), 60, 40, 12));
    ctx->Yield(2);
    ui::FitCameraToDocument(*s_App);
    ctx->Yield(4);
    const glm::vec3 fitted = s_App->camera->GetTarget();
    IM_CHECK(glm::length(fitted) > 100.0f); // it really is off the origin

    ctx->MenuClick("View/Standard Views/Front");
    // AlignToFace animates, on the wall clock: wait for it to land.
    WaitFor(ctx, "the view to land",
            [] { return !s_App->camera->IsAnimating(); });
    ctx->LogInfo("target after Front: %.1f %.1f %.1f",
                 s_App->camera->GetTarget().x, s_App->camera->GetTarget().y,
                 s_App->camera->GetTarget().z);
    IM_CHECK(glm::length(s_App->camera->GetTarget() - fitted) < 1.0f);
    // …and it did turn: looking along -kWorldFront, at the part's front.
    const glm::vec3 fwd = glm::normalize(s_App->camera->GetForward());
    IM_CHECK(glm::length(fwd + glm::vec3(conv::kWorldFront)) < 0.02f);
  };

  // set_camera can leave any lens on the camera, and nothing else in the
  // window sets one: View says so while it is not the default, and both that
  // row and a named view go back (docs/rendering/README.md#the-lens).
  t = IM_REGISTER_TEST(engine, "viewport", "an_odd_lens_can_be_put_back");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    Doc()->AddFeature(
        std::make_unique<BoxFeature>("Plate", glm::vec3(0, 0, 0), 60, 40, 12));
    ctx->Yield(2);
    ui::FitCameraToDocument(*s_App);
    ctx->Yield(2);
    ctx->MenuAction(ImGuiTestAction_Open, "View");
    IM_CHECK(!ctx->ItemExists("//##Menu_00/###reset_lens"));
    ctx->PopupCloseAll();

    // Around the plate through a wide lens, and still picked where it shows.
    s_App->camera->SetFOV(80.0f);
    ui::FitCameraToDocument(*s_App);
    ctx->Yield(2);
    ctx->MouseMoveToPos(WorldToWindow(s_App->camera->GetTarget()));
    ctx->Yield(2);
    IM_CHECK(ui::SurfaceUnderCursor(*s_App).hit);
    const float looks = s_App->camera->ViewDistance();
    ctx->MenuClick("View/###reset_lens");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->camera->GetFOV(), Camera::kDefaultFovDegrees);
    IM_CHECK(std::abs(s_App->camera->GetDistance() - looks) < 0.01f * looks);

    s_App->camera->SetFOV(8.0f);
    ctx->MenuClick("View/Standard Views/Front");
    WaitFor(ctx, "the view to land",
            [] { return !s_App->camera->IsAnimating(); });
    IM_CHECK_EQ(s_App->camera->GetFOV(), Camera::kDefaultFovDegrees);

    s_App->camera->SetFOV(8.0f);
    ctx->MenuClick("View/Reset Camera");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->camera->GetFOV(), Camera::kDefaultFovDegrees);
  };

#endif

  // Fit frames the model in the largest rectangle of the viewport nothing
  // draws over (docs/ui/README.md#viewport). It used to fit the WHOLE
  // viewport and then pan away from the tool window by half its width: the
  // view cube was never counted, a short window gave up the whole band
  // beside it, and in perspective the near end of a long part still reached
  // under the window. Read from ImGui, not from AppState, so a rect the app
  // records wrongly cannot agree with itself.
  static const auto fitIntoFreeRect = [](ImGuiTestContext* ctx,
                                         bool shortWindow) {
    ctx->SetRef("//##MainMenuBar");
    Doc()->AddFeature(std::make_unique<BoxFeature>(
        "Long", glm::vec3(40.0f, -10.0f, 5.0f), 200, 40, 20));
    ctx->Yield(2);
    const uint64_t id = Doc()->GetFeature(0)->GetId();
    // A tall window (the box's editor) beside the model, or a short one
    // (the Measure session's) above it.
    if (shortWindow)
      s_App->measure.active = true;
    else
      ui::OpenFeatureEditor(*s_App, id);
    s_App->camera->StopAnimation();
    s_App->camera->SnapToView(glm::normalize(glm::vec3(1.0f, -1.2f, 0.8f)),
                              glm::vec3(0.0f, 0.0f, 1.0f));
    ctx->Yield(6); // measured, anchored, and recorded for the fit

    ui::FitCameraToDocument(*s_App);
    s_App->camera->FinishAnimation();
    ctx->Yield(2);

    ImGuiWindow* tool = ImGui::FindWindowByName("###ToolWindow");
    ImGuiWindow* cube = ImGui::FindWindowByName("##ViewCube");
    IM_CHECK_SILENT(tool != nullptr && tool->Active);
    IM_CHECK_SILENT(cube != nullptr && cube->Active);
    const ImVec2 o = ImGui::GetMainViewport()->Pos;
    const auto rectOf = [&](ImGuiWindow* w) {
      return glm::vec4(w->Pos.x - o.x, w->Pos.y - o.y,
                       w->Pos.x - o.x + w->Size.x, w->Pos.y - o.y + w->Size.y);
    };
    const glm::vec4 toolRect = rectOf(tool), cubeRect = rectOf(cube);
    const glm::vec2 vp = s_App->viewportPos, vs = s_App->viewportSize;
    const glm::vec4 view(vp.x, vp.y, vp.x + vs.x, vp.y + vs.y);
    const glm::vec4 free = ui::LargestFreeRect(view, {toolRect, cubeRect});

    glm::vec2 lo(FLT_MAX), hi(-FLT_MAX);
    for (int i = 0; i < 8; i++) {
      const glm::vec3 p((i & 1) ? 240.0f : 40.0f, (i & 2) ? 30.0f : -10.0f,
                        (i & 4) ? 25.0f : 5.0f);
      const glm::vec2 sp = ui::WorldToScreen(*s_App, p);
      lo = glm::min(lo, sp);
      hi = glm::max(hi, sp);
    }
    ctx->LogInfo("model %.0f,%.0f..%.0f,%.0f  tool %.0f,%.0f..%.0f,%.0f  "
                 "cube %.0f,%.0f  free %.0f,%.0f..%.0f,%.0f",
                 lo.x, lo.y, hi.x, hi.y, toolRect.x, toolRect.y, toolRect.z,
                 toolRect.w, cubeRect.x, cubeRect.y, free.x, free.y, free.z,
                 free.w);
    const auto clear = [&](const glm::vec4& r) {
      return hi.x <= r.x + 0.5f || lo.x >= r.z - 0.5f || hi.y <= r.y + 0.5f ||
             lo.y >= r.w - 0.5f;
    };
    // Inside the viewport, and the whole silhouette's box clear of both
    // windows -- every corner, not the centre.
    IM_CHECK(lo.x >= view.x - 0.5f && lo.y >= view.y - 0.5f);
    IM_CHECK(hi.x <= view.z + 0.5f && hi.y <= view.w + 0.5f);
    IM_CHECK(clear(toolRect));
    IM_CHECK(clear(cubeRect));
    // ...and it still FILLS the free rect: shrinking the model would pass
    // every check above.
    const float fill = std::max((hi.x - lo.x) / (free.z - free.x),
                                (hi.y - lo.y) / (free.w - free.y));
    ctx->LogInfo("fills %.0f%% of the free rect", fill * 100.0f);
    IM_CHECK(fill >= 0.85f);
    if (shortWindow) {
      // The strip beside the window is what the old fit gave the model.
      // The band under it is wider, and the model used it.
      const float strip = toolRect.x - view.x;
      IM_CHECK(free.y >= toolRect.w - 0.5f); // the band under it won
      IM_CHECK(hi.x - lo.x > strip);
    }
    s_App->measure.active = false;
    s_App->editFeatureId = 0;
  };
  t = IM_REGISTER_TEST(engine, "viewport", "fit_lands_in_the_free_rect");
  t->TestFunc = [](ImGuiTestContext* ctx) { fitIntoFreeRect(ctx, false); };
  t = IM_REGISTER_TEST(engine, "viewport",
                       "fit_uses_the_band_under_a_short_window");
  t->TestFunc = [](ImGuiTestContext* ctx) { fitIntoFreeRect(ctx, true); };

  t = IM_REGISTER_TEST(engine, "viewport", "click_selects_facing_face");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();

    glm::dvec3 min, max;
    Doc()->GetBodies()[0].shape.GetBoundingBox(min, max);
    const glm::vec3 bodyCenter = (min + max) * 0.5;

    // File/New does not reset the camera, so the orbit/pan/zoom left by earlier
    // viewport tests leaks in (the default box is off-origin, so it can even
    // project behind a docked panel). Frame it deterministically: a clean iso
    // direction, centred on the box, far enough back (~2x the fit distance)
    // that the box stays small and the deselect click below lands on empty
    // space rather than the box itself.
    const float radius = glm::length(max - min) * 0.5f;
    s_App->camera->SetTarget(bodyCenter);
    s_App->camera->SetUp(glm::vec3(0.0f, 1.0f, 0.0f));
    s_App->camera->SetPosition(bodyCenter +
                               glm::normalize(glm::vec3(1.0f, 1.0f, 1.0f)) *
                                   radius * 5.0f);
    ctx->Yield();

    // Click the +X face's center pixel: the ray hits that face's interior, a
    // full half-extent from every edge. (The body-center pixel is unusable
    // since U1b: on a diagonal view it lines up with the near corner, whose
    // edges correctly outrank the face in the unified pick.)
    const glm::vec3 faceCenter(max.x, bodyCenter.y, bodyCenter.z);
    ctx->MouseMoveToPos(WorldToWindow(faceCenter));
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield();

    const Face* face = s_App->faceSelector->GetSelectedFace();
    IM_CHECK(face != nullptr);

    // Selected face must face the camera and sit on the near side of center
    glm::vec3 normal =
        s_App->faceSelector->GetFaceNormal(face->meshId, face->faceIndex);
    glm::vec3 toCamera =
        glm::normalize(s_App->camera->GetPosition() - face->center);
    IM_CHECK(glm::dot(normal, toCamera) > 0.3f);

    // Clicking empty space clears the selection
    ctx->MouseMoveToPos(ImVec2(WorldToWindow(bodyCenter).x,
                               ImGui::GetMainViewport()->Size.y * 0.92f));
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield();
    IM_CHECK(s_App->faceSelector->GetSelectedFace() == nullptr);
  };

  t = IM_REGISTER_TEST(engine, "section",
                       "assembly_cut_is_capped_and_centered");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    // Modeled a metre from the origin: a world-origin plane misses it.
    Doc()->AddFeature(std::make_unique<BoxFeature>(
        "Block", glm::vec3(1000, 0, 0), 40, 20, 20));
    const size_t asmIdx = ui::AddAssembly(*s_App, "Rig");
    ui::SetActivePart(*s_App, asmIdx);
    for (int i = 0; i < 2; i++) {
      Occurrence occ;
      occ.name = i ? "B2" : "B1";
      occ.partId = s_App->parts[0].id;
      occ.fixed = true;
      occ.position = glm::vec3(0.0f, i * 100.0f, 0.0f);
      s_App->assembly->AddOccurrence(occ);
    }
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->gpu.sectionCapMeshes.size(), (size_t)0);

    // The toolbar button opens the tool AND seeds the first cut.
    ToolbarClick(ctx, "###tb_section");
    ctx->Yield(3);
    IM_CHECK(s_App->sectionToolOpen);
    IM_CHECK_EQ(s_App->sections.size(), (size_t)1);

    // Derived, not zero: the plane sits inside the model's own span.
    glm::vec3 bmin, bmax;
    IM_CHECK(ui::VisibleSceneBounds(*s_App, bmin, bmax));
    const glm::vec4 p0 = ui::SectionPlaneOf(*s_App, s_App->sections[0]);
    const glm::vec3 n = glm::vec3(p0);
    IM_CHECK(p0.w > glm::dot(bmin, n) && p0.w < glm::dot(bmax, n));

    // One cap per cut body per occurrence — the whole point.
    IM_CHECK_EQ(s_App->gpu.sectionCapMeshes.size(), (size_t)2);

    // Reverse keeps the other side: same surface, opposite half-space.
    const uint64_t firstId = s_App->sections[0].id;
    ctx->SetRef("//Section###ToolWindow");
    ctx->ItemClick("**/###reverse");
    ctx->Yield(3);
    IM_CHECK(s_App->sections[0].reverse);
    const glm::vec4 p1 = ui::SectionPlaneOf(*s_App, s_App->sections[0]);
    IM_CHECK(glm::dot(glm::vec3(p1), n) < 0.0f); // flipped normal
    IM_CHECK_EQ(s_App->gpu.sectionCapMeshes.size(), (size_t)2); // still capped

    // A second cut, which must intersect the first (and trim its caps).
    ctx->ItemClick("###add");
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->sections.size(), (size_t)2);
    IM_CHECK(s_App->sections[1].id != firstId);
    IM_CHECK_GT(s_App->gpu.sectionCapMeshes.size(), (size_t)0);

    // Deleting a row takes its cut with it.
    ctx->ItemClick("###clear");
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->sections.size(), (size_t)0);
    IM_CHECK_EQ(s_App->gpu.sectionCapMeshes.size(), (size_t)0);
  };

  // A cut is a fragment discard, so the PICK has to be told about it too:
  // without that, hovering and clicking through a section answer with the
  // material the cut removed — which on an assembly is the housing you
  // sectioned to see past (docs/ui/selection.md#picking-through-a-section).
  // N ("look straight at the selected face") with the cursor on the CUT.
  // The cap is not a B-Rep face, so N used to find no hovered face on a part
  // (and did nothing) and the wall the ray entered through on an assembly
  // (and turned to a hidden wall). It must look straight at the cut plane —
  // on both tabs, which reach the cap through different candidates.
  t = IM_REGISTER_TEST(engine, "section", "n_looks_straight_at_the_cut");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    Doc()->AddFeature(
        std::make_unique<BoxFeature>("Block", glm::vec3(0, 0, 0), 40, 40, 20));
    ctx->Yield(2);
    const auto lookAtCut = [&]() {
      // Cut at z = 10: the kept half is below, the cap faces +Z.
      ui::ClearSections(*s_App);
      IM_CHECK(ui::AddSection(*s_App, 0) != 0);
      s_App->sections[0].offset = 10.0f;
      // Seen from above at a slant, so "straight at the cut" is a real turn.
      const glm::vec3 onCap(20.0f, 20.0f, 10.0f);
      s_App->camera->SetTarget(onCap);
      s_App->camera->SetUp(glm::vec3(0.0f, 0.0f, 1.0f));
      s_App->camera->SetPosition(onCap + glm::vec3(250.0f, -250.0f, 300.0f));
      ctx->Yield(3);
      ctx->MouseMoveToPos(WorldToWindow(onCap));
      ctx->Yield(2);
      IM_CHECK(s_App->pick.hoverCap);
      ctx->KeyPress(ImGuiKey_N);
      for (int i = 0; i < 600 && s_App->camera->IsAnimating(); i++)
        ctx->Yield();
      const glm::vec3 look = glm::normalize(s_App->camera->GetTarget() -
                                            s_App->camera->GetPosition());
      IM_CHECK(glm::dot(look, glm::vec3(0.0f, 0.0f, -1.0f)) > 0.999f);
      ui::ClearSections(*s_App);
      ctx->Yield(2);
    };
    lookAtCut(); // a part tab: the cap is a Body candidate
    const size_t asmIdx = ui::AddAssembly(*s_App, "Cut");
    ui::SetActivePart(*s_App, asmIdx);
    Occurrence occ;
    occ.name = "Block";
    occ.partId = s_App->parts[0].id;
    occ.fixed = true;
    s_App->assembly->AddOccurrence(occ);
    ctx->Yield(2);
    lookAtCut(); // an assembly tab: an Occurrence candidate
  };

  t = IM_REGISTER_TEST(engine, "section", "a_cut_picks_what_you_can_see");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    Doc()->AddFeature(
        std::make_unique<BoxFeature>("Block", glm::vec3(0, 0, 0), 40, 40, 20));
    const size_t asmIdx = ui::AddAssembly(*s_App, "Stack");
    ui::SetActivePart(*s_App, asmIdx);
    // Two copies stacked along Z, 100 mm apart: from straight above, one is
    // exactly behind the other.
    std::vector<uint64_t> occs;
    for (int i = 0; i < 2; i++) {
      Occurrence occ;
      occ.name = i ? "Upper" : "Lower";
      occ.partId = s_App->parts[0].id;
      occ.fixed = true;
      occ.position = glm::vec3(0.0f, 0.0f, i * 100.0f);
      occs.push_back(s_App->assembly->AddOccurrence(occ));
    }
    ctx->Yield(2);

    // Looking straight down at the lower block.
    const glm::vec3 lowerTop(20.0f, 20.0f, 20.0f);
    s_App->camera->SetTarget(lowerTop);
    s_App->camera->SetUp(glm::vec3(0.0f, 1.0f, 0.0f));
    s_App->camera->SetPosition(lowerTop + glm::vec3(0.0f, 0.0f, 600.0f));
    ctx->Yield(2);

    // Clicking there with no cut selects the UPPER block: it is in the way,
    // which is the whole point of sectioning it off.
    ctx->MouseMoveToPos(WorldToWindow(lowerTop));
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield();
    IM_CHECK_EQ(ui::SelectedOccurrenceId(*s_App), occs[1]);

    // Cut everything above z = 50 away: the upper block is gone entirely.
    const uint64_t sec = ui::AddSection(*s_App, 0);
    IM_CHECK(sec != 0);
    s_App->sections[0].offset = 50.0f;
    ctx->Yield(3);
    const glm::vec4 plane = ui::SectionPlaneOf(*s_App, s_App->sections[0]);
    IM_CHECK(glm::length(glm::vec3(plane) - glm::vec3(0, 0, 1)) < 1e-3f);
    IM_CHECK(std::abs(plane.w - 50.0f) < 1e-3f);

    // The same pixel now answers with the block you can actually see.
    ctx->MouseMoveToPos(WorldToWindow(lowerTop));
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield();
    IM_CHECK_EQ(ui::SelectedOccurrenceId(*s_App), occs[0]);

    ui::ClearSections(*s_App);
    ctx->Yield(2);
  };

  // The drag arrow, driven THROUGH THE VIEWPORT — a real mouse press at the
  // arrow's screen position, not a direct call into the handler.
  //
  // The first version of this test called ui::HandlePreviewHandleInput
  // itself and passed while the feature was broken for every user:
  // ViewportInput only routed clicks to the handle layer when a pending
  // FEATURE existed, so a section drag fell through to the picker and
  // selected whatever part sat behind the arrow. Testing the handler is not
  // testing the path.
  // P2: a cut can follow a datum plane and be tilted off it, and a source
  // that stops resolving stops the CUT rather than moving it somewhere else.
  t = IM_REGISTER_TEST(engine, "section", "datum_source_and_tilt");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    Doc()->AddFeature(
        std::make_unique<BoxFeature>("Block", glm::vec3(0, 0, 0), 40, 30, 20));
    auto datum = std::make_unique<DatumPlaneFeature>("D");
    datum->basePlane = PlaneType::XY;
    datum->offset = 6.0;
    Doc()->AddFeature(std::move(datum));
    ctx->Yield(2);
    // AFTER insertion: the document owns id assignment, so an id read from
    // the feature before AddFeature is not the one it ends up with.
    const uint64_t datumId = Doc()->GetFeature(1)->GetId();
    IM_CHECK(datumId != 0);

    ToolbarClick(ctx, "###tb_section");
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->sections.size(), (size_t)1);
    ui::AppState::SectionView& sec = s_App->sections[0];

    // Point it at the datum: the cut plane lands ON the datum, not on the
    // world origin.
    sec.planeId = datumId;
    sec.offset = 0.0f;
    ctx->Yield();
    glm::vec4 p = ui::SectionPlaneOf(*s_App, sec);
    IM_CHECK(std::abs(p.w - 6.0f) < 1e-3f);
    IM_CHECK(std::abs(p.z - 1.0f) < 1e-3f);
    IM_CHECK(ui::SectionSourceResolved(*s_App, sec));

    // Tilt 30 degrees: the normal turns, and the plane still passes through
    // the point it was pivoted about (dot(anchor, n) == d). A tilt that also
    // slid the cut would break the second check.
    sec.tiltU = 30.0f;
    ctx->Yield();
    p = ui::SectionPlaneOf(*s_App, sec);
    IM_CHECK(std::abs(p.z - 1.0f) > 1e-3f); // no longer straight up
    const glm::vec3 anchor(0.0f, 0.0f, 6.0f);
    IM_CHECK(std::abs(glm::dot(anchor, glm::vec3(p)) - p.w) < 1e-3f);

    // Delete the datum: the reference dangles, so the cut stops and says so
    // rather than quietly cutting along Z=0.
    Doc()->RemoveFeature(1);
    ctx->Yield(2);
    IM_CHECK(!ui::SectionSourceResolved(*s_App, s_App->sections[0]));
    const ClipPlaneArray planes = ui::SectionPlanes(*s_App);
    IM_CHECK(planes[0].w == 0.0f && planes[0].x == 0.0f &&
             planes[0].y == 0.0f && planes[0].z == 0.0f);
    ui::ClearSections(*s_App);
    s_App->sectionToolOpen = false;
  };

  // "To sketch" (docs/sketching/README.md#a-section-into-a-sketch): the
  // active cut becomes a sketch on its plane with the cut drawn in it as
  // locked construction, opened for editing. A cut that crosses no body is
  // refused in the window and makes nothing.
  t = IM_REGISTER_TEST(engine, "section", "to_sketch_draws_the_cut");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    Doc()->AddFeature(
        std::make_unique<BoxFeature>("Block", glm::vec3(0, 0, 0), 40, 30, 20));
    ctx->Yield(2);
    ToolbarClick(ctx, "###tb_section");
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->sections.size(), (size_t)1);
    s_App->sectionActiveId = s_App->sections[0].id;
    s_App->sections[0].offset = 500.0f; // above everything
    ctx->Yield();
    const size_t before = Doc()->FeatureCount();
    ctx->SetRef("//Section###ToolWindow");
    ctx->ItemClick("**/###tosketch");
    ctx->Yield(2);
    IM_CHECK_EQ(Doc()->FeatureCount(), before);
    IM_CHECK(s_App->sectionSketchMsg.find("crosses no body") !=
             std::string::npos);

    s_App->sections[0].offset = 10.0f;
    ctx->Yield();
    const glm::vec4 cut = ui::SectionPlaneOf(*s_App, s_App->sections[0]);
    ctx->ItemClick("**/###tosketch");
    ctx->Yield(3);
    IM_CHECK(s_App->sectionSketchMsg.empty());
    IM_CHECK_EQ(Doc()->FeatureCount(), before + 1);
    const auto* sk =
        dynamic_cast<const SketchFeature*>(Doc()->GetFeature(before));
    IM_CHECK(sk != nullptr);
    if (sk == nullptr)
      return;
    IM_CHECK(sk->GetError().empty());
    IM_CHECK_EQ(s_App->sketchEdit.activeSketchId, sk->GetId());
    IM_CHECK_EQ(sk->external.size(), (size_t)1);
    IM_CHECK(sk->external[0].kind == sketch::ExternalKind::Section);
    IM_CHECK_EQ(sk->external[0].genIds.size(), (size_t)4); // the box's sides
    for (uint32_t id : sk->external[0].genIds)
      IM_CHECK(sketch::IsConstruction(sk->entities[sk->IndexOfEntity(id)]));
    // On the cut: its normal, and its distance.
    const glm::dvec3 n = sk->plane.GetNormal();
    IM_CHECK(glm::length(n - glm::dvec3(glm::vec3(cut))) < 1e-6);
    IM_CHECK(std::abs(glm::dot(sk->plane.GetOrigin(), n) - cut.w) < 1e-4);
    s_App->sketchEdit = ui::SketchEditState{};
    ui::ClearSections(*s_App);
    s_App->sectionToolOpen = false;
  };

  // The pieces fit over a noisy scan's cut, drawn through the Section
  // tool's To sketch: a plate with two rounded corners and two sharp ones,
  // scanned with 0.03 mm of noise, comes back as its four lines and two
  // arcs (docs/sketching/README.md#the-pieces-fit).
  t = IM_REGISTER_TEST(engine, "section", "pieces_over_a_noisy_scan");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    const auto stl =
        std::filesystem::temp_directory_path() /
        ("lobole_gui_pieces_" + std::to_string(proc::CurrentPid()) + ".stl");
    {
      // The outline, a ring every 0.25 mm, and its outward normals.
      std::vector<glm::dvec2> ring, normal;
      const double sp = 0.25, r = 5.0, x = 20.0, y = 12.5, height = 10.0;
      const auto line = [&](glm::dvec2 a, glm::dvec2 b) {
        const int n = std::max(1, int(std::round(glm::length(b - a) / sp)));
        const glm::dvec2 d = glm::normalize(b - a);
        for (int i = 0; i < n; i++) {
          ring.push_back(a + (b - a) * (double(i) / n));
          normal.push_back({d.y, -d.x});
        }
      };
      const auto arc = [&](glm::dvec2 c, double a0) {
        const int n = int(std::round(angles::kPi / 2 * r / sp));
        for (int i = 0; i < n; i++) {
          const double t = a0 + angles::kPi / 2 * i / n;
          ring.push_back(c + r * glm::dvec2(std::cos(t), std::sin(t)));
          normal.push_back({std::cos(t), std::sin(t)});
        }
      };
      line({-x, -y}, {x - r, -y});
      arc({x - r, -y + r}, -angles::kPi / 2);
      line({x, -y + r}, {x, y});
      line({x, y}, {-x + r, y});
      arc({-x + r, y - r}, angles::kPi / 2);
      line({-x, y - r}, {-x, -y});
      std::mt19937 rng(3);
      std::normal_distribution<double> noise(0.0, 0.03);
      const int levels = int(std::round(height / sp));
      const size_t n = ring.size();
      std::vector<glm::vec3> pos;
      for (int z = 0; z <= levels; z++)
        for (size_t i = 0; i < n; i++) {
          const glm::dvec2 p = ring[i] + normal[i] * noise(rng);
          pos.emplace_back(float(p.x), float(p.y), float(height * z / levels));
        }
      std::vector<std::array<size_t, 3>> tris;
      for (int z = 0; z < levels; z++)
        for (size_t i = 0; i < n; i++) {
          const size_t a = z * n + i, b = z * n + (i + 1) % n;
          tris.push_back({a, b, b + n});
          tris.push_back({a, b + n, a + n});
        }
      const size_t bottom = pos.size();
      pos.emplace_back(0.0f, 0.0f, 0.0f);
      pos.emplace_back(0.0f, 0.0f, float(height));
      const size_t top = bottom + 1, topRing = size_t(levels) * n;
      for (size_t i = 0; i < n; i++) {
        tris.push_back({bottom, (i + 1) % n, i});
        tris.push_back({top, topRing + i, topRing + (i + 1) % n});
      }
      std::ofstream out(stl, std::ios::binary);
      const char header[80] = {};
      out.write(header, 80);
      const uint32_t count = static_cast<uint32_t>(tris.size());
      out.write(reinterpret_cast<const char*>(&count), 4);
      for (const auto& tri : tris) {
        const float nrm[3] = {0, 0, 0};
        out.write(reinterpret_cast<const char*>(nrm), 12);
        for (size_t k : tri)
          out.write(reinterpret_cast<const char*>(&pos[k]), 12);
        const char attr[2] = {};
        out.write(attr, 2);
      }
    }
    auto imp = std::make_unique<ImportFeature>("scan", stl.string());
    imp->keepOrigin = true;
    imp->upAxis = interchange::UpAxis::None;
    imp->representation = mesh::Representation::Mesh;
    Doc()->AddFeature(std::move(imp));
    ctx->Yield(2);
    IM_CHECK_EQ(Doc()->GetBodies().size(), (size_t)1);
    ToolbarClick(ctx, "###tb_section");
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->sections.size(), (size_t)1);
    s_App->sectionActiveId = s_App->sections[0].id;
    s_App->sections[0].offset = 5.0f;
    s_App->sectionSketchFit = sketch::SectionFit::Pieces;
    ctx->Yield();
    const size_t before = Doc()->FeatureCount();
    ctx->SetRef("//Section###ToolWindow");
    ctx->ItemClick("**/###tosketch");
    ctx->Yield(3);
    IM_CHECK(s_App->sectionSketchMsg.empty());
    const auto* sk =
        dynamic_cast<const SketchFeature*>(Doc()->GetFeature(before));
    IM_CHECK(sk != nullptr);
    if (sk == nullptr)
      return;
    IM_CHECK(sk->GetError().empty());
    const sketch::ExternalGeom& ext = sk->external[0];
    IM_CHECK(ext.fit == sketch::SectionFit::Pieces);
    IM_CHECK_EQ(ext.pieces.size(), (size_t)6);
    int arcs = 0;
    for (const sketch::PieceFit& p : ext.pieces)
      arcs += p.arc;
    IM_CHECK_EQ(arcs, 2);
    if (!GuiTestCaptureDir().empty()) {
      if (s_App->camera) {
        s_App->camera->FinishAnimation();
        s_App->camera->StopAnimation();
        s_App->camera->SetTarget(glm::vec3(0.0f, 0.0f, 5.0f));
        s_App->camera->SetUp(glm::vec3(0.0f, 1.0f, 0.0f));
        s_App->camera->SetPosition(glm::vec3(0.0f, 0.0f, 5.0f + 70.0f));
      }
      ctx->Yield(3);
      GuiShot(ctx, "section_pieces_noisy_scan");
    }
    s_App->sketchEdit = ui::SketchEditState{};
    ui::ClearSections(*s_App);
    s_App->sectionToolOpen = false;
    s_App->sectionSketchFit = sketch::SectionFit::Arcs;
    std::error_code ec;
    std::filesystem::remove(stl, ec);
  };

  // "Trace" (docs/sketching/README.md#tracing-a-section): a slot's cut
  // traced as two real lines and two real arcs, joined end to end, one undo
  // step; a traced line is picked in the viewport like any other; and when
  // the slot grows, the section follows it and the traced geometry stays
  // where it was drawn, section_fit saying it is off the cut.
  t = IM_REGISTER_TEST(engine, "section", "trace_draws_real_geometry");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    const auto slot = [](double half, double r) {
      auto sk =
          std::make_unique<SketchFeature>("Slot", SketchPlane(PlaneType::XY));
      sk->AddEntity(sketch::Line{{-half, -r}, {half, -r}});
      sk->AddEntity(
          sketch::Arc{{half, 0}, r, -angles::kPi / 2, angles::kPi / 2});
      sk->AddEntity(sketch::Line{{half, r}, {-half, r}});
      sk->AddEntity(
          sketch::Arc{{-half, 0}, r, angles::kPi / 2, 3 * angles::kPi / 2});
      return sk;
    };
    Doc()->AddFeature(slot(20.0, 6.0));
    const uint64_t slotSketch = Doc()->GetFeature(0)->GetId();
    Doc()->AddFeature(std::make_unique<ExtrudeFeature>(
        "Slot body", slotSketch, 20.0, ExtrudeMode::NewBody));
    ctx->Yield(2);
    IM_CHECK_EQ(Doc()->GetBodies().size(), (size_t)1);
    ToolbarClick(ctx, "###tb_section");
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->sections.size(), (size_t)1);
    s_App->sectionActiveId = s_App->sections[0].id;
    s_App->sections[0].offset = 10.0f;
    ctx->Yield();
    const size_t before = Doc()->FeatureCount();
    const size_t depth = s_App->commands->UndoDepth();
    ctx->SetRef("//Section###ToolWindow");
    GuiShot(ctx, "section_tool_trace_row");
    ctx->ItemClick("**/###tracesection");
    ctx->Yield(3);
    IM_CHECK(s_App->sectionSketchMsg.empty());
    IM_CHECK_EQ(Doc()->FeatureCount(), before + 1);
    IM_CHECK_EQ(s_App->commands->UndoDepth(), depth + 1); // one step
    auto* sk = dynamic_cast<SketchFeature*>(Doc()->GetFeature(before));
    IM_CHECK(sk != nullptr);
    if (sk == nullptr)
      return;
    IM_CHECK(sk->GetError().empty());
    IM_CHECK_EQ(sk->traced.size(), (size_t)4);
    int lines = 0, arcs = 0;
    std::map<uint32_t, sketch::Entity> drawn;
    for (const sketch::TracedFrom& tf : sk->traced) {
      const size_t idx = sk->IndexOfEntity(tf.entity);
      IM_CHECK(idx != std::numeric_limits<size_t>::max());
      if (idx == std::numeric_limits<size_t>::max())
        return;
      const sketch::Entity& e = sk->entities[idx];
      IM_CHECK(!sketch::IsConstruction(e));         // real geometry
      IM_CHECK(sk->GeneratedBy(tf.entity).empty()); // nothing owns it
      lines += std::holds_alternative<sketch::Line>(e);
      arcs += std::holds_alternative<sketch::Arc>(e);
      drawn[tf.entity] = e;
    }
    IM_CHECK_EQ(lines, 2);
    IM_CHECK_EQ(arcs, 2);
    size_t joints = 0;
    for (const sketch::Constraint& c : sk->constraints)
      joints += c.kind == sketch::ConstraintKind::Coincident;
    IM_CHECK_EQ(joints, (size_t)4);
    // Picked in the viewport like any line: its middle, clicked.
    IM_CHECK_EQ(s_App->sketchEdit.activeSketchId, sk->GetId());
    if (s_App->camera)
      s_App->camera->FinishAnimation();
    ctx->Yield(2);
    s_App->sketchEdit.tool = ui::SketchTool::Select;
    s_App->sketchEdit.selected.clear();
    uint32_t lineId = 0;
    glm::dvec2 mid(0.0);
    for (const auto& [id, e] : drawn)
      if (const auto* l = std::get_if<sketch::Line>(&e)) {
        lineId = id;
        mid = 0.5 * (l->a + l->b) + glm::dvec2(5.0, 0.0);
      }
    const glm::vec2 at =
        ui::SketchUVToScreen(*s_App, sk->plane, glm::vec2(mid));
    ctx->MouseMoveToPos(ImVec2(at.x, at.y));
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield(2);
    // The section's own line lies exactly under it (a B-Rep's cut is
    // exact): the real line still takes the first click.
    IM_CHECK_EQ(s_App->sketchEdit.selected.size(), (size_t)1);
    if (!s_App->sketchEdit.selected.empty())
      IM_CHECK_EQ(s_App->sketchEdit.selected[0].entity, lineId);
    s_App->sketchEdit.selected = {
        sketch::PointRef{lineId, sketch::kWholeEntity}};
    if (!GuiTestCaptureDir().empty()) {
      if (s_App->camera) {
        s_App->camera->FinishAnimation();
        s_App->camera->StopAnimation();
        s_App->camera->SetTarget(glm::vec3(0.0f, 0.0f, 10.0f));
        s_App->camera->SetUp(glm::vec3(0.0f, 1.0f, 0.0f));
        s_App->camera->SetPosition(glm::vec3(0.0f, 0.0f, 10.0f + 70.0f));
      }
      ctx->Yield(3);
      GuiShot(ctx, "section_trace_slot");
    }
    s_App->sketchEdit.selected.clear();
    const uint64_t traceId = sk->GetId();
    const std::vector<uint32_t> genBefore = sk->external[0].genIds;
    // The slot grows 2 mm along its length: the section is cut again.
    {
      const nlohmann::json b = DocumentIO::FeatureToJson(*Doc()->GetFeature(0));
      nlohmann::json a = DocumentIO::FeatureToJson(*slot(22.0, 6.0));
      a["id"] = b["id"];
      s_App->commands->Execute(std::make_unique<ModifyFeatureCommand>(0, b, a),
                               *Doc());
    }
    ctx->Yield(3);
    sk = dynamic_cast<SketchFeature*>(Doc()->FindFeatureById(traceId));
    IM_CHECK(sk != nullptr);
    if (sk == nullptr)
      return;
    IM_CHECK(sk->GetError().empty());
    // The section moved with the slot...
    bool sectionMoved = false;
    for (uint32_t g : sk->external[0].genIds)
      if (const auto* l =
              std::get_if<sketch::Line>(&sk->entities[sk->IndexOfEntity(g)]))
        sectionMoved = sectionMoved ||
                       std::abs(std::abs(l->a.x) - 22.0) < 1e-3 ||
                       std::abs(std::abs(l->b.x) - 22.0) < 1e-3;
    IM_CHECK(sectionMoved);
    // ...and the traced geometry did not.
    for (const auto& [id, e] : drawn) {
      const size_t idx = sk->IndexOfEntity(id);
      IM_CHECK(idx != std::numeric_limits<size_t>::max());
      if (idx == std::numeric_limits<size_t>::max())
        continue;
      for (uint8_t w = 0; w < 3; w++)
        IM_CHECK(glm::length(sketch::EntityPointUV(sk->entities[idx], w) -
                             sketch::EntityPointUV(e, w)) < 1e-9);
    }
    // section_fit: the arcs are off the cut now, the lines still on it.
    int off = 0;
    for (const sketch::TracedMiss& m : sketch::SectionFitReport(*sk))
      off += !m.cut || !m.miss.explained;
    IM_CHECK_EQ(off, 2);
    s_App->sketchEdit = ui::SketchEditState{};
    ui::ClearSections(*s_App);
    s_App->sectionToolOpen = false;
  };

  t = IM_REGISTER_TEST(engine, "section", "scan_relations_apply");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    // Trace opens the Scan relations session on what the traced slot
    // nearly is; Apply adds the ticked rows in one undo step, and a row
    // the solve took back is listed with why.
    ctx->SetRef("//##MainMenuBar");
    auto sk0 =
        std::make_unique<SketchFeature>("Slot", SketchPlane(PlaneType::XY));
    const double half = 20.0, r = 6.0;
    sk0->AddEntity(sketch::Line{{-half, -r}, {half, -r}});
    sk0->AddEntity(
        sketch::Arc{{half, 0}, r, -angles::kPi / 2, angles::kPi / 2});
    sk0->AddEntity(sketch::Line{{half, r}, {-half, r}});
    sk0->AddEntity(
        sketch::Arc{{-half, 0}, r, angles::kPi / 2, 3 * angles::kPi / 2});
    Doc()->AddFeature(std::move(sk0));
    const uint64_t slotSketch = Doc()->GetFeature(0)->GetId();
    Doc()->AddFeature(std::make_unique<ExtrudeFeature>(
        "Slot body", slotSketch, 20.0, ExtrudeMode::NewBody));
    ctx->Yield(2);
    ToolbarClick(ctx, "###tb_section");
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->sections.size(), (size_t)1);
    s_App->sectionActiveId = s_App->sections[0].id;
    s_App->sections[0].offset = 10.0f;
    ctx->Yield();
    const size_t before = Doc()->FeatureCount();
    ctx->SetRef("//Section###ToolWindow");
    ctx->ItemClick("**/###tracesection");
    ctx->Yield(3);
    auto* sk = dynamic_cast<SketchFeature*>(Doc()->GetFeature(before));
    IM_CHECK(sk != nullptr);
    if (sk == nullptr)
      return;
    IM_CHECK(s_App->sketchEdit.relationsOpen);
    if (s_App->camera) {
      s_App->camera->FinishAnimation();
      s_App->camera->StopAnimation();
      s_App->camera->SetTarget(glm::vec3(0.0f, 0.0f, 10.0f));
      s_App->camera->SetUp(glm::vec3(0.0f, 1.0f, 0.0f));
      s_App->camera->SetPosition(glm::vec3(0.0f, 0.0f, 10.0f + 70.0f));
    }
    ctx->Yield(3);
    ctx->SetRef("//Scan relations###ToolWindow");
    // The candidates the session lists are the RPC's.
    const auto rows = sketch::FindCandidates(*sk, {});
    IM_CHECK(!rows.empty());
    bool parallelOrLevel = false, tangent = false, radius = false;
    for (const sketch::Candidate& c : rows) {
      parallelOrLevel |= c.kind == sketch::CandidateKind::Parallel ||
                         c.kind == sketch::CandidateKind::Horizontal;
      tangent |= c.kind == sketch::CandidateKind::Tangent;
      radius |= c.kind == sketch::CandidateKind::Radius &&
                std::abs(c.nominal - 6.0) < 1e-9;
    }
    IM_CHECK(parallelOrLevel);
    IM_CHECK(tangent);
    IM_CHECK(radius);
    // A row under the cursor lights its entities.
    ctx->MouseMove("**/###tick", ImGuiTestOpFlags_NoCheckHoveredId);
    ctx->Yield(2);
    IM_CHECK(!s_App->sketchEdit.litEntities.empty());
    GuiShot(ctx, "scan_relations_rows");
    const size_t cons = sk->constraints.size();
    const size_t depth = s_App->commands->UndoDepth();
    ctx->ItemClick("**/###applyrelations");
    ctx->Yield(3);
    sk = dynamic_cast<SketchFeature*>(Doc()->GetFeature(before));
    IM_CHECK(sk != nullptr);
    if (sk == nullptr)
      return;
    IM_CHECK(s_App->sketchEdit.relationsApplied > 0);
    IM_CHECK_EQ(sk->constraints.size(),
                cons + s_App->sketchEdit.relationsApplied);
    IM_CHECK_EQ(s_App->commands->UndoDepth(), depth + 1); // one step
    IM_CHECK(sk->GetError().empty());
    GuiShot(ctx, "scan_relations_applied");
    ui::GlobalUndo(*s_App);
    ctx->Yield(3);
    sk = dynamic_cast<SketchFeature*>(Doc()->GetFeature(before));
    IM_CHECK(sk != nullptr);
    if (sk != nullptr)
      IM_CHECK_EQ(sk->constraints.size(), cons);
    s_App->sketchEdit = ui::SketchEditState{};
    ui::ClearSections(*s_App);
    s_App->sectionToolOpen = false;
  };

  t = IM_REGISTER_TEST(engine, "section", "offset_arrow_drags_the_cut");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();
    ToolbarClick(ctx, "###tb_section");
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->sections.size(), (size_t)1);
    const float before = s_App->sections[0].offset;
    s_App->selection.Clear();

    // Where the arrow is on screen: anchor + half its length along the normal.
    glm::vec3 bmin, bmax;
    IM_CHECK(ui::VisibleSceneBounds(*s_App, bmin, bmax));
    const glm::vec4 plane = ui::SectionPlaneOf(*s_App, s_App->sections[0]);
    const glm::vec3 n = glm::normalize(glm::vec3(plane));
    const glm::vec3 c = (bmin + bmax) * 0.5f;
    const glm::vec3 anchor = c - n * (glm::dot(c, n) - plane.w);
    const float L = 0.9f * ui::GizmoScale(*s_App);
    const glm::vec2 grab = ui::WorldToScreen(*s_App, anchor + n * (0.5f * L));
    const glm::vec2 to = ui::WorldToScreen(*s_App, anchor + n * (2.0f * L));

    ctx->MouseMoveToPos(ImVec2(grab.x, grab.y));
    ctx->MouseDown(ImGuiMouseButton_Left);
    ctx->MouseMoveToPos(ImVec2(to.x, to.y));
    ctx->Yield();
    IM_CHECK(s_App->handleDrag.active); // the arrow took the click
    IM_CHECK(s_App->handleDrag.sectionId == s_App->sections[0].id);
    IM_CHECK(s_App->handleDrag.featureId == 0); // no feature involved
    ctx->MouseUp(ImGuiMouseButton_Left);
    ctx->Yield(2);

    IM_CHECK(std::abs(s_App->sections[0].offset - before) > 1e-3f);
    IM_CHECK(!s_App->handleDrag.active);
    // ...and the click went to the ARROW, not through it to the geometry.
    IM_CHECK(s_App->selection.Empty());
    IM_CHECK_EQ(Doc()->FeatureCount(), (size_t)1); // the document is untouched
  };

  // The same drag on an ASSEMBLY tab. It highlighted on hover and then did
  // nothing: the section arrow is the only direct-manipulation handle an
  // assembly has, and the block that routes clicks to it lived only in the
  // part path — so the click fell through to the picker.
  t = IM_REGISTER_TEST(engine, "section", "offset_arrow_drags_on_an_assembly");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ui::AddAssembly(*s_App, "Rig");
    ctx->Yield();
    Occurrence occ;
    occ.name = "Block";
    occ.partId = s_App->parts[0].id;
    s_App->assembly->AddOccurrence(occ);
    ctx->Yield(2);
    IM_CHECK(s_App->assembly != nullptr); // we really are on an assembly tab

    ToolbarClick(ctx, "###tb_section");
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->sections.size(), (size_t)1);
    const float before = s_App->sections[0].offset;
    s_App->selection.Clear();
    ui::SelectOccurrence(*s_App, 0); // no gizmo to compete for the click
    ctx->Yield();

    glm::vec3 bmin, bmax;
    IM_CHECK(ui::VisibleSceneBounds(*s_App, bmin, bmax));
    const glm::vec4 plane = ui::SectionPlaneOf(*s_App, s_App->sections[0]);
    const glm::vec3 n = glm::normalize(glm::vec3(plane));
    const glm::vec3 c = (bmin + bmax) * 0.5f;
    const glm::vec3 anchor = c - n * (glm::dot(c, n) - plane.w);
    const float L = 0.9f * ui::GizmoScale(*s_App);
    const glm::vec2 grab = ui::WorldToScreen(*s_App, anchor + n * (0.5f * L));
    const glm::vec2 to = ui::WorldToScreen(*s_App, anchor + n * (2.0f * L));

    // Hover first: the highlight and the grab must agree about what is there.
    ctx->MouseMoveToPos(ImVec2(grab.x, grab.y));
    ctx->Yield(2);
    IM_CHECK_EQ(ui::OwnerOf(s_App->hoveredHandle), ui::HandleOwner::Section);

    // A rebuild removes and re-adds every mesh (and recomputes an OCC
    // half-space boolean per body), so mesh ids moving mid-drag IS the lag:
    // on an assembly that ran for every part, every frame.
    IM_CHECK(!s_App->gpu.documentMeshes.empty());
    const uint32_t meshIdBefore = s_App->gpu.documentMeshes[0].meshId;

    ctx->MouseDown(ImGuiMouseButton_Left);
    ctx->MouseMoveToPos(ImVec2(to.x, to.y));
    ctx->Yield();
    IM_CHECK(s_App->handleDrag.active);
    IM_CHECK_EQ(s_App->handleDrag.sectionId, s_App->sections[0].id);
    // Mid-drag: the cut previews through the shader clip, and NOTHING was
    // rebuilt. The caps settle on release, exactly as they already did for
    // the tool window's offset slider.
    IM_CHECK_EQ(s_App->gpu.documentMeshes[0].meshId, meshIdBefore);
    ctx->MouseUp(ImGuiMouseButton_Left);
    ctx->Yield(3);
    IM_CHECK(std::abs(s_App->sections[0].offset - before) > 1e-3f);
    IM_CHECK(s_App->selection.Empty()); // the arrow took it, not the part
    // ...and on release the caps DO follow: the rebuild happened.
    IM_CHECK(s_App->gpu.documentMeshes[0].meshId != meshIdBefore);
  };

  // Inserting a SUB-ASSEMBLY through the UI. Until this landed the only way
  // to nest an assembly was the RPC — the insert popup filtered to
  // DocKind::Part and silently skipped everything else.

  // The bill of materials and exploded views (A4) shipped with no clicked
  // coverage at all, and a 2026-08-23 round found the BOM table CLIPPING its
  // own numbers at the width the dock ships at: a 385 kg dock totalled
  // "385169.06" grams in a 40 px column and rendered as "385", with every
  // unit mass out by a factor of ten to a thousand and nothing to say so.

  // A part placed three times — twice inside a sub-assembly, once directly —
  // so the BOM's flattening is gated too (A5 arrived after the BOM did).
  t = IM_REGISTER_TEST(engine, "handles", "extrude_arrow_drag_sets_distance");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    EnterSketchOnPlane(ctx, 0);
    ctx->Yield();
    auto* sketch = dynamic_cast<SketchFeature*>(Doc()->GetFeature(0));
    IM_CHECK(sketch != nullptr);
    nlohmann::json before = DocumentIO::FeatureToJson(*sketch);
    sketch->AddRectangle({0, 0}, {4, 2});
    nlohmann::json after = DocumentIO::FeatureToJson(*sketch);
    s_App->commands->Execute(
        std::make_unique<ModifyFeatureCommand>(0, before, after), *Doc());
    ctx->Yield();

    ToolbarClick(ctx, "###tb_sk_extrude");
    ctx->Yield();
    IM_CHECK(ui::HasPendingFeature(*s_App));
    auto* ext =
        dynamic_cast<ExtrudeFeature*>(ui::ResolvePendingFeature(*s_App));
    IM_CHECK(ext != nullptr);
    IM_CHECK(ext->distance.expr.empty());

    // Frame deterministically from an iso direction so the extrude axis is
    // draggable on screen (facing the plane it would be view-parallel). The
    // target sits below the profile so the handle projects in the upper half
    // of the viewport, clear of the bottom-center preview dialog.
    sketch = dynamic_cast<SketchFeature*>(Doc()->GetFeature(0));
    const glm::vec3 N = glm::normalize(sketch->plane.GetNormal());
    const glm::vec3 C = sketch->plane.PlaneToWorld(glm::vec2(2.0f, 1.0f));
    s_App->camera->StopAnimation();
    s_App->camera->SetTarget(C + glm::vec3(0.0f, -3.0f, 0.0f));
    s_App->camera->SetUp(glm::vec3(0.0f, 1.0f, 0.0f));
    s_App->camera->SetPosition(C + glm::vec3(0.0f, -3.0f, 0.0f) +
                               glm::normalize(glm::vec3(1.0f, 1.0f, 1.0f)) *
                                   12.0f);
    ctx->Yield(2);

    // Grab the arrow mid-shaft and pull one world unit further out.
    const double d0 = ext->distance;
    const float L = 0.9f * std::max(0.13f * s_App->camera->GetDistance(), 0.1f);
    const glm::vec3 anchor = C + N * static_cast<float>(d0);
    const glm::vec3 grab = anchor + N * (0.45f * L);
    ctx->MouseMoveToPos(WorldToWindow(grab));
    ctx->MouseDown(ImGuiMouseButton_Left);
    ctx->MouseMoveToPos(WorldToWindow(grab + N * 1.0f));
    ctx->Yield();
    IM_CHECK(s_App->handleDrag.active); // the click grabbed the handle
    ctx->MouseUp(ImGuiMouseButton_Left);
    ctx->Yield();
    ext = dynamic_cast<ExtrudeFeature*>(ui::ResolvePendingFeature(*s_App));
    IM_CHECK(ext != nullptr);
    IM_CHECK(std::abs(ext->distance - (d0 + 1.0)) < 0.05);
    IM_CHECK(ui::HasPendingFeature(*s_App)); // still previewing

    // Esc mid-drag restores the grab-time value and keeps the preview.
    const double d1 = ext->distance;
    const glm::vec3 anchor1 = C + N * static_cast<float>(d1);
    ctx->MouseMoveToPos(WorldToWindow(anchor1 + N * (0.45f * L)));
    ctx->MouseDown(ImGuiMouseButton_Left);
    ctx->MouseMoveToPos(WorldToWindow(anchor1 + N * (0.45f * L + 1.0f)));
    ctx->Yield();
    IM_CHECK(s_App->handleDrag.active);
    ctx->KeyPress(ImGuiKey_Escape);
    ctx->Yield();
    ctx->MouseUp(ImGuiMouseButton_Left);
    ctx->Yield();
    ext = dynamic_cast<ExtrudeFeature*>(ui::ResolvePendingFeature(*s_App));
    IM_CHECK(ext != nullptr);
    IM_CHECK(std::abs(ext->distance - d1) < 1e-6);
    IM_CHECK(ui::HasPendingFeature(*s_App)); // Esc consumed by the drag only

    // A click away from the handle falls through to picking: no value change,
    // preview still pending.
    ctx->MouseMoveToPos(
        ImVec2(s_App->viewportPos.x + 30.0f, s_App->viewportPos.y + 30.0f));
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield();
    ext = dynamic_cast<ExtrudeFeature*>(ui::ResolvePendingFeature(*s_App));
    IM_CHECK(ext != nullptr);
    IM_CHECK(std::abs(ext->distance - d1) < 1e-6);
    IM_CHECK(ui::HasPendingFeature(*s_App));

    // Accept commits the dragged value as one undoable feature.
    ui::AcceptPendingFeature(*s_App);
    ctx->Yield();
    IM_CHECK_EQ(Doc()->FeatureCount(), (size_t)2);
    IM_CHECK(s_App->commands->CanUndo());
  };

  // The revolve handle — item 1 of direct-manipulation.md's own "remaining
  // order", written when extrude and fillet got theirs and never done. It is
  // the only one of the three that ROTATES, so it exercises a different half
  // of the drag math (RayPlane + RotateAngle rather than RayAxisParam), and
  // that half had no coverage at all.
  t = IM_REGISTER_TEST(engine, "handles", "revolve_arc_drag_sets_angle");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    EnterSketchOnPlane(ctx, 0);
    ctx->Yield();
    auto* sketch = dynamic_cast<SketchFeature*>(Doc()->GetFeature(0));
    IM_CHECK(sketch != nullptr);
    nlohmann::json before = DocumentIO::FeatureToJson(*sketch);
    // Offset from the axis: a profile ON the revolve axis has no radius, and
    // the handle arc would collapse to a point.
    sketch->AddRectangle({3, 0}, {5, 2});
    nlohmann::json after = DocumentIO::FeatureToJson(*sketch);
    s_App->commands->Execute(
        std::make_unique<ModifyFeatureCommand>(0, before, after), *Doc());
    ctx->Yield();

    ToolbarClick(ctx, "###tb_sk_revolve");
    ctx->Yield(2);
    IM_CHECK(ui::HasPendingFeature(*s_App));
    auto* rev =
        dynamic_cast<RevolveFeature*>(ui::ResolvePendingFeature(*s_App));
    IM_CHECK(rev != nullptr);
    IM_CHECK(rev->angleDeg.expr.empty()); // no handle when expression-driven
    const double a0 = rev->angleDeg;
    IM_CHECK(std::abs(a0 - 360.0) < 1e-9); // the default, and the clamp ceiling

    // Take the grab point off the PUBLISHED handle rather than recomputing
    // the arc: the axis resolution lives in an anonymous namespace, and a
    // test that re-derives it can drift from what is on screen — which is
    // the one thing a handle test must not do. Since the shared drawer draws
    // the ring FROM this record, the record is the drawn geometry.
    std::vector<PrimVertex> decor;
    s_App->viewportHandles.clear();
    ui::BuildPreviewHandleOverlay(*s_App, decor);
    IM_CHECK_EQ(s_App->viewportHandles.size(), (size_t)1);
    const ui::ViewportHandle arc = s_App->viewportHandles[0];
    IM_CHECK(arc.kind == ui::HandleKind::Rotate);
    std::vector<PrimVertex> drawn;
    ui::DrawViewportHandles(*s_App, drawn);
    IM_CHECK(drawn.size() >= 48 * 6); // the 48-chord ring really is drawn

    const glm::vec3 centre = arc.origin;
    const float radius = arc.length;
    IM_CHECK(radius > 0.1f);
    // The ring's own parametrisation (AppendHandleRing): b1 = PerpTo(axis),
    // b2 = axis x b1, so `at(deg)` lands ON the drawn chord ends.
    const glm::vec3 axis = arc.dir;
    const glm::vec3 b1 = ui::PerpTo(axis);
    const glm::vec3 b2 = glm::cross(axis, b1);

    // Frame it face-on to the arc, so the circle projects as a circle rather
    // than a line nobody could click.
    s_App->camera->StopAnimation();
    s_App->camera->SetTarget(centre);
    s_App->camera->SetUp(glm::vec3(0.0f, 1.0f, 0.0f));
    s_App->camera->SetPosition(centre + axis * (radius * 6.0f) +
                               b1 * (radius * 0.5f));
    ctx->Yield(2);

    // Drag NEGATIVE: the default is 360, which is the clamp ceiling, so a
    // positive drag would be swallowed and the test would pass against a
    // handle that did nothing.
    const auto at = [&](float deg) {
      const float a = glm::radians(deg);
      return centre + (std::cos(a) * b1 + std::sin(a) * b2) * radius;
    };
    ctx->MouseMoveToPos(WorldToWindow(at(0.0f)));
    ctx->MouseDown(ImGuiMouseButton_Left);
    ctx->MouseMoveToPos(WorldToWindow(at(-90.0f)));
    ctx->Yield();
    IM_CHECK(s_App->handleDrag.active); // the click grabbed the arc
    IM_CHECK(s_App->handleDrag.rotate); // ...as a rotation, not an axis slide
    ctx->MouseUp(ImGuiMouseButton_Left);
    ctx->Yield();
    rev = dynamic_cast<RevolveFeature*>(ui::ResolvePendingFeature(*s_App));
    IM_CHECK(rev != nullptr);
    IM_CHECK(std::abs(rev->angleDeg - 270.0) < 5.0);
    IM_CHECK(ui::HasPendingFeature(*s_App)); // still previewing

    // Esc mid-drag restores the grab-time value and keeps the preview.
    const double a1 = rev->angleDeg;
    ctx->MouseMoveToPos(WorldToWindow(at(-90.0f)));
    ctx->MouseDown(ImGuiMouseButton_Left);
    ctx->MouseMoveToPos(WorldToWindow(at(-170.0f)));
    ctx->Yield();
    IM_CHECK(s_App->handleDrag.active);
    ctx->KeyPress(ImGuiKey_Escape);
    ctx->Yield();
    ctx->MouseUp(ImGuiMouseButton_Left);
    ctx->Yield();
    rev = dynamic_cast<RevolveFeature*>(ui::ResolvePendingFeature(*s_App));
    IM_CHECK(rev != nullptr);
    IM_CHECK(std::abs(rev->angleDeg - a1) < 1e-6);
    IM_CHECK(ui::HasPendingFeature(*s_App));

    // Accept commits the dragged angle as one undoable feature.
    ui::AcceptPendingFeature(*s_App);
    ctx->Yield(2);
    IM_CHECK_EQ(Doc()->FeatureCount(), (size_t)2);
    IM_CHECK(s_App->commands->CanUndo());
  };

  // A tapered extrude (docs/modeling/README.md#tapered-extrudes): the tool
  // window's Taper field leans the walls in the preview, and a taper past
  // the angle that closes the profile is refused there, naming it.
  t = IM_REGISTER_TEST(engine, "modeling", "extrude_taper_field");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    EnterSketchOnPlane(ctx, 0);
    ctx->Yield();
    auto* sketch = dynamic_cast<SketchFeature*>(Doc()->GetFeature(0));
    IM_CHECK(sketch != nullptr);
    nlohmann::json before = DocumentIO::FeatureToJson(*sketch);
    sketch->AddRectangle({-10, -5}, {10, 5});
    nlohmann::json after = DocumentIO::FeatureToJson(*sketch);
    s_App->commands->Execute(
        std::make_unique<ModifyFeatureCommand>(0, before, after), *Doc());
    ctx->Yield();

    ToolbarClick(ctx, "###tb_sk_extrude");
    ctx->Yield(2);
    auto* ext =
        dynamic_cast<ExtrudeFeature*>(ui::ResolvePendingFeature(*s_App));
    IM_CHECK(ext != nullptr);
    IM_CHECK_EQ(ext->taperDeg, 0.0); // the default: a straight prism

    ctx->ItemInputValue("//Extrude###ToolWindow/Taper (deg)/##Taper (deg)",
                        5.0f);
    ctx->Yield(2);
    ext = dynamic_cast<ExtrudeFeature*>(ui::ResolvePendingFeature(*s_App));
    IM_CHECK(ext != nullptr);
    IM_CHECK(std::abs(ext->taperDeg - 5.0) < 1e-9);
    IM_CHECK(ext->GetError().empty());

    // Past the angle that closes the 10 mm-wide profile: refused, by name.
    ctx->ItemInputValue("//Extrude###ToolWindow/Taper (deg)/##Taper (deg)",
                        89.0f);
    ctx->Yield(2);
    ext = dynamic_cast<ExtrudeFeature*>(ui::ResolvePendingFeature(*s_App));
    IM_CHECK(ext != nullptr);
    IM_CHECK(ext->GetError().find("the taper must be under") !=
             std::string::npos);

    ctx->ItemInputValue("//Extrude###ToolWindow/Taper (deg)/##Taper (deg)",
                        5.0f);
    ctx->Yield(2);
    ui::AcceptPendingFeature(*s_App);
    ctx->Yield(2);
    auto* kept = dynamic_cast<ExtrudeFeature*>(Doc()->GetFeature(1));
    IM_CHECK(kept != nullptr);
    IM_CHECK(std::abs(kept->taperDeg - 5.0) < 1e-9);
    IM_CHECK(kept->GetError().empty());
    // Leaning in, the solid is less than its straight prism.
    IM_CHECK_EQ(Doc()->GetBodies().size(), (size_t)1);
    IM_CHECK(Doc()->GetBodies()[0].shape.Volume() <
             200.0 * kept->distance - 1e-6);
    IM_CHECK(s_App->commands->CanUndo());
  };

  // A twisted extrude (docs/modeling/README.md#twisted-extrudes): the tool
  // window's Twist field, then the twist ARC beside the distance arrow — the
  // first preview with two live handles, so the drag must take the arc and
  // leave the distance alone. The arc snaps like every angle drag.
  t = IM_REGISTER_TEST(engine, "handles", "extrude_twist_field_and_arc");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    EnterSketchOnPlane(ctx, 0);
    ctx->Yield();
    auto* sketch = dynamic_cast<SketchFeature*>(Doc()->GetFeature(0));
    IM_CHECK(sketch != nullptr);
    nlohmann::json before = DocumentIO::FeatureToJson(*sketch);
    sketch->AddRectangle({-2, -1}, {2, 1}); // about the twist axis
    nlohmann::json after = DocumentIO::FeatureToJson(*sketch);
    s_App->commands->Execute(
        std::make_unique<ModifyFeatureCommand>(0, before, after), *Doc());
    ctx->Yield();

    ToolbarClick(ctx, "###tb_sk_extrude");
    ctx->Yield(2);
    auto* ext =
        dynamic_cast<ExtrudeFeature*>(ui::ResolvePendingFeature(*s_App));
    IM_CHECK(ext != nullptr);
    IM_CHECK_EQ(ext->twistDeg, 0.0); // the default: a plain prism
    std::vector<PrimVertex> decor;
    s_App->viewportHandles.clear();
    ui::BuildPreviewHandleOverlay(*s_App, decor);
    IM_CHECK_EQ(s_App->viewportHandles.size(), (size_t)1); // the arrow only

    // The field: a twist, live in the preview.
    ctx->ItemInputValue("//Extrude###ToolWindow/Twist (deg)/##Twist (deg)",
                        30.0f);
    ctx->Yield(2);
    ext = dynamic_cast<ExtrudeFeature*>(ui::ResolvePendingFeature(*s_App));
    IM_CHECK(ext != nullptr);
    IM_CHECK(std::abs(ext->twistDeg - 30.0) < 1e-9);
    IM_CHECK(ext->GetError().empty());
    const double d0 = ext->distance;

    s_App->viewportHandles.clear();
    ui::BuildPreviewHandleOverlay(*s_App, decor);
    IM_CHECK_EQ(s_App->viewportHandles.size(), (size_t)2);
    const ui::ViewportHandle arrow = s_App->viewportHandles[0];
    const ui::ViewportHandle arc = s_App->viewportHandles[1];
    IM_CHECK(arrow.kind == ui::HandleKind::Linear);
    IM_CHECK(arc.kind == ui::HandleKind::Rotate);
    IM_CHECK(arrow.id != arc.id); // two handles, told apart
    IM_CHECK_EQ(ui::OwnerOf(arc.id), ui::HandleOwner::Feature);

    const glm::vec3 centre = arc.origin, axis = arc.dir;
    const float radius = arc.length;
    const glm::vec3 b1 = ui::PerpTo(axis), b2 = glm::cross(axis, b1);
    s_App->camera->StopAnimation();
    s_App->camera->SetTarget(centre);
    s_App->camera->SetUp(glm::vec3(0.0f, 1.0f, 0.0f));
    s_App->camera->SetPosition(centre + axis * (radius * 6.0f) +
                               b1 * (radius * 0.5f));
    ctx->Yield(2);
    const auto at = [&](float deg) {
      const float a = glm::radians(deg);
      return centre + (std::cos(a) * b1 + std::sin(a) * b2) * radius;
    };
    // From 30, +58 degrees lands at 88: inside 90's 5-degree capture, so
    // the snap is what makes it exactly 90.
    ctx->MouseMoveToPos(WorldToWindow(at(0.0f)));
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->hoveredHandle, arc.id); // the arc, not the arrow
    ctx->MouseDown(ImGuiMouseButton_Left);
    ctx->MouseMoveToPos(WorldToWindow(at(58.0f)));
    ctx->Yield(2);
    IM_CHECK(s_App->handleDrag.active);
    IM_CHECK(s_App->handleDrag.rotate);
    ctx->MouseUp(ImGuiMouseButton_Left);
    ctx->Yield(2);
    ext = dynamic_cast<ExtrudeFeature*>(ui::ResolvePendingFeature(*s_App));
    IM_CHECK(ext != nullptr);
    IM_CHECK(std::abs(ext->twistDeg - 90.0) < 1e-6); // snapped
    IM_CHECK(std::abs(ext->distance - d0) < 1e-9);   // the arrow untouched
    IM_CHECK(ext->GetError().empty());

    // Accept commits the field and the drag as one undoable feature.
    ui::AcceptPendingFeature(*s_App);
    ctx->Yield(2);
    IM_CHECK_EQ(Doc()->FeatureCount(), (size_t)2);
    const auto* committed =
        dynamic_cast<const ExtrudeFeature*>(Doc()->GetFeature(1));
    IM_CHECK(committed != nullptr);
    IM_CHECK(std::abs(committed->twistDeg - 90.0) < 1e-6);
    IM_CHECK_EQ(Doc()->GetBodies().size(), (size_t)1);
  };

  // A two-sided extrude has a handle for each side: the second arrow points
  // back from the far cap and drags `distance2`, not `distance`.
  t = IM_REGISTER_TEST(engine, "handles", "two_sided_extrude_has_two_arrows");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    EnterSketchOnPlane(ctx, 0);
    ctx->Yield();
    auto* sketch = dynamic_cast<SketchFeature*>(Doc()->GetFeature(0));
    IM_CHECK(sketch != nullptr);
    nlohmann::json before = DocumentIO::FeatureToJson(*sketch);
    sketch->AddRectangle({0, 0}, {4, 2});
    nlohmann::json after = DocumentIO::FeatureToJson(*sketch);
    s_App->commands->Execute(
        std::make_unique<ModifyFeatureCommand>(0, before, after), *Doc());
    ctx->Yield();
    ToolbarClick(ctx, "###tb_sk_extrude");
    ctx->Yield(2);
    auto* ext =
        dynamic_cast<ExtrudeFeature*>(ui::ResolvePendingFeature(*s_App));
    IM_CHECK(ext != nullptr);
    ext->endMode = ExtrudeEnd::TwoSided;
    ext->distance2 = 1.0;
    Doc()->Regenerate();
    ctx->Yield(2);

    std::vector<PrimVertex> decor;
    s_App->viewportHandles.clear();
    ui::BuildPreviewHandleOverlay(*s_App, decor);
    IM_CHECK_EQ(s_App->viewportHandles.size(), (size_t)2);
    const ui::ViewportHandle fwd = s_App->viewportHandles[0];
    const ui::ViewportHandle back = s_App->viewportHandles[1];
    IM_CHECK(glm::dot(fwd.dir, back.dir) < -0.99f); // opposite ways
    const double d0 = ext->distance, d2 = ext->distance2;

    // Look across the axis so both arrows are long on screen.
    const glm::vec3 mid = (fwd.origin + back.origin) * 0.5f;
    s_App->camera->StopAnimation();
    s_App->camera->SetTarget(mid);
    s_App->camera->SetUp(glm::vec3(0.0f, 0.0f, 1.0f));
    s_App->camera->SetPosition(mid + ui::PerpTo(fwd.dir) * 14.0f);
    ctx->Yield(2);
    const glm::vec3 grab = back.origin + back.dir * (0.5f * back.length);
    ctx->MouseMoveToPos(WorldToWindow(grab));
    ctx->MouseDown(ImGuiMouseButton_Left);
    ctx->KeyDown(ImGuiMod_Ctrl); // free: the number is the drag's own
    ctx->MouseMoveToPos(WorldToWindow(grab + back.dir * 0.7f));
    ctx->Yield(2);
    IM_CHECK(s_App->handleDrag.active);
    ctx->MouseUp(ImGuiMouseButton_Left);
    ctx->KeyUp(ImGuiMod_Ctrl);
    ctx->Yield();
    ext = dynamic_cast<ExtrudeFeature*>(ui::ResolvePendingFeature(*s_App));
    IM_CHECK(ext != nullptr);
    IM_CHECK(std::abs(ext->distance2 - (d2 + 0.7)) < 0.05);
    IM_CHECK(std::abs(ext->distance - d0) < 1e-9);
  };

  // ONE drag polarity across the app: snap is the DEFAULT and Ctrl frees it.
  // This handle used to mean the opposite by Ctrl — fine by default, coarse
  // while held — so "Ctrl frees the snap" was true on an assembly tab and
  // backwards on a part tab. Both halves of the contract are asserted here,
  // from the SAME mouse positions, so the only difference is the modifier.
  t = IM_REGISTER_TEST(engine, "handles", "a_preview_handle_snaps_unless_ctrl");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    EnterSketchOnPlane(ctx, 0);
    ctx->Yield();
    auto* sketch = dynamic_cast<SketchFeature*>(Doc()->GetFeature(0));
    IM_CHECK(sketch != nullptr);
    nlohmann::json before = DocumentIO::FeatureToJson(*sketch);
    sketch->AddRectangle({3, 0}, {5, 2}); // off the axis, or the arc collapses
    nlohmann::json after = DocumentIO::FeatureToJson(*sketch);
    s_App->commands->Execute(
        std::make_unique<ModifyFeatureCommand>(0, before, after), *Doc());
    ctx->Yield();

    ToolbarClick(ctx, "###tb_sk_revolve");
    ctx->Yield(2);
    IM_CHECK(ui::HasPendingFeature(*s_App));

    std::vector<PrimVertex> decor;
    s_App->viewportHandles.clear();
    ui::BuildPreviewHandleOverlay(*s_App, decor);
    IM_CHECK_EQ(s_App->viewportHandles.size(), (size_t)1);
    const ui::ViewportHandle arc = s_App->viewportHandles[0];
    const glm::vec3 centre = arc.origin, axis = arc.dir;
    const float radius = arc.length;
    IM_CHECK(radius > 0.1f);
    const glm::vec3 b1 = ui::PerpTo(axis), b2 = glm::cross(axis, b1);
    s_App->camera->StopAnimation();
    s_App->camera->SetTarget(centre);
    s_App->camera->SetUp(glm::vec3(0.0f, 1.0f, 0.0f));
    s_App->camera->SetPosition(centre + axis * (radius * 6.0f) +
                               b1 * (radius * 0.5f));
    ctx->Yield(2);

    const auto at = [&](float deg) {
      const float a = glm::radians(deg);
      return centre + (std::cos(a) * b1 + std::sin(a) * b2) * radius;
    };
    // No IM_CHECK inside these: the macro expands to a bare `return`, which
    // a lambda yielding a double cannot take.
    const auto angleNow = [&]() -> double {
      auto* r =
          dynamic_cast<RevolveFeature*>(ui::ResolvePendingFeature(*s_App));
      return r != nullptr ? r->angleDeg : -1.0;
    };
    // Aimed deliberately OFF a multiple of 45 (360 - 88 = 272), so the raw
    // drag value cannot itself be the snapped one and the two runs must
    // differ. Negative, because the default 360 is the clamp ceiling.
    bool grabbed = false;
    // Back to the 360 default between runs, in place: re-arming the tool
    // would build a NEW pending feature and unpublish the handle this drag
    // is aimed at. A drag is relative to the grab, so both runs must start
    // from the same value or they are not the same drag.
    const auto reset = [&]() {
      auto* r =
          dynamic_cast<RevolveFeature*>(ui::ResolvePendingFeature(*s_App));
      if (r != nullptr) {
        r->angleDeg = 360.0;
        Doc()->Regenerate();
      }
    };
    const auto dragTo88 = [&](bool ctrl) -> double {
      reset();
      ctx->Yield(2);
      ctx->MouseMoveToPos(WorldToWindow(at(0.0f)));
      ctx->MouseDown(ImGuiMouseButton_Left);
      if (ctrl)
        ctx->KeyDown(ImGuiMod_Ctrl);
      ctx->MouseMoveToPos(WorldToWindow(at(-88.0f)));
      ctx->Yield(2);
      grabbed = s_App->handleDrag.active && s_App->handleDrag.rotate;
      const double v = angleNow();
      ctx->MouseUp(ImGuiMouseButton_Left);
      if (ctrl)
        ctx->KeyUp(ImGuiMod_Ctrl);
      ctx->Yield();
      return v;
    };

    // Default: captured onto the round angle, exactly.
    const double snapped = dragTo88(/*ctrl=*/false);
    IM_CHECK(grabbed);
    ctx->LogInfo("plain drag to -88 read %.4f", snapped);
    IM_CHECK(std::abs(snapped - 270.0) < 1e-6);

    // Ctrl: the same pixels, left where the drag put them.
    const double freed = dragTo88(/*ctrl=*/true);
    IM_CHECK(grabbed);
    ctx->LogInfo("Ctrl-held, the same drag read %.4f", freed);
    IM_CHECK(std::abs(freed - snapped) > 0.1);
    IM_CHECK(std::abs(freed - 272.0) < 6.0); // ...near where it was aimed

    ui::CancelPendingFeature(*s_App);
    ctx->Yield();
  };

  t = IM_REGISTER_TEST(engine, "handles", "fillet_marker_drag_sets_radius");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();

    // Preview a fillet on a known edge (the picking flow is covered by the
    // fillet tests; this one is about the handle).
    const Body& body = Doc()->GetBodies()[0];
    IM_CHECK(!body.elementMap.edgeNames.empty());
    const ElementRef ref{body.createdBy,
                         body.elementMap.edgeNames.begin()->second};
    ui::BeginPreviewFeature(*s_App,
                            std::make_unique<FilletFeature>(
                                "Fillet", std::vector<ElementRef>{ref}, 0.4));
    ctx->Yield(2);
    auto* fil = dynamic_cast<FilletFeature*>(ui::ResolvePendingFeature(*s_App));
    IM_CHECK(fil != nullptr);

    // Recompute the handle's anchor/direction the way PreviewHandles does:
    // the picked edge resolved on the blend's INPUT body (the displayed body
    // is already blended and renames its edges), pulled away from the body
    // center ⟂ to the edge.
    const std::vector<Body>* input = Doc()->CachedBodiesAfter(0);
    IM_CHECK(input != nullptr);
    const auto eb = Measure::ElementBounds(*input, ref);
    IM_CHECK(eb.has_value());
    const glm::vec3 P = (eb->min + eb->max) * 0.5;
    const glm::vec3 T = glm::normalize(eb->max - eb->min);
    glm::dvec3 bmin, bmax;
    (*input)[0].shape.GetBoundingBox(bmin, bmax);
    const glm::vec3 bodyCenter = (bmin + bmax) * 0.5;
    glm::vec3 out = P - bodyCenter;
    out -= glm::dot(out, T) * T;
    IM_CHECK(glm::length(out) > 1e-4f);
    out = glm::normalize(out);

    // Frame from iso, target below the body so the handle clears the dialog.
    s_App->camera->StopAnimation();
    s_App->camera->SetTarget(bodyCenter + glm::vec3(0.0f, -2.0f, 0.0f));
    s_App->camera->SetUp(glm::vec3(0.0f, 1.0f, 0.0f));
    s_App->camera->SetPosition(bodyCenter + glm::vec3(0.0f, -2.0f, 0.0f) +
                               glm::normalize(glm::vec3(1.0f, 1.0f, 1.0f)) *
                                   (float(glm::length(bmax - bmin)) * 2.5f));
    ctx->Yield(2);

    const float L = 0.9f * std::max(0.13f * s_App->camera->GetDistance(), 0.1f);
    const double r0 = fil->radius;
    ctx->MouseMoveToPos(WorldToWindow(P + out * (0.45f * L)));
    ctx->MouseDown(ImGuiMouseButton_Left);
    ctx->MouseMoveToPos(WorldToWindow(P + out * (0.45f * L + 0.3f)));
    ctx->Yield();
    IM_CHECK(s_App->handleDrag.active);
    ctx->MouseUp(ImGuiMouseButton_Left);
    ctx->Yield();
    fil = dynamic_cast<FilletFeature*>(ui::ResolvePendingFeature(*s_App));
    IM_CHECK(fil != nullptr);
    IM_CHECK(std::abs(fil->radius - (r0 + 0.3)) < 0.05);

    ui::CancelPendingFeature(*s_App);
    ctx->Yield();
  };

  t = IM_REGISTER_TEST(engine, "view", "planes_autohide_with_geometry");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    IM_CHECK(ui::EffectivePlaneVisibility(*s_App)); // empty part → planes shown

    AddFixtureBox(ctx);
    IM_CHECK(!ui::EffectivePlaneVisibility(*s_App)); // has a body → hidden
  };

  // S1 shadows: toggling the map off/on and sectioning while it renders is
  // exactly where barrier/layout bugs crash the device — assert we survive
  // several frames of each with a body in the scene.
  t = IM_REGISTER_TEST(engine, "view", "shadow_toggle_survives_section");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    IM_CHECK_EQ(Doc()->FeatureCount(), (size_t)1);
    s_App->showShadows = false;
    ctx->Yield(3);
    s_App->showShadows = true;
    ctx->Yield(3);
    ui::AddSection(*s_App, 0); // cut on XY
    ctx->Yield(5);
    ui::ClearSections(*s_App);
    ctx->Yield(3);
    IM_CHECK(s_App->showShadows);
    IM_CHECK_EQ(Doc()->FeatureCount(), (size_t)1); // app + body survived
  };

  // S2 SSAO: same barrier/layout stress as the shadow test — the prepass +
  // AO + blur chain toggled off/on while sectioned, over several frames.
  t = IM_REGISTER_TEST(engine, "view", "ssao_toggle_survives_section");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    IM_CHECK_EQ(Doc()->FeatureCount(), (size_t)1);
    s_App->showAmbientOcclusion = false;
    ctx->Yield(3);
    ui::AddSection(*s_App, 0); // cut on XY
    ctx->Yield(3);
    s_App->showAmbientOcclusion = true;
    ctx->Yield(5);
    ui::ClearSections(*s_App);
    ctx->Yield(3);
    IM_CHECK(s_App->showAmbientOcclusion);
    IM_CHECK_EQ(Doc()->FeatureCount(), (size_t)1); // app + body survived
  };

  // S3 render-quality switches: each change makes the main loop recreate
  // GPU targets behind wait-idle and rebind descriptors — the crash surface
  // is exactly that recreation, so flip everything with frames in between.
  t = IM_REGISTER_TEST(engine, "view", "render_quality_switches_survive");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    IM_CHECK_EQ(Doc()->FeatureCount(), (size_t)1);
    s_App->ssaoFullRes = true; // half -> full AO targets
    ctx->Yield(3);
    s_App->shadowMapSize = 1024; // shadow map recreation
    ctx->Yield(3);
    s_App->ssaoFullRes = false; // back to defaults, both paths again
    s_App->shadowMapSize = 2048;
    ctx->Yield(3);
    IM_CHECK_EQ(Doc()->FeatureCount(), (size_t)1); // app + body survived
  };

  t = IM_REGISTER_TEST(engine, "pick", "select_line_body");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    EnterSketchOnPlane(ctx, 0);
    ctx->Yield();
    auto* sk = dynamic_cast<SketchFeature*>(Doc()->GetFeature(0));
    IM_CHECK(sk != nullptr);

    nlohmann::json before = DocumentIO::FeatureToJson(*sk);
    uint32_t l0 = sk->AddEntity(sketch::Line{{-2, 1}, {2, 1.6f}});
    nlohmann::json after = DocumentIO::FeatureToJson(*sk);
    s_App->commands->Execute(
        std::make_unique<ModifyFeatureCommand>(0, before, after), *Doc());
    ctx->Yield();
    sk = dynamic_cast<SketchFeature*>(
        Doc()->GetFeature(0)); // Execute replaced it

    // Pick the segment midpoint (far from both endpoints) → whole-line body.
    glm::vec2 midScreen =
        ui::SketchUVToScreen(*s_App, sk->plane, glm::vec2(0.0f, 1.3f));
    ui::SketchPick pick = ui::PickSketchEntity(*s_App, *sk, midScreen, 12.0f);
    IM_CHECK(pick.hit);
    IM_CHECK(pick.body);
    IM_CHECK_EQ(pick.ref.entity, l0);

    // Body selection enables + applies Horizontal.
    s_App->sketchEdit.selected = {pick.ref};
    IM_CHECK(ui::ApplySketchConstraint(
        *s_App, sketch::ConstraintKind::Horizontal, 0.0));
    ctx->Yield();
    sk = dynamic_cast<SketchFeature*>(Doc()->GetFeature(0));
    const auto& hln = std::get<sketch::Line>(sk->entities[0]);
    IM_CHECK(std::abs(hln.a.y - hln.b.y) < 1e-3f);
  };

  // A click near a vertex prefers the endpoint over the body.
  t = IM_REGISTER_TEST(engine, "pick", "prefers_endpoint");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    EnterSketchOnPlane(ctx, 0);
    ctx->Yield();
    auto* sk = dynamic_cast<SketchFeature*>(Doc()->GetFeature(0));
    IM_CHECK(sk != nullptr);

    nlohmann::json before = DocumentIO::FeatureToJson(*sk);
    uint32_t l0 = sk->AddEntity(sketch::Line{{-2, 0}, {2, 0}});
    nlohmann::json after = DocumentIO::FeatureToJson(*sk);
    s_App->commands->Execute(
        std::make_unique<ModifyFeatureCommand>(0, before, after), *Doc());
    ctx->Yield();
    sk = dynamic_cast<SketchFeature*>(
        Doc()->GetFeature(0)); // Execute replaced it

    glm::vec2 endScreen =
        ui::SketchUVToScreen(*s_App, sk->plane, glm::vec2(2.0f, 0.0f));
    ui::SketchPick pick = ui::PickSketchEntity(*s_App, *sk, endScreen, 12.0f);
    IM_CHECK(pick.hit);
    IM_CHECK(!pick.body); // endpoint, not body
    IM_CHECK_EQ(pick.ref.entity, l0);
    IM_CHECK_EQ((int)pick.ref.which, 1); // endpoint b
  };

  // Selection precision: a click near a line's endpoint picks the POINT (not
  // the line body, even though it is just as close); a repeated click at the
  // same spot cycles to the line body (the U1 same-spot convention).
  t = IM_REGISTER_TEST(engine, "pick", "endpoint_cycles_to_line");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    EnterSketchOnPlane(ctx, 0);
    ctx->Yield();
    auto* sk = dynamic_cast<SketchFeature*>(Doc()->GetFeature(0));
    IM_CHECK(sk != nullptr);
    nlohmann::json before = DocumentIO::FeatureToJson(*sk);
    // Off the datum axes so they are not pick candidates at the endpoint.
    uint32_t l0 = sk->AddEntity(sketch::Line{{-2, 0.5f}, {2, 0.5f}});
    sk->constraints.push_back(
        {sketch::ConstraintKind::Distance, {l0, 0}, {l0, 1}, 4.0});
    nlohmann::json after = DocumentIO::FeatureToJson(*sk);
    s_App->commands->Execute(
        std::make_unique<ModifyFeatureCommand>(0, before, after), *Doc());
    ctx->Yield();
    for (int i = 0; i < 600 && s_App->camera->IsAnimating(); i++)
      ctx->Yield();
    // Pin the camera: the zoom left by earlier tests changes what falls
    // inside the pixel pick tolerances (e.g. the X axis 0.5 UV away).
    s_App->camera->StopAnimation();
    s_App->camera->SetTarget(glm::vec3(0.0f));
    s_App->camera->SetUp(glm::vec3(0.0f, 1.0f, 0.0f));
    s_App->camera->SetPosition(glm::vec3(0.0f, 0.0f, 8.0f));
    ctx->Yield(2);
    sk = dynamic_cast<SketchFeature*>(Doc()->GetFeature(0));
    s_App->sketchEdit.tool = ui::SketchTool::Select;

    // Click at endpoint b: the point wins over the line body under it.
    glm::vec2 end = ui::SketchUVToScreen(*s_App, sk->plane, glm::vec2(2, 0.5f));
    ctx->MouseMoveToPos(ImVec2(end.x, end.y));
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield();
    IM_CHECK_EQ(s_App->sketchEdit.selected.size(), (size_t)1);
    IM_CHECK_EQ(s_App->sketchEdit.selected[0].entity, l0);
    IM_CHECK_EQ((int)s_App->sketchEdit.selected[0].which, 1);
    IM_CHECK(s_App->sketchDrag.mode == ui::SketchDragSession::Mode::Point);

    // Same spot again: cycles to the dimensioned line body, which translates
    // the sketch rather than trying to resize the driving dimension. The body
    // records kWholeEntity, NOT 0 — a body pick and a vertex-0 pick both used
    // to store {id, 0}, so highlighting could not tell them apart and lit the
    // whole line whenever a vertex of it was picked.
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield();
    IM_CHECK_EQ(s_App->sketchEdit.selected.size(), (size_t)1);
    IM_CHECK_EQ(s_App->sketchEdit.selected[0].entity, l0);
    IM_CHECK_EQ((int)s_App->sketchEdit.selected[0].which,
                (int)sketch::kWholeEntity);
    IM_CHECK(s_App->sketchDrag.mode ==
             ui::SketchDragSession::Mode::SketchTranslate);

    // Once more wraps back to the endpoint.
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield();
    IM_CHECK_EQ((int)s_App->sketchEdit.selected[0].which, 1);
    IM_CHECK(s_App->sketchDrag.mode == ui::SketchDragSession::Mode::Point);

    ctx->KeyPress(ImGuiKey_Escape); // clear selection
    ctx->KeyPress(ImGuiKey_Escape); // leave sketch edit
    ctx->Yield();
  };

  // Trim tool: clicking the middle span of a crossed line removes just that
  // piece, end to end through the viewport handler.
  t = IM_REGISTER_TEST(engine, "select", "box_selects_enclosed");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    EnterSketchOnPlane(ctx, 0);
    ctx->Yield();
    auto* sk = dynamic_cast<SketchFeature*>(Doc()->GetFeature(0));
    nlohmann::json before = DocumentIO::FeatureToJson(*sk);
    sk->AddEntity(sketch::Line{{0, 0}, {1, 0}});
    sk->AddEntity(sketch::Line{{0, 1}, {1, 1}});
    nlohmann::json after = DocumentIO::FeatureToJson(*sk);
    s_App->commands->Execute(
        std::make_unique<ModifyFeatureCommand>(0, before, after), *Doc());
    ctx->Yield();
    sk = dynamic_cast<SketchFeature*>(Doc()->GetFeature(0));
    // Box corners in empty space (well off the geometry) enclosing both lines.
    glm::vec2 a = ui::SketchUVToScreen(*s_App, sk->plane, glm::vec2(-1, -1));
    glm::vec2 b = ui::SketchUVToScreen(*s_App, sk->plane, glm::vec2(2, 2));
    ctx->MouseMoveToPos(ImVec2(a.x, a.y));
    ctx->MouseDown(ImGuiMouseButton_Left);
    ctx->MouseMoveToPos(ImVec2(b.x, b.y));
    ctx->MouseUp(ImGuiMouseButton_Left);
    ctx->Yield();
    IM_CHECK_EQ(s_App->sketchEdit.selected.size(), (size_t)2);
  };

  // U8 polish: the Mirror collect phase box-selects like the Select tool,
  // and a tap in empty space advances to the axis pick.
  t = IM_REGISTER_TEST(engine, "select", "escape_cascade");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    EnterSketchOnPlane(ctx, 0);
    ctx->Yield();
    auto* sk = dynamic_cast<SketchFeature*>(Doc()->GetFeature(0));
    uint32_t l = sk->AddEntity(sketch::Line{{0, 0}, {1, 0}});
    s_App->sketchEdit.tool = ui::SketchTool::Circle;
    s_App->sketchEdit.selected = {{l, 0}};
    ctx->KeyPress(ImGuiKey_Escape); // 1: tool → Select
    ctx->Yield();
    IM_CHECK(s_App->sketchEdit.tool == ui::SketchTool::Select);
    IM_CHECK(!s_App->sketchEdit.selected.empty());
    ctx->KeyPress(ImGuiKey_Escape); // 2: clear selection
    ctx->Yield();
    IM_CHECK(s_App->sketchEdit.selected.empty());
    IM_CHECK(s_App->sketchEdit.IsEditing());
    ctx->KeyPress(ImGuiKey_Escape); // 3: leave sketch edit
    ctx->Yield();
    IM_CHECK(!s_App->sketchEdit.IsEditing());
  };

  // Drawing a near-horizontal line auto-adds a Horizontal constraint and snaps
  // it flat.
  t = IM_REGISTER_TEST(engine, "selection", "survives_sibling_delete");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    AddFixtureSphere(ctx);
    const uint64_t sphereId = Doc()->GetFeature(1)->GetId();

    ctx->ItemClick("//###Model/Sphere 2##1");
    ctx->Yield();
    IM_CHECK_EQ(ui::SelectedFeatureId(*s_App), sphereId);

    // Delete the box above it through the command stack (a script, an
    // agent): the selection is by ID, so it stays on the sphere while the
    // sphere's index shifts. Not through the row's menu: right-clicking a
    // row OUTSIDE the selection selects it (the list rule, ListSelection.h),
    // which would make this a test of that rule instead.
    s_App->commands->Execute(std::make_unique<RemoveFeatureCommand>(0), *Doc());
    ctx->Yield(2);
    IM_CHECK_EQ(Doc()->FeatureCount(), (size_t)1);
    IM_CHECK_EQ(ui::SelectedFeatureId(*s_App), sphereId);

    // Deleting the selected feature itself clears the selection (prune).
    ctx->ItemClick("//###Model/Sphere 2##0", ImGuiMouseButton_Right);
    ctx->ItemClick("//$FOCUSED/###feat_delete");
    ctx->Yield();
    IM_CHECK_EQ(ui::SelectedFeatureId(*s_App), (uint64_t)0);
  };

  // The feature tree takes the one list gesture (ListSelection.h): Shift
  // ranges, Ctrl toggles, right-click Delete removes the whole selection as
  // ONE undo step. Features were the list that could only ever hold one.
  t = IM_REGISTER_TEST(engine, "selection",
                       "tree_shift_range_and_delete_is_one_undo");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    for (int i = 0; i < 4; i++)
      AddFixtureBox(ctx);
    ctx->Yield(2);
    IM_CHECK_EQ(Doc()->FeatureCount(), (size_t)4);
    const auto row = [&](size_t i) {
      return "//###Model/" + Doc()->GetFeature(i)->GetName() + "##" +
             std::to_string(i);
    };
    const auto picked = [&]() {
      return ui::SelectedIds(*s_App, ui::SelectionItem::Kind::Feature).size();
    };
    const uint64_t second = Doc()->GetFeature(1)->GetId();
    const uint64_t fourth = Doc()->GetFeature(3)->GetId();

    ctx->ItemClick(row(0).c_str());
    ctx->Yield();
    IM_CHECK_EQ(picked(), (size_t)1);
    // Shift-click: everything from the plain-clicked row to this one.
    ctx->KeyDown(ImGuiMod_Shift);
    ctx->ItemClick(row(2).c_str());
    ctx->KeyUp(ImGuiMod_Shift);
    ctx->Yield();
    IM_CHECK_EQ(picked(), (size_t)3);
    // Ctrl-click takes one back out of the range.
    ctx->KeyDown(ImGuiMod_Ctrl);
    ctx->ItemClick(row(1).c_str());
    ctx->KeyUp(ImGuiMod_Ctrl);
    ctx->Yield();
    IM_CHECK_EQ(picked(), (size_t)2);
    IM_CHECK(!ui::IsSelected(*s_App, ui::SelectionItem::Kind::Feature, second));

    // Right-click INSIDE the selection keeps it, and the item says how many.
    ctx->ItemClick(row(2).c_str(), ImGuiMouseButton_Right);
    ctx->Yield();
    IM_CHECK_EQ(picked(), (size_t)2);
    IM_CHECK(ctx->ItemExists("//$FOCUSED/###feat_delete"));
    IM_CHECK_STR_EQ(ctx->ItemInfo("//$FOCUSED/###feat_delete").DebugLabel,
                    "Delete 2 features###feat_delete");
    ctx->ItemClick("//$FOCUSED/###feat_delete");
    ctx->Yield(2);
    IM_CHECK_EQ(Doc()->FeatureCount(), (size_t)2);
    IM_CHECK(Doc()->FindFeatureById(second) != nullptr);
    IM_CHECK(Doc()->FindFeatureById(fourth) != nullptr);
    IM_CHECK_EQ(picked(), (size_t)0);

    // One Ctrl+Z brings both back.
    ctx->MenuClick("Edit/Undo");
    ctx->Yield(2);
    IM_CHECK_EQ(Doc()->FeatureCount(), (size_t)4);
  };

  // And the Delete KEY reaches features too — it used to remove occurrences
  // only. Pressed against a part tab, through the same modal-key chain.
  t = IM_REGISTER_TEST(engine, "selection", "delete_key_removes_features");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    for (int i = 0; i < 3; i++)
      AddFixtureBox(ctx);
    ctx->Yield(2);
    IM_CHECK_EQ(Doc()->FeatureCount(), (size_t)3);
    const uint64_t kept = Doc()->GetFeature(0)->GetId();
    const auto row = [&](size_t i) {
      return "//###Model/" + Doc()->GetFeature(i)->GetName() + "##" +
             std::to_string(i);
    };
    ctx->ItemClick(row(1).c_str());
    ctx->KeyDown(ImGuiMod_Ctrl);
    ctx->ItemClick(row(2).c_str());
    ctx->KeyUp(ImGuiMod_Ctrl);
    ctx->Yield();
    IM_CHECK_EQ(
        ui::SelectedIds(*s_App, ui::SelectionItem::Kind::Feature).size(),
        (size_t)2);
    ctx->KeyPress(ImGuiKey_Delete);
    ctx->Yield(3);
    IM_CHECK_EQ(Doc()->FeatureCount(), (size_t)1);
    IM_CHECK_EQ(Doc()->GetFeature(0)->GetId(), kept);
    // With nothing selected the key is a no-op, not a crash or a stray delete.
    ctx->KeyPress(ImGuiKey_Delete);
    ctx->Yield(2);
    IM_CHECK_EQ(Doc()->FeatureCount(), (size_t)1);
  };

  // U1b: the unified pick pipeline — face/body cycling on a repeated click,
  // edge picking outside any armed tool, Ctrl+click multi-select, Escape
  // clears.
  t = IM_REGISTER_TEST(engine, "selection", "pick_cycle_multiselect");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);

    glm::dvec3 min, max;
    Doc()->GetBodies()[0].shape.GetBoundingBox(min, max);
    const glm::vec3 center = (min + max) * 0.5;
    const float radius = glm::length(max - min) * 0.5f;
    s_App->camera->StopAnimation();
    s_App->camera->SetTarget(center);
    s_App->camera->SetUp(glm::vec3(0.0f, 1.0f, 0.0f));
    s_App->camera->SetPosition(
        center + glm::normalize(glm::vec3(1.0f, 0.6f, 1.0f)) * radius * 5.0f);
    ctx->Yield();

    const auto& items = s_App->selection.items;

    // Click the +X face's center pixel — face interior, no edge in range —
    // → one Face item. (The body-center pixel lines up with corner edges.)
    const glm::vec3 faceCenter(max.x, center.y, center.z);
    ctx->MouseMoveToPos(WorldToWindow(faceCenter));
    ctx->Yield();
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield();
    IM_CHECK_EQ(items.size(), (size_t)1);
    IM_CHECK(items[0].kind == ui::SelectionItem::Kind::Face);

    // Same spot again: cycles to the face's body; once more wraps to face.
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield();
    IM_CHECK_EQ(items.size(), (size_t)1);
    IM_CHECK(items[0].kind == ui::SelectionItem::Kind::Body);
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield();
    IM_CHECK(items[0].kind == ui::SelectionItem::Kind::Face);

    // A visible edge midpoint (top edge at z-max): edges outrank faces.
    const glm::vec3 edgeMid((min.x + max.x) * 0.5f, max.y, max.z);
    ctx->MouseMoveToPos(WorldToWindow(edgeMid));
    ctx->Yield();
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield();
    IM_CHECK_EQ(items.size(), (size_t)1);
    IM_CHECK(items[0].kind == ui::SelectionItem::Kind::Edge);

    // Ctrl+click back on the face: toggles it IN alongside the edge.
    ctx->MouseMoveToPos(WorldToWindow(faceCenter));
    ctx->Yield();
    ctx->KeyDown(ImGuiMod_Ctrl);
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->KeyUp(ImGuiMod_Ctrl);
    ctx->Yield();
    IM_CHECK_EQ(items.size(), (size_t)2);
    IM_CHECK(items[0].kind == ui::SelectionItem::Kind::Edge);
    IM_CHECK(items[1].kind == ui::SelectionItem::Kind::Face);

    // Escape clears.
    ctx->KeyPress(ImGuiKey_Escape);
    ctx->Yield();
    IM_CHECK(s_App->selection.Empty());
  };

  // U3: dialog pick slots — arm the Boolean's Target/Tool slots and fill
  // them by clicking bodies in the viewport (overriding the defaults, which
  // are the two most-recent producers).
  t = IM_REGISTER_TEST(engine, "camera", "opening_an_assembly_frames_it");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    // A part far bigger than the default camera distance, in an assembly.
    Doc()->AddFeature(
        std::make_unique<BoxFeature>("Beam", glm::vec3(0), 4000, 200, 300));
    const size_t asmIdx = ui::AddAssembly(*s_App, "Rig");
    ui::SetActivePart(*s_App, asmIdx);
    Occurrence occ;
    occ.name = "Beam";
    occ.partId = s_App->parts[0].id;
    occ.fixed = true;
    s_App->assembly->AddOccurrence(occ);
    ctx->Yield(2);

    const std::string dir =
        (std::filesystem::temp_directory_path() / "designer_open_frame")
            .string();
    std::filesystem::remove_all(dir);
    std::string err;
    IM_CHECK(ui::SaveProject(*s_App, dir, &err));

    // Reopen from scratch with the camera somewhere useless.
    ctx->MenuClick("File/New");
    ctx->Yield();
    s_App->camera->StopAnimation();
    s_App->camera->SetTarget(glm::vec3(0.0f));
    s_App->camera->SetDistance(5.0f); // inside anything of this size
    ctx->Yield();
    IM_CHECK(ui::OpenProject(*s_App, dir, &err));
    ctx->Yield(2);
    s_App->camera->FinishAnimation();
    ctx->Yield();

    // Framed: the camera stands off by something like the model's size,
    // rather than sitting inside it.
    IM_CHECK(s_App->assembly != nullptr);
    IM_CHECK(s_App->camera->GetDistance() > 1000.0f);
    std::filesystem::remove_all(dir);
  };

  // Fitting frames the part, and "frames" means it FILLS the viewport. The
  // fit used to stand off the box's bounding SPHERE — its diagonal — so any
  // part that is not a cube was framed by a circle it never fills: a
  // 1122 x 210 x 16 speaker panel opened at half the viewport height with the
  // rest empty, and every real part needed a scroll-wheel nudge first.
  t = IM_REGISTER_TEST(engine, "camera", "fit_fills_the_viewport");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    // The speaker panel's proportions, which is where this was found.
    Doc()->AddFeature(
        std::make_unique<BoxFeature>("Panel", glm::vec3(0), 210, 16, 1122));
    ctx->Yield(2);
    ui::FitCameraToDocument(*s_App);
    s_App->camera->FinishAnimation();
    ctx->Yield(2);

    glm::vec3 mn, mx;
    IM_CHECK(ui::VisibleSceneBounds(*s_App, mn, mx));
    ImVec2 lo(FLT_MAX, FLT_MAX), hi(-FLT_MAX, -FLT_MAX);
    for (int c = 0; c < 8; c++) {
      const ImVec2 p = WorldToWindow(glm::vec3(
          (c & 1) ? mx.x : mn.x, (c & 2) ? mx.y : mn.y, (c & 4) ? mx.z : mn.z));
      lo.x = std::min(lo.x, p.x);
      lo.y = std::min(lo.y, p.y);
      hi.x = std::max(hi.x, p.x);
      hi.y = std::max(hi.y, p.y);
    }
    // The frame the fit fills is the viewport less what draws over it --
    // here the view cube, read from ImGui (docs/ui/README.md#viewport).
    ImGuiWindow* cube = ImGui::FindWindowByName("##ViewCube");
    IM_CHECK_SILENT(cube != nullptr && cube->Active);
    const glm::vec2 vp0 = s_App->viewportPos, vs0 = s_App->viewportSize;
    const glm::vec4 frame = ui::LargestFreeRect(
        glm::vec4(vp0.x, vp0.y, vp0.x + vs0.x, vp0.y + vs0.y),
        {glm::vec4(cube->Pos.x, cube->Pos.y, cube->Pos.x + cube->Size.x,
                   cube->Pos.y + cube->Size.y)});
    const ImVec2 vp(frame.x, frame.y);
    const ImVec2 size(frame.z - frame.x, frame.w - frame.y);
    const float fillX = (hi.x - lo.x) / size.x;
    const float fillY = (hi.y - lo.y) / size.y;
    ctx->LogInfo("fit fills %.0f%% x %.0f%% of the free viewport",
                 fillX * 100.0f, fillY * 100.0f);

    // Nothing is cut off, or under the cube...
    IM_CHECK(lo.x >= vp.x - 0.5f && hi.x <= vp.x + size.x + 0.5f);
    IM_CHECK(lo.y >= vp.y - 0.5f && hi.y <= vp.y + size.y + 0.5f);
    // ...and the limiting axis reaches the edge, bar the 5% margin. The
    // sphere fit scored 0.57 on this part; the solved one scores 0.95, which
    // is the margin exactly. The threshold sits below that: what must never
    // come back is a fit that frames a part at half the screen.
    IM_CHECK_GT(std::max(fillX, fillY), 0.85f);
  };

  // The camera is global, so arriving at a tab far bigger than the last one
  // used to put you inside it. The first visit to a tab frames it; after
  // that the framing is the user's.
  t = IM_REGISTER_TEST(engine, "camera", "first_visit_to_a_tab_frames_it");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    // A small part in tab 0 and a six-metre one in tab 1, saved and reopened
    // so both arrive unvisited — the state a project always opens in.
    Doc()->AddFeature(
        std::make_unique<BoxFeature>("Chip", glm::vec3(0), 8, 8, 8));
    const size_t big = ui::AddPart(*s_App, "Girder");
    ui::SetActivePart(*s_App, big);
    ctx->Yield();
    Doc()->AddFeature(
        std::make_unique<BoxFeature>("Span", glm::vec3(0), 6000, 300, 300));
    ui::SetActivePart(*s_App, 0);
    ctx->Yield(2);

    const std::string dir =
        (std::filesystem::temp_directory_path() / "designer_tab_frame")
            .string();
    std::filesystem::remove_all(dir);
    std::string err;
    IM_CHECK(ui::SaveProject(*s_App, dir, &err));
    ctx->MenuClick("File/New");
    ctx->Yield();
    IM_CHECK(ui::OpenProject(*s_App, dir, &err));
    ctx->Yield(2);
    s_App->camera->FinishAnimation();

    // Tab 0 (the 8 mm chip) was framed by the open: close in.
    const float small = s_App->camera->GetDistance();
    IM_CHECK(small < 500.0f);

    // Switching to the girder frames it rather than leaving us inside.
    ui::SetActivePart(*s_App, 1);
    ctx->Yield(2);
    s_App->camera->FinishAnimation();
    IM_CHECK(s_App->camera->GetDistance() > 1000.0f);

    // Coming back a second time keeps whatever framing the user set.
    ui::SetActivePart(*s_App, 0);
    ctx->Yield(2);
    s_App->camera->FinishAnimation();
    s_App->camera->SetDistance(42.0f);
    ui::SetActivePart(*s_App, 1);
    ctx->Yield(2);
    s_App->camera->FinishAnimation();
    IM_CHECK(std::abs(s_App->camera->GetDistance() - 42.0f) < 1.0f);
    std::filesystem::remove_all(dir);
  };

  // The Render modal on an assembly tab. Its own Render button carried a
  // part-only test (state.document && bodies), so on an assembly — where
  // `document` is null — it sat greyed out behind a working Render entry,
  // saying "Add a body to render" about an assembly full of parts.
  t = IM_REGISTER_TEST(engine, "render", "modal_enabled_on_an_assembly");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx); // a part with a body
    const size_t asmIdx = ui::AddAssembly(*s_App, "Rig");
    ui::SetActivePart(*s_App, asmIdx);
    ctx->Yield(2);
    IM_CHECK(s_App->assembly != nullptr);

    // Empty assembly: the TOOLBAR button refuses — there is nothing to trace,
    // and opening a modal to say so would be theatre.
    ctx->SetRef("//##DockHost");
    IM_CHECK((ctx->ItemInfo("**/###tb_asm_render").ItemFlags &
              ImGuiItemFlags_Disabled) != 0);

    // With an occurrence in it, the modal opens AND its own Render button is
    // live. That button used to test `state.document && bodies`, which is
    // false on every assembly tab, so it sat greyed behind a working entry
    // saying "Add a body to render" about an assembly full of parts.
    Occurrence occ;
    occ.name = "Block";
    occ.partId = s_App->parts[0].id;
    occ.fixed = true;
    s_App->assembly->AddOccurrence(occ);
    ctx->Yield(2);
    IM_CHECK(s_App->assembly->OccurrenceCount() > 0);
    ToolbarClick(ctx, "###tb_asm_render");
    ctx->Yield(2);
    IM_CHECK(ctx->UiContext->OpenPopupStack.Size > 0); // the modal is up
    const bool rtReady =
        s_App->rayTracer != nullptr && s_App->rayTracer->IsInitialized();
    if (rtReady) {
      IM_CHECK((ctx->ItemInfo("//Render Still/###render_go").ItemFlags &
                ImGuiItemFlags_Disabled) == 0);
    } else {
      // No ray tracing on this GPU: the modal must blame the GPU, not the
      // model for being empty.
      IM_CHECK(ctx->ItemExists("//Render Still/###render_close"));
    }

    // A quick still needs a renderer, not ray tracing, so it renders on
    // every GPU. It runs as a job — the capture on the next frame, the
    // encode on a worker — so frames keep coming while it does.
    std::error_code ec;
    std::filesystem::remove("render.png", ec);
    ctx->ItemClick("//Render Still/###render_mode_quick");
    IM_CHECK((ctx->ItemInfo("//Render Still/###render_go").ItemFlags &
              ImGuiItemFlags_Disabled) == 0);
    // The edges: a line weight in pixels of the still, only while outlines
    // are on (docs/rendering/still-render.md#lines-in-a-quick-still).
    ctx->ItemUncheck("//Render Still/###render_outlines");
    IM_CHECK((ctx->ItemInfo("//Render Still/###render_line_weight").ItemFlags &
              ImGuiItemFlags_Disabled) != 0);
    ctx->ItemCheck("//Render Still/###render_outlines");
    ctx->ItemInputValue("//Render Still/###render_line_weight", 2.0f);
    ctx->ItemClick("//Render Still/###render_go");
    IM_CHECK(s_App->renderJob.active && s_App->renderJob.quick);
    IM_CHECK(s_App->renderJob.outlines);
    IM_CHECK_EQ(s_App->renderJob.lineWeight, 2.0f);
    IM_CHECK(WaitFor(ctx, "the still render",
                     [] { return !s_App->renderJob.active; }));
    IM_CHECK(s_App->renderJob.success);
    IM_CHECK(std::filesystem::exists("render.png"));
    IM_CHECK(std::filesystem::file_size("render.png", ec) > 0);
    std::filesystem::remove("render.png", ec);
    // The dialog keeps its choices for the session: put the viewport's back.
    ctx->ItemInputValue("//Render Still/###render_line_weight", 1.0f);
    ctx->ItemClick("//Render Still/###render_close");
    ctx->Yield();
  };

  // A tab bar of names alone made a part, its drawing and a folder of them
  // look identical until you clicked. Each tab now carries its kind's glyph,
  // and the ids are "###" so they do not move when the label gains one.
  t = IM_REGISTER_TEST(engine, "measure", "assembly_distance");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx); // 2x2x2 at the origin
    glm::dvec3 min, max;
    Doc()->GetBodies()[0].shape.GetBoundingBox(min, max);
    const uint64_t partSlotId = s_App->parts[0].id;

    ui::AddAssembly(*s_App, "Asm");
    ctx->Yield();
    IM_CHECK(s_App->assembly != nullptr);
    Occurrence o1;
    o1.partId = partSlotId;
    o1.fixed = true;
    const uint64_t occ1 = s_App->assembly->AddOccurrence(o1);
    Occurrence o2;
    o2.partId = partSlotId;
    o2.position = glm::vec3(10.0f, 0.0f, 0.0f);
    const uint64_t occ2 = s_App->assembly->AddOccurrence(o2);
    s_App->assembly->BumpVersion();
    ctx->Yield(3); // resync builds the occurrence meshes

    // Slightly-elevated view centered between the boxes; top faces clear.
    const glm::vec3 cA = (min + max) * 0.5;
    const glm::vec3 mid = cA + glm::vec3(5.0f, 0.0f, 0.0f);
    s_App->camera->StopAnimation();
    s_App->camera->SetTarget(mid);
    s_App->camera->SetUp(glm::vec3(0.0f, 1.0f, 0.0f));
    s_App->camera->SetPosition(mid +
                               glm::normalize(glm::vec3(0.3f, 1.0f, 0.4f)) *
                                   float(glm::length(max - min)) * 6.0f);
    ctx->Yield();

    s_App->measure = ui::MeasureState{};
    s_App->measure.active = true;
    ctx->Yield();

    // Top-face centers of each occurrence (world space).
    const glm::vec3 topA(cA.x, max.y, cA.z);
    const glm::vec3 topB = topA + glm::vec3(10.0f, 0.0f, 0.0f);
    ctx->MouseMoveToPos(WorldToWindow(topA));
    ctx->Yield();
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield();
    IM_CHECK_EQ(s_App->measure.picked.size(), (size_t)1);
    IM_CHECK_EQ(s_App->measure.picked[0].occurrenceId, occ1);

    ctx->MouseMoveToPos(WorldToWindow(topB));
    ctx->Yield();
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield();
    IM_CHECK_EQ(s_App->measure.picked.size(), (size_t)2);
    IM_CHECK_EQ(s_App->measure.picked[1].occurrenceId, occ2);
    IM_CHECK(s_App->measure.hasDistanceLine);
    const float gap = glm::length(s_App->measure.distB - s_App->measure.distA);
    IM_CHECK_LE(std::abs(gap - (10.0f - (max.x - min.x))), 1e-3f);

    // ...and it is actually DRAWN. This test asserted `hasDistanceLine` — a
    // variable — and passed for months while the assembly tab rendered
    // nothing at all: the primitive build sat inside `if (state.document)`,
    // which is null on every assembly tab, so the readout said "Distance:
    // 427.814 mm" over a viewport with no line in it and no highlight on the
    // picked edge. A claim that something is visible has to be asserted
    // against the pixels' input, not against the intent.
    std::vector<PrimVertex> prims;
    ui::AppendMeasureOverlay(*s_App, prims);
    IM_CHECK(!prims.empty());
    IM_CHECK(s_App->measure.dimension.valid);
    IM_CHECK(!s_App->measure.dimension.label.empty());

    // Same face, same occurrence → toggles OFF (identity includes the
    // occurrence, so this must not add a third element).
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield();
    IM_CHECK_EQ(s_App->measure.picked.size(), (size_t)1);

    ctx->KeyPress(ImGuiKey_Escape);
    ctx->Yield();
    IM_CHECK(!s_App->measure.active);
  };

  // Two picks inside two placed SUB-ASSEMBLIES. A pick's occurrence is the
  // top-level one, an assembly there: no bodies, no faces. The measure
  // resolved the face against it and listed each pick as "no longer in the
  // model", then could not measure between them -- on the FS car, between
  // "Systems (car)" and "Aero (car)". The leaf below it is what names the
  // face (docs/inspect/README.md#measuring-inside-a-sub-assembly).
  t = IM_REGISTER_TEST(engine, "measure", "between_sub_assemblies");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx); // 2x2x2 at the origin
    glm::dvec3 min, max;
    Doc()->GetBodies()[0].shape.GetBoundingBox(min, max);
    const uint64_t partSlotId = s_App->parts[0].id;

    const size_t subIdx = ui::AddAssembly(*s_App, "Unit");
    ui::SetActivePart(*s_App, subIdx);
    {
      Occurrence o;
      o.name = "Block";
      o.partId = partSlotId;
      o.fixed = true;
      s_App->assembly->AddOccurrence(o);
    }
    const uint64_t subSlotId = s_App->parts[subIdx].id;
    const size_t topIdx = ui::AddAssembly(*s_App, "Car");
    ui::SetActivePart(*s_App, topIdx);
    IM_CHECK(s_App->assembly != nullptr);
    Occurrence u1;
    u1.name = "Systems";
    u1.partId = subSlotId;
    u1.refKind = OccurrenceRef::Assembly;
    u1.fixed = true;
    const uint64_t occ1 = s_App->assembly->AddOccurrence(u1);
    Occurrence u2 = u1;
    u2.name = "Aero";
    u2.position = glm::vec3(10.0f, 0.0f, 0.0f);
    const uint64_t occ2 = s_App->assembly->AddOccurrence(u2);
    ui::SolveActiveAssembly(*s_App);
    s_App->assembly->BumpVersion();
    ctx->Yield(3);

    const glm::vec3 cA = (min + max) * 0.5;
    const glm::vec3 mid = cA + glm::vec3(5.0f, 0.0f, 0.0f);
    s_App->camera->StopAnimation();
    s_App->camera->SetTarget(mid);
    s_App->camera->SetUp(glm::vec3(0.0f, 1.0f, 0.0f));
    s_App->camera->SetPosition(mid +
                               glm::normalize(glm::vec3(0.3f, 1.0f, 0.4f)) *
                                   float(glm::length(max - min)) * 6.0f);
    ctx->Yield();
    s_App->measure = ui::MeasureState{};
    s_App->measure.active = true;
    ctx->Yield();

    // A click just outside each block's far top edge: no face under the
    // cursor, so no whole occurrence, and the edge is the pick -- the
    // edge picks the car's measurement lost.
    const auto nearEdge = [&](float dx) {
      const glm::vec3 centre = cA + glm::vec3(dx, 0.0f, 0.0f);
      const glm::vec3 edge(cA.x + dx, max.y, min.z);
      const ImVec2 e = WorldToWindow(edge), c = WorldToWindow(centre);
      const glm::vec2 out =
          glm::normalize(glm::vec2(e.x - c.x, e.y - c.y)) * 3.0f;
      return ImVec2(e.x + out.x, e.y + out.y);
    };
    ctx->MouseMoveToPos(nearEdge(0.0f));
    ctx->Yield();
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield();
    IM_CHECK_EQ(s_App->measure.picked.size(), (size_t)1);
    ctx->MouseMoveToPos(nearEdge(10.0f));
    ctx->Yield();
    // The hover previews the pair before the click.
    IM_CHECK(s_App->measure.hover.has);
    IM_CHECK(s_App->measure.hover.readout.find("Could not") ==
             std::string::npos);
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield();
    IM_CHECK_EQ(s_App->measure.picked.size(), (size_t)2);
    for (const auto& e : s_App->measure.picked) {
      IM_CHECK_EQ((int)e.kind, (int)ui::MeasureState::Element::Kind::Edge);
      IM_CHECK_EQ(e.innerPath.size(), (size_t)1);
      IM_CHECK(ui::MeasureElementLabel(*s_App, e).find("no longer") ==
               std::string::npos);
    }
    IM_CHECK_EQ(s_App->measure.picked[0].occurrenceId, occ1);
    IM_CHECK_EQ(s_App->measure.picked[1].occurrenceId, occ2);
    IM_CHECK(s_App->measure.readout.find("Could not") == std::string::npos);
    IM_CHECK(s_App->measure.hasDistanceLine);
    const float gap = glm::length(s_App->measure.distB - s_App->measure.distA);
    IM_CHECK_LE(std::abs(gap - (10.0f - (max.x - min.x))), 1e-3f);

    ctx->KeyPress(ImGuiKey_Escape);
    ctx->Yield();
  };

  t = IM_REGISTER_TEST(engine, "handles", "hover_highlights_the_arrow");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    // A pending FILLET has the direct-manipulation handle (its radius); a
    // pending box does not — ComputeHandleSpecs only serves features with a
    // headline scalar (extrude distance, blend radius, revolve angle).
    AddFixtureBox(ctx);
    ctx->Yield();
    const Body& body = Doc()->GetBodies()[0];
    IM_CHECK(!body.elementMap.edgeNames.empty());
    const ElementRef ref{body.createdBy,
                         body.elementMap.edgeNames.begin()->second};
    ui::BeginPreviewFeature(*s_App,
                            std::make_unique<FilletFeature>(
                                "Fillet", std::vector<ElementRef>{ref}, 0.4));
    ctx->Yield(2);
    IM_CHECK(ui::HasViewportHandle(*s_App));
    IM_CHECK(!s_App->viewportHandles.empty());
    const ui::ViewportHandle h = s_App->viewportHandles[0];
    IM_CHECK_EQ(ui::OwnerOf(h.id), ui::HandleOwner::Feature);

    // Nothing under the cursor to start with (the mouse is not on the arrow).
    ctx->MouseMoveToPos(WorldToWindow(h.origin - h.dir * (h.length * 6.0f)));
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->hoveredHandle, (uint64_t)0);

    // On the shaft: hovered, and it is THIS handle, not merely "something".
    ctx->MouseMoveToPos(WorldToWindow(h.origin + h.dir * (h.length * 0.6f)));
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->hoveredHandle, h.id);

    // Moving off clears it — a highlight that never turns off is worse than
    // none, because it stops meaning "you can grab this".
    ctx->MouseMoveToPos(WorldToWindow(h.origin - h.dir * (h.length * 6.0f)));
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->hoveredHandle, (uint64_t)0);
    ui::CancelPendingFeature(*s_App);
  };

  // Per-axis, which is the whole reason the shared handle carries its own
  // colour: hovering the gizmo's X arrow must identify X.
  t = IM_REGISTER_TEST(engine, "handles", "gizmo_hover_names_the_axis");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ui::AddAssembly(*s_App, "Rig");
    ctx->Yield();
    Occurrence occ;
    occ.name = "Block";
    occ.partId = s_App->parts[0].id;
    s_App->assembly->AddOccurrence(occ);
    ctx->Yield(2);
    ui::SelectOccurrence(*s_App, s_App->assembly->GetOccurrences()[0].id);
    ctx->Yield(2);

    // Three translate arrows (and their arcs) are published, one per axis.
    IM_CHECK(s_App->viewportHandles.size() >= 3);
    int axesSeen = 0;
    for (const ui::ViewportHandle& h : s_App->viewportHandles)
      if (ui::OwnerOf(h.id) == ui::HandleOwner::Gizmo &&
          h.kind == ui::HandleKind::Linear)
        axesSeen++;
    IM_CHECK_EQ(axesSeen, 3);

    for (const ui::ViewportHandle& h : s_App->viewportHandles) {
      if (ui::OwnerOf(h.id) != ui::HandleOwner::Gizmo ||
          h.kind != ui::HandleKind::Linear)
        continue;
      ctx->MouseMoveToPos(WorldToWindow(h.origin + h.dir * (h.length * 0.6f)));
      ctx->Yield(2);
      // The axis under the cursor is the one reported — not the first one.
      IM_CHECK_EQ(ui::GizmoAxisOf(ui::SubOf(s_App->hoveredHandle)),
                  ui::GizmoAxisOf(ui::SubOf(h.id)));
    }

    // And the highlight reaches the DRAWN output, not just the state: the
    // same handles, drawn with and without a hover, must differ — and only
    // in the hovered axis's own strokes.
    const uint64_t xId =
        ui::HandleId(ui::HandleOwner::Gizmo, ui::GizmoSub(0, /*rotate=*/false));
    const auto drawnWith = [&](uint64_t hovered) {
      s_App->hoveredHandle = hovered;
      s_App->viewportHandles.clear(); // rebuilt by the call below
      ui::PublishGizmoHandles(*s_App);
      std::vector<PrimVertex> prims;
      ui::DrawViewportHandles(*s_App, prims);
      return prims;
    };
    const std::vector<PrimVertex> plain = drawnWith(0);
    const std::vector<PrimVertex> hoveredX = drawnWith(xId);
    IM_CHECK_EQ(plain.size(), hoveredX.size()); // geometry is untouched
    IM_CHECK(!plain.empty());
    int brighter = 0;
    for (size_t i = 0; i < plain.size(); i++) {
      IM_CHECK(plain[i].posThis == hoveredX[i].posThis);
      // The stroke is thick: the whole point of the shared drawer.
      IM_CHECK(plain[i].params.x >= 1.5f);
      if (plain[i].color != hoveredX[i].color) {
        brighter++;
        // Brighter, and still recognisably the axis's own colour: X stays
        // red rather than turning into one shared accent.
        IM_CHECK(hoveredX[i].color.r > plain[i].color.r);
        IM_CHECK(hoveredX[i].color.r > hoveredX[i].color.g);
      }
    }
    IM_CHECK(brighter > 0);
  };

  // Reported: clicking a POINT in a sketch highlighted the point and one of
  // the lines next to it. A body pick and a vertex pick both stored {id, 0},
  // so the drawing code — which could only compare the entity — lit the whole
  // line whenever one of its vertices was selected.
}
