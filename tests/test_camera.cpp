// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "render/Camera.h"

#include <cmath>
#include <utility>

using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

TEST_CASE("Orbit preserves the distance to the target", "[camera]") {
  Camera cam;
  const glm::vec3 defaultPosition = Camera::DefaultIsometricPosition();
  const float d0 = glm::length(cam.GetPosition() - cam.GetTarget());
  CHECK_THAT(d0, WithinAbs(glm::length(defaultPosition), 1e-4f));
  cam.Orbit(37.0, -21.0);
  CHECK_THAT(glm::length(cam.GetPosition() - cam.GetTarget()),
             WithinRel(d0, 1e-4f));
}

TEST_CASE("Orbit does not gimbal-lock through vertical", "[camera]") {
  Camera cam;
  const glm::vec3 target = cam.GetTarget();
  const float d0 = glm::length(cam.GetPosition() - target);

  // Sweep vertically well past straight-up and straight-down, many times. The
  // old spherical orbit clamped near the poles and stopped moving; the
  // trackball keeps tumbling and stays finite with the distance preserved.
  glm::vec3 prev = cam.GetPosition();
  bool everStuck = false;
  for (int i = 0; i < 300; i++) {
    cam.Orbit(0.0, 120.0); // a big vertical drag each step
    const glm::vec3 p = cam.GetPosition();
    REQUIRE(std::isfinite(p.x));
    REQUIRE(std::isfinite(p.y));
    REQUIRE(std::isfinite(p.z));
    CHECK_THAT(glm::length(p - target), WithinRel(d0, 1e-3f));
    if (glm::length(p - prev) < 1e-4f)
      everStuck = true; // two consecutive frames identical → stuck at a pole
    prev = p;
  }
  CHECK_FALSE(everStuck);
}

TEST_CASE("Camera basis stays orthonormal under arbitrary tumbling",
          "[camera]") {
  // The quaternion orientation can never drift: forward/up/right stay a unit
  // orthonormal frame no matter how the view is orbited and rolled.
  Camera cam;
  for (int i = 0; i < 200; i++) {
    cam.Orbit(53.0, -91.0);
    cam.Roll(17.0);
    const glm::vec3 f = cam.GetForward(), u = cam.GetUp(), r = cam.GetRight();
    CHECK_THAT(glm::length(f), WithinAbs(1.0f, 1e-3f));
    CHECK_THAT(glm::length(u), WithinAbs(1.0f, 1e-3f));
    CHECK_THAT(glm::length(r), WithinAbs(1.0f, 1e-3f));
    CHECK_THAT(glm::dot(f, u), WithinAbs(0.0f, 1e-3f));
    CHECK_THAT(glm::dot(f, r), WithinAbs(0.0f, 1e-3f));
    CHECK_THAT(glm::dot(u, r), WithinAbs(0.0f, 1e-3f));
  }
}

TEST_CASE("Resetting the view after tumbling is never degenerate", "[camera]") {
  // The exact bug the refactor removes: a stale up vector left the reset view
  // collapsed (right = forward x up == 0). Orientation is the only state now,
  // so a look-at reset always yields a valid frame.
  Camera cam;
  for (int i = 0; i < 50; i++)
    cam.Orbit(0.0, 130.0); // tumble repeatedly through the poles
  const glm::vec3 defaultPosition = Camera::DefaultIsometricPosition();
  cam.SetPosition(defaultPosition);
  cam.SetTarget(glm::vec3(0, 0, 0));
  cam.SetUp(glm::vec3(0, 1, 0));

  const glm::vec3 pos = cam.GetPosition();
  CHECK_THAT(pos.x, WithinAbs(defaultPosition.x, 1e-3f));
  CHECK_THAT(pos.y, WithinAbs(defaultPosition.y, 1e-3f));
  CHECK_THAT(pos.z, WithinAbs(defaultPosition.z, 1e-3f));
  CHECK_THAT(glm::length(cam.GetRight()),
             WithinAbs(1.0f, 1e-3f)); // not collapsed
  CHECK(std::isfinite(cam.GetViewMatrix()[0][0]));
}

TEST_CASE("SetTarget keeps the position; SetPosition keeps the target",
          "[camera]") {
  Camera cam;
  const glm::vec3 p = cam.GetPosition();
  cam.SetTarget(glm::vec3(2, 1, 0));
  CHECK_THAT(glm::length(cam.GetPosition() - p), WithinAbs(0.0f, 1e-3f));
  CHECK_THAT(glm::length(cam.GetTarget() - glm::vec3(2, 1, 0)),
             WithinAbs(0.0f, 1e-3f));

  const glm::vec3 t = cam.GetTarget();
  cam.SetPosition(glm::vec3(-3, 4, 2));
  CHECK_THAT(glm::length(cam.GetTarget() - t), WithinAbs(0.0f, 1e-3f));
  CHECK_THAT(glm::length(cam.GetPosition() - glm::vec3(-3, 4, 2)),
             WithinAbs(0.0f, 1e-3f));
}

TEST_CASE("AlignToFace on a horizontal face resolves to a valid top-down view",
          "[camera]") {
  // faceNormal == world-up is the collinear case the old code special-cased by
  // hand; the guarded look-at now handles it, so the animated result is a clean
  // straight-down view rather than a NaN.
  Camera cam;
  for (int i = 0; i < 10; i++)
    cam.Orbit(40.0, 40.0); // arbitrary starting orientation
  cam.AlignToFace(glm::vec3(0, 0, 0), glm::vec3(0, 1, 0), 5.0f);
  cam.Update(2.0f); // run the 1s animation to completion in one step

  const glm::vec3 f = cam.GetForward();
  CHECK_THAT(glm::dot(f, glm::vec3(0, -1, 0)),
             WithinAbs(1.0f, 1e-2f)); // looks down
  CHECK_THAT(glm::length(cam.GetRight()),
             WithinAbs(1.0f, 1e-3f)); // valid frame
  CHECK_THAT(cam.GetPosition().y,
             WithinRel(5.0f, 1e-2f)); // faceCenter + n*dist
  CHECK(std::isfinite(cam.GetPosition().x));
}

TEST_CASE("SnapToView orients instantly with no animation", "[camera]") {
  Camera cam;
  for (int i = 0; i < 10; i++)
    cam.Orbit(40.0, 40.0); // arbitrary starting orientation
  const glm::vec3 pivot = cam.GetTarget();
  const float d0 = cam.GetDistance();

  cam.SnapToView(glm::vec3(0, 0, 1), glm::vec3(0, 1, 0)); // front
  CHECK(!cam.IsAnimating()); // effective immediately, no Update needed
  CHECK_THAT(glm::dot(cam.GetForward(), glm::vec3(0, 0, -1)),
             WithinAbs(1.0f, 1e-4f));
  CHECK_THAT(glm::dot(cam.GetUp(), glm::vec3(0, 1, 0)), WithinAbs(1.0f, 1e-4f));
  // Pivot and zoom are untouched: only the orientation snaps.
  CHECK_THAT(glm::length(cam.GetTarget() - pivot), WithinAbs(0.0f, 1e-5f));
  CHECK_THAT(cam.GetDistance(), WithinRel(d0, 1e-4f));

  // Straight-down view: the explicit up resolves the collinear-up case.
  cam.SnapToView(glm::vec3(0, 1, 0), glm::vec3(0, 0, -1)); // top
  CHECK_THAT(glm::dot(cam.GetForward(), glm::vec3(0, -1, 0)),
             WithinAbs(1.0f, 1e-4f));
  CHECK_THAT(glm::dot(cam.GetUp(), glm::vec3(0, 0, -1)),
             WithinAbs(1.0f, 1e-4f));
  CHECK_THAT(glm::length(cam.GetRight()), WithinAbs(1.0f, 1e-3f));
}

TEST_CASE("SnapToView cancels an in-flight animation", "[camera]") {
  Camera cam;
  cam.AlignToFace(glm::vec3(0, 0, 0), glm::vec3(0, 1, 0), 5.0f); // 1s animation
  CHECK(cam.IsAnimating());
  cam.SnapToView(glm::vec3(0, 0, 1), glm::vec3(0, 1, 0));
  CHECK(!cam.IsAnimating());
  cam.Update(0.5f); // a later frame must not resume the animation
  CHECK_THAT(glm::dot(cam.GetForward(), glm::vec3(0, 0, -1)),
             WithinAbs(1.0f, 1e-4f));
}

namespace {
glm::vec2 Pixel(const Camera& cam, const glm::vec3& p) {
  const glm::vec4 clip = cam.GetViewProjectionMatrix() * glm::vec4(p, 1.0f);
  return glm::vec2(clip) / clip.w;
}
} // namespace

TEST_CASE("ZoomAbout keeps the point on its pixel at any depth", "[camera]") {
  Camera cam;
  cam.SetAspectRatio(1.6f);
  // Off-centre, and nearer the camera than the pivot: a zoom that only held
  // points at the pivot's depth would move it.
  const glm::vec3 p = cam.GetTarget() + cam.GetRight() * 3.0f +
                      cam.GetUp() * -2.0f - cam.GetForward() * 5.0f;
  const glm::vec2 before = Pixel(cam, p);
  const float d0 = cam.GetDistance();
  for (const double delta : {-2.0, -2.0, 2.0, 5.0}) {
    cam.ZoomAbout(delta, p);
    CHECK_THAT(Pixel(cam, p).x, WithinAbs(before.x, 1e-4f));
    CHECK_THAT(Pixel(cam, p).y, WithinAbs(before.y, 1e-4f));
  }
  CHECK(cam.GetDistance() != d0); // it did zoom
}

TEST_CASE("ZoomAbout at the distance limit leaves the view alone", "[camera]") {
  Camera cam;
  cam.SetDistance(0.0f); // pinned at the minimum
  const glm::vec3 pivot = cam.GetTarget();
  const float d = cam.GetDistance();
  cam.ZoomAbout(-5.0, pivot + cam.GetRight() * 10.0f);
  CHECK_THAT(cam.GetDistance(), WithinAbs(d, 1e-6f));
  CHECK(glm::length(cam.GetTarget() - pivot) < 1e-5f);
}

TEST_CASE("ZoomAbout the pivot is a plain Zoom", "[camera]") {
  Camera a, b;
  a.ZoomAbout(-3.0, a.GetTarget());
  b.Zoom(-3.0);
  CHECK(glm::length(a.GetPosition() - b.GetPosition()) < 1e-4f);
  CHECK(glm::length(a.GetTarget() - b.GetTarget()) < 1e-5f);
}

TEST_CASE("OrbitAbout turns about the point, wherever it is", "[camera]") {
  Camera cam;
  cam.SetAspectRatio(1.6f);
  // Off-centre and nearer than the pivot, as a surface under the cursor is.
  const glm::vec3 p = cam.GetTarget() + cam.GetRight() * 4.0f +
                      cam.GetUp() * 1.5f - cam.GetForward() * 6.0f;
  const float d0 = cam.GetDistance();
  const float r0 = glm::length(cam.GetPosition() - p);
  const glm::vec3 f0 = cam.GetForward();
  for (int i = 0; i < 20; i++) {
    cam.OrbitAbout(p, 23.0, -11.0);
    // The eye keeps its distance from the point, and from its pivot, which
    // stays where the view's axis puts it.
    CHECK_THAT(glm::length(cam.GetPosition() - p), WithinRel(r0, 1e-3f));
    CHECK_THAT(cam.GetDistance(), WithinRel(d0, 1e-6f));
    CHECK(glm::length(cam.GetPosition() + cam.GetForward() * cam.GetDistance() -
                      cam.GetTarget()) < 1e-3f * d0);
  }
  CHECK(glm::dot(cam.GetForward(), f0) < 0.99f); // it did turn
}

TEST_CASE("OrbitAbout keeps the point on its pixel", "[camera]") {
  Camera cam;
  cam.SetAspectRatio(1.6f);
  const glm::vec3 p = cam.GetTarget() + cam.GetRight() * -3.0f +
                      cam.GetUp() * 2.0f + cam.GetForward() * 2.0f;
  const glm::vec2 before = Pixel(cam, p);
  // The eye and the orientation turn together about p, so p is where it was
  // in the camera's own frame: the same pixel after any drag.
  for (const auto& [dx, dy] :
       {std::pair{40.0, 25.0}, {-90.0, 10.0}, {0.0, -60.0}}) {
    cam.OrbitAbout(p, dx, dy);
    CHECK_THAT(Pixel(cam, p).x, WithinAbs(before.x, 1e-4f));
    CHECK_THAT(Pixel(cam, p).y, WithinAbs(before.y, 1e-4f));
  }
}

TEST_CASE("OrbitAbout the pivot is a plain Orbit", "[camera]") {
  Camera a, b;
  a.OrbitAbout(a.GetTarget(), 37.0, -21.0);
  b.Orbit(37.0, -21.0);
  CHECK(glm::length(a.GetPosition() - b.GetPosition()) < 1e-4f);
  CHECK(glm::length(a.GetTarget() - b.GetTarget()) < 1e-5f);
  CHECK(glm::length(a.GetForward() - b.GetForward()) < 1e-5f);
}

TEST_CASE("ReseatPivot moves the pivot onto the point, not the view",
          "[camera]") {
  Camera cam;
  cam.SetAspectRatio(1.6f);
  // A surface point off-centre and nearer than the pivot.
  const glm::vec3 p =
      cam.GetTarget() + cam.GetRight() * 2.0f - cam.GetForward() * 7.0f;
  const glm::mat4 view = cam.GetViewMatrix();
  const glm::vec3 eye = cam.GetPosition();
  cam.ReseatPivot(p);
  for (int c = 0; c < 4; c++)
    for (int r = 0; r < 4; r++)
      CHECK_THAT(cam.GetViewMatrix()[c][r], WithinAbs(view[c][r], 1e-4f));
  CHECK(glm::length(cam.GetPosition() - eye) < 1e-4f);
  // The pivot is at the point's depth, on the line of sight.
  CHECK_THAT(glm::dot(cam.GetTarget() - p, cam.GetForward()),
             WithinAbs(0.0f, 1e-4f));
  CHECK_THAT(cam.GetDistance(),
             WithinRel(glm::dot(p - eye, cam.GetForward()), 1e-5f));

  // Behind the eye there is no depth to take: nothing changes.
  const glm::vec3 pivot = cam.GetTarget();
  cam.ReseatPivot(eye - cam.GetForward() * 3.0f);
  CHECK(glm::length(cam.GetTarget() - pivot) < 1e-6f);
}

TEST_CASE("A zoom onto a surface then a re-seat leaves the pivot on it",
          "[camera]") {
  // The reported drift: zoom-outs off-centre push the pivot sideways, and a
  // zoom-in on the model leaves it at its old proportional depth. Re-seated
  // after each surface-anchored zoom, it ends on the surface's depth.
  Camera cam;
  cam.SetAspectRatio(1.6f);
  const glm::vec3 surface = cam.GetTarget() - cam.GetForward() * 3.0f;
  for (int i = 0; i < 6; i++) // empty space far to the side, zooming out
    cam.ZoomAbout(2.0, cam.GetTarget() + cam.GetRight() * 40.0f);
  cam.ZoomAbout(-2.0, surface);
  cam.ReseatPivot(surface);
  CHECK_THAT(glm::dot(cam.GetTarget() - surface, cam.GetForward()),
             WithinAbs(0.0f, 1e-3f * cam.GetDistance()));
}

TEST_CASE("The camera's depth is reversed: near 1, far 0", "[camera][depth]") {
  Camera cam;
  cam.SetAspectRatio(1.6f);
  // A desk-scale and a track-scale distance: the clip planes follow it.
  for (const float distance : {60.0f, 20000.0f}) {
    cam.SetTarget(glm::vec3(0.0f));
    cam.SetPosition(glm::vec3(0.0f, -distance, 0.0f));
    const glm::mat4 proj = cam.GetProjectionMatrix();
    const auto depthAt = [&](float dist) {
      const glm::vec4 clip = proj * glm::vec4(0.0f, 0.0f, -dist, 1.0f);
      return clip.z / clip.w;
    };
    INFO("viewing distance " << distance);
    CHECK_THAT(depthAt(cam.GetNearPlane()),
               WithinAbs(camdepth::kNdcNear, 1e-5f));
    CHECK_THAT(depthAt(cam.GetFarPlane()), WithinAbs(camdepth::kNdcFar, 1e-7f));
    // What the SSAO blur computes from the sample takes it back.
    for (const float dist : {distance * 0.1f, distance, distance * 10.0f})
      CHECK_THAT(camdepth::LinearDepth(proj, depthAt(dist)),
                 WithinRel(dist, 1e-4f));
  }
}

TEST_CASE("A 0.1 mm film keeps its own depth at 40 m", "[camera][depth]") {
  // The race films' stickers: under standard depth a step of the buffer was
  // 5 mm at 20 m, and the bodywork showed through the numbers on it.
  Camera cam;
  cam.SetTarget(glm::vec3(0.0f));
  for (const float distance : {5000.0f, 20000.0f, 40000.0f}) {
    cam.SetPosition(glm::vec3(0.0f, -distance, 0.0f));
    const glm::mat4 proj = cam.GetProjectionMatrix();
    float last = 2.0f;
    for (int film = 0; film < 50; ++film) {
      const glm::vec4 clip =
          proj * glm::vec4(0.0f, 0.0f, -(distance + 0.1f * film), 1.0f);
      const float d = clip.z / clip.w;
      INFO("film " << film << " at " << distance);
      REQUIRE(d < last); // each layer behind the one before it
      last = d;
    }
  }
}

TEST_CASE("Resetting the lens keeps the target's size on screen", "[camera]") {
  for (const float fov : {8.0f, 30.0f, 90.0f}) {
    Camera cam;
    cam.SetAspectRatio(1.5f);
    cam.SetTarget(glm::vec3(10.0f, -4.0f, 7.0f));
    cam.SetFOV(fov);
    cam.SetDistance(400.0f);
    // A millimetre at the target, across the view, in clip space.
    const auto size = [&] {
      const auto x = [&](const glm::vec3& p) {
        const glm::vec4 c =
            cam.GetProjectionMatrix() * cam.GetViewMatrix() * glm::vec4(p, 1);
        return c.x / c.w;
      };
      return x(cam.GetTarget() + cam.GetRight()) - x(cam.GetTarget());
    };
    const float before = size();
    const glm::vec3 look = cam.GetForward();
    if (fov == Camera::kDefaultFovDegrees)
      CHECK(cam.ViewDistance() == cam.GetDistance());
    cam.ResetLens();
    CHECK(cam.GetFOV() == Camera::kDefaultFovDegrees);
    CHECK_THAT(size(), WithinRel(before, 1e-3f));
    CHECK(glm::length(cam.GetForward() - look) < 1e-5f);
  }
}

TEST_CASE("A lens reset while a view turns lands at the same size",
          "[camera]") {
  Camera cam;
  cam.SetFOV(90.0f);
  cam.SetDistance(100.0f);
  const float want = cam.ViewDistance();
  cam.AlignToFace(cam.GetTarget(), glm::vec3(1, 0, 0));
  cam.Update(0.3f);
  cam.ResetLens();
  cam.Update(5.0f);
  CHECK_FALSE(cam.IsAnimating());
  CHECK_THAT(cam.GetDistance(), WithinRel(want, 1e-4f));
}

TEST_CASE("A pan keeps the point under the cursor's pace at any lens",
          "[camera]") {
  // The same drag moves the target the same share of the frame.
  const auto share = [](float fov) {
    Camera cam;
    cam.SetFOV(fov);
    cam.SetDistance(300.0f);
    const glm::vec3 was = cam.GetTarget();
    cam.Pan(50.0, 0.0);
    return glm::length(cam.GetTarget() - was) /
           (300.0f * std::tan(glm::radians(0.5f * fov)));
  };
  CHECK_THAT(share(10.0f), WithinRel(share(30.0f), 1e-3f));
  CHECK_THAT(share(100.0f), WithinRel(share(30.0f), 1e-3f));
}

TEST_CASE("The projection for an aspect is the viewport's", "[camera][depth]") {
  Camera cam;
  cam.SetAspectRatio(1.25f);
  CHECK(cam.GetProjectionMatrixForAspect(1.25f) == cam.GetProjectionMatrix());
}
