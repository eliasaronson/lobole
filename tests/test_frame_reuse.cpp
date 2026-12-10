// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include <catch2/catch_test_macros.hpp>

#include "app/FrameReuse.h"
#include "render/FrameKey.h"

#include <glm/glm.hpp>

#include <vector>

// An idle frame equal to the one on screen is not drawn
// (docs/rendering/frame-pacing.md#an-unchanged-frame-is-not-drawn): the
// decision and the key, headless. The end-to-end count is the GUI test
// frametime/idle_frames_are_not_drawn.

using app::FrameReuse;
using render::FrameKey;

TEST_CASE("frame reuse: only an idle frame equal to the shown one is reused",
          "[pacer]") {
  FrameReuse r;
  // Nothing shown yet: draw.
  CHECK_FALSE(r.Reuse(true, 42));
  r.Shown(42);
  CHECK(r.Reuse(true, 42));
  // A different frame draws; so does the same one at full rate, where the
  // present is what paces the loop.
  CHECK_FALSE(r.Reuse(true, 43));
  CHECK_FALSE(r.Reuse(false, 42));
  // The screen may no longer show it: draw until a frame is shown again.
  r.Forget();
  CHECK_FALSE(r.Reuse(true, 42));
  r.Shown(43);
  CHECK(r.Reuse(true, 43));
  CHECK_FALSE(r.Reuse(true, 42));
}

TEST_CASE("frame key: equal content agrees, any difference does not",
          "[pacer]") {
  const auto keyOf = [](const std::vector<glm::vec3>& v, glm::mat4 m) {
    FrameKey k;
    k.Vector(v);
    k.Pod(m);
    return k.Value();
  };
  const std::vector<glm::vec3> pts{{0, 0, 0}, {1, 2, 3}};
  const glm::mat4 id(1.0f);
  CHECK(keyOf(pts, id) == keyOf(pts, id));
  std::vector<glm::vec3> moved = pts;
  moved[1].z = 3.0001f;
  CHECK(keyOf(moved, id) != keyOf(pts, id));
  glm::mat4 turned = id;
  turned[3][0] = 1e-6f;
  CHECK(keyOf(pts, turned) != keyOf(pts, id));
  // Where one list ends and the next starts is part of the key.
  FrameKey a, b;
  a.Vector(std::vector<int>{1, 2});
  a.Vector(std::vector<int>{3});
  b.Vector(std::vector<int>{1});
  b.Vector(std::vector<int>{2, 3});
  CHECK(a.Value() != b.Value());
  // Unique(): never the same twice, so a frame that calls it always draws.
  FrameKey u1, u2;
  u1.Unique();
  u2.Unique();
  CHECK(u1.Value() != u2.Value());
}
