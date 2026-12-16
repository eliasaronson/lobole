// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include <catch2/catch_test_macros.hpp>

#include "app/PresentGate.h"

// What the loop does about a frame that nobody shows
// (docs/rendering/frame-pacing.md#a-window-that-is-not-shown), without a
// device. tests/hidden_window_smoke.py has the real compositor.

using app::PresentGate;

TEST_CASE("present gate: a held frame is polled for, then presented",
          "[pacer]") {
  PresentGate g;
  CHECK_FALSE(g.Bounded());
  g.Reset(true);
  CHECK(g.Bounded());
  CHECK_FALSE(g.Hidden());
  CHECK(g.TimeoutMs() == PresentGate::kShownTimeoutMs);
  g.Hold(10.0);
  CHECK(g.Held());
  CHECK(g.Hidden());
  CHECK(g.TimeoutMs() == 0); // the loop does not wait while hidden
  g.Hold(11.0);
  CHECK(g.HiddenFor(12.0) == 2.0); // since it was first hidden
  g.Presented();
  CHECK(g.Bounded());
  CHECK_FALSE(g.Held());
  CHECK_FALSE(g.Hidden());
  CHECK(g.HiddenFor(13.0) == 0.0);
  CHECK(g.TimeoutMs() == PresentGate::kShownTimeoutMs);
}

TEST_CASE("present gate: no image is hidden with nothing held", "[pacer]") {
  PresentGate g;
  g.Reset(true);
  g.NoImage(1.0);
  CHECK(g.Hidden());
  CHECK_FALSE(g.Held());
  CHECK(g.TimeoutMs() == 0);
  // Drawn at last, but the frame before is still not shown: held.
  g.Hold(2.0);
  CHECK(g.Held());
  CHECK(g.HiddenFor(3.0) == 2.0);
}

TEST_CASE("present gate: a new swapchain holds nothing", "[pacer]") {
  PresentGate g;
  g.Reset(true);
  g.Hold(1.0);
  g.Reset(true);
  CHECK_FALSE(g.Held());
  CHECK_FALSE(g.Hidden());
  g.Reset(false);
  CHECK_FALSE(g.Bounded());
}
