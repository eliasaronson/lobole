// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "render/FrameKey.h"

#include <cstdint>

struct ImDrawData;

// An idle window whose next frame would be the frame already on screen does
// not draw it: no shadow map, no SSAO chain, no scene, no interface, no
// present (docs/rendering/frame-pacing.md#an-unchanged-frame-is-not-drawn).
// The picture is the one the last present left, so not a pixel differs.
//
// Pure logic, like FramePacer: main.cpp builds the frame's key (the scene
// renderers' HashContent, the view, the prepass settings, the interface's
// draw data) and asks; the verdict is unit-tested without a GPU.
namespace app {

class FrameReuse {
public:
  // Show the frame on screen again instead of drawing `key`'s? Only in an
  // iteration the idle throttle paced: at full rate the present is what
  // paces the loop, and an iteration that skipped it would spin.
  [[nodiscard]] bool Reuse(bool idlePaced, uint64_t key) const {
    return idlePaced && m_valid && key == m_shown;
  }
  // A frame drawn from `key` reached the screen.
  void Shown(uint64_t key) {
    m_shown = key;
    m_valid = true;
  }
  // The screen may no longer show the last frame drawn, or a frame was drawn
  // without a key: a resize, a rebuilt swapchain, device or font atlas, a
  // window the system asked to repaint, a present that failed, an active
  // frame (which builds no key, so costs nothing at full rate).
  void Forget() { m_valid = false; }

private:
  uint64_t m_shown = 0;
  bool m_valid = false;
};

// The interface's part of the key: every vertex, index and command ImGui
// hands the backend this frame, and where it lands.
void HashDrawData(const ImDrawData& drawData, render::FrameKey& key);

} // namespace app
