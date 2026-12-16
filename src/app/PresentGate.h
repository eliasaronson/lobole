// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// Keeps the frame loop out of a present that could block
// (docs/rendering/frame-pacing.md#a-window-that-is-not-shown). On Wayland a
// FIFO present waits, with no timeout, until the compositor has shown the one
// before it, and a compositor shows nothing of a window in the scratchpad or
// on another workspace. So main.cpp waits for the previous frame itself
// (app/WaylandFrames.h), with a timeout, and when that runs out the frame it
// drew is held back and the loop goes on without the swapchain until the
// window is shown again.
//
// The bookkeeping only, so it is tested without a device or a compositor
// (tests/test_present_gate.cpp).
namespace app {

class PresentGate {
public:
  // How long a visible window's previous frame may take to be shown: several
  // refreshes of a slow display. Passing it while the window IS visible (a
  // GPU frame longer than this) costs an iteration that does not draw: the
  // held frame goes as soon as the one before it is shown.
  static constexpr int kShownTimeoutMs = 100;
  // What paces the loop at full rate while no present does.
  static constexpr double kPaceSeconds = 1.0 / 60.0;

  // A new swapchain: nothing is held or owed on it. `bounded`: its presents
  // could block, and the frame before can be waited for (Wayland, FIFO).
  // False leaves every present as it was.
  void Reset(bool bounded) { *this = PresentGate(bounded); }
  PresentGate() = default;

  bool Bounded() const { return m_bounded; }
  // How long to wait for the previous frame, or for an image: not at all once
  // the window is known not to be shown, so an iteration then costs what its
  // own work costs.
  int TimeoutMs() const { return Hidden() ? 0 : kShownTimeoutMs; }

  void Presented() { Reset(m_bounded); }
  // The wait ran out with a frame drawn: it is presented later, as it is.
  // Its image is acquired and its semaphore signalled, so nothing else can
  // be done with it.
  void Hold(double now) {
    m_held = true;
    Hide(now);
  }
  // The swapchain had no image to give in time: a driver that queues its
  // presents stops here instead.
  void NoImage(double now) { Hide(now); }

  bool Held() const { return m_held; }
  bool Hidden() const { return m_hiddenSince >= 0.0; }
  double HiddenFor(double now) const {
    return Hidden() ? now - m_hiddenSince : 0.0;
  }

private:
  explicit PresentGate(bool bounded) : m_bounded(bounded) {}
  void Hide(double now) {
    if (!Hidden())
      m_hiddenSince = now;
  }

  bool m_bounded = false;
  bool m_held = false;
  double m_hiddenSince = -1.0; // < 0: shown, as far as is known
};

} // namespace app
