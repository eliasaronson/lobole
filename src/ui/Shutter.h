// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// A film frame's sub-frames (docs/rendering/still-render.md#motion-blur):
// where the active assembly and the camera stand at moments spread over the
// shutter, for a still that is the mean of them. The document is never
// touched -- a sub-frame's pose is a display pose -- and the pose and the
// camera shown before are put back when the shutter goes, however the render
// ended.

#include "render/Camera.h"
#include "ui/DisplayPose.h"

#include <cstddef>
#include <memory>
#include <optional>
#include <vector>

namespace ui {

struct AppState;

// One sub-frame, prepared: every check made and every solve done. All of a
// frame's give the same of the two.
struct SubFrame {
  std::shared_ptr<const DisplayPose> pose; // PrepareDisplayPose's
  std::optional<Camera> camera;
};

// The most sub-frames a frame takes. Each is posed and drawn whole while the
// app waits, and all are prepared before the first is drawn: some MB each on
// a big assembly.
inline constexpr size_t kMaxSubFrames = 256;

class Shutter {
public:
  Shutter(AppState& state, std::vector<SubFrame> frames);
  ~Shutter();
  Shutter(const Shutter&) = delete;
  Shutter& operator=(const Shutter&) = delete;

  size_t Count() const { return m_frames.size(); }
  // Shows sub-frame `i` and brings the renderers to it. Throws
  // std::runtime_error when its pose cannot be shown.
  void Place(size_t i);
  // What the poses placed so far were drawn with, in order: empty for
  // sub-frames that move the camera alone.
  const std::vector<DisplayPoseOutcome>& Shown() const { return m_shown; }
  // The routes as sub-frame i drew them, beside Shown()[i].
  const std::vector<std::vector<DisplayPoseOutcome::StaleRoute>>&
  Routes() const {
    return m_routes;
  }

private:
  AppState& m_state;
  std::vector<SubFrame> m_frames;
  std::vector<DisplayPoseOutcome> m_shown;
  std::vector<std::vector<DisplayPoseOutcome::StaleRoute>> m_routes;
  bool m_showing = false; // still set after a pose that failed as it was shown
  std::shared_ptr<const DisplayPose> m_before;
  std::optional<Camera> m_camera;
};

} // namespace ui
