// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/Shutter.h"

#include "common/Logger.h"
#include "ui/AppState.h"
#include "ui/RendererSync.h"

#include <exception>
#include <utility>

namespace ui {

Shutter::Shutter(AppState& state, std::vector<SubFrame> frames)
    : m_state(state), m_frames(std::move(frames)) {
  // One an edit has ended since is not put back.
  DropStaleDisplayPose(state);
  m_before = state.displayPose;
  if (state.camera)
    m_camera = *state.camera;
}

Shutter::~Shutter() {
  if (m_camera && m_state.camera)
    *m_state.camera = *m_camera;
  if (m_shown.empty())
    return; // no pose was shown
  if (!m_before) {
    ClearDisplayPose(m_state);
    return;
  }
  try {
    (void)ShowDisplayPose(m_state, m_before);
    if (m_before->request.routes == PoseRoutes::Solved)
      FinishDisplayPoseRoutes(m_state);
  } catch (const std::exception& e) {
    LOG_ERROR("Motion blur: the display pose shown before could not be put "
              "back ({}); cleared",
              e.what());
    ClearDisplayPose(m_state);
  }
}

void Shutter::Place(size_t i) {
  const SubFrame& f = m_frames.at(i);
  if (f.pose) {
    m_shown.push_back(ShowDisplayPose(m_state, f.pose));
    if (f.pose->request.routes == PoseRoutes::Solved)
      FinishDisplayPoseRoutes(m_state);
    m_routes.push_back(DisplayPoseRouteRows(m_state));
  }
  if (f.camera && m_state.camera)
    *m_state.camera = *f.camera;
  SyncRenderersToDocument(m_state);
}

} // namespace ui
