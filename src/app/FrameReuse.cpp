// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "app/FrameReuse.h"

#include <imgui.h>

namespace app {

void HashDrawData(const ImDrawData& drawData, render::FrameKey& key) {
  key.Pod(drawData.Valid);
  key.Pod(drawData.DisplayPos);
  key.Pod(drawData.DisplaySize);
  key.Pod(drawData.FramebufferScale);
  key.Pod(drawData.CmdListsCount);
  for (int n = 0; n < drawData.CmdListsCount; n++) {
    const ImDrawList* list = drawData.CmdLists[n];
    key.Pod(list->VtxBuffer.Size);
    if (list->VtxBuffer.Size > 0)
      key.Bytes(list->VtxBuffer.Data,
                static_cast<size_t>(list->VtxBuffer.Size) * sizeof(ImDrawVert));
    key.Pod(list->IdxBuffer.Size);
    if (list->IdxBuffer.Size > 0)
      key.Bytes(list->IdxBuffer.Data,
                static_cast<size_t>(list->IdxBuffer.Size) * sizeof(ImDrawIdx));
    key.Pod(list->CmdBuffer.Size);
    for (const ImDrawCmd& cmd : list->CmdBuffer) {
      key.Pod(cmd.ClipRect);
      key.Pod(cmd.GetTexID());
      key.Pod(cmd.VtxOffset);
      key.Pod(cmd.IdxOffset);
      key.Pod(cmd.ElemCount);
      // A callback draws what this cannot see (none is registered today):
      // such a frame always draws.
      if (cmd.UserCallback != nullptr)
        key.Unique();
    }
  }
}

} // namespace app
