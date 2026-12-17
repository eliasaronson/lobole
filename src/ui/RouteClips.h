// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/RouteSites.h"
#include "ui/RouteActions.h"

#include <cstdint>
#include <functional>
#include <string>

namespace ui {

// FindRouteClipSites off the frame, as a `route_clip_sites` job
// (docs/ui/long-operations.md): what is refused is refused here and starts
// none; `done` is called on the main thread when it ends. `owner` is the
// connection it dies with (0: none). The job's id, 0 with `why` when refused.
struct ClipSitesOutcome {
  uint64_t job = 0;
  route::Sites sites;
  route::ClipShape clip;
  std::string error;
  bool cancelled = false;
};
using ClipSitesDone = std::function<void(AppState&, const ClipSitesOutcome&)>;
uint64_t StartClipSiteSearch(AppState& state, const ClipSiteAsk& ask,
                             ClipSitesDone done, std::string* why,
                             uint64_t owner = 0);

} // namespace ui
