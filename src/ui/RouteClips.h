// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/RouteSites.h"
#include "ui/RouteActions.h"

#include <cstdint>
#include <functional>
#include <memory>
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

// clip_route off the frame, as a `clip_route` job: its sites are worked out
// there (`done` is called on the main thread when it ends), and PlaceClips
// then places them on the main thread -- or, `dry_run`, says where they
// would go -- refused, changing nothing, when the assembly in front or any
// document was edited since the plan was asked for. ClipRoute is both in
// place.
struct ClipPlan;
struct ClipPlanOutcome {
  uint64_t job = 0;
  std::shared_ptr<const ClipPlan> plan;
  std::string error;
  bool cancelled = false;
};
using ClipPlanDone = std::function<void(AppState&, const ClipPlanOutcome&)>;
uint64_t StartClipPlan(AppState& state, const ClipRouteAsk& ask,
                       ClipPlanDone done, std::string* why, uint64_t owner = 0);
bool PlaceClips(AppState& state, const ClipPlan& plan,
                std::vector<ClipPlaced>& out, std::string* why);
// Whether `plan` only says where the clips would go (`dry_run`).
[[nodiscard]] bool ClipPlanIsDry(const ClipPlan& plan);
// `plan` as read at `stamp` (RouteWorldStamp): after a route edit's trial
// (StartRouteEdit), which moves it, the documents it may land on.
void RestampClipPlan(const ClipPlan& plan, uint64_t stamp);

} // namespace ui
