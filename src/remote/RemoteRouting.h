// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RemoteHelpers.h"
#include "remote/RemoteParking.h"
#include "remote/RpcParams.h"
#include <nlohmann/json.hpp>

#include <atomic>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>

class Document;
namespace ui {
struct AppState;
}

// Route RPCs (docs/assemblies/routing.md): routes on the active assembly and
// the route-type library. Returns the result json when `method` is one of
// them, std::nullopt otherwise.
namespace remote {

std::optional<nlohmann::json> HandleRoutingRpc(ui::AppState& state,
                                               const std::string& method,
                                               const RpcParams& params);

// route_report and route_clip_sites wait on a `route_report` and a
// `route_clip_sites` job instead of measuring on the frame
// (docs/architecture.md#requests-that-wait): read and checked here, answered
// for the assembly as it was then. Null when the call is refused (the
// handler then refuses it in its own words) or is neither.
std::unique_ptr<Parking> ParkRoutingRequest(ui::AppState& state,
                                            const std::string& method,
                                            const RpcParams& params);

std::span<const MethodDoc> RoutingMethodDocs();

// `errored_routes` [{id, name, error}] of the active assembly, or null when
// it has no routes: what every answer carrying `errored_mates` carries
// beside it (docs/assemblies/routing.md#errors).
nlohmann::json ErroredRoutesJson(const ui::AppState& state);
// `failing_routes` [{id, name, failing}]: the active assembly's routes whose
// solve fails a check (a clearance a moved body broke, a bend too tight),
// each with the names of those checks, one per row (route_report and
// list_routes answer the rows); empty when none does
// (docs/assemblies/routing.md#errors).
nlohmann::json FailingRoutesJson(const ui::AppState& state);

// route_report's answer for `params` ({route?, study?, centreline?,
// clearance_to?}), on the active assembly: what the `route` requirement
// kind reads.
nlohmann::json RouteReportJson(ui::AppState& state,
                               const nlohmann::json& params);
// The same, what it reads copied here and the rest -- the route solved and
// held over the samples, every check measured -- left to any thread: the
// requirement's worker.
std::function<nlohmann::json(const std::atomic<bool>* cancel,
                             std::atomic<double>* fraction)>
RouteReportTask(ui::AppState& state, const nlohmann::json& params);

// The refusal of an edit that changed a route's part, or "" when `doc` is
// not one or was not changed (`stampBefore` its save stamp before the call):
// a route part's content is its route's to write.
std::string RoutePartEditRefusal(const ui::AppState& state, const Document* doc,
                                 uint64_t stampBefore);

// Adds to `out.regen` the routes a part edit broke: a stop whose frame is
// gone from `part`, in every assembly, as `regen.assemblies[].failed` rows
// owned by the route (docs/assemblies/routing.md#errors).
void AttachBrokenRoutes(ui::AppState& state, const Document& part,
                        nlohmann::json& out);

} // namespace remote
