// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RemoteHelpers.h"
#include "remote/RpcParams.h"
#include <nlohmann/json.hpp>

#include <optional>
#include <span>
#include <string>
#include <vector>

struct Body;
class Document;
namespace ui {
struct AppState;
} // namespace ui

// Measurement and geometry query RPC handlers (measure, frame,
// mass_properties, list_elements, query_geometry, compare_geometry,
// check_geometry, the section cuts, snapshots, curve_points, tube_schedule,
// min_radius, read_round/read_thread/fit_primitive, and the scan comparison
// RemoteScanCompare.cpp answers). Returns the result json if `method` is one
// of them, std::nullopt otherwise. `doc` may be null on an assembly tab:
// list_elements/measure still work when given an explicit `part` param.
namespace remote {

std::optional<nlohmann::json> HandleMeasureRpc(ui::AppState& state,
                                               Document* doc,
                                               const std::string& method,
                                               const RpcParams& params);

// One row per RPC this module dispatches (for the describe endpoint).
std::span<const MethodDoc> MeasureMethodDocs();

// The bodies' connected components by name, largest first: bodies whose
// meshes come within `touchTol` of each other join; a pair whose boxes are
// further apart than `window` is not asked. Pure, so a worker may ask it of
// copies.
std::vector<std::vector<std::string>>
BodyComponentNames(const std::vector<Body>& bodies, double touchTol,
                   double window);

} // namespace remote
