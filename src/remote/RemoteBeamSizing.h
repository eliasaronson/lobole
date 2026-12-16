// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// size_members and size_members_result
// (docs/simulation/README.md#sizing-the-members): the request read into a
// fem::beam::SizingProblem, the search run as a background job, and the
// sizes it found set on the Pipes as one undo step. The rows are in
// RemoteSimulation.cpp's table.

#include "remote/RemoteParking.h"
#include "remote/RpcParams.h"

#include <nlohmann/json.hpp>

#include <memory>
#include <optional>
#include <string>

namespace ui {
struct AppState;
}

namespace remote {

// Null for a method that is not one of the two.
std::optional<nlohmann::json> HandleBeamSizingRpc(ui::AppState& state,
                                                  const std::string& method,
                                                  const RpcParams& params);

// A synchronous size_members: its job, waited on off the frame. Null for
// anything else, and for one the handler refuses in its own words.
std::unique_ptr<Parking> ParkBeamSizingRequest(ui::AppState& state,
                                               const std::string& method,
                                               const nlohmann::json& request);

// Milliseconds each round of a search is held, for a test that cancels one
// (LOBOLE_TEST_SIZING_MS in a smoke's instance).
void SetTestSizingHold(int ms);

} // namespace remote
