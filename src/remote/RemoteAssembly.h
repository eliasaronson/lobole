// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RemoteHelpers.h"
#include "remote/RemoteParking.h"
#include "remote/RpcParams.h"
#include <nlohmann/json.hpp>

#include <memory>
#include <optional>
#include <string>

namespace ui {
struct AppState;
}
namespace attach {
struct Report;
}

// Assembly RPC handlers (add_occurrence..) carved out of RemoteServer's
// HandleSemantic if-chain. Returns the result json if `method` is one of them,
// std::nullopt otherwise. Act on the active assembly tab / project.
namespace remote {

std::optional<nlohmann::json> HandleAssemblyRpc(ui::AppState& state,
                                                const std::string& method,
                                                const RpcParams& params);

// check_attachment waits on an `attachment` background job instead of
// measuring on the frame (docs/ui/long-operations.md#the-attachment-check):
// read and prepared here, answered when the job lands. nullptr: dispatch it
// now (not an assembly tab, or a request the handler refuses in its own
// words).
std::unique_ptr<Parking> ParkAssemblyRequest(ui::AppState& state,
                                             const std::string& method,
                                             const RpcParams& params);

// check_attachment's answer (its row's `returns`), for a caller that ran
// the check itself: the `attached` requirement on its worker.
nlohmann::json AttachmentJson(const attach::Report& report);

// One row per RPC this module dispatches (for the describe endpoint).
std::span<const MethodDoc> AssemblyMethodDocs();

} // namespace remote
