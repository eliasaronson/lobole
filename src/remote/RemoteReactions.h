// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RemoteHelpers.h"
#include "remote/RpcParams.h"
#include <nlohmann/json.hpp>

#include <optional>
#include <span>
#include <string>

namespace ui {
struct AppState;
}

// Mate reactions (docs/assemblies/README.md#mate-reactions): the statics of
// the active assembly where it stands or at a motion study's samples.
// Returns the result json when `method` is one of them, std::nullopt
// otherwise.
namespace remote {

std::optional<nlohmann::json> HandleReactionsRpc(ui::AppState& state,
                                                 const std::string& method,
                                                 const RpcParams& params);

std::span<const MethodDoc> ReactionsMethodDocs();

} // namespace remote
