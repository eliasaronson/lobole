// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RemoteHelpers.h"
#include "remote/RpcParams.h"
#include <nlohmann/json.hpp>

#include <span>
#include <string>

namespace ui {
struct AppState;
}

// Assembly cuts (docs/assemblies/README.md#assembly-cuts): a cut the assembly
// makes through the parts it places, leaving each part as designed.
namespace remote {

// Handles the assembly-cut RPCs. Returns true and fills `out` if `method` is
// one of them; false if it belongs elsewhere. Throws std::runtime_error on
// a refusal, before anything changes.
bool HandleAssemblyCutRpc(ui::AppState& state, const std::string& method,
                          const RpcParams& params, nlohmann::json& out);

// One row per RPC this module dispatches (for the describe endpoint).
std::span<const MethodDoc> AssemblyCutMethodDocs();

} // namespace remote
