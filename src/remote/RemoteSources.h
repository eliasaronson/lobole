// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RemoteHelpers.h"
#include "remote/RpcParams.h"
#include <nlohmann/json.hpp>

#include <span>
#include <string>

class Document;
namespace ui {
struct AppState;
}

// Part sources (docs/assemblies/README.md#part-sources): where each part
// comes from, set on the part and checked over an assembly's BOM.
namespace remote {

// Handles the part-source RPCs. Returns true and fills `out` if `method` is
// one of them; false if it belongs elsewhere. Throws std::runtime_error on
// error. `doc` is the active part document, or null.
bool HandleSourcesRpc(ui::AppState& state, Document* doc,
                      const std::string& method, const RpcParams& params,
                      nlohmann::json& out);

// One row per RPC this module dispatches (for the describe endpoint).
std::span<const MethodDoc> SourcesMethodDocs();

} // namespace remote
