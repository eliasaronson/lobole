// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RemoteHelpers.h"
#include "remote/RpcParams.h"
#include "remote/results/SpringResults.h"
#include <nlohmann/json.hpp>

#include <optional>
#include <span>
#include <string>
#include <vector>

class AssemblyDocument;

namespace motion {
struct Result;
}

namespace ui {
struct AppState;
}

// Springs and dampers between occurrences (docs/assemblies/README.md#springs):
// adding, changing, removing and listing them, and what each does over a
// motion study's stored run. Returns the result json when `method` is one
// of them, std::nullopt otherwise.
namespace remote {

std::optional<nlohmann::json> HandleSpringsRpc(ui::AppState& state,
                                               const std::string& method,
                                               const RpcParams& params);

std::span<const MethodDoc> SpringsMethodDocs();

// Each spring of `asmDoc` over `run` (from the ends its last solve
// resolved); `rows` adds every sample. Empty when it has none.
std::vector<MotionSpring> SpringsOverRun(const AssemblyDocument& asmDoc,
                                         const motion::Result& run, bool rows,
                                         std::optional<double> driverSpeed);

} // namespace remote
