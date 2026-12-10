// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// Feature templates over the RPC (docs/modeling/templates.md#rpcs): the
// project's library -- save, list, delete, export, import -- and the verbs
// on an instance in the active part -- update and unlink. Placing one is
// add_feature {type: "Template"} (RemoteModeling.cpp, AddTemplateFeature).

#include "remote/RemoteHelpers.h"
#include "remote/RpcParams.h"
#include "remote/results/ModelingResults.h"
#include <nlohmann/json.hpp>

#include <optional>
#include <span>
#include <string>

namespace ui {
struct AppState;
}
class Document;

namespace remote {

std::optional<nlohmann::json> HandleTemplateRpc(ui::AppState& state,
                                                const std::string& method,
                                                const RpcParams& params);

// add_feature's Template branch: the request names a template of the
// library and gives every value; refused naming what is accepted, and an
// instance that does not build is taken back out and its error refused.
// The answer: the instance's index and id and the features it expanded
// into, with the regen and digest against the document before it.
FeatureAdded AddTemplateFeature(ui::AppState& state, Document& doc,
                                const nlohmann::json& feature);

std::span<const MethodDoc> TemplateMethodDocs();

} // namespace remote
