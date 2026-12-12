// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/results/RequirementRowResults.h"
#include <nlohmann/json.hpp>

#include <optional>
#include <string>

// A requirement's detail as its measure kind's struct
// (docs/scripting/rpc.md#a-requirements-detail; RemoteRequirementDetail.cpp).
namespace remote {

using RequirementDetail = decltype(RequirementRow::detail)::value_type;

// `detail` as `kind`'s struct, strictly; nullopt when it is empty.
// std::logic_error for a key the kind's struct lacks, a detail on a kind
// that writes none, or a kind with no row.
std::optional<RequirementDetail>
RequirementDetailOf(const std::string& kind, const nlohmann::json& detail);

} // namespace remote

// Instantiated once, in RemoteRequirementDetail.cpp: the detail's encoder and
// text reach into most measuring methods' answers.
namespace remote::result {
extern template nlohmann::json
Encode<RequirementDetail>(const RequirementDetail&);
extern template std::string TypeText<RequirementDetail>();
} // namespace remote::result
