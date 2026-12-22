// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RemoteHelpers.h"
#include "remote/RemoteParking.h"
#include "remote/RpcParams.h"
#include <nlohmann/json.hpp>

#include <memory>
#include <optional>
#include <span>
#include <string>

namespace ui {
struct AppState;
}

// check_model (docs/inspect/README.md#checking-a-whole-model): the rows of
// the review checklist a computer can run, on one part or assembly, as one
// list, worst first. It runs the checks the other calls run, or the code
// under them, and adds only which finding matters most.
namespace remote {

// The result json when `method` is check_model, std::nullopt otherwise. In
// one go on the calling thread: a batch's, a test's.
std::optional<nlohmann::json> HandleCheckModelRpc(ui::AppState& state,
                                                  const std::string& method,
                                                  const RpcParams& params);

std::span<const MethodDoc> CheckModelMethodDocs();

// The same off the frame: a cancellable `check_model` job reads the
// documents a slice a frame and runs the geometry on its worker, over deep
// copies; the request is answered when it lands. nullptr: dispatch it now (a
// request the handler refuses in its own words).
std::unique_ptr<Parking> ParkCheckModelRequest(ui::AppState& state,
                                               const std::string& method,
                                               const RpcParams& params);

} // namespace remote
