// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RemoteHelpers.h"
#include "remote/RpcParams.h"
#include <nlohmann/json.hpp>

#include <optional>
#include <span>
#include <string>

class Document;
namespace ui {
struct AppState;
struct PrintedDiameter;
struct PrintedThread;
} // namespace ui

// Printing and fits RPC handlers: the print profiles and process
// (list/save/delete_print_profile, set/get_print_process), check_print,
// print_allowance, check_fit, the tolerances (set/list/clear_tolerance),
// stack_up and check_fits. Returns the result json if `method` is one of
// them, std::nullopt otherwise. The slicer settings and print jobs are
// RemotePrint.cpp's.
namespace remote {

std::optional<nlohmann::json> HandlePrintFitRpc(ui::AppState& state,
                                                Document* doc,
                                                const std::string& method,
                                                const RpcParams& params);

// One row per RPC this module dispatches (for the describe endpoint).
std::span<const MethodDoc> PrintFitMethodDocs();

// A printed diameter / a Thread on a printed part, on the wire
// (docs/tolerances/README.md#printed-parts). The Thread form is also what
// add_feature and modify_feature attach when they build a Thread on a
// printed part.
nlohmann::json PrintedDiameterJson(const ui::PrintedDiameter& d,
                                   const std::string& cls);
nlohmann::json PrintedThreadJson(const ui::PrintedThread& t);

} // namespace remote
