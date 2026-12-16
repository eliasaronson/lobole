// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RemoteHelpers.h"
#include "remote/RpcParams.h"
#include <nlohmann/json.hpp>

#include <optional>
#include <string>

class Document;
namespace ui {
struct AppState;
}

// FEM study RPC handlers, carved out of RemoteServer's HandleSemantic if-chain
// (the RemoteConfigurations precedent). Returns the result json if `method` is
// one of the simulation RPCs (add_study..run_study, enter/exit_simulation,
// set_result_display), std::nullopt otherwise. Throws std::runtime_error on
// error. `doc` is the active part document (caller guarantees non-null).
namespace remote {

// `doc` is the active PART, or null on any other tab: an assembly tab's
// studies live on state.assembly (S1), and the handler refuses a drawing or
// a job tab itself, naming where studies live.
std::optional<nlohmann::json> HandleSimulationRpc(ui::AppState& state,
                                                  Document* doc,
                                                  const std::string& method,
                                                  const RpcParams& params);

// One row per RPC this module dispatches (for the describe endpoint).
std::span<const MethodDoc> SimulationMethodDocs();

// How many times a simulation's shells were resolved on its part
// (fem::ResolveShells) for its listed row in this process: a row asked
// again of an unchanged part and geometry is answered from the last. For
// the cost test.
size_t SimShellResolves();

// The simulation tab a call acts on (docs/scripting/rpc.md#simulations): the
// `simulation` it names, else the one in front, else the one of the part in
// front; refused naming them when several are. 0 when there is none.
uint64_t SimulationSlotFor(ui::AppState& state, const RpcParams& params);

} // namespace remote
