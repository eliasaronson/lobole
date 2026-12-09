// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/InspectionContracts.h"

#include <nlohmann/json.hpp>

#include <optional>
#include <string>

// The server's own check of what it answers
// (docs/scripting/rpc.md#the-server-checks-its-answers). Every answer that
// leaves -- a call's, a batch's call's, a parked call's, a UI action's -- is
// held to its MethodDoc row's typed `returns` column before it is sent, so a
// row that has drifted from its handler is found on whatever path a test,
// a generator or the SDK happens to take, not only on one a strict client
// checks.
//
//   LOBOLE_STRICT_RETURNS=1   an answer that breaks its row is refused with a
//                             `returns_contract` error naming the path
//   LOBOLE_RETURNS_LOG=<dir>  per method: answers seen, the shape they had
//                             (every key path and its JSON types), and what
//                             drifted -- written to <dir>/returns-<pid>.json
//                             for tools/rpc-returns-coverage.py
//
// Both are read once. With neither set, Active() is one load of a static
// and nothing else runs.
namespace remote::returns {

bool Strict();
bool Logging();
inline bool Active() { return Strict() || Logging(); }

// The refusal for `answer` when it breaks `method`'s typed returns column
// and the check is strict; nullopt otherwise (an untyped row, an unknown
// method, a passing answer, or a drift only logged). `inBatch`: a batch's
// call, whose `regen` and `digest` the batch strips and answers once for
// all. Records the answer in the log when logging.
std::optional<remote::ContractError> Check(const std::string& method,
                                           const nlohmann::json& answer,
                                           bool inBatch = false);

// The schema `method`'s answers are held to, or nullptr for a row with no
// typed returns column. `describe {method}` publishes it as
// `returns_schema`, and rpc_contracts_smoke holds it equal to the Python
// reading (tools/rpc_contract.py result_schema).
const nlohmann::json* ReturnsSchemaOf(const std::string& method);

// Writes the log now, if logging (the app's exit; otherwise it is written
// as it changes, at most once a second for counts alone).
void FlushLog();

} // namespace remote::returns
