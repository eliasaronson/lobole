// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// What callers get refused (docs/scripting/rpc.md#what-gets-refused): one log
// line per refused call, and a small tally on disk that outlives the logs, for
// tools/refusals.py to rank.
//
// Both hold a method's name and a KIND, nothing else: never a parameter, a
// path, a name out of the document or the refusal's own sentence, which quotes
// them.

#include <nlohmann/json_fwd.hpp>

#include <cstddef>
#include <filesystem>
#include <string>
#include <string_view>

namespace remote::refusals {

// Stands for a method the app does not have (the name is the caller's own
// text) and for a line that never became a request.
inline constexpr std::string_view kUnknownMethod = "(unknown)";
inline constexpr std::string_view kNoMethod = "(unparsed)";

// The refusal's kind: its diagnostic's `code`, else the one of a fixed list
// its sentence reads as, else "refused". Never a word of the sentence.
std::string KindOf(const nlohmann::json& diagnostic, std::string_view message);

// The tally's file, folded once it passes `foldAt` bytes and then at most half
// that: "day<TAB>method<TAB>kind<TAB>count" lines, a pair on several lines
// being their sum.
inline constexpr size_t kFoldAt = 256 * 1024;
std::filesystem::path TallyFile(const std::filesystem::path& stateDir);

// Count refusals in TallyFile(stateDir) from now on. Only main() asks for
// it, and not for a test run (LOBOLE_NO_REFUSAL_TALLY=1, --gui-tests): tests
// refuse on purpose.
void KeepTally(const std::filesystem::path& stateDir, size_t foldAt = kFoldAt);

// A call of `method` was refused: the log line, and the count when one is
// kept. `method` is a name out of the method tables, or one of the two above.
// Any thread. Never throws and never waits: a count that finds the file held
// by another instance, or unwritable, stays in memory for the next one.
void Note(std::string_view method, const nlohmann::json& diagnostic,
          std::string_view message) noexcept;

// Write what is still in memory (RemoteServer::Stop).
void Flush() noexcept;

} // namespace remote::refusals
