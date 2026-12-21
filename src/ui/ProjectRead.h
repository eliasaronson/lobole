// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// Reading a saved project's pieces: what the open (ui/ProjectActions.cpp)
// and an import from another project (ui/ProjectImport.cpp) both do, off the
// frame and touching no AppState. Private to those two.

#include "core/Expression.h"
#include "core/io/Serialization.h"
#include "ui/AppState.h"

#include <nlohmann/json_fwd.hpp>

#include <expected>
#include <filesystem>
#include <string>
#include <vector>

namespace ui {

// project.json, checked whole before any document loads: throws naming the
// key that is wrong.
void CheckProjectIndex(const nlohmann::json& index);

// A project index's variables, evaluated against its tables: the scope its
// parts were built in.
void EvaluateIndexScope(const nlohmann::json& index,
                        std::vector<Parameter>& params, SymbolTable& symbols);

// One document of a project, read into a slot: document `i` of the index, its
// `entry`. `rebuiltReason` is set when a part's saved geometry was not usable
// and it was built instead.
std::expected<PartSlot, std::string>
ReadSlot(const nlohmann::json& entry, size_t i,
         const std::filesystem::path& root, std::string* rebuiltReason,
         const DocumentIO::ProjectScope& scope);

// The project's requirements. Throws naming the file that does not read.
std::vector<req::Requirement>
ReadRequirements(const std::filesystem::path& dir);

// Did this load rebuild the part rather than adopt its baked bodies?
bool WasRebuilt(const Document& doc);

// What the first solve and the first frame of the documents read would work
// out on the frame, worked out here on the read's worker instead.
void WarmOpeningInputs(const Document& doc);
void WarmBodyBoxes(const Document& doc);
void WarmMateFrames(const std::vector<PartSlot>& slots);

// Whether two paths name one place.
bool SamePath(const std::string& a, const std::string& b);

} // namespace ui
