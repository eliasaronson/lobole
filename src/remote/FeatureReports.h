// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/results/DispatchResults.h"

#include <optional>
#include <span>
#include <string_view>
#include <variant>

class Feature;

// A feature's report -- what it built, as its ReportJson writes it -- read
// back strictly as its type's struct (results/DispatchResults.h,
// docs/scripting/rpc.md#an-answer-is-a-struct). add_feature answers any of
// them, modify_feature a snap hook's, get_state a worm's, wheel's, cam
// profile's or snap hook's.
namespace remote {

using FeatureReport =
    std::variant<WormReport, WormWheelReport, CamProfileReport, CradleReport,
                 BooleanMeshReport, ConvexHullReport, SnapHookReport,
                 SweptVolumeReport>;

// The feature types that report, each read as its alternative of
// FeatureReport: the table FeatureReportOf reads, and its test iterates.
std::span<const std::string_view> ReportingFeatureTypes();

// `f`'s report, or nullopt when its type reports nothing or it has not
// built. A key its ReportJson writes that the struct lacks throws
// std::logic_error (tests/test_answer_readback.cpp drives every type).
std::optional<FeatureReport> FeatureReportOf(const Feature& f);

} // namespace remote
