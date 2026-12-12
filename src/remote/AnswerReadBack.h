// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <nlohmann/json.hpp>

#include <cstdint>
#include <string>
#include <vector>

class Feature;
namespace ui {
struct AppState;
}
namespace fem {
struct Layup;
}
namespace meshfit {
struct Result;
}
namespace partmeasure {
struct RadiusReading;
}
namespace scancompare {
struct Outcome;
}

// The answers whose struct is filled from something built outside it -- a
// JSON builder in ui/ or core/, or a table -- and which throw
// std::logic_error when that source writes what the struct has no member
// for. Drift from our own code is a programming error and fails loudly
// rather than going missing from the wire
// (docs/scripting/rpc.md#an-answer-is-a-struct), so every path that can
// throw is driven by a test: tests/test_answer_readback.cpp runs each of
// these over every branch of its source, iterating the source's own table
// where there is one. Each is what its handler answers, as JSON, and each
// reads with remote::ReadBackStrict (RpcResult.h).
namespace remote::readback {

// check_seat: ui::CheckSeat's report into SeatCheck, strictly -- a key the
// struct lacks, or a required one missing, throws (RemoteAssembly.cpp).
nlohmann::json SeatCheck(const nlohmann::json& checkSeat);
// fit_bearing's other_ring (ui::BearingFit::otherRing) into
// BearingOtherRing, the same way.
nlohmann::json BearingOtherRing(const nlohmann::json& otherRing);

// get_settings: settings::ToJson over the settings table, with the path and
// the GPU list, into GetSettingsAnswer; a row with no member throws
// (RemoteDispatch.cpp).
nlohmann::json Settings(const ui::AppState& state);
// get_state's feature `recognition` (interchange::RecognitionJson, counts
// only) and its `revision` (remote::PartRevision), the same way.
nlohmann::json StateRecognition(const nlohmann::json& recognition);
nlohmann::json StateRevision(const nlohmann::json& revision);

// get_tube_rules' `stocked` and get_sheet_metal_rules' `stock`: every
// material of tube::Materials() / sheet::GaugeTable(), one member each; a
// material with no member throws (RemoteTube.cpp, RemoteSheetMetal.cpp).
nlohmann::json TubeStock();
nlohmann::json SheetStock();

// query_catalog's and preview_catalog's records: catalog::Normalize's
// record into CatalogRecord (RemoteCatalog.cpp).
nlohmann::json CatalogRecord(const nlohmann::json& record);

// export_print_job: ui::BuildPrintJob's summary, with the path, into
// PrintJobExport (RemotePrint.cpp).
nlohmann::json PrintJobSummary(const nlohmann::json& summary,
                               const std::string& path);

// add_feature's and import_step's `recognition`: interchange::RecognitionJson
// with its lists, into ImportRecognitionRow (RemoteModeling.cpp).
nlohmann::json ImportRecognition(const nlohmann::json& recognition);

// add_feature's, modify_feature's and get_state's `report`: the feature's
// ReportJson into its type's struct (remote::FeatureReportOf,
// FeatureReports.h), null for a feature that reports nothing.
nlohmann::json FeatureReport(const Feature& feature);

// align_import's `fit`: importalign::Result::report into the struct of
// its mode ("floor" .. "best_fit"), AlignFitFloor .. AlignFitBestFit
// (RemoteModeling.cpp).
nlohmann::json AlignFit(const std::string& mode, const nlohmann::json& report);

// fit_primitive: meshfit::ResultJson (which a fitted datum keeps too) with
// the feature fitted, into FitPrimitiveRow (RemoteMeasure.cpp).
nlohmann::json FitPrimitive(const meshfit::Result& result, uint64_t featureId);

// get_state's `fitted`: a fitted datum's FitReport (meshfit::ResultJson)
// into FitResultRow, the same way (RemoteDispatch.cpp).
nlohmann::json DatumFit(const nlohmann::json& fit);

// get_state's feature row as DocumentIO::FeatureToJson writes it, held to
// its type's spec (kFeatureTypes' contract, or a stored primitive's
// dialect) beside the keys StateFeature lists: a key or a value it does not
// take, or a type no row names, throws (RemoteDispatch.cpp). Answers the row
// as given.
nlohmann::json StateFeatureParams(const nlohmann::json& written);

// min_radius: partmeasure::MinRadius's detail and radius into MinRadiusRow
// (RemoteMeasure.cpp).
nlohmann::json MinRadius(const partmeasure::RadiusReading& reading);

// compare_scan: scancompare::ReplyJson and the receipt into ScanComparison
// (RemoteScanCompare.cpp).
nlohmann::json ScanComparison(const scancompare::Outcome& outcome);

// list_simulations' and set_shell's `layup`: DocumentIO::LayupToJson into
// SimLayup (RemoteSimulation.cpp).
nlohmann::json Layup(const fem::Layup& layup);

// check_study's `problems[].fix.params`: FemCheck's fix parameters into
// StudyFixParams (RemoteSimulation.cpp).
nlohmann::json StudyFixParams(const nlohmann::json& params);

// check_attachment's mates and holds counted by kind into one member per
// kind (a kind with none throws) go through remote::AttachmentJson
// (RemoteAssembly.h), which the same test runs over every mate type and
// every hold kind.

// A requirement's evidence detail as its measure kind's struct
// (RemoteRequirements.cpp's kDetailKinds), strictly: null for a kind that
// writes none, and std::logic_error for a key the kind's struct lacks, a
// detail on a kind that writes none, or a kind with no row.
nlohmann::json RequirementDetail(const std::string& kind,
                                 const nlohmann::json& detail);
// The empty value of each struct `kind`'s detail may be (none for a kind
// that writes no detail), encoded: what the test drives the reader with.
std::vector<nlohmann::json> RequirementDetailShapes(const std::string& kind);

} // namespace remote::readback
