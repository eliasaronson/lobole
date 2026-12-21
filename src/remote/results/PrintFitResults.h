// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"
#include "remote/results/CommonResults.h"

// What the printing and fit RPCs answer (src/remote/RemotePrintFit.cpp,
// docs/tolerances/README.md). Result structs and their field lists only:
// tools/rpc_results_scan.py reads this file.
namespace remote {

// --- print profiles and the built-in tables --------------------------------

// One row of a profile's allowance table (DocumentIO::PrintRowToJson): "and
// up" is no `to_mm`.
struct PrintRow {
  double allowance_mm;
  double from_mm;
  std::string kind;
  std::optional<std::string> source;
  std::optional<double> to_mm;
};
LOBOLE_RESULT(PrintRow, allowance_mm, from_mm, kind, source, to_mm)

// One of your print profiles, as list_print_profiles lists it and
// save_print_profile answers it.
struct PrintProfileRow {
  std::optional<std::string> conditions;
  std::string material;
  std::string name;
  std::string process;
  std::vector<PrintRow> rows;
  double stl_deflection_mm;
  bool stl_deflection_stated;
  std::optional<double> layer_height_mm;
  std::optional<double> z_gap_mm;
  std::optional<std::array<double, 3>> bed_mm;
  std::optional<std::vector<std::array<double, 4>>> bed_exclude_mm;
  std::optional<double> line_width_mm;
  std::optional<double> slender_ratio;
  std::optional<std::string> slender_ratio_source;
  std::optional<double> snap_strain_in_layer_pct;
  std::optional<double> snap_strain_across_layers_pct;
  std::optional<std::string> snap_strain_source;
};
LOBOLE_RESULT(PrintProfileRow, conditions, material, name, process, rows,
              stl_deflection_mm, stl_deflection_stated, layer_height_mm,
              z_gap_mm, bed_mm, bed_exclude_mm, line_width_mm, slender_ratio,
              slender_ratio_source, snap_strain_in_layer_pct,
              snap_strain_across_layers_pct, snap_strain_source)

// A built-in table's row: "and up" is a null `to_mm`, and `source` always
// written.
struct PrintTableRow {
  std::string kind;
  double from_mm;
  double allowance_mm;
  std::string source;
  remote::Nullable<double> to_mm;
};
LOBOLE_RESULT(PrintTableRow, kind, from_mm, allowance_mm, source, to_mm)

// A built-in allowance table: list_print_profiles' `defaults`,
// get_print_process' `tables`.
struct PrintTable {
  std::string conditions;
  std::string material;
  double min_reliable_thread_mm;
  std::string process;
  double repeatability_mm;
  std::string repeatability_source;
  std::vector<PrintTableRow> rows;
};
LOBOLE_RESULT(PrintTable, conditions, material, min_reliable_thread_mm, process,
              repeatability_mm, repeatability_source, rows)

struct PrintProfiles {
  std::vector<PrintTable> defaults;
  std::string dir;
  std::vector<PrintProfileRow> profiles;
};
LOBOLE_RESULT(PrintProfiles, defaults, dir, profiles)

// --- a part's print process --------------------------------------------------

// The pair, and with a profile its name, how it stands against your store
// and the embedded copy's rows and settings.
struct PrintProcessRow {
  std::string material;
  std::string process;
  double stl_deflection_mm;
  std::optional<std::string> match;
  std::optional<std::string> profile;
  std::optional<std::string> conditions;
  std::optional<std::vector<PrintRow>> rows;
  std::optional<double> layer_height_mm;
  std::optional<double> z_gap_mm;
  std::optional<std::array<double, 3>> bed_mm;
  std::optional<std::vector<std::array<double, 4>>> bed_exclude_mm;
  std::optional<double> line_width_mm;
  std::optional<double> slender_ratio;
  std::optional<std::string> slender_ratio_source;
  std::optional<double> snap_strain_in_layer_pct;
  std::optional<double> snap_strain_across_layers_pct;
  std::optional<std::string> snap_strain_source;
};
LOBOLE_RESULT(PrintProcessRow, material, process, stl_deflection_mm, match,
              profile, conditions, rows, layer_height_mm, z_gap_mm, bed_mm,
              bed_exclude_mm, line_width_mm, slender_ratio,
              slender_ratio_source, snap_strain_in_layer_pct,
              snap_strain_across_layers_pct, snap_strain_source)

// A Thread on a printed part, with what to model for it
// (remote::PrintedThreadJson).
struct PrintedThreadRow {
  double allowance_mm;
  std::string confirm;
  std::string designation;
  std::optional<std::string> failed;
  uint64_t feature_id;
  bool known;
  std::optional<double> model_face;
  std::optional<double> model_major;
  bool modeled;
  double modelled_major;
  std::string name;
  std::vector<std::string> notes;
  double pitch;
  double prints_major;
  std::string sentence;
  std::string side;
  std::optional<double> want_major;
};
LOBOLE_RESULT(PrintedThreadRow, allowance_mm, confirm, designation, failed,
              feature_id, known, model_face, model_major, modeled,
              modelled_major, name, notes, pitch, prints_major, sentence, side,
              want_major)

struct SetPrintProcessAnswer {
  remote::Nullable<PrintProcessRow> print;
  std::vector<PrintedThreadRow> threads;
};
LOBOLE_RESULT(SetPrintProcessAnswer, print, threads)

struct GetPrintProcessAnswer {
  std::string confirm;
  remote::Nullable<PrintProcessRow> print;
  std::vector<PrintTable> tables;
  std::optional<std::vector<PrintedThreadRow>> threads;
};
LOBOLE_RESULT(GetPrintProcessAnswer, confirm, print, tables, threads)

struct PrintAllowanceAnswer {
  double allowance_mm;
  double basic_mm;
  std::string confirm;
  std::optional<std::string> designation;
  std::string kind;
  std::string material;
  double model_mm;
  std::optional<double> pitch;
  std::string process;
  std::string source;
  double stl_chord_loss_mm;
  double stl_deflection_mm;
  std::string stl_note;
  std::optional<std::string> profile;
  std::optional<std::string> note;
  std::optional<std::string> from;
  std::optional<double> interference_side_mm;
};
LOBOLE_RESULT(PrintAllowanceAnswer, allowance_mm, basic_mm, confirm,
              designation, kind, material, model_mm, pitch, process, source,
              stl_chord_loss_mm, stl_deflection_mm, stl_note, profile, note,
              from, interference_side_mm)

// --- check_print -------------------------------------------------------------

// A named face of a body.
struct PrintElementRef {
  uint64_t feature_id;
  std::string name;
};
LOBOLE_RESULT(PrintElementRef, feature_id, name)

// Where a finding is: the body (its index in the part and its name), the
// face and the point.
struct PrintWhere {
  int body;
  std::string name;
  int face;
  std::array<double, 3> point_mm;
  std::optional<PrintElementRef> element;
};
LOBOLE_RESULT(PrintWhere, body, name, face, point_mm, element)

struct PrintBodyRow {
  int body;
  double lowest_mm;
  std::string name;
  int solids;
  bool watertight;
};
LOBOLE_RESULT(PrintBodyRow, body, lowest_mm, name, solids, watertight)

struct PrintBed {
  double contact_area_mm2;
  double lowest_mm;
  std::vector<std::string> on_bed;
  std::string status;
  double tol_mm;
};
LOBOLE_RESULT(PrintBed, contact_area_mm2, lowest_mm, on_bed, status, tol_mm)

// A body off the bed or in a keep-out zone: `zone`, `zone_mm` and
// `overlap_mm2` when in a zone, `off_bed` when off it.
struct BedIntrusionRow {
  std::string body;
  std::array<double, 4> footprint_mm;
  std::optional<bool> off_bed;
  std::optional<double> overlap_mm2;
  std::optional<int> zone;
  std::optional<std::array<double, 4>> zone_mm;
};
LOBOLE_RESULT(BedIntrusionRow, body, footprint_mm, off_bed, overlap_mm2, zone,
              zone_mm)

struct PrintBedFit {
  std::string note;
  std::string status;
  std::optional<std::array<double, 3>> bed_mm;
  std::optional<std::vector<std::array<double, 4>>> exclude_mm;
  std::optional<std::array<double, 3>> extent_mm;
  std::optional<std::vector<BedIntrusionRow>> intrusions;
  std::optional<std::string> profile;
  std::optional<std::array<double, 3>> shortfall_mm;
};
LOBOLE_RESULT(PrintBedFit, note, status, bed_mm, exclude_mm, extent_mm,
              intrusions, profile, shortfall_mm)

struct BridgeFace : PrintWhere {
  double span_mm;
  double area_mm2;
  double height_mm;
};
LOBOLE_RESULT_EXTENDS(BridgeFace, PrintWhere, span_mm, area_mm2, height_mm)

struct PrintBridges {
  double area_mm2;
  std::vector<BridgeFace> faces;
  std::string limit_from;
  double limit_mm;
  std::string note;
  std::string status;
  double worst_span_mm;
  std::optional<std::string> source;
};
LOBOLE_RESULT(PrintBridges, area_mm2, faces, limit_from, limit_mm, note, status,
              worst_span_mm, source)

struct PrintChords {
  std::string deflection_from;
  double deflection_mm;
  double limit_mm;
  std::string note;
  std::string status;
};
LOBOLE_RESULT(PrintChords, deflection_from, deflection_mm, limit_mm, note,
              status)

// Two bodies' solids, how far apart.
struct ClearancePair {
  std::string a;
  std::string b;
  int solid_a;
  int solid_b;
  double distance_mm;
  bool overlap;
};
LOBOLE_RESULT(ClearancePair, a, b, solid_a, solid_b, distance_mm, overlap)

struct PrintClearance {
  std::string note;
  std::vector<ClearancePair> pairs;
  int pruned;
  std::string required_from;
  double required_mm;
  std::string status;
  double tolerance_mm;
  std::optional<double> min_mm;
};
LOBOLE_RESULT(PrintClearance, note, pairs, pruned, required_from, required_mm,
              status, tolerance_mm, min_mm)

struct OverhangFace : PrintWhere {
  double worst_deg;
  double area_mm2;
};
LOBOLE_RESULT_EXTENDS(OverhangFace, PrintWhere, worst_deg, area_mm2)

struct PrintOverhang {
  double allowance_mm2;
  double area_mm2;
  std::vector<OverhangFace> faces;
  double limit_deg;
  std::string limit_from;
  std::string note;
  std::string status;
  double worst_deg;
  std::optional<std::string> source;
  std::optional<PrintWhere> worst;
};
LOBOLE_RESULT(PrintOverhang, allowance_mm2, area_mm2, faces, limit_deg,
              limit_from, note, status, worst_deg, source, worst)

struct PrintShells {
  int expected;
  std::vector<std::vector<std::string>> joined;
  int pieces;
  std::vector<std::string> split;
  std::string status;
  bool watertight;
};
LOBOLE_RESULT(PrintShells, expected, joined, pieces, split, status, watertight)

// A piece (its bodies' names) not on the bed, and how high.
struct LiftedPiece {
  std::vector<std::string> piece;
  double height_mm;
  std::optional<PrintWhere> where;
};
LOBOLE_RESULT(LiftedPiece, piece, height_mm, where)

// A piece over another with too little air.
struct StackedPair {
  std::vector<std::string> above;
  std::vector<std::string> below;
  double area_mm2;
  double min_air_mm;
  PrintWhere where;
};
LOBOLE_RESULT(StackedPair, above, below, area_mm2, min_air_mm, where)

struct PrintStacking {
  std::vector<LiftedPiece> lifted;
  std::string limit_from;
  double limit_mm;
  std::string note;
  std::vector<StackedPair> pairs;
  int pieces;
  int samples;
  std::string status;
  double tolerance_mm;
  std::optional<std::string> source;
};
LOBOLE_RESULT(PrintStacking, lifted, limit_from, limit_mm, note, pairs, pieces,
              samples, status, tolerance_mm, source)

// A piece's worst section narrower than its footprint.
struct SlenderNeck {
  double at_mm;
  double width_mm;
  double above_mm;
  double ratio;
};
LOBOLE_RESULT(SlenderNeck, at_mm, width_mm, above_mm, ratio)

// A piece standing: a ratio is null when it stands on an edge.
struct SlenderPieceRow {
  std::vector<std::string> piece;
  double height_mm;
  double footprint_mm;
  double brim_mm;
  remote::Nullable<double> ratio;
  remote::Nullable<double> worst_ratio;
  bool over;
  bool brim_holds;
  PrintWhere where;
  std::optional<bool> on_edge;
  std::optional<SlenderNeck> neck;
};
LOBOLE_RESULT(SlenderPieceRow, piece, height_mm, footprint_mm, brim_mm, ratio,
              worst_ratio, over, brim_holds, where, on_edge, neck)

struct PrintSlender {
  double limit;
  std::string limit_from;
  std::string note;
  int over;
  std::vector<SlenderPieceRow> pieces;
  int sections;
  std::string status;
  std::optional<std::string> source;
};
LOBOLE_RESULT(PrintSlender, limit, limit_from, note, over, pieces, sections,
              status, source)

// A member declared to bend, by how it lies to the print direction.
struct FlexMemberRow {
  std::string member;
  std::string body;
  std::string flex_plane;
  double root_stress_mpa;
  double across_share;
  double across_layers_mpa;
  bool over;
  PrintWhere where;
  std::optional<double> limit_mpa;
};
LOBOLE_RESULT(FlexMemberRow, member, body, flex_plane, root_stress_mpa,
              across_share, across_layers_mpa, over, where, limit_mpa)

struct PrintFlex {
  std::vector<FlexMemberRow> members;
  std::string note;
  int over;
  std::string status;
};
LOBOLE_RESULT(PrintFlex, members, note, over, status)

struct CheckPrintAnswer {
  PrintBed bed;
  PrintBedFit bed_fit;
  std::vector<PrintBodyRow> bodies;
  PrintBridges bridges;
  PrintChords chords;
  PrintClearance clearance;
  std::array<double, 3> direction;
  bool ok;
  PrintOverhang overhang;
  remote::Nullable<std::string> process;
  Receipt receipt;
  PrintShells shells;
  PrintStacking stacking;
  PrintSlender slender;
  PrintFlex flex;
};
LOBOLE_RESULT(CheckPrintAnswer, bed, bed_fit, bodies, bridges, chords,
              clearance, direction, ok, overhang, process, receipt, shells,
              stacking, slender, flex)

// --- fits --------------------------------------------------------------------

// A printed side of a fit: what to model for it (remote::PrintedDiameterJson,
// docs/tolerances/README.md#printed-parts). `modelled`, `prints` and
// `compensated` when the side was measured.
struct PrintedDiameterRow {
  std::string process;
  std::string material;
  std::string kind;
  double basic;
  double allowance_mm;
  double model;
  std::string sentence;
  std::string source;
  std::string confirm;
  std::optional<double> modelled;
  std::optional<double> prints;
  std::optional<bool> compensated;
  std::optional<std::string> band_note;
};
LOBOLE_RESULT(PrintedDiameterRow, process, material, kind, basic, allowance_mm,
              model, sentence, source, confirm, modelled, prints, compensated,
              band_note)

// An ISO 286 class's band at the fit's size.
struct FitBand {
  std::string class_;
  double it;
  int it_grade;
  double lower;
  double max;
  double min;
  double upper;
};
LOBOLE_RESULT(FitBand, class_, it, it_grade, lower, max, min, upper)

struct FitPrintSides {
  std::optional<PrintedDiameterRow> hole;
  std::optional<PrintedDiameterRow> shaft;
};
LOBOLE_RESULT(FitPrintSides, hole, shaft)

struct FitMeasured {
  std::optional<double> hole;
  std::optional<double> shaft;
};
LOBOLE_RESULT(FitMeasured, hole, shaft)

struct CheckFitAnswer {
  FitBand hole;
  std::optional<FitPrintSides> print;
  std::optional<std::vector<std::string>> print_notes;
  double size;
  std::string size_from;
  std::optional<FitMeasured> measured;
  std::optional<std::string> intent;
  std::optional<bool> intent_ok;
  std::optional<std::string> kind;
  std::optional<double> max_clearance;
  std::optional<double> min_clearance;
  std::optional<std::string> note;
  std::optional<FitBand> shaft;
};
LOBOLE_RESULT(CheckFitAnswer, hole, print, print_notes, size, size_from,
              measured, intent, intent_ok, kind, max_clearance, min_clearance,
              note, shaft)

// One side of a mate's computed fit: the occurrence (by its path), its class
// and band, and what to model when it is printed.
struct FitSideRow {
  std::string occurrence;
  std::string class_;
  double min;
  double max;
  std::optional<PrintedDiameterRow> print;
};
LOBOLE_RESULT(FitSideRow, occurrence, class_, min, max, print)

// A mate's fit: the computed fields when it could be computed.
struct MateFitRow {
  std::optional<FitSideRow> hole;
  std::optional<std::string> kind;
  uint64_t mate;
  std::string mate_name;
  std::string mate_type;
  std::optional<double> max_clearance;
  std::optional<double> min_clearance;
  std::optional<std::string> note;
  std::optional<FitSideRow> shaft;
  std::optional<double> size;
  std::string status;
  std::optional<std::string> reason;
};
LOBOLE_RESULT(MateFitRow, hole, kind, mate, mate_name, mate_type, max_clearance,
              min_clearance, note, shaft, size, status, reason)

struct CheckFitsAnswer {
  int failed;
  std::vector<MateFitRow> fits;
  int passed;
  Receipt receipt;
  int reported;
  std::string status;
  int unverified;
  int warned;
};
LOBOLE_RESULT(CheckFitsAnswer, failed, fits, passed, receipt, reported, status,
              unverified, warned)

// --- the stored tolerances ---------------------------------------------------

struct ToleranceFaceRef {
  uint64_t feature_id;
  std::string element;
};
LOBOLE_RESULT(ToleranceFaceRef, feature_id, element)

// A stored tolerance at its measured nominal: `nominal`, `min` and `max`
// only when its faces resolve (and the band could be read).
struct ToleranceRow {
  std::optional<std::string> class_;
  std::string element;
  uint64_t feature_id;
  uint64_t id;
  std::string kind;
  std::optional<double> max;
  std::optional<double> min;
  std::optional<double> nominal;
  bool resolved;
  std::optional<ToleranceFaceRef> b;
  std::optional<std::string> comment;
  std::optional<double> lower;
  std::optional<double> upper;
  std::optional<std::string> lower_expr;
  std::optional<std::string> upper_expr;
  std::optional<std::string> printed;
  std::optional<double> press_mm;
  std::optional<double> tolerance_mm;
  std::optional<std::string> side;
  std::optional<std::string> press_from;
  std::optional<std::string> error;
};
LOBOLE_RESULT(ToleranceRow, class_, element, feature_id, id, kind, max, min,
              nominal, resolved, b, comment, lower, upper, lower_expr,
              upper_expr, printed, press_mm, tolerance_mm, side, press_from,
              error)

// A datum feature of the part: a letter on one face
// (docs/tolerances/README.md#geometric-tolerances). `resolved` false: its
// face no longer resolves, kept as a tolerance is.
struct DatumFeatureRow {
  uint64_t id;
  std::string letter;
  uint64_t feature_id;
  std::string element;
  bool resolved;
};
LOBOLE_RESULT(DatumFeatureRow, id, letter, feature_id, element, resolved)

// A feature control frame on faces of the part: its symbol, its zone (mm),
// Ø, the material modifier (none, mmc, lmc) and its datum letters, primary
// first. `resolved` false when a face no longer resolves.
struct GeometricToleranceRow {
  uint64_t id;
  std::string symbol;
  double tolerance_mm;
  bool diameter;
  std::string modifier;
  std::vector<std::string> datums;
  std::vector<ToleranceFaceRef> faces;
  bool resolved;
};
LOBOLE_RESULT(GeometricToleranceRow, id, symbol, tolerance_mm, diameter,
              modifier, datums, faces, resolved)

struct ToleranceList {
  std::vector<ToleranceRow> tolerances;
  std::vector<DatumFeatureRow> datum_features;
  std::vector<GeometricToleranceRow> geometric_tolerances;
};
LOBOLE_RESULT(ToleranceList, tolerances, datum_features, geometric_tolerances)

// set_datum_feature: the datum feature stored.
struct DatumFeatureSet {
  uint64_t id;
  std::string letter;
  uint64_t feature_id;
  std::string element;
  std::optional<std::vector<RequirementChange>> requirements;
};
LOBOLE_RESULT(DatumFeatureSet, id, letter, feature_id, element, requirements)

// set_geometric_tolerance: the frame stored, as list_tolerances lists it.
struct GeometricToleranceSet {
  uint64_t id;
  std::string symbol;
  double tolerance_mm;
  bool diameter;
  std::string modifier;
  std::vector<std::string> datums;
  std::vector<ToleranceFaceRef> faces;
  std::optional<std::vector<RequirementChange>> requirements;
};
LOBOLE_RESULT(GeometricToleranceSet, id, symbol, tolerance_mm, diameter,
              modifier, datums, faces, requirements)

// set_tolerance: the tolerance stored, with the limits it implies at the
// measured nominal (mm) -- a class's, a pair's, or a printed press's band
// from the print profile. Design intent only: nothing is regenerated.
struct ToleranceSet {
  uint64_t id;
  std::string element;
  uint64_t feature_id;
  std::string kind;
  double nominal;
  std::optional<ToleranceFaceRef> b;
  std::optional<std::string> class_;
  std::optional<double> min;
  std::optional<double> max;
  std::optional<double> lower;
  std::optional<double> upper;
  std::optional<std::string> lower_expr;
  std::optional<std::string> upper_expr;
  std::optional<std::string> printed;
  std::optional<double> press_mm;
  std::optional<double> tolerance_mm;
  std::optional<std::string> side;
  std::optional<std::string> press_from;
  std::optional<std::vector<RequirementChange>> requirements;
};
LOBOLE_RESULT(ToleranceSet, id, element, feature_id, kind, nominal, b, class_,
              min, max, lower, upper, lower_expr, upper_expr, printed, press_mm,
              tolerance_mm, side, press_from, requirements)

// clear_tolerance: the tolerance removed.
struct ToleranceCleared {
  bool ok;
  uint64_t id;
  std::optional<std::vector<RequirementChange>> requirements;
};
LOBOLE_RESULT(ToleranceCleared, ok, id, requirements)

// One term of a stack: its nominal and signed deviations, and the mean
// and σ the statistical methods take from its band, mm.
struct StackTerm {
  uint64_t tolerance;
  std::string what;
  bool subtract;
  std::string distribution;
  double nominal;
  double lower;
  double upper;
  double mean;
  double sigma;
};
LOBOLE_RESULT(StackTerm, tolerance, what, subtract, distribution, nominal,
              lower, upper, mean, sigma)

// Worst case: every term at the band end its sign chooses, mm.
struct StackWorstCase {
  double min;
  double max;
  std::optional<bool> within;
};
LOBOLE_RESULT(StackWorstCase, min, max, within)

// RSS: the signed sum of the means ∓ 3·√Σσ², mm.
struct StackRss {
  double mean;
  double sigma;
  double min;
  double max;
  std::optional<bool> within;
};
LOBOLE_RESULT(StackRss, mean, sigma, min, max, within)

// Monte Carlo: the sampled stack, mm; the fractions only with limits.
struct StackMonteCarlo {
  int64_t trials;
  uint64_t seed;
  double mean;
  double sigma;
  double p0_135;
  double p99_865;
  double sampled_min;
  double sampled_max;
  std::optional<bool> within;
  std::optional<double> outside_fraction;
  std::optional<double> outside_ppm;
};
LOBOLE_RESULT(StackMonteCarlo, trials, seed, mean, sigma, p0_135, p99_865,
              sampled_min, sampled_max, within, outside_fraction, outside_ppm)

// The limits the stack was judged against, mm.
struct StackLimits {
  std::optional<double> min;
  std::optional<double> max;
};
LOBOLE_RESULT(StackLimits, min, max)

// stack_up: worst case, RSS and Monte Carlo over the stated terms, mm.
struct StackUpAnswer {
  std::vector<StackTerm> terms;
  double nominal;
  StackWorstCase worst_case;
  StackRss rss;
  StackMonteCarlo monte_carlo;
  std::optional<StackLimits> limits_mm;
  std::string note;
};
LOBOLE_RESULT(StackUpAnswer, terms, nominal, worst_case, rss, monte_carlo,
              limits_mm, note)

// delete_print_profile: the profile's name.
struct PrintProfileDeleted {
  std::string deleted;
};
LOBOLE_RESULT(PrintProfileDeleted, deleted)

} // namespace remote
