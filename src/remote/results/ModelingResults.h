// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"
#include "remote/results/CommonResults.h"

// What the modeling RPCs answer (src/remote/RemoteModeling.cpp). Result
// structs and their field lists only: tools/rpc_results_scan.py reads this
// file.
namespace remote {

// --- import_sketch ---------------------------------------------------------

// The entities made, counted by sketch entity type.
struct SketchImportCounts {
  std::optional<int> point;
  std::optional<int> line;
  std::optional<int> circle;
  std::optional<int> arc;
  std::optional<int> ellipse;
  std::optional<int> ellipse_arc;
  std::optional<int> spline;
  std::optional<int> text;
};
LOBOLE_RESULT(SketchImportCounts, point, line, circle, arc, ellipse,
              ellipse_arc, spline, text)

struct SketchImportUnits {
  std::string unit;
  std::string source;
};
LOBOLE_RESULT(SketchImportUnits, unit, source)

struct SketchImportAnswer {
  uint64_t sketch_id;
  std::vector<uint64_t> entity_ids;
  SketchImportCounts imported;
  // Counted by the FILE's own entity names (a DXF's record types, an SVG's
  // element kinds), which the file chooses.
  remote::FreeObject not_imported;
  SketchImportUnits units;
  std::optional<std::array<double, 2>> recentred_by;
  std::vector<std::array<double, 2>> open_ends;
  std::optional<std::vector<std::string>> notes;
  RegenSummary regen;
  Digest digest;
};
LOBOLE_RESULT(SketchImportAnswer, sketch_id, entity_ids, imported, not_imported,
              units, recentred_by, open_ends, notes, regen, digest)

// --- split_for_printing ----------------------------------------------------

struct PrintSplitCut {
  double at_mm;
  std::string axis;
};
LOBOLE_RESULT(PrintSplitCut, at_mm, axis)

// Which of the piece's axes lies along the bed's x, y and up.
struct PrintSplitOrientation {
  std::string bed_x;
  std::string bed_y;
  std::string up;
};
LOBOLE_RESULT(PrintSplitOrientation, bed_x, bed_y, up)

struct PrintSplitPiece {
  std::array<double, 3> bbox_max;
  std::array<double, 3> bbox_min;
  bool fits;
  size_t index;
  std::string material;
  PrintSplitOrientation orientation;
  std::array<double, 3> size_mm;
  int solids;
  double volume_mm3;
  std::optional<std::string> part;
  std::optional<uint64_t> part_id;
};
LOBOLE_RESULT(PrintSplitPiece, bbox_max, bbox_min, fits, index, material,
              orientation, size_mm, solids, volume_mm3, part, part_id)

struct PrintSplitAnswer {
  bool automatic;
  std::array<double, 3> bed_mm;
  std::string body;
  std::vector<PrintSplitCut> cuts;
  bool fits_whole;
  std::string part;
  std::vector<PrintSplitPiece> pieces;
};
LOBOLE_RESULT(PrintSplitAnswer, automatic, bed_mm, body, cuts, fits_whole, part,
              pieces)

// --- build_feature ---------------------------------------------------------

struct BuildFeatureAnswer {
  Digest digest;
  RegenSummary regen;
};
LOBOLE_RESULT(BuildFeatureAnswer, digest, regen)

// --- sections: project_section, trace_section, section_fit -----------------

// One piece of a pieces fit, drawn as a sketch entity
// (docs/sketching/README.md#the-pieces-fit): a line's angle and its sigmas,
// an arc's (or circle's) radius, centre and theirs. A sigma the fit could
// not give is null.
struct SectionPiece {
  uint64_t id;
  std::string kind;
  int chain;
  uint64_t from;
  uint64_t to;
  uint64_t points;
  double sigma_mm;
  double stretch_mm;
  std::optional<double> angle_deg;
  std::optional<remote::Nullable<double>> angle_sigma_deg;
  std::optional<remote::Nullable<double>> offset_sigma_mm;
  std::optional<double> radius_mm;
  std::optional<remote::Nullable<double>> radius_sigma_mm;
  std::optional<std::array<double, 2>> centre_mm;
  std::optional<std::array<double, 2>> centre_sigma_mm;
  std::optional<int> held_tangent;
};
LOBOLE_RESULT(SectionPiece, id, kind, chain, from, to, points, sigma_mm,
              stretch_mm, angle_deg, angle_sigma_deg, offset_sigma_mm,
              radius_mm, radius_sigma_mm, centre_mm, centre_sigma_mm,
              held_tangent)

struct ProjectSectionAnswer {
  size_t external_index;
  std::vector<uint64_t> gen_ids;
  double tolerance_mm;
  double deviation_mm;
  int chains;
  int open_chains;
  std::string fit;
  std::optional<double> detail;
  std::optional<std::vector<SectionPiece>> pieces;
  RegenSummary regen;
  Digest digest;
};
LOBOLE_RESULT(ProjectSectionAnswer, external_index, gen_ids, tolerance_mm,
              deviation_mm, chains, open_chains, fit, detail, pieces, regen,
              digest)

struct TraceSectionAnswer {
  size_t section;
  std::vector<uint64_t> ids;
  std::vector<SectionPiece> pieces;
  size_t coincident;
  double deviation_mm;
  RegenSummary regen;
  Digest digest;
};
LOBOLE_RESULT(TraceSectionAnswer, section, ids, pieces, coincident,
              deviation_mm, regen, digest)

// How far the current cut stands from one traced entity; the measures only
// where a point of the cut lies along it (`cut`).
struct SectionFitRow {
  uint64_t id;
  std::string kind;
  uint64_t section;
  uint64_t chain;
  uint64_t from;
  uint64_t to;
  bool cut;
  std::optional<size_t> points;
  std::optional<double> sigma_mm;
  std::optional<double> mean_mm;
  std::optional<double> stretch_mm;
  std::optional<std::array<double, 2>> stretch_at;
  double noise_mm;
  bool on_cut;
};
LOBOLE_RESULT(SectionFitRow, id, kind, section, chain, from, to, cut, points,
              sigma_mm, mean_mm, stretch_mm, stretch_at, noise_mm, on_cut)

struct SectionFitAnswer {
  std::vector<SectionFitRow> entities;
};
LOBOLE_RESULT(SectionFitAnswer, entities)

// --- sketch_candidates, accept_candidates ----------------------------------

// A relation or round size the traced geometry nearly is: its quantity's
// keys in mm or in degrees, a sigma the fit could not give null.
struct SketchCandidate {
  std::string key;
  std::string kind;
  std::vector<uint64_t> entities;
  std::optional<std::string> datum;
  std::optional<double> off_mm;
  std::optional<double> off_deg;
  std::optional<remote::Nullable<double>> sigma_mm;
  std::optional<remote::Nullable<double>> sigma_deg;
  double sigmas;
  std::optional<double> measured_mm;
  std::optional<double> measured_deg;
  std::optional<double> nominal_mm;
  std::optional<double> nominal_deg;
};
LOBOLE_RESULT(SketchCandidate, key, kind, entities, datum, off_mm, off_deg,
              sigma_mm, sigma_deg, sigmas, measured_mm, measured_deg,
              nominal_mm, nominal_deg)

struct SketchCandidatesAnswer {
  std::vector<SketchCandidate> candidates;
};
LOBOLE_RESULT(SketchCandidatesAnswer, candidates)

// A candidate tried: the largest move it caused, and for a left one why.
struct SketchCandidateOutcome : SketchCandidate {
  double move_mm;
  std::optional<std::string> reason;
};
LOBOLE_RESULT_EXTENDS(SketchCandidateOutcome, SketchCandidate, move_mm, reason)

struct AcceptCandidatesAnswer {
  std::vector<SketchCandidateOutcome> accepted;
  std::vector<SketchCandidateOutcome> left;
  std::vector<SectionFitRow> section_fit;
  RegenSummary regen;
  Digest digest;
};
LOBOLE_RESULT(AcceptCandidatesAnswer, accepted, left, section_fit, regen,
              digest)

// --- check_literals, extract_variables -------------------------------------

struct LiteralsChecked {
  size_t fields;
  size_t placements;
};
LOBOLE_RESULT(LiteralsChecked, fields, placements)

struct LiteralRow {
  std::string feature;
  uint64_t feature_id;
  std::string field;
  std::string label;
  std::string quantity;
  double value;
  std::vector<std::string> variables;
};
LOBOLE_RESULT(LiteralRow, feature, feature_id, field, label, quantity, value,
              variables)

// The face a world-placed sketch or frame should attach to (a face_ref).
struct LiteralFaceRef {
  uint64_t feature_id;
  std::string element;
};
LOBOLE_RESULT(LiteralFaceRef, feature_id, element)

struct LiteralPlacementRow {
  LiteralFaceRef face;
  std::string face_feature;
  uint64_t face_made_by;
  std::string feature;
  uint64_t feature_id;
  std::array<double, 3> normal;
  std::string on;
  std::array<double, 3> origin;
};
LOBOLE_RESULT(LiteralPlacementRow, face, face_feature, face_made_by, feature,
              feature_id, normal, on, origin)

struct CheckLiteralsAnswer {
  LiteralsChecked checked;
  std::vector<LiteralRow> literals;
  std::string part;
  std::vector<LiteralPlacementRow> placements;
};
LOBOLE_RESULT(CheckLiteralsAnswer, checked, literals, part, placements)

// A literal extract_variables leaves as it is, and why; `value` where the
// field holds a number.
struct LeftAloneRow {
  std::string feature;
  uint64_t feature_id;
  std::string field;
  std::string label;
  std::string reason;
  std::optional<double> value;
};
LOBOLE_RESULT(LeftAloneRow, feature, feature_id, field, label, reason, value)

// A field a proposed variable drives, and the expression it gets.
struct ExtractedUse {
  uint64_t feature_id;
  std::string feature;
  std::string field;
  std::string label;
  std::string expression;
};
LOBOLE_RESULT(ExtractedUse, feature_id, feature, field, label, expression)

struct ExtractedVariable {
  bool existing;
  std::string expression;
  std::string name;
  std::string quantity;
  std::vector<ExtractedUse> uses;
  double value;
};
LOBOLE_RESULT(ExtractedVariable, existing, expression, name, quantity, uses,
              value)

struct ExtractVariablesAnswer {
  bool applied;
  std::vector<LeftAloneRow> left_alone;
  std::string scope;
  std::vector<ExtractedVariable> variables;
  std::optional<Digest> digest;
  std::optional<RegenSummary> regen;
};
LOBOLE_RESULT(ExtractVariablesAnswer, applied, left_alone, scope, variables,
              digest, regen)

} // namespace remote
