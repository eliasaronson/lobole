// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"
#include "remote/results/CommonResults.h"
#include "remote/results/DispatchResults.h"
#include "remote/results/PrintFitResults.h"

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
  std::map<std::string, int> not_imported;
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

// --- the feature edits -------------------------------------------------------

// A guarded write (add_feature, modify_feature, delete_feature,
// set_material, set_mass_override): the revision it left, which the
// dispatcher attaches when the call names expect_revision
// (docs/scripting/rpc.md#the-revision-guard).
struct GuardedPartEdit : PartEdit {
  std::optional<StateRevision> revision;
};
LOBOLE_RESULT_EXTENDS(GuardedPartEdit, PartEdit, revision)

// A name read before a later feature modified its element, followed.
struct FollowedName {
  uint64_t feature_id;
  std::string from;
  std::string to;
};
LOBOLE_RESULT(FollowedName, feature_id, from, to)

// fit "reduce": the size asked, and the one that built.
struct FitReduced {
  std::string param;
  std::optional<double> asked_mm;
  std::optional<double> built_mm;
  std::optional<double> asked_deg;
  std::optional<double> built_deg;
  std::string basis;
};
LOBOLE_RESULT(FitReduced, param, asked_mm, built_mm, asked_deg, built_deg,
              basis)

// An import's up axis, and how the import knows (interchange::ToJson).
struct ImportUpAxisRow {
  std::string requested;
  std::string applied;
  double turn_deg;
  std::string because;
  std::string system;
};
LOBOLE_RESULT(ImportUpAxisRow, requested, applied, turn_deg, because, system)

// An import's placement (importalign::PlacementJson).
struct ImportPlacementRow {
  std::array<double, 3> translate_mm;
  std::array<double, 3> rotate_deg;
};
LOBOLE_RESULT(ImportPlacementRow, translate_mm, rotate_deg)

// A round a mesh import recognised (interchange::RecognitionJson).
struct RecognizedRound {
  std::array<double, 3> centre_mm;
  int sides;
  double sagitta_mm;
  std::optional<double> radius_mm;
  std::optional<double> major_radius_mm;
  std::optional<double> minor_radius_mm;
  std::optional<std::array<double, 3>> axis;
  std::optional<double> half_angle_deg;
};
LOBOLE_RESULT(RecognizedRound, centre_mm, sides, sagitta_mm, radius_mm,
              major_radius_mm, minor_radius_mm, axis, half_angle_deg)

struct RecognizedPolygon {
  int sides;
  double circumradius_mm;
  std::array<double, 3> centre_mm;
  std::array<double, 3> axis;
};
LOBOLE_RESULT(RecognizedPolygon, sides, circumradius_mm, centre_mm, axis)

// A recognised body, each kind listed (get_state counts them).
struct RecognizedBodyRow {
  std::string body;
  std::string summary;
  size_t triangles;
  size_t planes;
  size_t facets_left;
  double tolerance_mm;
  std::optional<size_t> demoted;
  std::optional<std::string> fell_back;
  std::vector<RecognizedRound> cylinders;
  std::vector<RecognizedRound> cones;
  std::vector<RecognizedRound> spheres;
  std::vector<RecognizedRound> tori;
  std::vector<RecognizedPolygon> polygonal;
};
LOBOLE_RESULT(RecognizedBodyRow, body, summary, triangles, planes, facets_left,
              tolerance_mm, demoted, fell_back, cylinders, cones, spheres, tori,
              polygonal)

// What a mesh import became, in the call that made it.
struct ImportRecognitionRow {
  std::string representation;
  std::optional<int> min_sides;
  std::optional<std::vector<RecognizedBodyRow>> bodies;
};
LOBOLE_RESULT(ImportRecognitionRow, representation, min_sides, bodies)

// add_feature, modify_feature: what a query in an element field chose
// (docs/modeling/README.md#selecting-by-query) -- the names stored.
struct ResolvedElement {
  uint64_t feature_id;
  std::string element;
};
LOBOLE_RESULT(ResolvedElement, feature_id, element)

struct ElementsResolved {
  std::string field;
  size_t count;
  std::vector<ResolvedElement> elements;
};
LOBOLE_RESULT(ElementsResolved, field, count, elements)

// add_feature: where the feature landed, and what it says about itself --
// a primitive's or a template's features, a sketch's entity ids, an
// import's placement and recognition, a thread's print, a report.
struct FeatureAdded : GuardedPartEdit {
  size_t index;
  uint64_t id;
  std::optional<std::vector<uint64_t>> ids;
  std::optional<std::vector<StateExpandedRow>> features;
  std::optional<std::vector<FollowedName>> followed;
  std::optional<std::vector<uint64_t>> entity_ids;
  std::optional<std::array<double, 3>> recentred_by;
  std::optional<ImportUpAxisRow> up_axis;
  std::optional<ImportPlacementRow> placement;
  std::optional<double> scale;
  std::optional<ImportRecognitionRow> recognition;
  std::optional<std::variant<WormReport, WormWheelReport, CamProfileReport,
                             CradleReport, BooleanMeshReport, ConvexHullReport,
                             SnapHookReport, SweptVolumeReport>>
      report;
  std::optional<PrintedThreadRow> print;
  std::optional<FitReduced> reduced;
  std::optional<ElementsResolved> resolved;
};
LOBOLE_RESULT_EXTENDS(FeatureAdded, GuardedPartEdit, index, id, ids, features,
                      followed, entity_ids, recentred_by, up_axis, placement,
                      scale, recognition, report, print, reduced, resolved)

// modify_feature: a thread's print, a snap hook's report, a reduced size,
// what a query chose.
struct FeatureModified : GuardedPartEdit {
  std::optional<PrintedThreadRow> print;
  std::optional<SnapHookReport> report;
  std::optional<FitReduced> reduced;
  std::optional<ElementsResolved> resolved;
};
LOBOLE_RESULT_EXTENDS(FeatureModified, GuardedPartEdit, print, report, reduced,
                      resolved)

// set_material: with no body named, how many features it set.
struct MaterialSet : GuardedPartEdit {
  std::optional<size_t> features;
};
LOBOLE_RESULT_EXTENDS(MaterialSet, GuardedPartEdit, features)

// derive_occurrence: the Derived feature made.
struct FeaturePlaced : PartEdit {
  size_t index;
  uint64_t id;
};
LOBOLE_RESULT_EXTENDS(FeaturePlaced, PartEdit, index, id)

// update_derived: the copies taken, and why any was not.
struct DerivedUpdated : PartEdit {
  std::vector<uint64_t> updated;
  std::optional<std::vector<std::string>> skipped;
};
LOBOLE_RESULT_EXTENDS(DerivedUpdated, PartEdit, updated, skipped)

// set_appearance: whether it cleared, and the face it painted.
struct AppearanceSet : PartEdit {
  bool cleared;
  std::optional<std::string> element;
  std::optional<int> face;
};
LOBOLE_RESULT_EXTENDS(AppearanceSet, PartEdit, cleared, element, face)

// set_rollback: where the bar stands.
struct RollbackSet : PartEdit {
  int rollback;
};
LOBOLE_RESULT_EXTENDS(RollbackSet, PartEdit, rollback)

// --- the sketch edits --------------------------------------------------------

// project_geometry: the external geometry made and its construction ids.
struct GeometryProjected : PartEdit {
  size_t external_index;
  std::vector<uint64_t> gen_ids;
};
LOBOLE_RESULT_EXTENDS(GeometryProjected, PartEdit, external_index, gen_ids)

// add_constraint(s): how many, the sketch's freedom left, what a driven
// dimension measures (number|null; for add_constraints one per spec), and
// how many it replaced.
struct ConstraintsAdded : PartEdit {
  size_t added;
  int dof;
  std::optional<remote::AnyValue> measured;
  std::optional<int> replaced;
};
LOBOLE_RESULT_EXTENDS(ConstraintsAdded, PartEdit, added, dof, measured,
                      replaced)

// What a spline's cut dropped: the constraint (by its index before the cut)
// or the pole expression, and the sentence a person reads.
struct CutDropRow {
  uint64_t spline;
  std::string text;
  std::optional<int> constraint;
  std::optional<std::string> kind;
  std::optional<std::string> where;
  std::optional<std::string> expression;
  std::optional<std::vector<size_t>> poles;
};
LOBOLE_RESULT(CutDropRow, spline, text, constraint, kind, where, expression,
              poles)

// split: the pieces, what the cut dropped, the freedom left.
struct EntitySplit : PartEdit {
  std::vector<uint64_t> entity_ids;
  std::vector<CutDropRow> dropped;
  int dof;
};
LOBOLE_RESULT_EXTENDS(EntitySplit, PartEdit, entity_ids, dropped, dof)

// A spline a fillet replaced, and the pieces it became.
struct SplineReplaced {
  uint64_t spline;
  std::vector<uint64_t> pieces;
};
LOBOLE_RESULT(SplineReplaced, spline, pieces)

// mirror, pattern, offset: the entities made; fillet: its arc, and the
// splines it replaced and what that dropped.
struct SketchOpAnswer : PartEdit {
  std::optional<std::vector<uint64_t>> generated;
  std::optional<uint64_t> arc_id;
  std::optional<std::vector<SplineReplaced>> replaced;
  std::optional<std::vector<CutDropRow>> dropped;
};
LOBOLE_RESULT_EXTENDS(SketchOpAnswer, PartEdit, generated, arc_id, replaced,
                      dropped)

// The reference image calls: add's image, set's and add's placement (its
// centre `at`, its corner `origin`), calibrate's and set's `ok`, delete's
// whether there was one.
struct ReferenceImageAnswer : PartEdit {
  std::optional<uint64_t> image_id;
  std::optional<int> width_px;
  std::optional<int> height_px;
  std::optional<std::string> asset;
  std::optional<std::array<double, 2>> at;
  std::optional<std::array<double, 2>> origin;
  std::optional<bool> ok;
};
LOBOLE_RESULT_EXTENDS(ReferenceImageAnswer, PartEdit, image_id, width_px,
                      height_px, asset, at, origin, ok)

// delete_entity: the constraints that went with it.
struct EntityDeleted : PartEdit {
  size_t dropped_constraints;
};
LOBOLE_RESULT_EXTENDS(EntityDeleted, PartEdit, dropped_constraints)

// --- align_import ------------------------------------------------------------

// What each mode fitted (importalign::Result::report), one struct per mode
// (importalign::Mode), read back strictly from the report by its mode.

// floor: the plane fitted at the point, from the region of triangles grown
// around it or from the rim of an open scan's hole, and its normal where
// it stood before.
struct AlignFitFloor {
  std::string fitted;
  std::string body;
  std::optional<size_t> loop_vertices;
  std::optional<size_t> triangles;
  std::optional<double> area_mm2;
  double rms_mm;
  double max_mm;
  double tolerance_mm;
  std::array<double, 3> normal;
};
LOBOLE_RESULT(AlignFitFloor, fitted, body, loop_vertices, triangles, area_mm2,
              rms_mm, max_mm, tolerance_mm, normal)

// three_points: the plane's normal, where it stood before.
struct AlignFitThreePoints {
  std::array<double, 3> normal;
};
LOBOLE_RESULT(AlignFitThreePoints, normal)

// principal: the spread along each new axis, and a note when two are alike.
struct AlignFitPrincipal {
  std::array<double, 3> spread_mm;
  std::optional<std::string> note;
};
LOBOLE_RESULT(AlignFitPrincipal, spread_mm, note)

// scale: the distance measured between the points, and the factor applied.
struct AlignFitScale {
  double measured_mm;
  double factor;
};
LOBOLE_RESULT(AlignFitScale, measured_mm, factor)

// best_fit: the best start that ended somewhere else.
struct AlignFitRunnerUp {
  double score_mm;
  double turn_deg;
  double move_mm;
};
LOBOLE_RESULT(AlignFitRunnerUp, score_mm, turn_deg, move_mm)

// best_fit: the motion applied and how closely the import lies on the body
// (docs/interchange/README.md#laying-a-scan-onto-a-body).
struct AlignFitBestFit {
  std::string onto;
  std::array<double, 3> rotate_deg;
  std::array<double, 3> translate_mm;
  double moved_mm;
  double mean_mm;
  double p95_mm;
  double within_mm;
  double within;
  double unmatched;
  size_t samples;
  size_t starts;
  std::string winner;
  std::optional<double> chord_mm;
  std::optional<AlignFitRunnerUp> runner_up;
  std::optional<double> score_mm;
  std::optional<bool> ambiguous;
  std::optional<double> pairs_scale_differ;
  std::optional<std::string> note;
};
LOBOLE_RESULT(AlignFitBestFit, onto, rotate_deg, translate_mm, moved_mm,
              mean_mm, p95_mm, within_mm, within, unmatched, samples, starts,
              winner, chord_mm, runner_up, score_mm, ambiguous,
              pairs_scale_differ, note)

// What was asked, as asked (the points, pairs, onto and region the caller
// gave), and the placement the fit found with what it fitted (`fit`, by
// `mode`).
struct AlignImportAnswer : PartEdit {
  uint64_t feature_id;
  std::string mode;
  std::optional<remote::AnyValue> point_mm;
  std::optional<remote::AnyValue> points_mm;
  std::optional<remote::AnyValue> onto;
  std::optional<remote::AnyValue> pairs_mm;
  std::optional<remote::AnyValue> region;
  std::optional<double> distance_mm;
  std::optional<double> tolerance_mm;
  ImportPlacementRow placement;
  double scale;
  std::variant<AlignFitFloor, AlignFitThreePoints, AlignFitPrincipal,
               AlignFitScale, AlignFitBestFit>
      fit;
};
LOBOLE_RESULT_EXTENDS(AlignImportAnswer, PartEdit, feature_id, mode, point_mm,
                      points_mm, onto, pairs_mm, region, distance_mm,
                      tolerance_mm, placement, scale, fit)

} // namespace remote
