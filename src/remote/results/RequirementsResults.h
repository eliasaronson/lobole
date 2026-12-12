// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"
#include "remote/results/CommonResults.h"
#include "remote/results/ContactResults.h"
#include "remote/results/MeasureResults.h"
#include "remote/results/MotionResults.h"
#include "remote/results/SourcesResults.h"

// What the requirement RPCs answer (src/remote/RemoteRequirements.cpp,
// docs/requirements/README.md): a requirement's row, the check and the list,
// check_expect, the design sweep and the declared clearances. Result structs
// and their field lists only: tools/rpc_results_scan.py reads this file.
namespace remote {

// --- a requirement ----------------------------------------------------------

// RequirementBound and RequirementChange are in CommonResults.h: every
// mutating answer carries the changes.

// Who computed a `reported` requirement's current evidence, and its version.
struct RequirementReported {
  std::string by;
  std::optional<std::string> version;
};
LOBOLE_RESULT(RequirementReported, by, version)

// One rule clause's roll-up over the requirements that carry it.
// A rule whose members all pass but some only on a script's word says how
// many (`pass_reported`): the roll-up does not read as measured.
struct RuleSummary {
  std::vector<uint64_t> requirements;
  std::string rule;
  std::string state;
  std::optional<int> pass_reported;
};
LOBOLE_RESULT(RuleSummary, requirements, rule, state, pass_reported)

// A non-current `reported` requirement left for its external script during
// `check_requirements`.
struct RequirementNeedsScript {
  std::string by;
  uint64_t id;
  std::string name;
  std::string state;
};
LOBOLE_RESULT(RequirementNeedsScript, by, id, name, state)

// --- a requirement's evidence: its detail, one struct per measure kind ------
//
// What the measure said beside its number or verdict, saved with the
// evidence. The kind picks the struct (RequirementDetailOf, the kind table
// req::kMeasureKinds); a kind with nothing to add (mass, volume, body_count,
// bbox) has none. A study's reading whose peak did not settle carries
// `not_converged`, the reason.

// study_probe on one face: what probe_study read there.
struct ReqStudyProbeFace {
  std::array<double, 3> translation_mm;
  std::optional<std::array<double, 3>> displacement_at_mm;
  std::optional<double> von_mises_max_mpa;
  std::optional<std::array<double, 3>> von_mises_max_at_mm;
  std::optional<double> von_mises_mean_mpa;
  std::optional<double> principal_max_mpa;
  std::optional<std::array<double, 3>> principal_max_at_mm;
  std::optional<double> across_layers_max_mpa;
  std::optional<std::array<double, 3>> across_layers_max_at_mm;
  std::optional<double> principal_strain_max_pct;
  std::optional<std::array<double, 3>> principal_strain_max_at_mm;
  std::optional<std::variant<std::string, int64_t>> case_;
  std::optional<std::string> not_converged;
};
LOBOLE_RESULT(ReqStudyProbeFace, translation_mm, displacement_at_mm,
              von_mises_max_mpa, von_mises_max_at_mm, von_mises_mean_mpa,
              principal_max_mpa, principal_max_at_mm, across_layers_max_mpa,
              across_layers_max_at_mm, principal_strain_max_pct,
              principal_strain_max_at_mm, case_, not_converged)

struct ReqProbeReading {
  std::array<double, 3> translation_mm;
  std::optional<std::array<double, 3>> displacement_at_mm;
};
LOBOLE_RESULT(ReqProbeReading, translation_mm, displacement_at_mm)

// study_probe over a formula: each named reading the formula read.
struct ReqStudyProbeReadings {
  std::map<std::string, ReqProbeReading> readings;
  std::optional<std::variant<std::string, int64_t>> case_;
};
LOBOLE_RESULT(ReqStudyProbeReadings, readings, case_)

// flexure: the root's strain against what the material permits.
struct ReqFlexure {
  double root_strain_pct;
  double permissible_strain_pct;
  double limit_pct;
  std::string limit_from;
  std::optional<std::string> limit_source;
  double design_factor;
  double load_scale;
  std::array<double, 3> print_direction;
  std::optional<double> deflection_mm;
  std::optional<double> studied_mm;
  std::optional<double> fold_deg;
  std::optional<double> studied_deg;
  std::optional<double> turn_deg;
  std::optional<std::string> plastic;
  std::optional<double> across_layers_mpa;
  std::optional<double> interlayer_limit_mpa;
  std::optional<std::vector<std::string>> why;
  std::optional<std::variant<std::string, int64_t>> case_;
  std::optional<std::string> not_converged;
};
LOBOLE_RESULT(ReqFlexure, root_strain_pct, permissible_strain_pct, limit_pct,
              limit_from, limit_source, design_factor, load_scale,
              print_direction, deflection_mm, studied_mm, fold_deg, studied_deg,
              turn_deg, plastic, across_layers_mpa, interlayer_limit_mpa, why,
              case_, not_converged)

// study_result: where the worst of it is (a beam study's case and member,
// a thermal or plastic peak's point and body, a buckling study's factor).
struct ReqStudyResult {
  std::optional<std::string> case_;
  std::optional<std::string> member;
  std::optional<double> rotation_deg;
  std::optional<remote::Nullable<double>> node_offset_mm;
  std::optional<std::array<double, 3>> at;
  std::optional<std::string> body;
  std::optional<double> service_max_c;
  std::optional<std::string> basis;
  std::optional<remote::Nullable<double>> buckling_factor;
  std::optional<std::vector<std::string>> warnings;
  std::optional<std::string> not_converged;
};
LOBOLE_RESULT(ReqStudyResult, case_, member, rotation_deg, node_offset_mm, at,
              body, service_max_c, basis, buckling_factor, warnings,
              not_converged)

// clearance: how the gap was measured, a clash's overlap, and over a motion
// study the samples and the pose of the smallest gap.
struct ReqClearance {
  std::string mode;
  std::optional<bool> clash;
  std::optional<double> overlap_volume_mm3;
  std::optional<std::string> reason;
  std::optional<size_t> samples;
  std::optional<size_t> exact_samples;
  std::optional<double> smallest_at_driver_deg;
  std::optional<double> smallest_at_driver_mm;
};
LOBOLE_RESULT(ReqClearance, mode, clash, overlap_volume_mm3, reason, samples,
              exact_samples, smallest_at_driver_deg, smallest_at_driver_mm)

// contact: the pair's state, as interference judged it.
struct ReqContact {
  std::string state;
  std::optional<double> volume_mm3;
  std::optional<double> distance;
  std::optional<std::variant<std::vector<ContactPressFit>,
                             std::vector<InterferencePressFit>>>
      press_fits;
};
LOBOLE_RESULT(ReqContact, state, volume_mm3, distance, press_fits)

// seal: check_seal's answer at the worst pose, which over a motion study
// names its driver value and counts the poses in `samples`.
struct ReqSeal : SealAnswer {
  std::optional<double> worst_at_driver_deg;
  std::optional<double> worst_at_driver_mm;
};
LOBOLE_RESULT_EXTENDS(ReqSeal, SealAnswer, worst_at_driver_deg,
                      worst_at_driver_mm)

// seal where nothing touched: no ring, and why.
struct ReqSealNone {
  bool sealed;
  double least_width_mm;
  std::string why;
  std::optional<double> worst_at_driver_deg;
  std::optional<double> worst_at_driver_mm;
  std::optional<size_t> samples;
};
LOBOLE_RESULT(ReqSealNone, sealed, least_width_mm, why, worst_at_driver_deg,
              worst_at_driver_mm, samples)

struct ReqFitFinding {
  std::string mate;
  std::string status;
  std::string reason;
};
LOBOLE_RESULT(ReqFitFinding, mate, status, reason)

// check_fits: check_fits's counts, and the fits that failed or went
// unverified.
struct ReqCheckFits {
  std::string status;
  int passed;
  int warned;
  int failed;
  int reported;
  int unverified;
  std::optional<std::vector<ReqFitFinding>> findings;
};
LOBOLE_RESULT(ReqCheckFits, status, passed, warned, failed, reported,
              unverified, findings)

// fit_class: the mate's fit as check_fits judged it.
struct ReqFitClass {
  std::string kind;
  std::string status;
  std::optional<std::string> reason;
};
LOBOLE_RESULT(ReqFitClass, kind, status, reason)

struct ReqSeatRow {
  uint64_t occurrence;
  std::string designation;
  std::string status;
  std::optional<std::vector<std::string>> findings;
};
LOBOLE_RESULT(ReqSeatRow, occurrence, designation, status, findings)

// check_seat: each listed bearing's seat.
struct ReqCheckSeat {
  std::vector<ReqSeatRow> bearings;
};
LOBOLE_RESULT(ReqCheckSeat, bearings)

struct ReqBoreRow {
  uint64_t occurrence;
  std::string designation;
  double d; // the bore, mm
};
LOBOLE_RESULT(ReqBoreRow, occurrence, designation, d)

// bearing_bore: each listed bearing's bore (`d`, mm).
struct ReqBearingBore {
  std::vector<ReqBoreRow> bearings;
};
LOBOLE_RESULT(ReqBearingBore, bearings)

// section_area: of `enclosed`, the material's own area beside it (mm2),
// and what the enclosed area could not close.
struct ReqSectionArea {
  std::optional<double> material_area;
  std::optional<std::string> note;
};
LOBOLE_RESULT(ReqSectionArea, material_area, note)

// check_fasteners: what was examined, and the findings not allowed (and
// those the requirement's `allow` let through).
struct ReqCheckFasteners {
  int64_t examined;
  int64_t skipped;
  std::optional<std::vector<FastenerFinding>> findings;
  std::optional<std::vector<FastenerFinding>> allowed;
  std::optional<std::string> note;
};
LOBOLE_RESULT(ReqCheckFasteners, examined, skipped, findings, allowed, note)

struct ReqSourceFailing {
  std::string part;
  std::string why;
};
LOBOLE_RESULT(ReqSourceFailing, part, why)

// sourced: check_sources's counts, and the rows that fail.
struct ReqSourced {
  SourceCounts by_source;
  size_t rows;
  std::optional<std::vector<ReqSourceFailing>> failing;
};
LOBOLE_RESULT(ReqSourced, by_source, rows, failing)

// attached: what check_attachment held, and each floating piece's line.
struct ReqAttached {
  size_t checked;
  size_t held;
  std::vector<std::string> ground;
  std::optional<std::vector<std::string>> findings;
  std::optional<std::vector<AttachmentRefusal>> refused;
};
LOBOLE_RESULT(ReqAttached, checked, held, ground, findings, refused)

struct ReqLiteralsRow {
  std::string part;
  size_t literals;
  size_t placements;
};
LOBOLE_RESULT(ReqLiteralsRow, part, literals, placements)

// check_literals: the parts looked at, and those with a literal left.
struct ReqCheckLiterals {
  size_t parts;
  std::optional<std::vector<ReqLiteralsRow>> findings;
};
LOBOLE_RESULT(ReqCheckLiterals, parts, findings)

// motion_value: motion_value's answer without its samples, which it counts.
struct ReqMotionValue {
  std::optional<std::string> take;
  std::optional<double> at;
  std::optional<size_t> sample;
  std::optional<double> at_driver;
  std::string driver_unit;
  std::string x_unit;
  std::string y_unit;
  std::array<double, 2> x_range;
  std::array<double, 2> y_range;
  size_t samples;
};
LOBOLE_RESULT(ReqMotionValue, take, at, sample, at_driver, driver_unit, x_unit,
              y_unit, x_range, y_range, samples)

// line_of_sight over a motion study: line_of_sight's answer at the worst
// pose, `samples` the poses and the driver value of the worst.
struct ReqLineOfSightOverStudy : LineOfSightCore {
  size_t samples;
  std::optional<double> worst_at_driver_deg;
  std::optional<double> worst_at_driver_mm;
};
LOBOLE_RESULT_EXTENDS(ReqLineOfSightOverStudy, LineOfSightCore, samples,
                      worst_at_driver_deg, worst_at_driver_mm)

// route: the route's checks the requirement asked for.
struct ReqRoute {
  std::string route;
  std::vector<RouteCheck> checks;
  std::optional<std::vector<std::string>> findings;
  std::optional<std::string> reason;
  std::optional<uint64_t> study;
};
LOBOLE_RESULT(ReqRoute, route, checks, findings, reason, study)

// motion_clean: what the run checked, and what was not clean.
struct ReqMotionClean {
  size_t samples;
  size_t clashes;
  size_t unsolved;
  size_t pairs_checked;
  std::optional<std::vector<std::string>> findings;
};
LOBOLE_RESULT(ReqMotionClean, samples, clashes, unsolved, pairs_checked,
              findings)

// cam_verify: the verdicts and the worst readings, and what failed.
struct ReqCamVerify {
  bool ok;
  bool complete;
  std::optional<double> max_gouge_mm;
  std::optional<double> max_leftover_mm;
  std::optional<double> resolution_mm;
  std::optional<std::vector<std::string>> findings;
};
LOBOLE_RESULT(ReqCamVerify, ok, complete, max_gouge_mm, max_leftover_mm,
              resolution_mm, findings)

// expression: the scope it was evaluated in and the inputs it read.
struct ReqExpression {
  std::string scope;
  std::optional<std::string> part;
  std::optional<std::string> configuration;
  std::map<std::string, double> inputs;
};
LOBOLE_RESULT(ReqExpression, scope, part, configuration, inputs)

// reported: what the script that computed it said, as it said it; its
// findings and values are named, the rest is the caller's.
struct ReqReported {
  std::optional<std::vector<std::string>> findings;
  std::optional<std::map<std::string, std::variant<double, std::string>>>
      values;
  remote::FreeObject more;
};
LOBOLE_RESULT_OPEN(ReqReported, findings, values)

// The detail of any kind. Read by its kind, never by guessing which
// alternative its keys fit (RequirementDetailOf).

// A requirement and where it stands: what add_requirement, set_requirement,
// list_requirements and check_requirements answer for one. The evidence's
// keys (value .. evidence_revision) once it has been checked.
struct RequirementRow {
  RequirementBound bound;
  uint64_t id;
  // The measure as the caller stated it: {kind, document?, ...}, the kind's
  // own keys (req::MeasureKeys).
  remote::FreeObject measure;
  std::string name;
  std::optional<std::string> note;
  int revision;
  std::optional<std::string> rule;
  std::optional<std::string> source;
  std::string state;
  std::optional<std::string> checked_at;
  std::optional<std::string> current_input_hash;
  // What the measuring RPC said that a reader needs, by measure kind; saved
  // in the project with the evidence. One struct per kind, read by the kind.
  std::optional<std::variant<
      ReqStudyProbeFace, ReqStudyProbeReadings, ReqFlexure, ReqStudyResult,
      ReqClearance, ReqContact, ReqSeal, ReqSealNone, InsertionAnswer,
      SequenceAnswer, ReqCheckFits, ReqFitClass, ReqCheckSeat, ReqBearingBore,
      ReqSectionArea, ReqCheckFasteners, ReqSourced, ReqAttached,
      ReqCheckLiterals, FollowerRelationCore, ReqMotionValue, MinRadiusRow,
      ContainmentAnswer, LineOfSightAnswer, ReqLineOfSightOverStudy, ReqRoute,
      ReqMotionClean, ReqCamVerify, ReqExpression, ReqReported>>
      detail;
  std::optional<int> evidence_revision;
  std::optional<std::string> input_hash;
  std::optional<double> limit;
  std::optional<double> limit_max;
  std::optional<double> limit_min;
  std::optional<RequirementReported> reported;
  std::optional<std::string> unit;
  std::optional<double> value;
};
LOBOLE_RESULT(RequirementRow, bound, id, measure, name, note, revision, rule,
              source, state, checked_at, current_input_hash, detail,
              evidence_revision, input_hash, limit, limit_max, limit_min,
              reported, unit, value)

// How many rows are in each state: `pass` measured by the app,
// `pass_reported` passing on a script's reported evidence.
struct RequirementsSummary {
  int fail;
  int pass;
  int pass_reported;
  int stale;
  int unchecked;
  int unresolved;
};
LOBOLE_RESULT(RequirementsSummary, fail, pass, pass_reported, stale, unchecked,
              unresolved)

// A row judged on a study peak that has not settled, and why.
struct RequirementUnsettled {
  uint64_t id;
  std::string name;
  std::string reason;
  std::string state;
};
LOBOLE_RESULT(RequirementUnsettled, id, name, reason, state)

struct RequirementAdded {
  uint64_t id;
  RequirementRow requirement;
};
LOBOLE_RESULT(RequirementAdded, id, requirement)

struct RequirementSet {
  RequirementRow requirement;
};
LOBOLE_RESULT(RequirementSet, requirement)

struct RequirementRemoved {
  uint64_t removed;
};
LOBOLE_RESULT(RequirementRemoved, removed)

struct RequirementList {
  bool all_pass;
  std::vector<RequirementRow> requirements;
  std::vector<RuleSummary> rules;
  RequirementsSummary summary;
  std::optional<std::vector<RequirementUnsettled>> not_converged;
};
LOBOLE_RESULT(RequirementList, all_pass, requirements, rules, summary,
              not_converged)

// check_requirements: the rows and a receipt once measured; with async, the
// rows as they stood and the job measuring the rest.
struct RequirementsCheck {
  std::optional<bool> all_pass;
  std::optional<size_t> checked;
  std::optional<std::vector<RequirementNeedsScript>> needs_script;
  std::optional<Receipt> receipt;
  std::vector<RequirementRow> requirements;
  std::vector<RuleSummary> rules;
  std::optional<size_t> reused;
  RequirementsSummary summary;
  std::optional<std::vector<RequirementUnsettled>> not_converged;
  std::optional<size_t> checking;
  std::optional<uint64_t> job;
  std::optional<std::string> kind;
  std::optional<bool> started;
};
LOBOLE_RESULT(RequirementsCheck, all_pass, checked, needs_script, receipt,
              requirements, rules, reused, summary, not_converged, checking,
              job, kind, started)

// report_evidence: the project's requirements once the script's batch has
// been stored, and a receipt covering them.
struct ReportedEvidenceAnswer {
  bool all_pass;
  std::optional<std::vector<RequirementUnsettled>> not_converged;
  Receipt receipt;
  std::vector<RequirementRow> requirements;
  std::vector<RuleSummary> rules;
  RequirementsSummary summary;
};
LOBOLE_RESULT(ReportedEvidenceAnswer, all_pass, not_converged, receipt,
              requirements, rules, summary)

// --- check_expect -----------------------------------------------------------

struct ExpectCheck {
  std::string quantity;
  double expected;
  remote::Nullable<double> measured;
  std::optional<std::string> unit;
  std::optional<double> deviation_pct;
  bool pass;
  std::optional<std::string> error;
};
LOBOLE_RESULT(ExpectCheck, quantity, expected, measured, unit, deviation_pct,
              pass, error)

// `expect_failed`, one sentence per miss, is lifted into the message by the
// session (RemoteSession.cpp) and left out of the check of the answer.
struct ExpectAnswer {
  bool ok;
  std::vector<ExpectCheck> checks;
  std::optional<std::vector<std::string>> expect_failed;
};
LOBOLE_RESULT(ExpectAnswer, ok, checks, expect_failed)

// --- the design sweep (docs/requirements/README.md#design-sweep) ------------

// A swept variable as resolved: its range, its value now, and its scope
// ("project", or the id of the part whose local variable it is).
struct SweepVariable {
  std::string name;
  double min;
  double max;
  double value;
  std::variant<std::string, uint64_t> scope;
};
LOBOLE_RESULT(SweepVariable, name, min, max, value, scope)

// A requirement the sweep does not measure, and why.
struct SweepNotSwept {
  uint64_t id;
  std::string name;
  std::string kind;
  std::string why;
};
LOBOLE_RESULT(SweepNotSwept, id, name, kind, why)

// A study requirement solved at every point.
struct SweepStudyRequirement {
  uint64_t id;
  std::string name;
  uint64_t study;
  std::string study_name;
  std::optional<double> last_solve_s;
};
LOBOLE_RESULT(SweepStudyRequirement, id, name, study, study_name, last_solve_s)

struct SweepStudies {
  size_t solved;
  size_t reused;
  double solve_seconds;
  double budget_s;
  bool budget_spent;
  std::vector<SweepStudyRequirement> requirements;
  std::optional<double> estimate_s;
};
LOBOLE_RESULT(SweepStudies, solved, reused, solve_seconds, budget_s,
              budget_spent, requirements, estimate_s)

// A motion requirement solved at every point.
struct SweepMotionRequirement {
  uint64_t id;
  std::string name;
  uint64_t assembly;
  uint64_t study;
  std::string study_name;
  bool kinematics_only;
  std::optional<double> last_solve_s;
};
LOBOLE_RESULT(SweepMotionRequirement, id, name, assembly, study, study_name,
              kinematics_only, last_solve_s)

struct SweepMotions {
  size_t solved;
  size_t reused;
  double solve_seconds;
  double budget_s;
  bool budget_spent;
  std::vector<SweepMotionRequirement> requirements;
  std::optional<double> estimate_s;
};
LOBOLE_RESULT(SweepMotions, solved, reused, solve_seconds, budget_s,
              budget_spent, requirements, estimate_s)

// A feature a point's rebuild broke.
struct SweepBroken {
  uint64_t feature_id;
  std::string name;
  std::string error;
};
LOBOLE_RESULT(SweepBroken, feature_id, name, error)

// A sketch that does not solve at a point, or whose dof moved from the
// base's.
struct SweepSketch {
  uint64_t feature_id;
  std::string name;
  bool ok;
  int dof;
  std::vector<size_t> conflicting;
  std::optional<std::string> why;
};
LOBOLE_RESULT(SweepSketch, feature_id, name, ok, dof, conflicting, why)

// A rebuilt part at a point.
struct SweepPart {
  uint64_t document;
  std::string name;
  std::string regen;
  std::optional<std::vector<SweepBroken>> broken;
  std::optional<std::vector<SweepSketch>> sketches;
  remote::Nullable<double> volume_mm3;
  remote::Nullable<double> mass_g;
  std::optional<std::string> mass_note;
};
LOBOLE_RESULT(SweepPart, document, name, regen, broken, sketches, volume_mm3,
              mass_g, mass_note)

// A requirement measured at a point; a study's with its run's input hash,
// whether it was reused and how long it solved.
struct SweepReading {
  uint64_t id;
  std::string name;
  std::string state;
  std::optional<double> value;
  std::optional<std::string> unit;
  std::optional<std::string> note;
  std::optional<std::string> input_hash;
  std::optional<bool> reused;
  std::optional<double> solve_s;
};
LOBOLE_RESULT(SweepReading, id, name, state, value, unit, note, input_hash,
              reused, solve_s)

// One point of the sweep (or its base): every rebuilt part, every requirement
// measured, whether it holds and why not, and the swept variables' values
// there, by variable name.
struct SweepPoint {
  std::vector<SweepPart> parts;
  std::vector<SweepReading> requirements;
  bool ok;
  std::optional<std::vector<std::string>> why;
  std::map<std::string, double> values;
};
LOBOLE_RESULT(SweepPoint, parts, requirements, ok, why, values)

// Where a swept variable first failed on one side of its value: the last
// value that held (null when the first step failed), the first that did
// not, and why.
struct SweepBound {
  remote::Nullable<double> last_ok;
  double failed;
  std::string why;
};
LOBOLE_RESULT(SweepBound, last_ok, failed, why)

struct SweepFailure {
  std::optional<SweepBound> below;
  std::optional<SweepBound> above;
};
LOBOLE_RESULT(SweepFailure, below, above)

// design_sweep: the plan and its job (async), or the sweep once run. `base`
// is null when the sweep was cancelled before a copy was read;
// `first_failure` is keyed by variable name: {below?, above?: {last_ok,
// failed, why}}.
struct DesignSweepAnswer {
  std::optional<remote::Nullable<SweepPoint>> base;
  std::optional<bool> cancelled;
  size_t cap;
  std::optional<std::map<std::string, SweepFailure>> first_failure;
  uint64_t job;
  std::optional<std::string> kind;
  std::optional<double> motion_budget_s;
  std::optional<std::vector<SweepMotionRequirement>> motion_requirements;
  std::optional<SweepMotions> motions;
  std::vector<SweepNotSwept> not_swept;
  size_t planned;
  std::optional<std::vector<SweepPoint>> points;
  std::optional<double> seconds;
  std::optional<bool> started;
  std::optional<double> estimate_s;
  std::optional<SweepStudies> studies;
  std::optional<double> study_budget_s;
  std::optional<std::vector<SweepStudyRequirement>> study_requirements;
  std::vector<SweepVariable> variables;
};
LOBOLE_RESULT(DesignSweepAnswer, base, cancelled, cap, first_failure, job, kind,
              motion_budget_s, motion_requirements, motions, not_swept, planned,
              points, seconds, started, estimate_s, studies, study_budget_s,
              study_requirements, variables)

// design_sweep_result: the sweep as design_sweep answered it, or how far it
// is while it runs.
struct DesignSweepResult {
  std::optional<remote::Nullable<SweepPoint>> base;
  std::optional<bool> cancelled;
  std::optional<size_t> cap;
  std::optional<std::map<std::string, SweepFailure>> first_failure;
  std::optional<double> fraction;
  uint64_t job;
  std::optional<std::string> label;
  std::optional<SweepMotions> motions;
  std::optional<std::vector<SweepNotSwept>> not_swept;
  std::optional<size_t> planned;
  std::optional<std::vector<SweepPoint>> points;
  std::optional<bool> running;
  std::optional<double> seconds;
  std::optional<SweepStudies> studies;
  std::optional<std::vector<SweepVariable>> variables;
};
LOBOLE_RESULT(DesignSweepResult, base, cancelled, cap, first_failure, fraction,
              job, label, motions, not_swept, planned, points, running, seconds,
              studies, variables)

// --- optimize (docs/requirements/README.md#optimize) -------------------------

struct OptimizeVariable {
  std::string name;
  // "range" | "values" | "table"
  std::string kind;
  std::optional<double> min;
  std::optional<double> max;
  std::optional<std::vector<double>> values;
  double value;
  std::variant<std::string, uint64_t> scope;
};
LOBOLE_RESULT(OptimizeVariable, name, kind, min, max, values, value, scope)

struct OptimizeRequirementReading {
  uint64_t id;
  std::string name;
  std::string state;
  std::optional<double> value;
  std::optional<std::string> unit;
  double residual;
  std::optional<std::string> note;
};
LOBOLE_RESULT(OptimizeRequirementReading, id, name, state, value, unit,
              residual, note)

struct OptimizePoint {
  std::map<std::string, double> values;
  std::vector<OptimizeRequirementReading> requirements;
  double cost;
};
LOBOLE_RESULT(OptimizePoint, values, requirements, cost)

struct OptimizeStart {
  std::map<std::string, double> values;
  double cost;
  size_t evaluations;
};
LOBOLE_RESULT(OptimizeStart, values, cost, evaluations)

struct OptimizeAnswer {
  std::optional<bool> applied;
  std::optional<OptimizePoint> best;
  std::optional<bool> cancelled;
  std::optional<size_t> evaluations;
  std::optional<bool> feasible;
  uint64_t job;
  std::optional<std::string> kind;
  std::string method;
  // apply: true that wrote nothing: why (not feasible, cancelled, ...).
  std::optional<std::string> not_applied;
  std::vector<SweepNotSwept> not_measured;
  std::optional<ProjectRegenSummary> regen;
  std::optional<std::vector<RequirementChange>> requirements;
  std::optional<double> seconds;
  std::optional<bool> started;
  std::optional<std::vector<OptimizeStart>> starts;
  std::optional<std::string> stopped_by;
  std::vector<OptimizeVariable> variables;
};
LOBOLE_RESULT(OptimizeAnswer, applied, best, cancelled, evaluations, feasible,
              job, kind, method, not_applied, not_measured, regen, requirements,
              seconds, started, starts, stopped_by, variables)

struct OptimizeResult {
  std::optional<bool> applied;
  std::optional<OptimizePoint> best;
  std::optional<bool> cancelled;
  std::optional<size_t> evaluations;
  std::optional<bool> feasible;
  std::optional<double> fraction;
  uint64_t job;
  std::optional<std::string> label;
  std::optional<std::string> method;
  // apply: true that wrote nothing: why (not feasible, cancelled, ...).
  std::optional<std::string> not_applied;
  std::optional<std::vector<SweepNotSwept>> not_measured;
  std::optional<ProjectRegenSummary> regen;
  std::optional<std::vector<RequirementChange>> requirements;
  std::optional<bool> running;
  std::optional<double> seconds;
  std::optional<std::vector<OptimizeStart>> starts;
  std::optional<std::string> stopped_by;
  std::optional<std::vector<OptimizeVariable>> variables;
};
LOBOLE_RESULT(OptimizeResult, applied, best, cancelled, evaluations, feasible,
              fraction, job, label, method, not_applied, not_measured, regen,
              requirements, running, seconds, starts, stopped_by, variables)

// --- declared clearances, as clearance requirements --------------------------

// One clearance requirement in the words of the v97 assertions. `a` and `b`
// are as the measure names them: a top-level occurrence id, or an id chain
// into a sub-assembly ("2/17").
struct AssertionRow {
  std::variant<uint64_t, std::string> a;
  std::variant<uint64_t, std::string> b;
  uint64_t id;
  double min_mm;
  std::string mode;
  std::string name;
  std::optional<std::string> note;
  std::string standing;
  std::optional<std::string> why;
  std::optional<std::string> last_verdict;
  std::optional<double> measured_mm;
};
LOBOLE_RESULT(AssertionRow, a, b, id, min_mm, mode, name, note, standing, why,
              last_verdict, measured_mm)

struct AssertionAdded {
  uint64_t id;
  std::string name;
};
LOBOLE_RESULT(AssertionAdded, id, name)

struct AssertionList {
  std::vector<AssertionRow> assertions;
};
LOBOLE_RESULT(AssertionList, assertions)

struct AssertionsVerified {
  std::vector<AssertionRow> assertions;
  Receipt receipt;
};
LOBOLE_RESULT(AssertionsVerified, assertions, receipt)

} // namespace remote
