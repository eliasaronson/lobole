// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"
#include "remote/results/AssemblyResults.h"
#include "remote/results/CommonResults.h"
#include "remote/results/ContactResults.h"
#include "remote/results/MeasureResults.h"
#include "remote/results/MotionResults.h"
#include "remote/results/PrintFitResults.h"
#include "remote/results/RequirementsResults.h"
#include "remote/results/SourcesResults.h"

// A requirement's row and the answers that carry one (add_requirement,
// set_requirement, list_requirements, check_requirements, report_evidence;
// src/remote/RemoteRequirements.cpp), apart from RequirementsResults.h: a
// row's detail nests most of the measuring methods' answers, and only the
// file that answers a row includes them. Result structs and their field
// lists only: tools/rpc_results_scan.py reads this file.
namespace remote {

// --- a requirement's evidence: its detail, one struct per measure kind ------
//
// What the measure said beside its number or verdict, saved with the
// evidence. The kind picks the struct (RequirementDetailOf, the kind table
// req::kMeasureKinds); a kind with nothing to add (mass, centre_of_mass,
// moment_of_inertia, volume, body_count, bbox) has none. A study's reading
// whose peak did not settle carries `not_converged`, the reason.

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
  // a beam study's members nothing judged (a bent member's buckling)
  std::optional<std::vector<std::string>> not_judged;
};
LOBOLE_RESULT(ReqStudyResult, case_, member, rotation_deg, node_offset_mm, at,
              body, service_max_c, basis, buckling_factor, warnings,
              not_converged, not_judged)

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
  // over several studies: which one, and its sample
  std::optional<uint64_t> smallest_at_study;
  std::optional<size_t> smallest_at_sample;
};
LOBOLE_RESULT(ReqClearance, mode, clash, overlap_volume_mm3, reason, samples,
              exact_samples, smallest_at_driver_deg, smallest_at_driver_mm,
              smallest_at_study, smallest_at_sample)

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
  // over several studies
  std::optional<uint64_t> worst_at_study;
  std::optional<size_t> worst_at_sample;
};
LOBOLE_RESULT_EXTENDS(ReqSeal, SealAnswer, worst_at_driver_deg,
                      worst_at_driver_mm, worst_at_study, worst_at_sample)

// seal where nothing touched: no ring, and why.
struct ReqSealNone {
  bool sealed;
  double least_width_mm;
  std::string why;
  std::optional<double> worst_at_driver_deg;
  std::optional<double> worst_at_driver_mm;
  std::optional<size_t> samples;
  std::optional<uint64_t> worst_at_study;
  std::optional<size_t> worst_at_sample;
};
LOBOLE_RESULT(ReqSealNone, sealed, least_width_mm, why, worst_at_driver_deg,
              worst_at_driver_mm, samples, worst_at_study, worst_at_sample)

// contained_in over a motion: check_containment's answer at the worst
// sample, where it is, and how many samples were read.
struct ReqContainedIn : ContainmentAnswer {
  std::optional<double> worst_at_driver_deg;
  std::optional<double> worst_at_driver_mm;
  std::optional<uint64_t> worst_at_study;
  std::optional<size_t> worst_at_sample;
  std::optional<size_t> samples;
};
LOBOLE_RESULT_EXTENDS(ReqContainedIn, ContainmentAnswer, worst_at_driver_deg,
                      worst_at_driver_mm, worst_at_study, worst_at_sample,
                      samples)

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
  // the bore, mm
  double d;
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

// stack_up: the stack_up answer the value was read from, all three methods,
// less its terms (the requirement's measure states them).
struct ReqStackUp {
  double nominal;
  StackWorstCase worst_case;
  StackRss rss;
  StackMonteCarlo monte_carlo;
  std::optional<StackLimits> limits_mm;
  std::string note;
};
LOBOLE_RESULT(ReqStackUp, nominal, worst_case, rss, monte_carlo, limits_mm,
              note)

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

// fasteners: a loaded bolt's row that did not pass, as check_fasteners
// {loads} answered it.
struct ReqBoltRow {
  uint64_t occurrence;
  std::string part;
  std::string check;
  std::optional<double> value;
  std::optional<double> limit;
  std::optional<std::string> unit;
  std::optional<std::string> why;
  std::optional<std::string> layer;
  std::optional<int> plane;
};
LOBOLE_RESULT(ReqBoltRow, occurrence, part, check, value, limit, unit, why,
              layer, plane)

// fasteners: how many bolts were loaded, their rows counted, the study and
// load case read, and the rows that failed or were left unchecked.
struct ReqFasteners {
  size_t bolts;
  BoltRowCounts rows;
  std::optional<std::string> study;
  std::optional<std::string> load_case;
  std::optional<std::vector<ReqBoltRow>> failing;
  std::optional<std::vector<ReqBoltRow>> unchecked;
  std::optional<std::string> note;
};
LOBOLE_RESULT(ReqFasteners, bolts, rows, study, load_case, failing, unchecked,
              note)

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

// mate_reaction: what the mate carries in each reaction case read, the
// worst of them, and whether any share is indeterminate (least-norm).
struct ReqMateReactionCase {
  uint64_t case_;
  std::string name;
  double value;
  bool indeterminate;
};
LOBOLE_RESULT(ReqMateReactionCase, case_, name, value, indeterminate)

struct ReqMateReaction {
  uint64_t mate;
  std::string mate_name;
  std::string quantity;
  uint64_t worst_case;
  std::vector<ReqMateReactionCase> cases;
  bool indeterminate;
  std::optional<std::string> finding;
};
LOBOLE_RESULT(ReqMateReaction, mate, mate_name, quantity, worst_case, cases,
              indeterminate, finding)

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
  std::optional<std::vector<uint64_t>> studies;
};
LOBOLE_RESULT(ReqRoute, route, checks, findings, reason, study, studies)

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
      ReqSectionArea, ReqCheckFasteners, ReqFasteners, ReqSourced, ReqAttached,
      ReqCheckLiterals, FollowerRelationCore, ReqMotionValue, MinRadiusRow,
      ReqContainedIn, LineOfSightAnswer, ReqLineOfSightOverStudy, ReqRoute,
      ReqMotionClean, ReqCamVerify, ReqMateReaction, ReqExpression, ReqReported,
      MotionClearanceAnswer, ReqStackUp>>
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

} // namespace remote
