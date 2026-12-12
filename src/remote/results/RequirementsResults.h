// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"
#include "remote/results/CommonResults.h"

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
  // in the project with the evidence.
  std::optional<remote::FreeObject> detail;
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
