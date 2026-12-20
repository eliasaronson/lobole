// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"

// The shapes many methods answer, and what the dispatcher puts on any
// answer (docs/scripting/rpc.md#typed-results). Result structs and their
// field lists only: tools/rpc_results_scan.py reads this file.
namespace remote {

// --- a receipt (core/Receipt.h): every verdict's -------------------------

struct ReceiptOracle {
  std::string id;
  std::string version;
};
LOBOLE_RESULT(ReceiptOracle, id, version)

struct ReceiptClaim {
  std::string claim;
  std::string verdict;
  std::string basis;
  ReceiptOracle oracle;
  std::optional<double> value;
  std::optional<std::string> unit;
  std::optional<std::string> note;
};
LOBOLE_RESULT(ReceiptClaim, claim, verdict, basis, oracle, value, unit, note)

// The reference procedure a simulation receipt rests on
// (docs/simulation/reference-cases.md).
struct ReceiptVerifiedBy {
  std::string procedure;
  std::string cases;
  std::string page;
};
LOBOLE_RESULT(ReceiptVerifiedBy, procedure, cases, page)

struct Receipt {
  std::vector<ReceiptClaim> claims;
  std::string schema;
  std::string standing;
  std::string summary;
  std::optional<ReceiptVerifiedBy> verified_by;
};
LOBOLE_RESULT(Receipt, claims, schema, standing, summary, verified_by)

// --- the regeneration summary: every mutating verb's `regen` --------------

// A size that does not build, and the one that does: a length in `_mm`
// keys, an angle in `_deg` keys, and the side of it the sizes that build
// lie on (at_most | at_least).
struct FitHintRow {
  std::string param;
  std::optional<double> asked_mm;
  std::optional<remote::Nullable<double>> fits_mm;
  std::optional<double> asked_deg;
  std::optional<remote::Nullable<double>> fits_deg;
  std::string side;
  std::string basis;
  std::optional<double> fails_mm;
  std::optional<double> fails_deg;
  std::optional<std::string> element;
  std::optional<bool> stopped;
};
LOBOLE_RESULT(FitHintRow, param, asked_mm, fits_mm, asked_deg, fits_deg, side,
              basis, fails_mm, fails_deg, element, stopped)

struct RegenFailed {
  size_t index;
  std::string name;
  std::string error;
  std::optional<bool> after_earlier_failure;
  std::optional<bool> kernel_fault;
  std::optional<FitHintRow> fits;
};
LOBOLE_RESULT(RegenFailed, index, name, error, after_earlier_failure,
              kernel_fault, fits)

struct RegenWarning {
  size_t index;
  std::string name;
  std::string warning;
  std::optional<std::string> face_appearance;
};
LOBOLE_RESULT(RegenWarning, index, name, warning, face_appearance)

// A number outside the features whose expression does not stand.
struct RegenOwner {
  std::string owner;
  std::string error;
};
LOBOLE_RESULT(RegenOwner, owner, error)

struct RegenUnbuilt {
  size_t index;
  std::string name;
  std::string state;
};
LOBOLE_RESULT(RegenUnbuilt, index, name, state)

// An assembly's route the edit broke (remote::AttachBrokenRoutes).
// One inside a flexible placement carries its `path` [placement], `id` the
// sub-assembly's own
// (docs/assemblies/README.md#errors-inside-a-flexible-placement).
struct RegenAssemblyFailed {
  std::string owner;
  uint64_t id;
  std::string error;
  std::optional<std::vector<uint64_t>> path;
};
LOBOLE_RESULT(RegenAssemblyFailed, owner, id, error, path)

struct RegenAssembly {
  std::string assembly;
  std::vector<RegenAssemblyFailed> failed;
};
LOBOLE_RESULT(RegenAssembly, assembly, failed)

struct RegenSummary {
  bool ok;
  std::vector<RegenFailed> failed;
  std::vector<RegenWarning> warnings;
  std::optional<std::vector<RegenOwner>> owners;
  std::optional<std::vector<RegenUnbuilt>> unbuilt;
  std::optional<std::vector<RegenAssembly>> assemblies;
  // get_state's: the features the last regeneration ran and took cached.
  std::optional<size_t> executed;
  std::optional<size_t> cached;
};
LOBOLE_RESULT(RegenSummary, ok, failed, warnings, owners, unbuilt, assemblies,
              executed, cached)

struct ProjectRegenJobFailed {
  std::string owner;
  std::string error;
};
LOBOLE_RESULT(ProjectRegenJobFailed, owner, error)

struct ProjectRegenJob {
  std::string job;
  std::vector<ProjectRegenJobFailed> failed;
};
LOBOLE_RESULT(ProjectRegenJob, job, failed)

struct ProjectRegenDrawing {
  std::string drawing;
  std::vector<RegenAssemblyFailed> failed;
};
LOBOLE_RESULT(ProjectRegenDrawing, drawing, failed)

// The active part's regen, and beside it every assembly, job and drawing
// whose expressions no longer stand after a project-scope edit.
struct ProjectRegenSummary : RegenSummary {
  std::optional<std::vector<ProjectRegenJob>> jobs;
  std::optional<std::vector<ProjectRegenDrawing>> drawings;
};
LOBOLE_RESULT_EXTENDS(ProjectRegenSummary, RegenSummary, jobs, drawings)

// --- the digest: what a mutating verb built, beside its regen ------------

struct DigestMesh {
  size_t triangles;
  bool closed;
};
LOBOLE_RESULT(DigestMesh, triangles, closed)

struct DigestBody {
  std::string name;
  uint64_t created_by;
  double volume_mm3;
  std::array<double, 3> bbox_min;
  std::array<double, 3> bbox_max;
  int solids;
  std::optional<DigestMesh> mesh;
};
LOBOLE_RESULT(DigestBody, name, created_by, volume_mm3, bbox_min, bbox_max,
              solids, mesh)

struct DigestDelta {
  double volume_mm3;
  std::vector<std::string> added;
  std::vector<std::string> removed;
};
LOBOLE_RESULT(DigestDelta, volume_mm3, added, removed)

struct Digest {
  std::vector<DigestBody> bodies;
  DigestDelta delta;
};
LOBOLE_RESULT(Digest, bodies, delta)

// --- what a mutating verb answers about the document it changed -----------

// A bound as stated (req::BoundToJson): at_most / at_least carry `value`,
// within `min` and `max`, pass none. A side is a number or the text of an
// expression over the project's variables.
struct RequirementBound {
  std::string kind;
  std::optional<std::variant<double, std::string>> value;
  std::optional<std::variant<double, std::string>> min;
  std::optional<std::variant<double, std::string>> max;
};
LOBOLE_RESULT(RequirementBound, kind, value, min, max)

// An expression requirement whose state a call changed: what the dispatcher
// attaches as `requirements` after the handler
// (remote::RefreshExpressionRequirements), and set_table lists.
// The bound only beside a value; no note on a `reported` row gone stale
// (list_requirements names the script to run again), and a finding only
// where it says more than the note.
struct RequirementChange {
  uint64_t id;
  std::string name;
  std::string state;
  std::optional<double> value;
  std::optional<std::string> unit;
  std::optional<RequirementBound> bound;
  std::optional<double> limit;
  std::optional<double> limit_min;
  std::optional<double> limit_max;
  std::optional<std::string> note;
  std::optional<std::string> finding;
};
LOBOLE_RESULT(RequirementChange, id, name, state, value, unit, bound, limit,
              limit_min, limit_max, note, finding)

// A call that edits a part: the part's regeneration and digest
// (RegenSummaryOf, DigestOf; remote::SetRegen fills both), and the
// expression requirements the edit moved, which the dispatcher attaches
// after the handler (remote::RefreshExpressionRequirements,
// docs/requirements/README.md#expression).
struct PartEdit {
  RegenSummary regen;
  Digest digest;
  std::optional<std::vector<RequirementChange>> requirements;
};
LOBOLE_RESULT(PartEdit, regen, digest, requirements)

// The same for a call that may run on a tab with no part (an assembly, a
// drawing, a job): `regen` and `digest` are the active part's, absent when
// there is none.
struct ProjectEdit {
  std::optional<RegenSummary> regen;
  std::optional<Digest> digest;
  std::optional<std::vector<RequirementChange>> requirements;
};
LOBOLE_RESULT(ProjectEdit, regen, digest, requirements)

// A call that answers no keys, `{}`: it ran, and its effect is read
// elsewhere (fit_view, a UI action, a removal with no part to regenerate).
// The row's text is `{}`, a closed object with nothing in it.
struct Done {
  // No fields: the answer is `{}`.
};
LOBOLE_RESULT(Done)

// --- the envelope: what the dispatcher adds to ANY answer ------------------

// A feature a link's update broke.
struct LinkBroken {
  uint64_t feature_id;
  std::string name;
  std::string error;
};
LOBOLE_RESULT(LinkBroken, feature_id, name, error)

// One part whose following copies the gate before the call brought up to
// date (docs/modeling/derived.md#reporting).
struct LinkUpdated {
  std::string part;
  uint64_t part_id;
  std::vector<uint64_t> features;
  std::vector<LinkBroken> broken;
};
LOBOLE_RESULT(LinkUpdated, part, part_id, features, broken)

// A document's revision: what a guarded write names as expect_revision
// (remote::RevisionJson, docs/scripting/rpc.md#the-revision-guard) -- this
// server session, the tab's id (`part_id`, a part's, an assembly's or a
// job's, as list_parts numbers them), the document instance and its version.
struct StateRevision {
  uint64_t instance;
  uint64_t part_id;
  std::string session;
  uint64_t version;
};
LOBOLE_RESULT(StateRevision, instance, part_id, session, version)

// Every result schema carries these beside its row's keys, typed row or
// struct (RpcContract.cpp ResultSchema, tools/rpc_contract.py
// result_schema): the links the gate before the call brought up to date,
// and, on a call that named `expect_revision`, the revision it left.
struct Envelope {
  std::optional<std::vector<LinkUpdated>> links_updated;
  std::optional<StateRevision> revision;
};
LOBOLE_RESULT(Envelope, links_updated, revision)

} // namespace remote
