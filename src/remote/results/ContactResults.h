// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"
#include "remote/results/CommonResults.h"

// What the contact RPCs answer (src/remote/RemoteContact.cpp,
// docs/inspect/README.md): contact_report and contact_status,
// check_insertion, check_assembly_sequence, check_seal and
// check_containment. Result structs and their field lists only:
// tools/rpc_results_scan.py reads this file.
namespace remote {

// --- designed overlaps (docs/inspect/README.md#designed-overlaps) ----------

// A press fit the size bands allow, relieved rather than a clash
// (docs/tolerances/README.md#press-fits).
struct ContactPressFit {
  std::string fit;
  double diameter_mm;
  double interference_mm;
  double max_interference_mm;
  double engaged_length_mm;
  double volume_mm3;
};
LOBOLE_RESULT(ContactPressFit, fit, diameter_mm, interference_mm,
              max_interference_mm, engaged_length_mm, volume_mm3)

// A round overlap beside a banded face that is not a fit, and why.
struct ContactFitRefused {
  std::string fit;
  std::string reason;
  std::optional<double> interference_mm;
  std::optional<double> max_interference_mm;
  std::optional<double> excess_mm;
};
LOBOLE_RESULT(ContactFitRefused, fit, reason, interference_mm,
              max_interference_mm, excess_mm)

// A snap hook's nose through the other part, relieved.
struct ContactSnapEngagement {
  std::string hook;
  uint64_t hook_id;
  double depth_mm;
  double undercut_mm;
  double volume_mm3;
  std::array<double, 3> at_mm;
};
LOBOLE_RESULT(ContactSnapEngagement, hook, hook_id, depth_mm, undercut_mm,
              volume_mm3, at_mm)

// What is left beside a snap hook's nose: still a clash, and why.
struct ContactSnapRefused {
  std::string hook;
  uint64_t hook_id;
  std::string reason;
  double volume_mm3;
};
LOBOLE_RESULT(ContactSnapRefused, hook, hook_id, reason, volume_mm3)

// One piece of an overlap in several pieces apart.
struct ContactSite {
  double volume_mm3;
  std::array<double, 3> centroid_mm;
  std::array<double, 3> bbox_min_mm;
  std::array<double, 3> bbox_max_mm;
  std::optional<double> depth_mm;
  std::optional<std::array<double, 3>> depth_dir;
};
LOBOLE_RESULT(ContactSite, volume_mm3, centroid_mm, bbox_min_mm, bbox_max_mm,
              depth_mm, depth_dir)

// How far, and which way, side a has to move to come free of b
// (docs/inspect/README.md#how-far-it-has-to-move): `free` with the move
// (`distance_mm` along `dir`, a's; b's is the opposite), `captive` when no
// direction tried frees it without the overlap growing, `unknown` when a
// check failed. `lower_mm` bounds every separating move from below; `exact`
// when the move is within `tolerance_mm` of it.
struct ContactSeparation {
  std::string state;
  std::optional<double> distance_mm;
  std::optional<std::array<double, 3>> dir;
  bool exact;
  double lower_mm;
  double tolerance_mm;
  size_t directions;
  size_t checks;
};
LOBOLE_RESULT(ContactSeparation, state, distance_mm, dir, exact, lower_mm,
              tolerance_mm, directions, checks)

// The designed overlaps relieved from a pair, and why one was not: what
// the `interference` answer carries beside its own keys.
struct ContactDesigned {
  std::optional<std::vector<ContactPressFit>> press_fits;
  std::optional<double> press_fit_volume_mm3;
  std::optional<std::vector<ContactFitRefused>> press_fit_refused;
  std::optional<std::vector<ContactSnapEngagement>> snap_engagements;
  std::optional<double> snap_volume_mm3;
  std::optional<std::vector<ContactSnapRefused>> snap_refused;
};
LOBOLE_RESULT(ContactDesigned, press_fits, press_fit_volume_mm3,
              press_fit_refused, snap_engagements, snap_volume_mm3,
              snap_refused)

// An overlap's site and what was relieved of it, as `interference` and a
// contact_report clash carry it.
struct ContactOverlapSite {
  size_t engaged_thread_pairs;
  double thread_engagement_volume_mm3;
  size_t ring_grip_pairs;
  double ring_grip_volume_mm3;
  size_t press_fit_pairs;
  std::optional<std::vector<ContactPressFit>> press_fits;
  std::optional<double> press_fit_volume_mm3;
  std::optional<std::vector<ContactFitRefused>> press_fit_refused;
  std::optional<std::vector<ContactSnapEngagement>> snap_engagements;
  std::optional<double> snap_volume_mm3;
  std::optional<std::vector<ContactSnapRefused>> snap_refused;
  std::optional<std::array<double, 3>> centroid_mm;
  std::optional<std::array<double, 3>> bbox_min_mm;
  std::optional<std::array<double, 3>> bbox_max_mm;
  std::optional<double> depth_mm;
  std::optional<std::array<double, 3>> depth_dir;
  std::optional<ContactSeparation> separation;
  std::optional<std::vector<ContactSite>> sites;
  std::optional<size_t> site_count;
};
LOBOLE_RESULT(ContactOverlapSite, engaged_thread_pairs,
              thread_engagement_volume_mm3, ring_grip_pairs,
              ring_grip_volume_mm3, press_fit_pairs, press_fits,
              press_fit_volume_mm3, press_fit_refused, snap_engagements,
              snap_volume_mm3, snap_refused, centroid_mm, bbox_min_mm,
              bbox_max_mm, depth_mm, depth_dir, separation, sites, site_count)

// --- interference -----------------------------------------------------------

// A named pair checked exactly: whether it clashes, the overlap's volume,
// the distance, the state, and the site with what was relieved of it.
struct InterferenceExact {
  bool clash;
  double volume_mm3;
  double distance;
  std::string state;
  std::optional<std::vector<ContactPressFit>> press_fits;
  std::optional<size_t> engaged_thread_pairs;
  std::optional<double> thread_engagement_volume_mm3;
  std::optional<size_t> ring_grip_pairs;
  std::optional<double> ring_grip_volume_mm3;
  std::optional<size_t> press_fit_pairs;
  std::optional<double> press_fit_volume_mm3;
  std::optional<std::vector<ContactFitRefused>> press_fit_refused;
  std::optional<std::vector<ContactSnapEngagement>> snap_engagements;
  std::optional<double> snap_volume_mm3;
  std::optional<std::vector<ContactSnapRefused>> snap_refused;
  std::optional<std::array<double, 3>> centroid_mm;
  std::optional<std::array<double, 3>> bbox_min_mm;
  std::optional<std::array<double, 3>> bbox_max_mm;
  std::optional<double> depth_mm;
  std::optional<std::array<double, 3>> depth_dir;
  std::optional<ContactSeparation> separation;
  std::optional<std::vector<ContactSite>> sites;
  std::optional<size_t> site_count;
  // A mesh body took part: its numbers hold to this, not exactly.
  std::optional<double> tolerance_mm;
  // An open mesh crossed: why the volume is not known.
  std::optional<std::string> volume_refused;
};
LOBOLE_RESULT(InterferenceExact, clash, volume_mm3, distance, state, press_fits,
              engaged_thread_pairs, thread_engagement_volume_mm3,
              ring_grip_pairs, ring_grip_volume_mm3, press_fit_pairs,
              press_fit_volume_mm3, press_fit_refused, snap_engagements,
              snap_volume_mm3, snap_refused, centroid_mm, bbox_min_mm,
              bbox_max_mm, depth_mm, depth_dir, separation, sites, site_count,
              tolerance_mm, volume_refused)

// A confirm pass's pair whose exact check fell over.
struct InterferenceError {
  std::string error;
};
LOBOLE_RESULT(InterferenceError, error)

// A clashing pair of LEAVES (two parts): their labels and what a named call
// takes for each (a top-level occurrence's id, or the id chain "2/17");
// mesh mode the box region the overlap lies in, exact mode its volume and
// site; with confirm "exact", the pair's exact answer.
struct InterferenceLeaf {
  std::string a;
  std::string b;
  std::variant<uint64_t, std::string> a_ref;
  std::variant<uint64_t, std::string> b_ref;
  std::optional<std::array<double, 3>> within_min_mm;
  std::optional<std::array<double, 3>> within_max_mm;
  std::optional<double> volume_mm3;
  std::optional<std::array<double, 3>> centroid_mm;
  std::optional<std::array<double, 3>> bbox_min_mm;
  std::optional<std::array<double, 3>> bbox_max_mm;
  std::optional<double> depth_mm;
  std::optional<std::array<double, 3>> depth_dir;
  std::optional<ContactSeparation> separation;
  std::optional<std::vector<ContactSite>> sites;
  std::optional<size_t> site_count;
  std::optional<std::variant<InterferenceExact, InterferenceError>> exact;
  std::optional<double> tolerance_mm;
  std::optional<std::string> volume_refused;
};
LOBOLE_RESULT(InterferenceLeaf, a, b, a_ref, b_ref, within_min_mm,
              within_max_mm, volume_mm3, centroid_mm, bbox_min_mm, bbox_max_mm,
              depth_mm, depth_dir, separation, sites, site_count, exact,
              tolerance_mm, volume_refused)

// A clashing pair of the sweep's units, by label, name, id (both top-level
// occurrences) and ref, with the leaf pairs under a sub-assembly side.
struct InterferencePair {
  std::string a;
  std::string b;
  std::string a_name;
  std::string b_name;
  std::optional<uint64_t> a_id;
  std::optional<uint64_t> b_id;
  bool clash;
  std::variant<uint64_t, std::string> a_ref;
  std::variant<uint64_t, std::string> b_ref;
  std::optional<std::vector<InterferenceLeaf>> leaf_pairs;
  std::optional<size_t> leaf_pairs_checked;
  std::optional<std::array<double, 3>> within_min_mm;
  std::optional<std::array<double, 3>> within_max_mm;
  std::optional<double> volume_mm3;
  std::optional<std::vector<ContactPressFit>> press_fits;
  std::optional<size_t> engaged_thread_pairs;
  std::optional<double> thread_engagement_volume_mm3;
  std::optional<size_t> ring_grip_pairs;
  std::optional<double> ring_grip_volume_mm3;
  std::optional<size_t> press_fit_pairs;
  std::optional<double> press_fit_volume_mm3;
  std::optional<std::vector<ContactFitRefused>> press_fit_refused;
  std::optional<std::vector<ContactSnapEngagement>> snap_engagements;
  std::optional<double> snap_volume_mm3;
  std::optional<std::vector<ContactSnapRefused>> snap_refused;
  std::optional<std::array<double, 3>> centroid_mm;
  std::optional<std::array<double, 3>> bbox_min_mm;
  std::optional<std::array<double, 3>> bbox_max_mm;
  std::optional<double> depth_mm;
  std::optional<std::array<double, 3>> depth_dir;
  std::optional<ContactSeparation> separation;
  std::optional<std::vector<ContactSite>> sites;
  std::optional<size_t> site_count;
  std::optional<double> tolerance_mm;
  std::optional<std::string> volume_refused;
};
LOBOLE_RESULT(InterferencePair, a, b, a_name, b_name, a_id, b_id, clash, a_ref,
              b_ref, leaf_pairs, leaf_pairs_checked, within_min_mm,
              within_max_mm, volume_mm3, press_fits, engaged_thread_pairs,
              thread_engagement_volume_mm3, ring_grip_pairs,
              ring_grip_volume_mm3, press_fit_pairs, press_fit_volume_mm3,
              press_fit_refused, snap_engagements, snap_volume_mm3,
              snap_refused, centroid_mm, bbox_min_mm, bbox_max_mm, depth_mm,
              depth_dir, separation, sites, site_count, tolerance_mm,
              volume_refused)

// A pair the sweep relieved as press fits: not a clash, listed apart.
struct InterferencePressFit {
  std::string a;
  std::string b;
  std::string a_name;
  std::string b_name;
  std::optional<uint64_t> a_id;
  std::optional<uint64_t> b_id;
  std::vector<ContactPressFit> fits;
  double volume_mm3;
};
LOBOLE_RESULT(InterferencePressFit, a, b, a_name, b_name, a_id, b_id, fits,
              volume_mm3)

// A mesh sweep's leaf clashes checked exactly: how many, by state.
struct InterferenceConfirm {
  size_t pairs;
  size_t checked;
  std::map<std::string, size_t> states;
  double elapsed_s;
  std::optional<size_t> unchecked;
};
LOBOLE_RESULT(InterferenceConfirm, pairs, checked, states, elapsed_s, unchecked)

// One named pair of interference: exact, its volume, distance, state and
// site; mesh, the yes/no, the deflection and, apart, the distance.
struct InterferenceNamed {
  bool clash;
  std::optional<std::string> mode;
  std::optional<std::string> state;
  std::optional<std::string> a;
  std::optional<std::string> b;
  std::optional<std::string> a_name;
  std::optional<std::string> b_name;
  std::optional<uint64_t> a_id;
  std::optional<uint64_t> b_id;
  // A side narrowed to one body of its part (a_body/b_body): its name.
  std::optional<std::string> a_body;
  std::optional<std::string> b_body;
  std::optional<double> volume_mm3;
  std::optional<double> distance;
  std::optional<double> distance_mm;
  std::optional<double> tolerance_mm;
  std::optional<std::string> volume_refused;
  std::optional<double> deflection_mm;
  std::optional<std::string> relieves;
  std::optional<std::variant<std::vector<ContactPressFit>,
                             std::vector<InterferencePressFit>>>
      press_fits;
  std::optional<size_t> engaged_thread_pairs;
  std::optional<double> thread_engagement_volume_mm3;
  std::optional<size_t> ring_grip_pairs;
  std::optional<double> ring_grip_volume_mm3;
  std::optional<size_t> press_fit_pairs;
  std::optional<double> press_fit_volume_mm3;
  std::optional<std::vector<ContactFitRefused>> press_fit_refused;
  std::optional<std::vector<ContactSnapEngagement>> snap_engagements;
  std::optional<double> snap_volume_mm3;
  std::optional<std::vector<ContactSnapRefused>> snap_refused;
  std::optional<std::array<double, 3>> centroid_mm;
  std::optional<std::array<double, 3>> bbox_min_mm;
  std::optional<std::array<double, 3>> bbox_max_mm;
  std::optional<double> depth_mm;
  std::optional<std::array<double, 3>> depth_dir;
  std::optional<ContactSeparation> separation;
  std::optional<std::vector<ContactSite>> sites;
  std::optional<size_t> site_count;
};
LOBOLE_RESULT(InterferenceNamed, clash, mode, state, a, b, a_name, b_name, a_id,
              b_id, a_body, b_body, volume_mm3, distance, distance_mm,
              tolerance_mm, volume_refused, deflection_mm, relieves, press_fits,
              engaged_thread_pairs, thread_engagement_volume_mm3,
              ring_grip_pairs, ring_grip_volume_mm3, press_fit_pairs,
              press_fit_volume_mm3, press_fit_refused, snap_engagements,
              snap_volume_mm3, snap_refused, centroid_mm, bbox_min_mm,
              bbox_max_mm, depth_mm, depth_dir, separation, sites, site_count)

// interference: a named pair, a list of them (`answers`, in `pairs`' order,
// each what naming that pair alone answers), or, with no pair named, the
// assembly sweep (its clashing pairs under both `pairs` and `clashes`, the
// leaf clashes, the press fits, what it checked). `press_fits` is a named
// pair's relieved fits, or the sweep's relieved pairs.
struct InterferenceAnswer : InterferenceNamed {
  std::optional<std::vector<InterferenceNamed>> answers;
  std::optional<std::vector<InterferencePair>> pairs;
  std::optional<std::vector<InterferencePair>> clashes;
  std::optional<InterferenceConfirm> confirm;
  std::optional<std::vector<InterferenceLeaf>> leaf_clashes;
  std::optional<size_t> occurrences;
  std::optional<size_t> pairs_checked;
  std::optional<size_t> pairs_box_cleared;
  std::optional<double> elapsed_s;
  std::optional<bool> truncated;
  std::optional<size_t> pairs_unchecked;
  std::optional<std::string> truncation;
  std::optional<Receipt> receipt;
};
LOBOLE_RESULT_EXTENDS(InterferenceAnswer, InterferenceNamed, answers, pairs,
                      clashes, confirm, leaf_clashes, occurrences,
                      pairs_checked, pairs_box_cleared, elapsed_s, truncated,
                      pairs_unchecked, truncation, receipt)

// --- near -------------------------------------------------------------------

// A leaf within reach of `of`: its label and what a named call takes for
// it, its distance (exact, or the meshes' +/- tolerance_mm) and the leaf of
// `of` it is nearest to.
struct NearLeaf {
  std::string occurrence;
  std::variant<uint64_t, std::string> ref;
  double distance_mm;
  std::optional<double> tolerance_mm;
  std::string from;
  std::variant<uint64_t, std::string> from_ref;
};
LOBOLE_RESULT(NearLeaf, occurrence, ref, distance_mm, tolerance_mm, from,
              from_ref)

// near: the leaves within within_mm of `of`, nearest first, up to `limit`
// of `count` (`parts`: no member is named `near`, a windows.h macro), and
// what was measured, box-cleared and left unmeasured.
struct NearAnswer {
  std::string of;
  std::string mode;
  double within_mm;
  std::vector<NearLeaf> parts;
  size_t count;
  size_t leaves;
  size_t pairs_checked;
  size_t pairs_box_cleared;
  double elapsed_s;
  std::optional<size_t> pairs_unchecked;
  std::optional<std::string> truncation;
};
LOBOLE_RESULT(NearAnswer, of, mode, within_mm, parts, count, leaves,
              pairs_checked, pairs_box_cleared, elapsed_s, pairs_unchecked,
              truncation)

// --- contact_report ---------------------------------------------------------

// A clash: solid in solid, where it is, and what was relieved of it. The
// ids are an assembly's occurrences' (absent on a part's bodies). A clash
// always has its site: an overlap's volume is what makes it one.
struct ContactClash {
  std::string a;
  std::optional<uint64_t> a_id;
  std::string b;
  std::optional<uint64_t> b_id;
  std::array<double, 3> bbox_max_mm;
  std::optional<double> depth_mm;
  std::optional<std::array<double, 3>> depth_dir;
  std::optional<ContactSeparation> separation;
  std::array<double, 3> bbox_min_mm;
  std::array<double, 3> centroid_mm;
  size_t engaged_thread_pairs;
  size_t press_fit_pairs;
  std::optional<std::vector<ContactFitRefused>> press_fit_refused;
  std::optional<std::vector<ContactSnapEngagement>> snap_engagements;
  std::optional<double> snap_volume_mm3;
  std::optional<std::vector<ContactSnapRefused>> snap_refused;
  size_t ring_grip_pairs;
  double ring_grip_volume_mm3;
  std::optional<size_t> site_count;
  std::optional<std::vector<ContactSite>> sites;
  double thread_engagement_volume_mm3;
  double volume_mm3;
  std::optional<std::vector<ContactPressFit>> press_fits;
  std::optional<double> press_fit_volume_mm3;
  std::optional<double> tolerance_mm;
  std::optional<std::string> volume_refused;
};
LOBOLE_RESULT(ContactClash, a, a_id, b, b_id, bbox_max_mm, depth_mm, depth_dir,
              separation, bbox_min_mm, centroid_mm, engaged_thread_pairs,
              press_fit_pairs, press_fit_refused, snap_engagements,
              snap_volume_mm3, snap_refused, ring_grip_pairs,
              ring_grip_volume_mm3, site_count, sites,
              thread_engagement_volume_mm3, volume_mm3, press_fits,
              press_fit_volume_mm3, tolerance_mm, volume_refused)

// A pair apart by no more than near_tol.
struct ContactNearMiss {
  std::string a;
  std::optional<uint64_t> a_id;
  std::string b;
  std::optional<uint64_t> b_id;
  double distance;
};
LOBOLE_RESULT(ContactNearMiss, a, a_id, b, b_id, distance)

// A pair the sweep checked: its state, and what was relieved of it.
struct ContactPair {
  std::string a;
  std::optional<uint64_t> a_id;
  std::string b;
  std::optional<uint64_t> b_id;
  double distance;
  std::optional<double> press_fit_volume_mm3;
  std::optional<std::vector<ContactPressFit>> press_fits;
  std::string state;
  double volume_mm3;
  std::optional<std::vector<ContactFitRefused>> press_fit_refused;
  std::optional<std::vector<ContactSnapEngagement>> snap_engagements;
  std::optional<double> snap_volume_mm3;
  std::optional<std::vector<ContactSnapRefused>> snap_refused;
  std::optional<std::string> checked;
  std::optional<double> tolerance_mm;
  std::optional<std::string> volume_refused;
};
LOBOLE_RESULT(ContactPair, a, a_id, b, b_id, distance, press_fit_volume_mm3,
              press_fits, state, volume_mm3, press_fit_refused,
              snap_engagements, snap_volume_mm3, snap_refused, checked,
              tolerance_mm, volume_refused)

// A pair carrying press fits, with them.
struct ContactFitPair {
  std::string a;
  std::optional<uint64_t> a_id;
  std::string b;
  std::optional<uint64_t> b_id;
  std::vector<ContactPressFit> fits;
  double volume_mm3;
};
LOBOLE_RESULT(ContactFitPair, a, a_id, b, b_id, fits, volume_mm3)

// Two touching occurrences no mate joins.
struct ContactUnmated {
  std::string a;
  std::string b;
};
LOBOLE_RESULT(ContactUnmated, a, b)

// A mate whose two sides do not touch.
struct ContactUnrealized {
  uint64_t id;
  std::string mate;
};
LOBOLE_RESULT(ContactUnrealized, id, mate)

// A pair too heavy to check exactly, not started.
struct ContactNotChecked {
  std::string a;
  std::string b;
  size_t faces;
  std::string why;
  std::optional<uint64_t> a_id;
  std::optional<uint64_t> b_id;
};
LOBOLE_RESULT(ContactNotChecked, a, b, faces, why, a_id, b_id)

// A finished contact report: what the synchronous call answers, and what
// contact_status hands back of an async one.
struct ContactReport {
  bool clash;
  std::vector<ContactClash> clashes;
  std::vector<std::vector<std::string>> components;
  bool connected;
  double elapsed_s;
  std::string mode;
  std::vector<ContactNearMiss> near_misses;
  double near_tol;
  std::optional<size_t> occurrences;
  std::vector<ContactPair> pairs;
  size_t pairs_box_cleared;
  size_t pairs_checked;
  std::vector<ContactFitPair> press_fits;
  Receipt receipt;
  double touch_tol;
  std::optional<std::vector<ContactUnmated>> unmated_contacts;
  std::optional<std::vector<ContactUnrealized>> unrealized_mates;
  std::optional<size_t> bodies;
  std::optional<std::string> scope;
  std::optional<size_t> pairs_unchecked;
  std::optional<bool> truncated;
  std::optional<std::string> truncation;
  std::optional<double> deflection_mm;
  std::optional<size_t> mesh_cleared;
  std::optional<std::vector<ContactNotChecked>> not_checked;
  std::optional<std::vector<std::string>> skipped;
};
LOBOLE_RESULT(ContactReport, clash, clashes, components, connected, elapsed_s,
              mode, near_misses, near_tol, occurrences, pairs,
              pairs_box_cleared, pairs_checked, press_fits, receipt, touch_tol,
              unmated_contacts, unrealized_mates, bodies, scope,
              pairs_unchecked, truncated, truncation, deflection_mm,
              mesh_cleared, not_checked, skipped)

// contact_report: the report, or -- {async: true} -- the job it started.
struct ContactReportAnswer {
  std::optional<bool> clash;
  std::optional<std::vector<ContactClash>> clashes;
  std::optional<std::vector<std::vector<std::string>>> components;
  std::optional<bool> connected;
  std::optional<double> elapsed_s;
  std::optional<std::string> mode;
  std::optional<std::vector<ContactNearMiss>> near_misses;
  std::optional<double> near_tol;
  std::optional<size_t> occurrences;
  std::optional<std::vector<ContactPair>> pairs;
  std::optional<size_t> pairs_box_cleared;
  std::optional<size_t> pairs_checked;
  std::optional<std::vector<ContactFitPair>> press_fits;
  std::optional<Receipt> receipt;
  std::optional<double> touch_tol;
  std::optional<std::vector<ContactUnmated>> unmated_contacts;
  std::optional<std::vector<ContactUnrealized>> unrealized_mates;
  std::optional<size_t> bodies;
  std::optional<std::string> scope;
  std::optional<size_t> pairs_unchecked;
  std::optional<bool> truncated;
  std::optional<std::string> truncation;
  std::optional<double> deflection_mm;
  std::optional<size_t> mesh_cleared;
  std::optional<uint64_t> job;
  std::optional<std::string> kind;
  std::optional<bool> outlives_client;
  std::optional<bool> running;
  std::optional<bool> started;
  std::optional<std::vector<ContactNotChecked>> not_checked;
  std::optional<std::vector<std::string>> skipped;
};
LOBOLE_RESULT(ContactReportAnswer, clash, clashes, components, connected,
              elapsed_s, mode, near_misses, near_tol, occurrences, pairs,
              pairs_box_cleared, pairs_checked, press_fits, receipt, touch_tol,
              unmated_contacts, unrealized_mates, bodies, scope,
              pairs_unchecked, truncated, truncation, deflection_mm,
              mesh_cleared, job, kind, outlives_client, running, started,
              not_checked, skipped)

// contact_status: an async report's progress while it runs, how it ended
// and its report once it has.
struct ContactStatus {
  std::optional<bool> cancel_requested;
  std::optional<bool> cancellable;
  std::optional<double> elapsed_seconds;
  std::optional<remote::Nullable<double>> fraction;
  uint64_t job;
  std::string kind;
  std::optional<std::string> label;
  std::optional<bool> outlives_client;
  bool running;
  std::optional<std::string> outcome;
  std::optional<double> seconds;
  std::optional<std::string> error;
  std::optional<std::string> cancel_reason;
  std::optional<ContactReport> report;
};
LOBOLE_RESULT(ContactStatus, cancel_requested, cancellable, elapsed_seconds,
              fraction, job, kind, label, outlives_client, running, outcome,
              seconds, error, cancel_reason, report)

// --- check_insertion
// ----------------------------------------------------------

// One entry side and orientation tried.
struct InsertionTryRow {
  std::string entry;
  double rotation_deg;
  bool seats;
  bool complete;
  bool pass;
  double interfering_mm;
  double excess_mm;
  double deeper_mm;
};
LOBOLE_RESULT(InsertionTryRow, entry, rotation_deg, seats, complete, pass,
              interfering_mm, excess_mm, deeper_mm)

// The sections each side was cut into.
struct InsertionBands {
  int moving;
  int fixed;
};
LOBOLE_RESULT(InsertionBands, moving, fixed)

// Where the time went.
struct InsertionSeconds {
  double sections;
  double pairs;
  double confirm;
};
LOBOLE_RESULT(InsertionSeconds, sections, pairs, confirm)

// The one exact boolean that confirms the sections' reading.
struct InsertionConfirmRow {
  double at_mm;
  bool expected_overlap;
  bool expected_gap;
  bool overlaps;
  double volume_mm3;
  remote::Nullable<double> gap_mm;
  bool agrees;
};
LOBOLE_RESULT(InsertionConfirmRow, at_mm, expected_overlap, expected_gap,
              overlaps, volume_mm3, gap_mm, agrees)

struct InsertionAnswer {
  bool pass;
  std::string entry;
  double rotation_deg;
  double travel_mm;
  double interfering_mm;
  double press_mm;
  double excess_mm;
  double lead_in_mm;
  double from_mm;
  double deeper_mm;
  double worst_depth_mm;
  double worst_volume_mm3;
  double step_mm;
  int samples;
  double allowance_mm;
  std::array<double, 3> axis_point_mm;
  std::array<double, 3> axis_dir;
  std::string axis_from;
  std::vector<InsertionTryRow> tries;
  double slice_mm;
  InsertionBands bands;
  int pairs_read;
  InsertionSeconds seconds;
  remote::Nullable<InsertionConfirmRow> confirm;
};
LOBOLE_RESULT(InsertionAnswer, pass, entry, rotation_deg, travel_mm,
              interfering_mm, press_mm, excess_mm, lead_in_mm, from_mm,
              deeper_mm, worst_depth_mm, worst_volume_mm3, step_mm, samples,
              allowance_mm, axis_point_mm, axis_dir, axis_from, tries, slice_mm,
              bands, pairs_read, seconds, confirm)

// --- check_assembly_sequence ------------------------------------------------

// A mate value a pose step sets.
struct SequencePosed {
  std::string mate;
  std::optional<double> rotation_deg;
  std::optional<double> offset_mm;
};
LOBOLE_RESULT(SequencePosed, mate, rotation_deg, offset_mm)

// The path a step goes home along.
struct SequencePath {
  std::string from;
  std::array<double, 3> origin_mm;
  bool either_way;
  std::optional<std::array<double, 3>> moves;
};
LOBOLE_RESULT(SequencePath, from, origin_mm, either_way, moves)

// Solids the sections' cache moved, and cut.
struct SequenceSolids {
  int reused;
  int cut;
};
LOBOLE_RESULT(SequenceSolids, reused, cut)

// A modelled thread pair judged by fit, not slid.
struct SequenceThread {
  std::string moving;
  std::string fixed;
  bool fits;
  double engaged_mm;
};
LOBOLE_RESULT(SequenceThread, moving, fixed, fits, engaged_mm)

// One step: a pose (pose, moved), the base, or a placing step slid home --
// its insertion's numbers, or the error that stopped it.
struct SequenceStepRow {
  size_t step;
  std::optional<std::vector<SequencePosed>> pose;
  std::optional<std::vector<std::string>> moved;
  bool pass;
  std::optional<std::string> note;
  std::optional<uint64_t> occurrence;
  std::optional<std::vector<uint64_t>> occurrences;
  std::optional<std::string> name;
  std::optional<int> at_pose;
  std::optional<std::vector<std::string>> against;
  std::optional<bool> base;
  std::optional<double> seconds;
  std::optional<SequencePath> path;
  std::optional<std::string> error;
  std::optional<SequenceSolids> solids;
  std::optional<std::string> worst_against;
  std::optional<double> rotation_deg;
  std::optional<double> travel_mm;
  std::optional<double> interfering_mm;
  std::optional<double> press_mm;
  std::optional<double> excess_mm;
  std::optional<double> deeper_mm;
  std::optional<double> from_mm;
  std::optional<double> worst_depth_mm;
  std::optional<double> lead_in_mm;
  std::optional<remote::Nullable<InsertionConfirmRow>> confirm;
  std::optional<int> samples;
  std::optional<InsertionSeconds> phases;
  std::optional<InsertionBands> bands;
  std::optional<int> pairs_read;
  std::optional<std::vector<SequenceThread>> threads;
};
LOBOLE_RESULT(SequenceStepRow, step, pose, moved, pass, note, occurrence,
              occurrences, name, at_pose, against, base, seconds, path, error,
              solids, worst_against, rotation_deg, travel_mm, interfering_mm,
              press_mm, excess_mm, deeper_mm, from_mm, worst_depth_mm,
              lead_in_mm, confirm, samples, phases, bands, pairs_read, threads)

// The sections' cache over the whole check, in solids.
struct SequenceSections {
  int reused;
  int cut;
  int evicted;
};
LOBOLE_RESULT(SequenceSections, reused, cut, evicted)

struct SequenceAnswer {
  bool pass;
  double allowance_mm;
  std::vector<SequenceStepRow> steps;
  std::vector<std::string> missing;
  double seconds;
  SequenceSections sections;
  std::optional<bool> reused;
};
LOBOLE_RESULT(SequenceAnswer, pass, allowance_mm, steps, missing, seconds,
              sections, reused)

// --- check_seal
// ---------------------------------------------------------------

// A closed ring of contact round the axis.
struct SealRingRow {
  double least_width_mm;
  double at_deg;
  double least_interference_mm;
  double radius_mm;
  std::array<double, 3> centre_mm;
};
LOBOLE_RESULT(SealRingRow, least_width_mm, at_deg, least_interference_mm,
              radius_mm, centre_mm)

// An arc with no contact at all: a notch.
struct SealArcRow {
  double from_deg;
  double to_deg;
};
LOBOLE_RESULT(SealArcRow, from_deg, to_deg)

struct SealAnswer {
  bool sealed;
  double least_width_mm;
  std::vector<SealRingRow> rings;
  std::vector<SealArcRow> open;
  std::array<double, 3> axis_point_mm;
  std::array<double, 3> axis_dir;
  std::string axis_from;
  int samples;
  double touch_tol_mm;
  double contact_area_mm2;
  double overlap_volume_mm3;
  std::optional<std::string> note;
};
LOBOLE_RESULT(SealAnswer, sealed, least_width_mm, rings, open, axis_point_mm,
              axis_dir, axis_from, samples, touch_tol_mm, contact_area_mm2,
              overlap_volume_mm3, note)

// --- check_containment ------------------------------------------------------

struct ContainmentAnswer {
  bool inside;
  double protrusion_mm;
  double outside_volume_mm3;
  std::optional<std::array<double, 3>> worst_at_mm;
  size_t points;
  std::optional<std::string> mode;
  std::optional<double> tolerance_mm;
};
LOBOLE_RESULT(ContainmentAnswer, inside, protrusion_mm, outside_volume_mm3,
              worst_at_mm, points, mode, tolerance_mm)

// --- ray_cast ---------------------------------------------------------------

struct RayCrossing {
  std::string occurrence;
  std::string body;
  std::string element;
  std::array<double, 3> point_mm;
  double distance_mm;
};
LOBOLE_RESULT(RayCrossing, occurrence, body, element, point_mm, distance_mm)

struct RayCastRow {
  std::array<double, 3> origin_mm;
  std::array<double, 3> direction;
  bool hit;
  std::optional<std::string> occurrence;
  std::optional<std::string> body;
  std::optional<std::string> element;
  std::optional<std::array<double, 3>> point_mm;
  std::optional<double> distance_mm;
  std::optional<std::vector<RayCrossing>> hits;
};
LOBOLE_RESULT(RayCastRow, origin_mm, direction, hit, occurrence, body, element,
              point_mm, distance_mm, hits)

struct RayCastAnswer {
  std::optional<bool> hit;
  std::optional<std::string> occurrence;
  std::optional<std::string> body;
  std::optional<std::string> element;
  std::optional<std::array<double, 3>> point_mm;
  std::optional<double> distance_mm;
  std::optional<std::vector<RayCrossing>> hits;
  std::optional<std::vector<RayCastRow>> rays;
};
LOBOLE_RESULT(RayCastAnswer, hit, occurrence, body, element, point_mm,
              distance_mm, hits, rays)

// --- line_of_sight ----------------------------------------------------------

struct SightSampleCounts {
  size_t from;
  size_t to;
};
LOBOLE_RESULT(SightSampleCounts, from, to)

struct SightBlocker {
  std::string occurrence;
  std::string body;
  size_t lines;
};
LOBOLE_RESULT(SightBlocker, occurrence, body, lines)

struct SightPointRow {
  std::array<double, 3> point_mm;
  bool holds;
  double fraction;
  std::vector<SightBlocker> blocked_by;
};
LOBOLE_RESULT(SightPointRow, point_mm, holds, fraction, blocked_by)

struct SightGroupRow {
  size_t index;
  std::optional<std::string> name;
  bool holds;
  double fraction;
  std::vector<SightBlocker> blocked_by;
};
LOBOLE_RESULT(SightGroupRow, index, name, holds, fraction, blocked_by)

struct SightLine {
  std::array<double, 3> from_mm;
  std::array<double, 3> to_mm;
  bool blocked;
  std::optional<std::string> occurrence;
  std::optional<std::string> body;
  std::optional<std::array<double, 3>> hit_mm;
};
LOBOLE_RESULT(SightLine, from_mm, to_mm, blocked, occurrence, body, hit_mm)

// line_of_sight's answer but its `samples`, which a line_of_sight
// requirement over a motion study answers as the poses it read.
struct LineOfSightCore {
  bool pass;
  size_t lines;
  size_t failing;
  size_t refined;
  double spacing_mm;
  double deflection_mm;
  bool sampled;
  std::optional<std::vector<SightPointRow>> points;
  std::optional<std::vector<SightGroupRow>> groups;
  std::vector<SightBlocker> blocked_by;
  std::vector<SightLine> worst;
};
LOBOLE_RESULT(LineOfSightCore, pass, lines, failing, refined, spacing_mm,
              deflection_mm, sampled, points, groups, blocked_by, worst)

struct LineOfSightAnswer : LineOfSightCore {
  SightSampleCounts samples;
};
LOBOLE_RESULT_EXTENDS(LineOfSightAnswer, LineOfSightCore, samples)

} // namespace remote
